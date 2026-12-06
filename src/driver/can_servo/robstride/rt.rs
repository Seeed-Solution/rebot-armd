//! RT adapter qualification: `doc_based_unqualified`.

use super::*;
use crate::driver::rt_contract::*;

const MAX_TX: u16 = 16;
const MAX_RX: u16 = 64;
// Software cutoff for congestion reporting. Hardware timing is unqualified.
const STALL_LIMIT: Duration = Duration::from_millis(100);

#[derive(Clone, Copy)]
enum Output {
    Motion((u64, u64)),
    Hold((u64, u64)),
    Disable {
        kind: DisableKind,
        stamp: (u64, u64),
        park: bool,
    },
}

#[derive(Clone, Copy)]
struct RequestedDisable {
    started_at: Instant,
    park: Option<Option<u64>>,
    stamp: (u64, u64),
    dispatched: u64,
}

pub(super) struct ReleaseState {
    pub(super) io: Option<ReleaseIo>,
    release_stop_stamp: (u64, u64),
    pub(super) used: ReleaseIoUsed,
    pub(super) protective_attempts: u16,
    pub(super) last_target_sent_mask: u64,
    debt: Vec<Option<Instant>>,
    hold_cycle_mask: u64,
    // A protective disable owns its targets even if the first submission is congested.
    protective_mask: u64,
    pub(super) safe_hold_release_affected: u64,
    requested_disable: Option<RequestedDisable>,
    pub(super) enable: Option<((u64, u64), usize)>,
    pub(super) shadow_enable_attempt_id: u64,
    pub(super) shadow_enable_dispatched_mask: u64,
    pub(super) shadow_enable_unproven_mask: u64,
    torque_tx_seq: u64,
    evidence: Vec<TorqueEvidence>,
    pub(super) type0_rx_counts: [u16; crate::rt_core::mailbox::MAX_DOF],
}

impl ReleaseState {
    pub(super) fn new(dof: usize) -> Self {
        Self {
            io: None,
            release_stop_stamp: (0, 0),
            used: ReleaseIoUsed {
                rx: 0,
                tx: 0,
                rx_drained: false,
            },
            protective_attempts: 0,
            last_target_sent_mask: 0,
            debt: vec![None; dof],
            hold_cycle_mask: 0,
            protective_mask: 0,
            safe_hold_release_affected: 0,
            requested_disable: None,
            enable: None,
            shadow_enable_attempt_id: 0,
            shadow_enable_dispatched_mask: 0,
            shadow_enable_unproven_mask: 0,
            torque_tx_seq: 0,
            evidence: vec![TorqueEvidence::UNKNOWN; dof],
            type0_rx_counts: [0; crate::rt_core::mailbox::MAX_DOF],
        }
    }
}

impl<C: CanTransport> RobStrideArmDriver<C> {
    pub(super) fn rt_available(&self) -> bool {
        (1..=crate::rt_core::mailbox::MAX_DOF).contains(&self.motor_ids.len())
            && self.can.supports_nonblocking_rt()
            && self.can.supports_bounded_flush()
            && self.can.flush_is_noop()
    }

    /// Bounded passive startup intake. Type 2 provides IDs, faults and telemetry,
    /// so the probe always returns false for physical disarm confirmation.
    #[cfg(any(test, feature = "testing"))]
    pub fn rt_startup_probe(&mut self, deadline: Instant) -> bool {
        let _ = self.rt_startup_intake(deadline, None);
        false
    }

    fn rt_startup_intake(
        &mut self,
        deadline: Instant,
        survey: Option<(Instant, &mut [AxisProbe])>,
    ) -> ProbeReport {
        let failure = if self.now() >= deadline {
            Some(ProbeFailure::Deadline)
        } else if self.rt_active() || !self.rt_available() {
            Some(ProbeFailure::Incomplete)
        } else {
            None
        };
        if failure.is_some() {
            return ProbeReport {
                complete: false,
                failure,
                ..ProbeReport::PASSIVE
            };
        }
        let previous_release = (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        );
        self.begin_release(ReleaseIo {
            release_seq: self.control_release_id.wrapping_add(1),
            tx_cutoff: deadline,
            rx_remaining: MAX_RX,
            tx_remaining: 0,
        });
        let report = self.rt_passive_survey(deadline, survey);
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        report
    }

    pub(super) fn rt_active(&self) -> bool {
        self.rt.io.is_some()
    }

    fn axis_mask(&self) -> u64 {
        (1_u64 << self.motor_ids.len()) - 1
    }

    fn hold_debt(&self) -> u64 {
        self.rt
            .debt
            .iter()
            .enumerate()
            .fold(0, |mask, (axis, since)| {
                mask | (u64::from(since.is_some()) << axis)
            })
    }

    fn rt_authorize(&self, output: Output) -> Result<(), ArmDriverError> {
        self.rt_authorize_with_release(output, None)
    }

    fn rt_authorize_with_release(
        &self,
        output: Output,
        release: Option<&crate::rt_core::urgent::SafeHoldReleasePermit<'_>>,
    ) -> Result<(), ArmDriverError> {
        match output {
            Output::Motion(stamp) => self.strict_stop_check(Some(stamp)),
            Output::Hold(stamp) => crate::driver::common::stop::check_stop(
                || self.estop_gate.as_ref().is_some_and(|g| g.pending()),
                Some(stamp),
                || self.current_stop_stamp(),
            ),
            Output::Disable { kind, stamp, park } => {
                if park {
                    self.strict_stop_check(Some(stamp))?;
                }

                if let DisableKind::DisableRequested { started_at } = kind {
                    if release.is_some_and(|estop| estop.release_dispatching()) {
                        self.check_disable_rest()?;
                    } else {
                        self.check_disable_requested(started_at)?;
                    }
                    if release.is_none() {
                        crate::driver::common::stop::check_stop(
                            || self.estop_gate.as_ref().is_some_and(|g| g.pending()),
                            Some(stamp),
                            || self.current_stop_stamp(),
                        )?;
                    }
                    if self.tx_release_deadline.is_some_and(|dl| self.now() >= dl) {
                        return Err(if release.is_some() {
                            ArmDriverError::TxDeferred { pending: 1 }
                        } else {
                            TransportError::Timeout.into()
                        });
                    }
                }
                Ok(())
            }
        }
    }

    fn rt_submit(
        &mut self,
        frame: &CanFrame,
        axis: usize,
        output: Output,
    ) -> Result<bool, ArmDriverError> {
        self.rt_submit_with_release(frame, axis, output, None)
    }

    fn rt_submit_with_release(
        &mut self,
        frame: &CanFrame,
        axis: usize,
        output: Output,
        release: Option<&crate::rt_core::urgent::SafeHoldReleasePermit<'_>>,
    ) -> Result<bool, ArmDriverError> {
        self.rt_authorize_with_release(output, release)?;
        let Some(io) = self.rt.io else {
            return Err(ArmDriverError::ProtocolStatic("no active RT release"));
        };
        let protective = matches!(
            output,
            Output::Disable {
                kind: DisableKind::DisableProtective { .. },
                ..
            }
        );
        if protective {
            if self.rt.protective_attempts >= self.motor_ids.len() as u16 {
                return Ok(false);
            }
        } else if self.rt.used.tx - self.rt.protective_attempts >= io.tx_remaining
            || self.now() >= io.tx_cutoff
        {
            return Ok(false);
        }

        // Recheck after allowance and any backend recovery work.
        self.rt_authorize_with_release(output, release)?;
        if !protective && self.now() >= io.tx_cutoff {
            return Ok(false);
        }
        let result = match release {
            Some(estop) => crate::driver::release_submission::submit_transport(estop, || self.can.transmit(frame))?,
            None => self.can.transmit(frame),
        };
        if release.is_some() && !result.as_ref().is_err_and(TransportError::is_tx_backpressure) {
            self.rt.safe_hold_release_affected |= 1 << axis;
        }
        {
            self.rt.torque_tx_seq = self.rt.torque_tx_seq.saturating_add(1);
            self.rt.evidence[axis] = TorqueEvidence {
                last_torque_tx_seq: self.rt.torque_tx_seq,
                ..TorqueEvidence::UNKNOWN
            };
        }
        self.rt.used.tx += 1;
        self.rt.protective_attempts += u16::from(protective);
        match result {
            Ok(()) => {
                crate::rt_core::probe::mark!(transport_tx_ok);
                Ok(true)
            }
            Err(TransportError::WouldBlock | TransportError::NoBufferSpace) => Ok(false),
            Err(err) => Err(err.into()),
        }
    }

    pub(super) fn rt_motion(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        self.rt_check_targets(targets)?;
        self.rt.last_target_sent_mask = 0;
        let stamp = self.rt.release_stop_stamp;
        self.strict_stop_check(Some(stamp))?;
        if self.hold_debt() != 0 || self.rt.protective_mask != 0 || self.rt.enable.is_some() {
            return Ok(TxBatchOutcome::Deferred {
                pending: targets.len(),
            });
        }
        for (axis, target) in targets.iter().enumerate() {
            if self.disable_dispatched_mask & (1 << axis) != 0 {
                return Err(ArmDriverError::ProtocolStatic(
                    "motion targets a disabled axis",
                ));
            }
            let frame = self.rt_target(axis, target, false);
            let submitted = self.rt_submit(&frame, axis, Output::Motion(stamp))?;
            if !submitted {
                return Ok(TxBatchOutcome::Deferred {
                    pending: targets.len() - axis,
                });
            }
            if axis < 64 {
                self.rt.last_target_sent_mask |= 1u64 << axis;
            }
            self.rt_record_motion(axis);
        }
        Ok(TxBatchOutcome::Complete)
    }

    fn rt_check_targets(&self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        if targets.len() != self.motor_ids.len() {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: targets.len(),
            });
        }
        Ok(())
    }

    pub(super) fn rt_hold_pass(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<(StopOutput, HoldPassReport), ArmDriverError> {
        self.rt_check_targets(targets)?;
        self.rt.enable = None;
        self.rt.shadow_enable_dispatched_mask = 0;
        let mut report = HoldPassReport::empty(targets.len());
        let stamp = self.current_stop_stamp();
        self.rt_authorize(Output::Hold(stamp))?;
        let mask =
            mask & self.axis_mask() & !(self.disable_dispatched_mask | self.rt.protective_mask);
        for axis in 0..targets.len() {
            let bit = 1 << axis;
            if (mask | self.disable_dispatched_mask) & bit == 0
                && self
                    .fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE)
                    .is_none()
            {
                report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
            }
        }
        let now = self.now();
        let debt = self.hold_debt() & mask;
        let newly_requested = mask & !self.rt.hold_cycle_mask;
        self.rt.hold_cycle_mask = mask;
        for (axis, since) in self.rt.debt.iter_mut().enumerate() {
            let bit = 1 << axis;
            if mask & bit == 0 {
                *since = None;
            } else if debt == 0 || newly_requested & bit != 0 {
                *since = Some(now);
            }
        }
        let mut sent = 0;
        let mut eligible = mask;
        while let Some((axis, since)) = self
            .rt
            .debt
            .iter()
            .enumerate()
            .filter(|(axis, _)| eligible & (1 << axis) != 0)
            .filter_map(|(axis, since)| since.map(|since| (axis, since)))
            .min_by_key(|&(axis, since)| (since, axis))
        {
            if self.since(since) >= STALL_LIMIT {
                report.outcome = TxBatchOutcome::Expired {
                    dropped: 1,
                    pending: self.hold_debt().count_ones() as usize - 1,
                };
                return Ok((StopOutput::Stalled { axis: axis as u8 }, report));
            }
            let fresh = self.fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            let mut target = targets[axis].clone();
            if !target.position.is_finite() {
                let Some(position) = fresh else {
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
                    eligible &= !(1 << axis);
                    continue;
                };
                target.position = position;
            }
            let frame = self.rt_target(axis, &target, true);
            if !self.rt_submit(&frame, axis, Output::Hold(stamp))? {
                break;
            }
            self.rt.debt[axis] = None;
            sent |= 1 << axis;
            report.sent_any = true;
            report.joint_status[axis] = if fresh.is_some() {
                JointHoldStatus::Held
            } else {
                JointHoldStatus::HeldStaleTarget
            };
        }
        let unsent_mask = self.hold_debt();
        if unsent_mask == 0 {
            Ok((StopOutput::Sent { mask: sent }, report))
        } else {
            report.outcome = TxBatchOutcome::Deferred {
                pending: unsent_mask.count_ones() as usize,
            };
            Ok((StopOutput::Deferred { unsent_mask }, report))
        }
    }

    pub(super) fn rt_begin_torque(
        &mut self,
        enabled: bool,
        rx: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !enabled {
            return self.rt_disable(
                DisableKind::DisableRequested {
                    started_at: self.now(),
                },
                rx,
                None,
            );
        }
        self.rt.shadow_enable_attempt_id = self.rt.shadow_enable_attempt_id.wrapping_add(1).max(1);
        self.rt.shadow_enable_dispatched_mask = 0;
        self.rt.shadow_enable_unproven_mask = 0;
        let stamp = self.rt.release_stop_stamp;
        self.strict_stop_check(Some(stamp))?;
        self.rt.enable = None;
        if self.hold_debt() != 0 || self.rt.protective_mask != 0 {
            return Err(TransportError::WouldBlock.into());
        }
        self.rt.requested_disable = None;
        self.rt.enable = Some((stamp, 0));
        self.rt_service_enable(self.rt.io.expect("active release").tx_cutoff)
    }

    fn rt_service_enable(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
        let Some((stamp, first)) = self.rt.enable.take() else {
            return Err(ArmDriverError::ProtocolStatic(
                "no torque transition pending",
            ));
        };
        for axis in first..self.motor_ids.len() {
            let frame = self.rt_torque_frame(axis, true);
            self.strict_stop_check(Some(stamp))?;
            if self.now() >= deadline {
                self.rt.enable = Some((stamp, axis));
                return Ok(TorqueProgress::Pending { wake: self.now() });
            }
            match self.rt_submit(&frame, axis, Output::Motion(stamp)) {
                Ok(true) => {}
                Ok(false) => {
                    self.rt.enable = Some((stamp, axis));
                    return Ok(TorqueProgress::Pending { wake: self.now() });
                }
                Err(e) => {
                    if !matches!(
                        e,
                        ArmDriverError::Transport(
                            TransportError::WouldBlock | TransportError::NoBufferSpace
                        ) | ArmDriverError::EstopInhibited
                            | ArmDriverError::LeaseFenced
                    ) && axis < 64
                    {
                        self.rt.shadow_enable_unproven_mask |= 1u64 << axis;
                    }
                    return Err(e);
                }
            }
            if axis < 64 {
                self.rt.shadow_enable_dispatched_mask |= 1u64 << axis;
            }
            self.disable_dispatched_mask &= !(1 << axis);
            if axis < 64 {
                self.reset_detected_mask &= !(1u64 << axis);
            }
            self.rt_record_motion(axis);
        }
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    pub(super) fn rt_disable(
        &mut self,
        kind: DisableKind,
        rx: u16,
        park: Option<Option<u64>>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.rt_disable_with_release(kind, rx, park, None)
    }

    pub(super) fn rt_disable_with_release(
        &mut self,
        kind: DisableKind,
        rx: u16,
        park: Option<Option<u64>>,
        release: Option<&crate::rt_core::urgent::SafeHoldReleasePermit<'_>>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.rt.enable = None;
        self.rt.shadow_enable_dispatched_mask = 0;
        let (estop, current) = self.current_stop_stamp();
        let stamp = (estop, park.flatten().unwrap_or(current));
        let DisableKind::DisableRequested { started_at } = kind else {
            return self.rt_protective_disable(Output::Disable {
                kind,
                stamp,
                park: park.is_some(),
            });
        };
        let mut request = self
            .rt
            .requested_disable
            .filter(|request| request.started_at == started_at && request.park == park)
            .unwrap_or(RequestedDisable {
                started_at,
                park,
                stamp,
                dispatched: 0,
            });
        request.dispatched &= self.disable_dispatched_mask;
        self.rt.requested_disable = Some(request);
        if rx > 0 {
            self.rt_intake(self.rt.io.expect("active release").tx_cutoff, rx)?;
        }
        let output = Output::Disable {
            kind,
            stamp: request.stamp,
            park: park.is_some(),
        };
        self.rt_authorize_with_release(output, release)?;
        for axis in 0..self.motor_ids.len() {
            let bit = 1 << axis;
            if request.dispatched & bit != 0 {
                continue;
            }
            let frame = self.rt_torque_frame(axis, false);
            if !self.rt_submit_with_release(&frame, axis, output, release)? {
                return Err(TransportError::WouldBlock.into());
            }
            request.dispatched |= bit;
            self.rt.requested_disable = Some(request);
            self.disable_dispatched_mask |= bit;
            self.rt.debt[axis] = None;
        }
        if release.is_none() {
            self.rt_authorize(output)?;
        }
        self.rt.protective_mask = 0;
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    fn rt_protective_disable(&mut self, output: Output) -> Result<TorqueProgress, ArmDriverError> {
        self.rt_authorize(output)?;
        self.rt.requested_disable = None;
        self.rt.debt.fill(None);
        self.rt.protective_mask = self.axis_mask();
        let mut first_error = None;
        for axis in 0..self.motor_ids.len() {
            let frame = self.rt_torque_frame(axis, false);
            let result = self.rt_submit(&frame, axis, output);
            match result {
                Ok(true) => self.disable_dispatched_mask |= 1 << axis,
                Ok(false) => {
                    first_error.get_or_insert_with(|| TransportError::WouldBlock.into());
                }
                Err(err) => {
                    first_error.get_or_insert(err);
                }
            }
        }
        if let Some(err) = first_error {
            return Err(err);
        }
        self.rt.protective_mask = 0;
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    pub(super) fn rt_poll_torque(
        &mut self,
        deadline: Instant,
        _rx: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "no torque transition pending",
            ));
        }
        self.rt_service_enable(deadline)
    }

    pub(super) fn rt_read_into(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let usage = self.rt_intake(deadline, rx)?;
        out.clear();
        out.extend_from_slice(&self.cached_states);
        Ok(usage)
    }
}

impl<C: CanTransport> RtDriverExt for RobStrideArmDriver<C> {
    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        exempt_tx[ExemptTxClass::ProtectiveDisable as usize] = ExemptTxBound {
            max_attempts: self.motor_ids.len() as u16,
            may_cross_cutoff: true,
        };
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: MAX_TX,
            max_rx_per_release: MAX_RX,
            worst_unit_time: Duration::from_millis(1),
            axis_watchdog: None,
            stall_limit: STALL_LIMIT,
            evidence_reads_required: 1,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        if !self.rt_available() {
            return;
        }
        io.tx_remaining = io.tx_remaining.min(MAX_TX);
        io.rx_remaining = io.rx_remaining.min(MAX_RX);
        self.begin_control_release(io.release_seq);
        self.tx_release_deadline = None;
        self.rt.io = Some(io);
        self.rt.release_stop_stamp = self.current_stop_stamp();
        self.rt.used = ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: false,
        };
        self.rt.protective_attempts = 0;
        self.rt.last_target_sent_mask = 0;
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.rt.io = None;
        self.tx_release_deadline = None;
        self.rt.used
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let count = out.len().min(self.motor_ids.len());
        out[..count].copy_from_slice(&self.rt.evidence[..count]);
        count
    }

    fn doc_based_unqualified(&self) -> bool { true }

    fn startup_probe(&mut self, deadline: Instant, out: &mut [AxisProbe]) -> ProbeReport {
        out.fill(AxisProbe::Silent);
        if out.len() < self.motor_ids.len() {
            return ProbeReport {
                complete: false,
                failure: Some(ProbeFailure::Incomplete),
                ..ProbeReport::PASSIVE
            };
        }
        // This passive fence rejects frames that were already queued before
        // entry. Type 2 establishes presence only, even past the fence.
        self.rt_startup_intake(deadline, Some((self.now(), out)))
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        if !self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic("no active RT release"));
        }
        self.rt_hold_pass(self.axis_mask(), hold)
            .map(|(output, _)| output)
    }
}

impl<C: CanTransport> RobStrideArmDriver<C> {
    fn rt_passive_survey(
        &mut self,
        deadline: Instant,
        mut survey: Option<(Instant, &mut [AxisProbe])>,
    ) -> ProbeReport {
        const POLL_INTERVAL: Duration = Duration::from_millis(1);
        const FINAL_SAMPLE_INTERVAL: Duration = Duration::from_micros(50);
        let grant = self.rt.io.expect("active release").rx_remaining;
        let failure = loop {
            if self.now() >= deadline {
                let covered = self.rt.used.rx_drained && self.rx_empty_instant.is_some_and(|at| {
                    at < deadline && deadline - at <= FINAL_SAMPLE_INTERVAL
                });
                break (!covered).then_some(ProbeFailure::Incomplete);
            }
            let remaining_rx = grant - self.rt.used.rx;
            let (_, drained, error) = self.rt_receive(
                deadline,
                remaining_rx,
                survey.as_mut().map(|(entered, out)| (*entered, &mut **out)),
            );
            if error {
                break Some(ProbeFailure::Transport);
            }
            if self.now() >= deadline && (!drained || survey.is_none()) {
                break Some(ProbeFailure::Deadline);
            }
            if !drained {
                break Some(ProbeFailure::Incomplete);
            }
            if survey.is_none() {
                break None;
            }
            let remaining = deadline.saturating_duration_since(self.now());
            let coarse = remaining > POLL_INTERVAL;
            // Poll nonblocking through the final millisecond. The injected
            // clock needs an explicit step between reads.
            if let Some(clock) = &self.clock {
                clock.sleep(if coarse {
                    POLL_INTERVAL.min(remaining - POLL_INTERVAL)
                } else {
                    FINAL_SAMPLE_INTERVAL.min(remaining)
                });
            } else if coarse {
                std::thread::sleep(POLL_INTERVAL.min(remaining - POLL_INTERVAL));
            } else {
                std::hint::spin_loop();
            }
        };
        ProbeReport {
            rx: self.rt.used.rx,
            complete: failure.is_none(),
            failure,
            ..ProbeReport::PASSIVE
        }
    }

    fn rt_intake(&mut self, deadline: Instant, limit: u16) -> Result<(u16, bool), ArmDriverError> {
        let io = self
            .rt
            .io
            .ok_or(ArmDriverError::ProtocolStatic("no active RT release"))?;
        let limit = limit.min(io.rx_remaining - self.rt.used.rx);
        if limit == 0 {
            return Ok((0, !self.rt.used.rx_drained));
        }
        let (count, drained, error) = self.rt_receive(deadline, limit, None);
        Ok((count, !drained && !error))
    }

    fn rt_receive(
        &mut self,
        deadline: Instant,
        limit: u16,
        survey: Option<(Instant, &mut [AxisProbe])>,
    ) -> (u16, bool, bool) {
        let drain = || {
            self.drain_rx_with_probe(
                limit.into(),
                Some(deadline),
                Duration::from_millis(2),
                survey,
            )
        };
        #[cfg(target_os = "linux")]
        let (count, drained, error) = crate::transport::socketcan::with_bounded_receive(drain);
        #[cfg(not(target_os = "linux"))]
        let (count, drained, error) = drain();
        self.rt.used.rx += count;
        self.rt.used.rx_drained = drained;
        (count, drained, error)
    }

    fn rt_target(&self, axis: usize, target: &JointTarget, hold: bool) -> CanFrame {
        robstride::build_mit_frame(
            self.motor_ids[axis],
            target.position,
            if hold {
                0.0
            } else {
                target.velocity.unwrap_or(0.0)
            },
            target.kp.unwrap_or(self.default_kp),
            target.kd.unwrap_or(self.default_kd),
            target.torque.unwrap_or(0.0),
            &self.limits[axis],
        )
    }

    fn rt_torque_frame(&self, axis: usize, enabled: bool) -> CanFrame {
        let id = self.motor_ids[axis];
        if enabled {
            robstride::build_enable_frame(id, self.master_id)
        } else {
            robstride::build_stop_frame(id, self.master_id)
        }
    }

    fn rt_record_motion(&mut self, axis: usize) {
        let write_done = self.now();
        let (rx_clock, offset) = self.capture_rx_clock_sample(write_done);
        self.rest_pose_window[axis].reset();
        if self.rest_envelope.is_some_and(|e| e.is_arm_joint(axis)) {
            self.whole_arm_rest_window.reset();
        }
        self.rest_pose_boundary[axis] = Some(RestPoseBoundary {
            write_done,
            write_done_rx_clock: Some(rx_clock),
            write_done_offset_ns: offset,
        });
    }

    pub(super) fn rt_clear_fault(&mut self, deadline: Instant) -> Result<(), ArmDriverError> {
        if !self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic("no active RT release"));
        }
        let started_at = self.now();
        self.rt_intake(deadline, MAX_RX)?;
        let kind = DisableKind::DisableRequested { started_at };
        let stamp = self.current_stop_stamp();
        for axis in 0..self.motor_ids.len() {
            if self.now() >= deadline {
                return Err(TransportError::Timeout.into());
            }
            let frame = robstride::build_clear_fault_frame(self.motor_ids[axis], self.master_id);
            if !self.rt_submit(
                &frame,
                axis,
                Output::Disable {
                    kind,
                    stamp,
                    park: false,
                },
            )? {
                return Err(TransportError::WouldBlock.into());
            }
            // Fault clear uses the stop command and can disable torque.
            self.disable_dispatched_mask |= 1 << axis;
            self.rt.debt[axis] = None;
        }
        Ok(())
    }
}

impl<C: CanTransport> BoundedTxExt for RobStrideArmDriver<C> {
    fn last_target_tx_sent_mask(&self) -> u64 {
        self.rt.last_target_sent_mask
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl<C: CanTransport> ShadowExt for RobStrideArmDriver<C> {
    fn shadow_vendor_kind(&self) -> crate::torque::VendorKind {
        crate::torque::VendorKind::RobStride
    }

    fn set_shadow_enabled(&mut self, enabled: bool) {
        self.shadow_staging.set_enabled(enabled);
    }

    fn attach_shadow_overflow(
        &mut self,
        overflow: Option<std::sync::Arc<crate::torque::shadow::ShadowOverflowAtomics>>,
    ) {
        self.shadow_staging.attach_overflow(overflow);
    }

    fn drain_shadow_observations(
        &mut self,
        out: &mut [Option<crate::torque::shadow::ShadowDriverObs>],
    ) -> crate::torque::shadow::ShadowStagingDrain {
        self.shadow_staging.drain_into(out)
    }

    fn discard_shadow_observations(&mut self) -> (u64, u64) {
        self.shadow_staging.discard()
    }

    fn staged_shadow_len(&self) -> usize {
        self.shadow_staging.len()
    }

    fn has_staged_shadow_work(&self) -> bool {
        self.shadow_staging.has_pending_or_dropped()
    }

    fn uses_post_call_executor_tap(&self) -> bool {
        true
    }

    fn copy_missing_rx_stamps_since(
        &self,
        seen_seq: u64,
        out: &mut [(u8, Option<Instant>, u64)],
    ) -> (usize, u64, u64) {
        let latest = self.missing_rx_stamp_seq;
        if latest <= seen_seq {
            return (0, seen_seq, 0);
        }
        let oldest_kept = latest.saturating_sub(ROBSTRIDE_MISSING_RX_HISTORY_CAP as u64);
        let dropped = oldest_kept.saturating_sub(seen_seq);
        let start_seq = seen_seq.max(oldest_kept).saturating_add(1);
        let mut copied = 0usize;
        let mut cur_seen = seen_seq.max(oldest_kept);
        for seq in start_seq..=latest {
            if copied >= out.len() {
                break;
            }
            let slot = (seq.wrapping_sub(1) as usize) & (ROBSTRIDE_MISSING_RX_HISTORY_CAP - 1);
            let (axis, at_opt, stored_seq) = self.missing_rx_stamp_history[slot];
            if stored_seq == seq && at_opt.is_some() {
                out[copied] = (axis, at_opt, seq);
                copied += 1;
                cur_seen = seq;
            }
        }
        (copied, cur_seen, dropped)
    }

    fn copy_axis_rx_meta(&self, out: &mut [crate::driver::ShadowAxisRxMeta]) -> usize {
        let count = self.motor_ids.len().min(out.len());
        let settle = crate::driver::TORQUE_CAUSAL_SETTLE_WINDOW;
        for (axis, slot) in out.iter_mut().take(count).enumerate() {
            let rx_at = self.last_feedback_instant.get(axis).copied().flatten();
            let last_mw = self
                .rest_pose_boundary
                .get(axis)
                .copied()
                .flatten()
                .map(|b| b.write_done);
            let live_post_settle = match (rx_at, last_mw) {
                (Some(r), Some(w)) => r > w + settle,
                (Some(_), None) => true,
                _ => false,
            };
            *slot = crate::driver::ShadowAxisRxMeta {
                poll_issued: None,
                last_motion_write_at: last_mw,
                reported_enabled: None,
                live_post_settle,
            };
        }
        count
    }

    fn copy_rx_rejects_since(
        &self,
        seen_seq: u64,
        out: &mut [Option<crate::driver::ShadowRxReject>],
    ) -> (usize, u64, u64) {
        let latest = self.rx_reject_seq;
        if latest <= seen_seq {
            return (0, seen_seq, 0);
        }
        let oldest_kept = latest.saturating_sub(ROBSTRIDE_MISSING_RX_HISTORY_CAP as u64);
        let dropped = oldest_kept.saturating_sub(seen_seq);
        let start_seq = seen_seq.max(oldest_kept).saturating_add(1);
        let mut copied = 0usize;
        let mut cur_seen = seen_seq.max(oldest_kept);
        for seq in start_seq..=latest {
            if copied >= out.len() {
                break;
            }
            let slot = (seq.wrapping_sub(1) as usize) & (ROBSTRIDE_MISSING_RX_HISTORY_CAP - 1);
            if let Some(item) = self.rx_reject_history[slot] {
                if item.seq == seq {
                    out[copied] = Some(item);
                    copied += 1;
                    cur_seen = seq;
                }
            }
        }
        (copied, cur_seen, dropped)
    }

    fn enable_attempt_id(&self) -> u64 {
        self.rt.shadow_enable_attempt_id
    }

    fn enable_dispatched_mask(&self) -> u64 {
        self.rt.shadow_enable_dispatched_mask
    }

    fn enable_unproven_mask(&self) -> u64 {
        self.rt.shadow_enable_unproven_mask
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl<C: CanTransport> RobStrideArmDriver<C> {
    #[inline]
    pub(super) fn record_rx_reject(
        &mut self,
        axis: usize,
        kind: crate::driver::ShadowRxRejectKind,
        at: Instant,
    ) {
        if !self.shadow_staging.is_enabled() || axis >= crate::torque::MAX_CHANNELS {
            return;
        }
        #[cfg(any(test, feature = "testing"))]
        crate::torque::shadow_tap::shadow_work_counters::inc_history_write();
        let seq = self.rx_reject_seq.wrapping_add(1).max(1);
        self.rx_reject_seq = seq;
        let slot = (seq.wrapping_sub(1) as usize) & (ROBSTRIDE_MISSING_RX_HISTORY_CAP - 1);
        self.rx_reject_history[slot] = Some(crate::driver::ShadowRxReject {
            axis: axis as u8,
            kind,
            at,
            seq,
        });
    }
}
