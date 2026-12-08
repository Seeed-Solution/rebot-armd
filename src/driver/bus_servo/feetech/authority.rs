//! Per-axis authority for the fixed Feetech release grid.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::{
    AxisIsolationState, AxisPositionInhibit, RtAdmissionMetrics, RtDriverExt, TorqueReg,
};
use crate::driver::*;
use crate::model::{JointState, PositionInhibitReason, TorqueSampleSource};
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::Transport;

use super::line_shapes::{ClosureOutcome, QuarantineReason, WriteClosure};
use super::line_types::{FenceSources, RxFrame, Tx, TxClass, TxFence};
use super::schedule::{Goal, Lane, ReadResult, Slot, WriteResult};

const AUTHORITY_AGE: Duration = Duration::from_millis(220);
const MISS_LIMIT: u8 = 2;
const RECOVERY_PROBE_PERIOD: u64 = 25;

#[derive(Clone, Copy, Default)]
struct Axis {
    torque: Option<(TorqueReg, Instant, TorqueSampleSource)>,
    inhibit: Option<AxisPositionInhibit>,
    ancillary_at: Option<Instant>,
    misses: u8,
}

#[derive(Default)]
pub(super) struct Authority {
    axes: [Axis; MAX_DOF],
    isolated: u64,
    readmit: Option<(u64, u64)>,
    metrics: RtAdmissionMetrics,
    torque_group: usize,
    idle_torque_reads: usize,
    hold_stall: [Option<Instant>; MAX_DOF],
}

impl Authority {
    pub(super) fn inhibit_mask(&self) -> u64 {
        self.axes.iter().enumerate().fold(0, |mask, (axis, state)| {
            mask | (u64::from(state.inhibit.is_some()) << axis)
        })
    }

    pub(super) fn clear_inhibits(&mut self, mask: u64) {
        for (axis, entry) in self.axes.iter_mut().enumerate() {
            if mask & (1 << axis) != 0 {
                entry.inhibit = None;
            }
        }
    }

    pub(super) fn inhibits(&self, status: &[u8], out: &mut [Option<AxisPositionInhibit>]) -> usize {
        out.fill(None);
        let entries = self.axes.iter().enumerate().filter_map(|(axis, entry)| {
            let mut inhibit = entry.inhibit?;
            inhibit.live_status_bits = status[axis];
            if let Some((state, at, source)) = entry.torque {
                inhibit.last_attributable_torque = state;
                inhibit.last_torque_at = Some(at);
                inhibit.sample_source = source;
            }
            Some(inhibit)
        });
        let mut count = 0;
        for (slot, entry) in out.iter_mut().zip(entries) {
            *slot = Some(entry);
            count += 1;
        }
        count
    }

    pub(super) fn isolation_mask(&self) -> u64 {
        self.isolated
    }

    pub(super) fn isolations(&self, ids: &[u8], out: &mut [Option<AxisIsolationState>]) -> usize {
        out.fill(None);
        let entries = ids
            .iter()
            .enumerate()
            .filter(|(axis, _)| self.isolated & (1 << axis) != 0)
            .map(|(axis, &id)| AxisIsolationState {
                joint: axis as u8,
                motor_id: u16::from(id),
                consecutive_clean_misses: MISS_LIMIT,
                last_sample_at: self.axes[axis].torque.map(|(_, at, _)| at),
            });
        let mut count = 0;
        for (slot, entry) in out.iter_mut().zip(entries) {
            *slot = Some(entry);
            count += 1;
        }
        count
    }

    pub(super) fn metrics(&self) -> RtAdmissionMetrics {
        self.metrics
    }

    fn observe_membership(&mut self, membership: u64, replied: u64, read: &ReadResult) {
        if matches!(read.tx.tx, Tx::NotSent(_)) {
            return;
        }
        // CleanSubset is possible only after the full attribution window and
        // a final empty probe. An all-silent exchange cannot distinguish peers.
        let clean_miss = read.error.is_none()
            && !read.tx.overran_deadline
            && read
                .closure
                .is_some_and(|c| c.outcome == ClosureOutcome::CleanSubset);
        let mut isolated = self.isolated;
        for (axis, state) in self.axes.iter_mut().enumerate() {
            let bit = 1 << axis;
            if membership & bit == 0 {
                continue;
            }
            if clean_miss && replied & bit == 0 {
                state.misses = state.misses.saturating_add(1);
                if state.misses >= MISS_LIMIT {
                    isolated |= bit;
                }
            } else {
                state.misses = 0;
            }
        }
        self.set_isolation(isolated);
    }

    fn set_isolation(&mut self, isolated: u64) {
        if self.isolated != isolated {
            self.isolated = isolated;
            for state in &mut self.axes {
                state.misses = 0;
            }
        }
    }

    fn observe_write(&mut self, write: &WriteResult) -> Option<Instant> {
        if write.tx.overran_deadline
            || write.tx.overran_closure
            || write.closure
                == Some(WriteClosure::Quarantined(
                    QuarantineReason::ClosureDeadlineExceeded,
                ))
        {
            self.metrics.goal_write_overruns = self.metrics.goal_write_overruns.saturating_add(1);
        }
        if let Some(WriteClosure::Clean { closed_at }) = write.closure {
            let micros = closed_at
                .saturating_duration_since(write.tx.started_at)
                .as_micros() as u64;
            self.metrics.max_goal_acceptance_us =
                Some(micros.max(self.metrics.max_goal_acceptance_us.unwrap_or(0)));
            if write.error.is_none() && !write.tx.overran_deadline && !write.tx.overran_closure {
                return Some(closed_at);
            }
        }
        None
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn rt_seed_ancillary_ages(&mut self) {
        // Before the scheduled lane, the cached position read also carried
        // native velocity, load and temperature in the same reply.
        for (axis, at) in self
            .rt
            .authority
            .axes
            .iter_mut()
            .zip(&self.last_feedback_instant)
        {
            axis.ancillary_at = *at;
        }
    }

    pub(in crate::driver::bus_servo) fn rt_fresh_full_joint_states(
        &self, joints: &[usize], max_age: Duration, out: &mut [JointState],
    ) -> bool {
        let n = joints.len();
        let mut positions = [0.0; MAX_DOF];
        if n > MAX_DOF || out.len() < n
            || !self.fresh_joint_positions_into(joints, max_age, &mut positions[..n])
        {
            return false;
        }
        if self.rt.schedule.enabled() {
            let now = self.clock_now();
            if self.oldest_ancillary_at(joints.iter().copied(), now)
                .is_none_or(|at| now.saturating_duration_since(at) > max_age)
            {
                return false;
            }
        }
        for (slot, &axis) in out.iter_mut().zip(joints) { *slot = self.cached_states[axis]; }
        true
    }

    fn oldest_ancillary_at(&self, axes: impl IntoIterator<Item = usize>, now: Instant) -> Option<Instant> {
        axes.into_iter().try_fold(now, |oldest, axis| {
            Some(oldest.min(self.rt.authority.axes.get(axis)?.ancillary_at?))
        })
    }

    pub(super) fn rt_cap_rest_ancillary_deadline(
        &self, deadline: Instant, axes: impl IntoIterator<Item = usize>,
    ) -> Option<Instant> {
        if !self.rt.schedule.enabled() { return Some(deadline); }
        let at = self.oldest_ancillary_at(axes, self.clock_now())?;
        Some(deadline.min(at + STOPPED_DISABLE_FEEDBACK_MAX_AGE))
    }

    pub(super) fn rt_expire_authority(&mut self) {
        if !self.rt.schedule.enabled() {
            return;
        }
        let now = self.clock_now();
        for (reported, at) in self
            .reported_enable
            .iter_mut()
            .zip(&self.last_enable_confirmed)
        {
            if *reported == Some(1) && at.is_none_or(|at| now >= at + AUTHORITY_AGE) {
                *reported = None;
            }
        }
    }

    /// Negative evidence survives ambiguous closure and late owner return.
    pub(super) fn rt_observe_negative(
        &mut self,
        axis: usize,
        frame: &RxFrame,
        source: TorqueSampleSource,
    ) {
        if !self.rt.schedule.enabled() {
            return;
        }
        let adverse = frame.error != 0 && !self.is_benign_gripper_overload(axis, frame.error);
        let raw = match source {
            TorqueSampleSource::AuthorityRead
            | TorqueSampleSource::DiagnosticProbe
            | TorqueSampleSource::TransitionVerify => frame.params.first().copied(),
            _ => None,
        };
        let off = raw == Some(0) && self.rt_expects_on(axis);
        let at = frame.req_started_at.filter(|&at| at <= frame.rx_at);
        let Some(at) = at else { return };
        let entry = &mut self.rt.authority.axes[axis];
        if off || adverse {
            entry.inhibit.get_or_insert(AxisPositionInhibit {
                joint: axis as u8,
                motor_id: u16::from(frame.id),
                reason: if adverse {
                    PositionInhibitReason::AdverseStatus
                } else {
                    PositionInhibitReason::TorqueOff
                },
                latched_status_bits: frame.error,
                live_status_bits: frame.error,
                last_attributable_torque: TorqueReg::Unknown,
                last_torque_at: None,
                sample_source: source,
                triggering_release: self.control_release_id,
            });
            if off {
                entry.torque = Some((TorqueReg::Off, at, source));
                self.reported_torque_loss_sample_seq =
                    self.reported_torque_loss_sample_seq.wrapping_add(1).max(1);
            }
            self.reported_enable[axis] = None;
            self.last_enable_confirmed[axis] = None;
        }
    }

    fn rt_scheduled_read(
        &mut self,
        read: &ReadResult,
        source: TorqueSampleSource,
        publish_on: bool,
        rest_release: Option<u64>,
    ) -> (u64, u64) {
        let mut replied = 0;
        let mut positive = 0;
        let complete = read.complete();
        let clean_subset = read.error.is_none()
            && !read.tx.overran_deadline
            && read
                .closure
                .is_some_and(|c| c.outcome == ClosureOutcome::CleanSubset);
        for frame in read
            .frames
            .as_slice()
            .iter()
            .filter(|f| f.attributed && f.target_index.is_some())
        {
            let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) else {
                continue;
            };
            let bit = 1 << axis;
            replied |= bit;
            self.rt_observe_negative(axis, frame, source);
            let adverse = frame.error != 0 && !self.is_benign_gripper_overload(axis, frame.error);
            match source {
                TorqueSampleSource::AuthorityRead | TorqueSampleSource::DiagnosticProbe => {
                    self.rt.torque_status[axis] = frame.error;
                    self.motor_status[axis] = frame.error;
                    if (complete || clean_subset) && !frame.late && !adverse && frame.params[0] == 1
                    {
                        positive |= bit;
                        if source == TorqueSampleSource::AuthorityRead && publish_on {
                            let at = read.tx.started_at;
                            self.rt.authority.axes[axis].torque = Some((TorqueReg::On, at, source));
                            if self.rt.authority.axes[axis].inhibit.is_none() {
                                self.record_reported_enable(axis, 1, at);
                            }
                        }
                    }
                }
                TorqueSampleSource::PoseRead => {
                    self.motor_status[axis] |= frame.error;
                    if (complete || clean_subset) && !frame.late {
                        self.rt_apply_pose2_reply(
                            axis,
                            frame.error,
                            [frame.params[0], frame.params[1]],
                            frame.rx_at,
                            frame.req_started_at,
                        );
                        if !adverse && self.last_feedback_instant[axis] == frame.req_started_at {
                            positive |= bit;
                        }
                    }
                }
                TorqueSampleSource::AncillaryRead => {
                    self.motor_status[axis] |= frame.error;
                    if (complete || clean_subset) && !frame.late {
                        if !adverse {
                            self.rt_apply_ancillary_telemetry(axis, frame);
                            self.rt.authority.axes[axis].ancillary_at = frame.req_started_at;
                        }
                        if rest_release.is_some() && !adverse {
                            let held_status = self.motor_status[axis];
                            self.rt_apply_pose2_reply(
                                axis, frame.error, [frame.params[0], frame.params[1]],
                                frame.rx_at, frame.req_started_at,
                            );
                            self.motor_status[axis] |= held_status;
                        } else {
                            let present = super::codec::decode_present_position(u16::from_le_bytes([
                                frame.params[0], frame.params[1],
                            ]));
                            self.rt_check_enable_drift(axis, present, frame.req_started_at, frame.rx_at);
                        }
                    }
                    if let Some(release) = rest_release {
                        self.rt_record_full_rest_frame(axis, frame, release, complete);
                    }
                }
                _ => {}
            }
        }
        (replied, positive)
    }

    pub(super) fn rt_scheduled_output(
        &mut self,
        requested: u64,
        targets: &[JointTarget],
        hold: bool,
    ) -> Result<HoldPassReport, ArmDriverError> {
        let requested = requested & self.axis_mask();
        let mut report = HoldPassReport::empty(self.servo_ids.len());
        if requested == 0 {
            return Ok(report);
        }
        for (axis, status) in report.joint_status.iter_mut().enumerate() {
            if requested & (1 << axis) != 0 {
                *status = JointHoldStatus::UnheldNoVerifiedMode;
            }
        }
        let even = self
            .rt
            .schedule
            .staged_index()
            .is_some_and(|index| index.is_multiple_of(2));
        let output_allowed = !self.rt.pending() || (hold && self.rt.shutdown_preserves_hold());
        let sent = if self.torque_enable_commanded && output_allowed && self.relock_mask == 0 {
            self.rt_scheduled_batch(Some((requested, targets, hold, &mut report)))?
        } else {
            0
        };
        let inhibit = self.position_inhibit_mask();
        for (axis, status) in report.joint_status.iter_mut().enumerate() {
            if requested & inhibit & (1 << axis) != 0 {
                *status = JointHoldStatus::Inhibited;
            }
        }
        if hold && even {
            for (axis, status) in report.joint_status.iter().enumerate() {
                if !matches!(
                    status,
                    JointHoldStatus::Queued | JointHoldStatus::UnheldTxFailed
                ) {
                    self.rt.authority.hold_stall[axis] = None;
                }
            }
        }
        let unsent = (requested & !sent).count_ones() as usize;
        if unsent != 0 && report.outcome == TxBatchOutcome::Complete {
            report.outcome = TxBatchOutcome::Deferred { pending: unsent };
        }
        Ok(report)
    }

    pub(super) fn rt_scheduled_fence(&self, motion: bool) -> TxFence {
        let mut fence = TxFence::motion_or_enable(
            Some(self.rt.release_stamp),
            if motion { self.rt.output_lease } else { None },
            self.tx_release_deadline,
        );
        fence.check_aborted = motion;
        fence
    }

    pub(super) fn rt_scheduled_ancillary(&mut self) {
        let now = self.clock_now();
        let Some(slot) = self.rt.schedule.claim(now, Lane::Ancillary) else { return };
        let fence = self.rt_scheduled_fence(false);
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(), estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(), ..FenceSources::default()
        };
        if let Some(read) = slot.ancillary(&mut self.line, &self.servo_ids, &sources, &fence) {
            self.rt_scheduled_read(&read, TorqueSampleSource::AncillaryRead, false, None);
        }
    }

    pub(super) fn rt_scheduled_background(&mut self) -> Result<(), ArmDriverError> {
        if !self.torque_enable_commanded || self.relock_mask != 0 {
            return self.rt_scheduled_idle();
        }
        self.rt_scheduled_ancillary();
        if self.rt_goal_protection_pending() {
            return self.rt_service_goal_protection();
        }
        // When the owner withholds output, continue sampling without granting a goal.
        self.rt_scheduled_batch(None)?;
        Ok(())
    }

    pub(super) fn rt_scheduled_idle(&mut self) -> Result<(), ArmDriverError> {
        if self.relock_mask != 0 {
            return self.rt_relock_step();
        }
        self.rt_scheduled_idle_reads()
    }

    pub(super) fn rt_scheduled_idle_reads(&mut self) -> Result<(), ArmDriverError> {
        let now = self.clock_now();
        let Some(slot) = self.rt.schedule.claim(now, Lane::Transition) else {
            return Ok(());
        };
        let fence = self.rt_scheduled_fence(false);
        let group_count = self.servo_ids.len().div_ceil(3);
        let remaining = self.rt.authority.idle_torque_reads;
        if (remaining > 0 || self.rt.next_torque_poll.is_none_or(|at| now >= at))
            && self.rt_grouped_verify(&slot, self.axis_mask(), &fence, None)?
        {
            if remaining == 0 {
                self.rt.next_torque_poll = Some(now + super::rt::SCHEDULED_TORQUE_POLL);
                self.rt.authority.idle_torque_reads = group_count * 2 - 1;
            } else {
                self.rt.authority.idle_torque_reads -= 1;
            }
            if self.rt.pending() {
                return Ok(());
            }
        }
        self.rt_scheduled_rest_round(&slot, &fence, None, true);
        Ok(())
    }

    pub(super) fn rt_scheduled_rest_round(
        &mut self,
        slot: &Slot,
        fence: &TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
        include_gripper: bool,
    ) -> bool {
        let envelope = self.scheduled_rest_envelope;
        let mut ids = [0; crate::rt_core::mailbox::MAX_DOF];
        let mut len = 0;
        for (axis, &id) in self.servo_ids.iter().enumerate() {
            if include_gripper || envelope.is_some_and(|env| env.is_arm_joint(axis)) {
                ids[len] = id;
                len += 1;
            }
        }
        if len == 0 {
            return false;
        }
        let track_all_axis_round = include_gripper && len == self.servo_ids.len();
        let mut started_any = false;
        let mut seen_mask = 0u64;
        let mut all_valid = true;
        // Distinct releases must each supply a complete arm sample. Each
        // exchange closes before the next intake under the same slot budget.
        self.rest_evidence.start_round();
        for group in ids[..len].chunks(3) {
            let sources = FenceSources {
                abort_flag: self.abort_flag.as_deref(),
                estop_state: self.estop_state.as_deref(),
                estop_gate: self.estop_gate.as_ref(),
                client_park_gens: park,
                ..FenceSources::default()
            };
            let read = slot.ancillary_group(&mut self.line, group, &sources, fence);
            if let Some(read) = &read {
                if !matches!(read.tx.tx, super::line_types::Tx::NotSent(_)) {
                    started_any = true;
                }
                self.rt_scheduled_read(read, TorqueSampleSource::AncillaryRead, false, Some(slot.index));
                if track_all_axis_round {
                    let now = self.clock_now();
                    for frame in read.frames.as_slice() {
                        if frame.attributed && !frame.late && frame.error == 0 {
                            if let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) {
                                let fresh = self.last_feedback_instant[axis].is_some_and(|at| {
                                    at <= now
                                        && now.saturating_duration_since(at)
                                            <= crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE
                                });
                                if fresh && self.cached_states[axis].position.is_finite() {
                                    seen_mask |= 1 << axis;
                                } else {
                                    all_valid = false;
                                }
                            }
                        }
                    }
                }
            }
            if !read.is_some_and(|read| read.complete()) {
                self.rest_evidence.invalidate();
                if track_all_axis_round && started_any {
                    self.rt.feedback_rounds.rounds_failed =
                        self.rt.feedback_rounds.rounds_failed.wrapping_add(1);
                    self.rt.feedback_rounds.last_failure_at = Some(self.clock_now());
                }
                return false;
            }
        }
        if track_all_axis_round {
            if all_valid && seen_mask == self.axis_mask() {
                self.rt.feedback_rounds.rounds_complete =
                    self.rt.feedback_rounds.rounds_complete.wrapping_add(1);
            } else {
                self.rt.feedback_rounds.rounds_failed =
                    self.rt.feedback_rounds.rounds_failed.wrapping_add(1);
                self.rt.feedback_rounds.last_failure_at = Some(self.clock_now());
                return false;
            }
        }
        true
    }

    pub(super) fn rt_scheduled_verify(
        &mut self,
        requested: u64,
        fence: TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
    ) -> Result<bool, ArmDriverError> {
        let now = self.clock_now();
        let Some(slot) = self.rt.schedule.claim(now, Lane::Transition) else {
            return Ok(false);
        };
        self.rt_grouped_verify(&slot, requested, &fence, park)
    }

    pub(super) fn rt_grouped_verify(
        &mut self,
        slot: &Slot,
        requested: u64,
        fence: &TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
    ) -> Result<bool, ArmDriverError> {
        if self.line.is_quarantined() {
            return Ok(false);
        }
        let now = self.clock_now();
        let Some(len) = self.rt.sequence.next_grouped_len(now) else {
            return Ok(false);
        };
        let groups = self.servo_ids.len().div_ceil(3);
        let mut group = self.rt.authority.torque_group;
        let mut mask;
        for _ in 0..groups {
            mask = requested & (0b111 << (group * 3));
            if mask == 0 {
                group = (group + 1) % groups;
                continue;
            }
            let mut ids = [0_u8; 3];
            let mut count = 0;
            for (axis, &id) in self.servo_ids.iter().enumerate() {
                if mask & (1 << axis) != 0 {
                    ids[count] = id;
                    count += 1;
                }
            }
            let sources = FenceSources {
                abort_flag: self.abort_flag.as_deref(),
                estop_state: self.estop_state.as_deref(),
                estop_gate: self.estop_gate.as_ref(),
                client_park_gens: park,
                current_lease_gen: None,
            };
            let before = self.line.usage().1;
            let Some(read) =
                slot.maintenance_read(&mut self.line, &ids[..count], Some(len), &sources, fence)
            else {
                return Ok(false);
            };
            if before == self.line.usage().1 {
                return Ok(false);
            }
            self.rt.authority.torque_group = (group + 1) % groups;
            if self.rt.sequence.attempt(read.tx.started_at, mask) != Some(len) {
                return Err(ArmDriverError::ProtocolStatic(
                    "FEETECH_TORQUE_SEQUENCE_MISMATCH",
                ));
            }
            for frame in read
                .frames
                .as_slice()
                .iter()
                .filter(|frame| frame.attributed)
            {
                let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) else {
                    continue;
                };
                self.rt_observe_negative(axis, frame, TorqueSampleSource::TransitionVerify);
                self.motor_status[axis] = frame.error;
                if read.complete()
                    && !frame.late
                    && (frame.error == 0 || self.is_benign_gripper_overload(axis, frame.error))
                {
                    self.rt.sequence.record(
                        axis,
                        &frame.params[..usize::from(frame.params_len)],
                        read.tx.started_at,
                    );
                }
            }
            self.rt.sequence.finish_grouped();
            self.rt_publish_torque();
            return Ok(true);
        }
        Ok(false)
    }

    pub(super) fn rt_refresh_shutdown_hold_pose(
        &mut self,
        slot: &Slot,
        mask: u64,
        fence: &TxFence,
    ) -> u64 {
        let mut ids = [0; MAX_DOF];
        let mut count = 0;
        for (axis, &id) in self.servo_ids.iter().enumerate() {
            if mask & (1 << axis) != 0 {
                ids[count] = id;
                count += 1;
            }
        }
        if count == 0 {
            return 0;
        }
        let sources = FenceSources {
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            ..FenceSources::default()
        };
        let Some(read) = slot.maintenance_read(&mut self.line, &ids[..count], None, &sources, fence) else {
            return 0;
        };
        let (_, positive) = self.rt_scheduled_read(&read, TorqueSampleSource::PoseRead, false, None);
        if read.complete() { positive } else { 0 }
    }

    fn rt_scheduled_batch(
        &mut self,
        output: Option<(u64, &[JointTarget], bool, &mut HoldPassReport)>,
    ) -> Result<u64, ArmDriverError> {
        let now = self.clock_now();
        let Some(slot) = self.rt.schedule.claim(now, Lane::Ordinary) else { return Ok(0) };
        let all = self.axis_mask();
        let motion = output.as_ref().is_some_and(|(_, _, hold, _)| !hold);
        // While Motion is suspended, owner Hold omits isolated axes and cannot
        // authorize a probe or apply a pending membership change.
        let probe_allowed = output.as_ref().is_some_and(|(requested, _, hold, _)| {
            *hold && requested & self.rt.authority.isolated != 0
        });
        if let Some((readmit, _)) = self.rt.authority.readmit.take()
            .filter(|&(_, next_release)| slot.index == next_release && probe_allowed)
        {
            let isolated = self.rt.authority.isolated & !readmit;
            self.rt.authority.set_isolation(isolated);
        }
        let probe = probe_allowed && (slot.index / 2).is_multiple_of(RECOVERY_PROBE_PERIOD);
        let membership = if probe {
            all
        } else {
            all & !self.rt.authority.isolated
        };
        let mut ids = [0_u8; MAX_DOF];
        let mut n = 0;
        for (axis, &id) in self.servo_ids.iter().enumerate() {
            if membership & (1 << axis) != 0 {
                ids[n] = id;
                n += 1;
            }
        }
        let ids = &ids[..n];
        if ids.is_empty() {
            return Ok(0);
        }
        let fence = self.rt_scheduled_fence(motion);
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(), estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(), ..FenceSources::default()
        };
        let Some(authority) = slot.authority(&mut self.line, ids, &sources, &fence) else {
            return Ok(0);
        };
        let source = if probe {
            TorqueSampleSource::DiagnosticProbe
        } else {
            TorqueSampleSource::AuthorityRead
        };
        let retired = motion
            && self
                .last_enable_confirmed
                .iter()
                .flatten()
                .any(|at| self.clock_now() >= *at + AUTHORITY_AGE);
        if retired {
            self.rt_expire_authority();
        }
        let (replied, enabled) = self.rt_scheduled_read(&authority, source, !retired, None);
        if !probe {
            self.rt
                .authority
                .observe_membership(membership, replied, &authority);
        }
        if authority.tx.overran_deadline
            || authority.closure.is_none_or(|c| {
                matches!(
                    c.outcome,
                    ClosureOutcome::Quarantined(_) | ClosureOutcome::NoActiveExchange
                )
            })
        {
            return Ok(0);
        }
        // A known silent member cannot complete another full attribution
        // window in the time left after an authority miss at Q + 15 ms.
        if authority.closure.is_some_and(|c| c.missing_mask != 0) {
            return Ok(0);
        }
        let goal_start = (!retired).then(|| slot.goal_start(&authority)).flatten();
        if goal_start.is_none() && self.rt_enable_monitor_active(self.clock_now()) {
            // A late authority reply leaves no output opportunity. Avoid
            // starting a truncated pose exchange that would quarantine the
            // next release's standalone ancillary position read.
            return Ok(0);
        }
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(), estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(), ..FenceSources::default()
        };
        let Some(pose) = slot.pose(&mut self.line, ids, goal_start, &sources, &fence) else {
            return Ok(0);
        };
        let (_, posed) = self.rt_scheduled_read(&pose, TorqueSampleSource::PoseRead, false, None);
        if self.rt_goal_protection_pending() {
            // Keep the typed fault for post-output service, which enters SAFE-HOLD.
            self.rt_attempt_goal_protection(slot.cutoff);
            return Ok(0);
        }
        let allowed = enabled & posed & !self.position_inhibit_mask();
        if probe {
            if goal_start.is_some() && pose.complete() && allowed == all {
                self.rt.authority.readmit =
                    Some((self.rt.authority.isolated, slot.index.saturating_add(2)));
            }
            return Ok(0);
        }
        let (Some(start), Some((requested, targets, hold, report))) = (goal_start, output) else {
            return Ok(0);
        };
        if !pose.complete() || (!hold && (requested != all || allowed != all)) {
            return Ok(0);
        }
        let mut positions = [(0, 0); MAX_DOF];
        let mut count = 0;
        let mut mask = 0;
        for (axis, target) in targets.iter().enumerate() {
            let bit = 1 << axis;
            if allowed & requested & bit == 0 {
                continue;
            }
            let position = if hold && !target.position.is_finite() {
                self.cached_states[axis].position
            } else {
                target.position
            };
            match self.rt_position(axis, position) {
                Ok(raw) => {
                    positions[count] = (self.servo_ids[axis], raw);
                    count += 1;
                    mask |= bit;
                    report.joint_status[axis] = JointHoldStatus::Queued;
                }
                Err(_) if hold => {
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback
                }
                Err(err) => return Err(err),
            }
        }
        if mask == 0 {
            return Ok(0);
        }
        self.check_feetech_goal(&positions[..count])?;
        let class = if hold { TxClass::Hold } else { TxClass::Motion };
        let mut packet = std::mem::take(&mut self.hold_sync_pkt_buf);
        let built = crate::protocol::feetech::write_sync_write_positions_into(
            &positions[..count],
            &mut packet,
        );
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(), estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(), ..FenceSources::default()
        };
        let result = if built.is_ok() {
            slot.write(
                &mut self.line,
                Goal {
                    class,
                    packet: &packet,
                    fence,
                },
                start,
                &sources,
            )
        } else {
            None
        };
        self.hold_sync_pkt_buf = packet;
        built.map_err(|_| ArmDriverError::ProtocolStatic("FEETECH_GOAL_PACKET_INVALID"))?;
        let proof = result
            .as_ref()
            .and_then(|result| self.rt.authority.observe_write(result));
        if let Some(result) = &result {
            if let Tx::Proven { at } | Tx::Unproven { at } = result.tx.tx {
                self.rt_record_goal_write(class, &positions[..count], mask, at, proof.is_some());
            }
        }
        if hold {
            let attempted = result.as_ref().is_some_and(|result| {
                !matches!(
                    result.tx.tx,
                    Tx::NotSent(super::line_types::TxRefusal::Fence)
                )
            });
            let now = self.clock_now();
            let mut stalled = 0;
            for (axis, at) in self.rt.authority.hold_stall.iter_mut().enumerate() {
                if mask & (1 << axis) == 0 || proof.is_some() {
                    *at = None;
                } else if attempted
                    && now.saturating_duration_since(*at.get_or_insert(now)) >= super::rt::STALL
                {
                    stalled += 1;
                    report.joint_status[axis] = JointHoldStatus::UnheldTxFailed;
                }
            }
            if stalled != 0 {
                report.outcome = TxBatchOutcome::Expired {
                    dropped: stalled,
                    pending: (requested & !mask).count_ones() as usize + count - stalled,
                };
            }
        }
        if proof.is_some() {
            report.sent_any = true;
            for axis in 0..report.dof {
                if mask & (1 << axis) != 0 {
                    report.joint_status[axis] = JointHoldStatus::Held;
                }
            }
            if !hold {
                self.rt.target_sent = mask;
            }
            Ok(mask)
        } else {
            Ok(0)
        }
    }
}
