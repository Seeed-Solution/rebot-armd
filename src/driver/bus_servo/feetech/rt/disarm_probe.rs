//! Read-only hardware disarm probe for Feetech RT drivers.

use std::time::{Duration, Instant};

use crate::driver::common::feedback::FEEDBACK_MAX_AGE;
use crate::model::TorqueSampleSource;
use crate::transport::{BoundedIoError, Transport};

use super::super::line::{Line, MAX_PACKET};
use super::super::line_shapes::{
    ClosureOutcome, ExchangeKind, PumpBudget, TxRequest, MAX_TRANSITION_GROUP_IDS,
};
use super::super::line_types::{FenceSources, RxFrame, RxSinkBuf, Tx, TxClass, TxFence, TxRefusal};
use super::super::schedule::READ_WINDOW;
use super::*;

const PROBE_EXCHANGE_BUDGET: Duration = Duration::from_millis(18);
/// Inter-exchange sleep slice (`<= 2 ms`) matching `PROBE_WAIT_SLICE` so `std::thread::sleep`
/// never overshoots a concurrent `ProcessExit` live deadline by more than one slice.
const PROBE_WAIT_STEP: Duration = Duration::from_millis(2);
const PROBE_INTAKE_TIME: Duration = Duration::from_micros(500);
const PROBE_INTAKE_PROBES: u16 = 4;
const PROBE_READ_PROBES: u16 = 17;
const PROBE_TX_WINDOW: Duration = Duration::from_micros(2500);
const PROBE_CLOSE_RESERVE: Duration = Duration::from_micros(500);
/// Per-`ppoll` / per-sleep slice cap (`<= 2 ms`). Residual overshoot of a concurrent `ProcessExit`
/// live deadline by at most one `<= 2 ms` slice is accepted (`ProcessExit` budgets are `>= 80 ms`).
const PROBE_WAIT_SLICE: Duration = Duration::from_millis(2);
const PROBE_FAIL_ZERO_BUDGET: u8 = 1;
const PROBE_FAIL_DEADLINE: u8 = 2;
const PROBE_FAIL_ENERGIZED_OR_FAULT: u8 = 3;
const PROBE_FAIL_ADVERSE_POS: u8 = 4;

enum StepOutcome { Continue, Sleep, AbortFail }

#[allow(clippy::large_enum_variant)]
enum ExchangeOutcome {
    Completed { frames: RxSinkBuf, started_at: Instant, group_mask: u64, complete: bool, negative_axes: u64 },
    FailedTx { group_mask: u64 },
    Step(StepOutcome),
}

#[derive(Clone, Copy)]
struct ProbeDeadline<'a> {
    drv: Instant,
    hard_wall: Instant,
    live_wall: &'a dyn Fn() -> Instant,
}

impl ProbeDeadline<'_> {
    #[inline]
    fn eff_wall(self) -> Instant { self.hard_wall.min((self.live_wall)()) }
    #[inline]
    fn wall_rem(self) -> Duration { self.eff_wall().saturating_duration_since(Instant::now()) }
    #[inline]
    fn has_budget(self, drv_now: Instant) -> bool { drv_now < self.drv && Instant::now() < self.eff_wall() }
    #[inline]
    fn within(self, drv_now: Instant) -> bool { drv_now <= self.drv && Instant::now() <= self.eff_wall() }
    #[inline]
    fn clamp_cutoff(self, drv_now: Instant, cap: Duration) -> Option<Instant> {
        let rem = self.drv.saturating_duration_since(drv_now).min(self.wall_rem()).min(cap);
        (!rem.is_zero()).then(|| drv_now + rem)
    }
}

struct ProbeExchangeGuard<'a, T: Transport> {
    line: &'a mut Line<T>,
    sequence: &'a mut TorqueSequence,
    sequence_open: bool,
}

impl<'a, T: Transport> ProbeExchangeGuard<'a, T> {
    fn begin(line: &'a mut Line<T>, sequence: &'a mut TorqueSequence, cutoff: Instant) -> Self {
        line.begin_release(ReleaseIo {
            release_seq: 0, tx_cutoff: cutoff, rx_remaining: MAX_RX, tx_remaining: MAX_TX,
        });
        Self { line, sequence, sequence_open: false }
    }
}

impl<T: Transport> Drop for ProbeExchangeGuard<'_, T> {
    fn drop(&mut self) {
        if self.sequence_open {
            self.sequence.abort();
            self.sequence_open = false;
        }
        if self.line.has_exchange() { let _ = self.line.close_exchange(None); }
        let _ = self.line.end_release();
    }
}

fn select_group(requested: u64, n: usize, start_group: usize) -> Option<(usize, u64)> {
    let groups = n.div_ceil(MAX_TRANSITION_GROUP_IDS);
    if groups == 0 { return None; }
    let mut group = start_group % groups;
    for _ in 0..groups {
        let start = group * MAX_TRANSITION_GROUP_IDS;
        let count = n.saturating_sub(start).min(MAX_TRANSITION_GROUP_IDS);
        let mask = requested & (((1u64 << count) - 1) << start);
        if mask != 0 { return Some((group, mask)); }
        group = (group + 1) % groups;
    }
    None
}

fn build_group_ids(servo_ids: &[u8], group_mask: u64) -> ([u8; MAX_TRANSITION_GROUP_IDS], usize) {
    let mut ids = [0u8; MAX_TRANSITION_GROUP_IDS];
    let mut count = 0;
    for (axis, &id) in servo_ids.iter().enumerate() {
        if group_mask & (1 << axis) != 0 && count < MAX_TRANSITION_GROUP_IDS {
            ids[count] = id;
            count += 1;
        }
    }
    (ids, count)
}

fn probe_intake<T: Transport>(line: &mut Line<T>, dl: ProbeDeadline<'_>) -> bool {
    let now = line.clock_now();
    let Some(intake_dl) = dl.clamp_cutoff(now, PROBE_INTAKE_TIME) else { return false; };
    let mut frames = RxSinkBuf::new(now);
    line.pump_bounded(
        PumpBudget { max_probes: PROBE_INTAKE_PROBES, deadline: intake_dl, allow_bounded_wait: false },
        &mut frames,
        &mut || Instant::now() < dl.eff_wall(),
    )
    .is_ok_and(|out| out.saw_empty && !out.saw_surplus && !out.fenced)
        && !line.is_quarantined()
}

fn is_matching_frame(
    frame: &RxFrame, class: TxClass, kind: ExchangeKind, reg: u8, len: u8, started_at: Instant,
) -> bool {
    frame.attributed
        && frame.target_index.is_some()
        && frame.tx_class == Some(class)
        && frame.exchange_kind == Some(kind)
        && frame.request_register == Some(reg)
        && frame.params_len == len
        && frame.req_started_at == Some(started_at)
}

impl<T: Transport> FeetechArmDriver<T> {
    /// Bounded read-only hardware disarm probe for Feetech RT drivers.
    ///
    /// Waits for bus replies and inter-exchange cooldowns in `<= 2 ms` (`PROBE_WAIT_SLICE`)
    /// slices and re-checks `live_deadline` between slices. Residual overshoot of a concurrent
    /// `ProcessExit` live deadline by at most one `<= 2 ms` slice is accepted because
    /// `ProcessExit` budgets are `>= 80 ms`.
    pub(in crate::driver::bus_servo) fn rt_probe_hardware_disarmed_until(
        &mut self,
        wall_deadline: Instant,
        live_deadline: &dyn Fn() -> Instant,
    ) -> bool {
        let n = self.servo_ids.len();
        if !self.rt.active || !self.rt_available() || n == 0 || n > MAX_DOF
            || self.torque_enable_commanded || self.pending_disable.is_some()
            || self.disable_dispatched_mask != 0 || self.rt.enable_dispatched
            || self.rt.transition.is_some() || self.rt.safe_hold_release_affected != 0
            || self.rt.enable_survey.is_some() || self.rt_goal_protection_pending()
        {
            return false;
        }
        self.rt.last_disarm_probe_failure = None;
        let now_wall = Instant::now();
        let eff_wall = wall_deadline.min(live_deadline());
        let budget = eff_wall.saturating_duration_since(now_wall).min(SHUTDOWN_DISARM_PROOF_WINDOW);
        if budget.is_zero() {
            self.rt.last_disarm_probe_failure = Some((PROBE_FAIL_ZERO_BUDGET, self.axis_mask()));
            return false;
        }
        if self.line.is_in_release() {
            // Never clobber an active RT control release; fail closed so scheduled/deferred
            // shutdown keeps owning bus I/O without returning cached telemetry as fresh proof.
            return false;
        }
        let dl = ProbeDeadline {
            drv: self.clock_now() + budget,
            hard_wall: now_wall + budget,
            live_wall: live_deadline,
        };

        self.line.set_echo_mode(EchoMode::from_option(self.tx_echo));
        self.line.set_hold_owed(false);
        if self.rt.read_active { self.rt_cancel_read(); }
        if self.line.has_exchange() { let _ = self.line.close_exchange(Some(self.clock_now())); }
        if self.line.has_pending_write_close() { let _ = self.line.close_write(Some(self.clock_now())); }

        let (mut torque_group, mut pos_group) = (0usize, 0usize);
        let mut committed_probe_reads = [0u8; MAX_DOF];

        while dl.has_budget(self.clock_now()) {
            if self.probe_disarm_proven(&committed_probe_reads[..n], dl) { return true; }
            if self.line.is_quarantined() {
                if let Some(cutoff) = dl.clamp_cutoff(self.clock_now(), PROBE_EXCHANGE_BUDGET) {
                    let guard = ProbeExchangeGuard::begin(&mut self.line, &mut self.rt.sequence, cutoff);
                    let _ = probe_intake(guard.line, dl);
                }
                if self.line.is_quarantined() {
                    self.probe_sleep_step(dl);
                    continue;
                }
            }
            let now = self.clock_now();
            let mut missing_torque_mask = 0u64;
            for axis in 0..n {
                if committed_probe_reads[axis] < 2 || !self.rt_torque_verified(axis, TorqueReg::Off, now) {
                    missing_torque_mask |= 1 << axis;
                }
            }
            let feedback_valid = self.is_feedback_valid();
            let outcome = if missing_torque_mask != 0 {
                if let Some(len) = self.rt.sequence.next_grouped_len(now) {
                    self.probe_torque_step(missing_torque_mask, len, &mut torque_group, &mut committed_probe_reads, dl)
                } else if !feedback_valid {
                    self.probe_position_step(&mut pos_group, dl)
                } else {
                    StepOutcome::Sleep
                }
            } else if !feedback_valid {
                self.probe_position_step(&mut pos_group, dl)
            } else if self.probe_disarm_proven(&committed_probe_reads[..n], dl) {
                return true;
            } else {
                StepOutcome::Sleep
            };
            match outcome {
                StepOutcome::AbortFail => return false,
                StepOutcome::Sleep => self.probe_sleep_step(dl),
                StepOutcome::Continue => {}
            }
        }

        if self.probe_disarm_proven(&committed_probe_reads[..n], dl) { return true; }
        self.rt.last_disarm_probe_failure = Some((PROBE_FAIL_DEADLINE, self.axis_mask()));
        false
    }

    fn probe_disarm_proven(&self, committed_probe_reads: &[u8], dl: ProbeDeadline<'_>) -> bool {
        committed_probe_reads.iter().all(|&reads| reads >= 2)
            && self.is_hardware_disarmed_confirmed()
            && dl.within(self.clock_now())
    }

    fn probe_sleep_step(&self, dl: ProbeDeadline<'_>) {
        let step = dl.drv.saturating_duration_since(self.clock_now()).min(dl.wall_rem()).min(PROBE_WAIT_STEP);
        if !step.is_zero() { self.clock_sleep(step); }
    }

    #[allow(clippy::too_many_arguments)]
    fn run_probe_exchange(
        &mut self, class: TxClass, reg: u8, read_len: u8,
        requested_mask: u64, group_cursor: &mut usize, dl: ProbeDeadline<'_>,
    ) -> ExchangeOutcome {
        let n = self.servo_ids.len();
        let groups = n.div_ceil(MAX_TRANSITION_GROUP_IDS);
        let Some((group, group_mask)) = select_group(requested_mask, n, *group_cursor) else {
            return ExchangeOutcome::Step(StepOutcome::Continue);
        };
        let (ids, count) = build_group_ids(&self.servo_ids, group_mask);
        let mut packet = [0u8; MAX_PACKET];
        let Ok(pkt_len) = feetech::write_sync_read_slice(&ids[..count], reg, read_len, &mut packet) else {
            return ExchangeOutcome::Step(StepOutcome::AbortFail);
        };
        let Some(init_cutoff) = dl.clamp_cutoff(self.clock_now(), PROBE_EXCHANGE_BUDGET) else {
            return ExchangeOutcome::Step(StepOutcome::Continue);
        };
        let is_torque = class == TxClass::TorqueRead;
        let mut guard = ProbeExchangeGuard::begin(&mut self.line, &mut self.rt.sequence, init_cutoff);
        if !probe_intake(guard.line, dl) { return ExchangeOutcome::Step(StepOutcome::Sleep); }
        if Instant::now() >= dl.eff_wall() { return ExchangeOutcome::Step(StepOutcome::Continue); }
        let now = guard.line.clock_now();
        let Some(exchange_cutoff) = dl.clamp_cutoff(now, PROBE_EXCHANGE_BUDGET) else {
            return ExchangeOutcome::Step(StepOutcome::Continue);
        };
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            ..FenceSources::default()
        };
        let fence = TxFence { authority_deadline: Some(exchange_cutoff), ..TxFence::NONE };
        let tx = guard.line.tx_exchange(
            TxRequest {
                class, expect_reply: true,
                tx_deadline: (now + PROBE_TX_WINDOW).min(exchange_cutoff),
                close_deadline: Some(exchange_cutoff),
                positive_window: None, reply_window: Some(READ_WINDOW),
                min_close_reserve: PROBE_CLOSE_RESERVE,
            },
            &packet[..pkt_len], &fence, &sources,
        );
        match tx.tx {
            Tx::Proven { .. } if !tx.overran_closure => {
                *group_cursor = (group + 1) % groups;
                if is_torque {
                    if guard.sequence.attempt(tx.started_at, group_mask) != Some(read_len) {
                        guard.sequence.abort();
                        return ExchangeOutcome::Step(StepOutcome::AbortFail);
                    }
                    guard.sequence_open = true;
                }
                let mut frames = RxSinkBuf::new(guard.line.clock_now());
                let mut pumped = Ok(Default::default());
                while guard.line.has_exchange()
                    && guard.line.clock_now() < exchange_cutoff
                    && Instant::now() < dl.eff_wall()
                {
                    pumped = guard.line.pump_bounded_sliced(
                        PumpBudget { max_probes: PROBE_READ_PROBES, deadline: exchange_cutoff, allow_bounded_wait: true },
                        PROBE_WAIT_SLICE,
                        &mut frames,
                        &mut || Instant::now() < dl.eff_wall(),
                    );
                    match &pumped {
                        Ok(out) if out.saw_empty || out.fenced || out.budget_exhausted => break,
                        Ok(_) => {}
                        Err(_) => break,
                    }
                }
                let closure = guard.line.close_exchange(Some(exchange_cutoff));
                let complete = pumped.is_ok()
                    && !tx.overran_deadline && !tx.overran_closure
                    && closure.outcome == ClosureOutcome::CleanComplete;
                let mut negative_axes = 0u64;
                if is_torque {
                    let gripper_index = self.gripper_index;
                    for frame in frames.as_slice() {
                        if !is_matching_frame(frame, TxClass::TorqueRead, ExchangeKind::TorqueRead, feetech::REG_TORQUE_ENABLE, read_len, tx.started_at) {
                            continue;
                        }
                        let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) else { continue; };
                        self.motor_status[axis] = frame.error;
                        let raw = frame.params[0];
                        let adverse = frame.error != 0 && !(gripper_index == Some(axis) && frame.error == 0x20);
                        if raw != 0 || adverse {
                            negative_axes |= 1 << axis;
                            if raw == 1 {
                                guard.sequence.record(axis, &frame.params[..usize::from(read_len)], tx.started_at);
                            }
                        } else if complete && !frame.late {
                            guard.sequence.record(axis, &frame.params[..usize::from(read_len)], tx.started_at);
                        }
                    }
                    guard.sequence_open = false;
                    guard.sequence.finish_grouped();
                }
                drop(guard);
                ExchangeOutcome::Completed { frames, started_at: tx.started_at, group_mask, complete, negative_axes }
            }
            Tx::Proven { .. } | Tx::Unproven { .. } => {
                *group_cursor = (group + 1) % groups;
                if is_torque {
                    let _ = guard.sequence.attempt(tx.started_at, group_mask);
                    guard.sequence.abort();
                }
                ExchangeOutcome::FailedTx { group_mask }
            }
            Tx::NotSent(TxRefusal::Io(BoundedIoError::Unsupported)) => ExchangeOutcome::Step(StepOutcome::AbortFail),
            Tx::NotSent(_) => ExchangeOutcome::Step(StepOutcome::Sleep),
        }
    }

    fn probe_torque_step(
        &mut self, missing_torque_mask: u64, len: u8,
        torque_group: &mut usize, committed_probe_reads: &mut [u8; MAX_DOF], dl: ProbeDeadline<'_>,
    ) -> StepOutcome {
        let n = self.servo_ids.len();
        let mut before_seq = [0u64; MAX_DOF];
        for (axis, slot) in before_seq.iter_mut().enumerate().take(n) {
            *slot = self.rt.sequence.evidence(axis).request_seq;
        }
        match self.run_probe_exchange(TxClass::TorqueRead, feetech::REG_TORQUE_ENABLE, len, missing_torque_mask, torque_group, dl) {
            ExchangeOutcome::Completed { frames, started_at, group_mask, negative_axes, .. } => {
                for frame in frames.as_slice() {
                    if is_matching_frame(frame, TxClass::TorqueRead, ExchangeKind::TorqueRead, feetech::REG_TORQUE_ENABLE, len, started_at) {
                        if let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) {
                            self.rt_observe_negative(axis, frame, TorqueSampleSource::TransitionVerify);
                        }
                    }
                }
                if negative_axes != 0 {
                    self.invalidate_probe_axes(negative_axes, false);
                    self.publish_probe_off_only();
                    self.rt.last_disarm_probe_failure = Some((PROBE_FAIL_ENERGIZED_OR_FAULT, negative_axes));
                    return StepOutcome::AbortFail;
                }
                for (axis, &prev_seq) in before_seq.iter().enumerate().take(n) {
                    if group_mask & (1 << axis) == 0 { continue; }
                    let ev = self.rt.sequence.evidence(axis);
                    if ev.reads == 0 || ev.state != TorqueReg::Off || ev.request_seq <= ev.last_torque_tx_seq {
                        committed_probe_reads[axis] = 0;
                    } else if ev.request_seq > prev_seq && (committed_probe_reads[axis] == 0 || ev.reads >= 2) {
                        committed_probe_reads[axis] = committed_probe_reads[axis].saturating_add(1).min(2);
                    }
                }
                self.publish_probe_off_only();
                StepOutcome::Continue
            }
            ExchangeOutcome::FailedTx { group_mask } => {
                for (axis, slot) in committed_probe_reads.iter_mut().enumerate().take(n) {
                    if group_mask & (1 << axis) != 0 { *slot = 0; }
                }
                StepOutcome::Continue
            }
            ExchangeOutcome::Step(outcome) => outcome,
        }
    }

    fn invalidate_probe_axes(&mut self, mask: u64, clear_feedback: bool) {
        self.rt.sequence.invalidate(mask);
        for axis in 0..self.servo_ids.len() {
            if mask & (1 << axis) != 0 {
                if clear_feedback { self.last_feedback_instant[axis] = None; }
                self.reported_enable[axis] = None;
                self.last_enable_confirmed[axis] = None;
                self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Unverified;
            }
        }
    }

    fn publish_probe_off_only(&mut self) {
        for axis in 0..self.servo_ids.len() {
            let e = self.rt.sequence.evidence(axis);
            if e.state == TorqueReg::Off && e.reads >= 2 && e.request_seq > e.last_torque_tx_seq {
                if let Some(at) = e.at {
                    if self.last_enable_confirmed[axis] != Some(at) {
                        self.record_reported_enable(axis, 0, at);
                    }
                    self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Unverified;
                }
            }
        }
    }

    fn probe_position_step(&mut self, pos_group: &mut usize, dl: ProbeDeadline<'_>) -> StepOutcome {
        let mut stale_pos_mask = 0u64;
        for axis in 0..self.servo_ids.len() {
            if self.last_feedback_instant[axis].is_none_or(|t| self.elapsed_since(t) > FEEDBACK_MAX_AGE) {
                stale_pos_mask |= 1 << axis;
            }
        }
        match self.run_probe_exchange(TxClass::AncillaryRead, feetech::REG_PRESENT_POSITION, 8, stale_pos_mask, pos_group, dl) {
            ExchangeOutcome::Completed { frames, started_at, complete, .. } => {
                self.apply_probe_pos_frames(&frames, started_at, complete)
            }
            ExchangeOutcome::FailedTx { .. } => StepOutcome::Continue,
            ExchangeOutcome::Step(outcome) => outcome,
        }
    }

    fn apply_probe_pos_frames(&mut self, frames: &RxSinkBuf, started_at: Instant, complete: bool) -> StepOutcome {
        let default_calib = feetech::FeetechJointCalib::default();
        let mut adverse_pos_axes = 0u64;
        for frame in frames.as_slice() {
            if !is_matching_frame(frame, TxClass::AncillaryRead, ExchangeKind::AncillaryRead, feetech::REG_PRESENT_POSITION, 8, started_at) {
                continue;
            }
            let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) else { continue; };
            self.rt_observe_negative(axis, frame, TorqueSampleSource::AncillaryRead);
            self.motor_status[axis] |= frame.error;
            if frame.error != 0 && !self.is_benign_gripper_overload(axis, frame.error) {
                adverse_pos_axes |= 1 << axis;
                continue;
            }
            if !complete || frame.late || started_at > self.clock_now() { continue; }
            let pos_steps = feetech::decode_present_position(u16::from_le_bytes([frame.params[0], frame.params[1]]));
            let calib = self.config.joints.get(axis).unwrap_or(&default_calib);
            let pos_rad = calib.steps_to_rad(pos_steps);
            let raw_vel = feetech::raw_speed_to_rad_s(u16::from_le_bytes([frame.params[2], frame.params[3]]));
            let vel = if calib.drive_mode_invert { -raw_vel } else { raw_vel };
            let raw_load = feetech::raw_load_to_fraction(u16::from_le_bytes([frame.params[4], frame.params[5]]));
            let load = if calib.drive_mode_invert { -raw_load } else { raw_load };
            if !pos_rad.is_finite() || !vel.is_finite() || !load.is_finite() {
                adverse_pos_axes |= 1 << axis;
                continue;
            }
            let temp = self.filtered_temperature(axis, frame.params[7], started_at);
            if self.last_feedback_instant[axis].is_none_or(|prev| started_at.saturating_duration_since(prev) > STOPPED_DISABLE_FEEDBACK_MAX_AGE) {
                self.feedback_continuity_epoch[axis] = self.feedback_continuity_epoch[axis].wrapping_add(1);
            }
            self.cached_raw_steps[axis] = pos_steps;
            self.cached_states[axis] = JointState { position: pos_rad, velocity: vel, torque: 0.0, temperature: temp };
            self.cached_loads[axis] = load;
            self.last_feedback_instant[axis] = Some(started_at);
            if let Some(slot) = self.last_feedback_rx_instant.get_mut(axis) { *slot = Some(frame.rx_at); }
            self.feedback_seq[axis] = self.feedback_seq[axis].wrapping_add(1);
        }
        if adverse_pos_axes != 0 {
            self.invalidate_probe_axes(adverse_pos_axes, true);
            self.rt.last_disarm_probe_failure = Some((PROBE_FAIL_ADVERSE_POS, adverse_pos_axes));
            return StepOutcome::AbortFail;
        }
        StepOutcome::Continue
    }
}

#[cfg(test)]
#[path = "disarm_probe_tests.rs"]
mod tests;
