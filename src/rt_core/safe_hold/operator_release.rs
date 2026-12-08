use super::*;
use crate::auth::OperatorGrant;
use crate::driver::{
    ArmDriverError, RestPoseGateStatus, TorqueOutcome, STOPPED_DISABLE_REQUEST_LIFETIME,
};
use std::cell::UnsafeCell;

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum OperatorReleaseStatus {
    Idle,
    Pending,
    Confirmed,
    Closed,
    OffRest,
    StaleFeedback,
    BusLoss,
    WriterHung,
    EstopLatched,
    Unavailable,
    AuthRequired,
    DisableUnconfirmed,
    HoldCadence,
}

impl OperatorReleaseStatus {
    pub(crate) fn refusal(self) -> &'static str {
        match self {
            Self::Pending => "busy",
            Self::OffRest => "off_rest",
            Self::StaleFeedback => "stale_feedback",
            Self::BusLoss => "bus_loss",
            Self::WriterHung => "writer_hung",
            Self::EstopLatched => "estop_latched",
            Self::AuthRequired => "auth_required",
            Self::DisableUnconfirmed => "disable_unconfirmed",
            Self::HoldCadence => "fashionstar_hold_cadence",
            _ => "unavailable",
        }
    }
}

pub(super) struct OperatorReleaseMailbox {
    status: AtomicU8,
    blocked_by_hold_cadence: AtomicBool,
    grant: UnsafeCell<OperatorGrant>,
    pub(crate) submitter: tokio::sync::Mutex<()>,
}

// Only the serialized submitter writes the grant, before publishing Pending.
// The owner copies it only while Pending and publishes a terminal status after its last read.
unsafe impl Sync for OperatorReleaseMailbox {}

impl OperatorReleaseMailbox {
    pub(super) fn new() -> Self {
        Self {
            status: AtomicU8::new(OperatorReleaseStatus::Idle as u8),
            blocked_by_hold_cadence: AtomicBool::new(false),
            grant: UnsafeCell::new(OperatorGrant::DENIED),
            submitter: tokio::sync::Mutex::new(()),
        }
    }

    fn status(&self) -> OperatorReleaseStatus {
        Self::decode(self.status.load(Ordering::Acquire))
    }

    fn decode(status: u8) -> OperatorReleaseStatus {
        use OperatorReleaseStatus::*;
        const STATES: [OperatorReleaseStatus; 13] = [
            Idle,
            Pending,
            Confirmed,
            Closed,
            OffRest,
            StaleFeedback,
            BusLoss,
            WriterHung,
            EstopLatched,
            Unavailable,
            AuthRequired,
            DisableUnconfirmed,
            HoldCadence,
        ];
        STATES[status as usize]
    }

    fn set_status(&self, status: OperatorReleaseStatus) {
        self.status.store(status as u8, Ordering::Release);
    }
}

impl SafeHoldControl {
    pub(super) fn mark_operator_release_blocked_by_hold_cadence(&self) {
        self.operator_release.blocked_by_hold_cadence.store(true, Ordering::Release);
    }

    pub(crate) fn operator_release_status(&self) -> OperatorReleaseStatus {
        self.operator_release.status()
    }

    pub(crate) fn submit_operator_release(
        &self,
        grant: OperatorGrant,
        _submitter: &tokio::sync::MutexGuard<'_, ()>,
    ) {
        debug_assert!(!matches!(
            self.operator_release.status(),
            OperatorReleaseStatus::Pending
                | OperatorReleaseStatus::Confirmed
                | OperatorReleaseStatus::Closed
                | OperatorReleaseStatus::DisableUnconfirmed
        ));
        // The serialized submitter observed that the owner is done reading the previous grant.
        unsafe {
            *self.operator_release.grant.get() = grant;
        }
        self.operator_release
            .set_status(OperatorReleaseStatus::Pending);
    }

    pub(crate) fn try_lock_operator_release(&self) -> Option<tokio::sync::MutexGuard<'_, ()>> {
        self.operator_release.submitter.try_lock().ok()
    }

    pub(crate) fn operator_release_confirmed(&self) -> bool {
        self.operator_release.status() == OperatorReleaseStatus::Confirmed
    }

    pub(crate) fn operator_release_closed(&self) -> bool {
        self.operator_release.status() == OperatorReleaseStatus::Closed
    }

    pub fn released_at_rest(&self) -> bool {
        self.is_exited() && self.operator_release_closed()
    }

    pub(crate) fn mark_operator_release_closed(&self) {
        self.mark_exited();
        self.operator_release
            .set_status(OperatorReleaseStatus::Closed);
    }

    pub(crate) fn operator_release_refusal(
        &self,
        estop: &EstopState,
        now: Instant,
    ) -> Option<OperatorReleaseStatus> {
        use OperatorReleaseStatus::*;
        match self.operator_release.status() {
            Pending | Confirmed | Closed => return Some(Pending),
            DisableUnconfirmed => return Some(DisableUnconfirmed),
            _ => {}
        }
        let sample = self.endpoint.latest();
        let fresh_sample =
            sample.filter(|s| now.saturating_duration_since(s.at) <= s.period * 2);
        let bus_loss_recovered = fresh_sample.is_some_and(|s| {
            s.bus_loss_off_valid_until.is_some_and(|exp| now < exp)
        });
        if let Some(refusal) = self.operator_release_common_refusal(estop, bus_loss_recovered) {
            return Some(refusal);
        }
        let Some(sample) = fresh_sample else {
            return Some(StaleFeedback);
        };
        if sample.rest_valid_until.is_some_and(|expires| now > expires) {
            return Some(StaleFeedback);
        }
        sample.release_refusal
    }

    fn operator_release_common_refusal(
        &self,
        estop: &EstopState,
        bus_loss_recovered: bool,
    ) -> Option<OperatorReleaseStatus> {
        use OperatorReleaseStatus::*;
        if self.operator_release.blocked_by_hold_cadence.load(Ordering::Acquire) {
            Some(HoldCadence)
        } else if self.progress.hung() {
            Some(WriterHung)
        } else if self.bus_loss_latched() && !bus_loss_recovered {
            Some(BusLoss)
        } else if estop.release_vetoed() {
            Some(EstopLatched)
        } else if self.is_exited() || self.process_exit_requested() || self.thermal_tripped() {
            Some(Unavailable)
        } else {
            None
        }
    }
}

fn check_rest(
    policy: &crate::model::RestingPosePolicy,
    rest: &[f32],
    dof: usize,
    arm_joints: usize,
    sample: &SafeHoldSample,
    now: Instant,
    required: u64,
) -> Option<OperatorReleaseStatus> {
    use OperatorReleaseStatus::*;
    let max_age =
        Duration::from_millis(policy.feedback_max_age_ms).min(STOPPED_DISABLE_FEEDBACK_MAX_AGE);
    let elapsed = now.saturating_duration_since(sample.at);
    if dof == 0
        || sample.dof != dof
        || (required == (1u64 << dof) - 1 && !sample.feedback_valid)
        || elapsed > sample.period * 2
        || sample.ages[..dof].iter().enumerate().any(|(axis, age)| {
            required & (1 << axis) != 0 && age.is_none_or(|age| age + elapsed > max_age)
        })
        || (!sample.capabilities.velocity_feedback && !sample.allow_position_only_rest)
    {
        return Some(StaleFeedback);
    }
    if !valid_rest_geometry(
        policy,
        rest,
        arm_joints,
        &sample.states[..dof],
        sample.capabilities.velocity_feedback,
        required,
    ) || (!policy.support_torque_limits.is_empty() && !sample.capabilities.torque_feedback)
        || policy
            .support_torque_limits
            .iter()
            .filter(|&&(axis, _)| {
                required
                    .checked_shr(axis as u32)
                    .is_some_and(|m| m & 1 != 0)
            })
            .any(|&(axis, max)| {
                sample.states[..dof]
                    .get(axis)
                    .is_none_or(|s| !s.torque.is_finite() || s.torque.abs() > max)
            })
        || policy
            .support_load_limits
            .iter()
            .filter(|&&(axis, _)| {
                required
                    .checked_shr(axis as u32)
                    .is_some_and(|m| m & 1 != 0)
            })
            .any(|&(axis, max)| {
                sample
                    .loads
                    .as_ref()
                    .and_then(|loads| loads[..dof].get(axis))
                    .is_none_or(|load| !load.is_finite() || load.abs() > max)
            })
    {
        return Some(OffRest);
    }
    None
}

fn valid_rest_geometry(
    policy: &crate::model::RestingPosePolicy,
    rest: &[f32],
    arm_joints: usize,
    states: &[JointState],
    velocity_feedback: bool,
    required: u64,
) -> bool {
    let positioned_axes = policy.position_tolerances.len().min(states.len());
    if arm_joints == 0 || positioned_axes < arm_joints || rest.len() < positioned_axes {
        return false;
    }
    let mut total_deviation = 0.0;
    for (axis, joint) in states.iter().enumerate() {
        if required & (1 << axis) == 0 {
            continue;
        }
        if !joint.position.is_finite()
            || (velocity_feedback
                && (!joint.velocity.is_finite()
                    || joint.velocity.abs() > policy.max_velocity_of(axis)))
        {
            return false;
        }
        if axis < positioned_axes {
            let deviation = (joint.position - rest[axis]).abs();
            if !deviation.is_finite() || deviation > policy.position_tolerances[axis] {
                return false;
            }
            total_deviation += deviation;
        }
    }
    total_deviation <= policy.max_total_deviation
}

struct BusLossRecoveryProof {
    last_failed_feedback_drv_at: Option<Instant>,
    round_baseline_seqs: [u64; MAX_DOF],
    round_baseline_poll_seq: u64,
    has_round_baseline: bool,
    partial_round_started_at: Option<Instant>,
    consecutive_full_rounds: u8,
    off_valid_until_drv: Option<Instant>,
    off_valid_until_owner: Option<Instant>,
}

impl BusLossRecoveryProof {
    fn new() -> Self {
        Self {
            last_failed_feedback_drv_at: None,
            round_baseline_seqs: [0; MAX_DOF],
            round_baseline_poll_seq: 0,
            has_round_baseline: false,
            partial_round_started_at: None,
            consecutive_full_rounds: 0,
            off_valid_until_drv: None,
            off_valid_until_owner: None,
        }
    }
}

pub(super) struct OperatorRelease {
    policy: Option<crate::model::RestingPosePolicy>,
    rest: [f32; MAX_DOF],
    dof: usize,
    arm_joints: usize,
    started_at: Option<Instant>,
    dispatch_started: Option<Instant>,
    bus_loss_recovery: BusLossRecoveryProof,
}

impl OperatorRelease {
    pub(super) fn from_config(config: &ArmConfig) -> Self {
        let mut rest = [f32::NAN; MAX_DOF];
        for (dst, src) in rest.iter_mut().zip(config.resting_positions()) {
            *dst = *src;
        }
        Self {
            policy: config.resting_pose.clone(),
            rest,
            dof: config.dof,
            arm_joints: config.resting_arm_joints(),
            started_at: None,
            dispatch_started: None,
            bus_loss_recovery: BusLossRecoveryProof::new(),
        }
    }

    pub(super) fn bus_loss_off_valid_until(&self) -> Option<Instant> {
        self.bus_loss_recovery.off_valid_until_owner
    }

    pub(super) fn clear_bus_loss_recovery(&mut self) {
        self.bus_loss_recovery.off_valid_until_drv = None;
        self.bus_loss_recovery.off_valid_until_owner = None;
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn observe_bus_loss_recovery(
        &mut self,
        drv: &dyn ArmDriver,
        ctrl: &SafeHoldControl,
        owner_now: Instant,
        all_bus_fresh: bool,
        rx_ok: bool,
        rx_exhausted: bool,
        rx_states: &[JointState],
        ages: &[Option<Duration>],
        sequences: &[u64],
    ) {
        let dof = self.dof.min(MAX_DOF);
        let max_age = self
            .policy
            .as_ref()
            .map_or(STOPPED_DISABLE_FEEDBACK_MAX_AGE, |p| {
                Duration::from_millis(p.feedback_max_age_ms).min(STOPPED_DISABLE_FEEDBACK_MAX_AGE)
            });
        let has_seqs = dof > 0 && sequences.len() >= dof;
        let round_seq = drv
            .rt_ext()
            .and_then(crate::driver::rt_contract::RtDriverExt::feedback_round_stats)
            .map(|stats| stats.rounds_complete);
        let round_feedback_ok = all_bus_fresh
            && rx_ok
            && !rx_exhausted
            && has_seqs
            && round_seq.is_some()
            && drv.is_feedback_valid()
            && rx_states.len() >= dof
            && ages.len() >= dof
            && (0..dof).all(|j| {
                rx_states[j].position.is_finite()
                    && ages[j].is_some_and(|age| age <= max_age)
            });

        let drv_now = drv.clock_now();
        let tracker = &mut self.bus_loss_recovery;

        let Some(round_seq) = round_seq.filter(|_| round_feedback_ok) else {
            tracker.consecutive_full_rounds = 0;
            tracker.last_failed_feedback_drv_at = Some(drv_now);
            tracker.partial_round_started_at = None;
            tracker.has_round_baseline = has_seqs && round_seq.is_some();
            if tracker.has_round_baseline {
                tracker.round_baseline_seqs[..dof].copy_from_slice(&sequences[..dof]);
                tracker.round_baseline_poll_seq = round_seq.unwrap_or(0);
            }
            tracker.off_valid_until_drv = None;
            tracker.off_valid_until_owner = None;
            return;
        };

        if !tracker.has_round_baseline {
            tracker.round_baseline_seqs[..dof].copy_from_slice(&sequences[..dof]);
            tracker.round_baseline_poll_seq = round_seq;
            tracker.has_round_baseline = true;
            tracker.partial_round_started_at = None;
            tracker.consecutive_full_rounds = 0;
        } else {
            let any_regressed = (0..dof).any(|j| sequences[j] < tracker.round_baseline_seqs[j])
                || round_seq < tracker.round_baseline_poll_seq;
            let poll_round_advanced = round_seq > tracker.round_baseline_poll_seq;
            let all_axes_advanced = (0..dof).all(|j| sequences[j] > tracker.round_baseline_seqs[j]);
            let any_axis_advanced = (0..dof).any(|j| sequences[j] > tracker.round_baseline_seqs[j]);

            if any_regressed {
                tracker.consecutive_full_rounds = 0;
                tracker.last_failed_feedback_drv_at = Some(drv_now);
                tracker.partial_round_started_at = None;
                tracker.round_baseline_seqs[..dof].copy_from_slice(&sequences[..dof]);
                tracker.round_baseline_poll_seq = round_seq;
            } else if poll_round_advanced && all_axes_advanced {
                tracker.consecutive_full_rounds =
                    tracker.consecutive_full_rounds.saturating_add(1).min(2);
                tracker.round_baseline_seqs[..dof].copy_from_slice(&sequences[..dof]);
                tracker.round_baseline_poll_seq = round_seq;
                tracker.partial_round_started_at = None;
            } else if any_axis_advanced || poll_round_advanced {
                let started = *tracker.partial_round_started_at.get_or_insert(drv_now);
                if drv_now.saturating_duration_since(started) > max_age {
                    tracker.consecutive_full_rounds = 0;
                    tracker.last_failed_feedback_drv_at = Some(drv_now);
                    tracker.partial_round_started_at = None;
                    tracker.round_baseline_seqs[..dof].copy_from_slice(&sequences[..dof]);
                    tracker.round_baseline_poll_seq = round_seq;
                }
            }
        }

        let off_expiry_drv = if ctrl.bus_loss_latched() && tracker.consecutive_full_rounds >= 2 {
            tracker.last_failed_feedback_drv_at.and_then(|since| {
                drv.rt_ext()
                    .and_then(|ext| ext.startup_all_off_verified_since(since))
            })
        } else {
            None
        };
        tracker.off_valid_until_drv = off_expiry_drv;
        tracker.off_valid_until_owner =
            off_expiry_drv.map(|exp| owner_now + exp.saturating_duration_since(drv_now));
    }
}

impl OperatorRelease {
    fn check_rest(
        &self,
        sample: &SafeHoldSample,
        now: Instant,
        required: u64,
    ) -> Option<OperatorReleaseStatus> {
        self.policy
            .as_ref()
            .map_or(Some(OperatorReleaseStatus::OffRest), |policy| {
                check_rest(
                    policy,
                    &self.rest,
                    self.dof,
                    self.arm_joints,
                    sample,
                    now,
                    required,
                )
            })
    }

    fn check_initial_rest(
        &self,
        sample: &SafeHoldSample,
        now: Instant,
    ) -> Option<OperatorReleaseStatus> {
        self.check_rest(sample, now, (1u64 << sample.dof) - 1)
            .or(match sample.rest_pose_gate {
                Some(RestPoseGateStatus::Confirmed) => None,
                Some(RestPoseGateStatus::RefusedNonRest) => Some(OperatorReleaseStatus::OffRest),
                Some(RestPoseGateStatus::PendingDrainOrWindow | RestPoseGateStatus::StaleOrMissing)
                | None => Some(OperatorReleaseStatus::StaleFeedback),
            })
    }

    fn feedback_valid_until(&self, sample: &SafeHoldSample, required: u64) -> Instant {
        let oldest = sample.ages[..sample.dof]
            .iter()
            .enumerate()
            .filter(|(axis, _)| required & (1 << axis) != 0)
            .filter_map(|(_, age)| *age)
            .max()
            .unwrap_or_default();
        let max_age =
            Duration::from_millis(self.policy.as_ref().map_or(0, |p| p.feedback_max_age_ms))
                .min(STOPPED_DISABLE_FEEDBACK_MAX_AGE);
        sample.at + (sample.period * 2).min(max_age.saturating_sub(oldest))
    }
}

impl SafeHoldBuffers {
    pub(super) fn capture_operator_release_rest(&self, sample: &mut SafeHoldSample) {
        sample.release_refusal = self.operator_release.check_initial_rest(sample, sample.at);
        if sample.release_refusal.is_none() {
            sample.rest_valid_until = Some(
                self.operator_release
                    .feedback_valid_until(sample, (1u64 << sample.dof) - 1),
            );
        }
    }

    pub(super) fn abort_operator_release_for_thermal(&mut self, ctrl: &SafeHoldControl) {
        use OperatorReleaseStatus::*;
        if ctrl.operator_release.status() == Pending {
            self.operator_release.started_at = None;
            let status = if self
                .estop_state
                .as_ref()
                .is_some_and(|state| state.release_dispatching())
            {
                DisableUnconfirmed
            } else {
                Unavailable
            };
            ctrl.operator_release.set_status(status);
        }
    }

    /// Services one bounded request or confirmation pass on the sole SAFE-HOLD writer.
    pub(super) fn service_operator_release(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        sample: &SafeHoldSample,
        deadline: Instant,
        owner_now: Instant,
    ) {
        use OperatorReleaseStatus::*;
        if ctrl.operator_release.status() != Pending {
            return;
        }
        let Some(estop) = &self.estop_state else {
            ctrl.operator_release.set_status(Unavailable);
            return;
        };
        let now = drv.clock_now();
        let release = &mut self.operator_release;
        // SAFETY: no submitter can change the grant while this state is Pending.
        let grant = unsafe { *ctrl.operator_release.grant.get() };
        if !estop.release_dispatching() {
            let bus_loss_recovered = sample
                .bus_loss_off_valid_until
                .is_some_and(|exp| owner_now < exp);
            let refusal = ctrl
                .operator_release_common_refusal(estop, bus_loss_recovered)
                .or_else(|| (!grant.is_valid_at(Instant::now(), true)).then_some(AuthRequired))
                .or_else(|| release.check_initial_rest(sample, owner_now))
                .or_else(|| {
                    release
                        .started_at
                        .filter(|started| {
                            now.saturating_duration_since(*started)
                                >= STOPPED_DISABLE_REQUEST_LIFETIME
                        })
                        .map(|_| Unavailable)
                });
            if let Some(refusal) = refusal {
                release.started_at = None;
                ctrl.operator_release.set_status(refusal);
                return;
            }
        }
        if release.dispatch_started.is_some_and(|started| {
            now.saturating_duration_since(started) >= STOPPED_DISABLE_REQUEST_LIFETIME
        }) {
            ctrl.operator_release.set_status(DisableUnconfirmed);
            return;
        }
        let remaining = ((1u64 << sample.dof) - 1) & !drv.safe_hold_release_affected_mask();
        if estop.release_dispatching()
            && remaining != 0
            && release.check_rest(sample, owner_now, remaining).is_some()
        {
            // Keep continuing hold on untouched axes until their current rest can be proven.
            return;
        }
        let mut permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(estop, grant);
        if ctrl.bus_loss_latched() {
            if let Some(off_deadline) = release.bus_loss_recovery.off_valid_until_drv {
                permit = permit.with_off_evidence_deadline(off_deadline);
            }
        }
        if remaining != 0 {
            let valid_for = release
                .feedback_valid_until(sample, remaining)
                .saturating_duration_since(owner_now);
            permit = permit.with_feedback_deadline(Instant::now() + valid_for);
        }
        let started_at = *release.started_at.get_or_insert(now);
        let result = if estop.release_dispatching() {
            drv.poll_safe_hold_release(&permit, started_at, deadline)
        } else {
            drv.begin_safe_hold_release(&permit, started_at, deadline)
        };
        if estop.release_dispatching() {
            release.dispatch_started.get_or_insert(now);
        }
        match result {
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed)) if estop.release_dispatching() => {
                ctrl.operator_release.set_status(Confirmed);
            }
            Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed)) if estop.release_dispatching() => {
                let completion = if drv.rt_ext().is_some_and(|ext| ext.doc_based_unqualified()) {
                    Confirmed
                } else {
                    DisableUnconfirmed
                };
                ctrl.operator_release.set_status(completion);
            }
            Err(_) if !estop.release_dispatching() && estop.release_vetoed() => {
                release.started_at = None;
                ctrl.operator_release.set_status(EstopLatched);
            }
            Err(_) if !estop.release_dispatching() && !grant.is_valid_at(Instant::now(), true) => {
                release.started_at = None;
                ctrl.operator_release.set_status(AuthRequired);
            }
            Err(ArmDriverError::TorqueOffWouldDrop) if !estop.release_dispatching() => {
                release.started_at = None;
                ctrl.operator_release.set_status(OffRest);
            }
            Err(ArmDriverError::TxDeferred { .. }) => {}
            Err(ArmDriverError::Transport(error)) if error.is_tx_backpressure() => {}
            Err(_) if !estop.release_dispatching() => {
                release.started_at = None;
                let status = if ctrl.bus_loss_latched()
                    && release
                        .bus_loss_recovery
                        .off_valid_until_drv
                        .is_some_and(|exp| drv.clock_now() >= exp)
                {
                    BusLoss
                } else {
                    Unavailable
                };
                ctrl.operator_release.set_status(status);
            }
            Err(_) => ctrl.operator_release.set_status(DisableUnconfirmed),
            _ => {}
        }
    }
}

#[cfg(test)]
#[path = "operator_release_tests.rs"]
mod tests;
