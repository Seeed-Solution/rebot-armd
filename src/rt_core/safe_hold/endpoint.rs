use super::*;
use crate::driver::rt_contract::{
    AxisIsolationState, AxisPositionInhibit, RtAdmissionMetrics, TorqueEvidence, TorqueReg,
};
use crate::driver::RestPoseGateStatus;
use std::cell::UnsafeCell;
use std::sync::atomic::AtomicUsize;

#[derive(Clone, Copy)]
pub(crate) struct SafeHoldSample {
    pub tick: u64,
    pub at: Instant,
    pub period: Duration,
    pub dof: usize,
    pub states: [JointState; MAX_DOF],
    pub loads: Option<[f32; MAX_DOF]>,
    pub capabilities: crate::model::DriverCapabilities,
    pub can: Option<crate::model::CanObservation>,
    pub ages: [Option<Duration>; MAX_DOF],
    pub sequences: [u64; MAX_DOF],
    pub torque: [TorqueEvidence; MAX_DOF],
    pub feedback_valid: bool,
    pub held_mask: u64,
    pub inhibited_mask: u64,
    pub isolated_mask: u64,
    pub holding_unconfirmed: bool,
    pub inhibits: [Option<AxisPositionInhibit>; MAX_DOF],
    pub isolated: [Option<AxisIsolationState>; MAX_DOF],
    pub admission_metrics: Option<RtAdmissionMetrics>,
    pub thermal: bool,
    pub thermal_disable_confirmed: bool,
    pub bus_loss: bool,
    pub bus_loss_off_valid_until: Option<Instant>,
    pub torque_unproven: bool,
    pub stop_applied: u64,
    pub estop_applied: u64,
    pub hold_tail_max: Duration,
    pub allow_position_only_rest: bool,
    pub rest_pose_gate: Option<RestPoseGateStatus>,
    pub release_refusal: Option<OperatorReleaseStatus>,
    pub rest_valid_until: Option<Instant>,
}

impl SafeHoldControl {
    #[inline]
    pub fn inhibited_axis_mask(&self) -> u64 {
        self.inhibited_axis_mask.load(Ordering::Acquire)
    }

    #[inline]
    pub fn isolated_axis_mask(&self) -> u64 {
        self.isolated_axis_mask.load(Ordering::Acquire)
    }
}

impl SafeHoldSample {
    pub(crate) fn is_torqued_at(&self, now: Instant) -> bool {
        !self.thermal_disable_confirmed
            && (self.dof == 0
                || self.torque[..self.dof].iter().any(|axis| {
                    axis.state != TorqueReg::Off
                        || axis.at.is_none_or(|at| {
                            now.saturating_duration_since(at) > STOPPED_DISABLE_FEEDBACK_MAX_AGE
                        })
                }))
    }
}

const NO_SAMPLE: usize = 3;
const WRITING: usize = usize::MAX;

struct SampleSlot {
    users: AtomicUsize,
    sample: UnsafeCell<Option<SafeHoldSample>>,
}

// A writer can access a slot only after claiming it with WRITING. Readers can
// access it only while counted in users. The claims synchronize slot access.
unsafe impl Sync for SampleSlot {}

/// One writer and multiple API readers share three preallocated sample slots.
pub(crate) struct SafeHoldEndpoint {
    latest: AtomicUsize,
    slots: [SampleSlot; 3],
    // SAFE-HOLD receipts are independent of all driver output gates.
    pub stops: StopRequests,
}

impl SafeHoldEndpoint {
    pub(super) fn new() -> Self {
        Self {
            latest: AtomicUsize::new(NO_SAMPLE),
            slots: std::array::from_fn(|_| SampleSlot {
                users: AtomicUsize::new(0),
                sample: UnsafeCell::new(None),
            }),
            stops: StopRequests::new(),
        }
    }

    pub(crate) fn latest(&self) -> Option<SafeHoldSample> {
        loop {
            let index = self.latest.load(Ordering::Acquire);
            let slot = self.slots.get(index)?;
            let readers = slot.users.load(Ordering::Relaxed);
            if readers == WRITING
                || slot
                    .users
                    .compare_exchange_weak(
                        readers,
                        readers + 1,
                        Ordering::Acquire,
                        Ordering::Relaxed,
                    )
                    .is_err()
            {
                continue;
            }
            // SAFETY: the slot is pinned until users is decremented below.
            let sample = if self.latest.load(Ordering::Acquire) == index {
                unsafe { *slot.sample.get() }
            } else {
                None
            };
            slot.users.fetch_sub(1, Ordering::Release);
            if sample.is_some() {
                return sample;
            }
        }
    }

    #[cfg(test)]
    pub(super) fn with_spare_slots_pinned(&self, run: impl FnOnce()) {
        let current = self.latest.load(Ordering::Acquire);
        assert!(current < self.slots.len());
        let spare_slots = [1, 2].map(|offset| &self.slots[(current + offset) % self.slots.len()]);
        for slot in spare_slots {
            slot.users.fetch_add(1, Ordering::Acquire);
        }
        run();
        for slot in spare_slots {
            slot.users.fetch_sub(1, Ordering::Release);
        }
    }

    fn publish(&self, sample: SafeHoldSample) -> bool {
        let current = self.latest.load(Ordering::Relaxed);
        for (index, slot) in self.slots.iter().enumerate() {
            if index == current
                || slot
                    .users
                    .compare_exchange(0, WRITING, Ordering::Acquire, Ordering::Relaxed)
                    .is_err()
            {
                continue;
            }
            // SAFETY: all readers have released this slot and new readers cannot pin it
            // until the fully written payload is visible.
            unsafe { *slot.sample.get() = Some(sample) };
            slot.users.store(0, Ordering::Release);
            self.latest.store(index, Ordering::Release);
            return true;
        }
        // Two delayed readers can pin both spare slots. Keep the last coherent
        // sample and retry next tick without blocking the writer.
        false
    }
}

impl SafeHoldBuffers {
    pub(super) fn publish_sample(
        &self,
        ctrl: &SafeHoldControl,
        mut sample: SafeHoldSample,
        stop: u64,
    ) -> bool {
        ctrl.endpoint.stops.mark_applied(stop);
        sample.stop_applied = stop;
        sample.estop_applied = self.confirmed_estop;
        sample.hold_tail_max = self.hold_tail_max;
        ctrl.endpoint.publish(sample)
    }

    pub(super) fn capture_sample(
        &mut self,
        drv: &dyn ArmDriver,
        ctrl: &SafeHoldControl,
        at: Instant,
        rx_ok: bool,
    ) -> SafeHoldSample {
        let dof = self.dof.min(MAX_DOF);
        let mut states = [JointState::default(); MAX_DOF];
        let mut ages = [None; MAX_DOF];
        let mut sequences = [0; MAX_DOF];
        let mut torque = [TorqueEvidence::UNKNOWN; MAX_DOF];
        let mut inhibits = [None; MAX_DOF];
        let mut isolated = [None; MAX_DOF];
        if rx_ok {
            for (axis, state) in self.rx_states.iter().take(dof).enumerate() {
                states[axis] = *state;
                ages[axis] = self.ages_buf.get(axis).copied().flatten();
            }
        }
        if drv.rt_ext().is_some() {
            drv.feedback_seqs_into(&mut self.feedback_sequences);
            for (dst, src) in sequences.iter_mut().take(dof).zip(&self.feedback_sequences) {
                *dst = *src;
            }
        }
        let (mut inhibited_mask, mut isolated_mask, admission_metrics) =
            (ctrl.inhibited_axis_mask(), ctrl.isolated_axis_mask(), None);
        let mut admission_metrics = admission_metrics;
        if let Some(ext) = drv.rt_ext() {
            ext.torque_evidence_into(&mut torque[..dof]);
            ext.position_inhibits_into(&mut inhibits[..dof]);
            ext.isolated_axes_into(&mut isolated[..dof]);
            let all = if dof >= 64 { u64::MAX } else { (1u64 << dof) - 1 };
            inhibited_mask |= ext.position_inhibit_mask() & all;
            isolated_mask |= ext.isolated_axis_mask() & all;
            admission_metrics = ext.rt_admission_metrics();
        }
        let capabilities = drv.capabilities();
        let loads = if rx_ok
            && capabilities.load_feedback
            && drv.joint_loads_into(&mut self.feedback_loads)
            && self.feedback_loads.len() == dof
        {
            let mut loads = [0.0; MAX_DOF];
            loads[..dof].copy_from_slice(&self.feedback_loads);
            Some(loads)
        } else {
            None
        };
        let thermal_disable_confirmed = ctrl.thermal_disable_confirmed();
        SafeHoldSample {
            tick: ctrl.ticks() + 1,
            at,
            period: self.period.max(Duration::from_millis(1)),
            dof,
            states,
            loads,
            capabilities,
            can: drv.can_observation(),
            ages,
            sequences,
            torque,
            feedback_valid: rx_ok
                && drv.is_feedback_valid()
                && ages[..dof]
                    .iter()
                    .all(|age| age.is_some_and(|a| a <= STOPPED_DISABLE_FEEDBACK_MAX_AGE))
                && states[..dof].iter().all(|state| state.position.is_finite()),
            held_mask: ((1u64 << dof) - 1) & !ctrl.unheld_axis_mask(),
            inhibited_mask,
            isolated_mask,
            holding_unconfirmed: ctrl.holding_unconfirmed() || inhibited_mask != 0 || isolated_mask != 0,
            inhibits,
            isolated,
            admission_metrics,
            thermal: ctrl.thermal_tripped(),
            thermal_disable_confirmed,
            bus_loss: ctrl.bus_loss_latched(),
            bus_loss_off_valid_until: self.operator_release.bus_loss_off_valid_until(),
            torque_unproven: ctrl.torque_unproven(),
            stop_applied: 0,
            estop_applied: 0,
            hold_tail_max: Duration::ZERO,
            allow_position_only_rest: !capabilities.velocity_feedback
                && drv.rt_ext().is_some_and(|ext| ext.doc_based_unqualified()),
            rest_pose_gate: (!self
                .estop_state
                .as_ref()
                .is_some_and(|estop| estop.release_dispatching()))
            .then(|| drv.rest_pose_gate_status()),
            release_refusal: Some(OperatorReleaseStatus::StaleFeedback),
            rest_valid_until: None,
        }
    }
}
