//! Preallocated, lock-free, zero-allocation SAFE-HOLD loop shared by BOTH the RT executor
//! (`armd-control`) and the legacy control thread (`armd-control`).
//!
//! Governing DRV-F1 safety contract:
//! - Never disable torque on teardown away from rest.
//! - `DisableProtective` is permitted ONLY for `Thermal` and `ProcessExit`.
//! - Bus loss alone latches a non-recoverable fault and marks holding unconfirmed; it NEVER
//!   issues `DisableProtective`.
//! - Runs from preallocated state only: zero planner calls, zero new commands, zero heap
//!   allocations, zero frees, and zero mutex acquisitions on `armd-control`.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::driver::rt_contract::ReleaseIo;
use crate::driver::{
    ArmDriver, DisableKind, DisableProtectiveReason, JointTarget, PosForceIntentStamp,
    TorqueProgress, STOPPED_DISABLE_FEEDBACK_MAX_AGE,
};
use crate::model::{ArmConfig, DamiaoGripperMode, JointState};
use crate::rt_core::executor::driver_release::{
    AdapterRelease, begin_driver_release, begin_legacy_release_if_needed, end_driver_release,
    service_post_output, service_post_output_on_unwind,
};
use crate::rt_core::mailbox::MAX_DOF;
use crate::rt_core::ops::RX_FRAME_BUDGET;
use crate::rt_core::urgent::{EstopState, StopRequests};
use crate::supervisor::{
    bounded_panic_disable_driver_until, panic_disable_deadlines,
    translate_driver_cutoff_conservative, PanicDisableOutcome, SupervisorInner, BUS_LOSS_TIMEOUT,
    PANIC_DISABLE_TIMEOUT, THERMAL_FEEDBACK_FRESHNESS_LIMIT,
};

mod endpoint;
mod operator_release;
mod probe_wiring;
mod schedule_stage;
pub(crate) use operator_release::OperatorReleaseStatus;
use operator_release::{OperatorRelease, OperatorReleaseMailbox};
pub(crate) use endpoint::SafeHoldSample;

struct SafeHoldDriverRelease<'a> {
    driver: &'a mut dyn ArmDriver,
    adapter_release: Option<AdapterRelease>,
    legacy_deadline_staged: bool,
}

impl Drop for SafeHoldDriverRelease<'_> {
    fn drop(&mut self) {
        if self.adapter_release.is_some() || self.legacy_deadline_staged {
            if std::thread::panicking() {
                // Preserve the original panic for the outer SAFE-HOLD boundary.
                if let Some(release) = self.adapter_release.as_mut().filter(|r| r.post_output_pending) {
                    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        service_post_output_on_unwind(self.driver, release)
                    }));
                }
                let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    end_driver_release(self.driver);
                }));
            } else {
                end_driver_release(self.driver);
            }
        }
    }
}

/// The shared admission fence for ordinary mutations. Safety and observation paths
/// may still run while it is closed.
#[inline]
pub fn mutations_fenced(lane: &crate::panic_coord::InternalFaultLane) -> bool {
    lane.is_fenced()
}

/// Why the control thread entered SAFE-HOLD.
pub use crate::model::SafeHoldReason;

/// Shared lock-free control and observability block for a SAFE-HOLD control thread.
///
/// `armd-control` ONLY touches the atomic fields here (zero mutexes, zero heap allocations).
/// Callers off-control read status atomics and may request an explicit `ProcessExit` protective
/// disable through [`Self::request_process_exit_disable`].
pub struct SafeHoldControl {
    pub(crate) progress: std::sync::Arc<super::writer_monitor::WriterProgress>,
    pub(crate) starting_writer: arc_swap::ArcSwapOption<super::writer_monitor::WriterProgress>,
    pub(crate) endpoint: endpoint::SafeHoldEndpoint,
    operator_release: OperatorReleaseMailbox,
    epoch: Instant,
    active: AtomicBool,
    reason: AtomicU8,
    ticks: AtomicU64,
    hold_tx_count: AtomicU64,
    j7_tx_count: AtomicU64,
    thermal_tripped: AtomicBool,
    thermal_disable_confirmed: AtomicBool,
    bus_loss_latched: AtomicBool,
    torque_unproven: AtomicBool,
    holding_unconfirmed: AtomicBool,
    startup_worker_overdue: AtomicBool,
    unheld_axis_mask: AtomicU64,
    inhibited_axis_mask: AtomicU64,
    isolated_axis_mask: AtomicU64,
    pub startup_owner_source: std::sync::OnceLock<crate::rt_core::executor::StartupOwnerSource>,
    startup_timeout_requested: AtomicBool,
    startup_unqualified: AtomicBool,
    /// Recoverable startup condition worth telling the operator (e.g. off the resting pose).
    pub startup_warning: std::sync::OnceLock<String>,
    start_state: AtomicU8,
    startup_fault: AtomicU64,
    startup_cancel: AtomicU8,
    #[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
    #[doc(hidden)]
    pub startup_race_hooks: std::sync::OnceLock<crate::rt_core::executor::StartupRaceHooks>,
    pub startup_timeout_restore: std::sync::OnceLock<crate::driver::StartupTimeoutRestoreReport>,
    process_exit_requested: AtomicBool,
    process_exit_deadline_ns: AtomicU64,
    exited: AtomicBool,
    /// Off-control outcome storage for explicit `ProcessExit` protective disable (written ONLY
    /// once on SAFE-HOLD exit after process exit was requested, or read by callers).
    process_exit_outcome_code: AtomicU8,
    process_exit_outcome: Mutex<Option<PanicDisableOutcome>>,
    disarm_probe_failure: AtomicU64,
}

const OUTCOME_NONE: u8 = 0;
const OUTCOME_CONFIRMED: u8 = 1;
const OUTCOME_UNCONFIRMED: u8 = 2;
const OUTCOME_TIMED_OUT: u8 = 3;
const OUTCOME_NO_DRIVER: u8 = 4;
const OUTCOME_FAILED: u8 = 5;

impl Default for SafeHoldControl {
    fn default() -> Self {
        Self::new()
    }
}

impl SafeHoldControl {
    pub fn new() -> Self {
        Self {
            progress: std::sync::Arc::new(super::writer_monitor::WriterProgress::new()),
            starting_writer: arc_swap::ArcSwapOption::empty(),
            endpoint: endpoint::SafeHoldEndpoint::new(),
            operator_release: OperatorReleaseMailbox::new(),
            epoch: Instant::now(),
            active: AtomicBool::new(false),
            reason: AtomicU8::new(SafeHoldReason::None as u8),
            ticks: AtomicU64::new(0),
            hold_tx_count: AtomicU64::new(0),
            j7_tx_count: AtomicU64::new(0),
            thermal_tripped: AtomicBool::new(false),
            thermal_disable_confirmed: AtomicBool::new(false),
            bus_loss_latched: AtomicBool::new(false),
            torque_unproven: AtomicBool::new(false),
            holding_unconfirmed: AtomicBool::new(false),
            startup_worker_overdue: AtomicBool::new(false),
            unheld_axis_mask: AtomicU64::new(0),
            inhibited_axis_mask: AtomicU64::new(0),
            isolated_axis_mask: AtomicU64::new(0),
            startup_owner_source: std::sync::OnceLock::new(),
            startup_timeout_requested: AtomicBool::new(false),
            startup_unqualified: AtomicBool::new(false),
            startup_warning: std::sync::OnceLock::new(),
            start_state: AtomicU8::new(0),
            startup_fault: AtomicU64::new(0),
            startup_cancel: AtomicU8::new(0),
            #[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
            startup_race_hooks: std::sync::OnceLock::new(),
            startup_timeout_restore: std::sync::OnceLock::new(),
            process_exit_requested: AtomicBool::new(false),
            process_exit_deadline_ns: AtomicU64::new(0),
            exited: AtomicBool::new(false),
            process_exit_outcome_code: AtomicU8::new(OUTCOME_NONE),
            process_exit_outcome: Mutex::new(None),
            disarm_probe_failure: AtomicU64::new(0),
        }
    }

    pub(crate) fn set_startup_unqualified(&self) {
        self.startup_unqualified.store(true, Ordering::Release);
    }

    pub(crate) fn startup_notice(&self) -> Option<&'static str> {
        self.startup_unqualified.load(Ordering::Acquire)
            .then_some(crate::rt_core::executor::start_state::UNQUALIFIED_NOTICE)
    }

    pub(crate) fn publish_start_state(
        &self,
        state: crate::rt_core::executor::start_state::StartState,
        fault: Option<(usize, u8)>,
    ) {
        self.startup_fault.store(fault.map_or(0, |(joint, code)| {
            (((joint + 1) as u64) << 8) | u64::from(code)
        }), Ordering::Relaxed);
        self.start_state.store(state as u8, Ordering::Release);
    }

    pub(crate) fn start_state(&self) -> crate::rt_core::executor::start_state::StartState {
        crate::rt_core::executor::start_state::StartState::from_u8(
            self.start_state.load(Ordering::Acquire),
        )
    }

    pub(crate) fn request_startup_cancel(&self) {
        self.startup_cancel.fetch_max(1, Ordering::Release);
    }

    pub(crate) fn startup_cancelled(&self) -> bool {
        self.startup_cancel.load(Ordering::Acquire) != 0
    }

    pub(crate) fn complete_silent_startup_cancel(&self) {
        self.startup_cancel.store(2, Ordering::Release);
    }

    #[doc(hidden)]
    pub fn silent_startup_cancel_completed(&self) -> bool {
        self.startup_cancel.load(Ordering::Acquire) == 2
    }

    pub(crate) fn startup_fault(&self) -> Option<(usize, u8)> {
        let value = self.startup_fault.load(Ordering::Acquire);
        (value != 0).then(|| (((value >> 8) - 1) as usize, value as u8))
    }

    pub(crate) fn clear_startup_fault(&self) {
        self.startup_fault.store(0, Ordering::Release);
    }

    #[inline]
    pub fn mark_active(&self, reason: SafeHoldReason) {
        let _ = self.reason.compare_exchange(
            SafeHoldReason::None as u8,
            reason as u8,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
        self.active.store(true, Ordering::Release);
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }

    #[inline]
    pub fn reason(&self) -> SafeHoldReason {
        SafeHoldReason::from_u8(self.reason.load(Ordering::Acquire))
    }

    #[inline]
    pub fn ticks(&self) -> u64 {
        self.ticks.load(Ordering::Acquire)
    }

    #[inline]
    pub fn hold_tx_count(&self) -> u64 {
        self.hold_tx_count.load(Ordering::Acquire)
    }

    #[inline]
    pub fn j7_tx_count(&self) -> u64 {
        self.j7_tx_count.load(Ordering::Acquire)
    }

    #[inline]
    pub fn thermal_tripped(&self) -> bool {
        self.thermal_tripped.load(Ordering::Acquire)
    }

    #[inline]
    pub fn thermal_disable_confirmed(&self) -> bool {
        self.thermal_disable_confirmed.load(Ordering::Acquire)
    }

    #[inline]
    pub fn bus_loss_latched(&self) -> bool {
        self.bus_loss_latched.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn mark_torque_unproven(&self) {
        self.torque_unproven.store(true, Ordering::Release);
    }

    /// Record a failed RT disarm probe `(reason_code, axis_mask)` lock-free for off-thread logging.
    #[inline]
    pub(crate) fn record_disarm_probe_failure(&self, code: u8, mask: u64) {
        if code != 0 {
            let encoded = (u64::from(code) << 56) | (mask & ((1u64 << 56) - 1));
            self.disarm_probe_failure.store(encoded, Ordering::Release);
        }
    }

    /// Drain and log once from a non-RT thread if an RT disarm probe failure was recorded.
    pub(crate) fn log_disarm_probe_failure_once(&self) {
        let encoded = self.disarm_probe_failure.swap(0, Ordering::AcqRel);
        if encoded == 0 {
            return;
        }
        let code = (encoded >> 56) as u8;
        let mask = encoded & ((1u64 << 56) - 1);
        let reason = match code {
            1 => "zero wall-clock budget",
            2 => "deadline expired before disarm confirmation",
            3 => "observed energized or faulted axis",
            4 => "observed adverse position status",
            _ => "unconfirmed",
        };
        tracing::warn!(reason_code = code, axis_mask = mask, "RT read-only disarm probe failed ({reason}); retaining SAFE-HOLD");
    }

    #[inline]
    pub fn torque_unproven(&self) -> bool {
        self.torque_unproven.load(Ordering::Acquire)
    }

    #[inline]
    pub fn request_startup_timeout_restore(&self) {
        self.startup_timeout_requested.store(true, Ordering::Release);
    }

    pub(crate) fn startup_timeout_requested(&self) -> bool {
        self.startup_timeout_requested.load(Ordering::Acquire)
    }

    pub fn unheld_axis_mask(&self) -> u64 {
        self.unheld_axis_mask.load(Ordering::Acquire)
    }

    pub(crate) fn mark_startup_worker_overdue(&self) {
        self.startup_worker_overdue.store(true, Ordering::Release);
    }

    pub fn startup_worker_hung(&self) -> bool {
        self.startup_worker_overdue.load(Ordering::Acquire)
            && !self.is_exited()
            && self.ticks() == 0
    }

    pub fn writer_hung(&self) -> bool {
        self.progress.hung()
    }

    pub fn holding_unconfirmed(&self) -> bool {
        self.startup_worker_hung()
            || self.holding_unconfirmed.load(Ordering::Acquire)
            || self.progress.hold_unconfirmed()
    }

    #[inline]
    pub fn is_exited(&self) -> bool {
        self.exited.load(Ordering::Acquire)
    }

    #[inline]
    pub fn process_exit_requested(&self) -> bool {
        self.process_exit_requested.load(Ordering::Acquire)
    }

    /// Requests deliberate `DisableProtective { ProcessExit }` on the SAFE-HOLD writer with one
    /// absolute `deadline`. Lock-free for `armd-control`; callers wait via [`Self::wait_process_exit_until`].
    pub fn request_process_exit_disable(&self, deadline: Instant) {
        let rel_ns = deadline
            .saturating_duration_since(self.epoch)
            .as_nanos()
            .min(u128::from(u64::MAX)) as u64;
        // First writer wins the earliest absolute deadline if multiple process-exit calls race.
        let _ = self.process_exit_deadline_ns.fetch_update(
            Ordering::AcqRel,
            Ordering::Acquire,
            |cur| Some(if cur == 0 { rel_ns.max(1) } else { cur.min(rel_ns.max(1)) }),
        );
        self.process_exit_requested.store(true, Ordering::Release);
    }

    #[inline]
    pub fn process_exit_deadline(&self) -> Instant {
        let rel_ns = self.process_exit_deadline_ns.load(Ordering::Acquire);
        if rel_ns == 0 {
            Instant::now() + PANIC_DISABLE_TIMEOUT
        } else {
            self.epoch + Duration::from_nanos(rel_ns)
        }
    }

    /// Records the process-exit outcome lock-freely via atomic code (zero allocations/locks on
    /// `armd-control`).
    #[inline]
    pub fn record_process_exit_outcome_lockfree(&self, outcome: &PanicDisableOutcome) {
        let code = match outcome {
            PanicDisableOutcome::Confirmed => OUTCOME_CONFIRMED,
            PanicDisableOutcome::Unconfirmed => OUTCOME_UNCONFIRMED,
            PanicDisableOutcome::TimedOut => OUTCOME_TIMED_OUT,
            PanicDisableOutcome::NoDriver => OUTCOME_NO_DRIVER,
            PanicDisableOutcome::Failed(_) => OUTCOME_FAILED,
        };
        let _ = self.process_exit_outcome_code.compare_exchange(
            OUTCOME_NONE,
            code,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }

    /// Off-control caller waits up to `deadline` for SAFE-HOLD to finish `ProcessExit` disable.
    pub fn wait_process_exit_until(&self, deadline: Instant) -> PanicDisableOutcome {
        while !self.exited.load(Ordering::Acquire) {
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                let _ = self.process_exit_outcome_code.compare_exchange(
                    OUTCOME_NONE,
                    OUTCOME_TIMED_OUT,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
                return PanicDisableOutcome::TimedOut;
            }
            std::thread::sleep(rem.min(Duration::from_millis(1)));
        }
        if let Some(out) = self
            .process_exit_outcome
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
        {
            return out;
        }
        match self.process_exit_outcome_code.load(Ordering::Acquire) {
            OUTCOME_CONFIRMED => PanicDisableOutcome::Confirmed,
            OUTCOME_NO_DRIVER => PanicDisableOutcome::NoDriver,
            OUTCOME_UNCONFIRMED => PanicDisableOutcome::Unconfirmed,
            OUTCOME_FAILED => {
                PanicDisableOutcome::Failed("safe-hold process-exit disable failed".into())
            }
            _ => PanicDisableOutcome::TimedOut,
        }
    }

    #[inline]
    pub fn mark_exited(&self) {
        self.exited.store(true, Ordering::Release);
    }
}

/// Preallocated, stack/fixed-capacity working state for SAFE-HOLD ticks.
///
/// Constructed ONCE before the control loop starts. Every method invoked inside SAFE-HOLD
/// performs zero heap allocations, zero frees, and zero mutex locks.
pub struct SafeHoldBuffers {
    pub dof: usize,
    pub period: Duration,
    pub tx_publish_margin: Duration,
    pub max_temperature: f32,
    pub gripper_is_pos_force: bool,
    pub gripper_index: Option<usize>,
    pub last_fresh_positions: [Option<f32>; MAX_DOF],
    hold_targets: [JointTarget; MAX_DOF],
    startup_hold_mask: Option<u64>,
    startup_all_off_entry: bool,
    periodic_driver_io_allowed: bool,
    startup_first_release: bool,
    feedback_sequences: Vec<u64>,
    feedback_loads: Vec<f32>,
    rx_states: Vec<JointState>,
    ages_buf: Vec<Option<Duration>>,
    pos_buf: [f32; 1],
    thermal_disable_started: bool,
    confirmed_estop: u64,
    hold_tail_max: Duration,
    j7_stamp: PosForceIntentStamp,
    estop_state: Option<std::sync::Arc<EstopState>>,
    estop_applied: Option<std::sync::Arc<AtomicU64>>,
    stop_requests: Option<StopRequests>,
    operator_release: OperatorRelease,
    probe: probe_wiring::SafeHoldProbeState,
    schedule_stager: schedule_stage::HoldScheduleStager,
}

impl SafeHoldBuffers {
    pub fn from_config(config: &ArmConfig, period: Duration) -> Self {
        let dof = config.dof.min(MAX_DOF);
        let tx_publish_margin = crate::driver::DAMIAO_TX_RELEASE_PUBLISH_MARGIN.min(period / 2);
        let gripper_is_pos_force = config
            .damiao_gripper
            .as_ref()
            .is_some_and(|g| g.mode == DamiaoGripperMode::PosForce);
        let gripper_index = config.gripper_index();
        let mut rx_states = Vec::with_capacity(MAX_DOF);
        rx_states.resize(dof, JointState::default());
        let mut ages_buf = Vec::with_capacity(MAX_DOF);
        ages_buf.resize(dof, None);
        Self {
            dof,
            period,
            tx_publish_margin,
            max_temperature: config.max_temperature,
            gripper_is_pos_force,
            gripper_index,
            last_fresh_positions: [None; MAX_DOF],
            startup_hold_mask: None,
            startup_all_off_entry: false,
            periodic_driver_io_allowed: true,
            startup_first_release: true,
            hold_targets: std::array::from_fn(|_| JointTarget::position(0.0)),
            feedback_sequences: Vec::with_capacity(MAX_DOF),
            feedback_loads: Vec::with_capacity(MAX_DOF),
            rx_states,
            ages_buf,
            pos_buf: [0.0; 1],
            thermal_disable_started: false,
            confirmed_estop: 0,
            hold_tail_max: Duration::ZERO,
            j7_stamp: PosForceIntentStamp {
                stop_gen: 0,
                estop_epoch: 0,
                lease_gen: 0,
            },
            estop_state: None,
            estop_applied: None,
            stop_requests: None,
            operator_release: OperatorRelease::from_config(config),
            probe: probe_wiring::SafeHoldProbeState::new(),
            schedule_stager: schedule_stage::HoldScheduleStager::default(),
        }
    }

    pub(crate) fn fence_uncommissioned_mount(&mut self) {
        self.require_startup_hold_proof();
        self.set_periodic_driver_io_allowed(false);
    }

    pub(crate) fn require_startup_hold_proof(&mut self) {
        self.startup_hold_mask = Some(0);
    }

    pub(crate) fn allow_regular_hold(&mut self) {
        self.startup_hold_mask = None;
        self.startup_all_off_entry = false;
    }

    pub(crate) fn set_periodic_driver_io_allowed(&mut self, allowed: bool) {
        self.periodic_driver_io_allowed = allowed;
    }

    pub(crate) fn restrict_startup_hold(&mut self, ctrl: &SafeHoldControl, mask: u64) {
        self.startup_hold_mask = Some(mask);
        self.startup_all_off_entry = mask == 0;
        self.publish_startup_hold_unconfirmed(ctrl);
    }

    fn publish_startup_hold_unconfirmed(&self, ctrl: &SafeHoldControl) {
        ctrl.holding_unconfirmed.store(true, Ordering::Release);
        let all = (1u64 << self.dof.min(MAX_DOF)) - 1;
        ctrl.unheld_axis_mask.store(all, Ordering::Release);
    }

    /// Attaches the owner's lock-free E-stop/stop mirrors once at control-thread startup (off RT)
    /// so SAFE-HOLD acknowledges any pending external E-stop/stop generations without allocating
    /// or locking — preventing `EstopGate::pending()` from starving `write_measured_hold_masked`
    /// while keeping `EstopState::LATCH_BIT` permanently latched.
    pub fn attach_stop_mirrors(
        &mut self,
        estop_state: std::sync::Arc<EstopState>,
        estop_applied: std::sync::Arc<AtomicU64>,
        stop_requests: Option<StopRequests>,
    ) {
        self.estop_state = Some(estop_state);
        self.estop_applied = Some(estop_applied);
        self.stop_requests = stop_requests;
    }

    #[inline]
    fn acknowledge_stops_for_safe_hold(&self) -> bool {
        let mut stopped = false;
        if let (Some(es), Some(applied)) = (self.estop_state.as_ref(), self.estop_applied.as_ref())
        {
            es.latch_safe_hold_entry();
            let requested = es.requested_count();
            applied.fetch_max(requested, Ordering::SeqCst);
        }
        if let Some(stops) = self.stop_requests.as_ref() {
            let requested = stops.current();
            stopped |= requested > stops.applied();
            stops.mark_applied(requested);
        }
        stopped
    }

    /// Mirrors the latest fresh measured hold positions from a healthy `SupervisorInner` tick
    /// (zero allocations, zero locks). Called after every clean tick so SAFE-HOLD always starts
    /// from the last verified measured pose even if a later tick panics mid-mutation.
    #[inline]
    pub fn mirror_from_core(&mut self, core: &SupervisorInner) {
        let dof = core.config.dof.min(MAX_DOF);
        self.dof = dof;
        self.max_temperature = core.config.max_temperature;
        self.gripper_is_pos_force = core
            .config
            .damiao_gripper
            .as_ref()
            .is_some_and(|g| g.mode == DamiaoGripperMode::PosForce);
        self.gripper_index = core.config.gripper_index();
        self.j7_stamp = core.current_j7_intent_stamp();
        for j in 0..dof {
            if let Some((pos, _)) = core.owner_driver_snapshot.fresh_samples[j] {
                if pos.is_finite() {
                    self.last_fresh_positions[j] = Some(pos);
                    continue;
                }
            }
            if let Some(pos) = core.measured_hold.captured_positions[j] {
                if pos.is_finite() {
                    self.last_fresh_positions[j] = Some(pos);
                    continue;
                }
            }
            if core.feedback_numeric_valid {
                if let Some(&pos) = core.measured_positions.get(j) {
                    if pos.is_finite() {
                        self.last_fresh_positions[j] = Some(pos);
                    }
                }
            }
        }
    }

    /// Best-effort zero-allocation capture on entry to SAFE-HOLD (preserves any already-mirrored
    /// fresh positions if `core` was partially mutated before unwinding).
    #[inline]
    pub fn seed_on_entry(&mut self, core: &SupervisorInner) {
        let dof = core.config.dof.min(MAX_DOF);
        self.dof = dof;
        self.max_temperature = core.config.max_temperature;
        self.j7_stamp = core.current_j7_intent_stamp();
        for j in 0..dof {
            if let Some((pos, _)) = core.owner_driver_snapshot.fresh_samples[j] {
                if pos.is_finite() {
                    self.last_fresh_positions[j] = Some(pos);
                }
            } else if self.last_fresh_positions[j].is_none() {
                if let Some(pos) = core.measured_hold.captured_positions[j] {
                    if pos.is_finite() {
                        self.last_fresh_positions[j] = Some(pos);
                    }
                }
            }
        }
    }

    /// Prepares the exclusively owned driver on SAFE-HOLD entry:
    /// - Aborts any interrupted torque-enable handshake without sending rollback disable frames
    ///   so Damiao hold output is never rejected by a pending handshake (M4).
    /// - Switches the driver to standalone PosForce J7 emitter mode (`set_external_pos_force_emitter(false)`)
    ///   so `write_measured_hold_masked` routes J7 directly through the driver's single
    ///   `pos_force_emitter::emit_tick` (`PosForceIntent::stop`: no output until fresh, freeze on
    ///   stale, release-capped).
    #[inline]
    pub fn prepare_driver_on_entry(&self, drv: &mut dyn ArmDriver) {
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            drv.prepare_safe_hold();
            if self.startup_hold_mask.is_some() {
                if let Some(adapter) = drv.rt_ext_mut() {
                    adapter.begin_startup_hold_tracking();
                }
            }
        }));
    }

    /// Executes ONE zero-allocation, zero-lock SAFE-HOLD tick on an exclusively owned driver.
    pub fn step_driver(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        release_deadline: Instant,
        now_fn: &mut dyn FnMut() -> Instant,
    ) {
        self.step_driver_with_shadow(drv, ctrl, release_deadline, now_fn, None);
    }

    /// Executes ONE zero-allocation, zero-lock SAFE-HOLD tick on an exclusively owned driver,
    /// emitting causal shadow events (`Release`, driver observations, `Thermal`, `BusLoss`,
    /// `LiveHoldCheckpoint`) and flushing at the outer post-write boundary when `shadow` is active.
    pub fn step_driver_with_shadow(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        release_deadline: Instant,
        now_fn: &mut dyn FnMut() -> Instant,
        mut shadow: Option<&mut crate::torque::shadow::ShadowRuntime>,
    ) {
        let progress_entry = ctrl.progress.enter(super::writer_monitor::Phase::SafeHold);
        let release_seq = ctrl.ticks.load(Ordering::Acquire).saturating_add(1);
        let _probe_clear = self.probe.begin_tick(
            release_seq,
            self.period,
            release_deadline,
            now_fn,
            shadow.as_deref(),
        );
        if drv.hold_cadence_blocks_release() {
            ctrl.mark_operator_release_blocked_by_hold_cadence();
        }
        if let Some(estop) = &self.estop_state {
            estop.enter_safe_hold();
        }
        let dof = self.dof.min(MAX_DOF);
        // 1. Conservative driver-clock-first release cap; reject expired cutoffs before staging.
        let Some(owner_cap) = release_deadline.checked_sub(self.tx_publish_margin) else {
            if let Some(allowed) = self.startup_hold_mask.as_mut() {
                *allowed = 0;
                self.publish_startup_hold_unconfirmed(ctrl);
            }
            ctrl.ticks.fetch_add(1, Ordering::Release);
            self.probe.finish_tick(shadow.as_deref(), false, probe_wiring::SKIP_EARLY_DEADLINE);
            return;
        };
        let Ok((drv_now, _, drv_cap)) =
            translate_driver_cutoff_conservative(drv, owner_cap, now_fn)
        else {
            if let Some(allowed) = self.startup_hold_mask.as_mut() {
                *allowed = 0;
                self.publish_startup_hold_unconfirmed(ctrl);
            }
            ctrl.ticks.fetch_add(1, Ordering::Release);
            self.probe.finish_tick(shadow.as_deref(), false, probe_wiring::SKIP_EARLY_DEADLINE);
            return;
        };
        let driver_release_seq = 0x8000_0000_0000_0000u64 | release_seq;
        begin_legacy_release_if_needed(drv, driver_release_seq);
        let tx_cap = drv
            .tx().tx_budget_max_frames()
            .unwrap_or(super::budget::DEFAULT_TX_ATTEMPT_BUDGET);
        let mut ledger = super::budget::ReleaseBudget::new(
            release_seq,
            drv_now,
            drv_cap,
            RX_FRAME_BUDGET,
            tx_cap,
        );
        let thermal_confirmed = ctrl.thermal_disable_confirmed.load(Ordering::Acquire);
        if let Some(ref mut sh) = shadow {
            probe_wiring::capture(sh, |s| {
                s.enqueue_at(
                    drv_now,
                    crate::torque::shadow::ShadowInputKind::Release {
                        release_seq,
                        live_intent: crate::torque::TorqueIntent::On,
                        live_is_torqued: !thermal_confirmed,
                        live_stopped: true,
                    },
                );
            });
        }

        // 2. Zero-alloc live RX intake across all supported drivers (Damiao, RobStride, Feetech).
        let rx_deadline = drv_cap.min(drv_now + crate::rt_core::ops::RX_TIME_BUDGET);
        let mut release = SafeHoldDriverRelease {
            driver: drv,
            adapter_release: None,
            legacy_deadline_staged: false,
        };
        let adapter_meters_io = begin_driver_release(
            release.driver,
            ReleaseIo {
                release_seq: driver_release_seq,
                tx_cutoff: drv_cap,
                rx_remaining: ledger.rx_remaining(),
                tx_remaining: ledger.tx_remaining(),
            },
            drv_now,
            &mut release.adapter_release,
        );
        self.schedule_stager.stage(release.driver, release_seq, drv_now, drv_cap);
        release.legacy_deadline_staged = !adapter_meters_io;
        let drv = &mut *release.driver;
        if !adapter_meters_io {
            drv.sync_release_budget_limits(ledger.rx_remaining(), ledger.tx_remaining());
        }
        let before_rx = drv.release_budget_consumed();
        let rx_ok = match drv.read_joint_states_safe_hold(
            &mut self.rx_states,
            rx_deadline,
            ledger.rx_remaining(),
        ) {
            Ok((frames, exhausted)) => {
                let after = drv.release_budget_consumed();
                ledger.charge_rx(after.0.saturating_sub(before_rx.0).max(frames), exhausted);
                ledger.charge_tx(after.1.saturating_sub(before_rx.1));
                true
            }
            Err(_) => {
                let after = drv.release_budget_consumed();
                ledger.charge_rx(after.0.saturating_sub(before_rx.0), true);
                ledger.charge_tx(after.1.saturating_sub(before_rx.1));
                drv.read_cached_joint_states_into(&mut self.rx_states).is_some()
            }
        };
        if let Some(ref mut sh) = shadow {
            probe_wiring::capture(sh, |s| s.drain_from_driver(drv));
        }

        // 3. Zero-alloc feedback ages and fresh measured position capture.
        drv.feedback_ages_into(&mut self.ages_buf);
        let captured_at = now_fn();
        let stop_request = ctrl.endpoint.stops.current();
        let estop_request = self.estop_state.as_ref().map_or(0, |state| state.requested_count());
        let has_fresh_api = drv.has_driver_fresh_position_api();
        if self.startup_hold_mask.is_some() {
            self.last_fresh_positions.fill(None);
        }
        for j in 0..dof {
            let age_fresh = self
                .ages_buf
                .get(j)
                .copied()
                .flatten()
                .is_some_and(|age| age <= STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            if age_fresh && rx_ok {
                if let Some(st) = self.rx_states.get(j) {
                    if st.position.is_finite() {
                        self.last_fresh_positions[j] = Some(st.position);
                        continue;
                    }
                }
            }
            if has_fresh_api
                && drv.fresh_joint_positions_into(
                    &[j],
                    STOPPED_DISABLE_FEEDBACK_MAX_AGE,
                    &mut self.pos_buf,
                )
                && self.pos_buf[0].is_finite()
            {
                self.last_fresh_positions[j] = Some(self.pos_buf[0]);
            }
        }

        // 4. Thermal check BEFORE hold TX: over-temperature is an approved protective disable.
        let temp_fb = drv.capabilities().temperature_feedback;
        if temp_fb && rx_ok && !ctrl.thermal_tripped.load(Ordering::Acquire) {
            let mut hot: Option<(usize, f32)> = None;
            for j in 0..dof {
                let fresh = self
                    .ages_buf
                    .get(j)
                    .copied()
                    .flatten()
                    .is_some_and(|age| age <= THERMAL_FEEDBACK_FRESHNESS_LIMIT);
                if fresh {
                    if let Some(st) = self.rx_states.get(j) {
                        if st.temperature.is_finite() && st.temperature > self.max_temperature {
                            hot = Some((j, st.temperature));
                            break;
                        }
                    }
                }
            }
            if let Some((hot_j, hot_temp)) = hot {
                ctrl.thermal_tripped.store(true, Ordering::Release);
                if let Some(ref mut sh) = shadow {
                    probe_wiring::capture(sh, |s| {
                        s.enqueue(crate::torque::shadow::ShadowInputKind::Thermal {
                            channel: hot_j as u8,
                            temperature_c: hot_temp,
                            live_intent: crate::torque::TorqueIntent::On,
                            live_is_torqued: true,
                            live_stopped: true,
                        });
                    });
                }
            }
        }

        if ctrl.thermal_tripped.load(Ordering::Acquire) {
            self.abort_operator_release_for_thermal(ctrl);
            if !ctrl.thermal_disable_confirmed.load(Ordering::Acquire) {
                let kind = DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::Thermal,
                };
                if !self.thermal_disable_started {
                    let before_disable = drv.release_budget_consumed();
                    match drv.begin_disable_torque_budgeted(kind, 0) {
                        Ok(TorqueProgress::Done(crate::driver::TorqueOutcome::Confirmed))
                            if drv.is_hardware_disarmed_confirmed() =>
                        {
                            self.thermal_disable_started = true;
                            ctrl.thermal_disable_confirmed.store(true, Ordering::Release);
                        }
                        Ok(TorqueProgress::Done(_)) => {
                            // Never falsely mark unconfirmed thermal disable as confirmed; retry.
                            self.thermal_disable_started = false;
                        }
                        Ok(TorqueProgress::Pending { .. }) => {
                            self.thermal_disable_started = true;
                        }
                        Err(_) => {
                            self.thermal_disable_started = false;
                        }
                    }
                    let after_disable = drv.release_budget_consumed();
                    ledger.charge_rx(after_disable.0.saturating_sub(before_disable.0), false);
                    ledger.charge_tx(after_disable.1.saturating_sub(before_disable.1));
                }
                if self.thermal_disable_started
                    && !ctrl.thermal_disable_confirmed.load(Ordering::Acquire)
                {
                    drv.sync_release_budget_limits(ledger.rx_remaining(), ledger.tx_remaining());
                    let before_poll = drv.release_budget_consumed();
                    match drv.poll_torque_budgeted(ledger.deadline(), ledger.rx_remaining()) {
                        Ok(TorqueProgress::Done(crate::driver::TorqueOutcome::Confirmed))
                            if drv.is_hardware_disarmed_confirmed() =>
                        {
                            ctrl.thermal_disable_confirmed.store(true, Ordering::Release);
                        }
                        Ok(TorqueProgress::Done(_)) => {
                            self.thermal_disable_started = false;
                        }
                        Ok(TorqueProgress::Pending { .. }) => {}
                        Err(_) => {
                            if !drv.torque_transition_pending() {
                                self.thermal_disable_started = false;
                            }
                        }
                    }
                    let after_poll = drv.release_budget_consumed();
                    let (rep_rx, rep_ex) = drv.take_last_poll_rx().unwrap_or((0, false));
                    ledger.charge_rx(
                        after_poll.0.saturating_sub(before_poll.0).max(rep_rx),
                        rep_ex,
                    );
                    ledger.charge_tx(after_poll.1.saturating_sub(before_poll.1));
                }
                if let Some(ref mut sh) = shadow {
                    probe_wiring::capture(sh, |s| s.drain_from_driver(drv));
                }
            }
            if self.startup_hold_mask.is_some() {
                self.publish_startup_hold_unconfirmed(ctrl);
            } else {
                ctrl.unheld_axis_mask.store((1u64 << dof) - 1, Ordering::Release);
            }
            let sample = self.capture_sample(drv, ctrl, captured_at, rx_ok);
            self.service_post_output(&mut release, ctrl, &ledger, owner_cap, false, now_fn);
            drop(release);
            let thermal_steady = thermal_confirmed && (release_seq > 1 || self.probe.is_post_exit());
            if let Some(ref mut sh) = shadow {
                probe_wiring::capture(sh, |s| s.observe_rest_pose_gate(sample.at, sample.rest_pose_gate));
            }
            self.probe.flush_slot(&mut shadow, thermal_steady, 0);
            self.publish_sample(ctrl, sample, stop_request);
            ctrl.ticks.fetch_add(1, Ordering::Release);
            self.probe.finish_tick(shadow.as_deref(), thermal_steady, 0);
            return;
        }

        // 5. Freshness / bus-loss check BEFORE hold TX:
        // DRV-F1 hard rule: Bus loss alone latches fault + marks holding unconfirmed; NEVER
        // issues `DisableProtective`.
        let numeric_ok = !rx_ok
            || self
                .rx_states
                .iter()
                .take(dof)
                .all(|st| st.position.is_finite());
        let all_bus_fresh =
            numeric_ok && drv.is_feedback_valid() && drv.feedback_all_within(dof, BUS_LOSS_TIMEOUT);
        if !all_bus_fresh {
            ctrl.holding_unconfirmed.store(true, Ordering::Release);
            let was_latched = ctrl.bus_loss_latched.swap(true, Ordering::AcqRel);
            if !was_latched {
                if let Some(ref mut sh) = shadow {
                    probe_wiring::capture(sh, |s| {
                        s.enqueue(crate::torque::shadow::ShadowInputKind::BusLoss {
                            device: 0,
                            multi_device_gap: false,
                            live_intent: crate::torque::TorqueIntent::On,
                            live_is_torqued: true,
                            live_stopped: true,
                        });
                    });
                }
            }
        }
        let startup_all_off_detached = self.startup_all_off_entry
            && ctrl.reason() == SafeHoldReason::StartupEnergized
            && self.startup_hold_mask == Some(0);
        if startup_all_off_detached {
            if drv.rt_ext().is_some() {
                drv.feedback_seqs_into(&mut self.feedback_sequences);
            } else {
                self.feedback_sequences.clear();
            }
            self.operator_release.observe_bus_loss_recovery(
                drv,
                ctrl,
                all_bus_fresh,
                rx_ok,
                ledger.rx_exhausted(),
                &self.rx_states,
                &self.ages_buf,
                &self.feedback_sequences,
            );
        } else {
            self.operator_release.clear_bus_loss_recovery();
        }

        let release_status = ctrl.operator_release_status();
        let all_axes = (1u64 << dof) - 1;
        let mut release_affected = 0;
        let operator_release_active = matches!(
            release_status,
            OperatorReleaseStatus::Pending | OperatorReleaseStatus::DisableUnconfirmed
        );
        if operator_release_active {
            let sample = self.capture_sample(drv, ctrl, captured_at, rx_ok && !ledger.rx_exhausted());
            if let Some(ref mut sh) = shadow {
                probe_wiring::capture(sh, |s| s.observe_rest_pose_gate(sample.at, sample.rest_pose_gate));
            }
            if release_status == OperatorReleaseStatus::Pending {
                let before = drv.release_budget_consumed();
                self.service_operator_release(drv, ctrl, &sample, drv_cap, now_fn());
                let after = drv.release_budget_consumed();
                ledger.charge_rx(after.0.saturating_sub(before.0), false);
                ledger.charge_tx(after.1.saturating_sub(before.1));
            }
            release_affected = drv.safe_hold_release_affected_mask() & all_axes;
            if ctrl.operator_release_confirmed() || release_affected == all_axes {
                ctrl.unheld_axis_mask.store(all_axes, Ordering::Release);
                drop(release);
                self.probe.flush_slot(&mut shadow, false, 0);
                self.publish_sample(ctrl, sample, stop_request);
                ctrl.ticks.fetch_add(1, Ordering::Release);
                self.probe.finish_tick(shadow.as_deref(), false, 0);
                return;
            }
        }

        // 6. Masked measured-position hold TX (zero planner calls; only joints with captured
        // fresh measured positions; never invents targets). When `gripper_is_pos_force`, the
        // driver's standalone single emitter (`set_external_pos_force_emitter(false)`) runs
        // inside `write_measured_hold_masked` under the same release cap (no output until fresh).
        let mut hold_mask = 0u64;
        for j in 0..dof {
            if let Some(pos) = self.last_fresh_positions[j] {
                if pos.is_finite() {
                    self.hold_targets[j] = JointTarget::position(pos);
                    hold_mask |= 1u64 << j;
                }
            }
        }
        // Preserve measured hold on every untouched axis. An axis whose disable may
        // have reached the bus must never receive hold again in this owner session.
        hold_mask &= !release_affected;
        let mut startup_pending_rx = 0;
        let mut startup_protected = 0;
        let mut startup_waiting_for_position = 0;
        let startup_first_release = self.startup_hold_mask.is_some()
            && std::mem::take(&mut self.startup_first_release);
        if let Some(allowed) = self.startup_hold_mask {
            let live = if startup_first_release {
                startup_waiting_for_position = allowed & !hold_mask;
                allowed
            } else {
                drv.rt_ext().map_or(0, |adapter| adapter.startup_hold_on_mask())
            };
            // An axis with pending post-TX evidence cannot transmit in this
            // release. One final RX intake can keep it eligible for the next.
            startup_pending_rx = allowed & !live & !release_affected;
            startup_protected = allowed & live & !release_affected;
            hold_mask &= allowed & live;
        }
        let j7_bit = self
            .gripper_index
            .filter(|&j| j < 64)
            .map_or(0u64, |j| 1u64 << j);
        let arm_hold_mask = hold_mask & !j7_bit;
        let has_arm_axes = (0..dof).any(|j| self.gripper_index != Some(j));
        let hold_started_at = now_fn();
        let mut sent_hold_mask = 0u64;
        let mut sent_arm_hold_mask = 0u64;
        let mut stale_hold_mask = 0u64;
        let mut unverified_mask = 0u64;
        let mut inhibited_mask = drv.rt_ext().map_or(0, |e| e.position_inhibit_mask()) & all_axes;
        let isolated_mask = drv.rt_ext().map_or(0, |e| e.isolated_axis_mask()) & all_axes;
        let mut hold_tx_failed = false;
        let mut hold_outcome_incomplete = false;
        let mut estop_hold_sent = false;
        let mut stopped_this_release = false;
        if hold_mask != 0 || (release_affected == 0 && self.gripper_is_pos_force && self.startup_hold_mask.is_none()) {
            let before_hold = drv.release_budget_consumed();
            stopped_this_release |= self.acknowledge_stops_for_safe_hold();
            drv.pos_force_mut().set_pending_pos_force_hold_hint(true);
            let hold_res = drv.write_measured_hold_masked(hold_mask, &self.hold_targets[..dof]);
            hold_tx_failed = hold_res.is_err();
            if let Ok(report) = hold_res {
                let outcome_complete = matches!(report.outcome, crate::driver::TxBatchOutcome::Complete);
                if !outcome_complete { hold_outcome_incomplete = true; }
                if report.sent_any { ctrl.hold_tx_count.fetch_add(1, Ordering::Release); }
                for j in 0..dof.min(report.dof) {
                    let is_j7 = self.gripper_index == Some(j);
                    if startup_first_release && report.joint_status[j] == crate::driver::JointHoldStatus::UnheldNoFreshFeedback {
                        startup_waiting_for_position |= hold_mask & (1u64 << j);
                    }
                    match report.joint_status[j] {
                        crate::driver::JointHoldStatus::Held => {
                            sent_hold_mask |= 1u64 << j;
                            if !is_j7 { sent_arm_hold_mask |= 1u64 << j; }
                        }
                        crate::driver::JointHoldStatus::HeldStaleTarget => {
                            sent_hold_mask |= 1u64 << j;
                            stale_hold_mask |= 1u64 << j;
                            if !is_j7 { sent_arm_hold_mask |= 1u64 << j; }
                        }
                        crate::driver::JointHoldStatus::UnheldNoVerifiedMode if j < 64 => { unverified_mask |= 1u64 << j; }
                        crate::driver::JointHoldStatus::Inhibited if j < 64 => { inhibited_mask |= 1u64 << j; }
                        crate::driver::JointHoldStatus::UnheldTxFailed
                        | crate::driver::JointHoldStatus::UnheldNoFreshFeedback
                        | crate::driver::JointHoldStatus::Queued
                            if j < 64 && !is_j7 && (arm_hold_mask & (1u64 << j)) != 0 => { hold_tx_failed = true; }
                        _ => {}
                    }
                }
                let held_relevant_axis = if has_arm_axes { sent_arm_hold_mask != 0 } else { sent_hold_mask != 0 };
                let partial_latch = inhibited_mask != 0 || isolated_mask != 0;
                estop_hold_sent = report.sent_any
                    && outcome_complete
                    && held_relevant_axis
                    && (unverified_mask & arm_hold_mask) == 0
                    && !partial_latch;
                if sent_hold_mask == 0 && report.sent_any && outcome_complete && !partial_latch {
                    sent_hold_mask = hold_mask;
                    sent_arm_hold_mask = arm_hold_mask;
                }
                if let Some(j7) = self.gripper_index {
                    if self.gripper_is_pos_force
                        && j7 < report.dof
                        && matches!(report.joint_status[j7], crate::driver::JointHoldStatus::Held | crate::driver::JointHoldStatus::HeldStaleTarget)
                    {
                        ctrl.j7_tx_count.fetch_add(1, Ordering::Release);
                        sent_hold_mask |= 1u64 << j7;
                        if report.joint_status[j7] == crate::driver::JointHoldStatus::HeldStaleTarget { stale_hold_mask |= 1u64 << j7; }
                    }
                }
            }
            if unverified_mask != 0 {
                let _ = drv.joint_mode_mut().request_mode_readback_budgeted(unverified_mask);
            }
            let after_hold = drv.release_budget_consumed();
            ledger.charge_rx(after_hold.0.saturating_sub(before_hold.0), false);
            ledger.charge_tx(after_hold.1.saturating_sub(before_hold.1));
            if let Some(ref mut sh) = shadow { probe_wiring::capture(sh, |s| s.drain_from_driver(drv)); }
        }
        inhibited_mask |= drv.rt_ext().map_or(0, |e| e.position_inhibit_mask()) & all_axes;
        ctrl.inhibited_axis_mask.store(inhibited_mask, Ordering::Release);
        ctrl.isolated_axis_mask.store(isolated_mask, Ordering::Release);
        let hold_coverage = (if self.startup_hold_mask.is_some() {
            sent_hold_mask & !stale_hold_mask
        } else {
            sent_hold_mask
        }) & !(inhibited_mask | isolated_mask);
        ctrl.unheld_axis_mask.store(all_axes & !hold_coverage, Ordering::Release);
        let has_hold_evidence = if all_bus_fresh {
            let zero_arm_frames = has_arm_axes && sent_arm_hold_mask == 0;
            let unconfirmed = unverified_mask != 0
                || inhibited_mask != 0
                || isolated_mask != 0
                || hold_tx_failed
                || hold_outcome_incomplete
                || zero_arm_frames
                || (self.startup_hold_mask.is_some() && hold_coverage != all_axes);
            ctrl.holding_unconfirmed.store(unconfirmed, Ordering::Release);
            !unconfirmed && sent_hold_mask != 0
        } else {
            false
        };
        if estop_hold_sent
            && !hold_tx_failed
            && (self.startup_hold_mask.is_none() || has_hold_evidence)
        {
            self.confirmed_estop = self.confirmed_estop.max(estop_request);
        }
        if let Some(ref mut sh) = shadow {
            // One checkpoint per tick; with no hold attempted both masks are empty.
            let checkpoint_now = drv.clock_now();
            probe_wiring::capture(sh, |s| {
                s.enqueue_at(
                    checkpoint_now,
                    crate::torque::shadow::ShadowInputKind::LiveHoldCheckpoint {
                        hold_mask: crate::torque::ChannelMask(sent_hold_mask as u32),
                        stale_held_mask: crate::torque::ChannelMask(stale_hold_mask as u32),
                        contended: false,
                        escalated: false,
                        live_intent: crate::torque::TorqueIntent::On,
                        live_is_torqued: true,
                        live_stopped: true,
                    },
                );
            });
        }

        let mut sample = self.capture_sample(drv, ctrl, captured_at, rx_ok);
        let ordinary_steady = (release_seq > 1 || self.probe.is_post_exit())
            && !operator_release_active
            && !stopped_this_release;
        if let Some(ref mut sh) = shadow {
            probe_wiring::capture(sh, |s| s.observe_rest_pose_gate(sample.at, sample.rest_pose_gate));
        }
        self.probe.flush_slot(&mut shadow, ordinary_steady, 0);
        if !ledger.rx_exhausted() {
            self.capture_operator_release_rest(&mut sample);
        }
        if let Some(allowed) = self.startup_hold_mask.as_mut() {
            let mut next = hold_mask & sent_hold_mask & !stale_hold_mask;
            let mut late_on = 0;
            if startup_pending_rx != 0 {
                let before_rx = drv.release_budget_consumed();
                if ledger.rx_remaining() != 0 && drv.clock_now() < drv_cap {
                    match drv.read_joint_states_safe_hold(
                        &mut self.rx_states,
                        drv_cap,
                        ledger.rx_remaining(),
                    ) {
                        Ok((frames, exhausted)) => {
                            let used = drv.release_budget_consumed().0.saturating_sub(before_rx.0);
                            ledger.charge_rx(used.max(frames), exhausted);
                        }
                        Err(_) => ledger.charge_rx(drv.release_budget_consumed().0.saturating_sub(before_rx.0), true),
                    }
                }
                late_on = startup_pending_rx & drv.rt_ext().map_or(0, |ext| ext.startup_hold_on_mask());
            }
            // Late On belongs to the preceding request until the next hold.
            // Only aged survey positions can seed a new hold-authorizing poll.
            let protected = (startup_protected | late_on) & !startup_waiting_for_position;
            let poll_mask = all_axes & !sent_hold_mask & !protected & !release_affected;
            next |= late_on;
            if !startup_first_release {
                // A refusal without a TX leaves its valid witness available.
                // A potentially delivered frame replaces or invalidates it at the driver.
                let still_live = drv.rt_ext().map_or(0, |adapter| adapter.startup_hold_on_mask());
                next |= startup_protected & !sent_hold_mask & still_live;
            }
            if poll_mask != 0 {
                if let Some(adapter) = drv.rt_ext_mut() {
                    next |= adapter.poll_startup_hold(poll_mask, startup_waiting_for_position, drv_cap);
                }
            }
            *allowed &= next;
        }
        self.service_post_output(&mut release, ctrl, &ledger, owner_cap, stopped_this_release, now_fn);
        drop(release);
        self.hold_tail_max = self.hold_tail_max.max(now_fn().saturating_duration_since(hold_started_at));
        let published = self.publish_sample(ctrl, sample, stop_request);
        if published && has_hold_evidence && !ctrl.holding_unconfirmed.load(Ordering::Acquire) {
            ctrl.progress.confirm_hold(progress_entry);
        }
        ctrl.ticks.fetch_add(1, Ordering::Release);
        self.probe.finish_tick(shadow.as_deref(), ordinary_steady, 0);
    }

    /// Runs the periodic SAFE-HOLD loop on the exclusively owned driver until an explicit
    /// `ProcessExit` protective disable is requested via [`SafeHoldControl::request_process_exit_disable`],
    /// returning the requested `hard_deadline`.
    ///
    /// Performs zero heap allocations, zero frees, and zero mutex locks per tick.
    pub fn run_loop_until_process_exit<FNow, FSleep>(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        reason: SafeHoldReason,
        now_fn: FNow,
        sleep_dur: FSleep,
    ) -> Option<Instant>
    where
        FNow: FnMut() -> Instant,
        FSleep: FnMut(Duration),
    {
        self.run_loop_until_process_exit_with_shadow(drv, ctrl, reason, now_fn, sleep_dur, None)
    }

    /// Shadow-aware variant of [`Self::run_loop_until_process_exit`]: emits causal SAFE-HOLD
    /// shadow events and flushes at every tick's outer post-write boundary with zero allocs/locks.
    pub fn run_loop_until_process_exit_with_shadow<FNow, FSleep>(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        reason: SafeHoldReason,
        mut now_fn: FNow,
        mut sleep_dur: FSleep,
        mut shadow: Option<&mut crate::torque::shadow::ShadowRuntime>,
    ) -> Option<Instant>
    where
        FNow: FnMut() -> Instant,
        FSleep: FnMut(Duration),
    {
        if !self.periodic_driver_io_allowed {
            self.publish_startup_hold_unconfirmed(ctrl);
            ctrl.mark_active(reason);
            while !ctrl.process_exit_requested() {
                ctrl.progress.enter(super::writer_monitor::Phase::SafeHold);
                ctrl.ticks.fetch_add(1, Ordering::Release);
                std::thread::park_timeout(Duration::from_millis(10));
            }
            return Some(ctrl.process_exit_deadline());
        }
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.prepare_driver_on_entry(drv);
        }));
        ctrl.mark_active(reason);
        self.probe.enter_main_loop();
        let period = self.period.max(Duration::from_millis(1));
        loop {
            if ctrl.operator_release_confirmed() {
                return None;
            }
            if ctrl.process_exit_requested.load(Ordering::Acquire) {
                return Some(ctrl.process_exit_deadline());
            }
            let tick_start = std::panic::catch_unwind(std::panic::AssertUnwindSafe(&mut now_fn))
                .unwrap_or_else(|_| Instant::now());
            let release_deadline = tick_start + period;
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                self.step_driver_with_shadow(
                    drv,
                    ctrl,
                    release_deadline,
                    &mut now_fn,
                    shadow.as_deref_mut(),
                );
            }));
            if ctrl.process_exit_requested.load(Ordering::Acquire) {
                continue;
            }
            let tick_end = std::panic::catch_unwind(std::panic::AssertUnwindSafe(&mut now_fn))
                .unwrap_or_else(|_| Instant::now());
            let elapsed = tick_end.saturating_duration_since(tick_start);
            if let Some(rem) = period.checked_sub(elapsed) {
                if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sleep_dur(rem)))
                    .is_err()
                {
                    std::thread::sleep(rem);
                }
            }
        }
    }

    /// Runs the periodic SAFE-HOLD loop on the exclusively owned driver until an explicit
    /// `ProcessExit` protective disable is requested via [`SafeHoldControl::request_process_exit_disable`],
    /// then executes bounded `DisableProtective { ProcessExit }` and marks SAFE-HOLD exited.
    ///
    /// Performs zero heap allocations, zero frees, and zero mutex locks per SAFE-HOLD tick.
    pub fn run_loop<FNow, FSleep>(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        reason: SafeHoldReason,
        now_fn: FNow,
        sleep_dur: FSleep,
    ) -> PanicDisableOutcome
    where
        FNow: FnMut() -> Instant,
        FSleep: FnMut(Duration),
    {
        self.run_loop_with_shadow(drv, ctrl, reason, now_fn, sleep_dur, None)
    }

    /// Runs the periodic SAFE-HOLD loop indefinitely after a failed/unconfirmed/timed-out
    /// `ProcessExit` disable so an energized or unconfirmed driver is NEVER dropped (DRV-F1 B5).
    pub fn run_post_exit_hold_forever<FNow, FSleep>(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        mut now_fn: FNow,
        mut sleep_dur: FSleep,
        mut shadow: Option<&mut crate::torque::shadow::ShadowRuntime>,
    ) -> !
    where
        FNow: FnMut() -> Instant,
        FSleep: FnMut(Duration),
    {
        if !self.periodic_driver_io_allowed {
            loop {
                std::thread::park();
            }
        }
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.prepare_driver_on_entry(drv);
        }));
        self.probe.enter_post_exit_loop();
        let period = self.period.max(Duration::from_millis(1));
        loop {
            let tick_start = std::panic::catch_unwind(std::panic::AssertUnwindSafe(&mut now_fn))
                .unwrap_or_else(|_| Instant::now());
            let release_deadline = tick_start + period;
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                self.step_driver_with_shadow(
                    drv,
                    ctrl,
                    release_deadline,
                    &mut now_fn,
                    shadow.as_deref_mut(),
                );
            }));
            let tick_end = std::panic::catch_unwind(std::panic::AssertUnwindSafe(&mut now_fn))
                .unwrap_or_else(|_| Instant::now());
            let elapsed = tick_end.saturating_duration_since(tick_start);
            if let Some(rem) = period.checked_sub(elapsed) {
                if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sleep_dur(rem)))
                    .is_err()
                {
                    std::thread::sleep(rem);
                }
            }
        }
    }

    /// Shadow-aware variant of [`Self::run_loop`] (used by Legacy SAFE-HOLD extraction).
    pub fn run_loop_with_shadow<FNow, FSleep>(
        &mut self,
        drv: &mut dyn ArmDriver,
        ctrl: &SafeHoldControl,
        reason: SafeHoldReason,
        mut now_fn: FNow,
        mut sleep_dur: FSleep,
        mut shadow: Option<&mut crate::torque::shadow::ShadowRuntime>,
    ) -> PanicDisableOutcome
    where
        FNow: FnMut() -> Instant,
        FSleep: FnMut(Duration),
    {
        let Some(hard_deadline) = self.run_loop_until_process_exit_with_shadow(
            drv,
            ctrl,
            reason,
            &mut now_fn,
            &mut sleep_dur,
            shadow.as_deref_mut(),
        ) else {
            return PanicDisableOutcome::Confirmed;
        };
        let origin = Instant::now();
        let remaining = hard_deadline.saturating_duration_since(origin);
        let (coop_deadline, _) = panic_disable_deadlines(origin, remaining);
        let coop_budget = coop_deadline.saturating_duration_since(origin);
        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            bounded_panic_disable_driver_until(drv, coop_deadline, hard_deadline, coop_budget)
        }))
        .unwrap_or_else(|_| {
            PanicDisableOutcome::Failed("panic during safe-hold process-exit disable".into())
        });
        if let Some(ref mut sh) = shadow {
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                sh.enqueue(crate::torque::shadow::ShadowInputKind::ProcessExit {
                    live_intent: crate::torque::TorqueIntent::On,
                    live_is_torqued: !ctrl.thermal_disable_confirmed.load(Ordering::Acquire),
                    live_stopped: true,
                });
                match &outcome {
                    PanicDisableOutcome::Confirmed
                    | PanicDisableOutcome::Unconfirmed
                    | PanicDisableOutcome::NoDriver => {
                        sh.drain_from_driver(drv);
                    }
                    PanicDisableOutcome::TimedOut | PanicDisableOutcome::Failed(_) => {
                        sh.record_external_staging_loss(1);
                    }
                }
                sh.flush_deferred_steps();
            }));
        }
        // Publish outcome and wake caller FIRST so failed/unconfirmed/timed-out ProcessExit never
        // hangs caller; retain sole driver ownership in SAFE-HOLD on any non-confirmed outcome (B5).
        ctrl.record_process_exit_outcome_lockfree(&outcome);
        ctrl.mark_exited();
        let disarmed = matches!(
            outcome,
            PanicDisableOutcome::Confirmed | PanicDisableOutcome::NoDriver
        ) || std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            drv.is_hardware_disarmed_confirmed()
        }))
        .unwrap_or(false);
        if !disarmed {
            self.run_post_exit_hold_forever(drv, ctrl, now_fn, sleep_dur, shadow);
        }
        outcome
    }
}

#[cfg(test)]
mod release_tests;
mod post_output;
