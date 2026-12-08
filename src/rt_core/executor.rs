//! Synchronous RT executor owning one arm's [`ArmCore`] (`SupervisorInner`) and bus endpoint
//! (armd 1.6 RT stage 3, step 1).
//!
//! The executor runs on its own OS thread (`armd-control`) without a Tokio runtime handle:
//! it sleeps until absolute `CLOCK_MONOTONIC` releases (`clock_nanosleep` with `TIMER_ABSTIME`
//! on Linux), skips missed releases while preserving real elapsed `dt`, and executes each
//! release in exact order through [`super::ops::ReleaseEngine`]. Diagnostics, two-phase
//! gripper-calibration persistence, E-stop waiter resolution, and payload reclamation run off
//! the executor thread.

use std::any::Any;
use std::cell::Cell;
use std::collections::{HashMap, VecDeque};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle, Thread, ThreadId};
use std::time::{Duration, Instant};

use rtrb::{Consumer, Producer, RingBuffer};

#[allow(unused_imports)]
use super::{
    broker, budget, config_iface, ids, mailbox, ops, publish, recorder, reply_router,
    requests, rt_gate, safe_hold, sched, session, stream, urgent,
};
use super::broker::{BootId, Broker, Capacities, ClientId};
use super::config_iface::{ConfigDomain, ConfigProposal, Reservation};
use super::ids::ArmId;
use super::mailbox::TargetWriter;
use super::ops::{
    CoreOps, PlanSlot, PlanningSnapshot, ReleaseEngine, SubReleaseBudget, SubReleaseWakeKind,
    MAX_SERVICE_WAKES,
};
use super::publish::{Snapshot, StateHub};
use super::sched::{MemoryLock, RtReadiness, RtSchedConfig};
use super::urgent::{
    urgent_stop_channel, RetiredStopPayloads, StopRequests, UrgentStop, UrgentStopClient,
    UrgentStopError, UrgentStopOutcome, URGENT_STOP_CAPACITY,
};
use crate::diagnostics::tick::{
    LockPhases, PostOverrunPhasesUs, ReleasePhasesUs, ThreadUsage, TickSample, UsageMark,
    RELEASE_FLAG_CLEAR_OK, RELEASE_FLAG_CLEAR_REFUSED, RELEASE_FLAG_ESTOP_APPLIED,
    RELEASE_FLAG_INJECT_ALLOC, RELEASE_FLAG_SAFETY_LATCH, RELEASE_FLAG_THERMAL_TRIP,
    RELEASE_FLAG_WATCHDOG_LATCH,
};
use crate::model::{ArmObservation, GripperPolicy, JawOpening};
use crate::safety::{
    ClearFaultError, FaultKind, SafetyError, SafetyLogEvent, SafetyState, FAULT_ARC_POOL_CAPACITY,
    FORMATTED_FAULT_ARC_POOL_CAPACITY, JOINT_LIMIT_ARC_POOL_CAPACITY, SAFETY_LOG_CAPACITY,
};
use crate::supervisor::{ArmError, PendingZeroCheckPersist, SupervisorInner};

/// Elapsed time above which a tick counts as late in the log (as in 1.5).
pub const LATE_LOG_AFTER: Duration = Duration::from_millis(80);

/// Capacity of the off-thread diagnostics ring (`TickSample`).
pub const DIAG_RING_CAPACITY: usize = 256;
/// Capacity of the pre-reserved 1-to-1 maintenance request/reply rings.
pub const MAINT_QUEUE_CAPACITY: usize = 16;
/// Capacity of the E-stop acknowledgement ring (`armd-control` -> `EstopRegistry`).
pub const ESTOP_ACK_CAPACITY: usize = 64;
/// Bounded capacity of the off-thread fault-state `Arc<SafetyState>` reclamation ring.
pub const RECLAIM_STATE_CAPACITY: usize = 64;
/// Bounded capacity of the off-thread retired `ActiveTrajectory` reclamation ring.
pub const RECLAIM_TRAJ_CAPACITY: usize = 8;
/// Capacity of the persistence reply ring (`armd-control` -> `armd-persist` / `OffThreadSinks`).
/// Strictly carries 1-to-1 `PersistCmd` replies (never unsolicited job reclamation).
pub const PERSIST_REP_CAPACITY: usize = 8;
/// Lock-free SPSC capacity for off-thread reclamation (runtime rejected persistence jobs,
/// deferred `legacy_j6` warnings, and clean-exit overflow payloads when consumer rings stay full).
/// Sized strictly >= `17 maint + 6 persist + 12 runtime jobs/logs + 64 pending_estop_acks + 64 retired states + 64 retired stops + 8 retired trajectories + 4 retired zero-check contexts`.
const OFFLOAD_RECLAIM_CAPACITY: usize = MAINT_QUEUE_CAPACITY
    + 1
    + 6
    + 12
    + ESTOP_ACK_CAPACITY
    + RECLAIM_STATE_CAPACITY
    + URGENT_STOP_CAPACITY
    + RECLAIM_TRAJ_CAPACITY
    + 4
    + 2;

mod owner;
pub(crate) mod driver_release;
#[cfg(any(test, feature = "testing"))]
#[doc(hidden)]
pub use driver_release::testing_run_executor_release_end;
pub use owner::{
    check_adapter_tx_grant, executor_admission, follower_admission,
    follower_admission_with_feetech_qualification, AdapterStatus, AdmissionRefusal,
    FollowerRefusal, ADAPTER_STATUS,
};
#[cfg(unix)]
pub use owner::StartupDeviceLock;
pub use owner::{
    check_executor_profile_eligibility, is_executor_qualified_follower, resolve_startup_owner,
    resolve_startup_owner_with_feetech_qualification,
    validate_startup_owner, OwnerSource, RequestedRtOwner, ResolvedStartupOwner, RtOwner, StartupOwnerSource,
};

mod stats;
pub use stats::{AtomicAllocCounters, ExecutorStats, MonotonicStatsSnapshot};
mod maintenance;
pub use maintenance::{BaselineIdentity, BaselineTakeReply, MaintenanceOp, MaintenanceResult, OwnerError};
pub(crate) use maintenance::MaintClient;
use maintenance::{MaintReply, MaintRequest};
#[cfg(test)]
use maintenance::{MaintClientInner, MaintWaiter};
mod estop;
pub use estop::EstopAck;
pub(crate) use estop::{EstopRegistry, EstopWait};
// Kept reachable at the pre-split path `crate::rt_core::executor::ESTOP_REGISTRY_CAPACITY`.
#[allow(unused_imports)]
pub(crate) use estop::ESTOP_REGISTRY_CAPACITY;
mod hooks;
pub use hooks::{ExecutorClock, ParkedAlloc, PersistTestHooks, TailAllocProbe};
mod sinks;
pub(crate) use sinks::{DiagAmend, OffThreadSinks};
use sinks::OffloadReclaim;
mod broker_dispatch;
mod lifecycle;
mod servo_dispatch;
mod handle;
mod startup;
mod prespawn;
pub use prespawn::PrespawnedExecutor;
#[cfg(not(target_arch = "wasm32"))]
pub(crate) use prespawn::ParkedWorker;
pub(crate) mod start_state;
pub(crate) mod startup_restore;
pub use startup_restore::STARTUP_RESTORE_BUDGET;
mod teardown;
mod control_state;
mod control_persist;
mod persist_worker;
mod periodic;
mod control_loop;
pub use broker_dispatch::BrokerDispatchError;
pub(crate) use broker_dispatch::BrokerDispatcher;
use broker_dispatch::{truncate_rt_diagnostic, ZeroCheckContextStore, ZeroCheckStageError};
pub(crate) use lifecycle::{
    HandbackFailure, LifecycleControl, LC_OWNER_DISARMED_EXITED, LC_OWNER_HANDED_BACK,
    LC_OWNER_PROCESS_EXIT_DONE, LC_OWNER_SAFE_HOLD, LC_REQ_COMMIT_SHUTDOWN, LC_REQ_HANDBACK,
    LC_REQ_ORDINARY_STOP, LC_REQ_PROCESS_EXIT,
};
// Kept reachable at the pre-split path `crate::rt_core::executor::LC_REQ_NONE`.
#[allow(unused_imports)]
pub(crate) use lifecycle::LC_REQ_NONE;
use lifecycle::{
    join_or_detach_until, ControlExitState, PublishGate, RtExecutorShared, SerialDrainGuard,
    COMMIT_ACCEPTED, COMMIT_REFUSED, COMMIT_TIMED_OUT, DEFAULT_HANDBACK_PUBLISH_GATE_TIMEOUT,
    HB_HANDED_BACK, HB_SAFE_HOLD, HB_TIMED_OUT, RT_STATE_RUNNING,
};
pub(crate) use servo_dispatch::{
    ServoCommandOutcome, ServoCommandSubmitError, ServoCommandWaiter, ServoTargetDispatcher,
};
pub use servo_dispatch::{TargetWriterGuard, TargetWriterHandle};
use servo_dispatch::ServoStreamReplySink;
pub use handle::RtExecutorHandle;
pub(crate) use startup::{transfer, SpawnExecutorError, StartupReadyPayload};
pub(crate) use startup::StartupGate;
#[cfg(feature = "testing")]
#[doc(hidden)]
pub use startup::StartupRaceHooks;
use startup::{push_offload_no_rt_free, StartupAbortGuard};
pub(crate) use teardown::{core_is_confirmed_disarmed, core_is_confirmed_disarmed_or_probe_until};
use teardown::{
    finalize_process_exit_or_retain_safe_hold, mark_control_exited, run_bounded_teardown_disable,
    run_executor_safe_hold, stop_and_join_persist_bounded, TeardownDisable,
};
pub use control_state::forward_deferred_safety_logs;
use control_state::{ControlState, WatchdogParkPlan, WholeReleaseAllocGuard};
use persist_worker::{start_persist_worker, PersistCmd, PersistPublishOutcome, PersistReply};
pub use periodic::{
    account_periodic_overrun_on_panic_exit, run_periodic, run_periodic_with_clock,
    run_periodic_with_deadline, run_periodic_with_deadline_and_clock, Releases,
};
use periodic::{mono_now_ns, sleep_until_ns, wait_for_next_release, WaitOutcome};
thread_local! {
    static IN_RT_RELEASE: Cell<bool> = const { Cell::new(false) };
    static ON_RT_CONTROL_THREAD: Cell<bool> = const { Cell::new(false) };
}

/// True while the current thread is inside an RT release or sub-release wake.
pub fn in_rt_release() -> bool {
    IN_RT_RELEASE.with(Cell::get)
}

/// True while the current thread is marked as the RT executor control thread
/// (`armd-control`), from thread entry to exit and independent of [`ReleaseGuard`].
pub fn on_rt_control_thread() -> bool {
    ON_RT_CONTROL_THREAD.with(Cell::get)
}

/// Panics if invoked while inside an RT release (asserted on Tokio / legacy lock entry paths).
pub fn assert_not_in_rt_release(site: &'static str) {
    assert!(
        !in_rt_release(),
        "forbidden Tokio or legacy supervisor lock entry during RT release at {site}"
    );
}

/// Panics if invoked on the RT executor control thread (asserted on legacy supervisor lock
/// entry and async poll paths, independent of [`ReleaseGuard`]).
pub fn assert_not_on_rt_control_thread(site: &'static str) {
    assert!(
        !on_rt_control_thread(),
        "forbidden legacy supervisor lock entry on RT control thread at {site}"
    );
}

/// RAII thread-local guard active during every RT executor release and sub-release wake.
pub struct ReleaseGuard(bool);

impl ReleaseGuard {
    pub fn enter() -> Self {
        Self(IN_RT_RELEASE.with(|flag| flag.replace(true)))
    }
}

impl Drop for ReleaseGuard {
    fn drop(&mut self) {
        IN_RT_RELEASE.with(|flag| flag.set(self.0));
    }
}

/// RAII thread-local guard marking the RT executor control thread (`armd-control`) from
/// thread entry to exit, independent of [`ReleaseGuard`].
///
/// Intentionally `!Send` and `!Sync` so the guard is always dropped on the thread it marked.
pub struct ControlThreadGuard {
    prev: bool,
    _not_send: std::marker::PhantomData<*mut ()>,
}

impl ControlThreadGuard {
    pub fn enter() -> Self {
        Self {
            prev: ON_RT_CONTROL_THREAD.with(|flag| flag.replace(true)),
            _not_send: std::marker::PhantomData,
        }
    }
}

impl Drop for ControlThreadGuard {
    fn drop(&mut self) {
        ON_RT_CONTROL_THREAD.with(|flag| flag.set(self.prev));
    }
}

/// What the executor thread does if a release panics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanicPolicy {
    /// Latch E-stop, flush logs, and terminate the daemon (production `armd` binary).
    AbortProcess,
    /// Latch E-stop, drain pending maintenance/E-stop waiters, and exit the thread cleanly (tests).
    StopExecutor,
}

/// Configuration for starting [`RtExecutor`].
#[derive(Debug, Clone)]
pub struct ExecutorConfig {
    pub period: Duration,
    pub boot: BootId,
    pub capacities: Capacities,
    pub rt_sched: RtSchedConfig,
    pub memory_lock: MemoryLock,
    pub alloc_timing: bool,
    pub panic_policy: PanicPolicy,
    pub apply_rt_sched: bool,
    /// Safety margin reserved before `release_deadline` so Window-2 sub-release wakes
    /// (sleep + poll) complete before `period - sub_release_margin` (`>= 4 ms` on SG2002).
    pub sub_release_margin: Duration,
}

impl ExecutorConfig {
    /// Deterministic test defaults: normal OS scheduling, no process exit on panic.
    pub fn for_tests(period: Duration) -> Self {
        Self {
            period,
            boot: BootId(1),
            capacities: Capacities::default(),
            rt_sched: RtSchedConfig::default(),
            memory_lock: MemoryLock::Skipped("test".into()),
            alloc_timing: false,
            panic_policy: PanicPolicy::StopExecutor,
            apply_rt_sched: false,
            sub_release_margin: SubReleaseBudget::default_margin_for_period(period),
        }
    }

    /// Overrides the Window-2 sub-release safety margin (`period - margin`).
    pub fn with_sub_release_margin(mut self, margin: Duration) -> Self {
        self.sub_release_margin = margin;
        self
    }
}












pub use super::reply_router::{
    AckCommitGuard, ConnectionReplySink, ConnectionSlotToken, ExternalDestinationPolicy,
    ExternalReplySink, ExternalSubmitError, ReplyRouterStats, WsWireAckTracker,
};
use super::reply_router::ActionReplyRouter;















#[allow(clippy::too_many_arguments)]
fn control_thread_main(
    core: Box<SupervisorInner>,
    engine: ReleaseEngine,
    cfg: ExecutorConfig,
    initial_generation: u64,
    stop_requests_init: super::urgent::StopRequests,
    closed_bitset_init: Arc<super::requests::actions::ClosedBitset>,
    startup_gate: StartupGate,
    startup_buffers: startup::StartupBuffers,
    control_stop: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    teardown_disable: Arc<TeardownDisable>,
    lifecycle: Arc<LifecycleControl>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    stats: Arc<ExecutorStats>,
    control_sched: Arc<Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    control_period_us: Arc<AtomicU64>,
    diag_tx: Producer<TickSample>,
    diag_amend_tx: Producer<DiagAmend>,
    maint_req_rx: Consumer<MaintRequest>,
    maint_rep_tx: Producer<MaintReply>,
    estop_ack_tx: Producer<EstopAck>,
    estop_overflow_gen: Arc<AtomicU64>,
    reclaim_state_tx: Producer<Arc<SafetyState>>,
    reclaim_stop_tx: Producer<RetiredStopPayloads>,
    reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    reclaim_return_rx: Consumer<Arc<SafetyState>>,
    safety_log_tx: Producer<SafetyLogEvent>,
    shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    persist_job_tx: Producer<PendingZeroCheckPersist>,
    persist_cmd_rx: Consumer<PersistCmd>,
    persist_rep_tx: Producer<PersistReply>,
    watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    offload_reclaim_tx: Producer<OffloadReclaim>,
    persist_wake: Thread,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    estop_state: Arc<crate::rt_core::urgent::EstopState>,
    hub: Arc<StateHub>,
    hooks: PersistTestHooks,
) {
    // Hold sole ownership of `core` and preallocated `safe_hold_bufs` OUTSIDE an outer
    // `catch_unwind` spanning the entire `armd-control` thread lifecycle (startup setup,
    // activation, main loop, release tail, and post-loop cleanup) so no unexpected unwind can
    // ever drop an energized or unconfirmed driver (Blocker 3).
    let mut core_slot: Option<Box<SupervisorInner>> = Some(core);
    let cold_mount = startup_buffers.seed_mounted_feedback;
    let mut startup_buffers = Some(startup_buffers);
    let mut safe_hold_bufs_slot: Option<super::safe_hold::SafeHoldBuffers> = None;
    let mut abort_guard = StartupAbortGuard {
        settled: false,
        gate: startup_gate.clone(),
        estop_state: Arc::clone(&estop_state),
        exited: Arc::clone(&exited),
        hub: Arc::clone(&hub),
    };
    let outer_period = cfg.period;
    let outer_panic_policy = cfg.panic_policy;
    let outer_startup_gate = startup_gate.clone();
    let outer_control_stop = Arc::clone(&control_stop);
    let outer_exited = Arc::clone(&exited);
    let outer_control_exited_cv = Arc::clone(&control_exited_cv);
    let outer_teardown_disable = Arc::clone(&teardown_disable);
    let outer_lifecycle = Arc::clone(&lifecycle);
    let outer_internal_fault_lane = Arc::clone(&internal_fault_lane);
    let outer_estop_state = Arc::clone(&estop_state);
    let outer_hub = Arc::clone(&hub);
    let outer_hooks = hooks.clone();
    let outer_clock_hook = hooks.clock.clone();

    let outer_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        control_thread_main_inner(
            &mut core_slot,
            &mut safe_hold_bufs_slot,
            &mut abort_guard.settled,
            engine,
            cfg,
            initial_generation,
            stop_requests_init,
            closed_bitset_init,
            startup_gate,
            &mut startup_buffers,
            control_stop,
            exited,
            control_exited_cv,
            teardown_disable,
            lifecycle,
            internal_fault_lane,
            stats,
            control_sched,
            control_period_us,
            diag_tx,
            diag_amend_tx,
            maint_req_rx,
            maint_rep_tx,
            estop_ack_tx,
            estop_overflow_gen,
            reclaim_state_tx,
            reclaim_stop_tx,
            reclaim_traj_tx,
            reclaim_macro_tx,
            #[cfg(feature = "policy-runtime")]
            reclaim_policy_tx,
            reclaim_return_rx,
            safety_log_tx,
            shutdown_hold_error,
            persist_job_tx,
            persist_cmd_rx,
            persist_rep_tx,
            watchdog_plan_rx,
            offload_reclaim_tx,
            persist_wake,
            persist_official_untouched,
            publish_timed_out_action,
            estop_state,
            hub,
            hooks,
        );
    }));

    if outer_res.is_err() {
        outer_estop_state.request_safe_hold_entry();
        outer_internal_fault_lane.latch_control_safe_hold_fence();
        tracing::error!("RT executor thread hit outer unwind boundary; retaining driver ownership");
        if let Some(core) = core_slot.take() {
            let cold_mount_unsettled = cold_mount && !abort_guard.settled;
            let disarmed = core_is_confirmed_disarmed(&core);
            if !abort_guard.settled {
                if disarmed {
                    outer_startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                        "RT executor panicked during startup setup".into(),
                    ));
                } else {
                    outer_startup_gate.try_settle_failed(
                        SpawnExecutorError::FatalDetachedSafeHold {
                            msg: "RT executor panicked during startup setup (driver held in SAFE-HOLD)"
                                .into(),
                            safe_hold: Arc::clone(&outer_lifecycle.safe_hold),
                            control_stop: Arc::clone(&outer_control_stop),
                        },
                    );
                }
                abort_guard.settled = true;
            }
            if disarmed {
                outer_lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                drop(core);
                mark_control_exited(&outer_exited, &outer_control_exited_cv, &outer_hub);
                if !outer_lifecycle.safe_hold.progress.tripped() && matches!(outer_panic_policy, PanicPolicy::AbortProcess) {
                    crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
                    std::process::exit(1);
                }
            } else {
                let bufs = safe_hold_bufs_slot.take().or_else(|| {
                    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        let mut b = super::safe_hold::SafeHoldBuffers::from_config(
                            &core.config,
                            outer_period,
                        );
                        b.attach_stop_mirrors(
                            Arc::clone(&outer_estop_state),
                            Arc::clone(&core.estop_applied),
                            core.stop_requests.clone(),
                        );
                        b.mirror_from_core(&core);
                        if cold_mount_unsettled {
                            b.fence_uncommissioned_mount();
                        }
                        b
                    }))
                    .ok()
                });
                if let Some(mut safe_hold_bufs) = bufs {
                    let mut fallback_core = Some(core);
                    let hold_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        run_executor_safe_hold(
                            &mut fallback_core,
                            &mut safe_hold_bufs,
                            &outer_lifecycle,
                            &outer_teardown_disable,
                            &outer_hooks,
                            &outer_estop_state,
                            &outer_internal_fault_lane,
                            &outer_exited,
                            &outer_control_exited_cv,
                            &outer_hub,
                            &outer_clock_hook,
                            &outer_control_stop,
                            super::safe_hold::SafeHoldReason::ControlPanic,
                        );
                    }));
                    if hold_res.is_err() {
                        if let Some(c) = fallback_core.take() {
                            std::mem::forget(c);
                        }
                    }
                } else {
                    // Even SAFE-HOLD buffer construction panicked: NEVER drop an energized core.
                    std::mem::forget(core);
                    outer_lifecycle
                        .safe_hold
                        .mark_active(super::safe_hold::SafeHoldReason::ControlPanic);
                    outer_lifecycle.set_owner_state(LC_OWNER_SAFE_HOLD);
                    loop {
                        thread::park();
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn control_thread_main_inner(
    core_slot: &mut Option<Box<SupervisorInner>>,
    safe_hold_bufs_slot: &mut Option<super::safe_hold::SafeHoldBuffers>,
    startup_settled: &mut bool,
    engine: ReleaseEngine,
    cfg: ExecutorConfig,
    initial_generation: u64,
    stop_requests_init: super::urgent::StopRequests,
    closed_bitset_init: Arc<super::requests::actions::ClosedBitset>,
    startup_gate: StartupGate,
    startup_buffers: &mut Option<startup::StartupBuffers>,
    control_stop: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    teardown_disable: Arc<TeardownDisable>,
    lifecycle: Arc<LifecycleControl>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    stats: Arc<ExecutorStats>,
    _control_sched: Arc<Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    control_period_us: Arc<AtomicU64>,
    diag_tx: Producer<TickSample>,
    diag_amend_tx: Producer<DiagAmend>,
    maint_req_rx: Consumer<MaintRequest>,
    maint_rep_tx: Producer<MaintReply>,
    estop_ack_tx: Producer<EstopAck>,
    estop_overflow_gen: Arc<AtomicU64>,
    reclaim_state_tx: Producer<Arc<SafetyState>>,
    reclaim_stop_tx: Producer<RetiredStopPayloads>,
    reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    reclaim_return_rx: Consumer<Arc<SafetyState>>,
    safety_log_tx: Producer<SafetyLogEvent>,
    shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    persist_job_tx: Producer<PendingZeroCheckPersist>,
    persist_cmd_rx: Consumer<PersistCmd>,
    persist_rep_tx: Producer<PersistReply>,
    watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    mut offload_reclaim_tx: Producer<OffloadReclaim>,
    persist_wake: Thread,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    estop_state: Arc<crate::rt_core::urgent::EstopState>,
    hub: Arc<StateHub>,
    hooks: PersistTestHooks,
) {
    let cold_mount = startup_buffers.as_ref().is_some_and(|buffers| buffers.seed_mounted_feedback);
    if hooks.panic_in_startup_setup {
        panic!("injected panic in executor startup setup");
    }

    // Preallocate SAFE-HOLD working buffers BEFORE any unwind boundary so control-thread panics
    // or energized teardown/startup timeouts transition to SAFE-HOLD with zero heap allocations.
    {
        let core_ref = core_slot.as_ref().expect("core owned at startup");
        let mut safe_hold_bufs =
            super::safe_hold::SafeHoldBuffers::from_config(&core_ref.config, cfg.period);
        safe_hold_bufs.attach_stop_mirrors(
            Arc::clone(&estop_state),
            Arc::clone(&core_ref.estop_applied),
            Some(stop_requests_init.clone()),
        );
        safe_hold_bufs.mirror_from_core(core_ref);
        if cold_mount {
            safe_hold_bufs.fence_uncommissioned_mount();
        }
        *safe_hold_bufs_slot = Some(safe_hold_bufs);
    }
    let clock_hook_top = hooks.clock.clone();

    #[allow(clippy::large_enum_variant)]
    enum StartupStepOutcome {
        Ready {
            payload: Box<StartupReadyPayload>,
            notices: [String; 3],
            back_obs: ArmObservation,
            mid_obs: ArmObservation,
        },
        Failed(startup::StartupFailure),
        TimedOut,
        CancelledSilent,
        StartupHold {
            hold_mask: u64,
            torque_unproven: bool,
        },
    }

    // Complete ALL driver preflight, executor routing, driver RT mode handoff, and private
    // staging INSIDE a single unwind boundary while retaining `core` and `safe_hold_bufs` outside
    // `catch_unwind`. Zero shared `hub`, `control_sched`, or `sched::set_readiness` mutation
    // occurs here — all shared publications commit atomically with `OWNER_EXECUTOR` on the
    // caller AFTER `StartupGate::try_settle_ready` wins (R5 Major 2 / M2).
    use super::writer_monitor::Phase;
    let progress = &lifecycle.safe_hold.progress;
    #[allow(unused_variables)]
    let probe_session = crate::rt_core::probe::session_enter!();
    let init_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let core = core_slot.as_deref_mut().expect("core owned during startup init");
        if let Some(ref gate) = hooks.pause_in_startup_init {
            let (entered, lock, cv) = &**gate;
            entered.store(true, Ordering::Release);
            let mut open = lock.lock().unwrap_or_else(|e| e.into_inner());
            while !*open {
                open = cv.wait(open).unwrap_or_else(|e| e.into_inner());
            }
        }
        assert!(
            core.driver
                .as_ref()
                .is_none_or(crate::supervisor_lock::DriverSlot::is_exclusive),
            "RT executor must exclusively own driver without mutex"
        );
        if let Some(return_core) = hooks.fail_init {
            let msg = if return_core {
                "simulated executor init failure (recoverable); resolve the startup error and restart armd"
            } else {
                "simulated executor init failure (core lost)"
            };
            return StartupStepOutcome::Failed(msg.into());
        }
        let mut cached_pos = [None; crate::rt_core::mailbox::MAX_DOF];
        if let Some(ref d) = core.driver {
            let dof = core.config.dof.min(crate::rt_core::mailbox::MAX_DOF);
            let owner_grant = core.release_tx_budget_limit();
            let (admission, bounds, doc_based) = d
                .with_ref(|drv| {
                    for (i, slot) in cached_pos.iter_mut().take(dof).enumerate() {
                        *slot = drv.position_limits(i);
                    }
                    let adapter = drv.rt_ext();
                    let admission = owner::executor_admission(drv).and_then(|()| {
                        owner::check_adapter_tx_grant(
                            adapter.ok_or(owner::AdmissionRefusal::MissingAdapter)?,
                            owner_grant,
                        )
                    });
                    (
                        admission,
                        adapter.map(|ext| ext.rt_io_bounds()),
                        adapter.is_some_and(|ext| ext.doc_based_unqualified()),
                    )
                })
                .unwrap_or((Err(owner::AdmissionRefusal::Unqualified("driver unavailable")), None, false));
            if doc_based {
                startup_gate.startup_status().set_startup_unqualified();
                tracing::warn!("{}", start_state::UNQUALIFIED_NOTICE);
            }
            progress.set_driver_bounds(bounds);
            let safe_hold = safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized");
            if admission.is_err() || cold_mount {
                safe_hold.set_periodic_driver_io_allowed(admission.is_ok());
            }
            if progress.tripped() {
                return StartupStepOutcome::TimedOut;
            }
            if let Err(refusal) = admission {
                use owner::AdmissionRefusal::*;
                let failure = match refusal {
                    MissingAdapter => startup::StartupFailure::UnsupportedDriver(
                        "driver does not provide a bounded real-time adapter",
                    ),
                    Unqualified(reason) => startup::StartupFailure::UnsupportedDriver(reason),
                    InvalidBounds => startup::StartupFailure::UnsupportedDriver(
                        "driver declares invalid real-time I/O bounds",
                    ),
                    InsufficientTxGrant { granted, required } => format!(
                        "RT executor configuration grants {granted} TX attempts per release, but the driver requires {required}. Set the per-release TX frame limit to at least {required}."
                    ).into(),
                };
                return StartupStepOutcome::Failed(failure);
            }
        }
        if startup_gate.is_timed_out() {
            return StartupStepOutcome::TimedOut;
        }
        if let Some(slot) = core.driver.as_mut() {
            progress.enter(Phase::Probe);
            let deadline = startup_gate.probe_deadline();
            let safe_hold = safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized");
            safe_hold.require_startup_hold_proof();
            let completed = slot.with_mut(|drv| drv.startup_pre_owner_io(deadline)).unwrap_or(false);
            if progress.tripped() || startup_gate.is_timed_out() {
                return StartupStepOutcome::TimedOut;
            }
            if !completed {
                return StartupStepOutcome::Failed(
                    "Pre-owner motor register reads timed out. Check motor power and bus communication before restarting armd.".into(),
                );
            }
            if !cold_mount {
                safe_hold.allow_regular_hold();
            }
        }
        use start_state::{Commissioning, StartState};
        match start_state::commission(core, &startup_gate, progress, || {
            control_stop.load(Ordering::Acquire) || startup_gate.startup_cancelled()
        }) {
            Commissioning::CancelledSilent => return StartupStepOutcome::CancelledSilent,
            Commissioning::TimedOut => return StartupStepOutcome::TimedOut,
            Commissioning::Classified(survey) => match survey.state {
                StartState::Energized | StartState::Contradictory => {
                    return StartupStepOutcome::StartupHold {
                        hold_mask: survey.hold_mask,
                        torque_unproven: survey.state == StartState::Contradictory,
                    };
                }
                StartState::Disarmed => {
                    start_state::report_off_rest(core, &startup_gate.startup_status());
                    startup_gate.restore_timeout(core, progress)
                }
                StartState::Faulted => core.startup_fault_status = Some(startup_gate.startup_status()),
                StartState::UncertainQualified => {}
                StartState::Unclassified | StartState::Silent => unreachable!(),
            },
        }
        if startup_gate.is_timed_out() || progress.tripped() {
            return StartupStepOutcome::TimedOut;
        }
        progress.enter(Phase::Staging);
        if cold_mount {
            core.seed_startup_feedback_from_cache();
        }
        core.cached_driver_pos_limits = cached_pos;
        let staged_motion_cfg = Arc::new(
            super::requests::motion::MotionConfigSnapshot::from_supervisor(core),
        );
        core.set_boot_id(cfg.boot);
        core.attach_stop_requests(stop_requests_init);
        core.attach_closed_bitset(closed_bitset_init);
        let staged_prep_env = Arc::new(super::requests::actions::ActionPrepEnv::from_inner(core));
        core.rt_executor_owned = true;
        // Take-back may follow legacy config edits or a different driver release cadence.
        core.jog_served_period_bits = 0;
        core.core.hub().kin_model().set_live_served_period(0.0);
        core.recompute_active_kin_hash();
        let _ = core.jog_gen_now();
        core.advance_owner_generation();
        core.schema_revision = core.schema_revision.saturating_add(1).max(1);
        let staged_schema = (core.schema_revision, Arc::new(core.schema()));
        core.publish_hooks.before_publish = hooks.before_publish.clone();
        core.safety.set_off_thread_reclaim(true);
        core.prewarm_rt_buffers();
        if let Some(drv) = core
            .driver
            .as_mut()
            .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
        {
            drv.set_rt_mode(true);
        }
        let (staged_obs_template, staged_front_obs, back_obs, mid_obs) =
            core.prewarm_rt_observation_spares();
        let pre_lease_gen = core.active_lease_gen_at(Instant::now());
        if pre_lease_gen != 0 && core.core.target_authority().stream.is_none() {
            core.authorize_servo_stream_for_committed_lease(pre_lease_gen);
        }

        let (staged_sched, staged_readiness) = if cfg.apply_rt_sched {
            let s = sched::apply_to_current_thread(&cfg.rt_sched, &cfg.memory_lock);
            if s.realtime {
                tracing::info!(
                    "RT executor running at SCHED_FIFO priority {}{}",
                    s.priority,
                    s.cpu.map(|c| format!(" on CPU {c}")).unwrap_or_default()
                );
            } else {
                tracing::warn!(
                    "RT executor real-time scheduling unavailable ({}); using normal scheduling, MIT tracking (when configured) refused",
                    s.errors.join("; ")
                );
            }
            let r = RtReadiness::from_sched(&s);
            (s, Some(r))
        } else {
            let s = sched::observe_current_thread(&cfg.memory_lock);
            (s, None)
        };
        if cfg.alloc_timing {
            crate::diagnostics::alloc::time_this_thread();
            stats.alloc_timing_enabled.store(true, Ordering::Release);
        }
        let startup::StartupBuffers { ready, notices, .. } =
            startup_buffers.take().expect("reserved startup buffers");
        StartupStepOutcome::Ready {
            payload: Box::write(ready, StartupReadyPayload {
                tid: thread::current().id(),
                staged_motion_cfg,
                staged_prep_env,
                staged_schema,
                staged_obs_template,
                staged_front_obs,
                staged_sched,
                staged_readiness,
            }),
            notices,
            back_obs,
            mid_obs,
        }
    }));

    // Timeout-loser & non-recoverable startup cleanup (DRV-F1 / R5 Major 3):
    // NEVER probe-and-disable away from rest. Confirmed disarmed/driverless exits cleanly;
    // energized or unknown enable state retains sole `ExclusiveDriver` ownership in SAFE-HOLD.
    let teardown_timeout_loser =
        |core_slot: &mut Option<Box<SupervisorInner>>,
         safe_hold_bufs_slot: &mut Option<super::safe_hold::SafeHoldBuffers>,
         reason: super::safe_hold::SafeHoldReason| {
            let core_ref = core_slot.as_deref_mut().expect("core owned by timeout loser");
            core_ref.revoke_sessions_on_stop("STARTUP_TIMEOUT");
            if core_is_confirmed_disarmed(core_ref) {
                core_ref.torque_shadow.finish_pending_insertion();
                core_ref.flush_torque_shadow();
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                if let Some(mut c) = core_slot.take() {
                    c.shutdown_committed = true;
                    drop(c);
                }
                lifecycle.safe_hold.mark_exited();
                mark_control_exited(&exited, &control_exited_cv, &hub);
            } else {
                let safe_hold_bufs = safe_hold_bufs_slot.as_mut().expect("safe_hold_bufs initialized");
                run_executor_safe_hold(
                    core_slot,
                    safe_hold_bufs,
                    &lifecycle,
                    &teardown_disable,
                    &hooks,
                    &estop_state,
                    &internal_fault_lane,
                    &exited,
                    &control_exited_cv,
                    &hub,
                    &clock_hook_top,
                    &control_stop,
                    reason,
                );
            }
        };

    if let Some(unused) = startup_buffers.take() {
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Probe(unused.ready));
        for notice in unused.notices {
            push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Buf(notice));
        }
    }

    let (ready_payload, notices, back_obs, mid_obs) = match init_res {
        Ok(StartupStepOutcome::Ready {
            payload,
            notices,
            back_obs,
            mid_obs,
        }) => (payload, notices, back_obs, mid_obs),
        Ok(StartupStepOutcome::CancelledSilent) => {
            lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
            if let Some(mut core) = core_slot.take() {
                core.shutdown_committed = true;
                drop(core);
            }
            lifecycle.safe_hold.mark_exited();
            startup_gate.startup_status().complete_silent_startup_cancel();
            startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                "Startup cancelled while the motor bus was silent".into(),
            ));
            *startup_settled = true;
            mark_control_exited(&exited, &control_exited_cv, &hub);
            return;
        }
        Ok(StartupStepOutcome::StartupHold {
            hold_mask: mask,
            torque_unproven,
        }) => {
            let reason = super::safe_hold::SafeHoldReason::StartupEnergized;
            let buffers = safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized");
            buffers.restrict_startup_hold(&lifecycle.safe_hold, mask);
            if torque_unproven {
                lifecycle.safe_hold.mark_torque_unproven();
            }
            estop_state.latch_safe_hold_entry();
            internal_fault_lane.latch_control_safe_hold_fence();
            lifecycle.safe_hold.mark_active(reason);
            startup_gate.try_settle_failed(SpawnExecutorError::FatalDetachedSafeHold {
                msg: "Startup torque state requires SAFE-HOLD".into(),
                safe_hold: lifecycle.safe_hold.clone(),
                control_stop: control_stop.clone(),
            });
            *startup_settled = true;
            run_executor_safe_hold(
                core_slot,
                buffers,
                &lifecycle,
                &teardown_disable,
                &hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook_top,
                &control_stop,
                reason,
            );
            return;
        }
        Ok(StartupStepOutcome::TimedOut) => {
            if progress.tripped() {
                startup_gate.try_settle_failed(SpawnExecutorError::FatalDetachedSafeHold {
                    msg: "RT executor startup writer stalled".into(),
                    safe_hold: lifecycle.safe_hold.clone(),
                    control_stop: control_stop.clone(),
                });
            }
            *startup_settled = true;
            teardown_timeout_loser(
                core_slot,
                safe_hold_bufs_slot,
                super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
            );
            return;
        }
        Ok(StartupStepOutcome::Failed(msg)) => {
            if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                let mut core = core_slot.take().expect("confirmed disarmed");
                core.shutdown_committed = true;
                drop(core);
                lifecycle.safe_hold.mark_exited();
                startup_gate.try_settle_failed(SpawnExecutorError::Fatal(msg));
                *startup_settled = true;
                mark_control_exited(&exited, &control_exited_cv, &hub);
            } else {
                let reason = super::safe_hold::SafeHoldReason::TeardownWhileEnergized;
                estop_state.latch_safe_hold_entry();
                internal_fault_lane.latch_control_safe_hold_fence();
                lifecycle.safe_hold.mark_active(reason);
                startup_gate.try_settle_failed(SpawnExecutorError::FatalDetachedSafeHold {
                    msg,
                    safe_hold: Arc::clone(&lifecycle.safe_hold),
                    control_stop: Arc::clone(&control_stop),
                });
                *startup_settled = true;
                run_executor_safe_hold(
                    core_slot,
                    safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized"),
                    &lifecycle,
                    &teardown_disable,
                    &hooks,
                    &estop_state,
                    &internal_fault_lane,
                    &exited,
                    &control_exited_cv,
                    &hub,
                    &clock_hook_top,
                    &control_stop,
                    reason,
                );
            }
            return;
        }
        Err(err) => {
            push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Probe(err));
            estop_state.latch_safe_hold_entry();
            internal_fault_lane.latch_control_safe_hold_fence();
            tracing::error!("RT executor thread panicked during startup initialization");
            if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
                startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                    "RT executor panicked during startup initialization".into(),
                ));
                *startup_settled = true;
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                if let Some(mut c) = core_slot.take() {
                    c.shutdown_committed = true;
                    drop(c);
                }
                mark_control_exited(&exited, &control_exited_cv, &hub);
                if !progress.tripped() && matches!(cfg.panic_policy, PanicPolicy::AbortProcess) {
                    crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
                    std::process::exit(1);
                }
            } else {
                startup_gate.try_settle_failed(
                    SpawnExecutorError::FatalDetachedSafeHold {
                        msg: "RT executor panicked during startup initialization (driver held in SAFE-HOLD)".into(),
                        safe_hold: Arc::clone(&lifecycle.safe_hold),
                        control_stop: Arc::clone(&control_stop),
                    },
                );
                *startup_settled = true;
                teardown_timeout_loser(
                    core_slot,
                    safe_hold_bufs_slot,
                    super::safe_hold::SafeHoldReason::ControlPanic,
                );
            }
            return;
        }
    };

    let activated = match startup_gate.try_settle_ready(ready_payload) {
        Ok(()) => startup_gate.wait_activation(),
        Err(payload) => {
            push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Probe(payload));
            false
        }
    };
    if !activated || progress.tripped() {
        for notice in notices {
            push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Buf(notice));
        }
        *startup_settled = true;
        // Caller timed out or failed activation before `OWNER_EXECUTOR` was published:
        // retire warmed observations off-thread (0 RT frees) and keep energized/unknown driver in SAFE-HOLD.
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(back_obs));
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(mid_obs));
        teardown_timeout_loser(
            core_slot,
            safe_hold_bufs_slot,
            super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
        );
        return;
    }
    progress.enter(Phase::Staging);
    *startup_settled = true;
    let safe_hold = safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized");
    safe_hold.allow_regular_hold();
    safe_hold.set_periodic_driver_io_allowed(true);

    // Activation succeeded: install private producer observation slots without allocating/freeing
    // on `armd-control` (retiring any already-warmed unused slots off-thread).
    let (unused_back, unused_mid) = core_slot
        .as_deref_mut()
        .expect("core owned after activation")
        .core
        .install_prewarmed_producer_slots(back_obs, mid_obs);
    if let Some(obs) = unused_back {
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(obs));
    }
    if let Some(obs) = unused_mid {
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(obs));
    }

    let stop_requests = engine.stop_requests().clone();
    let [disconnect_code, disconnect_msg, saturation_msg] = notices;
    let state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::clone(&control_stop),
        lifecycle: Arc::clone(&lifecycle),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen,
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error,
        stats: Arc::clone(&stats),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        watchdog_plan_rx,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx,
        persist_wake,
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched,
        publish_timed_out_action,
        next_persist_req: 0,
        disconnect_code_buf: Some(disconnect_code),
        disconnect_msg_buf: Some(disconnect_msg),
        sat_msg_buf: Some(saturation_msg),
        hooks,
    };

    control_loop::run(
        core_slot,
        safe_hold_bufs_slot,
        engine,
        cfg,
        initial_generation,
        control_stop,
        exited,
        control_exited_cv,
        teardown_disable,
        lifecycle,
        internal_fault_lane,
        stats,
        control_period_us,
        diag_tx,
        diag_amend_tx,
        estop_state,
        hub,
        state,
        #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
        probe_session,
    );
}


#[cfg(test)]
mod tests;
