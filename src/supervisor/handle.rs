use super::*;

/// Thread-safe Arm Supervisor managing the robotic arm daemon
pub struct ArmSupervisor {
    pub(super) inner: Arc<SupervisorLock<SupervisorInner>>,
    pub(super) telemetry_tx: broadcast::Sender<ArmObservation>,
    pub(super) terminals: Arc<TerminalBroadcaster>,
    pub(super) terminal_capture_channel: Arc<terminal_capture::TerminalCaptureChannel>,
    /// Single authoritative atomic state for E-stop and SAFE-HOLD Release authorization.
    pub estop_state: Arc<crate::rt_core::urgent::EstopState>,
    pub e_stop_latched: crate::rt_core::urgent::EstopLatchView,
    pub requested_estop_count: crate::rt_core::urgent::EstopCounterView,
    pub(super) stop_gen: Arc<AtomicU64>,
    pub(super) estop_epoch: Arc<AtomicU64>,
    pub(super) lease_gen_mirror: Arc<AtomicU64>,
    pub(super) closed_bitset: Arc<crate::rt_core::requests::actions::ClosedBitset>,
    pub(super) atomic_fenced_lease_gen: Arc<AtomicU64>,
    pub(super) pending_disconnect_hold: Arc<AtomicU64>,
    /// Shared persistent `PolicyAuthorization` for executor-owned policy runs (0 RT alloc/free).
    #[cfg(feature = "policy-runtime")]
    pub(super) rt_policy_auth: crate::policy_runtime::PolicyAuthorization,
    /// Shared exclusive-lifetime lock-free policy cancellation slots.
    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    pub(super) policy_cancel_slots: Arc<crate::rt_core::requests::policy::PolicyCancelSlots>,
    /// Off-thread coordinator for immutable RT policy terminal records and qualification ledger fences.
    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    pub(super) policy_qualification: Arc<crate::rt_core::requests::policy::PolicyQualificationCoordinator>,
    /// Bounded permit pool capping concurrent blocking policy loads/warmups and inferences.
    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    pub(super) policy_backend_permits: Arc<tokio::sync::Semaphore>,
    /// Leaf queue of socket-close disconnects deferred when the owner write lock is contended
    /// or ownership is transitioning (`OWNER_TRANSFERRING`); NEVER locked on `armd-control`.
    pub(super) pending_disconnects: std::sync::Mutex<std::collections::VecDeque<crate::rt_core::requests::lease::ConnectionHandle>>,
    pub(super) tick_stats: Arc<crate::diagnostics::tick::LockFreeTickStats>,
    pub(super) control_sched: Arc<std::sync::Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    /// Readers' side of the tick's state publication (`crate::rt_core::publish`).
    pub(super) hub: Arc<crate::rt_core::publish::StateHub>,
    /// Serializes the start of the dispatcher thread.
    pub(super) dispatcher_start: std::sync::Mutex<()>,
    /// Control period of the last tick (µs): bounds how long a reader waits for a sample.
    pub(super) control_period_us: Arc<AtomicU64>,
    /// Configured nominal control loop frequency (Hz, immutable after startup).
    pub(super) control_frequency_hz: u32,
    pub(super) obs_cache_hits: AtomicU64,
    pub(super) obs_cache_misses: AtomicU64,
    pub(super) obs_waits: AtomicU64,
    pub(super) obs_unavailable: AtomicU64,
    pub(super) config_write_mutex: Arc<tokio::sync::Mutex<()>>,
    /// Off-RT published configuration snapshot for REST readers and off-thread prepare (never touched on RT).
    pub(super) published_config: Arc<crate::rt_core::requests::config::PublishedConfigHub>,
    /// Test-only hooks for deterministic config-commit failure injection across both owners.
    pub(super) config_commit_hooks: std::sync::Mutex<crate::rt_core::requests::config::ConfigCommitTestHooks>,
    /// Monotonic mirror of committed `SequenceStore::revision` (Release-updated on activate
    /// BEFORE unpinning reserved replay episodes so concurrent episode deletes are linearizable).
    pub(super) sequences_revision: Arc<AtomicU64>,
    /// Single-owner slot (`Legacy` -> `Transferring` -> `Executor` | `Failed`).
    /// Lock order: always `self.inner` before `self.owner`.
    pub(super) owner: std::sync::Mutex<OwnerSlot>,
    pub(super) owner_mode: Arc<AtomicU8>,
    /// Lock-free mirror of why the current effective owner was selected (`OwnerReason as u8`).
    pub(super) owner_reason: Arc<AtomicU8>,
    /// `self.inner.generation()` captured at the moment ownership transfers to the RT executor.
    /// In `OWNER_EXECUTOR` mode `fresh()` requires `s.meta.generation >= executor_base_gen + 1`
    /// so rejected legacy lock attempts on the detached shell cannot skew observation freshness.
    pub(super) executor_base_gen: AtomicU64,
    /// Always-present lock-serialized E-stop waiter registry (never touched by `armd-control`).
    pub(super) estop_reg: Arc<std::sync::Mutex<crate::rt_core::executor::EstopRegistry>>,
    /// Off-thread consumer sinks installed when ownership transfers to the RT executor.
    pub(super) sinks: Arc<std::sync::Mutex<Option<Arc<crate::rt_core::executor::OffThreadSinks>>>>,
    /// Template observation used by `armd-dispatch` to carry drained action terminals if no
    /// control tick has published to `hub` yet.
    pub(super) template_obs: Box<ArmObservation>,
    /// Shared periodic-loop timing stats attached in Legacy mode (`run_periodic`).
    pub(super) legacy_loop_stats: std::sync::Mutex<Option<Arc<crate::rt_core::executor::ExecutorStats>>>,
    /// Off-thread bounded WS connection slot pool (`MAX_LIVE_CONNECTIONS = 64`), enforcing the
    /// fail-closed cap before allocating a monotonic connection ID and before touching any owner.
    pub(super) ws_slots: Arc<WsConnectionSlotPool>,
    /// Off-thread `TorqueController` shadow comparator/diagnostics hub (never locked on RT).
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) torque_shadow: Arc<crate::torque::shadow::TorqueShadowHub>,
    /// Unique identifier for this daemon/supervisor instance (changes across restarts).
    pub(super) instance_id: String,
    /// Guards off-lock legacy watchdog park planning against concurrent duplicate spawns.
    pub(super) watchdog_park_planning: Arc<AtomicBool>,
    /// Off-RT sidecar store of `calib_hover` jobs when `OWNER_EXECUTOR` is active (never touched
    /// by `armd-control`; bounded to `calib_hover::KEEP_JOBS`).
    pub(super) executor_hover_jobs: std::sync::Mutex<Vec<crate::calib_hover::HoverJob>>,
    /// Off-RT sidecar store of published multiview measurement records (`measurement_ref`) bound
    /// to boot/lease/epoch/revisions/return-pose; never touched on `armd-control`.
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) multiview_evidence: Arc<crate::measure_multiview::MultiviewEvidenceStore>,
    /// Off-RT coordinator for executor-owned teach recording sessions (PR0B `SessionSlot::Recorder`
    /// + `rt_core/stream`; never locked on `armd-control`).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) executor_recorder: Arc<crate::teach::ExecutorRecorder>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) servo_id_proposals: Arc<crate::servo_identification::ServoIdProposalStore>,
    /// Test-only override for legacy WS `/api/v1/torque` request deadline in ms (0 = default).
    pub(super) legacy_torque_deadline_override_ms: AtomicU64,
    /// Off-lock wakeup broadcast for legacy WS `/api/v1/torque` waiters, notified strictly AFTER
    /// releasing `SupervisorLock::write` so control releases never touch Tokio's Notify mutex.
    pub(super) legacy_torque_notify: Arc<tokio::sync::Notify>,
    /// Guards the single bounded headless cleanup task that drains a contended `DetachedCancel` or
    /// expired `Detached` disable when no live control loop is ticking.
    pub(super) headless_detached_drain_active: Arc<AtomicBool>,
    /// Lock-free mirror of `SupervisorInner::has_detached_torque_transition()`.
    pub(super) detached_torque_pending_atomic: Arc<AtomicBool>,
    /// Shared counter of forbidden `DriverLock` attempts on `armd-control`.
    pub(super) driver_lock_attempts: Arc<AtomicU64>,
    /// Startup-resolved multi-arm cell context mirrored off the supervisor lock for read-only
    /// `GET /api/v1/cell/status` without touching RT or control-loop locks (off by default).
    pub(super) cell: std::sync::RwLock<Option<Arc<crate::cell::CellContext>>>,
    /// Off-RT external end-effector I/O runtime (e.g. Electronic-Sucker WS adapter + safety
    /// interlock). Never touched on `armd-control`.
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) tool_io: std::sync::RwLock<Option<Arc<crate::tool_io::ToolIoRuntime>>>,
    /// Process-wide / supervisor-wide lock-free internal-fault lane (DRV-F1 / FU-PANIC).
    pub(super) internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    /// Shared SAFE-HOLD control block for the legacy control loop.
    pub(super) legacy_safe_hold: Arc<crate::rt_core::safe_hold::SafeHoldControl>,
    /// Authoritative active bus-writer lifecycle endpoint (Legacy, Executor, or DetachedSafeHold)
    /// so daemon shutdown and deliberate process-exit always reach the actual writer (B4).
    pub(super) active_writer: std::sync::Mutex<WriterEndpoint>,
    pub(super) safe_hold_routing: arc_swap::ArcSwap<safe_hold_route::SafeHoldRouting>,
    /// Supervisor-wide sticky flag set when deliberate `ProcessExit` protective disable is
    /// requested so concurrent ownership handback never strands the driver without disable (B3).
    pub(super) process_exit_requested: AtomicBool,
    /// Test-only fault-injection flag forcing `ArmSupervisor::drop`'s SAFE-HOLD thread spawn to
    /// fail so inline ownership retention is deterministically verified.
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) fail_drop_safe_hold_spawn: AtomicBool,
    /// The current mount skipped initial feedback and awaits writer commissioning.
    pub(super) startup_feedback_pending: AtomicBool,
    #[cfg(not(target_arch = "wasm32"))]
    pub(super) drop_safe_hold_worker: std::sync::Mutex<Option<crate::rt_core::executor::ParkedWorker>>,
}
