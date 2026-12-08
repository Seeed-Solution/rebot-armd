//! Ownership mode transitions, executor handoff/handback, `Drop`, and process identity.

#[allow(unused_imports)]
use super::*;

mod handback;

/// Ownership mode of [`ArmSupervisor`], mirrored atomically for lock-free routing checks.
pub const OWNER_LEGACY: u8 = 0;
pub const OWNER_TRANSFERRING: u8 = 1;
pub const OWNER_EXECUTOR: u8 = 2;
pub const OWNER_FAILED: u8 = 3;

pub(super) enum OwnerSlot {
    Legacy,
    Transferring,
    Executor(crate::rt_core::executor::RtExecutorHandle),
    Failed,
}

/// RAII rollback guard for the single `.await` inside [`ArmSupervisor::start_executor_with_hooks`].
struct TransferGuard<'a> {
    sup: &'a ArmSupervisor,
    armed: bool,
    saved_legacy_stop: Option<Arc<AtomicBool>>,
}

/// Immutable host/process boot identity exposed on `GET /api/v1/diagnostics/tick` so offline
/// qualification analysis can detect kernel reboots and `panic = "abort"` daemon restarts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProcessIdentity {
    pub boot_id: Option<String>,
    pub process_start_unix_ns: Option<u64>,
}

/// Pure parser computing a process's Unix-epoch start timestamp (nanoseconds) from Linux
/// `/proc/stat` (`btime` seconds) and `/proc/self/stat` (field 22 `starttime` in clock ticks),
/// given `sysconf(_SC_CLK_TCK)`. Handles arbitrary `comm` names containing spaces or parentheses
/// by splitting after the final `')'`. Returns `None` on parse failure, `clk_tck <= 0`, or
/// arithmetic overflow (never emits a placeholder).
pub fn parse_linux_process_start_unix_ns(
    proc_stat: &str,
    proc_self_stat: &str,
    clk_tck: i64,
) -> Option<u64> {
    if clk_tck <= 0 {
        return None;
    }
    let btime_secs: u64 = proc_stat.lines().find_map(|line| {
        let mut toks = line.split_whitespace();
        if toks.next()? == "btime" {
            toks.next()?.parse::<u64>().ok()
        } else {
            None
        }
    })?;
    let after_comm = proc_self_stat.rsplit_once(')')?.1;
    // Fields after `)` begin at field 3 (`state`), so field 22 (`starttime`) is 0-based index 19.
    let start_ticks: u64 = after_comm.split_whitespace().nth(19)?.parse::<u64>().ok()?;
    let btime_ns = u128::from(btime_secs).checked_mul(1_000_000_000)?;
    let offset_ns = u128::from(start_ticks)
        .checked_mul(1_000_000_000)?
        .checked_div(u128::try_from(clk_tck).ok()?)?;
    let total_ns = btime_ns.checked_add(offset_ns)?;
    u64::try_from(total_ns).ok()
}

fn read_process_identity() -> ProcessIdentity {
    #[cfg(target_os = "linux")]
    {
        let boot_id = std::fs::read_to_string("/proc/sys/kernel/random/boot_id")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        // SAFETY: `sysconf(_SC_CLK_TCK)` is a thread-safe POSIX query with no pointer arguments.
        let clk_tck = unsafe { libc::sysconf(libc::_SC_CLK_TCK) as i64 };
        let process_start_unix_ns = (|| {
            let proc_stat = std::fs::read_to_string("/proc/stat").ok()?;
            let proc_self_stat = std::fs::read_to_string("/proc/self/stat").ok()?;
            parse_linux_process_start_unix_ns(&proc_stat, &proc_self_stat, clk_tck)
        })();
        ProcessIdentity {
            boot_id,
            process_start_unix_ns,
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        let process_start_unix_ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .ok()
            .and_then(|d| u64::try_from(d.as_nanos()).ok())
            .filter(|&ns| ns > 0);
        ProcessIdentity {
            boot_id: None,
            process_start_unix_ns,
        }
    }
}

static PROCESS_IDENTITY: std::sync::OnceLock<ProcessIdentity> = std::sync::OnceLock::new();

/// Eagerly initializes and returns the process-wide immutable boot identity.
/// Called at the top of `main()` and in `ArmSupervisor::new()`.
pub fn init_process_identity() -> &'static ProcessIdentity {
    PROCESS_IDENTITY.get_or_init(read_process_identity)
}


impl Drop for TransferGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            {
                let mut slot = self.sup.owner.lock().unwrap_or_else(|e| e.into_inner());
                let mut w = self.sup.update_safe_hold_routing();
                if matches!(*slot, OwnerSlot::Transferring) {
                    *slot = OwnerSlot::Legacy;
                    self.sup.owner_mode.store(OWNER_LEGACY, Ordering::Release);
                }
                if matches!(*w, WriterEndpoint::Transferring) {
                    *w = WriterEndpoint::Legacy {
                        control_stop: self.saved_legacy_stop.take(),
                        safe_hold: Arc::clone(&self.sup.legacy_safe_hold),
                    };
                }
            }
            self.sup.try_drain_pending_disconnects_legacy();
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for SupervisorInner {
    fn drop(&mut self) {
        // Last-resort safety barrier (Blocker 3): even if a caller held a cloned
        // `Arc<SupervisorLock<SupervisorInner>>` across `ArmSupervisor::drop` so `try_write()`
        // could not extract the driver into SAFE-HOLD, NEVER drop an energized/unconfirmed driver
        // when the final `Arc` releases.
        if !self.detached
            && !self.shutdown_committed
            && self.driver.is_some()
            && !crate::rt_core::executor::core_is_confirmed_disarmed(self)
        {
            if let Some(slot) = self.driver.take() {
                tracing::error!(
                    "SupervisorInner::drop reached with energized/unconfirmed driver still attached; leaking driver slot rather than dropping energized hardware"
                );
                std::mem::forget(slot);
            }
        }
    }
}

impl Drop for ArmSupervisor {
    fn drop(&mut self) {
        self.hub.kin_model().stop_worker();
        // DRV-F1 B2: NEVER destroy an energized or unconfirmed Legacy driver on Drop — even after
        // an unconfirmed/timed-out Legacy `ProcessExit` (`process_exit_requested == true`).
        // If this Legacy shell still holds a non-disarmed driver, extract it and hand it to a
        // detached SAFE-HOLD writer thread; if spawning fails, retain sole ownership and run
        // SAFE-HOLD inline (NEVER dropping an energized driver inside a failed spawn closure).
        #[cfg(not(target_arch = "wasm32"))]
        type DropHandoff = (
            Box<dyn crate::driver::ArmDriver>,
            crate::rt_core::safe_hold::SafeHoldBuffers,
            crate::torque::shadow::ShadowRuntime,
        );
        #[cfg(not(target_arch = "wasm32"))]
        let mut extracted_for_drop: Option<DropHandoff> = None;
        #[cfg(not(target_arch = "wasm32"))]
        if self.owner_mode.load(Ordering::Acquire) == OWNER_LEGACY {
            if let Ok(mut guard) = self.inner.try_write() {
                if !guard.detached
                    && !guard.shutdown_committed
                    && !crate::rt_core::executor::core_is_confirmed_disarmed(&guard)
                {
                    let period = Duration::from_secs_f64(
                        1.0 / f64::from(guard.config.control_frequency_hz.max(1)),
                    );
                    let mut safe_hold_bufs =
                        crate::rt_core::safe_hold::SafeHoldBuffers::from_config(&guard.config, period);
                    if self.startup_feedback_pending.load(Ordering::Relaxed) {
                        safe_hold_bufs.fence_uncommissioned_mount();
                    }
                    safe_hold_bufs.attach_stop_mirrors(
                        Arc::clone(&self.estop_state),
                        Arc::clone(&guard.estop_applied),
                        guard.stop_requests.clone(),
                    );
                    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        guard.on_safe_hold_enter("SAFE_HOLD");
                        safe_hold_bufs.seed_on_entry(&guard);
                    }));
                    let extracted = guard
                        .driver
                        .take()
                        .map(crate::supervisor_lock::DriverSlot::into_driver_recover_for_safe_hold);
                    let extracted_shadow = {
                        let disabled =
                            crate::torque::shadow::ShadowRuntime::disabled(&guard.config);
                        std::mem::replace(&mut guard.torque_shadow, disabled)
                    };
                    if let Some(drv) = extracted {
                        guard.detached = true;
                        {
                            let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                            let mut w = self.update_safe_hold_routing();
                            *slot = OwnerSlot::Failed;
                            self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                            *w = WriterEndpoint::DetachedSafeHold {
                                safe_hold: Arc::clone(&self.legacy_safe_hold),
                                control_stop: Arc::new(AtomicBool::new(true)),
                            };
                        }
                        extracted_for_drop = Some((drv, safe_hold_bufs, extracted_shadow));
                    }
                }
            }
        }
        self.hub.close();
        #[cfg(not(target_arch = "wasm32"))]
        if let Some((drv, safe_hold_bufs, extracted_shadow)) = extracted_for_drop {
            let sh_ctrl = Arc::clone(&self.legacy_safe_hold);
            // Store the energized driver in a shared slot BEFORE calling `Builder::spawn` so a
            // spawn error NEVER drops the closure's captured driver.
            let handoff = Arc::new(std::sync::Mutex::new(Some((
                drv,
                safe_hold_bufs,
                extracted_shadow,
            ))));
            let run_hold = |handoff: Arc<std::sync::Mutex<Option<DropHandoff>>>, sh_ctrl: Arc<crate::rt_core::safe_hold::SafeHoldControl>| {
                if let Some((mut drv, mut buffers, mut shadow)) =
                    handoff.lock().unwrap_or_else(|e| e.into_inner()).take()
                {
                    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        let _ = buffers.run_loop_with_shadow(
                            drv.as_mut(),
                            &sh_ctrl,
                            crate::rt_core::safe_hold::SafeHoldReason::TeardownWhileEnergized,
                            Instant::now,
                            std::thread::sleep,
                            Some(&mut shadow),
                        );
                    }));
                    if res.is_err() {
                        std::mem::forget(drv);
                    } else {
                        drop(drv);
                        if sh_ctrl.operator_release_confirmed() {
                            sh_ctrl.mark_operator_release_closed();
                        }
                    }
                }
            };
            let parked = self.drop_safe_hold_worker.get_mut().unwrap_or_else(|e| e.into_inner()).take();
            let worker = if self.fail_drop_safe_hold_spawn.load(Ordering::Acquire) {
                Err(std::io::Error::other("injected SAFE-HOLD retention thread spawn failure"))
            } else {
                parked.map_or_else(
                    || crate::rt_core::executor::ParkedWorker::spawn("armd-safe-hold-drop", false),
                    Ok,
                )
            };
            let handoff_thread = Arc::clone(&handoff);
            let sh_thread = Arc::clone(&sh_ctrl);
            if let Err(e) = worker.and_then(|worker| worker.start(move || run_hold(handoff_thread, sh_thread))) {
                tracing::error!(
                    "Failed to start SAFE-HOLD retention thread on ArmSupervisor::drop ({e}); retaining driver in inline SAFE-HOLD"
                );
                run_hold(handoff, sh_ctrl);
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow
            .stop_and_flush_bounded(Duration::from_millis(50));
    }
}

impl ArmSupervisor {
    pub fn feetech_qualification(&self) -> bool {
        self.hub.feetech_qualification()
    }

    #[inline(never)]
    pub fn new(config: ArmConfig) -> Self {
        Self::new_with_feetech_qualification(config, false)
    }

    /// Construct the supervisor with the process startup qualification state.
    #[doc(hidden)]
    pub fn new_with_feetech_qualification(config: ArmConfig, feetech_qualification: bool) -> Self {
        let _ = init_process_identity();
        let (tx, _) = broadcast::channel(128);
        let estop_state = Arc::new(crate::rt_core::urgent::EstopState::new());
        let e_stop_latched = crate::rt_core::urgent::EstopLatchView::new(estop_state.clone());
        let requested_estop_count = crate::rt_core::urgent::EstopCounterView::new(estop_state.clone());
        let stop_gen = Arc::new(AtomicU64::new(0));
        let lease_gen_mirror = Arc::new(AtomicU64::new(0));
        let closed_bitset = Arc::new(crate::rt_core::requests::actions::ClosedBitset::new());
        let atomic_fenced_lease_gen = Arc::new(AtomicU64::new(0));
        let pending_disconnect_hold = Arc::new(AtomicU64::new(0));
        #[cfg(feature = "policy-runtime")]
        let rt_policy_auth = crate::policy_runtime::PolicyAuthorization::default();
        #[cfg(feature = "policy-runtime")]
        let atomic_diag_sealed_policy_action_id = Arc::new(AtomicU64::new(0));
        #[cfg(feature = "policy-runtime")]
        let atomic_closed_policy_action_id = Arc::new(AtomicU64::new(0));
        #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
        let policy_cancel_slots = Arc::new(crate::rt_core::requests::policy::PolicyCancelSlots::new());
        #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
        let (policy_terminal_tx, policy_qualification) =
            crate::rt_core::requests::policy::PolicyQualificationCoordinator::channel();
        #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
        let policy_backend_permits = Arc::new(tokio::sync::Semaphore::new(2));
        let terminals = Arc::new(TerminalBroadcaster::default());
        let internal_fault_lane = Arc::new(crate::panic_coord::InternalFaultLane::new());
        let legacy_safe_hold = Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new());
        let (terminal_capture_tx, terminal_capture_channel) =
            terminal_capture::TerminalCaptureChannel::new();
        let mut inner = SupervisorInner::new(config);
        inner.core.hub().set_feetech_qualification(feetech_qualification);
        inner.internal_fault_lane = Arc::clone(&internal_fault_lane);
        #[cfg(not(target_arch = "wasm32"))]
        let torque_shadow = inner
            .torque_shadow
            .hub()
            .cloned()
            .expect("SupervisorInner::new always pairs a TorqueShadowHub");
        inner.estop_state = estop_state.clone();
        inner.e_stop_latched = e_stop_latched.clone();
        inner.requested_estop_count = requested_estop_count.clone();
        inner.stop_gen = stop_gen.clone();
        inner.lease_gen_mirror = lease_gen_mirror.clone();
        inner.shared_closed_bitset = closed_bitset.clone();
        inner.atomic_fenced_lease_gen = atomic_fenced_lease_gen.clone();
        inner.pending_disconnect_hold = pending_disconnect_hold.clone();
        #[cfg(feature = "policy-runtime")]
        {
            inner.rt_policy_auth = rt_policy_auth.clone();
            inner.policy_run_spare = Some(crate::policy_runtime::PolicyRun::preallocated_rt_spare(
                rt_policy_auth.clone(),
            ));
            inner.atomic_diag_sealed_policy_action_id = atomic_diag_sealed_policy_action_id.clone();
            inner.atomic_closed_policy_action_id = atomic_closed_policy_action_id.clone();
        }
        #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
        {
            inner.policy_cancel_slots = Arc::clone(&policy_cancel_slots);
            inner.policy_terminal_tx = Some(policy_terminal_tx);
        }
        inner.terminals = Some(Arc::clone(&terminals));
        inner.terminal_capture_tx = Some(terminal_capture_tx);
        inner.terminal_capture_channel = Some(Arc::clone(&terminal_capture_channel));
        let driver_lock_attempts = Arc::clone(&inner.driver_lock_attempts);
        let template_obs = Box::new(inner.current_observation());
        inner.template_obs_for_drain = Some(Arc::new((*template_obs).clone()));
        let initial_pub_cfg = crate::rt_core::requests::config::PublishedConfig::from_inner(&inner);
        let estop_epoch = inner.safety.epoch_mirror();
        let hub = inner.core.hub().clone();
        hub.set_boot_instant(inner.start_time);
        #[cfg(feature = "policy-runtime")]
        hub.attach_policy_diag_seal(atomic_diag_sealed_policy_action_id.clone());
        hub.update_prep_env(Arc::new(crate::rt_core::requests::actions::ActionPrepEnv::from_inner(&inner)));
        hub.set_service_identity(Arc::new(crate::rt_core::publish::ServiceIdentity::from_inner(&inner)));
        hub.set_legacy_motion_config(Arc::new(crate::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(&inner)));
        let control_frequency_hz = inner.config.control_frequency_hz.max(1);
        let control_period_us = (1e6 / f64::from(control_frequency_hz)) as u64;
        static NEXT_INSTANCE_SEQ: AtomicU64 = AtomicU64::new(1);
        let boot_ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as u64);
        let seq = NEXT_INSTANCE_SEQ.fetch_add(1, Ordering::Relaxed);
        let instance_id = format!("armd-{}-{boot_ns:x}-{seq}", std::process::id());
        let detached_torque_pending_atomic = Arc::clone(&inner.detached_torque_pending_atomic);
        let sup = Self {
            inner: Arc::new(SupervisorLock::new(inner)),
            telemetry_tx: tx,
            terminals,
            terminal_capture_channel,
            estop_state,
            e_stop_latched,
            requested_estop_count,
            stop_gen,
            estop_epoch,
            lease_gen_mirror,
            closed_bitset,
            atomic_fenced_lease_gen,
            pending_disconnect_hold,
            #[cfg(feature = "policy-runtime")]
            rt_policy_auth,
            #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
            policy_cancel_slots,
            #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
            policy_qualification,
            #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
            policy_backend_permits,
            pending_disconnects: std::sync::Mutex::new(std::collections::VecDeque::new()),
            tick_stats: Arc::new(crate::diagnostics::tick::LockFreeTickStats::new()),
            control_sched: Arc::new(std::sync::Mutex::new(None)),
            hub,
            dispatcher_start: std::sync::Mutex::new(()),
            control_period_us: Arc::new(AtomicU64::new(control_period_us)),
            control_frequency_hz,
            obs_cache_hits: AtomicU64::new(0),
            obs_cache_misses: AtomicU64::new(0),
            obs_waits: AtomicU64::new(0),
            obs_unavailable: AtomicU64::new(0),
            config_write_mutex: Arc::new(tokio::sync::Mutex::new(())),
            published_config: Arc::new(crate::rt_core::requests::config::PublishedConfigHub::new(
                initial_pub_cfg,
                0,
            )),
            config_commit_hooks: std::sync::Mutex::new(
                crate::rt_core::requests::config::ConfigCommitTestHooks::default(),
            ),
            sequences_revision: Arc::new(AtomicU64::new(0)),
            owner: std::sync::Mutex::new(OwnerSlot::Legacy),
            owner_mode: Arc::new(AtomicU8::new(OWNER_LEGACY)),
            owner_reason: Arc::new(AtomicU8::new(crate::model::OwnerReason::Default as u8)),
            executor_base_gen: AtomicU64::new(0),
            estop_reg: Arc::new(std::sync::Mutex::new(crate::rt_core::executor::EstopRegistry::default())),
            sinks: Arc::new(std::sync::Mutex::new(None)),
            template_obs,
            legacy_loop_stats: std::sync::Mutex::new(None),
            ws_slots: Arc::new(WsConnectionSlotPool::new()),
            #[cfg(not(target_arch = "wasm32"))]
            torque_shadow,
            instance_id,
            watchdog_park_planning: Arc::new(AtomicBool::new(false)),
            executor_hover_jobs: std::sync::Mutex::new(Vec::new()),
            #[cfg(not(target_arch = "wasm32"))]
            multiview_evidence: Arc::new(crate::measure_multiview::MultiviewEvidenceStore::new()),
            #[cfg(not(target_arch = "wasm32"))]
            executor_recorder: Arc::new(crate::teach::ExecutorRecorder::new()),
            #[cfg(not(target_arch = "wasm32"))]
            servo_id_proposals: Arc::new(crate::servo_identification::ServoIdProposalStore::new()),
            legacy_torque_deadline_override_ms: AtomicU64::new(0),
            legacy_torque_notify: Arc::new(tokio::sync::Notify::new()),
            headless_detached_drain_active: Arc::new(AtomicBool::new(false)),
            detached_torque_pending_atomic,
            driver_lock_attempts,
            cell: std::sync::RwLock::new(None),
            #[cfg(not(target_arch = "wasm32"))]
            tool_io: std::sync::RwLock::new(None),
            internal_fault_lane,
            legacy_safe_hold: Arc::clone(&legacy_safe_hold),
            safe_hold_routing: arc_swap::ArcSwap::from_pointee(
                super::safe_hold_route::SafeHoldRouting::legacy(Arc::clone(&legacy_safe_hold)),
            ),
            active_writer: std::sync::Mutex::new(WriterEndpoint::Legacy {
                control_stop: None,
                safe_hold: legacy_safe_hold,
            }),
            process_exit_requested: AtomicBool::new(false),
            #[cfg(not(target_arch = "wasm32"))]
            fail_drop_safe_hold_spawn: AtomicBool::new(false),
            startup_feedback_pending: AtomicBool::new(false),
            #[cfg(not(target_arch = "wasm32"))]
            drop_safe_hold_worker: std::sync::Mutex::new(None),
        };
        sup.hub
            .kin_model()
            .spawn_worker(
                &sup.published_config,
                Arc::clone(&sup.owner_mode),
                Duration::from_millis(20),
            );
        sup
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn set_fail_drop_safe_hold_spawn_for_test(&self, fail: bool) {
        self.fail_drop_safe_hold_spawn.store(fail, Ordering::Release);
    }

    pub fn internal_fault_lane(&self) -> &Arc<crate::panic_coord::InternalFaultLane> {
        &self.internal_fault_lane
    }

    #[inline]
    pub fn internal_fault_fenced(&self) -> bool {
        crate::rt_core::safe_hold::mutations_fenced(&self.internal_fault_lane)
    }

    #[doc(hidden)]
    pub fn startup_bus_silent(&self) -> bool {
        self.owner_mode() == OWNER_TRANSFERRING
            && self.legacy_safe_hold.start_state() == crate::rt_core::executor::start_state::StartState::Silent
    }

    fn startup_mutations_fenced(&self) -> bool {
        // Explicit ProcessExit already latched E-stop and needs the writer endpoint for
        // protective disable. Ordinary daemon signals do not authorize that handoff.
        self.internal_fault_fenced() && !self.process_exit_requested.load(Ordering::Acquire)
    }

    /// Revokes startup activation when the daemon receives a shutdown signal.
    /// The writer lock orders shutdown intent against the executor's final activation commit.
    pub fn revoke_startup_activation(&self) {
        let _writer = self.active_writer.lock().unwrap_or_else(|e| e.into_inner());
        self.internal_fault_lane.latch_control_safe_hold_fence();
        self.legacy_safe_hold.request_startup_cancel();
    }

    /// Detached SAFE-HOLD requires a second signal before final shutdown runs ProcessExit.
    pub async fn request_daemon_shutdown_until(
        &self,
        deadline: Instant,
        detached_signal_seen: &mut bool,
    ) -> Result<bool, ArmError> {
        if !self.has_detached_safe_hold() {
            return self.request_shutdown_until(deadline).await;
        }
        if std::mem::replace(detached_signal_seen, true) {
            tracing::warn!("Repeated shutdown signal while detached SAFE-HOLD holds driver: proceeding to deliberate ProcessExit protective disable");
            return Ok(true);
        }
        Ok(false)
    }

    /// Run the legacy writer's startup commissioning before its first tick.
    pub fn run_legacy_startup_restore(&self, deadline: Instant) {
        if self.legacy_safe_hold.startup_timeout_requested() {
            let mut core = self.inner.blocking_write();
            if self.check_legacy_under_guard(&core).is_ok() {
                crate::rt_core::executor::startup_restore::run(&mut core, &self.legacy_safe_hold, deadline, &|| false);
            }
        }
    }

    pub fn legacy_safe_hold_control(&self) -> Arc<crate::rt_core::safe_hold::SafeHoldControl> {
        Arc::clone(&self.legacy_safe_hold)
    }

    /// Registers the active legacy control loop's stop flag on the authoritative writer endpoint.
    pub fn register_legacy_control_stop(&self, stop: Arc<AtomicBool>) {
        let mut w = self.update_safe_hold_routing();
        if matches!(*w, WriterEndpoint::Legacy { .. }) {
            *w = WriterEndpoint::Legacy {
                control_stop: Some(stop),
                safe_hold: Arc::clone(&self.legacy_safe_hold),
            };
        }
    }

    /// Returns a snapshot of the authoritative active bus-writer endpoint (B4).
    pub fn active_writer_endpoint(&self) -> WriterEndpoint {
        self.active_writer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// Capture routing status and its writer endpoint under the publication lock.
    pub(crate) fn owner_routing_snapshot(
        &self,
    ) -> (crate::model::EffectiveOwner, crate::model::OwnerReason, WriterEndpoint) {
        let writer = self.active_writer.lock().unwrap_or_else(|e| e.into_inner());
        let effective = self.effective_owner();
        let reason = self.owner_reason();
        // The legacy session-loss path marks SAFE-HOLD and publishes Failed before its
        // nonblocking endpoint update. If it missed the lock, the registered legacy
        // endpoint still carries the same writer's stop flag and SAFE-HOLD control.
        let endpoint = match &*writer {
            WriterEndpoint::Legacy {
                control_stop: Some(control_stop),
                safe_hold,
            } if effective == crate::model::EffectiveOwner::Failed
                && safe_hold.reason()
                    == crate::rt_core::safe_hold::SafeHoldReason::SessionUncertainState =>
            {
                WriterEndpoint::DetachedSafeHold {
                    control_stop: Arc::clone(control_stop),
                    safe_hold: Arc::clone(safe_hold),
                }
            }
            endpoint => endpoint.clone(),
        };
        (effective, reason, endpoint)
    }

    /// True if a detached `armd-control` thread currently holds an energized/unknown-state driver
    /// in SAFE-HOLD (e.g. after a startup timeout or stalled handback).
    pub fn has_detached_safe_hold(&self) -> bool {
        match self.active_writer_endpoint() {
            WriterEndpoint::DetachedSafeHold { safe_hold, .. } => !safe_hold.is_exited(),
            WriterEndpoint::Executor(h) => {
                let sh = h.safe_hold_control();
                sh.is_active() && !sh.is_exited()
            }
            WriterEndpoint::Legacy { safe_hold, .. } => {
                safe_hold.is_active() && !safe_hold.is_exited()
            }
            WriterEndpoint::Transferring => false,
        }
    }

    /// True ONLY once the active writer's `armd-control` thread has actually entered the
    /// SAFE-HOLD loop (`safe_hold.is_active() && !safe_hold.is_exited()`).
    pub fn is_detached_safe_hold_active(&self) -> bool {
        match self.active_writer_endpoint() {
            WriterEndpoint::DetachedSafeHold { safe_hold, .. } => {
                safe_hold.is_active() && !safe_hold.is_exited()
            }
            WriterEndpoint::Executor(h) => {
                let sh = h.safe_hold_control();
                sh.is_active() && !sh.is_exited()
            }
            WriterEndpoint::Legacy { safe_hold, .. } => {
                safe_hold.is_active() && !safe_hold.is_exited()
            }
            WriterEndpoint::Transferring => false,
        }
    }

    /// Wait for a late startup loser to close a confirmed-disarmed transport.
    pub async fn wait_for_late_startup_close(&self) {
        let WriterEndpoint::DetachedSafeHold { safe_hold, .. } = self.active_writer_endpoint() else {
            return std::future::pending().await;
        };
        loop {
            if safe_hold.is_active() || safe_hold.process_exit_requested() {
                return std::future::pending().await;
            }
            if safe_hold.is_exited() {
                return;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    /// Returns the active writer's [`SafeHoldControl`] handle for observability and testing.
    pub fn active_safe_hold_control(&self) -> Arc<crate::rt_core::safe_hold::SafeHoldControl> {
        match self.active_writer_endpoint() {
            WriterEndpoint::DetachedSafeHold { safe_hold, .. } => safe_hold,
            WriterEndpoint::Executor(h) => h.safe_hold_control(),
            WriterEndpoint::Legacy { safe_hold, .. } => safe_hold,
            WriterEndpoint::Transferring => Arc::clone(&self.legacy_safe_hold),
        }
    }

    /// Current ownership mode (`OWNER_LEGACY`, `OWNER_TRANSFERRING`, `OWNER_EXECUTOR`, `OWNER_FAILED`).
    pub fn owner_mode(&self) -> u8 {
        self.owner_mode.load(Ordering::Acquire)
    }

    /// Configured control frequency (Hz, immutable after startup, lock-free).
    pub fn control_frequency_hz(&self) -> u32 {
        self.control_frequency_hz
    }

    /// Lock-free current stop generation (bumped under the owner lock on Stop).
    pub fn stop_generation(&self) -> u64 {
        self.stop_gen.load(Ordering::SeqCst)
    }

    /// Lock-free current E-stop / safety epoch id.
    pub fn estop_epoch(&self) -> u64 {
        self.estop_epoch.load(Ordering::SeqCst)
    }

    /// Lock-free mirror of the active lease generation (`0` when no lease is held).
    pub fn lease_generation(&self) -> u64 {
        self.lease_gen_mirror.load(Ordering::SeqCst)
    }

    /// Lock-free admission stamp captured ONCE at request entry (WS reader or REST entry).
    pub fn capture_admission_stamp(&self) -> AdmissionStamp {
        AdmissionStamp {
            stop_gen: self.stop_generation(),
            estop_epoch: self.estop_epoch(),
            lease_gen: self.lease_generation(),
            connection_id: 0,
            request_id: next_admission_request_id(),
        }
    }

    /// Human-readable ownership mode name exposed in `GET /api/v1/diagnostics/tick`.
    pub fn owner_mode_name(&self) -> &'static str {
        match self.owner_mode() {
            OWNER_LEGACY => "legacy",
            OWNER_TRANSFERRING => "transferring",
            OWNER_EXECUTOR => "executor",
            OWNER_FAILED => "failed",
            _ => "unknown",
        }
    }

    /// Effective control-loop owner (`Legacy`, `Transferring`, `Executor`, or `Failed`, lock-free).
    pub fn effective_owner(&self) -> crate::model::EffectiveOwner {
        match self.owner_mode() {
            OWNER_EXECUTOR => crate::model::EffectiveOwner::Executor,
            OWNER_TRANSFERRING => crate::model::EffectiveOwner::Transferring,
            OWNER_FAILED => crate::model::EffectiveOwner::Failed,
            _ => crate::model::EffectiveOwner::Legacy,
        }
    }

    /// Why the daemon is running under its current effective owner (lock-free).
    pub fn owner_reason(&self) -> crate::model::OwnerReason {
        crate::model::OwnerReason::from_u8(self.owner_reason.load(Ordering::Acquire))
    }

    /// Records the startup owner selection reason before ownership transfer or after a recoverable
    /// DRV-F1 handback to legacy.
    pub async fn set_owner_reason(&self, reason: crate::model::OwnerReason) {
        {
            let _writer = self.update_safe_hold_routing();
            self.owner_reason.store(reason as u8, Ordering::Release);
        }
        if self.owner_mode() == OWNER_LEGACY {
            let mut inner = self.inner.write().await;
            if !inner.detached {
                inner.owner_reason = reason;
            }
        }
    }

    /// Mock-only test hook: transitions a driverless supervisor into `OWNER_FAILED` with
    /// `StartupFailedDetachedSafeHold` so E2E tests can exercise fresh-load cockpit behavior
    /// against `503 EXECUTOR_UNAVAILABLE` gating on observation/diagnostics.
    #[doc(hidden)]
    pub async fn force_owner_failed_for_mock_test(&self) -> Result<(), String> {
        let guard = self.inner.write().await;
        if guard.driver.is_some() {
            return Err("force_owner_failed_for_mock_test refuses when a hardware driver is mounted".into());
        }
        self.published_config.set_available(false);
        {
            let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
            let _writer = self.update_safe_hold_routing();
            self.owner_reason.store(
                crate::model::OwnerReason::StartupFailedDetachedSafeHold as u8,
                Ordering::Release,
            );
            *slot = OwnerSlot::Failed;
            self.owner_mode.store(OWNER_FAILED, Ordering::Release);
        }
        drop(guard);
        Ok(())
    }

    /// Attaches the legacy periodic control loop's [`ExecutorStats`] so `GET /api/v1/diagnostics/tick`
    /// reports `skipped_releases`, monotonic release peaks/thresholds, and single-completion publication
    /// into [`LockFreeTickStats`] in Legacy mode.
    pub fn attach_legacy_loop_stats(&self, stats: Arc<crate::rt_core::executor::ExecutorStats>) {
        stats.attach_legacy_tick_ring(Arc::clone(&self.tick_stats));
        *self.legacy_loop_stats.lock().unwrap_or_else(|e| e.into_inner()) = Some(stats);
    }

    /// Signals stop on the legacy periodic control loop, recording the monotonic shutdown timestamp
    /// and waking Linux futex sleep when legacy loop stats are attached.
    pub fn signal_legacy_stop(&self, stop: &AtomicBool) {
        let stats = self.legacy_loop_stats.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if let Some(stats) = stats {
            stats.signal_stop(stop);
        } else {
            stop.store(true, Ordering::SeqCst);
        }
    }

    /// Handle to the synchronous RT executor when ownership has transferred.
    pub fn executor_handle(&self) -> Option<crate::rt_core::executor::RtExecutorHandle> {
        let slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
        match &*slot {
            OwnerSlot::Executor(h) => Some(h.clone()),
            _ => None,
        }
    }

    pub(super) fn check_legacy_under_guard(&self, inner: &SupervisorInner) -> Result<(), ArmError> {
        let mode = self.owner_mode.load(Ordering::Acquire);
        if !inner.detached && mode == OWNER_LEGACY && !self.has_detached_safe_hold() {
            Ok(())
        } else if mode == OWNER_EXECUTOR {
            Err(owner_transferred())
        } else {
            Err(executor_unavailable())
        }
    }

    pub(super) fn drain_diag(&self) {
        let sink = self.sinks.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if let Some(s) = sink {
            s.drain_diag(&self.tick_stats);
        }
    }

    /// Transfers ownership of `SupervisorInner` (`ArmCore` + bus driver) once at startup
    /// into the synchronous RT executor OS thread.
    pub async fn start_executor(
        &self,
        cfg: crate::rt_core::executor::ExecutorConfig,
    ) -> Result<crate::rt_core::executor::RtExecutorHandle, ArmError> {
        self.start_executor_with_hooks(cfg, crate::rt_core::executor::PersistTestHooks::default()).await
    }

    #[doc(hidden)]
    pub async fn start_executor_with_hooks(
        &self,
        cfg: crate::rt_core::executor::ExecutorConfig,
        hooks: crate::rt_core::executor::PersistTestHooks,
    ) -> Result<crate::rt_core::executor::RtExecutorHandle, ArmError> {
        let workers = crate::rt_core::executor::PrespawnedExecutor::prespawn(&hooks)
            .map_err(|e| ArmError::Internal(e.to_string()))?;
        self.transfer_to_executor(cfg, hooks, workers).await
    }

    #[doc(hidden)]
    pub fn reserve_executor_drop_worker(&self, workers: &mut crate::rt_core::executor::PrespawnedExecutor) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let mut parked = self.drop_safe_hold_worker.lock().unwrap_or_else(|e| e.into_inner());
            if parked.is_none() {
                *parked = workers.safe_hold_drop.take();
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = workers;
    }

    #[doc(hidden)]
    pub async fn transfer_to_executor(
        &self,
        cfg: crate::rt_core::executor::ExecutorConfig,
        hooks: crate::rt_core::executor::PersistTestHooks,
        mut workers: crate::rt_core::executor::PrespawnedExecutor,
    ) -> Result<crate::rt_core::executor::RtExecutorHandle, ArmError> {
        self.reserve_executor_drop_worker(&mut workers);
        self.ensure_dispatcher()?;
        let saved_legacy_stop = {
            let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
            if !matches!(*slot, OwnerSlot::Legacy) {
                return Err(ArmError::Rejected {
                    status: 409,
                    code: "OWNER_ALREADY_TRANSFERRED".into(),
                    message: "RT executor ownership can only be transferred once from Legacy mode".into(),
                });
            }
            *slot = OwnerSlot::Transferring;
            let mut w = self.update_safe_hold_routing();
            let prev_stop = match &*w {
                WriterEndpoint::Legacy { control_stop, .. } => control_stop.clone(),
                _ => None,
            };
            *w = WriterEndpoint::Transferring;
            self.owner_mode.store(OWNER_TRANSFERRING, Ordering::Release);
            prev_stop
        };
        let mut rollback = TransferGuard {
            sup: self,
            armed: true,
            saved_legacy_stop,
        };

        // The single `.await` point in handoff: if cancelled here, `TransferGuard` rolls back to `Legacy`.
        let mut guard = self.inner.write().await;

        let restore_legacy = |rollback: &mut TransferGuard<'_>| {
            {
                let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                let mut w = self.update_safe_hold_routing();
                if matches!(*slot, OwnerSlot::Transferring) {
                    *slot = OwnerSlot::Legacy;
                    self.owner_mode.store(OWNER_LEGACY, Ordering::Release);
                }
                if matches!(*w, WriterEndpoint::Transferring) {
                    *w = WriterEndpoint::Legacy {
                        control_stop: rollback.saved_legacy_stop.take(),
                        safe_hold: Arc::clone(&self.legacy_safe_hold),
                    };
                }
            }
            rollback.armed = false;
        };

        // Zero `.await` points below this line: drain all socket-close disconnects queued while
        // the write lock was held or during `OWNER_TRANSFERRING` BEFORE checking transfer state,
        // seeding `ConnLifecycleClient`, or transferring to RT, so RT never inherits a stale connection
        // or lease.
        if !guard.detached {
            let _ = self.drain_pending_disconnects_under_guard(&mut guard, None);
            guard.purge_closed_live_connections();
        }
        if guard.detached
            || guard.calibration_busy
            || guard.motor_zero_busy
            || guard.zero_check_persisting.is_some()
            || guard.gravity_comp.is_some()
            || guard.macro_run.is_some()
            || guard.mit.owner != crate::mit::MitOwner::Off
            || guard.mit.revoke_pending
            || guard.mode_switch.active_session.is_some()
        {
            restore_legacy(&mut rollback);
            return Err(ArmError::Rejected {
                status: 409,
                code: "TRANSFER_BLOCKED".into(),
                message: "Cannot transfer ownership while calibration, zero_check persistence, motor_zero, gravity compensation, macro action, or MIT tracking (active or lost) is active".into(),
            });
        }
        #[cfg(feature = "policy-runtime")]
        if guard.policy_loading || guard.policy_run.is_some() {
            restore_legacy(&mut rollback);
            return Err(ArmError::Rejected {
                status: 409,
                code: "TRANSFER_BLOCKED".into(),
                message: "Cannot transfer ownership while policy runtime is active or loading".into(),
            });
        }
        if guard.config.dof > crate::rt_core::mailbox::MAX_DOF {
            restore_legacy(&mut rollback);
            return Err(ArmError::Rejected {
                status: 503,
                code: "UNSUPPORTED_RT_CONFIG".into(),
                message: format!(
                    "Profile DOF {} exceeds the RT executor mailbox limit of {} axes. Use a supported follower profile within this limit.",
                    guard.config.dof,
                    crate::rt_core::mailbox::MAX_DOF
                ),
            });
        }
        // Pre-allocate MIT runtime vectors before handing ownership to `armd-control` so
        // activation and handback perform zero heap allocations on RT.
        let j_len = guard.mit.joints.len();
        if guard.mit.joints.capacity() < crate::rt_core::mailbox::MAX_DOF {
            guard.mit.joints.reserve(crate::rt_core::mailbox::MAX_DOF.saturating_sub(j_len));
        }
        let ff_len = guard.mit.last_ff.len();
        if guard.mit.last_ff.capacity() < crate::rt_core::mailbox::MAX_DOF {
            guard.mit.last_ff.reserve(crate::rt_core::mailbox::MAX_DOF.saturating_sub(ff_len));
        }
        guard.mit_gate_proof = None;
        // Flush any legacy E-stop acks already applied before handoff so waiting callers
        // receive their exact recorded (state, epoch) instead of stalling after transfer,
        // and drop any legacy retired fault Arcs off-thread before transferring ownership.
        // Driver preflight (`position_limits` / `supports_rt_executor`) executes inside
        // `armd-control`'s bounded `StartupSlot` transaction so no driver callback can stall
        // or unwind on the caller thread while `SupervisorLock` is held.
        Self::flush_legacy_estop_acks_into(&self.estop_reg, &mut guard);
        guard.safety.drain_retired_state_arcs_off_thread();
        guard.tracking.normalize_spares_off_thread();
        guard.prepare_workspace_eval_bufs();
        guard.prepare_park_release_spare();
        guard.refresh_schema_cache();

        let initial_gen = self.inner.generation();
        let mut candidate_pub_cfg =
            crate::rt_core::requests::config::PublishedConfig::from_inner(&guard);
        candidate_pub_cfg.gravity_comp_supported =
            guard.gravity_comp_support_for_owner(true).is_ok();
        let staged_hover_jobs = guard.hover_jobs.clone();
        let staged_service_identity = Arc::new(
            crate::rt_core::publish::ServiceIdentity::from_published_config(
                guard.core.id(),
                cfg.boot,
                &candidate_pub_cfg,
            ),
        );
        let shell = SupervisorInner::detached_shell(
            &guard.config,
            self.estop_state.clone(),
            self.stop_gen.clone(),
            self.lease_gen_mirror.clone(),
            self.closed_bitset.clone(),
            self.atomic_fenced_lease_gen.clone(),
            self.pending_disconnect_hold.clone(),
        );
        // Clone the preallocated legacy waiter slots and transform any in-flight LegacyWs torque
        // transition BEFORE moving `real` into the executor:
        // - LegacyWs enable -> DetachedCancel (`Cancelling`) so the executor never retries or arms
        //   an abandoned legacy WS enable and cleanly calls `drv.abort_enable()`.
        // - LegacyWs disable -> Detached so dispatched/protective hardware disables complete cleanly.
        // Waiters are settled as `OwnerTransferred` ONLY AFTER the writer transfer commits (or fails
        // unrecoverably); on rollback (`BeforeTransfer` or `into_exclusive` failure), the original
        // transition and waiter remain intact.
        let handoff_slots = guard.legacy_torque_slots.clone();
        let saved_legacy_transition = guard.torque_transition;
        match guard.torque_transition {
            Some(driver_transitions::TorqueTransition::Enable(mut reducer))
                if matches!(reducer.origin, driver_transitions::EnableOrigin::LegacyWs { .. }) =>
            {
                reducer.origin = driver_transitions::EnableOrigin::DetachedCancel;
                reducer.phase = driver_transitions::EnableReducerPhase::Cancelling;
                reducer.authority = None;
                guard.torque_transition = Some(driver_transitions::TorqueTransition::Enable(reducer));
            }
            Some(driver_transitions::TorqueTransition::Disable {
                origin: driver_transitions::DisableOrigin::LegacyWs { deadline, .. },
                kind,
            }) => {
                // Preserve `Some(deadline)` across owner handoff so an undispatched disable still
                // expires cleanly on the new owner without transmitting past its deadline; once
                // dispatched (or protective), the new owner clears the deadline and completes it.
                let handoff_dl = if matches!(kind, crate::driver::DisableKind::DisableProtective { .. })
                    || guard.torque_intent == driver_transitions::TorqueIntent::Off
                {
                    None
                } else {
                    Some(deadline)
                };
                guard.torque_transition = Some(driver_transitions::TorqueTransition::Disable {
                    origin: driver_transitions::DisableOrigin::Detached { deadline: handoff_dl },
                    kind,
                });
            }
            _ => {}
        }
        let mut real = std::mem::replace(&mut *guard, shell);
        let live_ids: Vec<u64> = real.live_connection_ids().collect();
        let seeded_ws_sinks = self.ws_slots.sinks_for_live_ids(&live_ids);
        if let Some(slot) = real.driver.take() {
            match slot.into_exclusive() {
                Ok(exclusive) => real.driver = Some(exclusive),
                Err((legacy_slot, reason)) => {
                    real.driver = Some(legacy_slot);
                    *guard = real;
                    guard.torque_transition = saved_legacy_transition;
                    restore_legacy(&mut rollback);
                    return Err(ArmError::Rejected {
                        status: 503,
                        code: "UNSUPPORTED_RT_DRIVER".into(),
                        message: format!("Cannot transfer ownership: {reason}"),
                    });
                }
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            real.flush_torque_shadow();
            real.torque_shadow
                .set_owner(crate::torque::shadow::ShadowOwner::Executor);
            if let Err(e) = self.torque_shadow.start_worker() {
                tracing::warn!("Failed to start torque shadow worker thread on executor handoff: {e}");
            }
        }

        match crate::rt_core::executor::transfer(
            workers.control,
            workers.persist,
            workers.monitor,
            self.startup_feedback_pending.load(Ordering::Relaxed),
            real,
            cfg,
            initial_gen,
            Arc::clone(&self.config_write_mutex),
            Arc::clone(&self.published_config),
            Arc::clone(&self.estop_reg),
            Arc::clone(&self.tick_stats),
            Arc::clone(&self.control_sched),
            Arc::clone(&self.control_period_us),
            Arc::clone(&self.internal_fault_lane),
            Arc::clone(&self.legacy_safe_hold),
            hooks,
        ) {
            Ok((handle, sinks, ready_payload, startup_gate, _startup_watch)) => {
                // Single startup activation barrier (R5 Major 2 / M2):
                // Commit staged hub snapshots, observation prewarm, scheduler readiness,
                // published_config and sinks before releasing `armd-control`. Publish the executor
                // endpoint at the activation commit, with both routing locks held.
                startup_gate.check_commit_hook(false);
                if startup_gate.expired() || self.startup_mutations_fenced() {
                    startup_gate.mark_aborted();
                    let mut any_settled = false;
                    for slot in &handoff_slots {
                        any_settled |= slot.settle_owner_transferred();
                    }
                    self.published_config.set_available(false);
                    {
                        let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                        let mut w = self.update_safe_hold_routing();
                        *slot = OwnerSlot::Failed;
                        self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                        *w = WriterEndpoint::DetachedSafeHold {
                            safe_hold: handle.safe_hold_control(),
                            control_stop: Arc::new(AtomicBool::new(true)),
                        };
                    }
                    rollback.armed = false;
                    drop(guard);
                    if any_settled {
                        self.legacy_torque_notify.notify_waiters();
                    }
                    return Err(ArmError::Internal(
                        "RT executor startup timed out before activation barrier".into(),
                    ));
                }
                let mut any_settled = false;
                for slot in &handoff_slots {
                    any_settled |= slot.settle_owner_transferred();
                }
                handle.seed_connection_reply_sinks(seeded_ws_sinks);
                self.hub.set_motion_config(ready_payload.staged_motion_cfg);
                self.hub.update_prep_env(ready_payload.staged_prep_env);
                self.hub.set_service_identity(staged_service_identity);
                self.hub.set_schema_cache(
                    ready_payload.staged_schema.0,
                    ready_payload.staged_schema.1,
                );
                self.hub.install_prewarm_template_and_front(
                    ready_payload.staged_obs_template,
                    ready_payload.staged_front_obs,
                );
                *self
                    .control_sched
                    .lock()
                    .unwrap_or_else(|e| e.into_inner()) = Some(ready_payload.staged_sched);
                self.published_config.publish(candidate_pub_cfg, initial_gen);
                *self
                    .executor_hover_jobs
                    .lock()
                    .unwrap_or_else(|e| e.into_inner()) = staged_hover_jobs;
                *self.sinks.lock().unwrap_or_else(|e| e.into_inner()) = Some(sinks);
                self.executor_base_gen.store(initial_gen, Ordering::Release);
                let mut staged_readiness = ready_payload.staged_readiness;
                startup_gate.check_commit_hook(true);
                {
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let mut writer = self.update_safe_hold_routing();
                    let mut readiness = staged_readiness
                        .as_ref()
                        .map(|_| crate::rt_core::sched::lock_readiness());
                    let mut displaced_readiness = None;
                    let activated = startup_gate.mark_activated(
                        || {
                            if let (Some(guard), Some(staged)) =
                                (readiness.as_mut(), staged_readiness.take())
                            {
                                displaced_readiness = Some(guard.replace(staged));
                            }
                            // Both routing locks keep this route private until
                            // the gate commits or the failure route replaces it.
                            *slot = OwnerSlot::Executor(handle.clone());
                            *writer = WriterEndpoint::Executor(handle.clone());
                            !self.startup_mutations_fenced()
                        },
                        || self.owner_mode.store(OWNER_EXECUTOR, Ordering::Release),
                    );
                    if !activated {
                        if let (Some(guard), Some(prior)) =
                            (readiness.as_mut(), displaced_readiness.as_mut())
                        {
                            std::mem::swap(&mut **guard, prior);
                        }
                    }
                    drop(readiness);
                    drop(displaced_readiness);
                    if !activated {
                        startup_gate.mark_aborted();
                        self.published_config.set_available(false);
                        *slot = OwnerSlot::Failed;
                        *writer = WriterEndpoint::DetachedSafeHold {
                            safe_hold: handle.safe_hold_control(),
                            control_stop: Arc::new(AtomicBool::new(true)),
                        };
                        self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                        rollback.armed = false;
                        drop(guard);
                        if any_settled {
                            self.legacy_torque_notify.notify_waiters();
                        }
                        return Err(ArmError::Internal(
                            "RT executor startup activation expired or was fenced".into(),
                        ));
                    }
                }
                self.startup_feedback_pending.store(false, Ordering::Relaxed);
                rollback.armed = false;
                drop(guard);
                if any_settled {
                    self.legacy_torque_notify.notify_waiters();
                }
                // Forward any socket-close disconnects queued in the tiny window between draining
                // `guard` and publishing `OWNER_EXECUTOR` directly to the new RT owner.
                self.forward_pending_disconnects_to_executor(&handle);
                self.hub.wake();
                Ok(handle)
            }
            Err(crate::rt_core::executor::SpawnExecutorError::BeforeTransfer {
                mut core,
                msg,
            }) => {
                if let Some(mut slot) = core.driver.take() {
                    if let Some(drv) = slot.as_exclusive_mut() {
                        drv.set_rt_mode(false);
                    }
                    core.driver = Some(slot.into_legacy(Arc::clone(&self.driver_lock_attempts)));
                }
                *guard = *core;
                guard.torque_transition = saved_legacy_transition;
                #[cfg(not(target_arch = "wasm32"))]
                guard
                    .torque_shadow
                    .set_owner(crate::torque::shadow::ShadowOwner::Legacy);
                let _ = self.drain_pending_disconnects_under_guard(&mut guard, None);
                guard.purge_closed_live_connections();
                restore_legacy(&mut rollback);
                drop(guard);
                self.try_drain_pending_disconnects_legacy();
                Err(ArmError::Internal(msg))
            }
            Err(crate::rt_core::executor::SpawnExecutorError::Fatal(msg)) => {
                let mut any_settled = false;
                for slot in &handoff_slots {
                    any_settled |= slot.settle_owner_transferred();
                }
                self.published_config.set_available(false);
                {
                    // `Fatal` only fires after `armd-control` confirmed disarmed/driverless and
                    // dropped `core`; publish a terminal exited endpoint so `active_writer` does
                    // not remain stuck in `Transferring`.
                    let exited_sh = Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new());
                    exited_sh.record_process_exit_outcome_lockfree(&PanicDisableOutcome::NoDriver);
                    exited_sh.mark_exited();
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let mut w = self.update_safe_hold_routing();
                    *slot = OwnerSlot::Failed;
                    self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                    *w = WriterEndpoint::DetachedSafeHold {
                        safe_hold: exited_sh,
                        control_stop: Arc::new(AtomicBool::new(true)),
                    };
                }
                rollback.armed = false;
                drop(guard);
                if any_settled {
                    self.legacy_torque_notify.notify_waiters();
                }
                Err(msg.into())
            }
            Err(crate::rt_core::executor::SpawnExecutorError::FatalDetachedSafeHold {
                msg,
                safe_hold,
                control_stop,
            }) => {
                let mut any_settled = false;
                for slot in &handoff_slots {
                    any_settled |= slot.settle_owner_transferred();
                }
                self.published_config.set_available(false);
                {
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let mut w = self.update_safe_hold_routing();
                    *slot = OwnerSlot::Failed;
                    self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                    *w = WriterEndpoint::DetachedSafeHold {
                        safe_hold,
                        control_stop,
                    };
                }
                rollback.armed = false;
                drop(guard);
                if any_settled {
                    self.legacy_torque_notify.notify_waiters();
                }
                Err(msg.into())
            }
        }
    }
}
