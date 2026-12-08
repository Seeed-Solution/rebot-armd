//! Control-thread owned state, deferred safety log forwarding, and maintenance/E-stop drains.

use super::*;

/// Copy-only off-RT watchdog park preparation result pushed by `armd-persist` and installed on
/// `armd-control` with zero heap allocations and zero frees.
#[derive(Clone, Copy)]
pub(super) struct WatchdogParkPlan {
    pub(super) generation: u64,
    pub(super) attempt: u8,
    pub(super) plan: Result<super::requests::motion::PreparedMotionSlot, crate::safety::BoundedText<160>>,
}

/// Single production forwarding path from `core.safety`'s inline log ring into the bounded
/// downstream SPSC `safety_log_tx` ring (zero RT heap allocations, zero frees).
///
/// Converges BOTH freshly popped and retained `"Stopped hold output failed"` occurrences into a
/// single pending aggregate and enforces ONE active-sink delivery gate timestamped on the exact
/// driver clock right at acceptance (zero double delivery within 1 s, lossless across ring full).
#[doc(hidden)]
pub fn forward_deferred_safety_logs(
    core: &mut SupervisorInner,
    safety_log_tx: &mut Producer<SafetyLogEvent>,
    stats: &ExecutorStats,
    now: Instant,
) -> bool {
    let mut drained = false;
    while let Some(ev) = core.safety.pop_log_event() {
        match ev {
            SafetyLogEvent::StoppedHoldOutputFailed {
                partial,
                suppressed,
                message,
                logged_at,
            } => {
                core.hold_tx_error_suppressed = core
                    .hold_tx_error_suppressed
                    .saturating_add(1)
                    .saturating_add(suppressed);
                core.last_hold_tx_error_log = core.last_hold_tx_error_delivered;
                core.pending_hold_tx_error_retry = Some((partial, message, logged_at));
            }
            other => {
                if safety_log_tx.push(other).is_err() {
                    core.safety_log_ring_dropped = core.safety_log_ring_dropped.saturating_add(1);
                    stats.safety_log_dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        drained = true;
    }
    if core.hold_tx_error_suppressed > 0 {
        if let Some((partial, message, logged_at)) = core.pending_hold_tx_error_retry {
            let check_at = core.driver_clock_now_or(now);
            let stamp = check_at.max(logged_at);
            let window_ready = core
                .last_hold_tx_error_delivered
                .is_none_or(|d| stamp.saturating_duration_since(d) >= Duration::from_secs(1));
            if window_ready {
                let out_ev = SafetyLogEvent::StoppedHoldOutputFailed {
                    partial,
                    suppressed: core.hold_tx_error_suppressed - 1,
                    message,
                    logged_at,
                };
                if safety_log_tx.push(out_ev).is_ok() {
                    let delivered_at = core.driver_clock_now_or(stamp).max(stamp);
                    core.hold_tx_error_suppressed = 0;
                    core.pending_hold_tx_error_retry = None;
                    core.last_hold_tx_error_log = Some(delivered_at);
                    core.last_hold_tx_error_delivered = Some(delivered_at);
                    drained = true;
                }
            }
        }
    }
    drained
}

const SHUTDOWN_ADMISSION_RESERVE: Duration = Duration::from_millis(250);
const SHUTDOWN_COMMIT_RESERVE: Duration = Duration::from_millis(50);

pub(super) struct DeferredShutdown {
    req_id: u64,
    deadline: Instant,
    phase: ShutdownPhase,
    stop: ShutdownStopStamp,
}

#[derive(Clone, Copy)]
enum ShutdownPhase {
    Admission,
    RestAdmission,
    Commit { token: u64 },
}

impl ShutdownPhase {
    fn reserve(self) -> Duration {
        match self {
            Self::Admission | Self::RestAdmission => SHUTDOWN_ADMISSION_RESERVE,
            Self::Commit { .. } => SHUTDOWN_COMMIT_RESERVE,
        }
    }
}

fn shutdown_probe_deadline(deadline: Instant, now: Instant) -> Instant {
    if deadline.saturating_duration_since(now) > Duration::from_millis(20) {
        deadline - Duration::from_millis(10)
    } else {
        deadline
    }
}

/// Compare edges so an already latched Fault does not bypass the deferral.
#[derive(PartialEq, Eq)]
struct ShutdownStopStamp {
    stop_gen: u64,
    estop: (u64, bool),
    lease_gen: Option<u64>,
    lease_fence: u64,
    fault_latches: u64,
}

impl ShutdownStopStamp {
    fn capture(core: &SupervisorInner) -> Self {
        Self {
            stop_gen: core.current_stop_gen(),
            estop: core.estop_state.snapshot(),
            lease_gen: core.active_lease.as_ref().map(|lease| lease.generation),
            lease_fence: core.effective_fenced_lease_generation(),
            fault_latches: core.safety.latch_count(),
        }
    }
}

pub(super) struct ControlState {
    pub(super) shutdown_committed: bool,
    pub(super) deferred_shutdown: Option<DeferredShutdown>,
    pub(super) control_stop: Arc<AtomicBool>,
    pub(super) lifecycle: Arc<LifecycleControl>,
    pub(super) stop_requests: StopRequests,
    pub(super) estop_ack_tx: Producer<EstopAck>,
    pub(super) estop_overflow_gen: Arc<AtomicU64>,
    pub(super) reclaim_state_tx: Producer<Arc<SafetyState>>,
    pub(super) reclaim_stop_tx: Producer<RetiredStopPayloads>,
    pub(super) reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    pub(super) reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    pub(super) reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    pub(super) reclaim_return_rx: Consumer<Arc<SafetyState>>,
    pub(super) safety_log_tx: Producer<SafetyLogEvent>,
    pub(super) shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    pub(super) stats: Arc<ExecutorStats>,
    pub(super) maint_req_rx: Consumer<MaintRequest>,
    pub(super) maint_rep_tx: Producer<MaintReply>,
    /// Reply for a maintenance op serviced before Step 3 commit / Step 6 publish, held until
    /// strictly after Step 6 publication (or flushed immediately when `CommitShutdown` stops).
    pub(super) pending_maint_reply: Option<MaintReply>,
    pub(super) persist_job_tx: Producer<PendingZeroCheckPersist>,
    pub(super) persist_cmd_rx: Consumer<PersistCmd>,
    pub(super) persist_rep_tx: Producer<PersistReply>,
    /// Precomputed off-RT watchdog park plans (Copy-only, 0 alloc / 0 free on `armd-control`).
    pub(super) watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    pub(super) last_woken_watchdog_park: Option<(u64, u8)>,
    /// Retained persistence reply if `persist_rep_tx` was temporarily full (flushed before popping).
    pub(super) pending_persist_reply: Option<PersistReply>,
    /// Retained rejected persistence job if `persist_job_tx` and `offload_reclaim_tx` were both saturated.
    pub(super) retained_persist_job: Option<(PendingZeroCheckPersist, Option<Box<dyn Any + Send>>)>,
    /// Dedicated bounded lock-free SPSC off-thread reclamation & deferred-log ring.
    pub(super) offload_reclaim_tx: Producer<OffloadReclaim>,
    pub(super) persist_wake: Thread,
    pub(super) persist_granted: Option<(u64, ConfigDomain)>,
    /// Action whose live policy activated on `armd-control` while `.pending` awaits publication
    /// onto the official path (`PersistCmd::Published`), paired with its owner-side publication
    /// deadline (`ctx.now + CONFIG_PROPOSAL_BUDGET`).
    pub(super) persist_awaiting_publish: Option<(u64, Instant)>,
    /// True from reservation / `.pending` staging until `armd-persist` begins the official
    /// rename (`<official>.pending` -> `<official>`) or the pre-activation hold is released.
    /// Tracked independently of `core.zero_check_persisting` so pre-activation failures and
    /// handback never leave a `Reconciling` hold for an untouched official file.
    pub(super) persist_official_untouched: Arc<AtomicBool>,
    /// Last action ID whose post-activation publication deadline expired on `armd-control`, so a
    /// late `PersistCmd::Published` does not mirror text into `TerminalCaptureChannel`.
    pub(super) publish_timed_out_action: Arc<AtomicU64>,
    pub(super) next_persist_req: u64,
    pub(super) disconnect_code_buf: Option<String>,
    pub(super) disconnect_msg_buf: Option<String>,
    /// Preallocated message buffer for release-tail persistence queue saturation (recycled if returned).
    pub(super) sat_msg_buf: Option<String>,
    pub(super) hooks: PersistTestHooks,
}

/// True when `armd-control` itself permanently or currently holds another strong reference to
/// `ack.state` inside `core.safety`, proving that dropping `ack` on `armd-control` cannot be
/// the final `Arc` drop (single-thread guaranteed, zero race with `armd-dispatch`).
#[inline]
pub(super) fn is_owner_retained_state(ack: &EstopAck, core: &SupervisorInner) -> bool {
    !matches!(*ack.state, SafetyState::Fault(_))
        || std::ptr::eq(Arc::as_ptr(&ack.state), core.safety.state() as *const SafetyState)
}

/// RAII allocation-counting window for one whole release or one sub-release wake.
///
/// Declared FIRST in its lexical scope so Rust drops it LAST — strictly after all locals
/// (including `TickSample`, `ReleaseGuard`, reply/ack drains, and tail probes) are destroyed —
/// and updates `ExecutorStats`'s cumulative counters outside the droppable diagnostic ring before
/// Release-incrementing `completed_releases` / `completed_wakes`.
pub(super) struct WholeReleaseAllocGuard<'a> {
    pub(super) stats: &'a ExecutorStats,
    pub(super) start: crate::diagnostics::alloc::AllocCounts,
    pub(super) is_wake: bool,
}

impl<'a> WholeReleaseAllocGuard<'a> {
    #[inline]
    pub(super) fn enter(stats: &'a ExecutorStats, is_wake: bool) -> Self {
        Self {
            stats,
            start: crate::diagnostics::alloc::snapshot_counts(),
            is_wake,
        }
    }
}

impl Drop for WholeReleaseAllocGuard<'_> {
    #[inline]
    fn drop(&mut self) {
        let delta = crate::diagnostics::alloc::snapshot_counts().delta_since(self.start);
        if self.is_wake {
            if delta.total() > 0 {
                self.stats.wake_allocs.record(delta);
                self.stats.wake_alloc_calls.fetch_add(delta.total(), Ordering::AcqRel);
            }
            self.stats.completed_wakes.fetch_add(1, Ordering::Release);
        } else {
            if delta.total() > 0 {
                self.stats.release_allocs.record(delta);
            }
            // Note: `completed_releases` is Release-incremented at the single release-completion
            // point after Window 2, diagnostic enqueue, tail probe, and overrun accounting.
        }
    }
}

impl ControlState {

    pub(super) fn emit_estop_ack_if_advanced(&mut self, core: &mut SupervisorInner) {
        let mut woke = false;
        while let Some(front) = core.pending_estop_acks.front() {
            if !self.estop_ack_tx.is_full() {
                let ack = core.pending_estop_acks.pop_front().expect("checked front");
                let _ = self.estop_ack_tx.push(ack);
                woke = true;
            } else if is_owner_retained_state(front, core) {
                let ack = core.pending_estop_acks.pop_front().expect("checked front");
                self.estop_overflow_gen.fetch_max(ack.last_gen, Ordering::Release);
                // Safe: `core.safety` retains a live strong ref on this thread (`is_owner_retained_state`).
                drop(ack);
                woke = true;
            } else if !self.reclaim_state_tx.is_full() {
                let ack = core.pending_estop_acks.pop_front().expect("checked front");
                self.estop_overflow_gen.fetch_max(ack.last_gen, Ordering::Release);
                let _ = self.reclaim_state_tx.push(ack.state);
                woke = true;
            } else {
                // Both `estop_ack_tx` and `reclaim_state_tx` are full and `front.state` is a
                // retired Fault that may own the final strong reference: record the overflow
                // watermark and leave it in bounded `core.pending_estop_acks` until a ring drains.
                self.estop_overflow_gen.fetch_max(front.last_gen, Ordering::Release);
                woke = true;
                break;
            }
        }
        if core.estop_ack_overflow_gen > 0 {
            let ov = std::mem::replace(&mut core.estop_ack_overflow_gen, 0);
            self.estop_overflow_gen.fetch_max(ov, Ordering::Release);
            woke = true;
        }
        if woke {
            core.core.hub().wake();
        }
    }

    /// Clean-exit E-stop drain: moves any remaining pending E-stop acks / retired fault arcs /
    /// retired stop payloads / retired trajectories / retired macro runs into their reclaim rings
    /// or lock-free `offload_reclaim_tx` so nothing drops on RT.
    pub(super) fn drain_estop_and_retired_stopped(&mut self, core: &mut SupervisorInner, now: Instant) {
        if core.move_samples_spares.len() > crate::gripper_calib::executor::MOVE_SAMPLES_SPARE_LIMIT {
            // The maintenance client reserves one reply slot for this teardown payload.
            self.push_maint_reply_or_offload(MaintReply {
                id: 0,
                result: MaintenanceResult::Stopped,
                returned_offsets: None,
                returned_probe: None,
                returned_driver_config_error: None,
                returned_pending: None,
                returned_samples: Some(std::mem::take(&mut core.move_samples_spares)),
                returned_baseline: None,
                returned_planning: None,
            });
        }
        self.emit_estop_ack_if_advanced(core);
        while let Some(ack) = core.pending_estop_acks.pop_front() {
            self.estop_overflow_gen.fetch_max(ack.last_gen, Ordering::Release);
            if let Err(rtrb::PushError::Full(state)) = self.reclaim_state_tx.push(ack.state) {
                push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::SafetyState(state));
            }
        }
        self.drain_retired_states(core, now);
        while let Some(arc) = core.safety.pop_retired_state_arc() {
            if let Err(rtrb::PushError::Full(state)) = self.reclaim_state_tx.push(arc) {
                push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::SafetyState(state));
            }
        }
        while let Some(retired) = core.pending_retired_stops.pop_front() {
            if let Err(rtrb::PushError::Full(retired)) = self.reclaim_stop_tx.push(retired) {
                push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::RetiredStop(retired));
            }
        }
        while let Some(traj) = core.pop_retired_trajectory() {
            if let Err(rtrb::PushError::Full(traj)) = self.reclaim_traj_tx.push(traj) {
                push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::ActiveTrajectory(traj));
            }
        }
        while let Some(run) = core.pop_retired_macro_run() {
            if let Err(rtrb::PushError::Full(run)) = self.reclaim_macro_tx.push(run) {
                push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::MacroRun(run));
            }
        }
        #[cfg(feature = "policy-runtime")]
        while let Some(run) = core.pop_retired_policy_run() {
            if let Err(rtrb::PushError::Full(run)) = self.reclaim_policy_tx.push(run) {
                let _ = self.offload_reclaim_tx.push(OffloadReclaim::PolicyRun(run));
            }
        }
        while let Some(ctx) = core.pop_retired_zero_check_ctx() {
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::ZeroCheckCtx(ctx));
        }
        while let Some(ctx_id) = core.pop_retired_zero_check_ctx_id() {
            let _ = self
                .offload_reclaim_tx
                .push(OffloadReclaim::DiscardZeroCheckCtx(ctx_id));
        }
        if std::mem::replace(&mut core.zero_check_stream_pushed, false) {
            self.persist_wake.unpark();
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(run) = core.pop_retired_gravity_comp() else {
                break;
            };
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::GravityCompRun(run));
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(pol) = core.pop_retired_gravity_comp_policy() else {
                break;
            };
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::GravityCompPolicy(pol));
        }
    }

    /// Moves retired fault `Arc<SafetyState>` snapshots, retired heap motion payloads, retired
    /// `ActiveTrajectory` / `MacroRun` instances, and deferred [`SafetyLogEvent`]s off
    /// `armd-control` into bounded SPSC rings, and replenishes clean recycled fault slots without
    /// allocating or dropping on `armd-control`.
    pub(super) fn drain_retired_states(&mut self, core: &mut SupervisorInner, now: Instant) {
        let mut drained = false;
        while !self.reclaim_state_tx.is_full()
            && (core.safety.fault_arc_pool_len() < FAULT_ARC_POOL_CAPACITY
                || core.safety.formatted_fault_arc_pool_len() < FORMATTED_FAULT_ARC_POOL_CAPACITY
                || core.safety.joint_limit_arc_pool_len() < JOINT_LIMIT_ARC_POOL_CAPACITY)
        {
            let Ok(arc) = self.reclaim_return_rx.pop() else {
                break;
            };
            if let Err(unusable) = core.safety.return_fault_arc(arc) {
                let _ = self.reclaim_state_tx.push(unusable);
                drained = true;
            }
        }
        while !self.reclaim_state_tx.is_full() {
            let Some(arc) = core.safety.pop_retired_state_arc() else {
                break;
            };
            let _ = self.reclaim_state_tx.push(arc);
            drained = true;
        }
        while !self.reclaim_stop_tx.is_full() {
            let Some(retired) = core.pending_retired_stops.pop_front() else {
                break;
            };
            let _ = self.reclaim_stop_tx.push(retired);
            drained = true;
        }
        while !self.reclaim_traj_tx.is_full() {
            let Some(traj) = core.pop_retired_trajectory() else {
                break;
            };
            let _ = self.reclaim_traj_tx.push(traj);
            drained = true;
        }
        while !self.reclaim_macro_tx.is_full() {
            let Some(run) = core.pop_retired_macro_run() else {
                break;
            };
            let _ = self.reclaim_macro_tx.push(run);
            drained = true;
        }
        #[cfg(feature = "policy-runtime")]
        while !self.reclaim_policy_tx.is_full() {
            let Some(run) = core.pop_retired_policy_run() else {
                break;
            };
            let _ = self.reclaim_policy_tx.push(run);
            drained = true;
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(ctx) = core.pop_retired_zero_check_ctx() else {
                break;
            };
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::ZeroCheckCtx(ctx));
            drained = true;
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(ctx_id) = core.pop_retired_zero_check_ctx_id() else {
                break;
            };
            let _ = self
                .offload_reclaim_tx
                .push(OffloadReclaim::DiscardZeroCheckCtx(ctx_id));
            drained = true;
        }
        if std::mem::replace(&mut core.zero_check_stream_pushed, false) {
            self.persist_wake.unpark();
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(run) = core.pop_retired_gravity_comp() else {
                break;
            };
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::GravityCompRun(run));
            drained = true;
        }
        while !self.offload_reclaim_tx.is_full() {
            let Some(pol) = core.pop_retired_gravity_comp_policy() else {
                break;
            };
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::GravityCompPolicy(pol));
            drained = true;
        }
        let lost_inline = core.safety.advance_log_dropped_forwarded();
        if lost_inline > 0 {
            self.stats.safety_log_dropped.fetch_add(lost_inline, Ordering::Relaxed);
            drained = true;
        }
        if forward_deferred_safety_logs(core, &mut self.safety_log_tx, &self.stats, now) {
            drained = true;
        }
        if drained {
            core.core.hub().wake();
        }
    }

    /// Teardown-only handoff (never called on RT ticks): transfers any retained `"Stopped hold
    /// output failed"` aggregate that could not fit into a full `safety_log_tx` ring to
    /// `OffThreadSinks` without ever blocking `armd-control` on a mutex (`try_lock` with a
    /// counted drop on contention).
    pub(super) fn flush_pending_hold_error_for_shutdown(&mut self, core: &mut SupervisorInner) {
        if let Some(ev) = core.take_pending_hold_tx_error_for_shutdown() {
            let mut slot = match self.shutdown_hold_error.try_lock() {
                Ok(guard) => guard,
                Err(std::sync::TryLockError::Poisoned(p)) => p.into_inner(),
                Err(std::sync::TryLockError::WouldBlock) => {
                    core.safety_log_ring_dropped = core.safety_log_ring_dropped.saturating_add(1);
                    self.stats.safety_log_dropped.fetch_add(1, Ordering::Relaxed);
                    return;
                }
            };
            *slot = Some(match slot.take() {
                None => ev,
                Some(SafetyLogEvent::StoppedHoldOutputFailed { suppressed: prev_sup, .. }) => {
                    match ev {
                        SafetyLogEvent::StoppedHoldOutputFailed {
                            partial,
                            suppressed,
                            message,
                            logged_at,
                        } => SafetyLogEvent::StoppedHoldOutputFailed {
                            partial,
                            suppressed: suppressed.saturating_add(1).saturating_add(prev_sup),
                            message,
                            logged_at,
                        },
                        other => other,
                    }
                }
                Some(_) => ev,
            });
            core.core.hub().wake();
        }
    }

    /// On panic before publication: retire unpublished `pending_estop_acks` state `Arc`s
    /// off-thread WITHOUT emitting `EstopAck` (waiters receive `503 EXECUTOR_STOPPED` while
    /// `e_stop_latched` remains true).
    pub(super) fn retire_unpublished_estop_acks(&mut self, core: &mut SupervisorInner) {
        let mut drained = false;
        while let Some(ack) = core.pending_estop_acks.pop_front() {
            if let Err(rtrb::PushError::Full(state)) = self.reclaim_state_tx.push(ack.state) {
                let _ = self.offload_reclaim_tx.push(OffloadReclaim::SafetyState(state));
            }
            drained = true;
        }
        core.estop_ack_overflow_gen = 0;
        if drained {
            core.core.hub().wake();
        }
    }

    pub(super) fn service_watchdog_park_plan(&mut self, core: &mut SupervisorInner) {
        use super::requests::motion as req;
        const MAX_DRIFT_RETRIES: u8 = 5;
        let Ok(wp) = self.watchdog_plan_rx.pop() else { return; };
        if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
            return;
        }
        if !core.watchdog_park_pending.is_some_and(|p| p.generation == wp.generation && p.attempt == wp.attempt) {
            return;
        }
        match wp.plan {
            Ok(slot) => match req::install_watchdog_park(core, wp.generation, &slot, None) {
                Ok(_) | Err(req::MotionInstallError::ContinuationMismatch) => {}
                Err(req::MotionInstallError::StartDrifted) => {
                    if let Some(p) = core.watchdog_park_pending.as_mut().filter(|p| p.generation == wp.generation) {
                        if p.attempt.saturating_add(1) < MAX_DRIFT_RETRIES {
                            p.attempt = p.attempt.saturating_add(1);
                            return;
                        }
                    }
                    req::fail_watchdog_park_plan(
                        core,
                        wp.generation,
                        crate::safety::BoundedText::new("watchdog park drifted repeatedly"),
                    );
                }
                Err(e) => {
                    req::fail_watchdog_park_plan(core, wp.generation, crate::safety::BoundedText::new(e.code()));
                }
            },
            Err(reason) => req::fail_watchdog_park_plan(core, wp.generation, reason),
        }
    }

    fn can_wait_for_shutdown_proof(&self, core: &SupervisorInner, phase: ShutdownPhase) -> bool {
        core.eligible_for_readonly_disarm_proof()
            && !core.urgent_stop_unapplied()
            && match phase {
                ShutdownPhase::Admission => !core.shutdown_ready() && !core.shutdown_refused_unknown,
                ShutdownPhase::RestAdmission => false,
                ShutdownPhase::Commit { token } => {
                    self.shutdown_committed && core.shutdown_ready() && self.lifecycle.commit_pending(token)
                }
            }
    }

    pub(super) fn deferred_shutdown_can_read(&self, core: &SupervisorInner) -> bool {
        self.deferred_shutdown.as_ref().is_some_and(|deferred| {
            deferred.stop == ShutdownStopStamp::capture(core)
                && match deferred.phase {
                    ShutdownPhase::RestAdmission => core.scheduled_shutdown_pending(),
                    _ => self.can_wait_for_shutdown_proof(core, deferred.phase),
                }
        })
    }

    /// Commit in the release that acquired the final read-only proof. A
    /// deferred admission still resolves through its normal maintenance path.
    pub(super) fn complete_deferred_commit_in_tail(
        &mut self,
        core: &mut SupervisorInner,
        engine: &super::ops::ReleaseEngine,
        now: Instant,
    ) {
        let Some(deferred) = &self.deferred_shutdown else { return; };
        if !matches!(deferred.phase, ShutdownPhase::Commit { .. })
            || now >= deferred.deadline
            || !self.deferred_shutdown_can_read(core)
            || self.control_stop.load(Ordering::Acquire)
            || engine.has_pending_urgent(core)
            || core.sessions.is_safe_hold_requested()
            || core.internal_fault_lane.is_fenced()
            || !core.cached_disarm_proof_holds()
        {
            return;
        }
        let deferred = self.deferred_shutdown.take().unwrap();
        self.resolve_shutdown(core, deferred.req_id, deferred.deadline, deferred.phase, now, Some(&deferred.stop));
        self.flush_pending_maint_reply(core);
    }

    fn resolve_shutdown(
        &mut self,
        core: &mut SupervisorInner,
        id: u64,
        deadline: Instant,
        phase: ShutdownPhase,
        now: Instant,
        deferred_stop: Option<&ShutdownStopStamp>,
    ) {
        let probe_deadline = shutdown_probe_deadline(
            deadline,
            match phase {
                ShutdownPhase::Admission | ShutdownPhase::RestAdmission => now,
                ShutdownPhase::Commit { .. } => Instant::now(),
            },
        );
        let result = match phase {
            ShutdownPhase::RestAdmission => {
                self.shutdown_committed = now < deadline
                    && core.shutdown_ready()
                    && core.cached_disarm_proof_holds();
                MaintenanceResult::ShutdownRequested(self.shutdown_committed)
            }
            ShutdownPhase::Admission => {
                let confirmed = (core.supports_scheduled_feetech()
                    && core.request_shutdown_from_cached_proof())
                    || core.request_shutdown_until(probe_deadline);
                self.shutdown_committed = confirmed;
                MaintenanceResult::ShutdownRequested(confirmed)
            }
            ShutdownPhase::Commit { token } => {
                let valid = self.lifecycle.arbitrate_commit_shutdown(token, || {
                    self.shutdown_committed && match deferred_stop {
                        Some(stop) => {
                            let live_now = self.hooks.clock.as_ref().map_or_else(Instant::now, |clock| clock.now());
                            live_now < deadline
                                && *stop == ShutdownStopStamp::capture(core)
                                && !self.control_stop.load(Ordering::Acquire)
                                && !core.urgent_stop_unapplied()
                                && !core.sessions.is_safe_hold_requested()
                                && !core.internal_fault_lane.is_fenced()
                                && core.commit_shutdown_from_cached_proof()
                        }
                        None => core.commit_shutdown_until(probe_deadline),
                    }
                });
                if valid {
                    core.revoke_sessions_on_stop("shutdown");
                    self.control_stop.store(true, Ordering::Release);
                } else if self.lifecycle.commit_token_is_current(token) && !self.lifecycle.commit_accepted() {
                    self.shutdown_committed = false;
                }
                MaintenanceResult::ShutdownCommitted(valid)
            }
        };
        let mut reply = MaintReply::without_payload(id, result);
        reply.returned_driver_config_error = core.retired_driver_config_error.take();
        self.pending_maint_reply = Some(reply);
    }

    #[allow(clippy::too_many_arguments)]
    fn service_shutdown(
        &mut self,
        core: &mut SupervisorInner,
        id: u64,
        deadline: Instant,
        phase: ShutdownPhase,
        ctx: &super::ops::CommitCtx,
        budget: &super::budget::ReleaseBudget,
        period: Duration,
    ) {
        let now = self.hooks.clock.as_ref().map_or_else(Instant::now, |clock| clock.now());
        if now >= deadline {
            self.pending_maint_reply = Some(MaintReply::without_payload(id, MaintenanceResult::TimedOut));
            return;
        }
        if let ShutdownPhase::Commit { .. } = phase {
            if let Some(hook) = self.hooks.on_commit_shutdown.as_ref() {
                hook();
            }
        }
        if matches!(phase, ShutdownPhase::Admission)
            && budget.schedule.is_some()
            && core.supports_scheduled_feetech()
            && core.is_torqued
        {
            core.estop_state.latch();
            core.apply_estop_latch_if_needed();
            core.shutdown_refused_unknown = false;
            let stop = ShutdownStopStamp::capture(core);
            let clock = self.hooks.clock.as_ref();
            let phase = ShutdownPhase::RestAdmission;
            // Leave a release to publish admission and keep the final shutdown budget.
            let cutoff = deadline.checked_sub(phase.reserve() + period).unwrap_or(now);
            if core.begin_scheduled_shutdown(cutoff, &mut || clock.map_or_else(Instant::now, |c| c.now())) {
                self.deferred_shutdown = Some(DeferredShutdown { req_id: id, deadline, phase, stop });
            } else {
                self.shutdown_committed = false;
                self.pending_maint_reply = Some(MaintReply::without_payload(id, MaintenanceResult::ShutdownRequested(false)));
            }
            return;
        }
        // Scheduled Feetech refreshes torque evidence in the existing idle slots.
        if budget.schedule.is_some()
            && core.supports_scheduled_feetech()
            && deadline.saturating_duration_since(ctx.now) > phase.reserve() + period
        {
            let mut stop = ShutdownStopStamp::capture(core);
            if self.can_wait_for_shutdown_proof(core, phase) && !core.cached_disarm_proof_holds() {
                if matches!(phase, ShutdownPhase::Admission) {
                    // Fence Step 3 before it can consume a queued enable and reconcile
                    // the latch now so Step 5 cannot mistake it for a new stop edge.
                    core.estop_state.latch();
                    core.apply_estop_latch_if_needed();
                    // Only update the fields changed by this owner-side latch.
                    stop.estop.1 = true;
                    stop.fault_latches = core.safety.latch_count();
                }
                self.deferred_shutdown = Some(DeferredShutdown { req_id: id, deadline, phase, stop });
                return;
            }
        }
        self.resolve_shutdown(core, id, deadline, phase, ctx.now, None);
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn service_one_maintenance(
        &mut self,
        core: &mut SupervisorInner,
        ctx: &super::ops::CommitCtx,
        release_budget: &mut super::budget::ReleaseBudget,
        step_num: u64,
        release_flags: &mut u32,
        maint_req_id: &mut u64,
        period: Duration,
    ) {
        if self.pending_maint_reply.is_some() || self.maint_rep_tx.is_full() {
            return;
        }
        if let Some(deferred) = &self.deferred_shutdown {
            if matches!(deferred.phase, ShutdownPhase::RestAdmission) {
                let now = self.hooks.clock.as_ref().map_or_else(Instant::now, |clock| clock.now());
                let interrupted = deferred.stop != ShutdownStopStamp::capture(core)
                    || core.urgent_stop_unapplied()
                    || core.sessions.is_safe_hold_requested()
                    || core.internal_fault_lane.is_fenced()
                    || self.control_stop.load(Ordering::Acquire)
                    || now >= deferred.deadline;
                let pending = core.scheduled_shutdown_pending();
                let work_expired = pending
                    && deferred.deadline.saturating_duration_since(now) <= deferred.phase.reserve() + period;
                if interrupted || !pending || work_expired {
                    {
                        use crate::driver::bus_servo::feetech::shutdown_diag as diag;
                        let code = if interrupted && now >= deferred.deadline {
                            4
                        } else if interrupted {
                            1
                        } else if work_expired {
                            2
                        } else {
                            3
                        };
                        diag::set(diag::EXEC_END, code);
                        diag::set(diag::EXEC_END_US, diag::micros(Some(now), deferred.deadline));
                    }
                    let deferred = self.deferred_shutdown.take().unwrap();
                    *maint_req_id = deferred.req_id;
                    core.cancel_scheduled_shutdown();
                    if interrupted || work_expired {
                        self.shutdown_committed = false;
                        self.pending_maint_reply = Some(MaintReply::without_payload(
                            deferred.req_id, MaintenanceResult::ShutdownRequested(false),
                        ));
                    } else {
                        self.resolve_shutdown(core, deferred.req_id, deferred.deadline, deferred.phase, now, None);
                    }
                }
                return;
            }
            if !self.can_wait_for_shutdown_proof(core, deferred.phase)
                || deferred.stop != ShutdownStopStamp::capture(core)
                || deferred.deadline.saturating_duration_since(ctx.now) <= deferred.phase.reserve() + period
                || core.cached_disarm_proof_holds()
            {
                let deferred = self.deferred_shutdown.take().unwrap();
                *maint_req_id = deferred.req_id;
                let deferred_stop = matches!(deferred.phase, ShutdownPhase::Commit { .. }).then_some(&deferred.stop);
                self.resolve_shutdown(core, deferred.req_id, deferred.deadline, deferred.phase, ctx.now, deferred_stop);
            }
            return;
        }
        let Ok(req) = self.maint_req_rx.pop() else { return; };
        *maint_req_id = req.id;
        let mut returned_offsets = None;
        let mut returned_probe: Option<Box<dyn std::any::Any + Send>> = None;
        let mut returned_pending = None;
        let mut returned_samples = None;
        let mut returned_baseline = None;
        let result = match req.op {
            MaintenanceOp::RequestShutdown { deadline } => {
                self.service_shutdown(core, req.id, deadline, ShutdownPhase::Admission, ctx, release_budget, period);
                return;
            }
            MaintenanceOp::CommitShutdown { token } => {
                let deadline = req.caller_deadline.or_else(|| self.lifecycle.commit_deadline())
                    .unwrap_or_else(|| Instant::now() + crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW);
                self.service_shutdown(core, req.id, deadline, ShutdownPhase::Commit { token }, ctx, release_budget, period);
                return;
            }
            MaintenanceOp::ShutdownReady => MaintenanceResult::ShutdownReady(core.shutdown_ready()),
            MaintenanceOp::PlanningSnapshot => {
                let storage = req.planning_storage.expect("reserved planning snapshot storage");
                MaintenanceResult::PlanningSnapshot(core.planning_snapshot_in(ctx, storage))
            }
            MaintenanceOp::Observation => MaintenanceResult::Observation(Box::new(core.current_observation())),
            MaintenanceOp::ClearFault { expected_epoch } => {
                self.shutdown_committed = false;
                let clock_hook = self.hooks.clock.clone();
                let mut live_now = || clock_hook.as_ref().map_or_else(Instant::now, |c| c.now());
                let res = core.clear_fault_executor_bounded_for_release_with_budget(
                    ctx.now,
                    release_budget,
                    expected_epoch,
                    &mut live_now,
                );
                if res.is_ok() {
                    *release_flags |= RELEASE_FLAG_CLEAR_OK;
                } else {
                    *release_flags |= RELEASE_FLAG_CLEAR_REFUSED;
                }
                self.stats.last_clear_release_seq.store(step_num, Ordering::Release);
                MaintenanceResult::FaultCleared(res)
            }
            MaintenanceOp::LeaseClearFault {
                connection,
                lease_generation,
                supplied_epoch,
                request_id_valid,
                body_error,
                mit_recovery,
                mit_recovery_started_at,
                auth_policy,
                operator,
            } => {
                let clock_hook = self.hooks.clock.clone();
                let mut live_now = || clock_hook.as_ref().map_or_else(Instant::now, |c| c.now());
                let out = super::requests::lease::install_lease_clear_fault_rt_with_budget(
                    core,
                    connection,
                    lease_generation,
                    supplied_epoch,
                    request_id_valid,
                    body_error,
                    mit_recovery,
                    mit_recovery_started_at,
                    auth_policy,
                    operator,
                    ctx.now,
                    release_budget,
                    &mut live_now,
                );
                if matches!(out, super::requests::lease::LeaseClearFaultOutcome::Cleared { .. }) {
                    self.shutdown_committed = false;
                    *release_flags |= RELEASE_FLAG_CLEAR_OK;
                } else {
                    *release_flags |= RELEASE_FLAG_CLEAR_REFUSED;
                }
                self.stats.last_clear_release_seq.store(step_num, Ordering::Release);
                MaintenanceResult::LeaseFaultCleared(out)
            }
            MaintenanceOp::LeaseTorquePreflight {
                connection,
                lease_generation,
                supplied_epoch,
                request_id_valid,
                body_error,
                auth_policy,
                operator,
            } => {
                let res = super::requests::lease::check_torque_owner_preflight(
                    core,
                    connection,
                    lease_generation,
                    supplied_epoch,
                    request_id_valid,
                    body_error,
                    auth_policy,
                    operator,
                    ctx.now,
                );
                MaintenanceResult::LeaseTorquePreflight(res)
            }
            MaintenanceOp::SetJointZeroOffsets { offsets } => {
                returned_offsets = Some(offsets);
                MaintenanceResult::JointZeroOffsetsSet(Err(
                    "EXECUTOR_UNSUPPORTED: set_joint_zero_offsets is unavailable on the RT executor in this armd version. Check the API documentation for supported operations.",
                ))
            }
            MaintenanceOp::SetMotorZero { .. } => MaintenanceResult::MotorZeroSet(Err(
                "EXECUTOR_UNSUPPORTED: set_motor_zero is unavailable on the RT executor in this armd version. Check the API documentation for supported operations.",
            )),
            MaintenanceOp::TakeBaselinePending { fresh_pending, fresh_samples, .. }
                if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) =>
            {
                returned_pending = Some(fresh_pending);
                returned_samples = Some(fresh_samples);
                MaintenanceResult::BaselineTaken(BaselineTakeReply {
                    moves: Vec::new(),
                    current: None,
                    policy: None,
                    generation: core.gripper_baseline_generation,
                    dirty: false,
                })
            }
            MaintenanceOp::TakeBaselinePending { fresh_pending, mut fresh_samples } => {
                let moves = if core.gripper_baseline_pending.is_empty() {
                    returned_pending = Some(fresh_pending);
                    Vec::new()
                } else {
                    std::mem::replace(&mut core.gripper_baseline_pending, fresh_pending)
                };
                // Replenish preallocated `MoveSamples` spares without RT allocation or deallocation.
                core.refill_move_samples_spares(&mut fresh_samples);
                returned_samples = Some(fresh_samples);
                let tool = &core.config.active_tool;
                let stroke = core
                    .config
                    .gripper_policy
                    .as_ref()
                    .map(|p| (p.closed_rad.min(p.open_rad), p.closed_rad.max(p.open_rad)));
                let current = core
                    .gripper_baseline
                    .as_ref()
                    .filter(|b| {
                        b.belongs_to(&tool.id, &tool.config_digest, core.follower.as_deref())
                            && stroke.is_some_and(|(lo, hi)| {
                                (b.lo_rad - lo).abs() < 1e-3 && (b.hi_rad - hi).abs() < 1e-3
                            })
                    })
                    .map(crate::gripper_baseline::FreeTorqueBaseline::data_snapshot);
                let dirty = core.gripper_baseline_dirty;
                let policy = core.config.gripper_policy.as_ref().map(|p| {
                    (
                        p.closed_rad,
                        p.open_rad,
                        crate::gripper_calib::initial_max_nm(core),
                        crate::gripper_calib::calibration_initial_max_nm(core),
                    )
                });
                MaintenanceResult::BaselineTaken(BaselineTakeReply {
                    moves,
                    current,
                    policy,
                    generation: core.gripper_baseline_generation,
                    dirty,
                })
            }
            MaintenanceOp::StoreBaseline { baseline, expected_generation } => {
                if core.gripper_baseline_generation == expected_generation
                    && !crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane)
                {
                    returned_baseline = core.gripper_baseline.replace(baseline);
                    core.gripper_baseline_generation += 1;
                    core.gripper_baseline_dirty = true;
                    MaintenanceResult::BaselineStored(true)
                } else {
                    returned_baseline = Some(baseline);
                    MaintenanceResult::BaselineStored(false)
                }
            }
            MaintenanceOp::MarkBaselineDirty => {
                if !crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
                    core.gripper_baseline_dirty = true;
                }
                MaintenanceResult::BaselineDirtyMarked
            }
            MaintenanceOp::AcknowledgeBaselineWrite { generation } => {
                let current = core.gripper_baseline_generation == generation
                    && !crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane);
                if current {
                    core.gripper_baseline_dirty = false;
                }
                MaintenanceResult::BaselineWriteAcknowledged(current)
            }
            MaintenanceOp::BaselineGeneration => MaintenanceResult::BaselineGeneration(core.gripper_baseline_generation),
            MaintenanceOp::TakeCalibrationStroke { action, child_seq, mut fresh_samples } => {
                let stroke = if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
                    Err("SAFE_HOLD")
                } else {
                    Ok(core.take_executor_calibration_stroke(action, child_seq))
                };
                if matches!(stroke, Ok(Some(_))) {
                    core.refill_move_samples_spares(&mut fresh_samples);
                }
                returned_samples = Some(fresh_samples);
                MaintenanceResult::CalibrationStrokeTaken(stroke)
            }
            MaintenanceOp::StageCalibrationBaseline { action, candidate } => {
                let result = if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
                    returned_probe = Some(candidate);
                    Err("SAFE_HOLD")
                } else if let Some(candidate) = core.stage_executor_calibration(action, candidate) {
                    returned_probe = Some(candidate);
                    Err("CALIBRATION_INCOMPLETE")
                } else {
                    Ok(())
                };
                MaintenanceResult::CalibrationBaselineStaged(result)
            }
            MaintenanceOp::Config(mut ex) => {
                super::requests::config::handle_config_exchange(core, ctx, &mut ex);
                MaintenanceResult::Config(ex)
            }
            MaintenanceOp::RecorderStart {
                op_id,
                max_frames,
                bound_action_id,
            } => MaintenanceResult::RecorderStarted(core.admit_rt_recorder_session(
                op_id,
                max_frames,
                bound_action_id,
                ctx.now,
            )),
            MaintenanceOp::RecorderStop {
                op_id,
                session_id,
                save,
                reason,
                require_alive_action_id,
            } => MaintenanceResult::RecorderStopped(core.stop_rt_recorder_session(
                op_id,
                session_id,
                save,
                reason,
                require_alive_action_id,
                ctx.now,
            )),
            MaintenanceOp::ProbeOwnedPayload { payload } => {
                returned_probe = Some(payload);
                MaintenanceResult::ProbeReturned
            }
        };
        let lease = core.active_lease_gen_at(ctx.now);
        let _ = core.jog_gen_now_with_lease(lease);
        #[cfg(any(test, feature = "testing"))]
        core.assert_jog_key_synced_with_lease(lease);
        #[cfg(test)]
        core.assert_active_kin_hash();
        let returned_driver_config_error = core.retired_driver_config_error.take();
        self.pending_maint_reply = Some(MaintReply {
            id: req.id,
            result,
            returned_offsets,
            returned_probe,
            returned_driver_config_error,
            returned_pending,
            returned_samples,
            returned_baseline,
            returned_planning: None,
        });
    }

    pub(super) fn flush_pending_maint_reply(&mut self, core: &SupervisorInner) {
        if let Some(reply) = self.pending_maint_reply.take() {
            match self.maint_rep_tx.push(reply) {
                Ok(()) => core.core.hub().wake(),
                Err(rtrb::PushError::Full(reply)) => {
                    self.pending_maint_reply = Some(reply);
                }
            }
        }
    }

    pub(super) fn push_maint_reply_or_offload(&mut self, reply: MaintReply) {
        if let Err(rtrb::PushError::Full(reply)) = self.maint_rep_tx.push(reply) {
            push_offload_no_rt_free(&mut self.offload_reclaim_tx, OffloadReclaim::MaintReply(reply));
        }
    }

    pub(super) fn drain_maintenance_stopped(&mut self) {
        if let Some(deferred) = self.deferred_shutdown.take() {
            self.push_maint_reply_or_offload(MaintReply::without_payload(
                deferred.req_id, MaintenanceResult::Stopped,
            ));
        }
        if let Some(reply) = self.pending_maint_reply.take() {
            let mut returned_planning = reply.returned_planning;
            let (result, returned_pending) = match reply.result {
                MaintenanceResult::PlanningSnapshot(snapshot) => {
                    returned_planning = Some(snapshot);
                    (MaintenanceResult::Stopped, reply.returned_pending)
                }
                MaintenanceResult::BaselineTaken(taken) if !taken.moves.is_empty() => {
                    (MaintenanceResult::Stopped, Some(taken.moves))
                }
                MaintenanceResult::CalibrationStrokeTaken(Ok(Some(stroke))) => {
                    (MaintenanceResult::StoppedWithCalibrationStroke(stroke), reply.returned_pending)
                }
                MaintenanceResult::Config(ex) | MaintenanceResult::StoppedWithConfig(ex) => {
                    (MaintenanceResult::StoppedWithConfig(ex), reply.returned_pending)
                }
                _ => (MaintenanceResult::Stopped, reply.returned_pending),
            };
            self.push_maint_reply_or_offload(MaintReply {
                id: reply.id,
                result,
                returned_offsets: reply.returned_offsets,
                returned_probe: reply.returned_probe,
                returned_driver_config_error: reply.returned_driver_config_error,
                returned_pending,
                returned_samples: reply.returned_samples,
                returned_baseline: reply.returned_baseline,
                returned_planning,
            });
        }
        while let Ok(req) = self.maint_req_rx.pop() {
            let (result, returned_offsets, returned_probe, returned_pending, returned_samples, returned_baseline) = match req.op {
                MaintenanceOp::SetJointZeroOffsets { offsets, .. } => {
                    (MaintenanceResult::Stopped, Some(offsets), None, None, None, None)
                }
                MaintenanceOp::ProbeOwnedPayload { payload } => {
                    (MaintenanceResult::Stopped, None, Some(payload), None, None, None)
                }
                MaintenanceOp::TakeBaselinePending { fresh_pending, fresh_samples, .. } => {
                    (MaintenanceResult::Stopped, None, None, Some(fresh_pending), Some(fresh_samples), None)
                }
                MaintenanceOp::StoreBaseline { baseline, .. } => {
                    (MaintenanceResult::Stopped, None, None, None, None, Some(baseline))
                }
                MaintenanceOp::TakeCalibrationStroke { fresh_samples, .. } => {
                    (MaintenanceResult::Stopped, None, None, None, Some(fresh_samples), None)
                }
                MaintenanceOp::StageCalibrationBaseline { candidate, .. } => {
                    (MaintenanceResult::Stopped, None, Some(candidate as Box<dyn std::any::Any + Send>), None, None, None)
                }
                MaintenanceOp::Config(ex) => {
                    (MaintenanceResult::StoppedWithConfig(ex), None, None, None, None, None)
                }
                _ => (MaintenanceResult::Stopped, None, None, None, None, None),
            };
            self.push_maint_reply_or_offload(MaintReply {
                id: req.id,
                result,
                returned_offsets,
                returned_probe,
                returned_driver_config_error: None,
                returned_pending,
                returned_samples,
                returned_baseline,
                returned_planning: req.planning_storage,
            });
        }
    }
}
