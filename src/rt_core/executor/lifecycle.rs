//! Executor lifecycle control, publish gate, and shared runtime state.

use super::*;

/// Lifecycle request precedence (monotonic atomic escalation on `LifecycleControl::req_kind`):
/// `ProcessExitDisable (4) > Handback (3) > CommitShutdown (2) > OrdinaryStop (1) > None (0)`.
pub(crate) const LC_REQ_NONE: u8 = 0;
pub(crate) const LC_REQ_ORDINARY_STOP: u8 = 1;
pub(crate) const LC_REQ_COMMIT_SHUTDOWN: u8 = 2;
pub(crate) const LC_REQ_HANDBACK: u8 = 3;
pub(crate) const LC_REQ_PROCESS_EXIT: u8 = 4;

/// Authoritative owner writer state published lock-freely by `armd-control`.
pub(crate) const LC_OWNER_RUNNING: u8 = 0;
pub(crate) const LC_OWNER_SAFE_HOLD: u8 = 1;
pub(crate) const LC_OWNER_HANDED_BACK: u8 = 2;
pub(crate) const LC_OWNER_DISARMED_EXITED: u8 = 3;
pub(crate) const LC_OWNER_PROCESS_EXIT_DONE: u8 = 4;

pub(super) const COMMIT_IDLE: u8 = 0;
pub(super) const COMMIT_PENDING: u8 = 1;
pub(super) const COMMIT_ACCEPTED: u8 = 2;
pub(super) const COMMIT_REFUSED: u8 = 3;
pub(super) const COMMIT_TIMED_OUT: u8 = 4;

pub(super) const HB_IDLE: u8 = 0;
pub(super) const HB_PENDING: u8 = 1;
pub(super) const HB_HANDED_BACK: u8 = 2;
pub(super) const HB_TIMED_OUT: u8 = 3;
pub(super) const HB_SAFE_HOLD: u8 = 4;

/// Outcome of an energized handback request from RT executor back to Legacy owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum HandbackFailure {
    /// Handback stalled/timed out while energized; `armd-control` retained exclusive ownership in SAFE-HOLD.
    TimedOutSafeHold,
    /// Executor already exited without handing back (e.g. disarmed exit or process exit).
    ExecutorExited,
}

/// Single lock-free atomic lifecycle arbiter shared between callers (`RtExecutorShared`,
/// `ArmSupervisor`) and `armd-control`.
///
/// `armd-control` performs ONLY lock-free atomic loads/stores/CAS and preallocated SPSC pushes —
/// zero mutex acquisitions, zero heap allocations, and zero frees.
pub(crate) struct LifecycleControl {
    pub(super) epoch: Instant,
    pub(super) next_token: AtomicU64,
    pub(super) req_kind: AtomicU8,
    pub(super) owner_state: AtomicU8,
    pub(super) commit_token: AtomicU64,
    pub(super) commit_deadline_ns: AtomicU64,
    pub(super) commit_state: AtomicU8,
    pub(super) teardown_deadline_ns: AtomicU64,
    pub(super) handback_token: AtomicU64,
    pub(super) handback_deadline_ns: AtomicU64,
    pub(super) handback_state: AtomicU8,
    /// True ONLY when the caller prepared a live periodic legacy receiver before requesting
    /// handback; bare `handback_to_legacy()` passes `false` so `armd-control` refuses energized
    /// or unknown-state transfers atomically at the owner-side commit point (DRV-F1 B4).
    pub(super) handback_has_live_receiver: AtomicBool,
    /// Single-slot lock-free ownership handoff pointer stored BEFORE `CAS(HB_PENDING -> HB_HANDED_BACK)`
    /// so `HB_HANDED_BACK` guarantees immediate payload availability without post-deadline spins (B1).
    pub(super) handback_slot: std::sync::atomic::AtomicPtr<SupervisorInner>,
    pub(crate) safe_hold: Arc<super::safe_hold::SafeHoldControl>,
}

impl Drop for LifecycleControl {
    fn drop(&mut self) {
        let raw = self
            .handback_slot
            .swap(std::ptr::null_mut(), Ordering::AcqRel);
        if !raw.is_null() {
            // SAFETY: `raw` came from `Box::into_raw` and was never claimed.
            unsafe {
                drop(Box::from_raw(raw));
            }
        }
    }
}

impl LifecycleControl {
    pub(crate) fn new(safe_hold: Arc<super::safe_hold::SafeHoldControl>) -> Self {
        Self {
            epoch: Instant::now(),
            next_token: AtomicU64::new(1),
            req_kind: AtomicU8::new(LC_REQ_NONE),
            owner_state: AtomicU8::new(LC_OWNER_RUNNING),
            commit_token: AtomicU64::new(0),
            commit_deadline_ns: AtomicU64::new(0),
            commit_state: AtomicU8::new(COMMIT_IDLE),
            teardown_deadline_ns: AtomicU64::new(0),
            handback_token: AtomicU64::new(0),
            handback_deadline_ns: AtomicU64::new(0),
            handback_state: AtomicU8::new(HB_IDLE),
            handback_has_live_receiver: AtomicBool::new(false),
            handback_slot: std::sync::atomic::AtomicPtr::new(std::ptr::null_mut()),
            safe_hold,
        }
    }

    #[inline]
    pub(super) fn to_rel_ns(&self, t: Instant) -> u64 {
        t.saturating_duration_since(self.epoch)
            .as_nanos()
            .min(u128::from(u64::MAX)) as u64
    }

    #[inline]
    pub(super) fn now_rel_ns(&self) -> u64 {
        self.to_rel_ns(Instant::now())
    }

    /// Monotonically raises `req_kind` so a lower-precedence request (e.g. `Drop` ordinary stop)
    /// can never downgrade `Handback` or `ProcessExitDisable`.
    #[inline]
    pub(crate) fn raise_request(&self, kind: u8) -> u8 {
        self.req_kind.fetch_max(kind, Ordering::AcqRel).max(kind)
    }

    #[inline]
    pub(crate) fn current_request(&self) -> u8 {
        self.req_kind.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn set_owner_state(&self, state: u8) {
        self.owner_state.store(state, Ordering::Release);
    }

    #[inline]
    pub(crate) fn owner_state(&self) -> u8 {
        self.owner_state.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn set_teardown_deadline(&self, deadline: Instant) {
        self.teardown_deadline_ns
            .store(self.to_rel_ns(deadline).max(1), Ordering::Release);
    }

    #[inline]
    pub(crate) fn teardown_deadline(&self) -> Option<Instant> {
        let rel = self.teardown_deadline_ns.load(Ordering::Acquire);
        (rel != 0).then(|| self.epoch + Duration::from_nanos(rel))
    }

    #[inline]
    pub(crate) fn commit_deadline(&self) -> Option<Instant> {
        let rel = self.commit_deadline_ns.load(Ordering::Acquire);
        (rel != 0).then(|| self.epoch + Duration::from_nanos(rel))
    }

    /// Arms a unique token-bound `CommitShutdown` window with one absolute `deadline`.
    pub(crate) fn begin_commit_shutdown(&self, deadline: Instant) -> u64 {
        let token = self.next_token.fetch_add(1, Ordering::AcqRel);
        self.commit_deadline_ns
            .store(self.to_rel_ns(deadline), Ordering::Release);
        self.commit_token.store(token, Ordering::Release);
        self.commit_state.store(COMMIT_PENDING, Ordering::Release);
        token
    }

    pub(super) fn commit_token_is_current(&self, token: u64) -> bool {
        self.commit_token.load(Ordering::Acquire) == token
    }

    pub(super) fn commit_pending(&self, token: u64) -> bool {
        self.commit_state.load(Ordering::Acquire) == COMMIT_PENDING
            && self.commit_token_is_current(token)
            && self.current_request() == LC_REQ_NONE
    }

    /// Owner-side lock-free arbitration of a token-bound `CommitShutdown` request.
    /// Rejects stale tokens and expired deadlines BEFORE mutating `core.commit_shutdown()`.
    pub(crate) fn arbitrate_commit_shutdown(
        &self,
        token: u64,
        ready_and_commit: impl FnOnce() -> bool,
    ) -> bool {
        if !self.commit_pending(token) {
            return false;
        }
        let dl_ns = self.commit_deadline_ns.load(Ordering::Acquire);
        if self.now_rel_ns() >= dl_ns {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        if !self.commit_pending(token) {
            return false;
        }
        if !ready_and_commit() {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_REFUSED,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        // Final atomic arbitration: accept only if caller did not time out concurrently and
        // live clock has not crossed `deadline`.
        if self.now_rel_ns() >= dl_ns {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        let won = self
            .commit_state
            .compare_exchange(
                COMMIT_PENDING,
                COMMIT_ACCEPTED,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok();
        if won {
            self.raise_request(LC_REQ_COMMIT_SHUTDOWN);
        }
        won
    }

    /// Caller-side expiry check for `CommitShutdown`: transitions `Pending -> TimedOut` if the
    /// owner has not yet accepted, and returns the authoritative commit state (`COMMIT_ACCEPTED`
    /// wins even if the reply ring lagged behind).
    pub(crate) fn finish_commit_timeout_check(&self, token: u64) -> u8 {
        if self.commit_token.load(Ordering::Acquire) != token {
            return COMMIT_TIMED_OUT;
        }
        match self.commit_state.compare_exchange(
            COMMIT_PENDING,
            COMMIT_TIMED_OUT,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => COMMIT_TIMED_OUT,
            Err(actual) => actual,
        }
    }

    pub(crate) fn commit_accepted(&self) -> bool {
        self.commit_state.load(Ordering::Acquire) == COMMIT_ACCEPTED
    }

    /// Arms a token-bound handback obligation BEFORE signaling `control_stop`.
    pub(crate) fn begin_handback(&self, deadline: Instant, has_live_receiver: bool) -> u64 {
        let token = self.next_token.fetch_add(1, Ordering::AcqRel);
        self.handback_has_live_receiver
            .store(has_live_receiver, Ordering::Release);
        self.handback_deadline_ns
            .store(self.to_rel_ns(deadline), Ordering::Release);
        self.handback_token.store(token, Ordering::Release);
        self.handback_state.store(HB_PENDING, Ordering::Release);
        self.raise_request(LC_REQ_HANDBACK);
        token
    }

    #[inline]
    pub(crate) fn handback_has_live_receiver(&self) -> bool {
        self.handback_has_live_receiver.load(Ordering::Acquire)
    }

    /// Owner-side lock-free handback commit at a release boundary (0 allocs, 0 frees, 0 locks).
    /// Stores `Box::into_raw(core)` into `handback_slot` BEFORE publishing `HB_HANDED_BACK` so
    /// the receiver is guaranteed to claim the payload immediately on `HB_HANDED_BACK` (B1).
    /// Rejects handback if `ProcessExit` was raised (B3) or deadline expired; on rejection,
    /// atomically reclaims `core` without losing or dropping ownership.
    pub(crate) fn try_commit_handback(
        &self,
        core: Box<SupervisorInner>,
    ) -> Result<(), Box<SupervisorInner>> {
        if self.current_request() >= LC_REQ_PROCESS_EXIT {
            let _ = self.handback_state.compare_exchange(
                HB_PENDING,
                HB_SAFE_HOLD,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return Err(core);
        }
        let dl_ns = self.handback_deadline_ns.load(Ordering::Acquire);
        if self.handback_state.load(Ordering::Acquire) != HB_PENDING || self.now_rel_ns() >= dl_ns {
            let _ = self.handback_state.compare_exchange(
                HB_PENDING,
                HB_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return Err(core);
        }
        // Publish raw pointer BEFORE CAS(Pending -> HandedBack). Only `armd-control` writes to
        // `handback_slot` and the caller reads it ONLY after observing `HB_HANDED_BACK`.
        let raw = Box::into_raw(core);
        let prev = self.handback_slot.swap(raw, Ordering::Release);
        debug_assert!(prev.is_null(), "handback_slot must be empty before commit");
        if self
            .handback_state
            .compare_exchange(
                HB_PENDING,
                HB_HANDED_BACK,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
        {
            self.set_owner_state(LC_OWNER_HANDED_BACK);
            Ok(())
        } else {
            let reclaimed = self
                .handback_slot
                .swap(std::ptr::null_mut(), Ordering::AcqRel);
            // SAFETY: CAS failed so receiver never claims `handback_slot`.
            Err(unsafe { Box::from_raw(reclaimed) })
        }
    }

    /// Marks handback explicitly aborted into SAFE-HOLD on `armd-control` (e.g. unverified hold or
    /// prep panic) so the caller stops waiting immediately without waiting for `deadline` (B2/B6).
    pub(crate) fn abort_handback_to_safe_hold(&self) {
        let _ = self.handback_state.compare_exchange(
            HB_PENDING,
            HB_SAFE_HOLD,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }

    /// Claims the handed-back `Box<SupervisorInner>` immediately after `HB_HANDED_BACK` (B1).
    pub(crate) fn take_handed_back_core(&self) -> Option<Box<SupervisorInner>> {
        let raw = self
            .handback_slot
            .swap(std::ptr::null_mut(), Ordering::AcqRel);
        if raw.is_null() {
            None
        } else {
            // SAFETY: `raw` was stored by `try_commit_handback` before `HB_HANDED_BACK`.
            Some(unsafe { Box::from_raw(raw) })
        }
    }

    /// Caller-side expiry arbitration for handback: returns `HB_HANDED_BACK` if owner already
    /// committed the transfer, or `HB_TIMED_OUT` / `HB_SAFE_HOLD` otherwise.
    pub(crate) fn finish_handback_timeout_check(&self, token: u64) -> u8 {
        if self.handback_token.load(Ordering::Acquire) != token {
            return HB_TIMED_OUT;
        }
        match self.handback_state.compare_exchange(
            HB_PENDING,
            HB_TIMED_OUT,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => HB_TIMED_OUT,
            Err(actual) => actual,
        }
    }

    pub(crate) fn handback_state(&self) -> u8 {
        self.handback_state.load(Ordering::Acquire)
    }
}


/// Explicit RT thread join-lifetime state (distinguishes running vs joined vs detached so a
/// detached control thread is NEVER mistaken for a completed join on subsequent teardown).
pub(super) const RT_STATE_RUNNING: u8 = 0;
pub(super) const RT_STATE_JOINED: u8 = 1;
pub(super) const RT_STATE_DETACHED: u8 = 2;

pub(super) struct SerialDrainGuard<'a> {
    pub(super) dispatcher: &'a BrokerDispatcher,
    pub(super) released: bool,
}

impl SerialDrainGuard<'_> {
    pub(super) fn finish(mut self) {
        // Keep `self.released == false` until `run_deferred_and_release_gate()` completes so a
        // panic inside a deferred-shutdown callback still triggers unwind recovery in `Drop`.
        self.dispatcher.run_deferred_and_release_gate();
        self.released = true;
    }
}

impl Drop for SerialDrainGuard<'_> {
    fn drop(&mut self) {
        if !self.released {
            // Unwinding after a callback panic (possibly inside deferred normal shutdown):
            // finish any remaining deferred retirement strictly WITHOUT invoking callbacks,
            // then guarantee the gate is released so no future drainer or teardown can wedge.
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                while let Some((rt_joined, _)) =
                    self.dispatcher.drain_gate.try_release_or_take_deferred()
                {
                    self.dispatcher.finalize_stopped_under_gate(rt_joined, false);
                }
            }));
            if self.dispatcher.drain_gate.is_owned_by_current_thread() {
                self.dispatcher.drain_gate.release_on_unwind();
            }
        }
    }
}

/// Synchronized completion state for `armd-control`:
/// - `dropping` becomes `true` under the mutex only after the final `teardown_disable.requested`
///   checkpoint immediately before `drop(core)`.
/// - `exited` becomes `true` strictly AFTER `drop(core)` completes on `armd-control`.
#[derive(Clone, Copy, Default)]
pub(super) struct ControlExitState;

/// Default off-RT timeout for handback to wait on [`PublishGate`] when an official gripper
/// calibration rename + dir-fsync is already in flight on `armd-persist`.
///
/// If the filesystem is stuck beyond this bound, handback logs an error, proceeds with ownership
/// transfer, and starts Legacy with `ConfigDomain::GripperCalibration` marked unconfirmed
/// (`HoldState::Reconciling` + `durability_confirmed = Some(false)`).
pub(super) const DEFAULT_HANDBACK_PUBLISH_GATE_TIMEOUT: Duration = Duration::from_millis(500);

/// Small off-RT publish gate serializing `armd-persist`'s `check stop -> rename -> dir fsync`
/// critical section against handback ownership transfer (never acquired on `armd-control`).
pub(super) struct PublishGate {
    pub(super) in_flight: Mutex<bool>,
    pub(super) cv: Condvar,
}

pub(super) struct PublishGateGuard<'a> {
    pub(super) gate: &'a PublishGate,
}

impl Drop for PublishGateGuard<'_> {
    fn drop(&mut self) {
        let mut in_flight = self.gate.in_flight.lock().unwrap_or_else(|e| e.into_inner());
        *in_flight = false;
        self.gate.cv.notify_all();
    }
}

impl PublishGate {
    pub(super) fn new() -> Self {
        Self {
            in_flight: Mutex::new(false),
            cv: Condvar::new(),
        }
    }

    pub(super) fn enter(&self) -> PublishGateGuard<'_> {
        let mut in_flight = self.in_flight.lock().unwrap_or_else(|e| e.into_inner());
        while *in_flight {
            in_flight = self.cv.wait(in_flight).unwrap_or_else(|e| e.into_inner());
        }
        *in_flight = true;
        PublishGateGuard { gate: self }
    }

    pub(super) fn try_acquire_until(&self, deadline: Instant) -> Option<PublishGateGuard<'_>> {
        let mut in_flight = self.in_flight.lock().unwrap_or_else(|e| e.into_inner());
        while *in_flight {
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                return None;
            }
            let (guard, wait_res) = self
                .cv
                .wait_timeout(in_flight, rem)
                .unwrap_or_else(|e| e.into_inner());
            in_flight = guard;
            if wait_res.timed_out() && *in_flight {
                return None;
            }
        }
        *in_flight = true;
        Some(PublishGateGuard { gate: self })
    }
}

pub(super) struct RtExecutorShared {
    pub(super) boot: BootId,
    pub(super) broker: Arc<Mutex<Broker<PlanSlot>>>,
    pub(super) reply_router: Arc<Mutex<ActionReplyRouter>>,
    pub(super) target_writer: TargetWriterHandle,
    pub(super) servo_dispatcher: Arc<ServoTargetDispatcher>,
    pub(super) stop_requests: StopRequests,
    pub(super) estop_state: Arc<crate::rt_core::urgent::EstopState>,
    pub(super) stats: Arc<ExecutorStats>,
    pub(super) maint_client: Arc<MaintClient>,
    pub(super) urgent_stop_client: Arc<UrgentStopClient>,
    pub(super) conn_lifecycle_client: Arc<super::requests::lease::ConnLifecycleClient>,
    pub(super) broker_dispatcher: Arc<BrokerDispatcher>,
    pub(super) hub: Arc<StateHub>,
    pub(super) tick_stats: Arc<crate::diagnostics::tick::LockFreeTickStats>,
    pub(super) sinks: Arc<OffThreadSinks>,
    pub(super) executor_thread_id: ThreadId,
    pub(super) control_stop: Arc<AtomicBool>,
    pub(super) persist_stop: Arc<AtomicBool>,
    pub(super) publish_gate: Arc<PublishGate>,
    pub(super) handback_publish_gate_timeout: Duration,
    pub(super) exited: Arc<AtomicBool>,
    pub(super) control_rt_state: std::sync::atomic::AtomicU8,
    pub(super) _control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    #[cfg(any(test, feature = "testing"))]
    pub(super) persist_worker_exited: Arc<AtomicBool>,
    pub(super) persist_exited_cv: Arc<(Mutex<bool>, Condvar)>,
    pub(super) shutdown_confirmed: Arc<AtomicBool>,
    pub(super) teardown_disable: Arc<TeardownDisable>,
    pub(super) teardown_disable_timeout: Duration,
    pub(super) lifecycle: Arc<LifecycleControl>,
    pub(super) internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    pub(super) persist_thread: Mutex<Option<JoinHandle<()>>>,
    pub(super) control_thread: Mutex<Option<JoinHandle<()>>>,
    pub(super) control_thread_handle: Thread,
    pub(super) monitor_thread: Mutex<Option<JoinHandle<()>>>,
    pub(super) persist_park_thread: Thread,
    pub(super) clock: Option<Arc<dyn ExecutorClock>>,
    pub(super) baseline_identity: BaselineIdentity,
    pub(super) zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
}

/// Wakes a worker thread if possible, waits up to `deadline` for `jh.is_finished()` to become
/// true, joins ONLY if finished within `deadline`, and detaches (`drop(jh)`) on expiry so
/// worker teardown never overshoots the shared absolute deadline (R5 Major 4 / M3).
pub(super) fn join_or_detach_until(jh: JoinHandle<()>, deadline: Instant, label: &'static str) -> bool {
    jh.thread().unpark();
    while !jh.is_finished() {
        let rem = deadline.saturating_duration_since(Instant::now());
        if rem.is_zero() {
            tracing::warn!(
                "Teardown: detaching unfinished `{label}` thread at shared deadline expiry"
            );
            drop(jh);
            return false;
        }
        thread::sleep(rem.min(Duration::from_millis(1)));
    }
    let _ = jh.join();
    true
}

impl RtExecutorShared {
    /// Unified single-deadline teardown across ordinary stop, `Drop`, committed shutdown,
    /// handback cleanup, and deliberate `ProcessExit` emergency disable.
    ///
    /// Governing DRV-F1 invariants:
    /// 1. The lifecycle obligation (`req_kind`) is recorded BEFORE signaling `control_stop`.
    /// 2. ONE absolute `deadline` governs control, monitor, and persistence waits (no fixed
    ///    `+25ms`/`+50ms` extensions, no unbounded monitor join).
    /// 3. Ordinary stop / `Drop` NEVER forces `DisableProtective` away from rest: if the owner
    ///    is energized or its enable state is unknown, `armd-control` transitions into SAFE-HOLD
    ///    (`LC_OWNER_SAFE_HOLD`) and the caller detaches without destroying the driver or
    ///    granting another writer.
    pub(super) fn teardown_and_join_until(&self, deadline: Instant, req_kind: u8) {
        // 1. Record the lifecycle obligation BEFORE signaling `control_stop` (fixes R5 Blocker 1).
        self.lifecycle.set_teardown_deadline(deadline);
        self.lifecycle.raise_request(req_kind);
        if req_kind == LC_REQ_PROCESS_EXIT {
            self.teardown_disable.requested.store(true, Ordering::Release);
            self.lifecycle.safe_hold.request_process_exit_disable(deadline);
            self.control_thread_handle.unpark();
        }

        // Non-blockingly ask persistence to wind down, but never wait for it before stopping
        // `armd-control`.
        self.persist_stop.store(true, Ordering::Release);
        self.persist_park_thread.unpark();
        self.maint_client.close();
        self.urgent_stop_client.close();
        self.conn_lifecycle_client.close();
        self.stats.signal_stop(&self.control_stop);
        if let Some(clock) = self.clock.as_ref() {
            clock.wake();
        }

        // 2. Wait for `armd-control` within the ONE shared `deadline`:
        //    - If `ProcessExit`, wait for disable outcome and exit up to `deadline`.
        //    - Otherwise, stop waiting as soon as `armd-control` either exits cleanly OR
        //      acknowledges entering `LC_OWNER_SAFE_HOLD` (energized/unknown driver kept alive).
        let is_process_exit = req_kind == LC_REQ_PROCESS_EXIT;
        if is_process_exit {
            let rem = deadline.saturating_duration_since(Instant::now());
            if !rem.is_zero() {
                let _ = self.teardown_disable.wait_outcome_or_disarmed_exit(
                    rem,
                    &self.lifecycle,
                    &self.exited,
                );
            }
        }
        let mut entered_safe_hold = false;
        let mut retained_after_process_exit = false;
        let mut finished = false;
        while !finished {
            let owner_st = self.lifecycle.owner_state();
            if !is_process_exit && owner_st == LC_OWNER_SAFE_HOLD {
                entered_safe_hold = true;
                break;
            }
            if self.exited.load(Ordering::Acquire) {
                finished = true;
                break;
            }
            if is_process_exit && owner_st == LC_OWNER_PROCESS_EXIT_DONE {
                retained_after_process_exit = true;
                break;
            }
            if is_process_exit && self.teardown_disable.timed_out.load(Ordering::Acquire) {
                break;
            }
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                break;
            }
            thread::sleep(rem.min(Duration::from_millis(1)));
        }

        if let Some(jh) = self.control_thread.lock().unwrap_or_else(|e| e.into_inner()).take() {
            if finished && !entered_safe_hold && !retained_after_process_exit {
                let joined = join_or_detach_until(jh, deadline, "armd-control");
                self.control_rt_state.store(
                    if joined {
                        RT_STATE_JOINED
                    } else {
                        RT_STATE_DETACHED
                    },
                    Ordering::Release,
                );
            } else if entered_safe_hold || retained_after_process_exit {
                // `armd-control` retained exclusive ownership of an energized/unconfirmed driver in
                // SAFE-HOLD: detach the handle without destroying the driver, issuing unauthorized
                // torque-off, or falsely marking `exited` while SAFE-HOLD is live (DRV-F1 B5).
                self.control_rt_state.store(RT_STATE_DETACHED, Ordering::Release);
                tracing::warn!(
                    "Teardown: detaching `armd-control` in SAFE-HOLD (energized/unconfirmed driver remains exclusively held)"
                );
                drop(jh);
            } else {
                // Stalled release at deadline expiry: fence commands/E-stop, NEVER force
                // `DisableProtective` on ordinary teardown (only ProcessExit requests disable).
                if !self.shutdown_confirmed.load(Ordering::Acquire)
                    && !self.lifecycle.commit_accepted()
                {
                    self.estop_state.request_and_latch();
                    self.internal_fault_lane.latch_control_safe_hold_fence();
                }
                self.control_rt_state.store(RT_STATE_DETACHED, Ordering::Release);
                self.exited.store(true, Ordering::Release);
                tracing::error!(
                    "Teardown: detaching stalled RT executor thread (`armd-control`) at shared deadline expiry"
                );
                drop(jh);
            }
        }
        let rt_joined = self.control_rt_state.load(Ordering::Acquire) == RT_STATE_JOINED;
        self.lifecycle.safe_hold.log_disarm_probe_failure_once();

        // 3. Monitor thread: wake first, join ONLY if `is_finished()` within the SAME `deadline`.
        if let Some(jh) = self.monitor_thread.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = join_or_detach_until(jh, deadline, "armd-rt-monitor");
        }

        // 4. Persistence thread: wake first, join ONLY if `is_finished()` within the SAME `deadline`.
        if let Some(jh) = self.persist_thread.lock().unwrap_or_else(|e| e.into_inner()).take() {
            stop_and_join_persist_bounded(
                &self.persist_stop,
                &self.persist_park_thread,
                &self.persist_exited_cv,
                jh,
                deadline,
            );
        }

        // Final off-thread drain and reclamation (single finalization owner for broker/router):
        // 1. Close maintenance/stop/lifecycle clients first so any recorder coordinator still
        //    awaiting an RT stop reply wakes immediately and drops its `SequenceCommitGuard`.
        // 2. On normal teardown (`!is_process_exit`) with time remaining before `deadline`, wait
        //    strictly within `deadline` for any RT-committed sequence repeat to finish local
        //    publication. If it completes in time, normal finalization drains and delivers every
        //    terminal and originating WS reply before retiring the router; if disk publication
        //    stalls past `deadline`, fall into the bounded emergency branch so the public shutdown
        //    deadline is never violated and no incomplete terminal is emitted.
        self.maint_client.finish_stopped();
        self.urgent_stop_client.finish_stopped();
        self.conn_lifecycle_client.finish_stopped();
        let commit_idle = if !is_process_exit && Instant::now() < deadline {
            self.broker_dispatcher.wait_sequence_commit_until(deadline)
        } else {
            true
        };
        let emergency_bound = if is_process_exit {
            Some(deadline.saturating_duration_since(Instant::now()))
        } else if !commit_idle || Instant::now() >= deadline {
            Some(Duration::ZERO)
        } else {
            None
        };
        self.broker_dispatcher
            .finish_stopped_inner(emergency_bound, rt_joined);
        if !is_process_exit || Instant::now() < deadline {
            self.sinks
                .flush_and_report_shutdown_without_broker(&self.tick_stats);
            self.servo_dispatcher.finish_stopped(&self.hub);
            if let Some(ring) = self.hub.record_ring() {
                ring.drain();
            }
            let _ = self.hub.latest();
        }
        self.zero_check_contexts
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .close_and_clear();
    }

    pub(super) fn default_teardown_deadline(&self) -> Instant {
        Instant::now() + self.teardown_disable_timeout + Duration::from_millis(100)
    }

    pub(super) fn teardown_and_join(&self) {
        let dl = self.default_teardown_deadline();
        let kind = if self.shutdown_confirmed.load(Ordering::Acquire)
            || self.lifecycle.commit_accepted()
        {
            LC_REQ_COMMIT_SHUTDOWN
        } else {
            LC_REQ_ORDINARY_STOP
        };
        self.teardown_and_join_until(dl, kind);
    }
}

impl Drop for RtExecutorShared {
    fn drop(&mut self) {
        self.teardown_and_join();
    }
}
