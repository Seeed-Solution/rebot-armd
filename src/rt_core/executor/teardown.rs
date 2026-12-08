//! Bounded teardown disable, disarm confirmation, and SAFE-HOLD handoff.

use super::*;

#[derive(Default)]
pub(super) struct TeardownDisable {
    pub(super) requested: AtomicBool,
    pub(super) timed_out: AtomicBool,
    pub(super) outcome: Mutex<Option<crate::supervisor::PanicDisableOutcome>>,
    pub(super) done: Condvar,
}

impl TeardownDisable {
    pub(super) fn set_outcome(&self, outcome: crate::supervisor::PanicDisableOutcome) {
        if outcome == crate::supervisor::PanicDisableOutcome::TimedOut {
            self.timed_out.store(true, Ordering::Release);
        }
        let mut g = self.outcome.lock().unwrap_or_else(|e| e.into_inner());
        *g = Some(outcome);
        self.done.notify_all();
    }

    pub(super) fn try_set_outcome_before(
        &self,
        outcome: crate::supervisor::PanicDisableOutcome,
        hard_deadline: Instant,
    ) -> bool {
        let mut g = self.outcome.lock().unwrap_or_else(|e| e.into_inner());
        if g.is_some() || Instant::now() >= hard_deadline {
            return false;
        }
        if outcome == crate::supervisor::PanicDisableOutcome::TimedOut {
            self.timed_out.store(true, Ordering::Release);
        }
        *g = Some(outcome);
        self.done.notify_all();
        true
    }

    pub(super) fn wait_outcome_or_disarmed_exit(
        &self,
        timeout: Duration,
        lifecycle: &LifecycleControl,
        exited: &AtomicBool,
    ) -> Option<crate::supervisor::PanicDisableOutcome> {
        let deadline = Instant::now() + timeout;
        let mut g = self.outcome.lock().unwrap_or_else(|e| e.into_inner());
        while g.is_none()
            && lifecycle.owner_state() != LC_OWNER_DISARMED_EXITED
            && !exited.load(Ordering::Acquire)
        {
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                break;
            }
            let (next, _) = self
                .done
                .wait_timeout(g, rem.min(Duration::from_millis(2)))
                .unwrap_or_else(|e| e.into_inner());
            g = next;
        }
        g.clone()
    }
}

pub(super) fn stop_and_join_persist_bounded(
    persist_stop: &AtomicBool,
    persist_park_thread: &Thread,
    _persist_exited_cv: &(Mutex<bool>, Condvar),
    persist_thread: JoinHandle<()>,
    deadline: Instant,
) {
    persist_stop.store(true, Ordering::Release);
    persist_park_thread.unpark();
    let _ = join_or_detach_until(persist_thread, deadline, "armd-persist");
}

/// Returns `true` ONLY when `core` has no driver OR hardware explicitly confirms
/// `EnableState::Disabled` with zero active torque/gravity-comp/disable transitions (DRV-F1 B5).
/// Never treats software `shutdown_ready()` / `TorqueIntent::Off` alone as physical disarm:
/// `EnableState::Enabled`, `EnableState::Unknown`, unconfirmed disable, or probe panic all return
/// `false` (fail-closed -> retain sole ownership in SAFE-HOLD).
pub(crate) fn core_is_confirmed_disarmed(core: &SupervisorInner) -> bool {
    if core.driver.is_none() {
        return true;
    }
    if core.is_torqued
        || core.disable_pending
        || core.gravity_comp.is_some()
        || core.torque_transition_pending()
    {
        return false;
    }
    core.cached_disarm_proof_holds()
}

/// Like [`core_is_confirmed_disarmed`], but when an idle/never-enabled driver lacks fresh causal
/// disarm proof at teardown (`stop_and_join` / `CommitShutdown` / idle `ProcessExit`), actively
/// probes hardware read-only (`0xCC` on Damiao) within `deadline` (`<= SHUTDOWN_DISARM_PROOF_WINDOW`).
/// Never transmits enable, motion, or disable frames; never accepts an enabled or silent axis.
pub(crate) fn core_is_confirmed_disarmed_or_probe_until(
    core: &mut SupervisorInner,
    deadline: Instant,
) -> bool {
    core_is_confirmed_disarmed_or_probe_with_live_deadline(core, deadline, &|| deadline)
}

pub(crate) fn core_is_confirmed_disarmed_or_probe_with_live_deadline(
    core: &mut SupervisorInner,
    deadline: Instant,
    live_deadline: &dyn Fn() -> Instant,
) -> bool {
    if core_is_confirmed_disarmed(core) {
        return true;
    }
    if !core.eligible_for_readonly_disarm_proof() {
        return false;
    }
    if core.probe_driver_disarmed_with_live_deadline(deadline, live_deadline)
        && core_is_confirmed_disarmed(core)
    {
        core.record_cold_boot_disarm_proof();
        return true;
    }
    false
}

/// Probes an idle/never-enabled driver read-only on writer-stall teardown after advancing the
/// writer monitor into `Phase::DisarmProof`, cutting the probe short immediately if
/// `ProcessExit` or a tighter teardown deadline arrives concurrently.
pub(super) fn probe_stalled_writer_disarmed(
    core: &mut SupervisorInner,
    lifecycle: &LifecycleControl,
    teardown_disable: &TeardownDisable,
    progress: &crate::rt_core::writer_monitor::WriterProgress,
) -> bool {
    progress.enter(crate::rt_core::writer_monitor::Phase::DisarmProof);
    let probe_start = Instant::now();
    let base_window = probe_start + crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW;
    let live_deadline = || {
        if lifecycle.current_request() == LC_REQ_PROCESS_EXIT
            || teardown_disable.requested.load(Ordering::Acquire)
            || lifecycle.safe_hold.process_exit_requested()
        {
            probe_start
        } else {
            lifecycle
                .teardown_deadline()
                .map_or(base_window, |td| base_window.min(td))
        }
    };
    let ok = core_is_confirmed_disarmed_or_probe_with_live_deadline(core, base_window, &live_deadline);
    if !ok {
        if let Some((code, mask)) = core.take_disarm_probe_failure() {
            lifecycle.safe_hold.record_disarm_probe_failure(code, mask);
        }
    }
    ok
}

pub(super) fn finish_disarmed_exit(
    core_slot: &mut Option<Box<SupervisorInner>>,
    lifecycle: &LifecycleControl,
    mark_safe_hold_exited: bool,
    exited: &AtomicBool,
    control_exited_cv: &(Mutex<ControlExitState>, Condvar),
    hub: &StateHub,
) {
    lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
    if let Some(mut c) = core_slot.take() {
        c.shutdown_committed = true;
        drop(c);
    }
    if mark_safe_hold_exited {
        lifecycle.safe_hold.mark_exited();
    }
    mark_control_exited(exited, control_exited_cv, hub);
}

/// Bounded `DisableProtective { ProcessExit }` helper reserved strictly for deliberate
/// process-exit emergency disable (`emergency_disable_and_join`). Probe-and-disable cleanup has
/// been removed: ordinary teardown and startup timeout-losers retain exclusive ownership in
/// SAFE-HOLD instead of disabling away from rest (DRV-F1 / R5 Major 3).
#[allow(clippy::too_many_arguments)]
pub(super) fn run_bounded_teardown_disable(
    core: &mut SupervisorInner,
    teardown_disable: &Arc<TeardownDisable>,
    exited: &Arc<AtomicBool>,
    control_exited_cv: &Arc<(Mutex<ControlExitState>, Condvar)>,
    hub: &Arc<StateHub>,
    hooks: &PersistTestHooks,
    policy: Option<PanicPolicy>,
    context: &'static str,
    secondary_panic_msg: &'static str,
    startup_gate_on_timeout: Option<StartupGate>,
    explicit_deadline: Option<Instant>,
) -> crate::supervisor::PanicDisableOutcome {
    let disable_timeout = hooks
        .panic_disable_timeout
        .unwrap_or(crate::supervisor::PANIC_DISABLE_TIMEOUT);
    #[cfg(not(target_arch = "wasm32"))]
    let (pre_intent, pre_torqued, pre_stopped, pre_ts) = (
        core.shadow_live_intent(),
        core.is_torqued,
        core.safety.state().is_stopped(),
        core.cached_driver_clock_now(),
    );
    let td_obs = Arc::clone(teardown_disable);
    let exited_obs = Arc::clone(exited);
    let cv_obs = Arc::clone(control_exited_cv);
    let hub_obs = Arc::clone(hub);
    let timeout_hook = hooks.on_panic_disable_timeout.clone();
    let origin = Instant::now();
    let effective_budget = explicit_deadline
        .map(|d| d.saturating_duration_since(origin).min(disable_timeout))
        .unwrap_or(disable_timeout);
    let (coop_deadline, hard_deadline) =
        crate::supervisor::panic_disable_deadlines(origin, effective_budget);
    let coop_budget = coop_deadline.saturating_duration_since(origin);
    let completed = crate::supervisor::run_with_panic_deadline_observer_until(
        hard_deadline,
        || {
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                core.attempt_panic_disable_until(coop_deadline, hard_deadline, coop_budget)
            }))
            .unwrap_or_else(|_| {
                crate::supervisor::PanicDisableOutcome::Failed(secondary_panic_msg.into())
            })
        },
        |outcome| teardown_disable.try_set_outcome_before(outcome.clone(), hard_deadline),
        move || {
            let timed_out = crate::supervisor::PanicDisableOutcome::TimedOut;
            td_obs.set_outcome(timed_out.clone());
            {
                let _g = cv_obs.0.lock().unwrap_or_else(|e| e.into_inner());
                cv_obs.1.notify_all();
            }
            timed_out.log(context, effective_budget);
            if matches!(policy, Some(PanicPolicy::AbortProcess)) {
                crate::diagnostics::logwriter::flush_all(Duration::from_millis(200));
                std::process::exit(1);
            }
            if let Some(ref gate) = startup_gate_on_timeout {
                gate.try_settle_failed(SpawnExecutorError::Fatal(format!(
                    "{context}: bounded disable timed out"
                ).into()));
            }
            exited_obs.store(true, Ordering::Release);
            hub_obs.wake();
            if let Some(hook) = timeout_hook {
                hook();
            }
        },
    );
    if let Some(outcome) = completed {
        #[cfg(not(target_arch = "wasm32"))]
        core.record_post_panic_disable_shadow_at(
            policy.is_some(),
            &outcome,
            pre_intent,
            pre_torqued,
            pre_stopped,
            pre_ts,
        );
        outcome.log(context, effective_budget);
        if matches!(policy, Some(PanicPolicy::AbortProcess)) {
            crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
            std::process::exit(1);
        }
        outcome
    } else {
        let outcome = crate::supervisor::PanicDisableOutcome::TimedOut;
        #[cfg(not(target_arch = "wasm32"))]
        core.record_post_panic_disable_shadow_at(
            policy.is_some(),
            &outcome,
            pre_intent,
            pre_torqued,
            pre_stopped,
            pre_ts,
        );
        outcome
    }
}

/// Lock-free, allocation-free exit publication on `armd-control` (DRV-F1 B8).
pub(super) fn mark_control_exited(
    exited: &AtomicBool,
    _control_exited_cv: &(Mutex<ControlExitState>, Condvar),
    hub: &StateHub,
) {
    exited.store(true, Ordering::Release);
    hub.wake();
}

/// Publishes the `ProcessExit` disable outcome immediately and drops `core` ONLY when hardware
/// disarm is confirmed (`Confirmed`, `NoDriver`, or `core_is_confirmed_disarmed`). On any
/// non-confirmed outcome (`Unconfirmed`, `TimedOut`, `Failed`), retains sole ownership of `core`
/// in `core_slot` inside post-exit SAFE-HOLD so an energized/unconfirmed driver is NEVER dropped
/// even if an unexpected unwind occurs (DRV-F1 B5).
#[allow(clippy::too_many_arguments)]
pub(super) fn finalize_process_exit_or_retain_safe_hold(
    core_slot: &mut Option<Box<SupervisorInner>>,
    outcome: &crate::supervisor::PanicDisableOutcome,
    safe_hold_bufs: &mut super::safe_hold::SafeHoldBuffers,
    lifecycle: &Arc<LifecycleControl>,
    exited: &Arc<AtomicBool>,
    control_exited_cv: &Arc<(Mutex<ControlExitState>, Condvar)>,
    hub: &Arc<StateHub>,
    clock_hook: &Option<Arc<dyn ExecutorClock>>,
    control_stop: &Arc<AtomicBool>,
) {
    let disarmed = matches!(
        outcome,
        crate::supervisor::PanicDisableOutcome::Confirmed
            | crate::supervisor::PanicDisableOutcome::NoDriver
    ) || core_slot.as_deref().is_none_or(core_is_confirmed_disarmed);
    lifecycle.safe_hold.record_process_exit_outcome_lockfree(outcome);
    lifecycle.safe_hold.mark_exited();
    if disarmed {
        lifecycle.set_owner_state(LC_OWNER_PROCESS_EXIT_DONE);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        mark_control_exited(exited, control_exited_cv, hub);
        return;
    }
    // Outcome is non-confirmed (`Unconfirmed` / `TimedOut` / `Failed`): publish completion to
    // callers immediately so teardown does not hang, then retain `core` in `core_slot` inside
    // SAFE-HOLD forever without dropping the energized/unconfirmed driver.
    lifecycle.set_owner_state(LC_OWNER_PROCESS_EXIT_DONE);
    hub.wake();
    let has_drv = core_slot
        .as_deref()
        .and_then(|c| c.driver.as_ref())
        .is_some_and(crate::supervisor_lock::DriverSlot::is_exclusive);
    if has_drv {
        let now_inst = || clock_hook.as_ref().map_or_else(Instant::now, |c| c.now());
        let sleep_dur = |d: Duration| {
            if let Some(c) = clock_hook.as_ref() {
                c.sleep(d, control_stop);
            } else {
                thread::park_timeout(d);
            }
        };
        let core_ref = core_slot.as_deref_mut().expect("core retained in slot");
        let drv = core_ref
            .driver
            .as_mut()
            .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
            .expect("checked exclusive driver");
        safe_hold_bufs.run_post_exit_hold_forever(
            drv,
            &lifecycle.safe_hold,
            now_inst,
            sleep_dur,
            Some(&mut core_ref.torque_shadow),
        );
    } else {
        loop {
            thread::park();
        }
    }
}

/// Enters preallocated, lock-free, zero-allocation SAFE-HOLD on `armd-control` while retaining
/// sole `ExclusiveDriver` ownership in `core_slot` until deliberate `ProcessExit` protective
/// disable is requested. Keeping `core` in `core_slot` guarantees an unexpected unwind inside
/// SAFE-HOLD never drops an energized driver.
#[allow(clippy::too_many_arguments)]
pub(super) fn run_executor_safe_hold(
    core_slot: &mut Option<Box<SupervisorInner>>,
    safe_hold_bufs: &mut super::safe_hold::SafeHoldBuffers,
    lifecycle: &Arc<LifecycleControl>,
    teardown_disable: &Arc<TeardownDisable>,
    hooks: &PersistTestHooks,
    estop_state: &Arc<crate::rt_core::urgent::EstopState>,
    internal_fault_lane: &Arc<crate::panic_coord::InternalFaultLane>,
    exited: &Arc<AtomicBool>,
    control_exited_cv: &Arc<(Mutex<ControlExitState>, Condvar)>,
    hub: &Arc<StateHub>,
    clock_hook: &Option<Arc<dyn ExecutorClock>>,
    control_stop: &Arc<AtomicBool>,
    reason: super::safe_hold::SafeHoldReason,
) {
    estop_state.latch_safe_hold_entry();
    internal_fault_lane.latch_control_safe_hold_fence();
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if let Some(core) = core_slot.as_deref_mut() {
            core.on_safe_hold_enter("SAFE_HOLD");
            safe_hold_bufs.seed_on_entry(core);
            #[cfg(not(target_arch = "wasm32"))]
            {
                if let Some(drv) = core
                    .driver
                    .as_mut()
                    .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
                {
                    core.torque_shadow.drain_from_driver(drv);
                }
                let live_intent = core.shadow_live_intent();
                let live_is_torqued = core.is_torqued;
                match reason {
                    super::safe_hold::SafeHoldReason::ControlPanic => {
                        core.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Panic {
                                tier: crate::torque::PanicTier::CaughtControlPanic,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    _ => {
                        core.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::EStop,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                }
                core.flush_torque_shadow();
            }
        }
    }));
    lifecycle.set_owner_state(LC_OWNER_SAFE_HOLD);
    let has_drv = core_slot
        .as_deref()
        .and_then(|c| c.driver.as_ref())
        .is_some_and(crate::supervisor_lock::DriverSlot::is_exclusive);
    if has_drv {
        let now_inst = || clock_hook.as_ref().map_or_else(Instant::now, |c| c.now());
        let sleep_dur = |d: Duration| {
            if let Some(c) = clock_hook.as_ref() {
                c.sleep(d, control_stop);
            } else {
                thread::park_timeout(d);
            }
        };
        let hard_deadline = {
            let core_ref = core_slot.as_deref_mut().expect("core retained in slot");
            let drv = core_ref
                .driver
                .as_mut()
                .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
                .expect("checked exclusive driver");
            safe_hold_bufs.run_loop_until_process_exit_with_shadow(
                drv,
                &lifecycle.safe_hold,
                reason,
                now_inst,
                sleep_dur,
                Some(&mut core_ref.torque_shadow),
            )
        };
        let Some(hard_deadline) = hard_deadline else {
            lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
            if let Some(mut core) = core_slot.take() {
                core.shutdown_committed = true;
                drop(core);
            }
            lifecycle.safe_hold.mark_operator_release_closed();
            mark_control_exited(exited, control_exited_cv, hub);
            return;
        };
        lifecycle.safe_hold.progress.enter(crate::rt_core::writer_monitor::Phase::ProtectiveDisable);
        let outcome = run_bounded_teardown_disable(
            core_slot.as_deref_mut().expect("core retained in slot"),
            teardown_disable,
            exited,
            control_exited_cv,
            hub,
            hooks,
            None,
            "SAFE-HOLD process-exit disable",
            "secondary panic during SAFE-HOLD process-exit disable",
            None,
            Some(hard_deadline),
        );
        finalize_process_exit_or_retain_safe_hold(
            core_slot,
            &outcome,
            safe_hold_bufs,
            lifecycle,
            exited,
            control_exited_cv,
            hub,
            clock_hook,
            control_stop,
        );
    } else {
        lifecycle.safe_hold.mark_active(reason);
        lifecycle.safe_hold.mark_exited();
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        drop(core_slot.take());
        mark_control_exited(exited, control_exited_cv, hub);
    }
}
