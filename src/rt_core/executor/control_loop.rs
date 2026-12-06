use super::*;
use crate::rt_core::writer_monitor::Phase;

#[allow(clippy::too_many_arguments)]
pub(super) fn run(
    core_slot: &mut Option<Box<SupervisorInner>>,
    safe_hold_bufs_slot: &mut Option<safe_hold::SafeHoldBuffers>,
    mut engine: ReleaseEngine,
    cfg: ExecutorConfig,
    initial_generation: u64,
    control_stop: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    teardown_disable: Arc<TeardownDisable>,
    lifecycle: Arc<LifecycleControl>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    stats: Arc<ExecutorStats>,
    control_period_us: Arc<AtomicU64>,
    mut diag_tx: Producer<TickSample>,
    mut diag_amend_tx: Producer<DiagAmend>,
    estop_state: Arc<crate::rt_core::urgent::EstopState>,
    hub: Arc<StateHub>,
    mut state: ControlState,
    #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
    mut probe_session: crate::rt_core::probe::ProbeSession,
) {
    let progress = &lifecycle.safe_hold.progress;
    let clock_hook = state.hooks.clock.clone();
    let now_inst = || -> Instant {
        clock_hook.as_ref().map_or_else(Instant::now, |c| c.now())
    };
    let now_ns_fn = || -> u64 {
        clock_hook.as_ref().map_or_else(mono_now_ns, |c| c.now_ns())
    };
    let sleep_until = |target_ns: u64| -> bool {
        if let Some(c) = clock_hook.as_ref() {
            c.sleep_until_ns(target_ns, &control_stop)
        } else {
            sleep_until_ns(target_ns, &control_stop, &stats)
        }
    };
    let stop_bound_ns = || -> u64 {
        if clock_hook.is_none() {
            stats.stop_requested_mono_ns.load(Ordering::Acquire)
        } else {
            0
        }
    };
    let sleep_dur = |d: Duration| {
        if let Some(c) = clock_hook.as_ref() {
            c.sleep(d, &control_stop);
        } else {
            thread::sleep(d);
        }
    };

    struct LoopActiveGuard<'a>(&'a ExecutorStats);
    impl Drop for LoopActiveGuard<'_> {
        fn drop(&mut self) {
            self.0.finalize_loop_exit(0);
        }
    }
    progress.enter(Phase::Release);
    stats.mark_loop_active();
    let _loop_active = LoopActiveGuard(&stats);

    let mut releases = Releases::start_at(now_ns_fn(), cfg.period);
    let first_release_ns = releases.next_ns();
    let mut last_release_start = now_inst();
    let mut publish_gen = initial_generation;
    let mut panicked = false;
    let mut session_uncertain_safe_hold = false;
    let mut post_output_failure = None;
    {
        let core = core_slot.as_deref_mut().expect("core owned during control loop");
        let safe_hold_bufs = safe_hold_bufs_slot
            .as_mut()
            .expect("safe_hold_bufs preallocated before control loop");
        let mut ran_any_release = false;
        let mut stopped_cleanly = true;

        // Only Copy state crosses release windows.
        const _: () = {
            const fn assert_copy<T: Copy>() {}
            assert_copy::<(TickSample, u64, (super::ops::ReleaseReport, Instant, u64, SubReleaseBudget))>();
        };

        loop {
        let scheduled_ns = match wait_for_next_release(
            &control_stop,
            &mut releases,
            &stats,
            ran_any_release,
            &now_ns_fn,
            &stop_bound_ns,
            &sleep_until,
            &sleep_dur,
        ) {
            WaitOutcome::Wake { scheduled_ns } => scheduled_ns,
            WaitOutcome::Stop { stopped_cleanly: clean } => {
                stopped_cleanly = clean;
                break;
            }
        };
        progress.enter(Phase::Release);
        if progress.tripped() {
            break;
        }
        ran_any_release = true;

        let actual_ns = now_ns_fn();
        let release_start = now_inst();
        let schedule_lateness_ns = now_ns_fn().saturating_sub(scheduled_ns);
        let wake_lateness_ns = actual_ns.saturating_sub(scheduled_ns);
        let wake_lateness_us = crate::diagnostics::tick::ns_to_us_u32(wake_lateness_ns);
        stats.mark_release_started();
        let wake_skipped;
        let step_num;

        // ---- Window 1: Whole release (disjoint from sub-release wakes) ----
        let release_res = {
            // Declared FIRST -> drops LAST, after catch_unwind and ALL release locals drop!
            let _alloc_scope = WholeReleaseAllocGuard::enter(&stats, false);
            let usage_start = UsageMark::now();
            wake_skipped = releases.advance(actual_ns);
            let elapsed = release_start.saturating_duration_since(last_release_start);
            last_release_start = release_start;
            if elapsed > LATE_LOG_AFTER {
                stats.last_late_us.store(elapsed.as_micros() as u64, Ordering::Relaxed);
                stats.late.fetch_add(1, Ordering::Release);
            }
            step_num = stats.steps.fetch_add(1, Ordering::Relaxed) + 1;
            let dt = elapsed.as_secs_f64();
            let next_release_ns = releases.next_ns();
            crate::rt_core::probe::mark!(
                begin_release,
                &mut probe_session,
                step_num,
                releases.period_ns,
                scheduled_ns,
                actual_ns,
                wake_skipped,
                next_release_ns
            );
            crate::rt_core::probe::mark!(shadow_release_start, &core.torque_shadow);
            let remaining_ns = next_release_ns.saturating_sub(now_ns_fn());
            let release_deadline = now_inst() + Duration::from_nanos(remaining_ns);
            publish_gen += 1;

            std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                || -> Option<(
                    TickSample,
                    Instant,
                    u64,
                    u64,
                    (u32, Duration),
                    (super::ops::ReleaseReport, Instant, u64, SubReleaseBudget),
                )> {
                    let _guard = ReleaseGuard::enter();
                    assert!(
                        tokio::runtime::Handle::try_current().is_err(),
                        "RT executor thread must never enter a Tokio runtime during a release"
                    );
                    if state.hooks.panic_on_release == Some(step_num) {
                        panic!("simulated RT executor panic on release {step_num}");
                    }
                    if let Some(delay) = state
                        .hooks
                        .release_delay_once
                        .as_ref()
                        .and_then(|d| d.lock().ok().and_then(|mut g| g.take()))
                    {
                        sleep_dur(delay);
                    }
                    let _ = crate::diagnostics::alloc::take();
                    let body_start = now_inst();
                    let latch_count_before = core.safety.latch_count();
                    let kinds_before = core.safety.latched_fault_kinds();
                    let estop_applied_before = core.applied_estop_count;
                    let mut release_flags: u32 = 0;
                    let mut maint_req_id: u64 = 0;
                    core.defer_zero_check_persist = true;
                    core.persist_capacity_available = !state.persist_job_tx.is_abandoned()
                        && state.persist_job_tx.slots() > 0
                        && !state.offload_reclaim_tx.is_full()
                        && state.retained_persist_job.is_none();
                    let mut injected_job_probe: Option<Box<dyn Any + Send>> = None;
                    if core.pending_zero_check_persist.is_none()
                        && state.retained_persist_job.is_none()
                    {
                        if let Some((injected, probe)) = state
                            .hooks
                            .inject_pending_persist_job_once
                            .as_ref()
                            .and_then(|slot| slot.lock().ok().and_then(|mut g| g.take()))
                        {
                            if core.zero_check_persisting.is_none()
                                && core
                                    .last_action
                                    .as_ref()
                                    .is_some_and(|a| a.id == injected.action_id && a.is_running())
                            {
                                core.zero_check_persisting = Some(injected.action_id);
                            }
                            core.pending_zero_check_persist = Some(injected);
                            injected_job_probe = probe;
                        }
                    }
                    core.begin_tick_phases(body_start);
                    core.service_internal_fault_lane();

                    engine.next_release_schedule = driver_release::scheduled_release(
                        first_release_ns, scheduled_ns, releases.period_ns, release_start,
                        schedule_lateness_ns,
                    );
                    let report = engine.step_with_pre_commit_budget(
                        &mut *core,
                        now_inst,
                        dt,
                        release_deadline,
                        publish_gen,
                        |core, ctx, release_budget| {
                            // A watchdog claim fences this writer before the monitor publishes
                            // the admission fence. A shutdown request also skips queued work.
                            // Other internal faults still need maintenance
                            // replies while their existing recovery sequence runs.
                            if progress.tripped() || control_stop.load(Ordering::Acquire) {
                                return true;
                            }
                            // Run persistence reconciliation and at most one bounded maintenance op
                            // strictly AFTER Step 2 fresh feedback intake and strictly BEFORE Step 3
                            // commit, Step 5 output, and Step 6 publication. Hold E-stop acknowledgements
                            // in `core.pending_estop_acks` (keeping their `Arc<SafetyState>` alive) and
                            // deliver them ONLY after Step 6 publishes the corresponding snapshot.
                            state.service_persistence(core, ctx);
                            state.service_watchdog_park_plan(core);
                            if progress.tripped() || control_stop.load(Ordering::Acquire) {
                                return true;
                            }
                            state.service_one_maintenance(
                                core,
                                ctx,
                                release_budget,
                                step_num,
                                &mut release_flags,
                                &mut maint_req_id,
                                cfg.period,
                            );
                            if !progress.tripped() && !control_stop.load(Ordering::Acquire) && !core.internal_fault_lane.is_fenced() {
                                core.service_sessions_release_with_budget(ctx, release_budget, &now_inst);
                            }
                            control_stop.load(Ordering::Acquire)
                                || progress.tripped()
                                || core.sessions.is_safe_hold_requested()
                        },
                    );
                    let session_safe_hold = core.sessions.is_safe_hold_requested();
                    if control_stop.load(Ordering::Acquire) || session_safe_hold {
                        if let Some(crate::supervisor::ZeroCheckStreamEvent::Persist {
                            action_id,
                            persist_ctx_id,
                            ..
                        }) = core.pending_zero_check_stream_persist.take()
                        {
                            if core.zero_check_persisting == Some(action_id) {
                                core.zero_check_persisting = None;
                            }
                            if core
                                .zero_check_persisting_grant
                                .is_some_and(|(gid, _)| gid == action_id)
                            {
                                core.zero_check_persisting_grant = None;
                            }
                            ControlState::fail_zero_check_inline_only(
                                core,
                                action_id,
                                "Persistence aborted on stop",
                            );
                            core.discard_zero_check_ctx_id_rt(persist_ctx_id);
                            ControlState::settle_zero_check_session_on_persist_end(
                                core,
                                action_id,
                                false,
                                "PERSIST_FAILED",
                                now_inst(),
                            );
                        }
                        let (_, captured_any) = core.capture_edge_terminals(core.now_s(), None);
                        let session_terms = core.flush_published_session_terminals();
                        if let Some(p) = injected_job_probe.take() {
                            if state.offload_reclaim_tx.push(OffloadReclaim::Probe(p)).is_ok() {
                                core.core.hub().wake();
                            }
                        }
                        state.flush_pending_maint_reply(core);
                        state.emit_estop_ack_if_advanced(core);
                        state.drain_retired_states(core, now_inst());
                        if captured_any
                            || session_terms > 0
                            || engine.take_urgent_replies_flushed()
                            || engine.take_lifecycle_replies_flushed()
                            || engine.take_servo_closes_flushed()
                        {
                            hub.wake();
                        }
                        return None;
                    }
                    let (phases, _body_end) = core.take_tick_phases();
                    core.defer_zero_check_persist = false;
                    if let Some(p) = core.watchdog_park_pending.filter(|p| !p.waiting_mit_handback) {
                        let key = (p.generation, p.attempt);
                        if state.last_woken_watchdog_park != Some(key) {
                            state.last_woken_watchdog_park = Some(key);
                            state.persist_wake.unpark();
                        }
                    } else {
                        state.last_woken_watchdog_park = None;
                    }
                    if let Some(mut job) = core.pending_zero_check_persist.take() {
                        job.stop_gen = state.stop_requests.current();
                        match state.persist_job_tx.push(job) {
                            Ok(()) => {
                                state.persist_wake.unpark();
                                if let Some(p) = injected_job_probe.take() {
                                    if state.offload_reclaim_tx.push(OffloadReclaim::Probe(p)).is_ok() {
                                        core.core.hub().wake();
                                    }
                                }
                            }
                            Err(rtrb::PushError::Full(job)) => {
                                state.reject_saturated_persist_job(core, job, injected_job_probe.take());
                                let (_, captured_any) = core.capture_edge_terminals(core.now_s(), None);
                                if captured_any {
                                    hub.wake();
                                }
                            }
                        }
                    }
                    if let Some(ev) = core.pending_zero_check_stream_persist.take() {
                        if let crate::supervisor::ZeroCheckStreamEvent::Persist {
                            action_id,
                            persist_ctx_id,
                            ..
                        } = ev
                        {
                            let inject_fail = state
                                .hooks
                                .fail_zero_check_stream_push_once
                                .as_ref()
                                .is_some_and(|f| f.swap(false, Ordering::AcqRel));
                            let pushed = if inject_fail {
                                Err(super::stream::StreamPushError::Full)
                            } else if let Some(tx) = core.zero_check_stream_tx.as_mut() {
                                tx.try_push(ev)
                            } else {
                                Err(super::stream::StreamPushError::Closed)
                            };
                            match pushed {
                                Ok(_) => {
                                    state.persist_wake.unpark();
                                }
                                Err(_) => {
                                    if core.zero_check_persisting == Some(action_id) {
                                        core.zero_check_persisting = None;
                                    }
                                    if core
                                        .zero_check_persisting_grant
                                        .is_some_and(|(gid, _)| gid == action_id)
                                    {
                                        core.zero_check_persisting_grant = None;
                                    }
                                    const SAT_MSG: &str = "Persistence queue saturated";
                                    if state.offload_reclaim_tx.slots() >= 2 {
                                        if let Some(buf) = state.sat_msg_buf.take() {
                                            let (_, old_msg) = core.finish_zero_check_action_in_place(
                                                action_id,
                                                "failed",
                                                "PERSIST_FAILED",
                                                SAT_MSG,
                                                None,
                                                Some(buf),
                                            );
                                            if let Some(m) = old_msg {
                                                if m.capacity() >= SAT_MSG.len() {
                                                    state.sat_msg_buf = Some(m);
                                                } else {
                                                    let _ = state
                                                        .offload_reclaim_tx
                                                        .push(OffloadReclaim::Buf(m));
                                                }
                                            }
                                        } else {
                                            ControlState::fail_zero_check_inline_only(
                                                core,
                                                action_id,
                                                SAT_MSG,
                                            );
                                        }
                                    } else {
                                        ControlState::fail_zero_check_inline_only(
                                            core,
                                            action_id,
                                            SAT_MSG,
                                        );
                                    }
                                    core.discard_zero_check_ctx_id_rt(persist_ctx_id);
                                    ControlState::settle_zero_check_session_on_persist_end(
                                        core,
                                        action_id,
                                        false,
                                        "PERSIST_FAILED",
                                        now_inst(),
                                    );
                                    let (_, captured_any) =
                                        core.capture_edge_terminals(core.now_s(), None);
                                    let session_terms = core.flush_published_session_terminals();
                                    if captured_any || session_terms > 0 {
                                        hub.wake();
                                    }
                                }
                            }
                        }
                    }
                    if let Some(zc) = core.pending_legacy_j6_log.take() {
                        if state.offload_reclaim_tx.push(OffloadReclaim::LogLegacyJ6(zc)).is_ok() {
                            core.core.hub().wake();
                        }
                    }
                    // Publish safety/E-stop release_seq markers BEFORE waking maintenance or E-stop
                    // callers so Acquire loads after `trigger_e_stop_checked` / `clear_fault` always
                    // observe the tagged release sequence without racing `armd-control`.
                    let kinds_after = core.safety.latched_fault_kinds();
                    let newly_set_kinds = kinds_after & !kinds_before;
                    if core.safety.latch_count() != latch_count_before || newly_set_kinds != 0 {
                        release_flags |= RELEASE_FLAG_SAFETY_LATCH;
                        if (newly_set_kinds & FaultKind::ThermalTrip.bit()) != 0 {
                            release_flags |= RELEASE_FLAG_THERMAL_TRIP;
                        }
                        if (newly_set_kinds & FaultKind::WatchdogTimeout.bit()) != 0 {
                            release_flags |= RELEASE_FLAG_WATCHDOG_LATCH;
                        }
                        stats.last_fault_latch_release_seq.store(step_num, Ordering::Release);
                    }
                    if core.applied_estop_count > estop_applied_before {
                        release_flags |= RELEASE_FLAG_ESTOP_APPLIED;
                        stats.last_estop_release_seq.store(step_num, Ordering::Release);
                    }
                    if let Some((armed, slot)) = state.hooks.inject_release_alloc_once.as_deref() {
                        if armed.load(Ordering::Acquire) {
                            let ptr = Box::into_raw(Box::new(0xB3_u64));
                            slot.store(ptr, Ordering::Release);
                            release_flags |= RELEASE_FLAG_INJECT_ALLOC;
                            stats.last_inject_alloc_release_seq.store(step_num, Ordering::Release);
                            armed.store(false, Ordering::Release);
                        }
                    }
                    // Deliver the pre-commit maintenance reply strictly AFTER Step 6 publication, then
                    // drain any E-stop acks / retired states produced during Steps 3-7.
                    let ack_t0 = now_inst();
                    state.flush_pending_maint_reply(core);
                    state.emit_estop_ack_if_advanced(core);
                    state.drain_retired_states(core, now_inst());
                    let phase_ack_flush = crate::diagnostics::tick::us(
                        now_inst().saturating_duration_since(ack_t0),
                    );
                    let control_hz = core.config.control_frequency_hz;
                    let done = now_inst();
                    let alloc_t0 = now_inst();
                    let allocs = crate::diagnostics::alloc::take();
                    let phase_alloc_read = crate::diagnostics::tick::us(
                        now_inst().saturating_duration_since(alloc_t0),
                    );
                    let usage_done = UsageMark::now();
                    let (mid_nvcsw, mid_nivcsw) = match core.take_mid_csw_start() {
                        Some(m) => crate::diagnostics::tick::mid_csw_delta(&m, &usage_done),
                        None => (0, 0),
                    };
                    control_period_us.store((1e6 / f64::from(control_hz.max(1))) as u64, Ordering::Relaxed);

                    let sample = TickSample {
                        tick_us: crate::diagnostics::tick::us(done.saturating_duration_since(release_start)),
                        release_us: 0, // Stamped once at the single release-completion point.
                        wait_us: 0,
                        lock_us: crate::diagnostics::tick::us(done.saturating_duration_since(body_start)),
                        post_us: 0,
                        period_us: if dt.is_finite() && dt >= 0.0 {
                            crate::diagnostics::tick::us(Duration::from_secs_f64(dt.min(4.0e3)))
                        } else {
                            0
                        },
                        wake_lateness_us,
                        reader_hold_us: 0,
                        writer_hold_us: 0,
                        reader_acquire_us: 0,
                        writer_acquire_us: 0,
                        stats_wait_us: 0,
                        phases: LockPhases {
                            pre_us: crate::diagnostics::tick::us(body_start.saturating_duration_since(release_start)),
                            rx_us: phases[0],
                            control_us: phases[1],
                            tx_us: phases[2],
                            finish_us: phases[3],
                            obs_us: phases[4],
                            publish_us: core.take_publish_only_us(),
                        },
                        phases_us: ReleasePhasesUs {
                            alloc_read: phase_alloc_read,
                            ack_flush: phase_ack_flush,
                            terminal: core.take_phase_terminal_us(),
                            ..ReleasePhasesUs::default()
                        },
                        post_phases_us: None,
                        post_cpu_us: None,
                        usage: ThreadUsage {
                            mid_nvcsw,
                            mid_nivcsw,
                            lock_alloc_calls: allocs.calls.min(u64::from(u32::MAX)) as u32,
                            lock_alloc_us: (allocs.total_ns / 1000).min(u64::from(u32::MAX)) as u32,
                            lock_alloc_max_us: (allocs.max_ns / 1000).min(u64::from(u32::MAX)) as u32,
                            ..crate::diagnostics::tick::thread_usage(&usage_start, &usage_start, &usage_done)
                        },
                        waited_for: None,
                        longest_hold: None,
                        torque_step: None,
                        late: !dt.is_finite() || dt > 2.0 / f64::from(control_hz.max(1)),
                        release_seq: step_num,
                        safety_epoch: core.safety.epoch_id(),
                        maint_req_id,
                        release_flags,
                    };
                    let post_t0 = now_inst();
                    let step_return_ns = now_ns_fn();
                    let post_cpu_start_ns = usage_done.cpu_ns();
                    let _ = core.flush_published_session_terminals();
                    hub.wake();
                    let release_period_ns = next_release_ns.saturating_sub(scheduled_ns).max(1);
                    let optional_margin = crate::driver::OPTIONAL_WORK_RELEASE_MARGIN
                        .min(Duration::from_nanos(release_period_ns / 2));

                    let wake_budget = SubReleaseBudget::for_release(
                        release_start,
                        release_deadline,
                        Duration::from_nanos(release_period_ns),
                        cfg.sub_release_margin,
                    );
                    drop(_guard);
                    Some((
                        sample,
                        post_t0,
                        step_return_ns,
                        post_cpu_start_ns,
                        (release_flags, optional_margin),
                        (report, release_deadline, next_release_ns, wake_budget),
                    ))
                },
            ))
        };

        // ---- Window 2: Disjoint sub-release transition/urgent wake (at most MAX_SERVICE_WAKES = 1) ----
        let mut step_sample: Option<TickSample> = None;
        let mut step_post_t0: Option<Instant> = None;
        let mut step_return_ns: Option<u64> = None;
        let mut step_post_cpu_start_ns: Option<u64> = None;
        let mut step_shadow_flush_ns: u64 = 0;
        let mut step_release_flags: u32 = 0;
        let mut step_shadow_window: Option<(Instant, Duration)> = None;
        let mut wake_shadow_urgent = false;
        let mut step_wake_sleep_ns: u64 = 0;
        let mut step_wake_poll_ns: u64 = 0;
        let mut stopped_this_release = false;
        let step_res: Result<(), Box<dyn Any + Send>> = match release_res {
            Err(err) => Err(err),
            Ok(None) => Ok(()),
            Ok(Some((
                sample,
                post_t0,
                ret_ns,
                cpu_ns,
                (r_flags, opt_margin),
                (mut report, release_deadline, next_release_ns, wake_budget),
            ))) => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                stopped_this_release = report.stopped;
                step_sample = Some(sample);
                step_post_t0 = Some(post_t0);
                step_return_ns = Some(ret_ns);
                step_post_cpu_start_ns = Some(cpu_ns);
                step_release_flags = r_flags;
                step_shadow_window = Some((release_deadline, opt_margin));
                let wake_deadline_ns = next_release_ns.saturating_sub(
                    release_deadline
                        .saturating_duration_since(wake_budget.wake_deadline)
                        .as_nanos()
                        .min(u128::from(u64::MAX)) as u64,
                );
                let mut wake_err: Option<Box<dyn Any + Send>> = None;
                if MAX_SERVICE_WAKES >= 1 && !control_stop.load(Ordering::Acquire) && !progress.tripped() {
                    if let Some((wake, kind)) = wake_budget.admit_next_wake(
                        now_inst(),
                        engine.has_pending_urgent(&*core),
                        &report.poll,
                    ) {
                        let now = now_inst();
                        let urgent_stop_pending = kind == SubReleaseWakeKind::UrgentStop
                            || engine.has_pending_urgent(&*core);
                        let exec_cutoff = if urgent_stop_pending {
                            wake_budget.urgent_stop_cutoff
                        } else {
                            wake_budget.transition_start_cutoff
                        };
                        let target_wake = if urgent_stop_pending { now } else { wake };
                        if now < exec_cutoff && target_wake <= exec_cutoff {
                            if target_wake > now {
                                let wake_ns = now_ns_fn().saturating_add(
                                    target_wake
                                        .saturating_duration_since(now)
                                        .as_nanos()
                                        .min(u128::from(u64::MAX)) as u64,
                                );
                                let sleep_t0_ns = now_ns_fn();
                                let _ = sleep_until(wake_ns.min(wake_deadline_ns));
                                step_wake_sleep_ns = step_wake_sleep_ns
                                    .saturating_add(now_ns_fn().saturating_sub(sleep_t0_ns));
                            }
                            if !control_stop.load(Ordering::Acquire) && !progress.tripped() {
                                let post_now = now_inst();
                                let urgent_stop_now = urgent_stop_pending
                                    || engine.has_pending_urgent(&*core);
                                if let Some(allow_transition_poll) = wake_budget
                                    .post_sleep_allow_transition_poll(post_now, urgent_stop_now)
                                {
                                    let poll_t0_ns = now_ns_fn();
                                    crate::rt_core::probe::mark!(sub_wake_enter, poll_t0_ns);
                                    let wake_res = {
                                        // Declared FIRST -> drops LAST, after ALL wake locals drop!
                                        let _wake_alloc_scope =
                                            WholeReleaseAllocGuard::enter(&stats, true);
                                        std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                                            || -> bool {
                                                stats.wakes.fetch_add(1, Ordering::Relaxed);
                                                let _wake_guard = ReleaseGuard::enter();
                                                assert!(
                                                    tokio::runtime::Handle::try_current().is_err(),
                                                    "RT executor thread must never enter a Tokio runtime during a sub-release wake"
                                                );
                                                #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
                                                let probe_wake_before = crate::rt_core::probe::is_release_active().then(|| {
                                                    (report.stopped, core.applied_estop_count, core.current_stop_gen())
                                                });
                                                let published = {
                                                    let _probe_wake_urgent_guard = crate::rt_core::probe::urgent_tx_guard!(
                                                        urgent_if,
                                                        urgent_stop_now
                                                    );
                                                    engine.service_wake_with_clock_opts(
                                                        &mut *core,
                                                        &now_inst,
                                                        wake_budget.poll_deadline,
                                                        publish_gen + 1,
                                                        allow_transition_poll,
                                                        &mut report,
                                                    )
                                                };
                                                let urgent_flushed = engine
                                                    .take_urgent_replies_flushed()
                                                    || engine.take_lifecycle_replies_flushed()
                                                    || engine.take_servo_closes_flushed();
                                                if published {
                                                    publish_gen += 1;
                                                }
                                                #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
                                                if let Some((stopped_before, estop_before, stop_gen_before)) = probe_wake_before {
                                                    crate::rt_core::probe::mark!(
                                                        sub_wake_done,
                                                        now_ns_fn(),
                                                        (!stopped_before && report.stopped)
                                                            || core.applied_estop_count > estop_before
                                                            || core.current_stop_gen() != stop_gen_before
                                                    );
                                                }
                                                if published || urgent_flushed {
                                                    hub.wake();
                                                }
                                                if state
                                                    .hooks
                                                    .inject_wake_alloc_once
                                                    .as_ref()
                                                    .is_some_and(|f| f.swap(false, Ordering::AcqRel))
                                                {
                                                    let v: Vec<u8> = vec![0xA5; 64];
                                                    std::hint::black_box(&v);
                                                    drop(v);
                                                }
                                                state.emit_estop_ack_if_advanced(core);
                                                state.drain_retired_states(core, now_inst());
                                                let wake_urgent = published
                                                    || report.stopped
                                                    || control_stop.load(Ordering::Acquire);
                                                let _wake_tail_local = state.run_tail_alloc_probe(
                                                    &state.hooks.inject_wake_tail_once,
                                                );
                                                wake_urgent
                                            },
                                        ))
                                    };
                                    step_wake_poll_ns = step_wake_poll_ns
                                        .saturating_add(now_ns_fn().saturating_sub(poll_t0_ns));
                                    match wake_res {
                                        Ok(urgent) => {
                                            wake_shadow_urgent |= urgent;
                                        }
                                        Err(err) => {
                                            wake_err = Some(err);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if let Some(err) = wake_err {
                    std::panic::resume_unwind(err);
                }
                stopped_this_release |= report.stopped;
            })),
        };

        // ---- Single release-completion point (full wall time from wake through all release work) ----
        #[cfg(test)]
        let before_tail = engine.last_release_budget();
        let step_res = {
            // Declared FIRST -> drops LAST: covers BOTH `end_executor_release` and the single
            // normal-release shadow sort & flush inside the release allocation guard.
            let _alloc_scope = WholeReleaseAllocGuard::enter(&stats, false);
            let step_res = if core.core.adapter_release.is_some() {
                let end_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let _guard = ReleaseGuard::enter();
                    crate::rt_core::probe::mark!(driver_tail_enter);
                    let deferred_shutdown_can_read = state.deferred_shutdown_can_read(core);
                    let result = {
                        let _probe_tail_urgent_guard = crate::rt_core::probe::urgent_tx_guard!(
                            urgent_if,
                            stopped_this_release || progress.tripped()
                        );
                        driver_release::end_executor_release(
                            core, &mut engine, step_res.is_ok(), stopped_this_release || progress.tripped(),
                            deferred_shutdown_can_read, &control_stop, &mut || now_inst(),
                        )
                    };
                    crate::rt_core::probe::mark!(driver_tail_done);
                    if matches!(result, Ok(Ok(true))) && step_sample.is_some() && !progress.tripped() {
                        state.complete_deferred_commit_in_tail(core, &engine, now_inst());
                    }
                    result
                }));
                match end_res.and_then(|result| result) {
                    Ok(Ok(_)) => step_res,
                    Ok(Err(err)) => {
                        tracing::error!(error = %err, "RT driver post-output service failed");
                        use super::safe_hold::SafeHoldReason;
                        post_output_failure = Some(match err {
                            crate::driver::ArmDriverError::FeetechGoalMismatch(_) => SafeHoldReason::FeetechGoalMismatch,
                            _ => SafeHoldReason::TeardownWhileEnergized,
                        });
                        step_res
                    }
                    Err(err) => step_res.and(Err(err)),
                }
            } else {
                step_res
            };
            // Single shadow sort & flush point per release cycle (normal releases only, shared
            // <= 64 input and time-margin budget; zero flush on stop / E-stop / safe-hold / urgent
            // cycles), strictly inside BOTH `WholeReleaseAllocGuard` and `ReleaseGuard`.
            crate::rt_core::probe::mark!(
                slot_enter, core, step_res.is_err(), post_output_failure.is_some(),
                stopped_this_release, wake_shadow_urgent, step_release_flags,
                control_stop.load(Ordering::Acquire), progress.tripped(), step_shadow_window.is_none()
            );
            let _probe_shadow_ran = if step_res.is_ok()
                && post_output_failure.is_none()
                && !stopped_this_release
                && !wake_shadow_urgent
                && step_release_flags == 0
                && !control_stop.load(Ordering::Acquire)
                && !progress.tripped()
                && !core.sessions.is_safe_hold_requested()
                && !core.estop_state.is_latched()
            {
                if let Some((release_deadline, optional_margin)) = step_shadow_window {
                    let _shadow_guard = ReleaseGuard::enter();
                    let shadow_t0_ns = now_ns_fn();
                    let _ = core.flush_torque_shadow_if_budget_with_clock(
                        false,
                        now_inst,
                        release_deadline,
                        optional_margin,
                    );
                    step_shadow_flush_ns = now_ns_fn().saturating_sub(shadow_t0_ns);
                    true
                } else {
                    false
                }
            } else {
                false
            };
            crate::rt_core::probe::mark!(slot_done, core, _probe_shadow_ran);
            step_res
        };
        let tail_alloc_start = crate::diagnostics::alloc::snapshot_counts();
        #[cfg(test)]
        if let (Some(probe), Some(before), Some(after)) = (
            &state.hooks.after_release_ledger,
            before_tail,
            engine.last_release_budget(),
        ) {
            probe(before, after);
        }
        if let Some(delay) = state
            .hooks
            .post_publish_delay_once
            .as_ref()
            .and_then(|d| {
                if on_rt_control_thread() || in_rt_release() {
                    crate::rt_core::rt_gate::record_rt_lock_attempt();
                }
                d.lock().ok().and_then(|mut g| g.take())
            })
        {
            sleep_dur(delay);
        }
        let pre_diag_end_ns = now_ns_fn();
        let t1_pre_ring_ns = pre_diag_end_ns;
        let t0_step_return_ns = step_return_ns.unwrap_or(t1_pre_ring_ns);
        let post_cpu_start_ns = step_post_cpu_start_ns.unwrap_or(0);
        let pre_diag_release_ns = pre_diag_end_ns.saturating_sub(actual_ns);
        let stamped_release_us = crate::diagnostics::tick::ns_to_us_u32(pre_diag_release_ns);
        let mut diag_dropped_delta: u64 = 0;
        let pushed_sample = step_sample.is_some() || step_res.is_err();
        if pushed_sample {
            let mut sample = step_sample.unwrap_or(TickSample {
                tick_us: stamped_release_us,
                release_us: 0,
                wake_lateness_us,
                release_seq: step_num,
                safety_epoch: core.safety.epoch_id(),
                ..Default::default()
            });
            sample.release_us = stamped_release_us;
            let wake_tx = crate::diagnostics::tick::take_tx_metrics();
            sample.usage.merge_tx_metrics(wake_tx);
            if let Some(post_t0) = step_post_t0 {
                let post_us = crate::diagnostics::tick::us(
                    now_inst().saturating_duration_since(post_t0),
                );
                sample.post_us = post_us;
                sample.phases_us.post = post_us;
            }
            if diag_tx.push(sample).is_err() {
                diag_dropped_delta = 1;
            }
            let _ = engine.take_urgent_replies_flushed();
            let _ = engine.take_lifecycle_replies_flushed();
            let _ = engine.take_servo_closes_flushed();
            hub.wake();
        }
        let t2_post_ring_ns = now_ns_fn();
        // Positive-control tail probe (strictly AFTER `diag_tx.push` and `hub.wake()`);
        // `_tail_local` drops BEFORE tail allocations are recorded and completion is published.
        {
            let _tail_local = state.run_tail_alloc_probe(&state.hooks.inject_release_tail_once);
        }
        // Optional test tail-stall hook (strictly AFTER `diag_tx.push` + `hub.wake()` + tail probe,
        // BEFORE final timestamp, sample amendment, and completion seal).
        let post_stats_delay_ns = stats.post_stats_delay_once_ns.swap(0, Ordering::AcqRel);
        if post_stats_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(post_stats_delay_ns));
        }

        // Probe duration after diag push, dispatcher wake, B2 tail probe, and any post-push
        // delay. If duration grew past `stamped_release_us`, push one lock-free amendment on the
        // preallocated SPSC `diag_amend_tx` ring and wake the dispatcher BEFORE recording tail
        // allocations and taking the final release end timestamp inside the completion seal.
        let probe_release_us =
            crate::diagnostics::tick::ns_to_us_u32(now_ns_fn().saturating_sub(actual_ns));
        if pushed_sample && diag_dropped_delta == 0 && probe_release_us > stamped_release_us {
            if diag_amend_tx
                .push(DiagAmend {
                    release_seq: step_num,
                    release_us: probe_release_us,
                    post_overrun: None,
                })
                .is_err()
            {
                diag_dropped_delta = diag_dropped_delta.saturating_add(1);
            }
            hub.wake();
        }

        // Record ALL tail allocations (covering `post_publish_delay_once`, `diag_tx.push`,
        // `hub.wake()`, B2 tail probe + local drop, and `diag_amend_tx.push` + `hub.wake()`)
        // strictly BEFORE the final release end timestamp and completion publication.
        let tail_alloc_delta = crate::diagnostics::alloc::snapshot_counts().delta_since(tail_alloc_start);
        if tail_alloc_delta.total() > 0 {
            stats.release_allocs.record(tail_alloc_delta);
        }

        if state
            .hooks
            .panic_in_release_tail_once
            .as_ref()
            .is_some_and(|f| f.swap(false, Ordering::AcqRel))
        {
            panic!("injected panic in executor release tail");
        }

        // Optional test preemption hook strictly AFTER tail allocation accounting and BEFORE
        // the completion seal (exercises preemption after sample amendment / alloc accounting).
        let pre_seal_delay_ns = stats.pre_seal_delay_once_ns.swap(0, Ordering::AcqRel);
        if pre_seal_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(pre_seal_delay_ns));
        }

        // Overrun-only (> 15 ms) post-step breakdown (allocation-free): attach per-phase monotonic
        // marks + thread CPU time before the completion seal so readers waking on `releases_total`
        // observe it immediately, and update `seal_us` after the seal if nonzero or newly > 15 ms.
        let t3_pre_seal_ns = now_ns_fn();
        let pre_seal_release_ns = t3_pre_seal_ns.saturating_sub(actual_ns);
        let step_to_ring_us =
            crate::diagnostics::tick::ns_to_us_u32(t1_pre_ring_ns.saturating_sub(t0_step_return_ns));
        let wake_sleep_us = crate::diagnostics::tick::ns_to_us_u32(step_wake_sleep_ns);
        let wake_poll_us = crate::diagnostics::tick::ns_to_us_u32(step_wake_poll_ns);
        let shadow_flush_us = crate::diagnostics::tick::ns_to_us_u32(step_shadow_flush_ns);
        let ring_publish_us =
            crate::diagnostics::tick::ns_to_us_u32(t2_post_ring_ns.saturating_sub(t1_pre_ring_ns));
        let ring_to_seal_us =
            crate::diagnostics::tick::ns_to_us_u32(t3_pre_seal_ns.saturating_sub(t2_post_ring_ns));
        let mut pre_seal_overrun_cpu: Option<u32> = None;
        if pushed_sample
            && diag_dropped_delta == 0
            && pre_seal_release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS
        {
            let cpu_us = if step_post_cpu_start_ns.is_some() {
                crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                )
            } else {
                0
            };
            let pre_seal_rel_us = crate::diagnostics::tick::ns_to_us_u32(pre_seal_release_ns);
            let phases = PostOverrunPhasesUs {
                step_to_ring_us,
                wake_sleep_us,
                wake_poll_us,
                shadow_flush_us,
                ring_publish_us,
                ring_to_seal_us,
                seal_us: 0,
            };
            if diag_amend_tx
                .push(DiagAmend {
                    release_seq: step_num,
                    release_us: pre_seal_rel_us,
                    post_overrun: Some((phases, cpu_us)),
                })
                .is_err()
            {
                diag_dropped_delta = diag_dropped_delta.saturating_add(1);
            } else {
                pre_seal_overrun_cpu = Some(cpu_us);
            }
            hub.wake();
        }

        // PUBLISH COMPLETION STRICTLY LAST: single `stats_seq` Release seal atomically clears
        // `in_flight_start_mono_ns = 0`, samples the final release end timestamp STRICTLY AFTER
        // all release work and clearing the in-flight marker, computes overrun skips from that
        // exact timestamp, updates all breach/peak/skip/drop/marker counters, and publishes
        // `releases_total` + `stats_seq` last; `completed_releases` follows with Release ordering
        // for direct B2 alloc readers.
        #[allow(unused_variables)]
        let planned_before_overrun_ns = releases.next_ns();
        let (_seal_end_ns, release_ns) = stats.commit_release_outcome_with_clock(
            actual_ns,
            wake_lateness_ns,
            wake_skipped,
            diag_dropped_delta,
            &mut releases,
            now_ns_fn,
        );
        if pushed_sample
            && diag_dropped_delta == 0
            && release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS
        {
            let t4_post_seal_ns = now_ns_fn();
            let seal_us = crate::diagnostics::tick::ns_to_us_u32(
                t4_post_seal_ns.saturating_sub(t3_pre_seal_ns),
            );
            let cpu_us = if step_post_cpu_start_ns.is_some() {
                crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                )
            } else {
                0
            };
            if pre_seal_overrun_cpu.is_none()
                || seal_us > 0
                || pre_seal_overrun_cpu != Some(cpu_us)
            {
                let final_rel_us = crate::diagnostics::tick::ns_to_us_u32(
                    t4_post_seal_ns.saturating_sub(actual_ns),
                );
                let phases = PostOverrunPhasesUs {
                    step_to_ring_us,
                    wake_sleep_us,
                    wake_poll_us,
                    shadow_flush_us,
                    ring_publish_us,
                    ring_to_seal_us,
                    seal_us,
                };
                let _ = diag_amend_tx.push(DiagAmend {
                    release_seq: step_num,
                    release_us: final_rel_us,
                    post_overrun: Some((phases, cpu_us)),
                });
                hub.wake();
            }
        }
        stats.completed_releases.fetch_add(1, Ordering::Release);
        crate::rt_core::probe::mark!(
            finish_release,
            &mut probe_session,
            planned_before_overrun_ns,
            releases.next_ns(),
            releases.period_ns
        );
        progress.enter(Phase::Release);

        if let Err(err) = step_res {
            panicked = true;
            let _ = state.offload_reclaim_tx.push(OffloadReclaim::Probe(err));
            estop_state.request_safe_hold_entry();
            internal_fault_lane.latch_control_safe_hold_fence();
            tracing::error!("RT executor thread panicked during release; transitioning to SAFE-HOLD / teardown");
            break;
        } else {
            safe_hold_bufs.mirror_from_core(core);
            session_uncertain_safe_hold = core.sessions.take_safe_hold_requested();
            if post_output_failure.is_some() || session_uncertain_safe_hold || progress.tripped() {
                estop_state.request_safe_hold_entry();
                internal_fault_lane.latch_control_safe_hold_fence();
                break;
            }
            #[cfg(feature = "testing")]
            if let Some(hook) = state.hooks.after_release_fixture_setup.as_ref() {
                hook(core, now_inst());
            }
        }
    }

    // Loop-exit final accounting pass (normal shutdown): if the loop exited after a release
    // without entering a genuine sleep, account any scheduled deadlines crossed before shutdown.
    let exit_skips = if !panicked && ran_any_release && !stopped_cleanly {
        let sb = stop_bound_ns();
        releases.advance_overrun(if sb != 0 { sb } else { now_ns_fn() })
    } else {
        0
    };
    stats.finalize_loop_exit(exit_skips);

    // Wrap post-loop drain in `catch_unwind` so even a panic in teardown cleanup transitions an
    // energized driver cleanly into preallocated SAFE-HOLD (B5).
    let drain_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        core.revoke_sessions_on_stop(if panicked {
            "CONTROL_PANIC"
        } else if session_uncertain_safe_hold || post_output_failure.is_some() {
            "SAFE_HOLD"
        } else {
            "STOPPED"
        });
        core.revoke_recorder_for_teardown(if panicked {
            "CONTROL_PANIC"
        } else if session_uncertain_safe_hold || post_output_failure.is_some() {
            "SAFE_HOLD"
        } else {
            "SHUTDOWN"
        });
        state.drain_maintenance_stopped();
        state.drain_persistence_stopped(core);
        if !panicked {
            if !core.pending_estop_acks.is_empty()
                || engine.has_applied_urgent_stop_pending()
                || engine.has_pending_lifecycle_replies()
                || core.sessions.has_pending_terminals()
            {
                publish_gen += 1;
                let ts = core.now_timestamp();
                core.publish(ts, publish_gen);
            }
            // Flush session terminals strictly AFTER publishing the revoked service snapshot so
            // router consumers never observe a terminal ahead of `read_services`.
            let _ = core.flush_published_session_terminals();
            engine.drain_urgent_stops_stopped(true);
            engine.drain_conn_lifecycle_stopped(true);
            let _ = engine.flush_servo_closes(&mut *core);
            state.emit_estop_ack_if_advanced(core);
        } else {
            let _ = core.flush_published_session_terminals();
            engine.drain_urgent_stops_stopped(false);
            engine.drain_conn_lifecycle_stopped(false);
            state.retire_unpublished_estop_acks(core);
        }
        state.drain_estop_and_retired_stopped(core, now_inst());
        state.flush_pending_hold_error_for_shutdown(core);
        // Do NOT drain the shadow backlog on the control thread during stopped teardown.
    }));
    if let Err(err) = drain_res {
        panicked = true;
        let _ = state.offload_reclaim_tx.push(OffloadReclaim::Probe(err));
        estop_state.request_safe_hold_entry();
        internal_fault_lane.latch_control_safe_hold_fence();
    }
    }

    let safe_hold_bufs = safe_hold_bufs_slot
        .as_mut()
        .expect("safe_hold_bufs preallocated before exit");

    // Single authoritative owner writer release point (DRV-F1 / B1 / B2 / M5):
    // 1. Control panic with energized/unknown driver -> preallocated SAFE-HOLD (0 allocs, 0 locks).
    // 2. Deliberate `ProcessExit` (`emergency_disable_and_join`) -> bounded `DisableProtective { ProcessExit }`.
    // 3. Energized/disarmed `Handback` -> refresh live hold snapshot at boundary, `set_rt_mode(false)`,
    //    lock-free SPSC transfer of `Box<SupervisorInner>` (0 allocs, 0 frees); if timed out while
    //    energized -> retain exclusive driver in SAFE-HOLD!
    // 4. Current owner-confirmed disarmed (`driver.is_none() || shutdown_ready()`) -> clean drop.
    // 5. Ordinary stop / `Drop` while energized or unknown -> retain exclusive driver in SAFE-HOLD
    //    (NEVER disable torque away from rest and NEVER destroy an energized driver!).
    let req_kind = lifecycle.current_request();
    let writer_stalled = progress.tripped()
        && req_kind != LC_REQ_PROCESS_EXIT
        && !teardown_disable.requested.load(Ordering::Acquire);
    if session_uncertain_safe_hold || post_output_failure.is_some() || writer_stalled {
        if !core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            let reason = if session_uncertain_safe_hold {
                super::safe_hold::SafeHoldReason::SessionUncertainState
            } else {
                post_output_failure.unwrap_or(super::safe_hold::SafeHoldReason::TeardownWhileEnergized)
            };
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                reason,
            );
            return;
        }
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        if writer_stalled {
            lifecycle.safe_hold.mark_exited();
        }
        mark_control_exited(&exited, &control_exited_cv, &hub);
        return;
    }
    if panicked {
        if !core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                super::safe_hold::SafeHoldReason::ControlPanic,
            );
            return;
        }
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
        return;
    }

    if req_kind == LC_REQ_PROCESS_EXIT || teardown_disable.requested.load(Ordering::Acquire) {
        progress.enter(Phase::ProtectiveDisable);
        let explicit_dl = lifecycle
            .safe_hold
            .process_exit_requested()
            .then(|| lifecycle.safe_hold.process_exit_deadline())
            .or_else(|| lifecycle.teardown_deadline());
        // If the arm was never enabled / is already idle & disarmed, actively obtain read-only
        // `0xCC` disarm proof within a bounded share of the ProcessExit deadline so we confirm
        // physical disarm cleanly without sending unnecessary torque-off frames (and if any axis
        // replies enabled or silent, fall through to bounded `DisableProtective { ProcessExit }`).
        let core_ref = core_slot.as_deref_mut().expect("core owned");
        #[cfg(not(target_arch = "wasm32"))]
        let (pre_intent, pre_torqued, pre_stopped, pre_ts) = (
            core_ref.shadow_live_intent(),
            core_ref.is_torqued,
            core_ref.safety.state().is_stopped(),
            core_ref.cached_driver_clock_now(),
        );
        let idle_disarm_proven = if core_ref.eligible_for_readonly_disarm_proof() {
            let now = Instant::now();
            let base_dl = explicit_dl.unwrap_or_else(|| {
                now + state
                    .hooks
                    .panic_disable_timeout
                    .unwrap_or(crate::supervisor::PANIC_DISABLE_TIMEOUT)
            });
            let rem = base_dl.saturating_duration_since(now);
            let probe_dl = now + (rem / 2).min(crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW);
            core_is_confirmed_disarmed_or_probe_until(core_ref, probe_dl)
        } else {
            false
        };
        let outcome = if idle_disarm_proven {
            let outcome = crate::supervisor::PanicDisableOutcome::Confirmed;
            #[cfg(not(target_arch = "wasm32"))]
            core_ref.record_post_panic_disable_shadow_at(
                false,
                &outcome,
                pre_intent,
                pre_torqued,
                pre_stopped,
                pre_ts,
            );
            teardown_disable.set_outcome(outcome.clone());
            outcome
        } else {
            run_bounded_teardown_disable(
                core_ref,
                &teardown_disable,
                &exited,
                &control_exited_cv,
                &hub,
                &state.hooks,
                None,
                "RT executor emergency shutdown",
                "panic during emergency teardown disable",
                None,
                explicit_dl,
            )
        };
        finalize_process_exit_or_retain_safe_hold(
            core_slot,
            &outcome,
            safe_hold_bufs,
            &lifecycle,
            &exited,
            &control_exited_cv,
            &hub,
            &clock_hook,
            &control_stop,
        );
        return;
    }

    if req_kind == LC_REQ_HANDBACK {
        // Quiesce any active motion, verify receiver readiness + fresh hold coverage if energized,
        // restore legacy driver mode — ALL inside `catch_unwind` while keeping `core` in outer
        // ownership (B2/B4/B6).
        let has_live_receiver = lifecycle.handback_has_live_receiver();
        let prep_ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let core_ref = core_slot.as_deref_mut().expect("core owned");
            core_ref.revoke_recorder_for_teardown("HANDBACK");
            let disarmed = core_is_confirmed_disarmed(core_ref);
            if !disarmed
                && (!has_live_receiver || !core_ref.quiesce_motion_and_refresh_hold_for_handback())
            {
                return false;
            }
            if let Some(drv) = core_ref
                .driver
                .as_mut()
                .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
            {
                core_ref.torque_shadow.drain_from_driver(drv);
                drv.set_rt_mode(false);
            }
            // Off-control receiver (`handback.rs`) flushes the shadow backlog after ownership
            // transfer; do not drain an unbounded shadow backlog on the control thread here.
            if !core_is_confirmed_disarmed(core_ref)
                && (!has_live_receiver || !core_ref.quiesce_motion_and_refresh_hold_for_handback())
            {
                return false;
            }
            // Track "official file untouched" independently of `zero_check_persisting`: if the
            // official file was never touched (pre-activation staging or before official rename),
            // clear any GripperCalibration hold so Legacy never inherits a stranded hold (0 alloc).
            if state.persist_official_untouched.swap(false, Ordering::AcqRel) {
                core_ref
                    .core
                    .config_mut()
                    .clear_orphaned_staged_hold(ConfigDomain::GripperCalibration);
            }
            if let Some(action_id) = core_ref.zero_check_persisting.take() {
                // `armd-persist` is stopping with this executor; do not hand back a running
                // action or `zero_check_persisting` marker that Legacy cannot settle (0 alloc).
                if let Some(a) = core_ref
                    .last_action
                    .as_mut()
                    .filter(|a| a.id == action_id && a.is_running())
                {
                    a.durability_confirmed = Some(false);
                }
                let _ = core_ref.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    "Executor handed back before gripper calibration persistence completed; disk persistence is unconfirmed",
                    None,
                    None,
                );
                ControlState::settle_zero_check_session_on_persist_end(
                    core_ref,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    Instant::now(),
                );
            }
            core_ref.rt_executor_owned = false;
            let _ = core_ref.jog_gen_now();
            core_ref.fence_stale_model_target();
            core_ref.core.hub().kin_model().publish_active_kin_hash(0);
            core_ref.publish_hooks.before_publish = None;
            core_ref.safety.set_off_thread_reclaim(false);
            true
        }));
        let commit_ok = match prep_ok {
            Ok(true) if progress.pause_for_handback() => {
                let taken = core_slot.take().expect("core owned for handback");
                match lifecycle.try_commit_handback(taken) {
                    Ok(()) => true,
                    Err(returned_core) => {
                        *core_slot = Some(returned_core);
                        false
                    }
                }
            }
            Ok(_) => {
                lifecycle.abort_handback_to_safe_hold();
                false
            }
            Err(err) => {
                push_offload_no_rt_free(&mut state.offload_reclaim_tx, OffloadReclaim::Probe(err));
                lifecycle.abort_handback_to_safe_hold();
                false
            }
        };
        if commit_ok {
            // Sole ownership transferred off-control with 0 allocs, 0 frees, 0 locks (B1/B8)!
            mark_control_exited(&exited, &control_exited_cv, &hub);
            return;
        }
        // Handback timed out / aborted / superseded by ProcessExit: restore RT mode inside
        // `catch_unwind` and either execute ProcessExit disable or retain driver in SAFE-HOLD.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let core_ref = core_slot.as_deref_mut().expect("core retained after handback abort");
            if let Some(drv) = core_ref
                .driver
                .as_mut()
                .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
            {
                drv.set_rt_mode(true);
            }
            core_ref.rt_executor_owned = true;
            core_ref.recompute_active_kin_hash();
            let _ = core_ref.jog_gen_now();
        }));
        if lifecycle.current_request() >= LC_REQ_PROCESS_EXIT
            || teardown_disable.requested.load(Ordering::Acquire)
        {
            let explicit_dl = lifecycle
                .safe_hold
                .process_exit_requested()
                .then(|| lifecycle.safe_hold.process_exit_deadline());
            let outcome = run_bounded_teardown_disable(
                core_slot.as_deref_mut().expect("core owned"),
                &teardown_disable,
                &exited,
                &control_exited_cv,
                &hub,
                &state.hooks,
                None,
                "RT executor process-exit disable after handback race",
                "panic during process-exit disable after handback race",
                None,
                explicit_dl,
            );
            finalize_process_exit_or_retain_safe_hold(
                core_slot,
                &outcome,
                safe_hold_bufs,
                &lifecycle,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
            );
        } else if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
            if let Some(mut c) = core_slot.take() {
                c.shutdown_committed = true;
                drop(c);
            }
            mark_control_exited(&exited, &control_exited_cv, &hub);
        } else {
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                super::safe_hold::SafeHoldReason::HandbackStalled,
            );
        }
        return;
    }

    let teardown_deadline = lifecycle.teardown_deadline().unwrap_or_else(|| {
        Instant::now() + crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW
    });
    if core_is_confirmed_disarmed_or_probe_until(
        core_slot.as_deref_mut().expect("core owned"),
        teardown_deadline,
    ) {
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        mark_control_exited(&exited, &control_exited_cv, &hub);
    } else {
        run_executor_safe_hold(
            core_slot,
            safe_hold_bufs,
            &lifecycle,
            &teardown_disable,
            &state.hooks,
            &estop_state,
            &internal_fault_lane,
            &exited,
            &control_exited_cv,
            &hub,
            &clock_hook,
            &control_stop,
            super::safe_hold::SafeHoldReason::TeardownWhileEnergized,
        );
    }
}
