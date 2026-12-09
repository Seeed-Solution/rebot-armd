
/// Item 2 + Item 4: profile `tx_budget_ms` and `tx_stall_ticks` validation and `damiao_tx_budget()`.
#[test]
fn profile_tx_budget_and_stall_ticks_validation() {
    let dm = ArmConfig::rebot_dm();
    assert_eq!(dm.tx_budget_ms, Some(10));
    assert_eq!(dm.resolved_tx_budget_ms(), 10);
    assert_eq!(dm.min_tx_stall_ticks(), 4);
    assert_eq!(dm.resolved_tx_stall_ticks(), 4);
    let b = dm.damiao_tx_budget();
    assert_eq!(b.max_duration, DAMIAO_TX_MAX_DURATION);
    assert_eq!(b.max_duration, ms(10));
    assert_eq!(b.max_frames, DAMIAO_TX_MAX_FRAMES);
    assert_eq!(b.frame_max_age, DAMIAO_TX_FRAME_MAX_AGE);

    let mut cfg = ArmConfig::rebot_dm();
    cfg.tx_budget_ms = Some(0);
    assert!(cfg.validate().is_err(), "tx_budget_ms = 0 must be rejected");
    cfg.tx_budget_ms = Some(11); // > period/2 (10 ms) at 50 Hz
    assert!(cfg.validate().is_err(), "tx_budget_ms > period/2 (11 ms at 50 Hz) must be rejected");
    cfg.tx_budget_ms = Some(10); // == period/2 (10 ms) at 50 Hz
    assert!(cfg.validate().is_ok(), "tx_budget_ms = period/2 (10 ms at 50 Hz) must pass");
    cfg.control_frequency_hz = 200; // 5 ms period -> period/2 = 2 ms
    cfg.tx_budget_ms = None; // omitted default (10 ms) exceeds period/2 -> must be rejected!
    assert!(cfg.validate().is_err(), "200 Hz profile omitting tx_budget_ms (effective 10 ms > 2 ms) must be rejected");
    cfg.tx_budget_ms = Some(10);
    assert!(cfg.validate().is_err(), "200 Hz profile with explicit tx_budget_ms = 10 must be rejected");
    cfg.tx_budget_ms = Some(3);
    assert!(cfg.validate().is_err(), "200 Hz profile with tx_budget_ms = 3 (> period/2 = 2 ms) must be rejected");
    cfg.tx_budget_ms = Some(2);
    assert!(cfg.validate().is_ok(), "200 Hz profile with tx_budget_ms = 2 (== period/2) must pass");
    assert_eq!(cfg.damiao_tx_budget().max_duration, ms(2));
    cfg.control_frequency_hz = 1000; // 1 ms period -> period/2 = 0 ms -> rejected
    cfg.tx_budget_ms = Some(1);
    assert!(cfg.validate().is_err(), "1000 Hz profile (period/2 < 1 ms) must be rejected");
    cfg.control_frequency_hz = 10; cfg.resting_pose = None; // 100 ms period, period/2 = 50 ms, still capped by 45 ms frame max age
    cfg.tx_budget_ms = Some(46);
    assert!(cfg.validate().is_err(), "tx_budget_ms > 45 ms must be rejected");
    cfg.tx_budget_ms = Some(45);
    assert!(cfg.validate().is_ok());
    assert_eq!(cfg.damiao_tx_budget().max_duration, ms(45));
    cfg.tx_frame_max_age_ms = Some(48);
    cfg.tx_budget_ms = Some(48);
    cfg.validate().unwrap();
    cfg.tx_budget_ms = Some(49);
    assert!(cfg.validate().is_err());

    let mut cfg2 = ArmConfig::rebot_dm();
    for bad in [0, 1, 2, 3] {
        cfg2.tx_stall_ticks = Some(bad);
        let err = cfg2.validate().unwrap_err();
        assert!(
            err.contains("tx_stall_ticks") && err.contains(">= 4"),
            "50 Hz tx_stall_ticks={bad} must be rejected with clear error, got: {err}"
        );
    }
    cfg2.tx_stall_ticks = Some(4);
    assert!(cfg2.validate().is_ok());
    assert_eq!(cfg2.resolved_tx_stall_ticks(), 4);
    cfg2.tx_stall_ticks = Some(7);
    assert!(cfg2.validate().is_ok());
    assert_eq!(cfg2.resolved_tx_stall_ticks(), 7);

    cfg2.tx_stall_ticks = None;
    cfg2.control_frequency_hz = 100; // period 10 ms -> ceil(45/10) + 1 = 6
    cfg2.tx_budget_ms = Some(5);
    assert_eq!(cfg2.min_tx_stall_ticks(), 6);
    assert_eq!(cfg2.resolved_tx_stall_ticks(), 6);
    cfg2.tx_stall_ticks = Some(5);
    assert!(cfg2.validate().is_err(), "100 Hz tx_stall_ticks = 5 (< 6) must be rejected");
    cfg2.tx_stall_ticks = Some(6);
    assert!(cfg2.validate().is_ok());

    cfg2.tx_stall_ticks = None;
    cfg2.control_frequency_hz = 25; // period 40 ms -> ceil(45/40) + 1 = 3
    cfg2.tx_budget_ms = Some(10);
    assert_eq!(cfg2.min_tx_stall_ticks(), 3);
    assert_eq!(cfg2.resolved_tx_stall_ticks(), 3);
    cfg2.tx_stall_ticks = Some(2);
    assert!(cfg2.validate().is_err(), "25 Hz tx_stall_ticks = 2 (< 3) must be rejected");
    cfg2.tx_stall_ticks = Some(3);
    assert!(cfg2.validate().is_ok());

    cfg2.tx_stall_ticks = None;
    cfg2.control_frequency_hz = 10; cfg2.resting_pose = None; // period 100 ms -> ceil(45/100) + 1 = 2
    cfg2.tx_budget_ms = Some(10);
    assert_eq!(cfg2.min_tx_stall_ticks(), 2);
    assert_eq!(cfg2.resolved_tx_stall_ticks(), 2);
    cfg2.tx_stall_ticks = Some(1);
    let err_10hz = cfg2.validate().unwrap_err();
    assert!(
        err_10hz.contains("tx_stall_ticks") && err_10hz.contains(">= 2") && err_10hz.contains("10 Hz"),
        "10 Hz tx_stall_ticks = 1 must be rejected with clear error, got: {err_10hz}"
    );
    cfg2.tx_stall_ticks = Some(2);
    assert!(cfg2.validate().is_ok());
}

#[test]
fn profile_tx_frame_max_age() {
    let mut cfg = ArmConfig::rebot_dm();
    assert_eq!(cfg.control_frequency_hz, 50);
    assert_eq!(cfg.tx_frame_max_age_ms, None);
    assert_eq!(cfg.damiao_tx_budget().frame_max_age, ms(45));
    assert_eq!(cfg.min_tx_stall_ticks(), 4);

    cfg.control_frequency_hz = 40;
    cfg.tx_frame_max_age_ms = Some(120);
    cfg.validate().unwrap();
    assert_eq!(cfg.damiao_tx_budget().frame_max_age, ms(120));
    assert_eq!(cfg.min_tx_stall_ticks(), 6);

    for age_ms in [44, 501] {
        cfg.tx_frame_max_age_ms = Some(age_ms);
        let err = cfg.validate().unwrap_err();
        assert!(err.contains("tx_frame_max_age_ms"), "{err}");
    }
}

/// B3 + TX-realhw integration: `FaultKind::CanTxStalled` latched via `SafetyManager::latch`
/// enforces its `clear_check` rule on both Legacy and RT Executor owners — refusing while the
/// driver's TX queue has pending frames or feedback is stale, and clearing once drained + fresh.
#[test]
fn dual_owner_can_tx_stalled_clear_check_requires_drained_tx_queue_and_fresh_feedback() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new(owner, base_cfg(), None);
        rig.bus.with(|s| s.tx_enobufs = true);
        // Drive 4 stalled ticks (80 ms > 45 ms) to latch FaultKind::CanTxStalled via SafetyManager::latch.
        for _ in 0..4 {
            rig.step();
        }
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled));
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
        // Run one stopped tick while still backpressured so pending_hold_tx is non-empty.
        rig.step();
        assert!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_tx_len_total() > 0,
            "{owner:?}: expected pending hold TX frames while bus is backpressured"
        );

        // 1. Fresh feedback, but TX queue NOT drained -> MUST refuse with TxQueueNotDrained!
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(
                    err.contains("CAN TX queue still has pending frames"),
                    "{owner:?}: expected TxQueueNotDrained refusal, got: {err}"
                );
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::TxQueueNotDrained),
                    "{owner:?}: expected bounded TxQueueNotDrained refusal"
                );
            }
        }
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled));

        // 2. Bus recovers and drains pending hold TX on next tick, then advance clock past 250 ms
        //    without new feedback -> drained queue, stale feedback -> MUST refuse with FreshFeedbackRequired!
        rig.bus.with(|s| s.tx_enobufs = false);
        rig.step();
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_tx_len_total(),
            0,
            "{owner:?}: expected TX queue drained after bus recovery step"
        );
        rig.bus.with(|s| {
            s.immediate_replies = false;
            s.rx.clear();
        });
        rig.clock.advance(ms(400));
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(
                    err.contains("Fresh feedback is required"),
                    "{owner:?}: expected FreshFeedbackRequired refusal, got: {err}"
                );
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::FreshFeedbackRequired),
                    "{owner:?}: expected bounded FreshFeedbackRequired refusal"
                );
            }
        }

        // 3. Push fresh feedback + drained TX queue -> clear_fault succeeds and resets latched kinds!
        rig.step();
        rig.clear_fault_and_enable();
        assert_eq!(rig.inner().safety.latched_fault_kinds(), 0);
    }
}

/// Round-2 Item 1:
/// The TX start-cutoff is bounded by `min(first_tx + tx_budget, release_deadline - margin)` on
/// BOTH owners (Legacy and RT Executor), driven from ONE shared clock:
/// 1. Executor `ReleaseFixture` and `FakeBus`/`DamiaoArmDriver` share the exact same clock instance.
/// 2. When output starts late in a 20 ms release (+15 ms, with 10 ms `tx_budget_ms` and 2 ms
///    publish margin), TX stops at `release_deadline - 2 ms` (+18 ms, sending only 3 of 7 frames at
///    1 ms/frame) instead of running past the release, carries over the remaining 4 frames, and
///    completes them cleanly on the next release with 0 faults.
/// 3. When output starts at/past `release_deadline - 2 ms` (+19 ms), 0 frames start in that
///    release and all 7 frames carry over cleanly to the next release.
#[test]
fn dual_owner_late_output_start_stops_tx_at_release_deadline_and_carries_over() {
    assert_eq!(DAMIAO_TX_RELEASE_PUBLISH_MARGIN, ms(2));
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new(owner, base_cfg(), None);
        if let RigOwner::Executor { fx, .. } = &rig.owner {
            assert_eq!(fx.now(), rig.clock.now(), "executor and driver must share one clock");
            rig.clock.advance(ms(5));
            assert_eq!(fx.now(), rig.clock.now(), "advancing shared clock must advance executor clock identically");
        }

        // Part A: Output starts 15 ms into a 20 ms release (tx_budget = 10 ms, publish margin = 2 ms).
        // Effective cutoff is min(15 + 10, 20 - 2) = 18 ms -> at 1 ms/frame, exactly 3 frames start
        // (at 15, 16, 17 ms -> ending at 18 ms), and the remaining 4 frames carry over.
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.tx_step = ms(1);
            s.tx_spike_every = 0;
            s.tx_spike_step = Duration::ZERO;
            s.push_all_feedback();
        });
        let release_start = rig.clock.now();
        let release_deadline = release_start + ms(20);
        let cutoff = release_deadline - DAMIAO_TX_RELEASE_PUBLISH_MARGIN;
        let tx_end_observed: std::time::Instant;
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                rig.clock.advance(ms(15));
                inner.tick_with_release_deadline(DT, rig.clock.now(), release_deadline);
                tx_end_observed = rig.clock.now();
                rig.clock.advance(release_deadline.saturating_duration_since(rig.clock.now()));
            }
            RigOwner::Executor { fx, .. } => {
                let late_clock = rig.clock.clone();
                let armed = Arc::new(std::sync::atomic::AtomicBool::new(true));
                let armed_cb = Arc::clone(&armed);
                fx.on_checkpoint(move |cp| {
                    if cp == Checkpoint::BeforeOutput && armed_cb.swap(false, Ordering::SeqCst) {
                        late_clock.advance(ms(15));
                    }
                });
                fx.dt = DT;
                // Record the exact clock after `advance_output` via bus tx timestamping:
                // 3 frames × 1 ms starting at +15 ms finishes at +18 ms (never past cutoff).
                fx.step();
                // Re-clear hook for subsequent releases.
                fx.on_checkpoint(|_| {});
                tx_end_observed = release_start + ms(15) + ms(rig.bus.tx_log().len() as u64);
                assert_eq!(fx.now(), release_deadline, "Executor release must end cleanly on release_deadline");
            }
        }
        let sent_late = rig.bus.tx_log();
        assert_eq!(
            sent_late.len(),
            3,
            "{owner:?}: late output start (+15 ms in 20 ms release, 2 ms margin) must stop after 3 frames, sent {:?}",
            sent_late.iter().map(|f| f.id).collect::<Vec<_>>()
        );
        assert!(
            tx_end_observed <= cutoff,
            "{owner:?}: TX must stop at release_deadline - margin ({cutoff:?}), observed {tx_end_observed:?}"
        );
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            4,
            "{owner:?}: remaining 4 frames must carry over in pending_tx"
        );
        assert!(rig.inner().safety.state().is_operational(), "{owner:?}: single late release must not fault");

        // Next on-time release drains all 4 carried-over frames + fresh batch cleanly!
        rig.bus.clear_log();
        rig.bus.with(|s| s.tx_step = Duration::ZERO);
        rig.step();
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            0,
            "{owner:?}: next on-time release must drain carried-over frames"
        );
        assert!(rig.inner().safety.state().is_operational(), "{owner:?}: recovery release must stay operational");

        // Part B: Output starts at +19 ms (past release_deadline - 2 ms = +18 ms) ->
        // 0 frames start in that release, all 7 frames carry over, next release drains all 7 cleanly.
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.tx_step = ms(1);
            s.push_all_feedback();
        });
        let release2_start = rig.clock.now();
        let release2_deadline = release2_start + ms(20);
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                rig.clock.advance(ms(19));
                inner.tick_with_release_deadline(DT, rig.clock.now(), release2_deadline);
                rig.clock.advance(release2_deadline.saturating_duration_since(rig.clock.now()));
            }
            RigOwner::Executor { fx, .. } => {
                let late_clock = rig.clock.clone();
                let armed = Arc::new(std::sync::atomic::AtomicBool::new(true));
                let armed_cb = Arc::clone(&armed);
                fx.on_checkpoint(move |cp| {
                    if cp == Checkpoint::BeforeOutput && armed_cb.swap(false, Ordering::SeqCst) {
                        late_clock.advance(ms(19));
                    }
                });
                fx.dt = DT;
                fx.step();
                fx.on_checkpoint(|_| {});
            }
        }
        assert_eq!(
            rig.bus.tx_log().len(),
            0,
            "{owner:?}: output starting past release_deadline - margin must transmit 0 frames"
        );
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            7,
            "{owner:?}: all 7 frames must carry over when output starts past TX cutoff"
        );
        assert!(rig.inner().safety.state().is_operational());

        rig.bus.clear_log();
        rig.bus.with(|s| s.tx_step = Duration::ZERO);
        rig.step();
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            0
        );
        assert_eq!(rig.bus.tx_log().len(), 7);
        assert!(rig.inner().safety.state().is_operational());
    }
}

/// Round-2 Item 2:
/// `CAN_TX_STALLED` clear MUST prove that TX works on BOTH owners (Legacy and RT Executor):
/// 1. Right after latching `CAN_TX_STALLED`, pending motion frames were discarded (empty software
///    queue) and feedback is fresh, yet `ENOBUFS` persists -> clear MUST be refused.
/// 2. When `ENOBUFS` clears, a `0xCC` refresh/status probe is transmitted with no backpressure or
///    error, but without post-probe feedback (`immediate_replies = false`) -> clear MUST be
///    refused with `TxProbeFeedbackRequired`.
/// 3. If `ENOBUFS` returns after a probe was sent, the probe is invalidated and clear is refused.
/// 4. When `ENOBUFS` is gone and fresh feedback arrives strictly after the probe -> clear passes
///    to `Idle` and re-enable succeeds.
#[test]
fn dual_owner_can_tx_stalled_clear_requires_tx_probe_and_post_probe_feedback() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new(owner, base_cfg(), None);
        rig.bus.with(|s| s.tx_enobufs = true);
        for _ in 0..8 {
            rig.step();
            if rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled) {
                break;
            }
        }
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled));
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
        let latched_epoch = rig.inner().safety.epoch_id();

        // Stall handler discarded pending motion frames -> software queue is empty right now,
        // and feedback from the latching tick is fresh, while ENOBUFS still persists!
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_tx_len_total(),
            0,
            "{owner:?}: software TX queue is empty immediately after stall latch"
        );

        // 1. ENOBUFS persists on empty queue + fresh feedback -> clear MUST be refused!
        rig.bus.clear_log();
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(
                    err.contains("ENOBUFS") || err.contains("Transmit queue full"),
                    "{owner:?}: expected ENOBUFS refusal while TX is still failing, got: {err}"
                );
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert!(
                    matches!(
                        err,
                        armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::DriverError(_))
                    ),
                    "{owner:?}: expected bounded DriverError(ENOBUFS) refusal, got: {err:?}"
                );
                assert!(
                    err.to_string().contains("ENOBUFS"),
                    "{owner:?}: expected ENOBUFS in refusal text, got: {err}"
                );
            }
        }
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled));
        assert_eq!(rig.inner().safety.epoch_id(), latched_epoch);

        // 2. ENOBUFS gone, but NO feedback reply arrives after the probe (motor 0 silent):
        //    probe transmits a 0xCC refresh frame (0x7FF) cleanly, yet clear MUST be refused with
        //    TxProbeFeedbackRequired until fresh feedback arrives strictly after that probe.
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.tx_enobufs = false;
            s.motors[0].silent = true;
        });
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(
                    err.contains("CAN TX probe sent; wait for fresh feedback received after the probe"),
                    "{owner:?}: expected TxProbeFeedbackRequired refusal, got: {err}"
                );
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::TxProbeFeedbackRequired),
                    "{owner:?}: expected bounded TxProbeFeedbackRequired refusal"
                );
            }
        }
        let probe_frames = rig.bus.tx_log();
        assert!(
            probe_frames.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "{owner:?}: expected 0xCC refresh probe frame on 0x7FF, got: {probe_frames:?}"
        );
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled));

        // 3. If ENOBUFS returns on a subsequent tick, the earlier pending probe is invalidated and
        //    clearing (even after discarding pending frames with fresh feedback) is refused again.
        rig.bus.with(|s| {
            s.motors[0].silent = false;
            s.tx_enobufs = true;
        });
        rig.step(); // stopped-hold hits ENOBUFS -> invalidates probe
        rig.inner_mut().driver.as_mut().unwrap().write().unwrap().tx_mut().discard_pending_tx();
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(err.contains("ENOBUFS"), "{owner:?}: expected ENOBUFS after probe invalidation, got: {err}");
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert!(err.to_string().contains("ENOBUFS"), "{owner:?}: expected ENOBUFS, got: {err}");
            }
        }

        // 4. ENOBUFS gone + replies active -> probe transmits cleanly, fresh feedback arrives
        //    strictly after the post-write empty boundary, clear_fault passes to Idle and re-enable succeeds!
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.tx_enobufs = false;
            s.motors[0].silent = false;
            s.immediate_replies = false;
        });
        rig.step();
        rig.clear_fault_and_enable();
        assert_eq!(rig.inner().safety.latched_fault_kinds(), 0);
        assert!(rig.inner().safety.state().is_operational());
    }
}

#[test]
fn dual_owner_clear_fault_probe_survives_idle_stopped_ticks() {
    let clear_fault = |rig: &mut DualRig| {
        let deadline = rig.clock.now() + ms(200);
        match &mut rig.owner {
            RigOwner::Executor { fx, .. } => fx.core.clear_fault_executor(deadline),
            RigOwner::Legacy(inner) => inner.clear_fault(),
        }
    };
    let probe_confirmed = |rig: &DualRig| {
        rig.inner().driver.as_ref().unwrap().read().unwrap().tx().tx_probe_confirmed()
    };

    for owner in [Owner::Executor, Owner::Legacy] {
        for enobufs in [false, true] {
            let mut rig = DualRig::new(owner, base_cfg(), None);
            rig.bus.with(|s| s.immediate_replies = true);
            rig.inner_mut().disable_torque().unwrap();
            for _ in 0..12 {
                if !rig.inner().disable_pending {
                    break;
                }
                rig.step();
            }
            assert!(!rig.inner().disable_pending, "{owner:?}: torque disable must be confirmed");
            let stopped = rig.inner().safety.stopped_flag();
            rig.inner_mut().driver.as_mut().unwrap().write().unwrap().set_abort_flag(stopped);
            rig.inner_mut().safety.trigger_fault_coded(FaultCode::CanTxStalled, FaultReason::CanTxStalled);

            // The immediate reply is drained at the probe's post-write boundary.
            let err = clear_fault(&mut rig).unwrap_err();
            assert!(err.to_string().contains("CAN TX probe sent"), "{owner:?}: {err}");
            assert!(!probe_confirmed(&rig));

            // Only the round-robin status polls supply feedback during the cockpit's 260 ms wait.
            rig.bus.clear_log();
            for _ in 0..13 {
                rig.step_dt(DT, false);
            }
            let frames = rig.bus.tx_log();
            assert!(frames.iter().all(|f| f.id == 0x7FF && f.data[2] == 0xCC), "{owner:?}: {frames:?}");
            for motor in 1..=7 {
                assert!(frames.iter().any(|f| f.data[0] == motor), "{owner:?}: missing refresh for motor {motor}");
            }
            assert!(probe_confirmed(&rig), "{owner:?}: refresh feedback must confirm the original probe");

            if enobufs {
                rig.bus.with(|s| s.tx_enobufs = true);
                rig.step_dt(DT, false);
                assert!(!probe_confirmed(&rig), "{owner:?}: ENOBUFS must invalidate the confirmed probe");
                let err = clear_fault(&mut rig).unwrap_err();
                assert!(err.to_string().contains("ENOBUFS"), "{owner:?}: {err}");
                assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
            } else {
                assert_eq!(clear_fault(&mut rig).unwrap(), SafetyState::Idle, "{owner:?}");
            }
        }
    }
}

#[test]
fn dual_owner_clear_fault_probe_survives_torqued_hold_ticks() {
    use armd::driver::EnableState;
    use armd::safety::ClearRefusal;
    use armd::transport::CanFrame;

    let is_j1_probe = |f: &CanFrame| f.id == 0x7FF && f.data[..3] == [1, 0, 0xCC];
    let clear_fault = |rig: &mut DualRig| {
        let deadline = rig.clock.now() + ms(200);
        match &mut rig.owner {
            RigOwner::Legacy(inner) => inner.clear_fault(),
            RigOwner::Executor { fx, .. } => fx.core.clear_fault_executor(deadline),
        }
    };
    let assert_torqued = |rig: &DualRig| {
        assert!(rig.inner().is_torqued);
        let drv = rig.inner().driver.as_ref().unwrap().read().unwrap();
        assert_eq!(drv.enable_state(), EnableState::Enabled);
    };
    let probe_confirmed = |rig: &DualRig| {
        rig.inner().driver.as_ref().unwrap().read().unwrap().tx().tx_probe_confirmed()
    };

    for owner in [Owner::Legacy, Owner::Executor] {
        for hold_enobufs in [false, true] {
            let mut rig = DualRig::new(owner, base_cfg(), None);
            let stopped = rig.inner().safety.stopped_flag();
            rig.inner_mut().driver.as_mut().unwrap().write().unwrap().set_abort_flag(stopped);
            rig.bus.with(|s| {
                s.immediate_replies = true;
                s.tx_enobufs = true;
            });
            for _ in 0..rig.inner().config.resolved_tx_stall_ticks() {
                rig.step();
            }
            assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled), "{owner:?}");
            assert_torqued(&rig);

            rig.bus.with(|s| s.tx_enobufs = false);
            rig.step();
            rig.bus.clear_log();
            let need_feedback = Err(ClearRefusal::TxProbeFeedbackRequired.into_safety_error());
            assert_eq!(clear_fault(&mut rig), need_feedback, "{owner:?}");
            assert!(rig.bus.tx_log().iter().any(is_j1_probe), "{owner:?}: missing J1 probe");
            assert!(!probe_confirmed(&rig));

            // Let the hold frames themselves elicit fresh feedback after the probe's RX boundary.
            for _ in 0..3 {
                rig.bus.clear_log();
                rig.step_dt(DT, false);
                assert!(rig.bus.tx_log().iter().any(|f| f.id == 0x101), "{owner:?}: missing J1 hold");
                assert_torqued(&rig);
            }
            assert!(probe_confirmed(&rig), "{owner:?}: J1 feedback must confirm the original probe");

            if hold_enobufs {
                // Fail only the J1 hold write so a status poll cannot invalidate the probe first.
                rig.bus.with(|s| s.backpressure_tx_ids.push(0x101));
                rig.step_dt(DT, false);
                assert!(!probe_confirmed(&rig));
                rig.bus.with(|s| s.backpressure_tx_ids.clear());
                rig.step_dt(DT, false);
                // Even with the queue drained and feedback fresh, a new probe must be sent.
                rig.bus.clear_log();
                assert_eq!(clear_fault(&mut rig), need_feedback, "{owner:?}");
                assert!(rig.bus.tx_log().iter().any(is_j1_probe), "{owner:?}: missing replacement probe");
                assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
            } else {
                assert_eq!(clear_fault(&mut rig), Ok(SafetyState::Idle), "{owner:?}");
            }
            assert_torqued(&rig);
        }
    }
}

/// Round-2 Item 3:
/// At 10 Hz (period = 100 ms), `min_tx_stall_ticks() == default == ceil(45/100) + 1 = 2`:
/// - `tx_stall_ticks = 1` is rejected at profile load (`validate()`).
/// - A single deferral does NOT latch `CAN_TX_STALLED` on either Legacy or RT Executor.
/// - A sustained deferral latches `CAN_TX_STALLED` on both owners (both under the 45 ms age limit
///   and under the `N = 2` consecutive-tick threshold).
#[test]
fn dual_owner_10hz_single_deferral_does_not_latch_sustained_does() {
    let mut check_cfg = base_cfg();
    check_cfg.control_frequency_hz = 10; check_cfg.resting_pose = None;
    check_cfg.tx_stall_ticks = Some(1);
    assert!(
        check_cfg.validate().is_err(),
        "10 Hz profile with tx_stall_ticks = 1 must be rejected at profile load"
    );
    check_cfg.tx_stall_ticks = None;
    assert!(check_cfg.validate().is_ok());
    assert_eq!(check_cfg.resolved_tx_stall_ticks(), 2);

    const DT_10HZ: f64 = 0.1;
    for owner in [Owner::Legacy, Owner::Executor] {
        // (a) Standard 10 Hz with default 45 ms frame_max_age:
        //     Tick 1 deferral (age 0 ms, streak 1 < 2) MUST NOT latch;
        //     Tick 2 sustained deferral MUST latch CAN_TX_STALLED.
        let mut cfg = base_cfg();
        cfg.control_frequency_hz = 10; cfg.resting_pose = None;
        cfg.tx_stall_ticks = None;
        let mut rig = DualRig::new(owner, cfg, None);
        rig.bus.with(|s| s.tx_enobufs = true);

        rig.step_dt(DT_10HZ, true);
        assert!(
            rig.inner().safety.state().is_operational(),
            "{owner:?}: single deferral at 10 Hz must NOT latch CAN_TX_STALLED: {:?}",
            rig.inner().safety.fault()
        );
        assert_eq!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            7,
            "{owner:?}: deferred frames should remain queued after single 10 Hz deferral"
        );

        rig.step_dt(DT_10HZ, true);
        assert_eq!(
            *rig.inner().safety.state(),
            SafetyState::Fault(FaultReason::CanTxStalled),
            "{owner:?}: sustained deferral at 10 Hz must latch CAN_TX_STALLED"
        );
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));

        // (b) Isolate consecutive-tick threshold N = 2 at 10 Hz (frame_max_age = 150 ms > 100 ms
        //     period): single deferral recovers cleanly on next tick; two consecutive deferrals
        //     latch CAN_TX_STALLED on exact tick 2 ("2 consecutive ticks").
        let mut cfg_streak = base_cfg();
        cfg_streak.control_frequency_hz = 10; cfg_streak.resting_pose = None;
        cfg_streak.tx_stall_ticks = None;
        let mut rig_s = DualRig::new(
            owner,
            cfg_streak,
            Some(TxBudget {
                max_frames: DAMIAO_TX_MAX_FRAMES,
                max_duration: ms(10),
                frame_max_age: ms(150),
            }),
        );
        // Single transient deferral followed by recovery -> stays operational with 0 faults!
        rig_s.bus.with(|s| s.tx_enobufs = true);
        rig_s.step_dt(DT_10HZ, true);
        assert!(
            rig_s.inner().safety.state().is_operational(),
            "{owner:?}: single transient deferral at 10 Hz must stay operational"
        );
        rig_s.bus.with(|s| s.tx_enobufs = false);
        rig_s.step_dt(DT_10HZ, true);
        assert!(
            rig_s.inner().safety.state().is_operational(),
            "{owner:?}: recovery tick after single 10 Hz deferral must stay operational"
        );
        assert_eq!(
            rig_s.inner().driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(),
            0
        );

        // Sustained 2-tick deferral -> tick 1 stays operational, tick 2 latches CAN_TX_STALLED!
        rig_s.bus.with(|s| s.tx_enobufs = true);
        rig_s.step_dt(DT_10HZ, true);
        assert!(
            rig_s.inner().safety.state().is_operational(),
            "{owner:?}: 1st of 2 consecutive 10 Hz deferrals must not latch"
        );
        rig_s.step_dt(DT_10HZ, true);
        assert_eq!(
            rig_s.inner().safety.fault_code(),
            Some(FaultCode::CanTxStalled),
            "{owner:?}: 2nd consecutive 10 Hz deferral must latch CAN_TX_STALLED"
        );
        let msg = rig_s.inner().safety.fault().unwrap().message;
        assert!(
            msg.contains("2 consecutive ticks"),
            "{owner:?}: expected '2 consecutive ticks' in stall message, got: {msg}"
        );
    }
}

#[test]
fn fresh_targets_defer_when_cutoff_is_reached_at_final_tx_gate() {
    let clock = MockClock::new();
    let limits = dm_limits();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let pause_ms = Arc::new(AtomicU64::new(0));
    let hook_pause = pause_ms.clone();
    let hook_clock = clock.clone();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap()
        .with_tx_budget(TxBudget {
            max_frames: DAMIAO_TX_MAX_FRAMES,
            max_duration: ms(12),
            frame_max_age: ms(160),
        })
        .with_before_final_tx_gate_hook(Arc::new(move |frame| {
            if frame.id == 0x101 {
                hook_clock.advance(ms(hook_pause.swap(0, Ordering::SeqCst)));
            }
        }));
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    drv.set_torque(true).unwrap();

    let targets = vec![JointTarget::position(0.0); 7];
    // Hit the tick budget alone, then the earlier release cutoff alone.
    for (release_cap, pause) in [(None, 12), (Some(ms(9)), 9)] {
        let start = clock.now();
        drv.begin_tx_tick();
        drv.set_tx_release_deadline(release_cap.map(|cap| start + cap));
        bus.clear_log();
        reset_tx_metrics();
        pause_ms.store(pause, Ordering::SeqCst);
        assert_eq!(
            drv.write_joint_targets_bounded(&targets).unwrap(),
            TxBatchOutcome::Deferred { pending: 7 }
        );
        assert_eq!(drv.pending_tx_len(), 7);
        assert_eq!(drv.oldest_pending_tx_age(), Some(ms(pause)));
        assert_eq!(take_tx_metrics().dropped_stale, 0);
        assert!(bus.tx_log().is_empty());

        clock.advance(start + ms(20) - clock.now());
        drv.set_tx_release_deadline(None);
        drv.begin_tx_tick();
        assert_eq!(drv.drain_pending_tx().unwrap(), TxBatchOutcome::Complete);
        assert_eq!(drv.pending_tx_len(), 0);
        assert_eq!(drv.last_target_tx_sent_mask(), 0x7f);
    }

    // Exercise the supervisor's stall decision with the same pre-transmit preemption.
    let mut inner = SupervisorInner::new(base_cfg()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.tick(DT);
    let admitted = inner.check_admission(inner.current_admission_stamp()).unwrap();
    SupervisorInner::enable_torque(admitted).unwrap();
    bus.with(|s| s.push_all_feedback());
    let start = clock.now();
    pause_ms.store(12, Ordering::SeqCst);
    inner.tick_with_release_deadline(DT, start, start + ms(20));
    assert_eq!(pause_ms.load(Ordering::SeqCst), 0, "first target must reach the final TX gate");
    assert_eq!(inner.driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(), 7);
    assert!(inner.safety.state().is_operational(), "{:?}", inner.safety.fault());

    clock.advance(start + ms(20) - clock.now());
    bus.with(|s| s.push_all_feedback());
    let next = clock.now();
    inner.tick_with_release_deadline(DT, next, next + ms(20));
    assert_eq!(inner.driver.as_ref().unwrap().read().unwrap().tx().pending_motion_tx_len(), 0);
    assert!(inner.safety.state().is_operational(), "{:?}", inner.safety.fault());
}

/// Round-3 Item 1:
/// Healthy TX deferring every tick when output starts late (+16 ms at 50 Hz, 0.4 ms/frame cost):
/// (a) Carry-over frames are sent FIRST on the next pass, oldest first, with their coalesced
///     target VALUE updated in place without moving them to the back.
/// (b) Stall detection counts per-motor lack of progress (not "any deferral in the tick"):
///     every motor receives a target at least every 2 ticks and NO `CAN_TX_STALLED` latches
///     across 24 consecutive late ticks on BOTH owners (Legacy and RT Executor).
/// (c) A truly blocked bus (`tx_enobufs = true`) still latches `CAN_TX_STALLED`.
#[test]
fn late_release_healthy_deferral_prioritizes_carryover_and_never_false_faults() {
    // Part A: Direct driver verification of oldest-first carry-over priority and in-place value
    // coalescing (queued target value updated in place without moving to the back).
    let limits = dm_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.tx_step = Duration::from_micros(400);
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_tx_budget(TxBudget {
            max_frames: DAMIAO_TX_MAX_FRAMES,
            max_duration: ms(10),
            frame_max_age: ms(45),
        });
    drv.read_joint_states().unwrap();
    drv.set_torque(true).unwrap();
    bus.clear_log();

    let decode_pos = |frame: &armd::transport::CanFrame| -> f32 {
        f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]])
    };

    // Tick 1 (t = 16 ms, cutoff = 18 ms -> 2.0 ms -> 5 frames at 0.4 ms/frame):
    // sends J1..J5 (0x101..=0x105), defers J6 & J7 (0x106, 0x107).
    clock.advance(ms(16));
    drv.set_tx_release_deadline(Some(clock.now() + ms(2)));
    drv.begin_tx_tick();
    let t1: Vec<JointTarget> = (0..7).map(|j| JointTarget::position(0.10 + 0.01 * j as f32)).collect();
    assert_eq!(drv.write_joint_targets_bounded(&t1).unwrap(), TxBatchOutcome::Deferred { pending: 2 });
    assert_eq!(drv.last_target_tx_sent_mask(), 0b001_1111);
    let log1 = bus.tx_log();
    assert_eq!(
        log1.iter().map(|f| f.id).collect::<Vec<_>>(),
        vec![0x101, 0x102, 0x103, 0x104, 0x105]
    );

    // Tick 2 (+20 ms later, t = 36 ms, cutoff = 38 ms):
    // J6 & J7 MUST go out FIRST (oldest carry-over first, NOT moved to the back) with their
    // UPDATED coalesced target values (0.25, 0.26), followed by J1..J3 (0x101..=0x103).
    bus.clear_log();
    clock.advance(ms(18)); // 18 ms -> 36 ms
    bus.with(|s| s.push_all_feedback());
    drv.read_joint_states().unwrap();
    drv.set_tx_release_deadline(Some(clock.now() + ms(2)));
    drv.begin_tx_tick();
    let t2: Vec<JointTarget> = (0..7).map(|j| JointTarget::position(0.20 + 0.01 * j as f32)).collect();
    assert_eq!(drv.write_joint_targets_bounded(&t2).unwrap(), TxBatchOutcome::Deferred { pending: 2 });
    assert_eq!(drv.last_target_tx_sent_mask(), 0b110_0111);
    let log2 = bus.tx_log();
    assert_eq!(
        log2.iter().map(|f| f.id).collect::<Vec<_>>(),
        vec![0x106, 0x107, 0x101, 0x102, 0x103],
        "carry-over frames J6, J7 must transmit first before new targets J1..J3"
    );
    assert!((decode_pos(&log2[0]) - 0.25).abs() < 1e-4, "J6 must carry coalesced value 0.25, got {}", decode_pos(&log2[0]));
    assert!((decode_pos(&log2[1]) - 0.26).abs() < 1e-4, "J7 must carry coalesced value 0.26, got {}", decode_pos(&log2[1]));

    // Tick 3 (+20 ms later, t = 56 ms, cutoff = 58 ms):
    // Carry-over J4, J5 MUST go out FIRST with coalesced values (0.33, 0.34), followed by J1..J3.
    bus.clear_log();
    clock.advance(ms(18)); // 38 ms -> 56 ms
    bus.with(|s| s.push_all_feedback());
    drv.read_joint_states().unwrap();
    drv.set_tx_release_deadline(Some(clock.now() + ms(2)));
    drv.begin_tx_tick();
    let t3: Vec<JointTarget> = (0..7).map(|j| JointTarget::position(0.30 + 0.01 * j as f32)).collect();
    assert_eq!(drv.write_joint_targets_bounded(&t3).unwrap(), TxBatchOutcome::Deferred { pending: 2 });
    assert_eq!(drv.last_target_tx_sent_mask(), 0b001_1111);
    let log3 = bus.tx_log();
    assert_eq!(
        log3.iter().map(|f| f.id).collect::<Vec<_>>(),
        vec![0x104, 0x105, 0x101, 0x102, 0x103],
        "carry-over frames J4, J5 must transmit first before new targets J1..J3"
    );
    assert!((decode_pos(&log3[0]) - 0.33).abs() < 1e-4, "J4 must carry coalesced value 0.33, got {}", decode_pos(&log3[0]));
    assert!((decode_pos(&log3[1]) - 0.34).abs() < 1e-4, "J5 must carry coalesced value 0.34, got {}", decode_pos(&log3[1]));

    // Part B: Full dual-owner (Legacy + Executor) 50 Hz loop with realistic-delay bus:
    // Output starts at +16 ms EVERY tick with 0.4 ms/frame cost -> 5 frames/tick, 2 deferred/tick.
    // Every motor receives a target at least every 2 ticks and NO stall latches across 24 ticks.
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut cfg = base_cfg();
        cfg.control_frequency_hz = 50;
        cfg.tx_stall_ticks = Some(4);
        let mut rig = DualRig::new(owner, cfg, None);
        rig.bus.with(|s| {
            s.tx_step = Duration::from_micros(400);
            s.tx_spike_every = 0;
            s.tx_spike_step = Duration::ZERO;
        });

        let mut last_seen_tick: [Option<usize>; 7] = [None; 7];
        let mut max_gap: [usize; 7] = [0; 7];
        let mut send_counts: [usize; 7] = [0; 7];

        if let RigOwner::Executor { fx, .. } = &mut rig.owner {
            let late_clock = rig.clock.clone();
            fx.on_checkpoint(move |cp| {
                if cp == Checkpoint::BeforeOutput {
                    late_clock.advance(ms(16));
                }
            });
        }

        const LATE_TICKS: usize = 24;
        for tick in 1..=LATE_TICKS {
            rig.bus.clear_log();
            rig.bus.with(|s| s.push_all_feedback());
            let release_start = rig.clock.now();
            let release_deadline = release_start + ms(20);
            match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    rig.clock.advance(ms(16));
                    inner.tick_with_release_deadline(DT, rig.clock.now(), release_deadline);
                    rig.clock.advance(release_deadline.saturating_duration_since(rig.clock.now()));
                }
                RigOwner::Executor { fx, .. } => {
                    fx.dt = DT;
                    fx.step();
                }
            }
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?}: healthy late-release deferral on tick {tick} must NOT latch CAN_TX_STALLED: {:?}",
                rig.inner().safety.fault()
            );
            let tx_frames: Vec<u32> = rig
                .bus
                .tx_log()
                .into_iter()
                .filter(|f| (0x101..=0x107).contains(&f.id))
                .map(|f| f.id)
                .collect();
            assert_eq!(
                tx_frames.len(),
                5,
                "{owner:?}: tick {tick} (+16 ms start, 2 ms before cutoff, 0.4 ms/frame) must send 5 frames, got {tx_frames:?}"
            );
            for fid in tx_frames {
                let j = (fid - 0x101) as usize;
                if let Some(prev) = last_seen_tick[j] {
                    max_gap[j] = max_gap[j].max(tick - prev);
                } else {
                    max_gap[j] = max_gap[j].max(tick);
                }
                last_seen_tick[j] = Some(tick);
                send_counts[j] += 1;
            }
        }

        for j in 0..7 {
            assert!(
                send_counts[j] >= LATE_TICKS / 2,
                "{owner:?}: motor {} received too few targets ({send_counts:?})",
                j + 1
            );
            assert!(
                max_gap[j] <= 2,
                "{owner:?}: motor {} gap exceeded 2 ticks (max_gap={max_gap:?})",
                j + 1
            );
            assert!(
                LATE_TICKS - last_seen_tick[j].unwrap() <= 1,
                "{owner:?}: motor {} did not receive a target within the last 2 ticks",
                j + 1
            );
        }

        // Part C: A bus that is truly blocked STILL latches CAN_TX_STALLED.
        rig.bus.with(|s| s.tx_enobufs = true);
        let mut latched = false;
        for _ in 0..6 {
            rig.bus.with(|s| s.push_all_feedback());
            let release_start = rig.clock.now();
            let release_deadline = release_start + ms(20);
            match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    rig.clock.advance(ms(16));
                    inner.tick_with_release_deadline(DT, rig.clock.now(), release_deadline);
                    rig.clock.advance(release_deadline.saturating_duration_since(rig.clock.now()));
                }
                RigOwner::Executor { fx, .. } => {
                    fx.dt = DT;
                    fx.step();
                }
            }
            if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                latched = true;
                break;
            }
        }
        assert!(
            latched,
            "{owner:?}: truly blocked bus (ENOBUFS) must still latch CAN_TX_STALLED, got {:?}",
            rig.inner().safety.state()
        );
    }
}

/// Round-3 Item 2:
/// Legacy `ArmSupervisor::control_tick_with_deadline` caps TX to the caller's absolute scheduled
/// release grid deadline (`release_deadline - margin`), NOT `started + period - margin`.
#[tokio::test]
async fn legacy_control_tick_with_deadline_uses_scheduled_grid_not_started_plus_period() {
    let limits = dm_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.follow_commands = true;
        s.tx_step = ms(1);
        s.push_all_feedback();
    });
    let cfg = base_cfg();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_tx_budget(cfg.damiao_tx_budget());
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let sup = armd::supervisor::ArmSupervisor::new(cfg).with_driver(Box::new(drv));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.tick(DT);
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).expect("initial arm");
        for _ in 0..3 {
            clock.advance(ms(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick(DT);
        }
        assert!(inner.safety.state().is_operational());
    }

    // Case A: Scheduled grid deadline is only 1 ms away (<= 2 ms publish margin), as after waking
    // at +19 ms into a 20 ms slot. `started + period` would give 18 ms and send all 7 frames;
    // the scheduled grid deadline leaves 0 ms and MUST transmit 0 frames while deferring all 7.
    bus.clear_log();
    clock.advance(ms(19));
    bus.with(|s| s.push_all_feedback());
    let past_cutoff_grid = std::time::Instant::now() + ms(1);
    sup.control_tick_with_deadline(DT, past_cutoff_grid).await;
    assert_eq!(
        bus.tx_log().len(),
        0,
        "scheduled grid deadline within publish margin must transmit 0 frames, not started + period"
    );

    // Case B: Next on-time grid deadline (20 ms away -> ~18 ms TX window) drains all 7 frames
    // cleanly at 1 ms/frame with 0 faults.
    bus.clear_log();
    clock.advance(ms(1));
    bus.with(|s| s.push_all_feedback());
    let on_time_grid = std::time::Instant::now() + ms(20);
    sup.control_tick_with_deadline(DT, on_time_grid).await;
    assert_eq!(
        bus.tx_log().len(),
        7,
        "on-time scheduled grid deadline must drain all 7 frames"
    );

    // Case C: Scheduled grid deadline 4 ms away (<= 2 ms TX budget after 2 ms margin, at 1 ms/frame):
    // transmits at most 2 frames (< 7), proving partial capping tracks the scheduled grid deadline.
    bus.clear_log();
    clock.advance(ms(16));
    bus.with(|s| s.push_all_feedback());
    let partial_grid = std::time::Instant::now() + ms(4);
    sup.control_tick_with_deadline(DT, partial_grid).await;
    let partial_sent = bus.tx_log().len();
    assert!(
        partial_sent <= 2,
        "scheduled grid deadline +4 ms (<= 2 ms after publish margin, 1 ms/frame) must cap TX to <= 2 frames, sent {partial_sent}"
    );
    let obs = sup.observation().await.expect("observation");
    assert!(
        obs.fault.is_none(),
        "scheduled-grid partial deferral must not fault: {:?}",
        obs.fault
    );
}

/// Round-3 Item 3:
/// Every TX in a release uses the same margin-capped deadline (`release_deadline - margin`):
/// (a) Enable-transition commit (Step 3) and enable-transition polling (Step 2 + sub-release wake)
///     stop transmitting at `release_deadline - margin` and carry remaining enable frames cleanly.
/// (b) `probe_tx_ready_inner` preserves an active `tx_release_deadline` cap (does not clear it),
///     and Step 2b `clear_fault_executor_bounded_for_release` refuses without transmitting inside
///     the publish margin window (`now >= release_deadline - margin`).
#[test]
fn enable_transition_polling_and_clear_fault_probe_obey_release_margin_cap() {
    use armd::rt_core::ops::{CoreOps, ServiceBudget};

    // Part A: Enable-transition commit (Step 3), Step 2 polling, and sub-release wake all obey
    // `release_deadline - margin`.
    let mut rig = DualRig::new(Owner::Executor, base_cfg(), None);
    // Start from torque off (Idle) so we can exercise an enable handshake under late releases.
    rig.inner_mut().disable_torque().expect("torque off before enable test");
    for _ in 0..12 {
        if !rig.inner().disable_pending {
            break;
        }
        rig.step();
    }
    assert!(!rig.inner().disable_pending, "disable must confirm before late TorqueOn test");
    rig.bus.with(|s| {
        s.tx_step = ms(1);
        s.tx_spike_every = 0;
        s.tx_spike_step = Duration::ZERO;
        s.push_all_feedback();
    });

    // Submit TorqueOn via the RT broker; Step 3 runs at +16 ms into a 20 ms release ->
    // 2 ms left before `release_deadline - 2 ms` -> at 1 ms/frame, at most 2 enable frames start
    // (NOT all 7!) and the transition remains pending.
    let late_clock = rig.clock.clone();
    let armed = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let armed_cb = Arc::clone(&armed);
    rig.bus.clear_log();
    if let RigOwner::Executor { fx, broker, next_req } = &mut rig.owner {
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        let id = *next_req;
        *next_req += 1;
        broker
            .submit(
                ClientId(1),
                id,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .expect("submit TorqueOn");
        fx.on_checkpoint(move |cp| {
            if cp == Checkpoint::BeforeCommit && armed_cb.swap(false, Ordering::SeqCst) {
                late_clock.advance(ms(16));
            }
        });
        fx.dt = DT;
        let rep = fx.step();
        fx.on_checkpoint(|_| {});
        assert!(rep.command.as_ref().is_some_and(|(_, r)| r.is_ok()), "TorqueOn commit: {rep:?}");
        assert!(
            fx.core.torque_transition_pending(),
            "late Step 3 TorqueOn commit must cap enable TX and keep transition pending"
        );
    }
    let step3_enables: Vec<u32> = rig
        .bus
        .tx_log()
        .into_iter()
        .filter(|f| f.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
        .map(|f| f.id)
        .collect();
    assert!(
        step3_enables.len() <= 2,
        "late Step 3 (+16 ms, 2 ms margin, 1 ms/frame) must send <= 2 enable frames, sent {step3_enables:?}"
    );

    // Step 2 enable-transition polling starting at +19 ms (past `release_deadline - 2 ms = +18 ms`):
    // MUST transmit 0 enable frames and keep the transition pending without faulting!
    rig.bus.clear_log();
    rig.bus.with(|s| s.push_all_feedback());
    let late_now = rig.clock.now();
    let late_release_deadline = late_now + ms(1); // 1 ms left <= 2 ms publish margin
    let late_budget = ServiceBudget::for_release(late_now, late_release_deadline);
    let poll = rig.inner_mut().poll_hardware_for_release(&late_budget, late_release_deadline);
    assert!(
        rig.bus.tx_log().is_empty(),
        "Step 2 enable-transition polling past release_deadline - margin must transmit 0 frames, sent {:?}",
        rig.bus.tx_log()
    );
    assert!(
        rig.inner().torque_transition_pending(),
        "deferred late Step 2 enable poll must keep transition pending (poll={poll:?})"
    );
    // Also verify sub-release wake past `release_deadline - margin` transmits 0 frames.
    let wake_poll = rig
        .inner_mut()
        .poll_transition_wake_for_release(&late_budget, late_release_deadline);
    assert!(
        rig.bus.tx_log().is_empty(),
        "sub-release transition wake past release_deadline - margin must transmit 0 frames (poll={wake_poll:?})"
    );
    assert!(rig.inner().torque_transition_pending());

    // Next on-time releases finish the remaining enable frames and confirm enabled with 0 faults.
    rig.bus.with(|s| s.tx_step = Duration::ZERO);
    for _ in 0..6 {
        rig.step();
    }
    assert!(!rig.inner().torque_transition_pending(), "on-time releases must complete enable transition");
    assert!(rig.inner().safety.state().is_operational(), "enable must complete operational: {:?}", rig.inner().safety.state());

    // Part B1: Direct driver `probe_tx_ready_budgeted` preserves an active `tx_release_deadline`
    // (must NOT clear it) and transmits 0 frames once `clock.now() >= tx_release_deadline`.
    let limits = dm_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    drv.read_joint_states().unwrap();
    bus.clear_log();
    let cap = clock.now(); // already elapsed
    drv.set_tx_release_deadline(Some(cap));
    let probe_err = drv.probe_tx_ready_budgeted(clock.now() + ms(200)).unwrap_err();
    assert!(
        matches!(probe_err, armd::driver::ArmDriverError::Transport(armd::transport::TransportError::Timeout)),
        "probe_tx_ready_budgeted must respect active tx_release_deadline cap, got {probe_err:?}"
    );
    assert!(
        bus.tx_log().is_empty(),
        "probe_tx_ready_budgeted past tx_release_deadline must transmit 0 frames"
    );
    drv.set_tx_release_deadline(None);

    // Part B2: Executor Step 2b `clear_fault_executor_bounded_for_release` refuses with
    // BudgetExpired and 0 TX frames when called inside the 2 ms publish margin window, then
    // succeeds on an on-time release.
    let mut rig_cf = DualRig::new(Owner::Executor, base_cfg(), None);
    rig_cf.bus.with(|s| s.tx_enobufs = true);
    for _ in 0..5 {
        rig_cf.step();
        if rig_cf.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
            break;
        }
    }
    assert_eq!(rig_cf.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
    rig_cf.bus.with(|s| {
        s.tx_enobufs = false;
        s.push_all_feedback();
    });
    rig_cf.step();
    rig_cf.bus.clear_log();
    rig_cf.bus.with(|s| s.push_all_feedback());
    let now = rig_cf.clock.now();
    // Only 1 ms left before release_deadline (<= 2 ms publish margin) -> BudgetExpired, 0 TX!
    let res_late = rig_cf
        .inner_mut()
        .clear_fault_executor_bounded_for_release(now, now + ms(1), None);
    assert_eq!(
        res_late,
        Err(armd::safety::ClearFaultError::Rejected(
            armd::safety::ClearRefusal::BudgetExpired
        )),
        "clear_fault probe inside publish margin must fail with BudgetExpired"
    );
    assert!(
        rig_cf.bus.tx_log().is_empty(),
        "clear_fault probe inside publish margin must transmit 0 frames, sent {:?}",
        rig_cf.bus.tx_log()
    );

    // On-time release (20 ms left -> 18 ms TX budget) runs the 0xCC probe and clears to Idle!
    rig_cf.bus.with(|s| s.push_all_feedback());
    let res_ok = rig_cf
        .inner_mut()
        .clear_fault_executor_bounded_for_release(now, now + ms(20), None);
    assert_eq!(res_ok, Ok(SafetyState::Idle));
    assert!(
        rig_cf.bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
        "on-time clear_fault_executor_bounded_for_release must transmit the 0xCC probe"
    );
}

/// Round-3 Item 4:
/// Probe proof uses the RX sequence boundary captured immediately AFTER the probe write returns
/// successfully (because SocketCAN gives no arrival timestamps).
/// A feedback reply queued between the pre-drain and the probe write MUST NOT satisfy the clear;
/// only feedback arriving strictly after that post-write RX sequence boundary counts.
#[test]
fn dual_owner_probe_rejects_pre_probe_reply_queued_between_drain_and_write() {
    let build_motor0_feedback = |pos: f32, enabled: bool| -> armd::transport::CanFrame {
        let l = dm_limits()[0];
        let p = armd::protocol::damiao::float_to_uint(pos, l.p_min, l.p_max, 16);
        let v = armd::protocol::damiao::float_to_uint(0.0, l.v_min, l.v_max, 12);
        let t = armd::protocol::damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
        let data = [
            (u8::from(enabled) << 4) | 1u8,
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
            t as u8,
            30,
            30,
        ];
        armd::transport::CanFrame::new_standard(0x11, &data).unwrap()
    };

    // Part A: Direct driver check — a reply queued between the pre-drain and the 0xCC probe write
    // (`inject_on_next_tx`, with motor 0 silent so no genuine post-probe reply arrives) is drained
    // before the post-write sequence snapshot and MUST NOT confirm the probe. A subsequent genuine
    // feedback frame decoded after the post-write boundary DOES confirm it.
    let limits = dm_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = false;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    drv.read_joint_states().unwrap();
    bus.clear_log();
    bus.with(|s| {
        s.motors[0].silent = true;
        s.inject_on_next_tx = vec![build_motor0_feedback(0.05, false)];
    });
    let confirmed = drv.probe_tx_ready_budgeted(clock.now() + ms(200)).expect("probe write ok");
    assert!(!confirmed, "reply queued between pre-drain and probe write must NOT confirm probe");
    assert!(!drv.tx_probe_confirmed(), "tx_probe_confirmed must stay false for pre-probe reply");
    assert!(
        bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
        "probe must have transmitted 0xCC refresh frame"
    );
    assert!(
        bus.with(|s| s.inject_on_next_tx.is_empty()),
        "injected pre-probe reply must have been queued on probe write and consumed by post-write drain"
    );

    // Now push a genuine post-probe reply strictly after the post-write sequence boundary -> confirms!
    bus.with(|s| {
        s.motors[0].silent = false;
        s.push_feedback(0);
    });
    drv.read_joint_states().unwrap();
    assert!(
        drv.tx_probe_confirmed(),
        "genuine post-probe feedback after post-write sequence boundary must confirm probe"
    );

    // Part B: Full dual-owner (Legacy + Executor) end-to-end CAN_TX_STALLED clear test.
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new(owner, base_cfg(), None);
        rig.bus.with(|s| s.tx_enobufs = true);
        for _ in 0..8 {
            rig.step();
            if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                break;
            }
        }
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
        let latched_epoch = rig.inner().safety.epoch_id();

        // Clear ENOBUFS, silence motor 0's genuine 0xCC reply, and inject a reply right between
        // the pre-drain and the probe write (`inject_on_next_tx`). Clear MUST be refused with
        // TxProbeFeedbackRequired even though that pre-probe reply arrived after the pre-drain!
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.tx_enobufs = false;
            s.motors[0].silent = true;
            s.inject_on_next_tx = vec![build_motor0_feedback(0.0, true)];
        });
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(
                    err.contains("CAN TX probe sent; wait for fresh feedback received after the probe"),
                    "{owner:?}: pre-probe reply queued between drain and write must be rejected with TxProbeFeedbackRequired, got: {err}"
                );
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(
                        armd::safety::ClearRefusal::TxProbeFeedbackRequired
                    ),
                    "{owner:?}: pre-probe reply queued between drain and write must be rejected"
                );
            }
        }
        assert!(
            rig.bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "{owner:?}: probe must transmit 0xCC"
        );
        assert!(
            rig.bus.with(|s| s.inject_on_next_tx.is_empty()),
            "{owner:?}: pre-probe reply must have been injected on probe write"
        );
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));
        assert_eq!(rig.inner().safety.epoch_id(), latched_epoch);

        // Once motor 0 replies strictly AFTER the post-write boundary, clear succeeds cleanly.
        rig.bus.with(|s| {
            s.motors[0].silent = false;
            s.push_all_feedback();
        });
        rig.step();
        rig.clear_fault_and_enable();
        assert!(rig.inner().safety.state().is_operational());
    }
}

impl DualRig {
    /// Builds a 7-DOF B601-DM rig with J7 (index 6) configured in Damiao `PosForce` mode
    /// (`CTRL_MODE_POS_FORCE`), matching production `ArmConfig::rebot_dm()`.
    fn new_pos_force(kind: Owner, cfg: ArmConfig, budget: Option<TxBudget>) -> Self {
        let limits = dm_limits();
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.motors[6].set_reg_u32(
                armd::protocol::damiao::RID_CTRL_MODE,
                armd::protocol::damiao::CTRL_MODE_POS_FORCE,
            );
            s.immediate_replies = true;
            s.follow_commands = true;
            s.push_all_feedback();
        });
        let tx_budget = budget.unwrap_or_else(|| cfg.damiao_tx_budget());
        let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force gripper drive");
        let enable_budget = TxBudget {
            max_frames: tx_budget.max_frames.max(8),
            ..tx_budget
        };
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_drive(grip)
            .unwrap()
            .with_tx_budget(enable_budget);
        drv.read_joint_states().unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();

        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.tick(DT);
        {
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit initial pos-force arm");
            SupervisorInner::enable_torque(admitted).expect("initial pos-force arm");
        }
        if tx_budget.max_frames != enable_budget.max_frames {
            inner.driver.as_mut().unwrap().with_mut(|d| d.tx_mut().set_tx_budget(tx_budget)).unwrap();
        }
        bus.with(|s| {
            s.immediate_replies = false;
            s.push_all_feedback();
        });
        if tx_budget.max_frames >= 7 {
            for _ in 0..3 {
                clock.advance(ms(20));
                bus.with(|s| s.push_all_feedback());
                inner.tick(DT);
            }
        }
        assert!(inner.safety.state().is_operational(), "{:?}", inner.safety.state());

        let owner = match kind {
            Owner::Legacy => RigOwner::Legacy(Box::new(inner)),
            Owner::Executor => {
                inner.rt_executor_owned = true;
                let (fx, broker, _tw, _stop) = ReleaseFixture::new_with_clock(
                    inner,
                    BootId(88),
                    Capacities { commands: 8, plans: 4, replies: 16 },
                    VirtualClock::from_mock_clock(clock.clone()),
                );
                RigOwner::Executor { fx: Box::new(fx), broker: Box::new(broker), next_req: 1 }
            }
        };
        bus.clear_log();
        reset_tx_metrics();
        Self { owner, bus, clock }
    }
}

fn j7_pf_frames(log: &[armd::transport::CanFrame]) -> Vec<armd::transport::CanFrame> {
    log.iter().copied().filter(|f| f.id == 0x307).collect()
}

fn j7_pf_current_raw(cfg: &ArmConfig) -> u16 {
    cfg.damiao_gripper
        .as_ref()
        .expect("pos-force gripper config")
        .current_ceiling_raw
}

fn assert_j7_freeze_frames(
    frames: &[armd::transport::CanFrame],
    expected_pos: f32,
    expected_cur: u16,
    label: &str,
) {
    assert!(
        !frames.is_empty(),
        "{label}: expected at least one 0x307 freeze frame while J7 is stale"
    );
    for f in frames {
        assert_eq!(f.id, 0x307, "{label}: unexpected frame id {f:?}");
        let pos = f32::from_le_bytes(f.data[0..4].try_into().unwrap());
        let vel = u16::from_le_bytes([f.data[4], f.data[5]]);
        let cur = u16::from_le_bytes([f.data[6], f.data[7]]);
        assert!(
            (pos - expected_pos).abs() < 1e-3,
            "{label}: freeze frame pos {pos} != last fresh measured pos {expected_pos}"
        );
        assert_eq!(vel, 0, "{label}: freeze frame must carry vel_raw == 0, got {vel}");
        assert_eq!(cur, expected_cur, "{label}: freeze frame current cap {cur} != {expected_cur}");
    }
}

fn j7_refresh_frames(log: &[armd::transport::CanFrame]) -> Vec<armd::transport::CanFrame> {
    log.iter()
        .copied()
        .filter(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC)
        .collect()
}
