// =========================================================================
// PR2 Input Completeness, Per-Kind Counters, Driver RT Staging & Parity Tests
// =========================================================================

#[test]
fn pr2_executor_input_completeness_and_live_parity() {
    use armd::torque::shadow::ShadowEventKind;

    fn run_executor_lifecycle(
        shadow_enabled: bool,
    ) -> (Vec<CanFrame>, armd::torque::shadow::TorqueShadowDiagnostics) {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let mut cfg = build_dm_config(shadow_enabled);
        cfg.damiao_gripper = None;
        cfg.lease_timeout_ms = 600_000;
        let drv = build_dm_driver(bus.clone(), &cfg);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.test_set_torque_shadow_owner(ShadowOwner::Executor);

        let (mut fx, mut broker, _tw, stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(102),
            Capacities { commands: 8, plans: 1, replies: 32 },
            armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
        );
        let sync_clocks = |fx: &ReleaseFixture<SupervisorInner>, clock: &MockClock| {
            let fx_now = fx.now();
            let c_now = clock.now();
            if fx_now > c_now {
                clock.advance(fx_now.saturating_duration_since(c_now));
            } else if c_now > fx_now {
                fx.clock().advance(c_now.saturating_duration_since(fx_now));
            }
        };

        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);

        let mut req_id = 1u64;
        let enable_arm = |fx: &mut ReleaseFixture<SupervisorInner>,
                          broker: &mut armd::rt_core::broker::Broker<armd::rt_core::ops::PlanSlot>,
                          req_id: &mut u64| {
            let ep = fx.core.safety.epoch_id();
            let sg = fx.core.current_stop_gen();
            let _ = broker
                .submit(
                    ClientId(1),
                    *req_id,
                    Authority {
                        lease_generation: 0,
                        epoch: ep,
                        stop_generation: sg,
                        config_revision: 0,
                        parent_generation: 0,
                    },
                    clock.now() + Duration::from_secs(5),
                    Submit::Transition(TransitionOp::TorqueOn),
                )
                .unwrap();
            *req_id += 1;
            let mut last_ended = None;
            let mut enabled = false;
            for _ in 0..80 {
                sync_clocks(fx, &clock);
                bus.with(|s| {
                    s.set_pose(&[0.0; 7]);
                    s.push_all_feedback();
                });
                let rep = fx.step_with_clock(|| clock.now());
                sync_clocks(fx, &clock);
                fx.core.test_flush_and_drain_torque_shadow();
                if let Some((_, o)) = rep.transition_ended {
                    last_ended = Some(o);
                    if matches!(o, Outcome::Completed) {
                        enabled = true;
                        break;
                    }
                }
            }
            assert!(
                enabled,
                "TorqueOn must complete (shadow={shadow_enabled}, req_id={}, last_ended={last_ended:?}, safety={:?}, is_torqued={}, stop_gen={})",
                *req_id - 1,
                fx.core.safety.state(),
                fx.core.is_torqued,
                fx.core.current_stop_gen(),
            );
        };

        let clear_fault_exec = |fx: &mut ReleaseFixture<SupervisorInner>| {
            let ep = fx.core.safety.epoch_id();
            let t0 = clock.now();
            let mut budget = armd::rt_core::budget::ReleaseBudget::new(
                1,
                t0,
                t0 + Duration::from_millis(50),
                64,
                64,
            );
            let mut now_fn = || clock.now();
            let res = fx.core.clear_fault_executor_bounded_for_release_with_budget(
                t0,
                &mut budget,
                Some(ep),
                &mut now_fn,
            );
            assert!(res.is_ok(), "executor clear_fault must succeed: {res:?}");
            fx.core.test_flush_and_drain_torque_shadow();
        };

        // 1. Enable torque on executor.
        enable_arm(&mut fx, &mut broker, &mut req_id);

        // 2. Drive a J7 gripper target intent so GraspStateUpdate fires on the executor path.
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            0.25,
            Some(1.0),
            None,
            armd::driver::PosForceIntentStamp::default(),
        ));
        fx.core.test_flush_and_drain_torque_shadow();

        // 3. User Stop outside park (`StopKind::Stop`) through the real urgent-stop channel.
        stop.request();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        fx.core.test_flush_and_drain_torque_shadow();

        // 4. Lease loss (`StopKind::LeaseLoss`).
        fx.core.test_fence_displaced_lease_generation(1, true);
        fx.core.test_flush_and_drain_torque_shadow();

        // 5. Watchdog fault (`StopKind::Watchdog`) + executor FaultClear.
        fx.core.test_latch_watchdog_fault();
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);

        // 6. EStop (`StopKind::EStop`) + FaultClear.
        fx.core.apply_stop_policy(armd::safety::StopPolicy::EStopLatch);
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);

        // 7. Settle at rest and run rest-gated TorqueOff.
        for _ in 0..8 {
            sync_clocks(&fx, &clock);
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let _ = fx.step_with_clock(|| clock.now());
            sync_clocks(&fx, &clock);
            fx.core.test_flush_and_drain_torque_shadow();
        }
        let ep = fx.core.safety.epoch_id();
        let sg = fx.core.current_stop_gen();
        let _ = broker
            .submit(
                ClientId(1),
                req_id,
                Authority {
                    lease_generation: 0,
                    epoch: ep,
                    stop_generation: sg,
                    config_revision: 0,
                    parent_generation: 0,
                },
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        req_id += 1;
        let mut disabled = false;
        for _ in 0..80 {
            sync_clocks(&fx, &clock);
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let rep = fx.step_with_clock(|| clock.now());
            sync_clocks(&fx, &clock);
            fx.core.test_flush_and_drain_torque_shadow();
            if let Some((_, Outcome::Completed)) = rep.transition_ended {
                disabled = true;
                break;
            }
        }
        assert!(disabled, "TorqueOff must complete (shadow={shadow_enabled})");

        // 8. Generic fault latch while disarmed (`StopKind::Fault`) + executor FaultClear +
        //    non-stopped FaultClear + EnableStart (reproduces SO-ARM101 dev6 fault-clear -> EnableStart).
        fx.core.safety.latch(
            armd::safety::FaultKind::Other,
            armd::safety::FaultDetail::DetailUnavailable(armd::safety::FaultCode::FollowingError),
        );
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);
        // Non-stopped FaultClear path (`!is_stopped_or_latched` on executor).
        clear_fault_exec(&mut fx);
        // Re-enable cleanly with 0 unexplained divergences!
        enable_arm(&mut fx, &mut broker, &mut req_id);

        let frames = bus.with(|s| s.tx_log.clone());
        let diag = fx.core.torque_shadow_diagnostics();
        (frames, diag)
    }

    let (tx_off, diag_off) = run_executor_lifecycle(false);
    let (tx_on, diag_on) = run_executor_lifecycle(true);

    // 1. Live behaviour MUST be byte-for-byte identical with shadow on vs off.
    assert!(!diag_off.enabled);
    assert!(diag_on.enabled);
    assert_eq!(
        tx_on, tx_off,
        "PR2 shadow taps must produce zero live behaviour change (wire frames must match identically)"
    );

    // 2. Zero unexplained divergences and unverifiable false.
    assert!(!diag_on.ring.interval_unverifiable, "unexpected overflow: {diag_on:?}");
    assert_eq!(
        diag_on.unexplained_divergences_total, 0,
        "PR2 executor lifecycle must have 0 unexplained divergences: {diag_on:#?}"
    );
    assert_eq!(diag_on.taxonomy.invariant_violation, 0);

    // 3. Per-event-kind comparison counters: checked kinds show `agrees`, unchecked observed
    //    kinds show `observed_unchecked` (never `agrees`), and unexercised kinds show `not_observed`.
    let c = &diag_on.comparisons_by_kind;
    for kind in [
        ShadowEventKind::EnableStart,
        ShadowEventKind::WriteEnable,
        ShadowEventKind::Stop,
        ShadowEventKind::StopLeaseLoss,
        ShadowEventKind::StopWatchdog,
        ShadowEventKind::StopFault,
        ShadowEventKind::Estop,
        ShadowEventKind::FaultClear,
        ShadowEventKind::DisableRequest,
        ShadowEventKind::WriteDisableRequested,
        ShadowEventKind::GraspStateUpdate,
    ] {
        let row = c.get(kind);
        assert!(
            row.comparisons >= 1,
            "expected >= 1 comparison for {:?}, got {row:?}",
            kind
        );
        assert_eq!(
            row.unexplained, 0,
            "expected 0 unexplained for {:?}, got {row:?}",
            kind
        );
        assert_eq!(
            row.status,
            armd::torque::shadow::EventKindCoverageStatus::Agrees,
            "expected Agrees status for {:?}, got {row:?}",
            kind
        );
    }
    // PR3 parity checks cover CausalSample, WriteHold, and WriteMotion -> Agrees.
    for pr3_checked in [
        ShadowEventKind::CausalSample,
        ShadowEventKind::WriteHold,
        ShadowEventKind::WriteMotion,
    ] {
        let row = c.get(pr3_checked);
        assert!(
            row.comparisons >= 1,
            "expected >= 1 comparison for PR3-checked {:?}, got {row:?}",
            pr3_checked
        );
        assert_eq!(row.unexplained, 0);
        assert_eq!(
            row.status,
            armd::torque::shadow::EventKindCoverageStatus::Agrees,
            "expected Agrees status for PR3-checked {:?}, got {row:?}",
            pr3_checked
        );
    }
    // Unchecked bookkeeping events (Release, TransitionWake) must still NEVER claim Agrees.
    for unchecked_kind in [ShadowEventKind::Release, ShadowEventKind::TransitionWake] {
        let row = c.get(unchecked_kind);
        assert!(
            row.events >= 1,
            "expected >= 1 event for unchecked {:?}, got {row:?}",
            unchecked_kind
        );
        assert_eq!(
            row.comparisons, 0,
            "unchecked {:?} must NOT receive comparison credit: {row:?}",
            unchecked_kind
        );
        assert_eq!(
            row.status,
            armd::torque::shadow::EventKindCoverageStatus::ObservedUnchecked,
            "unchecked {:?} must report ObservedUnchecked, never Agrees: {row:?}",
            unchecked_kind
        );
    }
    // Unexercised kinds must stay at 0 ("not_observed").
    assert_eq!(c.get(ShadowEventKind::Panic).comparisons, 0);
    assert_eq!(
        c.get(ShadowEventKind::Panic).status,
        armd::torque::shadow::EventKindCoverageStatus::NotObserved
    );
    assert_eq!(c.get(ShadowEventKind::SerialTimeout).comparisons, 0);
    assert_eq!(
        c.get(ShadowEventKind::SerialTimeout).status,
        armd::torque::shadow::EventKindCoverageStatus::NotObserved
    );
    if let Ok(path) = std::env::var("ARMD_DUMP_PR2_DIAG_JSON") {
        let payload = serde_json::json!({
            "boot_id": format!("{:016x}", armd::rt_core::broker::BootId::process().0),
            "boot": 102u64,
            "torque_shadow": &diag_on,
        });
        std::fs::write(path, serde_json::to_string_pretty(&payload).unwrap()).unwrap();
    }
}

#[test]
fn pr2_damiao_rt_post_call_getter_no_inline_tx_staging() {
    use armd::driver::JointTarget;
    use armd::torque::shadow::ShadowRuntime;

    // Damiao in RT mode (`set_rt_mode(true)`) performs ZERO inline TX staging in `tx.rs`
    // and reports actual sent axes through the pure `last_target_tx_sent_mask()` getter.
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let cfg = build_dm_config(true);
    let mut drv = build_dm_driver(bus.clone(), &cfg);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);
    assert!(drv.uses_post_call_write_tap());

    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    let _ = drv.read_joint_states();
    let mut discard = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let _ = drv.drain_shadow_observations(&mut discard);

    drv.tx_ext_mut().unwrap().set_tx_budget(armd::driver::TxBudget {
        max_frames: 1,
        frame_max_age: Duration::ZERO,
        max_duration: Duration::from_secs(1),
    });
    let targets = vec![
        JointTarget {
            position: 0.0,
            velocity: Some(0.0),
            torque: Some(0.0),
            kp: None,
            kd: None,
        };
        7
    ];
    let _ = drv.write_joint_targets_bounded(&targets);
    let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let drain = drv.drain_shadow_observations(&mut buf);
    let (n, dropped) = (drain.copied, drain.dropped);
    assert_eq!(dropped, 0);
    assert_eq!(
        n, 0,
        "Damiao RT TX path must perform ZERO inline shadow staging"
    );
    assert_eq!(
        drv.tx_ext().unwrap().last_target_tx_sent_mask(),
        0,
        "expired/unsent Damiao motion batch must report 0 sent mask via pure getter"
    );

    let sent_mask = drv.tx_ext().unwrap().last_target_tx_sent_mask();
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    rt.tap_driver_write_post_call(
        &mut drv,
        WriteKind::Motion,
        0x7f,
        sent_mask,
        armd::torque::MotorWriteOutcome::Deferred,
        clock.now(),
    );
    rt.flush_and_drain_sync();
    let snap = hub.snapshot();
    assert!(snap.events_processed >= 1);
}

#[tokio::test]
async fn pr2_http_diagnostics_and_shadow_blackbox_endpoint() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cfg = build_dm_config(true);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.torque_shadow_hub()
        .attach_blackbox_dir(dir.path(), 7, Instant::now())
        .expect("attach bb_shadow dir");
    {
        let mut inner = sup.inner().write().await;
        inner.authorized_stop();
        inner.test_latch_watchdog_fault();
        inner.test_flush_and_drain_torque_shadow();
    }
    // Emit shutdown summary line into bb_shadow.jsonl.
    sup.torque_shadow_hub()
        .stop_and_flush_bounded(Duration::from_secs(2));

    let diag_state = armd::diagnostics::DiagnosticsState {
        blackbox_dir: Some(dir.path().to_path_buf()),
        boot: 7,
    };
    let detector = armd::api::proxy::DetectorUpstream::from_env();
    let grasp = armd::grasp::GraspDeps::http(detector.clone(), None);
    let app = armd::api::create_router_full(
        sup.clone(),
        detector,
        grasp,
        diag_state,
        OperatorAuth::disabled(),
    );

    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let v: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert!(
        v["boot_id"].as_str().is_some_and(|s| !s.is_empty()),
        "GET /api/v1/diagnostics must expose non-empty boot_id: {v}"
    );
    assert_eq!(v["boot"].as_u64(), Some(7));
    let by_kind = v["torque_shadow"]["comparisons_by_kind"]
        .as_object()
        .expect("comparisons_by_kind object");
    assert!(by_kind["stop"]["comparisons"].as_u64().unwrap() >= 1);
    assert_eq!(by_kind["stop"]["status"].as_str(), Some("agrees"));
    assert!(by_kind["stop_watchdog"]["comparisons"].as_u64().unwrap() >= 1);
    assert_eq!(by_kind["stop_watchdog"]["status"].as_str(), Some("agrees"));
    assert_eq!(by_kind["panic"]["comparisons"].as_u64().unwrap(), 0);
    assert_eq!(by_kind["panic"]["status"].as_str(), Some("not_observed"));

    let bb_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(bb_resp.status(), StatusCode::OK);
    let bb_body = axum::body::to_bytes(bb_resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let bb_v: serde_json::Value = serde_json::from_slice(&bb_body).unwrap();
    assert_eq!(bb_v["enabled"], true);
    let records = bb_v["records"].as_array().expect("records array");
    assert!(
        records.iter().any(|r| r["event"] == "summary" && r["comparisons_by_kind"].is_object()),
        "bb_shadow.jsonl must carry summary record with comparisons_by_kind: {records:?}"
    );
}
