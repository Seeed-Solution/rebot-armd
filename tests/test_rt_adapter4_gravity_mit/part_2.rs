
// ============================================================================
// 3b. Dual-owner parity: Stop during active gravity comp & E-stop during switching
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_gravity_comp_stop_and_estop_during_switching_parity() {
    let mut stop_outcomes = Vec::new();
    let mut estop_switch_outcomes = Vec::new();
    // Part B: E-stop while gravity_comp hardware ModeSwitch (POS_VEL -> MIT) is mid-flight.
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            RAISED_POSE,
            OperatorAuth::disabled(),
            None,
            true,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-estop-sw", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Pause ModeSwitch cleanly mid-flight at the driver write boundary (stall REG_WRITE
        // without leaving an unacknowledged REG_WRITE on the wire) so E-stop lands cleanly
        // mid-switch before completion or ambiguity.
        rig.bus.with(|s| {
            s.immediate_replies = true;
            s.stall_reg_writes = true;
        });
        rig.clear_bus_log();

        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": "/api/v1/mode/gravity_comp",
                "body": { "enable": true },
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let dl_sw = Instant::now() + Duration::from_secs(2);
        while rig.bus.with(|s| {
            !s.tx_log
                .iter()
                .any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE)
        }) {
            assert!(Instant::now() < dl_sw, "{owner:?}: ModeSwitch did not attempt REG_WRITE");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let es_sync = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 2}), &["epoch_sync"]).await;
        let es_epoch = es_sync["epoch_id"].as_u64().unwrap();
        assert!(es_epoch > epoch, "{owner:?}: e_stop must advance epoch");
        rig.bus.with(|s| {
            s.stall_reg_writes = false;
        });

        let dl_es = Instant::now() + Duration::from_secs(3);
        let obs_es = loop {
            let o = rig.sup.get_observation().await;
            if o.safety_state == SafetyState::EStop && o.epoch_id >= es_epoch {
                break o;
            }
            assert!(Instant::now() < dl_es, "{owner:?}: EStop never published: {o:?}");
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        rig.bus.with(|s| {
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
            assert_eq!(exp, 0, "{owner:?}: 0 expiries on E-stop during switching");
            assert_eq!(dis, 0, "{owner:?}: 0 CMD_DISABLE frames on E-stop during switching");
        });

        // Clear E-stop and verify clean return to Idle + Position mode on both owners.
        let clr = ws_rpc(&mut ws, 2, gen, obs_es.epoch_id, "/api/v1/safety/clear_fault", json!({})).await;
        assert_eq!(clr["type"], "command_ack", "{owner:?}: clear after E-stop during switching: {clr}");
        let obs_idle = rig.sup.get_observation().await;
        assert_eq!(obs_idle.safety_state, SafetyState::Idle, "{owner:?}");
        assert_eq!(obs_idle.control_mode, ControlMode::Position, "{owner:?}");
        rig.assert_rt_clean(&format!("gravity_comp estop during switching {owner:?}"));
        estop_switch_outcomes.push((obs_es.safety_state, clr["type"].clone(), obs_idle.safety_state));
        rig.shutdown().await;
    }

    // Part A: Stop while floating in active gravity_comp -> stiff hold -> MIT -> POS_VEL handback.
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            RAISED_POSE,
            OperatorAuth::disabled(),
            None,
            true,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-stop-parity", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        let enter_ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        assert_eq!(enter_ack["type"], "command_ack", "{owner:?}: {enter_ack}");
        let dl = Instant::now() + Duration::from_secs(2);
        while rig.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
            assert!(Instant::now() < dl);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        rig.clear_bus_log();
        let stop_ack = ws_rpc(&mut ws, 2, gen, epoch, "/api/v1/motion/stop", json!({})).await;
        assert_eq!(stop_ack["type"], "command_ack", "{owner:?}: stop during gravity_comp: {stop_ack}");

        let dl_pos = Instant::now() + Duration::from_secs(3);
        let obs_after = loop {
            let obs = rig.sup.get_observation().await;
            if obs.gravity_comp.phase.is_none() && obs.control_mode == ControlMode::Position {
                break obs;
            }
            assert!(Instant::now() < dl_pos, "{owner:?}: stop handback stalled: {:?}", obs.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        let exit_code = obs_after.gravity_comp.last_exit.as_ref().map(|e| e.code.as_str().to_string());
        assert_eq!(exit_code.as_deref(), Some("STOPPED"), "{owner:?}: {obs_after:?}");
        rig.bus.with(|s| {
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
            assert_eq!(exp, 0, "{owner:?}: 0 expiries during stop exit");
            assert_eq!(dis, 0, "{owner:?}: 0 CMD_DISABLE frames during stop exit");
            for j in 0..6 {
                assert_eq!(s.motors[j].ctrl_mode(), damiao::CTRL_MODE_POS_VEL);
            }
        });
        rig.assert_rt_clean(&format!("gravity_comp stop parity {owner:?}"));
        stop_outcomes.push((stop_ack["type"].clone(), exit_code, obs_after.control_mode));
        rig.shutdown().await;
    }
    assert_eq!(stop_outcomes[0], stop_outcomes[1], "Legacy vs Executor stop parity mismatch");
    assert_eq!(estop_switch_outcomes[0], estop_switch_outcomes[1], "Legacy vs Executor E-stop during switching parity mismatch");
}

// ============================================================================
// 4. Executor E-stop during gravity comp: 0 ModeWrite while latched + clean clear_fault handback
//    AND same-socket urgent e_stop during in-flight hardware gravity-comp enter
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_gravity_comp_estop_zero_mode_write_and_clear_fault_handback() {
    let rig = LiveRig::start(
        OwnerKind::Executor,
        ArmConfig::rebot_dm(),
        RAISED_POSE,
        OperatorAuth::disabled(),
        None,
        true,
    )
    .await;
    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "gc-estop", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = granted["generation"].as_u64().unwrap();
    let epoch = rig.sup.get_observation().await.epoch_id;

    let ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let dl = Instant::now() + Duration::from_secs(2);
    while rig.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
        assert!(Instant::now() < dl);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    // Clear bus log right before urgent E-stop so we audit EVERY frame while E-stop is latched!
    rig.clear_bus_log();
    let _estop_ack = ws_send_wait_types(
        &mut ws,
        json!({"type": "e_stop", "seq": 10}),
        &["epoch_sync"],
    )
    .await;

    // Hold E-stop latched for 180 ms (> 100 ms Damiao TIMEOUT=2000 AND > 60 ms exit_hold_ms).
    tokio::time::sleep(Duration::from_millis(180)).await;

    let (mode_writes_during_estop, disables_during_estop, expiries_during_estop, obs_estop) = {
        let obs = rig.sup.get_observation().await;
        let (mw, dis, exp) = rig.bus.with(|s| {
            s.run_watchdogs();
            let mw = s
                .tx_log
                .iter()
                .filter(|f| {
                    f.id == 0x7FF
                        && f.data[2] == damiao::REG_WRITE
                        && f.data[3] == damiao::RID_CTRL_MODE
                })
                .count();
            let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            (mw, dis, exp)
        });
        (mw, dis, exp, obs)
    };
    assert_eq!(obs_estop.safety_state, SafetyState::EStop);
    assert_eq!(
        obs_estop.gravity_comp.phase.as_deref(),
        Some("exiting"),
        "while E-stop is latched, gravity_comp must stay in stiff MIT Exiting (not ExitFailed deadlock): {:?}",
        obs_estop.gravity_comp
    );
    assert_eq!(mode_writes_during_estop, 0, "0 ModeWrite frames permitted while E-stop is latched");
    assert_eq!(disables_during_estop, 0, "0 CMD_DISABLE frames permitted during E-stop hold");
    assert_eq!(expiries_during_estop, 0, "stiff MIT hold must keep TIMEOUT=2000 alive during E-stop");

    // Clear E-stop via WS /api/v1/safety/clear_fault -> must succeed (no deadlock!) and trigger
    // automatic MIT -> POS_VEL ModeSwitch handback!
    let estop_epoch = obs_estop.epoch_id;
    let clear_ack = ws_rpc(
        &mut ws,
        2,
        gen,
        estop_epoch,
        "/api/v1/safety/clear_fault",
        json!({}),
    )
    .await;
    assert_eq!(clear_ack["type"], "command_ack", "clear_fault after gravity_comp E-stop must succeed: {clear_ack}");

    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let obs = rig.sup.get_observation().await;
        if obs.gravity_comp.phase.is_none() && obs.control_mode == ControlMode::Position {
            break;
        }
        assert!(Instant::now() < dl, "MIT->POS_VEL handback after E-stop clear stalled: {:?}", obs.gravity_comp);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    rig.bus.with(|s| {
        s.run_watchdogs();
        let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
        assert_eq!(exp, 0, "0 expiries across E-stop + clear_fault + handback");
        for j in 0..6 {
            assert_eq!(s.motors[j].ctrl_mode(), damiao::CTRL_MODE_POS_VEL);
        }
    });

    // Same-socket urgent e_stop responsiveness while a multi-tick hardware gravity_comp enter is in flight:
    let new_epoch = rig.sup.get_observation().await.epoch_id;
    // Re-arm first
    let rearm = ws_rpc(&mut ws, 3, gen, new_epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(rearm["type"], "command_ack", "{rearm}");
    // Slow down J3 write ack so gravity_comp enter takes multiple ticks
    rig.bus.with(|s| {
        s.delay_next_reg_write_ack = Some(Duration::from_millis(60));
    });
    // Send enter command WITHOUT waiting for its ack, then immediately send urgent e_stop on the SAME socket!
    ws.send(Message::Text(
        json!({
            "type": "command",
            "request_id": 4,
            "generation": gen,
            "epoch_id": new_epoch,
            "path": "/api/v1/mode/gravity_comp",
            "body": { "enable": true },
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let t_estop = Instant::now();
    let estop_fast = ws_send_wait_types(
        &mut ws,
        json!({"type": "e_stop", "seq": 11}),
        &["epoch_sync"],
    )
    .await;
    assert_eq!(estop_fast["type"], "epoch_sync");
    assert!(
        t_estop.elapsed() < Duration::from_millis(500),
        "urgent e_stop on same socket must not be blocked by in-flight gravity_comp enter"
    );

    rig.assert_rt_clean("executor gravity_comp E-stop + same-socket urgent");
    rig.shutdown().await;
}

// ============================================================================
// 5. Executor P-F1 terminal credit delivery & zero RT drop/dealloc across repeated cycles
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_gravity_comp_router_terminal_credit_and_zero_rt_reclaim() {
    let rig = LiveRig::start(
        OwnerKind::Executor,
        ArmConfig::rebot_dm(),
        INSIDE_RAISED_POSE,
        OperatorAuth::disabled(),
        None,
        true,
    )
    .await;
    let exec = rig.exec.as_ref().unwrap().clone();
    let delivered: Arc<std::sync::Mutex<Vec<(ClientId, Reply)>>> = Arc::default();
    let d_cb = Arc::clone(&delivered);
    let sink = Arc::new(move |client: ClientId, reply: Reply| {
        d_cb.lock().unwrap().push((client, reply));
        DeliveryDecision::Delivered
    });
    let caller = ClientId(808);
    exec.open_connection_sync(808).unwrap().unwrap();
    let conn_handle = armd::rt_core::requests::lease::ConnectionHandle::try_new(808, "gc-credit").unwrap();
    let _tok = exec.register_connection_reply_sink(caller, sink, Some(16)).unwrap();

    // Acquire lease directly on ClientId(808) so conn_id matches active_lease_conn_id.
    let lease_gen = match rig
        .sup
        .acquire_lease_ws(conn_handle, "gc-credit", 1)
        .await
        .expect("acquire_lease_ws")
    {
        armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } => generation,
        other => panic!("expected Granted, got {other:?}"),
    };
    let lease = Some((armd::model::HolderLabel::new("gc-credit"), lease_gen));
    let grant = OperatorGrant::unenforced();

    // Run 3 full hardware enter/exit cycles + 2 idempotent inactive exits (verifies zero leaked credits
    // and zero RT frees when GravityCompRun/GravityCompPolicy/tickets are retired via OffloadReclaim).
    for _ in 0..3 {
        let adm = capture_config_admission(&rig.sup, 808, lease_gen, None);
        let enter_rep = gravity_comp_command_with_auth(
            &rig.sup,
            adm,
            lease,
            OperatorRequirement::Required(grant),
            caller,
            true,
            None,
            None,
        )
        .await
        .expect("enter hardware gravity_comp");
        assert!(enter_rep.active);

        let adm_ex = capture_config_admission(&rig.sup, 808, lease_gen, None);
        let _exit_rep = gravity_comp_command_with_auth(
            &rig.sup,
            adm_ex,
            lease,
            OperatorRequirement::NotRequired,
            caller,
            false,
            None,
            None,
        )
        .await
        .expect("exit hardware gravity_comp");
        // Wait for stiff hold Exiting -> MIT -> POS_VEL ModeSwitch to finish
        let dl = Instant::now() + Duration::from_secs(3);
        while rig.sup.get_observation().await.gravity_comp.phase.is_some() {
            assert!(Instant::now() < dl, "timed out waiting for gravity_comp exit handback");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        // Inactive idempotent exit must NOT leak a P-F1 terminal credit
        let adm_idle = capture_config_admission(&rig.sup, 808, lease_gen, None);
        let idle_rep = gravity_comp_command_with_auth(
            &rig.sup,
            adm_idle,
            lease,
            OperatorRequirement::NotRequired,
            caller,
            false,
            None,
            None,
        )
        .await
        .expect("idempotent inactive exit");
        assert!(!idle_rep.active);
    }

    // Confirm P-F1 router received exactly 3 session terminals across the 3 client enters
    // (exits are owner-internal so 0 client router credits are retained or leaked on Exit/ExitFailed).
    let term_count = delivered
        .lock()
        .unwrap()
        .iter()
        .filter(|(c, r)| *c == caller && matches!(r, Reply::Terminal { .. }))
        .count();
    assert_eq!(
        term_count, 3,
        "expected exactly 3 P-F1 router terminals across 3 enter/exit cycles, got {term_count}"
    );

    rig.assert_rt_clean("router terminal credit + zero RT reclaim");
    rig.shutdown().await;
}

// ============================================================================
// 6. Dual-owner MIT profile handover, qualification, activation, & handback parity
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_mit_handover_qualification_runtime_and_handback_parity() {
    // 6a. Transfer gate: active MIT (MitOwner::Active) and lost MIT (MitOwner::Lost) MUST be
    // refused by start_executor with 409 TRANSFER_BLOCKED, while inactive (MitOwner::Off) succeeds.
    {
        let cfg = mit_config_j4();
        let bus = configure_damiao_bus(RAISED_POSE, Duration::from_micros(300), TIMEOUT_2000_COUNTS);
        let drv = build_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        {
            let mut inner = sup.inner().write().await;
            inner.set_calibration(Some(CalibrationFile {
                mit_qualification: serde_json::to_value(valid_mit_qualification_j4(&cfg)).ok(),
                ..Default::default()
            }));
        }
        bus.with(|s| {
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        for _ in 0..10 {
            sup.tick(0.02).await;
            if sup.inner().read().await.mit_active() {
                break;
            }
        }
        assert!(sup.inner().read().await.mit_active(), "expected MIT Active on Legacy before transfer check");
        // Now MIT is Active on Legacy -> start_executor MUST return 409 TRANSFER_BLOCKED
        match sup
            .start_executor(ExecutorConfig::for_tests(PERIOD_50HZ))
            .await
        {
            Err(armd::supervisor::ArmError::Rejected { status: 409, code, .. })
                if code == "TRANSFER_BLOCKED" => {}
            Err(other) => panic!("active MIT handover must be 409 TRANSFER_BLOCKED, got {other:?}"),
            Ok(_) => panic!("active MIT handover unexpectedly succeeded"),
        }

        // Force MitOwner::Lost via simulated Damiao 0xD expiry -> start_executor MUST also refuse 409 TRANSFER_BLOCKED
        bus.with(|s| {
            s.motors[3].enabled = false;
            s.motors[3].state_override = Some(0xD);
            s.push_feedback(3);
        });
        sup.tick(0.02).await;
        match sup
            .start_executor(ExecutorConfig::for_tests(PERIOD_50HZ))
            .await
        {
            Err(armd::supervisor::ArmError::Rejected { status: 409, code, .. })
                if code == "TRANSFER_BLOCKED" => {}
            Err(other) => panic!("lost MIT handover must be 409 TRANSFER_BLOCKED, got {other:?}"),
            Ok(_) => panic!("lost MIT handover unexpectedly succeeded"),
        }
    }

    // 6b. Dual-owner qualification refusal (missing qualification record -> MIT_UNQUALIFIED)
    let mut unqual_codes = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            mit_config_j4(),
            RAISED_POSE,
            OperatorAuth::disabled(),
            None, // no qualification record!
            false,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-unqual", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;
        let rej = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej["type"], "command_reject", "{owner:?}: unqualified MIT enable must reject: {rej}");
        let msg = rej["message"].as_str().unwrap_or("");
        let code = rej["code"].as_str().unwrap_or("");
        assert!(
            code == "MIT_UNQUALIFIED" || msg.contains("MIT_UNQUALIFIED"),
            "{owner:?}: expected MIT_UNQUALIFIED, got {rej}"
        );
        unqual_codes.push(rej["status"].clone());
        rig.assert_rt_clean(&format!("mit unqualified {owner:?}"));
        rig.shutdown().await;
    }
    assert_eq!(unqual_codes[0], unqual_codes[1]);

    // 6c. Dual-owner qualified MIT enable -> activation -> invalid gravity_comp does NOT hand back
    //     MIT -> valid gravity_comp hands back MIT cleanly (no false mit_supervise trip!) -> exit.
    let mut parity_outcomes = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let cfg = mit_config_j4();
        let qual = valid_mit_qualification_j4(&cfg);
        let rig = LiveRig::start(
            owner,
            cfg,
            RAISED_POSE,
            OperatorAuth::disabled(),
            Some(qual),
            false,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-runtime", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Enable torque -> runs MIT qualification + ReadIdentityForEnable + arms + activates MIT on J4!
        let arm_ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: qualified MIT enable must succeed: {arm_ack}");
        assert_eq!(arm_ack["is_torqued"], true);

        // Wait until J4 activates MIT mode on the wire
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let j4_mit = rig.bus.with(|s| s.motors[3].ctrl_mode() == damiao::CTRL_MODE_MIT);
            if j4_mit {
                break;
            }
            assert!(Instant::now() < dl, "{owner:?}: J4 did not activate MIT mode");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        // Hold MIT active for 100 ms to confirm healthy tracking & watchdog continuity
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Armed);

        // Invalid gravity_comp request (scale=99.0) MUST be rejected AND MUST NOT hand back MIT!
        let bad_gc = ws_rpc(
            &mut ws,
            2,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true, "scale": 99.0}),
        )
        .await;
        assert_eq!(bad_gc["type"], "command_reject", "{owner:?}: {bad_gc}");
        assert_eq!(bad_gc["code"], "INVALID_COMMAND", "{owner:?}: {bad_gc}");
        assert_eq!(
            rig.bus.with(|s| s.motors[3].ctrl_mode()),
            damiao::CTRL_MODE_MIT,
            "{owner:?}: invalid gravity_comp request must NOT hand back active MIT on J4"
        );

        // Valid gravity_comp enter -> hands back MIT on J4 -> enters gravity_comp across J1..J6
        // WITHOUT tripping mit_supervise!
        let ok_gc = ws_rpc(
            &mut ws,
            3,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(ok_gc["type"], "command_ack", "{owner:?}: {ok_gc}");
        assert_eq!(ok_gc["control_mode"], "gravity_comp", "{owner:?}: {ok_gc}");
        assert!(
            matches!(
                rig.sup.get_observation().await.safety_state,
                SafetyState::Armed | SafetyState::Moving
            ),
            "{owner:?}: gravity_comp must be operational (Armed/Moving), got {:?}",
            rig.sup.get_observation().await.safety_state
        );

        // Exit gravity_comp cleanly back to POS_VEL (and J4 stays operational)
        let ex_gc = ws_rpc(
            &mut ws,
            4,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": false}),
        )
        .await;
        assert_eq!(ex_gc["type"], "command_ack", "{owner:?}: {ex_gc}");

        let dl = Instant::now() + Duration::from_secs(3);
        while rig.sup.get_observation().await.gravity_comp.phase.is_some() {
            assert!(Instant::now() < dl);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Armed);

        rig.bus.with(|s| {
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            assert_eq!(exp, 0, "{owner:?}: 0 Damiao TIMEOUT=2000 expiries during MIT + gravity_comp handover");
        });
        rig.assert_rt_clean(&format!("mit runtime + handback {owner:?}"));
        parity_outcomes.push((
            arm_ack["is_torqued"].clone(),
            bad_gc["code"].clone(),
            ok_gc["control_mode"].clone(),
        ));
        rig.shutdown().await;
    }
    assert_eq!(parity_outcomes[0], parity_outcomes[1]);
}

// ============================================================================
// 7. Dual-owner MIT expiry recovery (`MitOwner::Lost`) + Rule A′ rest-pose parity
// ============================================================================

async fn feed_bus_ticks_with_clock(
    rig: &LiveRig,
    clock: &MockClock,
    ticks: usize,
    step: Duration,
    mut before_push: impl FnMut(&mut mit_support::FakeBusState),
) {
    for _ in 0..ticks {
        let total_before = rig.stats.releases_total.load(Ordering::Acquire);
        clock.advance(step);
        rig.bus.with(|s| {
            before_push(s);
            s.push_all_feedback();
        });
        // Wait for two completed releases so at least one full release started strictly after
        // `push_all_feedback()` and drained all 7 frames (even when stopped holds immediately
        // refill `s.rx` via `immediate_replies`).
        let target = total_before + 2;
        let dl = Instant::now() + Duration::from_secs(3);
        while rig.stats.releases_total.load(Ordering::Acquire) < target {
            assert!(
                Instant::now() < dl,
                "{:?}: timed out waiting for control loop release (total={} target={} state={:?})",
                rig.kind,
                rig.stats.releases_total.load(Ordering::Acquire),
                target,
                rig.sup.get_observation().await.safety_state,
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_mit_expiry_recovery_and_rule_a_prime_parity() {
    let mut outcomes = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let cfg = mit_config_j4();
        let rest = rest_pose_of(&cfg);
        let qual = valid_mit_qualification_j4(&cfg);
        let clock = MockClock::new();
        let rig = LiveRig::start_with_clock(
            owner,
            cfg.clone(),
            RAISED_POSE, // start AWAY from rest pose!
            OperatorAuth::disabled(),
            Some(qual),
            false,
            clock.clone(),
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-recovery", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Arm & activate MIT on J4 while advancing the driver MockClock by 5 ms per completed
        // control release so Damiao's register-readback quiet period completes deterministically
        // without advancing virtual time during OS preemption.
        let arm_ack = {
            let fut = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/torque", json!({"enable": true}));
            tokio::pin!(fut);
            let mut last_rel = rig.stats.releases_total.load(Ordering::Acquire);
            loop {
                tokio::select! {
                    reply = &mut fut => break reply,
                    _ = tokio::time::sleep(Duration::from_millis(2)) => {
                        let now_rel = rig.stats.releases_total.load(Ordering::Acquire);
                        if now_rel > last_rel {
                            last_rel = now_rel;
                            clock.advance(Duration::from_millis(5));
                        }
                    }
                }
            }
        };
        assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: {arm_ack}");
        let dl = Instant::now() + Duration::from_secs(3);
        let mut last_rel = rig.stats.releases_total.load(Ordering::Acquire);
        while rig.bus.with(|s| {
            s.motors[3].ctrl_mode() != damiao::CTRL_MODE_MIT
                || !matches!(s.motors[3].last_cmd, Some(mit_support::MotorCmd::Mit { .. }))
        }) {
            assert!(Instant::now() < dl, "{owner:?}: timed out waiting for active MIT tracking on J4");
            let now_rel = rig.stats.releases_total.load(Ordering::Acquire);
            if now_rel > last_rel {
                last_rel = now_rel;
                clock.advance(Duration::from_millis(5));
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }

        // Induce J4 0xD expiry fault on the deterministic driver clock: keep J1..J3/J5..J7 fresh
        // across 5 control releases (20 ms virtual spacing) while only J4 is silent, then inject
        // J4's 0xD timeout-expiry reply and wait until Fault latches.
        rig.bus.with(|s| {
            s.motors[3].silent = true;
        });
        let mut silence_rel = rig.stats.releases_total.load(Ordering::Acquire);
        for _ in 0..5 {
            let dl = Instant::now() + Duration::from_secs(3);
            while rig.stats.releases_total.load(Ordering::Acquire) <= silence_rel {
                assert!(Instant::now() < dl, "{owner:?}: timed out waiting for J4 silence tick");
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            silence_rel = rig.stats.releases_total.load(Ordering::Acquire);
            clock.advance(PERIOD_50HZ);
        }
        rig.bus.with(|s| {
            s.motors[3].silent = false;
            s.motors[3].enabled = false;
            s.motors[3].state_override = Some(0xD);
            s.push_feedback(3);
        });
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let obs = rig.sup.get_observation().await;
            if matches!(obs.safety_state, SafetyState::Fault(_)) {
                break;
            }
            assert!(
                Instant::now() < dl,
                "{owner:?}: J4 0xD expiry did not latch Fault: {:?}",
                obs.safety_state
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }

        // Advance past MIT_TRIP_HOLDOFF_MIN (250 ms) on the driver clock, then feed fresh
        // raised-pose feedback across distinct releases so BOTH owners test the real non-rest pose Rule A′ gate.
        clock.advance(Duration::from_millis(300));
        feed_bus_ticks_with_clock(&rig, &clock, 4, PERIOD_50HZ, |_| {}).await;
        let fault_epoch = rig.sup.get_observation().await.epoch_id;

        // 1. Confirmed clear_fault AWAY from rest pose -> Rule A′ MUST refuse with TORQUE_OFF_WOULD_DROP
        //    and emit 0 CMD_DISABLE frames!
        rig.bus.clear_log();
        let rej_drop = ws_rpc(
            &mut ws,
            2,
            gen,
            fault_epoch,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        assert_eq!(rej_drop["type"], "command_reject", "{owner:?}: {rej_drop}");
        let drop_code = rej_drop["code"].as_str().unwrap_or("");
        let drop_msg = rej_drop["message"].as_str().unwrap_or("");
        assert!(
            drop_code == "TORQUE_OFF_WOULD_DROP" || drop_msg.contains("resting pose"),
            "{owner:?}: Rule A′ must refuse MIT recovery away from rest pose, got {rej_drop}"
        );
        assert_ne!(
            rej_drop["reason"].as_str(),
            Some("stale_feedback"),
            "{owner:?}: Rule A′ refusal away from rest pose must be pose-based, not stale_feedback: {rej_drop}"
        );
        let disables_away = rig.bus.with(|s| {
            s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count()
        });
        assert_eq!(disables_away, 0, "{owner:?}: 0 CMD_DISABLE frames may be sent away from rest pose");

        // 2. Move arm to rest pose & feed fresh samples across 4 distinct completed releases
        //    (20 ms virtual spacing) so K=3 rest-pose evidence settles deterministically without
        //    aging past 100 ms; verify UNCONFIRMED clear_fault -> MIT_RECOVERY_CONFIRM_REQUIRED.
        feed_bus_ticks_with_clock(&rig, &clock, 4, PERIOD_50HZ, |s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
            }
        })
        .await;

        let rej_unconfirmed = ws_rpc(
            &mut ws,
            3,
            gen,
            rig.sup.get_observation().await.epoch_id,
            "/api/v1/safety/clear_fault",
            json!({}),
        )
        .await;
        assert_eq!(rej_unconfirmed["type"], "command_reject", "{owner:?}: {rej_unconfirmed}");
        let unconf_code = rej_unconfirmed["code"].as_str().unwrap_or("");
        let unconf_msg = rej_unconfirmed["message"].as_str().unwrap_or("");
        assert!(
            unconf_code == "MIT_RECOVERY_CONFIRM_REQUIRED"
                || unconf_msg.contains("MIT_RECOVERY_CONFIRM_REQUIRED"),
            "{owner:?}: unconfirmed clear_fault in MitOwner::Lost must require confirmation, got {rej_unconfirmed}"
        );

        // 3. Confirmed clear_fault AT rest pose -> clears errors, disables all motors, confirms state 0,
        //    transitions to Idle + MitOwner::Off!
        feed_bus_ticks_with_clock(&rig, &clock, 1, PERIOD_50HZ, |_| {}).await;
        let ok_recover = ws_rpc(
            &mut ws,
            4,
            gen,
            rig.sup.get_observation().await.epoch_id,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        assert_eq!(
            ok_recover["type"], "command_ack",
            "{owner:?}: confirmed MIT recovery at rest pose must succeed: {ok_recover}"
        );

        let after_obs = rig.sup.get_observation().await;
        assert_eq!(after_obs.safety_state, SafetyState::Idle, "{owner:?}: must return to Idle");
        assert!(!after_obs.is_torqued, "{owner:?}: torque must be off after MIT recovery");
        rig.bus.with(|s| {
            for (i, m) in s.motors.iter().enumerate() {
                assert!(!m.enabled, "{owner:?}: J{} must be disabled after MIT recovery", i + 1);
                assert_eq!(m.state_override, None, "{owner:?}: J{} fault state must be cleared", i + 1);
            }
        });

        rig.assert_rt_clean(&format!("mit expiry recovery {owner:?}"));
        outcomes.push((
            rej_drop["type"].clone(),
            rej_unconfirmed["type"].clone(),
            ok_recover["type"].clone(),
            after_obs.is_torqued,
        ));
        rig.shutdown().await;
    }
    assert_eq!(outcomes[0], outcomes[1]);
}

// ============================================================================
// 8. Blocker 1 & Major 2: RequestMitHandBack authority enforcement & moving rearm zero-alloc
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_mit_handback_stale_authority_and_moving_rearm_zero_alloc() {
    use armd::supervisor::MitHandBackReason;

    let cfg = mit_config_j4();
    let qual = valid_mit_qualification_j4(&cfg);
    let rig = LiveRig::start(
        OwnerKind::Executor,
        cfg.clone(),
        RAISED_POSE,
        OperatorAuth::enforced("123456", 1800),
        Some(qual),
        false,
    )
    .await;

    // Acquire lease directly on ClientId(818) so we hold the exact connection label & conn_id
    // for testing all 4 stale-authority gates on RequestMitHandBack (Blocker 1).
    let exec = rig.exec.as_ref().unwrap().clone();
    let caller = ClientId(818);
    exec.open_connection_sync(818).unwrap().unwrap();
    let _sink_tok = exec
        .register_connection_reply_sink(
            caller,
            Arc::new(|_, _| DeliveryDecision::Delivered),
            Some(16),
        )
        .unwrap();
    let conn_handle =
        armd::rt_core::requests::lease::ConnectionHandle::try_new(818, "mit-auth-rearm").unwrap();
    let gen = match rig
        .sup
        .acquire_lease_ws(conn_handle, "mit-auth-rearm", 1)
        .await
        .expect("acquire_lease_ws")
    {
        armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } => generation,
        other => panic!("expected Granted, got {other:?}"),
    };
    let epoch = rig.sup.get_observation().await.epoch_id;

    // Arm via torque_ws -> MIT activates on J4.
    let arm_adm = capture_config_admission(&rig.sup, 818, gen, None);
    let arm_out = rig
        .sup
        .torque_ws(
            conn_handle,
            gen,
            Some(epoch),
            true,
            1,
            Ok(true),
            armd::rt_core::requests::lease::OwnerAuthPolicy::None,
            OperatorGrant::unenforced(),
            arm_adm,
        )
        .await
        .expect("torque_ws");
    assert!(
        format!("{arm_out:?}").contains("Accepted"),
        "arm via torque_ws failed: {arm_out:?}"
    );
    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        if rig.bus.with(|s| s.motors[3].ctrl_mode() == damiao::CTRL_MODE_MIT) {
            break;
        }
        assert!(Instant::now() < dl, "MIT never activated on J4");
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    tokio::time::sleep(Duration::from_millis(60)).await;

    let conn_id = 818u64;
    let lease_holder = Some((armd::model::HolderLabel::new("mit-auth-rearm"), gen));
    let valid_adm = capture_config_admission(&rig.sup, conn_id, gen, None);
    let expired_grant = OperatorGrant::DENIED;

    // (a) Wrong epoch -> rejected BEFORE mutating MIT state (J4 remains MIT).
    let mut bad_epoch_adm = valid_adm;
    bad_epoch_adm.estop_epoch += 99;
    let err_ep = run_executor_mit_hand_back(
        &rig.sup,
        MitHandBackReason::Rearm,
        bad_epoch_adm,
        lease_holder,
        OperatorRequirement::NotRequired,
        ClientId(conn_id),
        Duration::from_secs(1),
    )
    .await
    .expect_err("stale epoch must be rejected");
    assert!(format!("{err_ep:?}").contains("EpochMismatch") || format!("{err_ep}").contains("epoch"), "{err_ep:?}");
    assert_eq!(rig.bus.with(|s| s.motors[3].ctrl_mode()), damiao::CTRL_MODE_MIT);

    // (b) Stale stop_gen -> rejected BEFORE mutating MIT state.
    let mut bad_stop_adm = valid_adm;
    bad_stop_adm.stop_gen += 7;
    let err_stop = run_executor_mit_hand_back(
        &rig.sup,
        MitHandBackReason::Rearm,
        bad_stop_adm,
        lease_holder,
        OperatorRequirement::NotRequired,
        ClientId(conn_id),
        Duration::from_secs(1),
    )
    .await
    .expect_err("stale stop_gen must be rejected");
    assert!(
        format!("{err_stop:?}").contains("STOPPED") || format!("{err_stop:?}").contains("Stopped"),
        "{err_stop:?}"
    );
    assert_eq!(rig.bus.with(|s| s.motors[3].ctrl_mode()), damiao::CTRL_MODE_MIT);

    // (c) Wrong lease generation -> rejected BEFORE mutating MIT state.
    let bad_lease = Some((armd::model::HolderLabel::new("mit-auth-rearm"), gen + 5));
    let err_lease = run_executor_mit_hand_back(
        &rig.sup,
        MitHandBackReason::Rearm,
        valid_adm,
        bad_lease,
        OperatorRequirement::NotRequired,
        ClientId(conn_id),
        Duration::from_secs(1),
    )
    .await
    .expect_err("wrong lease must be rejected");
    assert!(format!("{err_lease:?}").contains("LEASE_LOST"), "{err_lease:?}");
    assert_eq!(rig.bus.with(|s| s.motors[3].ctrl_mode()), damiao::CTRL_MODE_MIT);

    // (c2) Valid lease_holder tuple paired with stale/mismatched admission.lease_gen -> rejected (R2 M1).
    let mut mismatched_adm = valid_adm;
    mismatched_adm.lease_gen = gen + 99;
    let err_mismatch = run_executor_mit_hand_back(
        &rig.sup,
        MitHandBackReason::Rearm,
        mismatched_adm,
        lease_holder,
        OperatorRequirement::NotRequired,
        ClientId(conn_id),
        Duration::from_secs(1),
    )
    .await
    .expect_err("mismatched admission lease_gen must be rejected");
    assert!(format!("{err_mismatch:?}").contains("LEASE_LOST"), "{err_mismatch:?}");
    assert_eq!(rig.bus.with(|s| s.motors[3].ctrl_mode()), damiao::CTRL_MODE_MIT);

    // (d) Expired operator grant when OperatorRequirement::Required -> 403 OPERATOR_REQUIRED, MIT unchanged.
    let err_op = run_executor_mit_hand_back(
        &rig.sup,
        MitHandBackReason::GravityCompEntry,
        valid_adm,
        lease_holder,
        OperatorRequirement::Required(expired_grant),
        ClientId(conn_id),
        Duration::from_secs(1),
    )
    .await
    .expect_err("expired operator grant must be rejected");
    assert!(format!("{err_op:?}").contains("OPERATOR_REQUIRED"), "{err_op:?}");
    assert_eq!(rig.bus.with(|s| s.motors[3].ctrl_mode()), damiao::CTRL_MODE_MIT);

    // Release programmatic lease, acquire on WS, jog while MIT is active, and trigger rearm
    // (`/api/v1/torque` enable:true) while moving -> exercises moving rearm refusal &
    // `replace_active_trajectory(None)` with `AllocCounts::ZERO` on `armd-control` (Major 2)!
    let _ = rig.sup.release_lease_ws(conn_handle, gen).await;
    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "mit-rearm-ws", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let ws_gen = granted["generation"].as_u64().unwrap();
    let ws_epoch = rig.sup.get_observation().await.epoch_id;

    let mut target = RAISED_POSE.to_vec();
    target[3] += 0.35;
    let jog_ack = ws_rpc(
        &mut ws,
        1,
        ws_gen,
        ws_epoch,
        "/api/v1/motion/jog",
        json!({"target_positions": target, "duration_secs": 1.5, "speed_scale": 1.0}),
    )
    .await;
    assert_eq!(jog_ack["type"], "command_ack", "jog while MIT active: {jog_ack}");
    tokio::time::sleep(Duration::from_millis(60)).await;

    let rearm_rej = ws_rpc(&mut ws, 2, ws_gen, ws_epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(
        rearm_rej["type"], "command_reject",
        "rearm while MIT moving must be refused: {rearm_rej}"
    );
    let msg = rearm_rej["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("MIT_HAND_BACK_FAILED") || msg.contains("at rest"),
        "expected MIT_HAND_BACK_FAILED while moving, got {rearm_rej}"
    );
    // Wait for automatic brake-to-rest + AuthorizationRevoked handback back to POS_VEL.
    let dl = Instant::now() + Duration::from_secs(3);
    while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_POS_VEL {
        assert!(Instant::now() < dl, "MIT never handed back after moving rearm refusal");
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    rig.assert_rt_clean("MIT stale authority + moving rearm zero-alloc");
    rig.shutdown().await;
}

// ============================================================================
// 9. Major 1 & Major 3: Mid-tick ModeSwitch / ExitFailed watchdog continuity &
//    tracking rejection fallback zero-alloc on RT executor
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_watchdog_continuity_exit_failed_and_tracking_rejection_zero_alloc() {
    // Part A: Force ExitFailed (non-stationary velocity when exit_hold_ms finishes) ->
    // verify 0 Damiao TIMEOUT expiries and continuous stiff MIT holds (no 40ms gap on the
    // ExitFailed transition tick nor on the ModeSwitch admission tick), then settle to rest
    // and verify clean retry -> POS_VEL handback with 0 RT allocs!
    {
        let mut cfg = ArmConfig::rebot_dm();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        cfg.joint_tracking = Some(jt);
        let rig = LiveRig::start(
            OwnerKind::Executor,
            cfg,
            INSIDE_RAISED_POSE,
            OperatorAuth::disabled(),
            None,
            true,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-exitfail", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        let ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let dl = Instant::now() + Duration::from_secs(2);
        while rig.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
            assert!(Instant::now() < dl);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        // Request exit while reporting non-stationary velocity so exit_hold + settle expires
        // into ExitFailed (testing Major 1: ExitFailed tick must STILL emit stiff MIT hold!).
        rig.clear_bus_log();
        rig.bus.with(|s| {
            s.motors[2].v = 0.40; // exceeds entry_max_velocity
        });
        let ack_ex = ws_rpc(&mut ws, 2, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": false})).await;
        assert_eq!(ack_ex["type"], "command_ack", "{ack_ex}");

        let dl_fail = Instant::now() + Duration::from_secs(3);
        loop {
            let obs = rig.sup.get_observation().await;
            if obs.gravity_comp.phase.as_deref() == Some("exit_failed") {
                break;
            }
            assert!(Instant::now() < dl_fail, "expected ExitFailed under sustained velocity: {:?}", obs.gravity_comp);
            tokio::time::sleep(Duration::from_millis(20)).await;
        }

        // Stop velocity so the periodic retry succeeds and completes MIT -> POS_VEL ModeSwitch.
        rig.bus.with(|s| {
            s.motors[2].v = 0.0;
        });
        let dl_done = Instant::now() + Duration::from_secs(3);
        while rig.sup.get_observation().await.gravity_comp.phase.is_some() {
            assert!(Instant::now() < dl_done, "ExitFailed retry never completed POS_VEL handback");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }

        rig.bus.with(|s| {
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            assert_eq!(exp, 0, "0 TIMEOUT expiries across ExitFailed + retry ModeSwitch");
            for j in 0..6 {
                assert_eq!(s.motors[j].ctrl_mode(), damiao::CTRL_MODE_POS_VEL);
            }
        });
        rig.assert_rt_clean("ExitFailed stiff hold continuity + retry ModeSwitch");
        rig.shutdown().await;
    }

    // Part B (Major 3): Trigger TrackingReject::JointLimit on RT executor (PositionLead) and
    // verify BOTH that the fallback ramp path executed AND that it performed 0 heap ops!
    {
        let mut cfg = ArmConfig::rebot_dm();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        // Make J1 PositionLead with a huge lead gain so a normal jog near the limit triggers
        // TrackingReject::JointLimit inside the RT tick.
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.08;
        jt.joints[0].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        // Set tight J1 upper limit just past RAISED_POSE[0] so lead overshoots it.
        cfg.limits[0].max_position = RAISED_POSE[0] + 0.025;
        // Fixture property: RAISED_POSE places link3 ~8 mm below default floor_z=0.0; widen floor like :2832/:5561.
        let ws_cfg = cfg.workspace.as_mut().expect("rebot_dm has workspace");
        let ev0 = armd::chain::WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws_cfg, &cfg.camera_mount, cfg.tcp_offset);
        let mut c0 = ev0.alloc_buf();
        ev0.eval_into(&RAISED_POSE, &mut c0, "fixture").unwrap();
        let l3_d = c0.as_slice().iter().enumerate().find_map(|(s, &c)| {
            let f = ev0.describe_failure(s, c, (-c).max(0.0), 0.0, "fixture");
            (f.detail.geometry_id.as_deref() == Some("capsule:link3") && f.detail.constraint_id.as_deref() == Some("floor_z")).then_some((-c).max(0.0))
        }).expect("link3 floor_z slot");
        assert!((l3_d - 0.008).abs() < 0.001, "RAISED_POSE default-floor link3 intrusion ~8 mm: {l3_d}");
        ws_cfg.floor_z_m = -1.0;

        let rig = LiveRig::start(OwnerKind::Executor, cfg, RAISED_POSE, OperatorAuth::disabled(), None, true).await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(&mut ws, json!({"type": "acquire_lease", "client_id": "trk-rej-alloc", "seq": 1}), &["lease_granted"]).await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Jog J1 right up to max_position; PositionLead pushes target past limit -> fallback ramp.
        let mut target = RAISED_POSE.to_vec();
        target[0] = RAISED_POSE[0] + 0.024;
        let ack = ws_rpc(
            &mut ws,
            1,
            gen,
            epoch,
            "/api/v1/motion/jog",
            json!({"target_positions": target, "duration_secs": 0.25, "speed_scale": 1.0}),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let dl_rej = Instant::now() + Duration::from_secs(2);
        let obs_rej = loop {
            let obs = rig.sup.get_observation().await;
            if matches!(obs.safety_state, SafetyState::Fault(_)) {
                break obs;
            }
            assert!(Instant::now() < dl_rej, "PositionLead TrackingReject did not latch Fault: {obs:?}");
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        assert!(
            obs_rej.fault.as_ref().is_some_and(|f| {
                (f.code == FaultCode::JointLimit
                    && f.message.as_str().contains("Joint tracking output rejected"))
                    || (f.code == FaultCode::ServoNoBrake
                        && f.message.as_str().contains("Joint tracking fallback cannot brake"))
            }),
            "expected TrackingReject / fallback braking fault detail, got {:?}",
            obs_rej.fault
        );

        rig.assert_rt_clean("PositionLead tracking limit/fallback zero-alloc");
        rig.shutdown().await;
    }
}

// ============================================================================
// 10. Majors 7 & 8: Multi-release delayed-disable MIT recovery & 1 s expiry reset
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_mit_recovery_multirelease_delayed_disable_and_1s_expiry() {
    let cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let qual = valid_mit_qualification_j4(&cfg);
    let rig = LiveRig::start(
        OwnerKind::Executor,
        cfg.clone(),
        rest,
        OperatorAuth::disabled(),
        Some(qual),
        false,
    )
    .await;

    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "mit-rec-retry", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = granted["generation"].as_u64().unwrap();

    // Helper: arm, wait for MIT Active on J4, then induce 0xD expiry -> MitOwner::Lost.
    let mut req_id = 1u64;
    for case_idx in 0..2 {
        let ep = rig.sup.get_observation().await.epoch_id;
        let arm_ack = ws_rpc(&mut ws, req_id, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        req_id += 1;
        assert_eq!(arm_ack["type"], "command_ack", "case {case_idx}: {arm_ack}");

        let dl = Instant::now() + Duration::from_secs(3);
        while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
            assert!(Instant::now() < dl, "case {case_idx}: MIT did not activate");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        tokio::time::sleep(Duration::from_millis(80)).await;

        induce_j4_mit_expiry_fault(&rig, OwnerKind::Executor).await;
        // Wait past MIT_TRIP_HOLDOFF_MIN (250 ms) and feed fresh rest-pose feedback.
        tokio::time::sleep(Duration::from_millis(300)).await;
        for _ in 0..5 {
            rig.bus.with(|s| {
                for (i, m) in s.motors.iter_mut().enumerate() {
                    m.q = rest[i];
                    m.v = 0.0;
                }
                s.push_all_feedback();
            });
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let fault_epoch = rig.sup.get_observation().await.epoch_id;

        if case_idx == 0 {
            // Case 0: Delay J1 disable reply across multiple RT releases (`drop_torque_frames = 2`)
            // while keeping rest-pose feedback fresh (30 ms cadence) -> spans multiple bounded RT
            // releases while single WS clear_fault retries within the 1 s lifetime and succeeds!
            rig.bus.with(|s| {
                s.motors[0].drop_torque_frames = 2;
                s.push_all_feedback();
            });
            let keep_fresh = Arc::new(AtomicBool::new(true));
            let kf_flag = Arc::clone(&keep_fresh);
            let kf_bus = rig.bus.clone();
            let feeder = tokio::spawn(async move {
                while kf_flag.load(Ordering::Acquire) {
                    kf_bus.with(|s| {
                        for (i, m) in s.motors.iter_mut().enumerate() {
                            m.q = rest[i];
                            m.v = 0.0;
                        }
                        s.push_all_feedback();
                    });
                    tokio::time::sleep(Duration::from_millis(30)).await;
                }
            });
            let ok = ws_rpc(
                &mut ws,
                req_id,
                gen,
                fault_epoch,
                "/api/v1/safety/clear_fault",
                json!({"mit_recovery": "torque_off_all"}),
            )
            .await;
            keep_fresh.store(false, Ordering::Release);
            let _ = feeder.await;
            req_id += 1;
            assert_eq!(ok["type"], "command_ack", "multi-release delayed disable must succeed: {ok}");
            assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Idle);
        } else {
            // Case 1: Drop 500 disable frames on J1 while keeping fresh rest-pose feedback flowing
            // so Rule A′ freshness passes and the 1 s `DisableRequestExpired` lifetime is what
            // terminates recovery & resets driver state; restoring delivery allows a fresh RPC!
            rig.bus.with(|s| {
                s.motors[0].drop_torque_frames = 500;
            });
            let keep_fresh = Arc::new(AtomicBool::new(true));
            let kf_flag = Arc::clone(&keep_fresh);
            let kf_bus = rig.bus.clone();
            let feeder = tokio::spawn(async move {
                while kf_flag.load(Ordering::Acquire) {
                    kf_bus.with(|s| {
                        for (i, m) in s.motors.iter_mut().enumerate() {
                            m.q = rest[i];
                            m.v = 0.0;
                        }
                        s.push_all_feedback();
                    });
                    tokio::time::sleep(Duration::from_millis(30)).await;
                }
            });
            let t0 = Instant::now();
            let rej = ws_rpc(
                &mut ws,
                req_id,
                gen,
                fault_epoch,
                "/api/v1/safety/clear_fault",
                json!({"mit_recovery": "torque_off_all"}),
            )
            .await;
            keep_fresh.store(false, Ordering::Release);
            let _ = feeder.await;
            req_id += 1;
            assert_eq!(rej["type"], "command_reject", "unresponsive motor must expire at 1 s: {rej}");
            assert!(
                t0.elapsed() >= Duration::from_millis(900),
                "1 s lifetime should not expire prematurely ({:?}): {rej}",
                t0.elapsed()
            );

            // Restore J1 disable delivery and feed fresh rest-pose samples across 3 ticks so
            // Rule A′ freshness passes, then issue a brand-new clear_fault -> starts fresh & succeeds!
            rig.bus.with(|s| {
                s.motors[0].drop_torque_frames = 0;
            });
            for _ in 0..4 {
                rig.bus.with(|s| {
                    for (i, m) in s.motors.iter_mut().enumerate() {
                        m.q = rest[i];
                        m.v = 0.0;
                    }
                    s.push_all_feedback();
                });
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let ep2 = rig.sup.get_observation().await.epoch_id;
            let ok2 = ws_rpc(
                &mut ws,
                req_id,
                gen,
                ep2,
                "/api/v1/safety/clear_fault",
                json!({"mit_recovery": "torque_off_all"}),
            )
            .await;
            assert_eq!(ok2["type"], "command_ack", "fresh clear_fault after 1 s expiry must succeed: {ok2}");
            assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Idle);
        }
    }

    rig.assert_rt_clean("multi-release MIT recovery + 1 s expiry reset");
    rig.shutdown().await;
}
