
// ============================================================================
// 24. Plan Review Major 3: Whole-release and wake zero-alloc proof under
//     OWNER_EXECUTOR with occupied >256-slot workspace buffers, stalled consumers,
//     gravity-comp lifecycle, tracking rejection, operator revocation, MIT
//     expiry recovery, and terminal retirement.
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_whole_release_and_wake_zero_alloc_lock_stalled_consumers_gravity_mit() {
    // Boxed: the merged observation/torque state made this future overflow the 2 MiB test-thread stack.
    Box::pin(async move {
    let mut cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let qual = valid_mit_qualification_j4(&cfg);
    // Add PositionLead on J1 + >256-slot workspace (box + 30 end points + 2 keepout boxes)
    if let Some(jt) = cfg.joint_tracking.as_mut() {
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.08;
        jt.joints[0].max_lead_rad = 0.03;
    }
    cfg.limits[0].max_position = RAISED_POSE[0] + 0.14;
    let mut ws_cfg = ArmConfig::rebot_dm().workspace.expect("rebot_dm has workspace");
    ws_cfg.floor_z_m = -1.0;
    ws_cfg.box_min_m = [-1.5, -1.5, -1.0];
    ws_cfg.box_max_m = [1.5, 1.5, 1.5];
    ws_cfg.max_reach_m = Some(2.0);
    ws_cfg.check_points_end_m = (0..30).map(|i| [0.0001 * i as f32, 0.0, 0.0]).collect();
    ws_cfg.keepout_boxes = vec![
        KeepoutBox {
            name: "stalled_obs_a".into(),
            min_m: [0.80, 0.80, 0.80],
            max_m: [0.95, 0.95, 0.95],
        },
        KeepoutBox {
            name: "stalled_obs_b".into(),
            min_m: [-0.95, 0.80, 0.80],
            max_m: [-0.80, 0.95, 0.95],
        },
    ];
    let eval = armd::chain::WorkspaceEvaluator::new_with_tcp(
        &cfg.arm_model,
        &ws_cfg,
        &cfg.camera_mount,
        cfg.tcp_offset,
    );
    assert!(
        eval.total_slots > armd::kinematics::MAX_STACK_WORKSPACE_SLOTS,
        "workspace must exceed 256 slots, got {}",
        eval.total_slots
    );
    cfg.workspace = Some(ws_cfg);

    let auth = OperatorAuth::enforced("123456", 1800);
    let rig = LiveRig::start(
        OwnerKind::Executor,
        cfg,
        RAISED_POSE,
        auth.clone(),
        Some(qual),
        false,
    )
    .await;
    let exec = rig.exec.as_ref().unwrap().clone();

    // 5. Operator grant revocation refusal on gravity-comp entry (explicitly asserted).
    {
        let client_rev = ClientId(909);
        exec.open_connection_sync(909).unwrap().unwrap();
        let _rev_sink = exec
            .register_connection_reply_sink(
                client_rev,
                Arc::new(|_, _| DeliveryDecision::Delivered),
                Some(8),
            )
            .unwrap();
        let conn_rev = armd::rt_core::requests::lease::ConnectionHandle::try_new(909, "rev-gc").unwrap();
        let rev_gen = match rig
            .sup
            .acquire_lease_ws(conn_rev, "rev-gc", 1)
            .await
            .expect("acquire_lease_ws")
        {
            armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } => generation,
            other => panic!("expected Granted, got {other:?}"),
        };
        let (tok_rev, _) = auth.unlock("123456").unwrap();
        let grant_rev = auth.operator_grant(Some(&tok_rev));
        auth.lock(Some(&tok_rev));
        let adm_rev = capture_config_admission(&rig.sup, 909, rev_gen, None);
        let err_rev = gravity_comp_command_with_auth(
            &rig.sup,
            adm_rev,
            Some((armd::model::HolderLabel::new("rev-gc"), rev_gen)),
            OperatorRequirement::Required(grant_rev),
            client_rev,
            true,
            None,
            None,
        )
        .await
        .expect_err("revoked OperatorGrant must refuse gravity-comp entry");
        match err_rev {
            armd::ArmError::Rejected { status: 403, code, .. } => {
                assert_eq!(code, "OPERATOR_REQUIRED");
            }
            other => panic!("expected 403 OPERATOR_REQUIRED, got {other:?}"),
        }
        assert_ne!(rig.sup.get_observation().await.control_mode, ControlMode::GravityComp);
        let _ = rig.sup.release_lease_ws(conn_rev, rev_gen).await;
    }

    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "whole-rel-gc-mit", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = granted["generation"].as_u64().unwrap();

    // Unlock operator, authenticate WS, and arm (J4 enters MIT).
    let tok = unlock_operator_token(&rig.base_url, "123456").await;
    let auth_ack = ws_send_wait_types(&mut ws, json!({"type": "auth", "seq": 2, "token": tok}), &["auth_ack"]).await;
    assert_eq!(auth_ack["role"], "operator");
    let ep0 = rig.sup.get_observation().await.epoch_id;
    let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");
    let dl_mit = Instant::now() + Duration::from_secs(3);
    while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
        assert!(Instant::now() < dl_mit);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    tokio::time::sleep(Duration::from_millis(60)).await;

    // 4. Tracking rejection / fallback braking with >256 workspace boxes while consumer is stalled.
    //    Runs with J4 MIT active right after initial arm; after clearing JointLimit + re-arming,
    //    we exercise gravity-comp entry/active/exit, park to rest, and MIT expiry recovery.
    let mut target_rej = RAISED_POSE.to_vec();
    target_rej[0] = RAISED_POSE[0] + 0.138;
    let jog_ack = ws_rpc(
        &mut ws,
        2,
        gen,
        rig.sup.get_observation().await.epoch_id,
        "/api/v1/motion/jog",
        json!({"target_positions": target_rej, "duration_secs": 0.25, "speed_scale": 1.0}),
    )
    .await;
    assert_eq!(jog_ack["type"], "command_ack", "{jog_ack}");
    let seq_fb0 = rig.sup.hub().published_seq();
    let (rel_fb, jh_fb) = pause_hub(&rig.sup);
    let dl_stalled = Instant::now() + Duration::from_secs(2);
    while rig.sup.hub().published_seq() < seq_fb0 + 16 {
        assert!(Instant::now() < dl_stalled);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    rel_fb.send(()).unwrap();
    jh_fb.join().unwrap();

    let dl_fault = Instant::now() + Duration::from_secs(2);
    let obs_rej = loop {
        let o = rig.sup.get_observation().await;
        if matches!(o.safety_state, SafetyState::Fault(_)) {
            break o;
        }
        assert!(Instant::now() < dl_fault, "TrackingReject did not fire: {o:?}");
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

    // Clear JointLimit fault and re-arm (activates MIT on J4).
    let clr_jl = ws_rpc(
        &mut ws,
        3,
        gen,
        obs_rej.epoch_id,
        "/api/v1/safety/clear_fault",
        json!({}),
    )
    .await;
    assert_eq!(clr_jl["type"], "command_ack", "{clr_jl}");
    let rearm_gc = ws_rpc(
        &mut ws,
        4,
        gen,
        rig.sup.get_observation().await.epoch_id,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(rearm_gc["type"], "command_ack", "{rearm_gc}");
    let dl_mit_gc = Instant::now() + Duration::from_secs(3);
    while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
        assert!(Instant::now() < dl_mit_gc);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    tokio::time::sleep(Duration::from_millis(60)).await;

    // 1. Gravity-comp entry (hands back MIT on J4 -> ModeSwitch POS_VEL->MIT -> Active).
    let enter_ack = ws_rpc(
        &mut ws,
        5,
        gen,
        rig.sup.get_observation().await.epoch_id,
        "/api/v1/mode/gravity_comp",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(enter_ack["type"], "command_ack", "{enter_ack}");
    assert_eq!(enter_ack["control_mode"], "gravity_comp");

    // 2. Active gravity-comp output ticks while `StateHub` consumer is stalled (`reader_guard()`).
    let dl_act = Instant::now() + Duration::from_secs(2);
    while rig.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
        assert!(Instant::now() < dl_act);
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let seq_gc0 = rig.sup.hub().published_seq();
    let (rel_gc, jh_gc) = pause_hub(&rig.sup);
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        rig.sup.hub().published_seq() >= seq_gc0 + 3,
        "gravity_comp output releases must keep publishing while reader_guard is held"
    );
    rel_gc.send(()).unwrap();
    jh_gc.join().unwrap();
    assert_eq!(
        rig.sup.get_observation().await.gravity_comp.phase.as_deref(),
        Some("active")
    );

    // 3. Gravity-comp exit/handback (ModeSwitch MIT -> Position).
    let exit_ack = ws_rpc(
        &mut ws,
        6,
        gen,
        rig.sup.get_observation().await.epoch_id,
        "/api/v1/mode/gravity_comp",
        json!({"enable": false}),
    )
    .await;
    assert_eq!(exit_ack["type"], "command_ack", "{exit_ack}");
    let dl_pos = Instant::now() + Duration::from_secs(3);
    loop {
        let o = rig.sup.get_observation().await;
        if o.gravity_comp.phase.is_none()
            && o.control_mode == ControlMode::Position
            && o.gravity_comp.blocker.is_none()
        {
            break;
        }
        assert!(Instant::now() < dl_pos);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    // Move cleanly to rest pose while J4 MIT is re-activated after gravity_comp exit so Step 6
    // exercises MIT expiry recovery at rest (Rule A′), then restore follow_commands = false.
    rig.bus.with(|s| {
        s.follow_commands = true;
    });
    let ep_move = rig.sup.get_observation().await.epoch_id;
    let move_rest = ws_rpc(
        &mut ws,
        7,
        gen,
        ep_move,
        "/api/v1/motion/jog",
        json!({"target_positions": rest.to_vec(), "duration_secs": 0.20, "speed_scale": 1.0}),
    )
    .await;
    assert_eq!(move_rest["type"], "command_ack", "{move_rest}");
    let move_id = move_rest["action_id"].as_u64();
    let dl_rest = Instant::now() + Duration::from_secs(3);
    loop {
        let o = rig.sup.get_observation().await;
        if o.action.as_ref().is_some_and(|a| Some(a.id) == move_id && !a.is_running()) {
            assert_eq!(o.action.as_ref().map(|a| a.state.as_str()), Some("done"), "{o:?}");
            break;
        }
        assert!(Instant::now() < dl_rest, "jog to rest stalled: {o:?}");
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    rig.bus.with(|s| {
        s.follow_commands = false;
    });
    let dl_mit2 = Instant::now() + Duration::from_secs(3);
    while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
        assert!(Instant::now() < dl_mit2);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    tokio::time::sleep(Duration::from_millis(60)).await;

    // 6. MIT expiry recovery (at rest pose).
    induce_j4_mit_expiry_fault(&rig, OwnerKind::Executor).await;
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
    let rec_ack = ws_rpc(
        &mut ws,
        8,
        gen,
        rig.sup.get_observation().await.epoch_id,
        "/api/v1/safety/clear_fault",
        json!({"mit_recovery": "torque_off_all"}),
    )
    .await;
    assert_eq!(rec_ack["type"], "command_ack", "MIT expiry recovery failed: {rec_ack}");
    let obs_idle = rig.sup.get_observation().await;
    assert_eq!(obs_idle.safety_state, SafetyState::Idle);
    assert!(!obs_idle.is_torqued);

    // 7. Stalled consumers:
    //    (a) Stalled `StateHub::reader_guard()` holds `armd-dispatch` on `hub.latest()` while
    //        `armd-control` finishes `jog_ret` across >= 8 releases with 0 RT allocs/locks.
    //    (b) Stalled router `ConnectionReplySink` (`DeliveryDecision::Backpressured`) holds
    //        delivery while the exact `jog_stall_id` terminal ALREADY retires from `broker`
    //        (`broker.stats().retired` increments STRICTLY BEFORE dropping backpressure!),
    //        then un-stalling delivers that exact terminal (`terminals_delivered` increments).
    let rearm2 = ws_rpc(&mut ws, 9, gen, obs_idle.epoch_id, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(rearm2["type"], "command_ack", "{rearm2}");
    let dl_mit3 = Instant::now() + Duration::from_secs(3);
    while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT
        || rig.sup.get_observation().await.gravity_comp.blocker.is_some()
    {
        assert!(Instant::now() < dl_mit3);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    rig.bus.with(|s| {
        s.follow_commands = true;
    });
    let _ = ws_send_wait_types(
        &mut ws,
        json!({"type": "release_lease", "client_id": "whole-rel-gc-mit", "generation": gen, "seq": 11}),
        &["lease_released"],
    )
    .await;
    {
        let client_hub = ClientId(911);
        exec.open_connection_sync(911).unwrap().unwrap();
        let hub_stall_terminals = Arc::new(Mutex::new(Vec::<(u64, armd::rt_core::broker::Outcome)>::new()));
        let hub_term_cb = Arc::clone(&hub_stall_terminals);
        let _hub_sink_guard = exec
            .register_connection_reply_sink(
                client_hub,
                Arc::new(move |_, reply| {
                    if let Reply::Terminal { action, outcome, .. } = reply {
                        hub_term_cb.lock().unwrap().push((action.0, outcome));
                    }
                    DeliveryDecision::Delivered
                }),
                Some(8),
            )
            .unwrap();
        let conn_hub =
            armd::rt_core::requests::lease::ConnectionHandle::try_new(911, "stall-hub").unwrap();
        let hub_gen = match rig
            .sup
            .acquire_lease_ws(conn_hub, "stall-hub", 1)
            .await
            .expect("acquire_lease_ws")
        {
            armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } => generation,
            other => panic!("expected Granted, got {other:?}"),
        };
        let retired_before_7a = {
            let mut b = exec.broker().lock().unwrap();
            b.reclaim_plans();
            b.stats().retired
        };
        let mut adm_h = rig.sup.capture_admission_stamp();
        adm_h.connection_id = 911;
        adm_h.lease_gen = hub_gen;
        let snap_h = armd::rt_core::requests::actions::ActionSnapshot::capture(
            &rig.sup,
            adm_h,
            Instant::now() + Duration::from_secs(5),
        )
        .await
        .unwrap();
        let g_hub = armd::rt_core::requests::actions::prepare_gripper(
            &snap_h,
            &json!({"command": "move", "fraction": 0.15, "speed": 1.0}),
            armd::supervisor::GripperBaselineCmd::None,
        )
        .unwrap();
        let slot_h = g_hub.to_plan_slot(None).unwrap();
        let write_h = |dst: &mut armd::rt_core::ops::PlanSlot| *dst = slot_h.clone();

        // Acquire `StateHub::reader_guard()` STRICTLY BEFORE submitting the action so admission,
        // ACK, execution, retirement, and exact terminal observation all happen strictly while
        // the StateHub stall is in effect (zero pre-stall completion race).
        let seq_ret0 = rig.sup.hub().published_seq();
        let (rel_ret, jh_ret) = pause_hub(&rig.sup);
        let (_req_h, mut ack_rx_h, guard_h) = exec
            .submit_external_action(
                client_hub,
                1,
                snap_h.owner.authority,
                Instant::now() + Duration::from_secs(5),
                armd::rt_core::requests::actions::ActionSubmit::InstallPrepared {
                    write: &write_h,
                    kind: armd::rt_core::requests::actions::PreparedActionKind::Gripper,
                    prepared_boot: exec.boot(),
                    admission_request_id: adm_h.request_id,
                    check_workspace_revision: false,
                    poses_revision: None,
                    calibration_revision: None,
                    gripper_calib_revision: g_hub.stamp.gripper_calib_revision,
                    power_budget_revision: None,
                },
                armd::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let ack_dl = Instant::now() + Duration::from_secs(2);
        let ack_h = loop {
            exec.pump_broker_replies();
            match ack_rx_h.try_recv() {
                Ok(r) => break r.unwrap(),
                Err(tokio::sync::oneshot::error::TryRecvError::Empty) => {
                    assert!(
                        Instant::now() < ack_dl,
                        "timed out waiting for StateHub-stall action ACK before terminal check"
                    );
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                Err(tokio::sync::oneshot::error::TryRecvError::Closed) => {
                    panic!("ACK channel closed before StateHub-stall action ACK arrived");
                }
            }
        };
        let _ = guard_h.confirm_enqueued();
        let hub_action_id = match ack_h {
            armd::rt_core::broker::Reply::Ack { action: Some(aid), .. } => aid.0,
            other => panic!("expected Ack(Some(action_id)), got {other:?}"),
        };

        let dl_ret = Instant::now() + Duration::from_secs(3);
        loop {
            exec.pump_broker_replies();
            let retired_now = {
                let mut b = exec.broker().lock().unwrap();
                b.reclaim_plans();
                b.stats().retired
            };
            let exact_term_seen = hub_stall_terminals
                .lock()
                .unwrap()
                .iter()
                .any(|&(aid, out)| aid == hub_action_id && out == armd::rt_core::broker::Outcome::Completed);
            if rig.sup.hub().published_seq() >= seq_ret0 + 16
                && retired_now > retired_before_7a
                && exact_term_seen
            {
                break;
            }
            assert!(
                Instant::now() < dl_ret,
                "action {hub_action_id} did not emit its exact terminal and retire while StateHub reader_guard was held (terminals={:?}, retired={retired_now} vs {retired_before_7a})",
                hub_stall_terminals.lock().unwrap()
            );
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        assert!(
            hub_stall_terminals
                .lock()
                .unwrap()
                .contains(&(hub_action_id, armd::rt_core::broker::Outcome::Completed)),
            "exact target terminal id {hub_action_id} must be observed strictly BEFORE dropping StateHub::reader_guard()"
        );
        let retired_during_stall = {
            let mut b = exec.broker().lock().unwrap();
            b.reclaim_plans();
            b.stats().retired
        };
        assert!(
            retired_during_stall > retired_before_7a,
            "action {hub_action_id} plan must retire in broker strictly BEFORE dropping StateHub::reader_guard() ({retired_during_stall} vs {retired_before_7a})"
        );
        rel_ret.send(()).unwrap();
        jh_ret.join().unwrap();

        let dl_done = Instant::now() + Duration::from_secs(2);
        loop {
            let obs_done = rig.sup.get_observation().await;
            if obs_done
                .action
                .as_ref()
                .is_some_and(|a| a.id == hub_action_id && !a.is_running())
            {
                assert_eq!(obs_done.action.as_ref().map(|a| a.state.as_str()), Some("done"), "{obs_done:?}");
                break;
            }
            assert!(Instant::now() < dl_done, "exact action {hub_action_id} did not settle: obs={obs_done:?}");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        let _ = rig.sup.release_lease_ws(conn_hub, hub_gen).await;
    }

    // (b) Stalled router sink (`DeliveryDecision::Backpressured`): verify exact `stall_action_id`
    //     is observed in `backpressured_ids` and retired BEFORE `stall_sink` is released, and
    //     that exact `stall_action_id` is delivered after releasing backpressure!
    {
        let client_stall = ClientId(910);
        exec.open_connection_sync(910).unwrap().unwrap();
        let stall_sink = Arc::new(AtomicBool::new(true));
        let stall_cb = Arc::clone(&stall_sink);
        let backpressured_ids = Arc::new(Mutex::new(Vec::<u64>::new()));
        let backpressured_cb = Arc::clone(&backpressured_ids);
        let delivered_ids = Arc::new(Mutex::new(Vec::<u64>::new()));
        let delivered_cb = Arc::clone(&delivered_ids);
        let _stall_guard = exec
            .register_connection_reply_sink(
                client_stall,
                Arc::new(move |_, reply| {
                    if stall_cb.load(Ordering::Acquire) {
                        if let Reply::Terminal { action, .. } = reply {
                            backpressured_cb.lock().unwrap().push(action.0);
                        }
                        return DeliveryDecision::Backpressured;
                    }
                    if let Reply::Terminal { action, .. } = reply {
                        delivered_cb.lock().unwrap().push(action.0);
                    }
                    DeliveryDecision::Delivered
                }),
                Some(8),
            )
            .unwrap();
        let conn_stall =
            armd::rt_core::requests::lease::ConnectionHandle::try_new(910, "stall-sink").unwrap();
        let stall_gen = match rig
            .sup
            .acquire_lease_ws(conn_stall, "stall-sink", 1)
            .await
            .expect("acquire_lease_ws")
        {
            armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } => generation,
            other => panic!("expected Granted, got {other:?}"),
        };
        let retired_before = exec.broker().lock().unwrap().stats().retired;
        let delivered_before = exec.reply_router_stats().terminals_delivered;
        let mut adm_s = rig.sup.capture_admission_stamp();
        adm_s.connection_id = 910;
        adm_s.lease_gen = stall_gen;
        let snap_s = armd::rt_core::requests::actions::ActionSnapshot::capture(
            &rig.sup,
            adm_s,
            Instant::now() + Duration::from_secs(5),
        )
        .await
        .unwrap();
        let g_prep = armd::rt_core::requests::actions::prepare_gripper(
            &snap_s,
            &json!({"command": "move", "fraction": 0.3, "speed": 1.0}),
            armd::supervisor::GripperBaselineCmd::None,
        )
        .unwrap();
        let slot_s = g_prep.to_plan_slot(None).unwrap();
        let write_s = |dst: &mut armd::rt_core::ops::PlanSlot| *dst = slot_s.clone();
        let (_req_s, mut ack_rx_s, guard_s) = exec
            .submit_external_action(
                client_stall,
                1,
                snap_s.owner.authority,
                Instant::now() + Duration::from_secs(5),
                armd::rt_core::requests::actions::ActionSubmit::InstallPrepared {
                    write: &write_s,
                    kind: armd::rt_core::requests::actions::PreparedActionKind::Gripper,
                    prepared_boot: exec.boot(),
                    admission_request_id: adm_s.request_id,
                    check_workspace_revision: false,
                    poses_revision: None,
                    calibration_revision: None,
                    gripper_calib_revision: g_prep.stamp.gripper_calib_revision,
                    power_budget_revision: None,
                },
                armd::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let ack_s = loop {
            exec.pump_broker_replies();
            if let Ok(r) = ack_rx_s.try_recv() {
                break r.unwrap();
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        };
        let _ = guard_s.confirm_enqueued();
        let stall_action_id = match ack_s {
            armd::rt_core::broker::Reply::Ack { action: Some(aid), .. } => aid.0,
            other => panic!("expected Ack(Some(action_id)), got {other:?}"),
        };
        let dl_retire = Instant::now() + Duration::from_secs(2);
        loop {
            exec.pump_broker_replies();
            let ret_now = exec.broker().lock().unwrap().stats().retired;
            let st_now = exec.reply_router_stats();
            let bp_seen = backpressured_ids.lock().unwrap().contains(&stall_action_id);
            if ret_now > retired_before && st_now.pending_external_deliveries > 0 && bp_seen {
                break;
            }
            assert!(
                Instant::now() < dl_retire,
                "action {stall_action_id} terminal did not hit Backpressured and retire while router sink stalled (retired {ret_now} vs {retired_before}, st={st_now:?})"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            backpressured_ids.lock().unwrap().contains(&stall_action_id),
            "exact target action_id {stall_action_id} must be observed in backpressured_ids STRICTLY BEFORE releasing backpressure"
        );
        assert!(
            delivered_ids.lock().unwrap().is_empty(),
            "terminal must NOT be delivered while router sink returns Backpressured"
        );
        assert_eq!(exec.reply_router_stats().terminals_delivered, delivered_before);

        stall_sink.store(false, Ordering::Release);
        let dl_deliv = Instant::now() + Duration::from_secs(2);
        while !delivered_ids.lock().unwrap().contains(&stall_action_id) {
            exec.pump_broker_replies();
            assert!(Instant::now() < dl_deliv, "action {stall_action_id} terminal was not delivered after un-stall");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(exec.reply_router_stats().terminals_delivered > delivered_before);
    }

    assert_eq!(
        exec.stats().total_allocs(),
        AllocCounts::ZERO,
        "whole-release and wake across all 7 gravity/MIT/stalled-consumer phases must have 0 heap allocs/deallocs"
    );
    assert_eq!(
        rig.sup.inner().control_thread_attempts(),
        0,
        "armd-control must make 0 SupervisorLock attempts"
    );
    rig.shutdown().await;

    // 8. R1 Major 3: Gravity-comp reclaim queue backpressure (`503 RECLAIM_BACKPRESSURE`,
    //    0 `mem::forget`, 0 RT allocs/deallocs) while `offload_reclaim_tx` consumer is stalled.
    // Boxed separately so the combined async state machine stays well under the 2 MiB test stack.
    Box::pin(async {
        struct ScriptedClock {
            base: Instant,
            state: Mutex<(u64, u64, Option<u64>)>,
            cv: Condvar,
        }
        impl ScriptedClock {
            fn new() -> Arc<Self> {
                Arc::new(Self {
                    base: Instant::now(),
                    state: Mutex::new((0, 0, None)),
                    cv: Condvar::new(),
                })
            }
            fn run_steps(&self, period_ns: u64, steps: u64) {
                let mut s = self.state.lock().unwrap();
                let target = s.1 + period_ns * steps;
                s.1 = target;
                let expect_park = target + period_ns;
                self.cv.notify_all();
                let dl = Instant::now() + Duration::from_secs(5);
                while s.2 != Some(expect_park) {
                    let rem = dl.saturating_duration_since(Instant::now());
                    assert!(!rem.is_zero(), "scripted clock park timeout");
                    let (next, _) = self.cv.wait_timeout(s, rem).unwrap();
                    s = next;
                }
            }
            fn step_if_parked(&self, period_ns: u64) {
                let mut s = self.state.lock().unwrap();
                if let Some(parked) = s.2 {
                    s.1 = parked;
                } else {
                    s.1 = s.1.saturating_add(period_ns);
                }
                self.cv.notify_all();
            }
        }
        impl ExecutorClock for ScriptedClock {
            fn now(&self) -> Instant {
                self.base + Duration::from_nanos(self.state.lock().unwrap().0)
            }
            fn now_ns(&self) -> u64 {
                self.state.lock().unwrap().0
            }
            fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
                let mut s = self.state.lock().unwrap();
                if s.0 >= target_ns {
                    self.cv.notify_all();
                    return false;
                }
                while !stop.load(Ordering::Acquire) && s.0 < target_ns && s.1 < target_ns {
                    s.2 = Some(target_ns);
                    self.cv.notify_all();
                    s = self.cv.wait(s).unwrap();
                }
                s.2 = None;
                if !stop.load(Ordering::Acquire) && s.0 < target_ns {
                    s.0 = target_ns;
                }
                self.cv.notify_all();
                true
            }
            fn sleep(&self, dur: Duration, stop: &AtomicBool) {
                if stop.load(Ordering::Acquire) {
                    return;
                }
                let mut s = self.state.lock().unwrap();
                s.0 = s.0.saturating_add(dur.as_nanos().min(u128::from(u64::MAX)) as u64);
                self.cv.notify_all();
            }
            fn wake(&self) {
                let _g = self.state.lock().unwrap();
                self.cv.notify_all();
            }
        }

        let dir = tempfile::tempdir().unwrap();
        let offload_cap = MAINT_QUEUE_CAPACITY
            + 1
            + 6
            + 12
            + ESTOP_ACK_CAPACITY
            + RECLAIM_STATE_CAPACITY
            + URGENT_STOP_CAPACITY
            + RECLAIM_TRAJ_CAPACITY
            + 4
            + 2;
        let mk_bp_job = |id: u64| PendingZeroCheckPersist {
            action_id: id,
            offset_rad: 0.01,
            base_revision: 1,
            connection_id: 0,
            lease_owner: None,
            estop_epoch: 1,
            stop_gen: 0,
            deadline: Instant::now() + Duration::from_secs(5),
            ctx: Box::new(ZeroCheckPersistContext {
                path: dir.path().join(format!("bp_{id}.json")),
                jaw_opening: None,
                stale: None,
                tool_id: "stock".into(),
                tool_config_digest: String::new(),
                active_tool_is_stock: true,
                base_gripper_policy: Some(armd::model::GripperPolicy::rebot_dm()),
                gripper_limit: None,
                operator_auth: None,
                sat_msg_buf: String::with_capacity(64),
            }),
        };

        let mut cfg_bp = ArmConfig::rebot_dm();
        cfg_bp.lease_timeout_ms = 600_000;
        if let Some(gc) = cfg_bp.gravity_comp.as_mut() {
            gc.ramp_in_s = 0.02;
            gc.exit_hold_ms = 0;
        }
        let clock_bp = ScriptedClock::new();
        let pause_persist = Arc::new(AtomicBool::new(true));
        let job_slot: Arc<Mutex<Option<(PendingZeroCheckPersist, Option<Box<dyn std::any::Any + Send>>)>>> =
            Arc::new(Mutex::new(None));
        let hooks = PersistTestHooks {
            clock: Some(clock_bp.clone()),
            pause_persist_worker: Some(pause_persist.clone()),
            inject_pending_persist_job_once: Some(job_slot.clone()),
            ..Default::default()
        };
        let sup_bp = Arc::new(ArmSupervisor::new(cfg_bp.clone()));
        sup_bp.set_lease_enabled(false).await;
        sup_bp.enable_torque(sup_bp.capture_admission_stamp()).await.unwrap();

        let period_ns = 10_000_000u64;
        let mut ecfg_bp = ExecutorConfig::for_tests(Duration::from_nanos(period_ns));
        ecfg_bp.alloc_timing = true;
        ecfg_bp.panic_policy = PanicPolicy::StopExecutor;
        let exec_bp = sup_bp.start_executor_with_hooks(ecfg_bp, hooks).await.unwrap();
        clock_bp.run_steps(period_ns, 2);

        // Stall `armd-dispatch` on `StateHub::reader_guard()` so `offload_reclaim_rx` is not drained.
        let (rel_bp, jh_bp) = pause_hub(&sup_bp);
        let dl_wait = Instant::now() + Duration::from_secs(5);
        while sup_bp.hub().latest_waiters() < 1 {
            assert!(Instant::now() < dl_wait, "dispatcher did not block on StateHub::latest()");
            sup_bp.hub().wake();
            tokio::time::sleep(Duration::from_millis(1)).await;
        }

        // Saturate `persist_job_tx` (4) + `offload_reclaim_tx` (OFFLOAD_RECLAIM_CAPACITY) completely
        // so all retired `GravityCompRun`s remain inside `SupervisorInner::retired_gravity_comp` (cap 8).
        for id in 1..=(4 + offload_cap) as u64 {
            *job_slot.lock().unwrap() = Some((mk_bp_job(id), None));
            clock_bp.run_steps(period_ns, 1);
        }

        let run_gc_cmd = |sup_arg: &Arc<ArmSupervisor>, clk_arg: &Arc<ScriptedClock>, enable: bool| {
            let sup_c = Arc::clone(sup_arg);
            let clk_c = Arc::clone(clk_arg);
            async move {
                let adm = capture_config_admission(&sup_c, 0, 0, None);
                let fut = tokio::spawn(async move {
                    gravity_comp_command_with_auth(
                        &sup_c,
                        adm,
                        None,
                        OperatorRequirement::NotRequired,
                        ClientId(0),
                        enable,
                        None,
                        None,
                    )
                    .await
                });
                while !fut.is_finished() {
                    tokio::time::sleep(Duration::from_millis(1)).await;
                    clk_c.run_steps(period_ns, 1);
                }
                fut.await.unwrap()
            }
        };

        // Run EXACTLY 8 gravity-comp enter+exit cycles (all 8 must succeed, filling `retired_gravity_comp` to 8).
        for cycle in 1..=8 {
            let rep = run_gc_cmd(&sup_bp, &clock_bp, true)
                .await
                .unwrap_or_else(|e| panic!("gravity_comp cycle {cycle} enter must succeed: {e:?}"));
            assert!(rep.active, "cycle {cycle} enter must activate gravity_comp");
            clock_bp.run_steps(period_ns, 4);
            let _ex = run_gc_cmd(&sup_bp, &clock_bp, false)
                .await
                .unwrap_or_else(|e| panic!("gravity_comp cycle {cycle} exit must succeed: {e:?}"));
            clock_bp.run_steps(period_ns, 6);
        }

        // The 9th entry MUST IMMEDIATELY reject with 503 RECLAIM_BACKPRESSURE (0 RT allocs/deallocs).
        match run_gc_cmd(&sup_bp, &clock_bp, true).await {
            Err(armd::ArmError::Rejected { status: 503, code, .. })
                if code == "RECLAIM_BACKPRESSURE" => {}
            other => panic!("9th gravity_comp entry must fail closed immediately with 503 RECLAIM_BACKPRESSURE, got {other:?}"),
        }
        assert_eq!(exec_bp.stats().total_allocs(), AllocCounts::ZERO);

        // Resume reclaim consumer & persistence worker and drain all 8 retired items LIVE BEFORE `stop_and_join()`.
        pause_persist.store(false, Ordering::Release);
        rel_bp.send(()).unwrap();
        jh_bp.join().unwrap();
        for _ in 0..16 {
            clock_bp.run_steps(period_ns, 1);
            tokio::time::sleep(Duration::from_millis(3)).await;
        }
        // Re-pause and re-saturate `offload_reclaim_tx` while live to prove all 8 slots of
        // `retired_gravity_comp` drained to (0, 0) LIVE BEFORE calling `stop_and_join()`:
        // all 8 new cycles must succeed before the next 9th rejects with 503 RECLAIM_BACKPRESSURE!
        pause_persist.store(true, Ordering::Release);
        let (rel_bp2, jh_bp2) = pause_hub(&sup_bp);
        let dl_wait2 = Instant::now() + Duration::from_secs(5);
        while sup_bp.hub().latest_waiters() < 1 {
            assert!(Instant::now() < dl_wait2, "dispatcher did not re-block on StateHub::latest()");
            sup_bp.hub().wake();
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        for id in 1001..=(1000 + 4 + offload_cap) as u64 {
            *job_slot.lock().unwrap() = Some((mk_bp_job(id), None));
            clock_bp.run_steps(period_ns, 1);
        }
        for cycle in 1..=8 {
            let rep = run_gc_cmd(&sup_bp, &clock_bp, true)
                .await
                .unwrap_or_else(|e| panic!("post-drain cycle {cycle} enter must succeed (proving live drain to 0/8): {e:?}"));
            assert!(rep.active);
            clock_bp.run_steps(period_ns, 4);
            let _ex = run_gc_cmd(&sup_bp, &clock_bp, false).await.unwrap();
            clock_bp.run_steps(period_ns, 6);
        }
        match run_gc_cmd(&sup_bp, &clock_bp, true).await {
            Err(armd::ArmError::Rejected { status: 503, code, .. })
                if code == "RECLAIM_BACKPRESSURE" => {}
            other => panic!("9th post-drain entry must reject with 503 RECLAIM_BACKPRESSURE, got {other:?}"),
        }
        pause_persist.store(false, Ordering::Release);
        rel_bp2.send(()).unwrap();
        jh_bp2.join().unwrap();
        for _ in 0..16 {
            clock_bp.run_steps(period_ns, 1);
            tokio::time::sleep(Duration::from_millis(3)).await;
        }
        let resumed_enter = run_gc_cmd(&sup_bp, &clock_bp, true)
            .await
            .expect("gravity_comp enter must succeed after live reclaim");
        assert!(resumed_enter.active);
        clock_bp.run_steps(period_ns, 4);
        let _resumed_exit = run_gc_cmd(&sup_bp, &clock_bp, false).await.unwrap();
        clock_bp.run_steps(period_ns, 6);
        tokio::time::sleep(Duration::from_millis(15)).await;

        assert_eq!(exec_bp.stats().total_allocs(), AllocCounts::ZERO);
        assert_eq!(sup_bp.inner().control_thread_attempts(), 0);
        tokio::task::spawn_blocking(move || exec_bp.stop_and_join()).await.unwrap();

        // Full-ring shutdown non-leaking reclamation tests:
        // (1) Handback while `offload_reclaim_tx` is 100% saturated and 2 `GravityCompRun`s are in
        //     `retired_gravity_comp`: 0 RT allocs/frees, `retired_gravity_comp_queue_lens() == (2, 0)`
        //     preserved and inspectable before `ArmSupervisor` drops cleanly.
        {
            let clock_full = ScriptedClock::new();
            let pause_full = Arc::new(AtomicBool::new(true));
            let slot_full: Arc<Mutex<Option<(PendingZeroCheckPersist, Option<Box<dyn std::any::Any + Send>>)>>> =
                Arc::new(Mutex::new(None));
            let hooks_full = PersistTestHooks {
                clock: Some(clock_full.clone()),
                pause_persist_worker: Some(pause_full.clone()),
                inject_pending_persist_job_once: Some(slot_full.clone()),
                ..Default::default()
            };
            let sup_full = Arc::new(ArmSupervisor::new(cfg_bp.clone()));
            sup_full.set_lease_enabled(false).await;
            sup_full.enable_torque(sup_full.capture_admission_stamp()).await.unwrap();
            let mut ecfg_full = ExecutorConfig::for_tests(Duration::from_nanos(period_ns));
            ecfg_full.alloc_timing = true;
            ecfg_full.panic_policy = PanicPolicy::StopExecutor;
            let exec_full = sup_full.start_executor_with_hooks(ecfg_full, hooks_full).await.unwrap();
            clock_full.run_steps(period_ns, 2);

            let (rel_full, jh_full) = pause_hub(&sup_full);
            let mut jh_full = Some(jh_full);
            let dl_w = Instant::now() + Duration::from_secs(5);
            while sup_full.hub().latest_waiters() < 1 {
                assert!(Instant::now() < dl_w);
                sup_full.hub().wake();
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            for id in 2001..=(2000 + 4 + offload_cap) as u64 {
                *slot_full.lock().unwrap() = Some((mk_bp_job(id), None));
                clock_full.run_steps(period_ns, 1);
            }
            for _ in 0..2 {
                let rep = run_gc_cmd(&sup_full, &clock_full, true).await.unwrap();
                assert!(rep.active);
                clock_full.run_steps(period_ns, 4);
                let _ex = run_gc_cmd(&sup_full, &clock_full, false).await.unwrap();
                clock_full.run_steps(period_ns, 6);
            }

            let hb_fut = tokio::spawn({
                let sup_c = Arc::clone(&sup_full);
                async move {
                    sup_c
                        .handback_to_legacy_with_live_loop(
                            Duration::from_secs(2),
                            Duration::from_millis(10),
                        )
                        .await
                }
            });
            while !hb_fut.is_finished() {
                if exec_full.is_exited() {
                    if let Some(jh) = jh_full.take() {
                        pause_full.store(false, Ordering::Release);
                        rel_full.send(()).unwrap();
                        jh.join().unwrap();
                    }
                }
                clock_full.step_if_parked(period_ns);
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            if let Some(jh) = jh_full.take() {
                pause_full.store(false, Ordering::Release);
                rel_full.send(()).unwrap();
                jh.join().unwrap();
            }
            let (legacy_stop, legacy_jh) = hb_fut
                .await
                .unwrap()
                .expect("handback under full offload_reclaim_tx must succeed");
            assert_eq!(exec_full.stats().total_allocs(), AllocCounts::ZERO);
            assert_eq!(
                sup_full.inner().read().await.retired_gravity_comp_queue_lens(),
                (2, 0),
                "full-ring shutdown/handback must preserve retired_gravity_comp (never mem::forget)"
            );
            legacy_stop.store(true, Ordering::Release);
            let _ = tokio::task::spawn_blocking(move || legacy_jh.join()).await;
            drop(sup_full);
        }

        // (2) Direct `stop_and_join()` while `offload_reclaim_tx` is 100% full and 2 `GravityCompRun`s
        //     are in `retired_gravity_comp`: 0 RT frees during shutdown.
        {
            let clock_stop = ScriptedClock::new();
            let pause_stop = Arc::new(AtomicBool::new(true));
            let slot_stop: Arc<Mutex<Option<(PendingZeroCheckPersist, Option<Box<dyn std::any::Any + Send>>)>>> =
                Arc::new(Mutex::new(None));
            let hooks_stop = PersistTestHooks {
                clock: Some(clock_stop.clone()),
                pause_persist_worker: Some(pause_stop.clone()),
                inject_pending_persist_job_once: Some(slot_stop.clone()),
                ..Default::default()
            };
            let sup_stop = Arc::new(ArmSupervisor::new(cfg_bp));
            sup_stop.set_lease_enabled(false).await;
            sup_stop.enable_torque(sup_stop.capture_admission_stamp()).await.unwrap();
            let mut ecfg_stop = ExecutorConfig::for_tests(Duration::from_nanos(period_ns));
            ecfg_stop.alloc_timing = true;
            ecfg_stop.panic_policy = PanicPolicy::StopExecutor;
            let exec_stop = sup_stop.start_executor_with_hooks(ecfg_stop, hooks_stop).await.unwrap();
            clock_stop.run_steps(period_ns, 2);

            let (rel_stop, jh_stop) = pause_hub(&sup_stop);
            let dl_w = Instant::now() + Duration::from_secs(5);
            while sup_stop.hub().latest_waiters() < 1 {
                assert!(Instant::now() < dl_w);
                sup_stop.hub().wake();
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            for id in 3001..=(3000 + 4 + offload_cap) as u64 {
                *slot_stop.lock().unwrap() = Some((mk_bp_job(id), None));
                clock_stop.run_steps(period_ns, 1);
            }
            for _ in 0..2 {
                let rep = run_gc_cmd(&sup_stop, &clock_stop, true).await.unwrap();
                assert!(rep.active);
                clock_stop.run_steps(period_ns, 4);
                let _ex = run_gc_cmd(&sup_stop, &clock_stop, false).await.unwrap();
                clock_stop.run_steps(period_ns, 6);
            }

            let stats_stop = Arc::clone(exec_stop.stats());
            let exec_stop_watch = exec_stop.clone();
            let stop_jh = tokio::task::spawn_blocking(move || exec_stop.stop_and_join());
            let dl_exit = Instant::now() + Duration::from_secs(5);
            while !exec_stop_watch.is_exited() {
                assert!(Instant::now() < dl_exit, "armd-control did not exit on full-ring stop_and_join");
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            assert_eq!(
                stats_stop.total_allocs(),
                AllocCounts::ZERO,
                "full-ring stop_and_join must execute 0 RT allocs/frees"
            );
            pause_stop.store(false, Ordering::Release);
            rel_stop.send(()).unwrap();
            jh_stop.join().unwrap();
            stop_jh.await.unwrap();
        }
    })
    .await;
    })
    .await
}

// ============================================================================
// 25. R1 Blocker 1: Legacy Damiao rearm and NormalUnload use PR0B/PR0C
//     ModeSwitch (never synchronous dual-format rollback)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_damiao_rearm_and_normal_unload_use_mode_switch_never_dual_rollback() {
    let cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let qual = valid_mit_qualification_j4(&cfg);
    let rig = LiveRig::start(
        OwnerKind::Legacy,
        cfg,
        rest,
        OperatorAuth::disabled(),
        Some(qual),
        false,
    )
    .await;

    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "legacy-ms-rearm", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = granted["generation"].as_u64().unwrap();
    let ep0 = rig.sup.get_observation().await.epoch_id;

    let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");
    let dl_mit = Instant::now() + Duration::from_secs(3);
    loop {
        let hw_mit = rig.bus.with(|s| s.motors[3].ctrl_mode()) == damiao::CTRL_MODE_MIT;
        let owner_active = rig.sup.inner().read().await.mit_active();
        if hw_mit && owner_active {
            break;
        }
        assert!(Instant::now() < dl_mit);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    // 1. Direct synchronous `mit_hand_back` is forbidden on DamiaoArmDriver.
    {
        let mut inner = rig.sup.inner().write().await;
        let sync_err = inner
            .mit_hand_back("test")
            .expect_err("synchronous mit_hand_back must be forbidden on DamiaoArmDriver");
        assert!(sync_err.contains("ModeSwitch") || sync_err.contains("PosVelHandback"), "{sync_err}");
    }

    // 2. WS `/api/v1/torque` (`enable: true`) rearm while MIT is active runs through PR0B/PR0C
    //    PosVelHandback (J4 -> POS_VEL precedes RID_TIMEOUT readback, 0 CMD_DISABLE frames),
    //    then re-arms MIT cleanly.
    rig.clear_bus_log();
    let ep_rearm = rig.sup.get_observation().await.epoch_id;
    let rearm_ack = ws_rpc(&mut ws, 2, gen, ep_rearm, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(rearm_ack["type"], "command_ack", "{rearm_ack}");
    let (back_idx, read_idx, disable_cnt) = rig.bus.with(|s| {
        let back = s
            .tx_log
            .iter()
            .position(|f| f.id == 0x7FF && f.data == damiao::build_set_control_mode_frame(4, damiao::CTRL_MODE_POS_VEL).data);
        let read = s
            .tx_log
            .iter()
            .position(|f| f.id == 0x7FF && f.data[..4] == [4, 0, damiao::REG_READ, damiao::RID_TIMEOUT]);
        let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
        (back, read, dis)
    });
    let back_i = back_idx.expect("PosVelHandback must write J4 CTRL_MODE_POS_VEL before rearm");
    let read_i = read_idx.expect("rearm must read J4 RID_TIMEOUT");
    assert!(back_i < read_i, "J4 PosVelHandback must complete before RID_TIMEOUT readback");
    assert_eq!(disable_cnt, 0, "rearm must emit 0 CMD_DISABLE frames");

    let dl_mit2 = Instant::now() + Duration::from_secs(3);
    loop {
        let hw_mit = rig.bus.with(|s| s.motors[3].ctrl_mode()) == damiao::CTRL_MODE_MIT;
        let owner_active = rig.sup.inner().read().await.mit_active();
        if hw_mit && owner_active {
            break;
        }
        assert!(Instant::now() < dl_mit2);
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    // 3. `StopPolicy::NormalUnload` while MIT is active defers to `PosVelHandback`, hands J4 back
    //    to `POS_VEL`, and parks cleanly with all motors disabled.
    rig.clear_bus_log();
    rig.sup.apply_stop_policy(armd::StopPolicy::NormalUnload).await;
    let dl_park = Instant::now() + Duration::from_secs(4);
    loop {
        let obs = rig.sup.get_observation().await;
        if !obs.is_torqued && rig.bus.with(|s| s.motors.iter().all(|m| !m.enabled)) {
            break;
        }
        assert!(Instant::now() < dl_park, "NormalUnload park did not finish: {obs:?}");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    rig.bus.with(|s| {
        assert_eq!(s.motors[3].ctrl_mode(), damiao::CTRL_MODE_POS_VEL);
        assert!(s.tx_log.iter().any(|f| {
            f.id == 0x7FF && f.data == damiao::build_set_control_mode_frame(4, damiao::CTRL_MODE_POS_VEL).data
        }));
        assert!(s.motors.iter().all(|m| !m.enabled));
    });
    rig.shutdown().await;
}
