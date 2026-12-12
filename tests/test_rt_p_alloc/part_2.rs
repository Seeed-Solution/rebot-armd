
#[test]
fn b2_r2_m5_1000_refused_rt_gripper_installs_preserve_learning_pool_and_are_zero_alloc() {
    // M5: 1,000 refused qualifying-open RT gripper installs across BOTH standalone
    // (`install_gripper_rt`) and macro-child (`install_macro_child_slot_rt`) paths must
    // leave the RT `MoveSamples` spare pool completely unchanged AND perform strictly
    // (0, 0, 0, 0) heap operations on `armd-control`; unused spares passed to
    // `GripperMotion::with_baseline_data_and_samples` on a non-learning move are returned
    // untouched rather than dropped.
    let cfg = ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let gp = cfg.gripper_policy.clone().expect("rebot_dm has gripper_policy");
    let g_idx = cfg.gripper_index().expect("rebot_dm has gripper_index");
    let mut start_q = INSPECT;
    start_q[g_idx] = gp.closed_rad; // closed -> Open is a qualifying LearnMode::Opening move!

    // (a) Direct unit check on `with_baseline_data_and_samples`: closing move returns spare untouched.
    {
        let mut lim = cfg.limits[g_idx].clone();
        lim.name = String::new();
        let mut gp_zero = gp.clone();
        gp_zero.jaw_opening = None;
        let req = armd::motion::GripperRequest {
            command: GripperCommand::Close,
            fraction: None,
            grasp: true,
            speed: 1.0,
            timeout_s: Some(4.0),
            tag: None,
        };
        let mot = armd::motion::GripperMotion::try_with_close_speed_limit_static(
            req,
            gp_zero,
            lim,
            gp.open_rad,
            g_idx,
            None,
        )
        .unwrap();
        assert!(!mot.will_record_learning(armd::motion::LearnMode::Opening));
        let spare = armd::gripper_baseline::MoveSamples::default();
        let (mot2, returned) = mot.with_baseline_data_and_samples(
            None,
            armd::motion::LearnMode::Opening,
            Some(spare),
        );
        assert!(
            returned.is_some(),
            "with_baseline_data_and_samples must return unused MoveSamples spare instead of dropping it"
        );
        assert!(!mot2.has_inner_heap_storage());
    }

    // (b) 1,000 refused RT gripper installs (500 standalone + 500 macro-child) on ReleaseFixture!
    let mut inner = SupervisorInner::new(cfg);
    inner.lease_enabled = false;
    inner.commanded_positions = start_q.to_vec();
    inner.measured_positions = start_q.to_vec();
    inner.target_positions = start_q.to_vec();
    {
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
    }
    inner.tick(0.02);
    inner.register_live_connection(1).unwrap();
    // Prewarm RT buffers before constructing `ReleaseFixture` (which also prewarms `move_samples_spares`).
    inner.prewarm_rt_buffers();

    let boot = BootId(11);
    let (mut fx, mut b, _tw, _stop) = armd::rt_core::ops::ReleaseFixture::new(
        inner,
        boot,
        armd::rt_core::broker::Capacities::default(),
    );
    let initial_pool = fx.core.test_move_samples_spare_count();
    assert!(initial_pool >= 2, "expected prewarmed move_samples_spares >= 2, got {initial_pool}");
    // Prewarm triple-buffer observation slots before entering timed zero-alloc thread.
    for _ in 0..4 {
        let _ = fx.step();
    }

    let mut s_arr = [0.0f32; MAX_DOF];
    s_arr[..start_q.len()].copy_from_slice(&start_q);
    let mut standalone_slot = PlanSlot::default();
    standalone_slot.set(Primitive::Action(StagedAction::Gripper {
        close_torque_nm: None,
        learn: armd::rt_core::requests::actions::StagedLearn::Opening,
        child: None,
        dof: start_q.len() as u8,
        start: s_arr,
        command: armd::rt_core::requests::actions::GripperCommandKind::Open,
        fraction: None,
        grasp: false,
        speed: 1.0,
        timeout_s: Some(4.0),
        max_budget_s: None,
        extend_pos_force_close_timeout: false,
        speed_scale: None,
    }));

    // Consume admission_request_id = 42 once via a real no-op or mark it already consumed
    // by first running a standalone BeginMacro (which consumes request_id = 42 -> later
    // requests with admission_request_id = 42 fail inside `consume_action_admission` AFTER
    // `GripperMotion::try_with_close_speed_limit_static`!).
    let auth_now = |fx: &armd::rt_core::ops::ReleaseFixture<SupervisorInner>| Authority {
        epoch: fx.core.safety.epoch_id(),
        stop_generation: fx.core.stop_gen.load(Ordering::Acquire),
        lease_generation: 0,
        config_revision: fx.core.workspace_revision,
        parent_generation: 0,
    };

    // Start a macro parent with admission_request_id = 42 (valid, single-use) so we can test
    // BOTH standalone STAMP_REUSED refusals (id=42) AND macro-child max_budget_s / STAMP_REUSED
    // refusals under the active parent!
    let mut begin = BeginMacroSpec::new(MacroKind::Grasp, boot);
    begin.admission_request_id = 42;
    let r_b = b
        .submit(
            ClientId(1),
            1,
            auth_now(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(begin)),
        )
        .unwrap();
    let rep_b = fx.step();
    assert!(matches!(rep_b.command, Some((r, Ok(_))) if r == r_b), "{rep_b:?}");
    let parent = fx.active().expect("macro parent active");
    let mut seq = 2u64;
    b.poll(|_, _| true);

    let child_bad_budget = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };
    let mut child_bad_budget_slot = PlanSlot::default();
    child_bad_budget_slot.set(Primitive::Action(StagedAction::Gripper {
        close_torque_nm: None,
        learn: armd::rt_core::requests::actions::StagedLearn::Opening,
        child: Some(child_bad_budget),
        dof: start_q.len() as u8,
        start: s_arr,
        command: armd::rt_core::requests::actions::GripperCommandKind::Open,
        fraction: None,
        grasp: false,
        speed: 1.0,
        timeout_s: Some(4.0),
        max_budget_s: Some(0.0), // fails post-GripperMotion max_budget_s check (INVALID_COMMAND)
        extend_pos_force_close_timeout: false,
        speed_scale: None,
    }));

    let mut child_ok_slot = PlanSlot::default();
    child_ok_slot.set(Primitive::Action(StagedAction::Gripper {
        close_torque_nm: None,
        learn: armd::rt_core::requests::actions::StagedLearn::Opening,
        child: Some(child_bad_budget),
        dof: start_q.len() as u8,
        start: s_arr,
        command: armd::rt_core::requests::actions::GripperCommandKind::Open,
        fraction: None,
        grasp: false,
        speed: 1.0,
        timeout_s: Some(4.0),
        max_budget_s: None,
        extend_pos_force_close_timeout: false,
        speed_scale: None,
    }));

    let mut child_nan_slot = child_bad_budget_slot.clone();
    if let Primitive::Action(StagedAction::Gripper { ref mut max_budget_s, .. }) =
        child_nan_slot.primitive
    {
        *max_budget_s = Some(f64::NAN);
    }

    // Run all 1,000 refusals on a dedicated `TimedAlloc`-measured thread!
    std::thread::spawn(move || {
        armd::diagnostics::alloc::time_this_thread();
        let before = armd::diagnostics::alloc::snapshot_counts();

        // 500 standalone qualifying-open gripper installs refused at `consume_action_admission`
        // (`STAMP_REUSED` via reused `admission_request_id: 42`, AFTER `GripperMotion` construction!).
        let w_standalone = |dst: &mut PlanSlot| dst.copy_from(&standalone_slot).unwrap();
        for _ in 0..500 {
            let a = auth_now(&fx);
            let req = b
                .submit(
                    ClientId(1),
                    seq,
                    a,
                    fx.now() + DEFAULT_ACTION_DEADLINE,
                    Submit::Action(ActionSubmit::InstallPrepared {
                        write: &w_standalone,
                        kind: PreparedActionKind::Gripper,
                        prepared_boot: boot,
                        admission_request_id: 42,
                        check_workspace_revision: false,
                        poses_revision: None,
                        calibration_revision: None,
                        gripper_calib_revision: None,
                        power_budget_revision: None,
                    }),
                )
                .unwrap();
            seq += 1;
            let rep = fx.step();
            assert_eq!(rep.command, Some((req, Err("STAMP_REUSED"))));
            b.poll(|_, _| true);
        }

        // 250 macro-child qualifying-open gripper installs refused at post-GripperMotion `max_budget_s` (`INVALID_COMMAND`)!
        let w_child_bad = |dst: &mut PlanSlot| dst.copy_from(&child_bad_budget_slot).unwrap();
        for _ in 0..250 {
            let mut a = auth_now(&fx);
            a.parent_generation = parent.0;
            let req = b
                .submit(
                    ClientId(1),
                    seq,
                    a,
                    fx.now() + DEFAULT_ACTION_DEADLINE,
                    Submit::Action(ActionSubmit::InstallChild {
                        write: &w_child_bad,
                        prepared_boot: boot,
                        check_workspace_revision: false,
                        calibration_revision: None,
                        grasp_setup_revision: None,
                        gripper_calib_revision: None,
                        power_budget_revision: None,
                    }),
                )
                .unwrap();
            seq += 1;
            let rep = fx.step();
            assert_eq!(rep.command, Some((req, Err("INVALID_COMMAND"))));
            b.poll(|_, _| true);
        }

        // 250 macro-child qualifying-open gripper installs refused with NaN `max_budget_s` (`INVALID_COMMAND`)!
        let w_child_nan = |dst: &mut PlanSlot| dst.copy_from(&child_nan_slot).unwrap();
        for _ in 0..250 {
            let mut a = auth_now(&fx);
            a.parent_generation = parent.0;
            let req = b
                .submit(
                    ClientId(1),
                    seq,
                    a,
                    fx.now() + DEFAULT_ACTION_DEADLINE,
                    Submit::Action(ActionSubmit::InstallChild {
                        write: &w_child_nan,
                        prepared_boot: boot,
                        check_workspace_revision: false,
                        calibration_revision: None,
                        grasp_setup_revision: None,
                        gripper_calib_revision: None,
                        power_budget_revision: None,
                    }),
                )
                .unwrap();
            seq += 1;
            let rep = fx.step();
            assert_eq!(rep.command, Some((req, Err("INVALID_COMMAND"))));
            b.poll(|_, _| true);
        }

        // Pool MUST be completely unchanged after 1,000 refusals AND 0 heap ops on RT!
        assert_eq!(
            fx.core.test_move_samples_spare_count(),
            initial_pool,
            "1,000 refused RT gripper installs must leave move_samples_spares unchanged"
        );
        let after_refusals = armd::diagnostics::alloc::snapshot_counts();
        assert_eq!(
            after_refusals.delta_since(before),
            AllocCounts::ZERO,
            "1,000 refused RT gripper installs must perform strictly 0 allocs and 0 frees on RT"
        );

        // 1,001st install: ACCEPTED macro-child qualifying opening -> consumes 1 spare with 0 alloc!
        let w_child_ok = |dst: &mut PlanSlot| dst.copy_from(&child_ok_slot).unwrap();
        let mut a = auth_now(&fx);
        a.parent_generation = parent.0;
        let req_ok = b
            .submit(
                ClientId(1),
                seq,
                a,
                fx.now() + DEFAULT_ACTION_DEADLINE,
                Submit::Action(ActionSubmit::InstallChild {
                    write: &w_child_ok,
                    prepared_boot: boot,
                    check_workspace_revision: false,
                    calibration_revision: None,
                    grasp_setup_revision: None,
                    gripper_calib_revision: None,
                    power_budget_revision: None,
                }),
            )
            .unwrap();
        let rep_ok = fx.step();
        assert!(matches!(rep_ok.command, Some((r, Ok(_))) if r == req_ok), "{rep_ok:?}");
        assert_eq!(
            fx.core.test_move_samples_spare_count(),
            initial_pool - 1,
            "accepted qualifying opening after 1,000 refusals must take 1 spare from the intact pool"
        );
        let after_accept = armd::diagnostics::alloc::snapshot_counts();
        assert_eq!(
            after_accept.delta_since(before),
            AllocCounts::ZERO,
            "accepted qualifying opening must also perform strictly 0 allocs and 0 frees on RT"
        );

        drop(b);
        drop(fx);
        drop(standalone_slot);
        drop(child_bad_budget_slot);
        drop(child_nan_slot);
        drop(child_ok_slot);
    })
    .join()
    .unwrap();
}

/// Phase B adaptive grasp RT zero-alloc proof:
/// - `BeginMacro` carrying all 5 captured revisions (`workspace`, `calibration`, `grasp_setup`,
///   `gripper_calib`, `power_budget`)
/// - `InstallChild` for a verbatim swept-joint `JointPath` with `lock_j7_hold: true` + 5 revisions
///   (verifies J7 stays identically locked across every tick AND 0 allocs)
/// - `InstallChild` for a fenced J7 gripper move + 5 revisions
/// - `FinishMacro(Done, HeldUpdate::Set)` with stale revision refusal (`PLAN_STALE`, `held` NOT set,
///   0 allocs) followed by matching revision commit (`Done`, `held` set, 0 allocs)
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_adaptive_macro_fenced_and_j7_locked_is_zero_alloc_on_rt() {
    let clock = ScriptedClock::new();
    let mut drv = ZeroAllocDriver::new(&INSPECT, clock.clone());
    drv.pos_force_close_speed = Some(2.0);
    let pf_targets = Arc::clone(&drv.pf_target_count);
    let pf_holds = Arc::clone(&drv.pf_hold_count);
    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(drv)),
    );
    sup.set_lease_enabled(false).await;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.register_live_connection(1).unwrap();
        inner.tick(0.02);
    }

    let period_ns = 20_000_000u64;
    let mut cfg = ExecutorConfig::for_tests(Duration::from_nanos(period_ns));
    cfg.alloc_timing = true;
    let handle = sup
        .start_executor_with_hooks(
            cfg,
            PersistTestHooks {
                clock: Some(clock.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    armd::driver::rt_contract::testing::arm_executor_stepped(&handle, || {
        clock.run_steps(period_ns, 1);
    }).await;
    let handle_alloc_baseline = handle.stats().total_allocs();
    let boot = handle.boot();
    clock.run_steps(period_ns, 3);
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO);

    let snap = latest_snap(&sup, clock.now() + DEFAULT_ACTION_DEADLINE);
    let rev_ws = snap.env.workspace_revision;
    let rev_cal = snap.env.calibration_revision;
    let rev_gs = snap.env.grasp_setup_revision;
    let rev_gc = snap.env.gripper_calib_revision;
    let rev_pb = snap.env.power_budget_revision;
    let j7_locked_val = snap.commanded_positions[6];
    pf_targets.store(0, Ordering::Relaxed);
    pf_holds.store(0, Ordering::Relaxed);

    // 1) Adaptive BeginMacro with `j7_intent_only = true`, start fence, and all 5 revisions
    let mut begin = BeginMacroSpec::new(MacroKind::Grasp, boot)
        .with_start(&snap.commanded_positions)
        .unwrap();
    begin.j7_intent_only = true;
    begin.check_workspace_revision = true;
    begin.calibration_revision = Some(rev_cal);
    begin.grasp_setup_revision = Some(rev_gs);
    begin.gripper_calib_revision = Some(rev_gc);
    begin.power_budget_revision = Some(rev_pb);
    let mut auth = snap.owner.authority;
    auth.config_revision = rev_ws;
    let r_begin = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            1,
            auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(begin)),
        )
        .unwrap();
    clock.run_steps(period_ns, 4);
    let reps = drain(&handle);
    let parent = reps
        .iter()
        .find_map(|r| match r {
            Reply::Ack { request, action: Some(a), .. } if *request == r_begin => Some(*a),
            _ => None,
        })
        .expect("fenced BeginMacro ACK");
    assert_eq!(pf_targets.load(Ordering::Relaxed), 0, "BeginMacro(j7_intent_only) must emit 0 PosForce Target");
    assert!(pf_holds.load(Ordering::Relaxed) >= 4, "BeginMacro(j7_intent_only) must emit PosForce Hold");
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO, "fenced BeginMacro must be 0-alloc");

    // 2) Swept-joint verbatim JointPath child with `lock_j7_hold: true` + all 5 revisions
    let snap = latest_snap(&sup, clock.now() + DEFAULT_ACTION_DEADLINE);
    let mut q_goal = [0.0f64; 6];
    for i in 0..6 {
        q_goal[i] = f64::from(snap.commanded_positions[i]);
    }
    q_goal[0] += 0.06;
    let inp = snap.plan_input_in(GoalFrame::Tcp).unwrap();
    let swept = armd::grasp_select::feasibility::plan_swept_joint_path(
        &inp,
        q_goal,
        &[[0.0, 0.0, 0.0]],
        -1.0,
    )
    .expect("swept joint path");
    let c1_spec = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };
    let c1_slot = certify_child_cartesian_slot(
        &snap,
        prepare_child_cartesian_slot_with_options(
            &snap.commanded_positions,
            &swept,
            None,
            None,
            true,
            c1_spec,
        )
        .expect("stage lock_j7_hold slot"),
        &swept,
        c1_spec,
    );
    let mut c1_auth = snap.owner.authority;
    c1_auth.config_revision = rev_ws;
    c1_auth.parent_generation = parent.0;
    let w1 = |dst: &mut PlanSlot| *dst = c1_slot.clone();
    let r_c1 = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            2,
            c1_auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallChild {
                write: &w1,
                prepared_boot: boot,
                check_workspace_revision: true,
                calibration_revision: Some(rev_cal),
                grasp_setup_revision: Some(rev_gs),
                gripper_calib_revision: Some(rev_gc),
                power_budget_revision: Some(rev_pb),
            }),
        )
        .unwrap();
    for _ in 0..80 {
        clock.run_steps(period_ns, 1);
        let cur = sup.hub().latest().unwrap().rt.commanded_positions[6];
        assert!(
            (cur - j7_locked_val).abs() < 1e-6,
            "J7 must stay identically locked during lock_j7_hold path: cur={cur} expected={j7_locked_val}"
        );
    }
    let reps = drain(&handle);
    assert!(reps.iter().any(|r| matches!(r, Reply::Ack { request, .. } if *request == r_c1)), "{reps:?}");
    assert_eq!(pf_targets.load(Ordering::Relaxed), 0, "arm-only child & inter-child gap must emit 0 PosForce Target");
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO, "lock_j7_hold swept-joint child must be 0-alloc");

    // 3) Fenced J7 gripper child with all 5 revisions (ONLY here may PosForce Target fire!)
    let snap = latest_snap(&sup, clock.now() + DEFAULT_ACTION_DEADLINE);
    let c2_spec = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 2 },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };
    let c2_slot = prepare_child_gripper_slot(
        &snap.commanded_positions,
        GripperCommand::Move,
        Some(0.4),
        false,
        1.0,
        Some(8.0),
        Some(20.0),
        true,
        c2_spec,
        armd::rt_core::requests::actions::StagedLearn::Opening,
    )
    .expect("stage fenced gripper slot");
    let mut c2_auth = snap.owner.authority;
    c2_auth.config_revision = rev_ws;
    c2_auth.parent_generation = parent.0;
    let w2 = |dst: &mut PlanSlot| *dst = c2_slot.clone();
    let r_c2 = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            3,
            c2_auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallChild {
                write: &w2,
                prepared_boot: boot,
                check_workspace_revision: true,
                calibration_revision: Some(rev_cal),
                grasp_setup_revision: Some(rev_gs),
                gripper_calib_revision: Some(rev_gc),
                power_budget_revision: Some(rev_pb),
            }),
        )
        .unwrap();
    clock.run_steps(period_ns, 200);
    let reps = drain(&handle);
    assert!(reps.iter().any(|r| matches!(r, Reply::Ack { request, .. } if *request == r_c2)), "{reps:?}");
    assert!(pf_targets.load(Ordering::Relaxed) >= 1, "GripperMotion child must emit PosForce Target");
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO, "fenced gripper child must be 0-alloc");

    // 4a) FinishMacro(Done, HeldUpdate::Set) with STALE grasp_setup_revision -> refused PLAN_STALE,
    //     held NOT set, and strictly 0 allocs!
    let snap = latest_snap(&sup, clock.now() + DEFAULT_ACTION_DEADLINE);
    let mut stale_fin = FinishMacroSpec::done(parent, boot);
    stale_fin.holding = Some(true);
    stale_fin.held = HeldUpdate::Set {
        label: HolderLabel::new("banana"),
        spill_safe: false,
    };
    stale_fin.check_workspace_revision = true;
    stale_fin.calibration_revision = Some(rev_cal);
    stale_fin.grasp_setup_revision = Some(rev_gs + 99);
    stale_fin.gripper_calib_revision = Some(rev_gc);
    stale_fin.power_budget_revision = Some(rev_pb);
    let mut fin_auth = snap.owner.authority;
    fin_auth.config_revision = rev_ws;
    fin_auth.parent_generation = parent.0;
    let r_stale = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            4,
            fin_auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(stale_fin)),
        )
        .unwrap();
    clock.run_steps(period_ns, 2);
    let reps = drain(&handle);
    assert!(
        reps.iter().any(|r| matches!(r, Reply::Refused { request, code: "PLAN_STALE", .. } if *request == r_stale)),
        "stale FinishMacro(Done) must refuse PLAN_STALE: {reps:?}"
    );
    assert!(sup.hub().latest().unwrap().rt.owner.held.is_none(), "refused FinishMacro must NOT set held");
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO, "stale FinishMacro refusal must be 0-alloc");

    // 4b) Matching 5-revision FinishMacro(Done, HeldUpdate::Set) -> commits held, 0 allocs!
    let mut ok_fin = stale_fin;
    ok_fin.grasp_setup_revision = Some(rev_gs);
    let r_ok = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            5,
            fin_auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(ok_fin)),
        )
        .unwrap();
    clock.run_steps(period_ns, 2);
    let reps = drain(&handle);
    assert!(reps.iter().any(|r| matches!(r, Reply::Ack { request, .. } if *request == r_ok)), "{reps:?}");
    assert_eq!(
        sup.hub().latest().unwrap().rt.owner.held.map(|h| h.label.as_str().to_string()),
        Some("banana".to_string())
    );
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO, "fenced FinishMacro commit must be 0-alloc");

    handle.stop_and_join();
}

#[test]
fn capped_grasp_child_refusal_then_acceptance_is_zero_alloc() {
    let mut inner = SupervisorInner::new(ArmConfig { collision: None, ..ArmConfig::rebot_dm() });
    inner.lease_enabled = false;
    let mut start = INSPECT;
    start[6] = inner.config.gripper_policy.as_ref().unwrap().open_rad;
    inner.commanded_positions = start.to_vec();
    inner.measured_positions = start.to_vec();
    inner.target_positions = start.to_vec();
    let stamp = inner.current_admission_stamp();
    SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
    inner.tick(0.02);
    inner.register_live_connection(1).unwrap();
    inner.prewarm_rt_buffers();
    let boot = BootId(11);
    let (mut fx, mut broker, _tw, _stop) = armd::rt_core::ops::ReleaseFixture::new(
        inner, boot, armd::rt_core::broker::Capacities::default(),
    );
    for _ in 0..4 { fx.step(); }
    let mut auth = Authority {
        epoch: fx.core.safety.epoch_id(), stop_generation: fx.core.stop_gen.load(Ordering::Acquire),
        lease_generation: 0, config_revision: fx.core.workspace_revision, parent_generation: 0,
    };
    let mut begin = BeginMacroSpec::new(MacroKind::Grasp, boot);
    begin.admission_request_id = 42;
    broker.submit(ClientId(1), 1, auth, fx.now() + DEFAULT_ACTION_DEADLINE,
        Submit::Action(ActionSubmit::BeginMacro(begin))).unwrap();
    fx.step();
    broker.poll(|_, _| true);
    let parent = fx.active().unwrap();
    auth.parent_generation = parent.0;
    let spec = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 }, timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT", contact: None,
    };
    let mut slot = prepare_child_gripper_slot(&start, GripperCommand::Close, None, true, 0.3,
        Some(8.0), None, false, spec, armd::rt_core::requests::actions::StagedLearn::Opening).unwrap();
    armd::diagnostics::alloc::time_this_thread();
    for (seq, cap) in [(2, 1.5), (3, 0.3)] {
        let Primitive::Action(StagedAction::Gripper { close_torque_nm, .. }) = &mut slot.primitive else { unreachable!() };
        *close_torque_nm = Some(cap);
        let write = |dst: &mut PlanSlot| dst.copy_from(&slot).unwrap();
        let req = broker.submit(ClientId(1), seq, auth, fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallChild {
                write: &write, prepared_boot: boot, check_workspace_revision: false,
                calibration_revision: None, grasp_setup_revision: None,
                gripper_calib_revision: None, power_budget_revision: None,
            })).unwrap();
        let before = armd::diagnostics::alloc::snapshot_counts();
        let report = fx.step();
        assert_eq!(armd::diagnostics::alloc::snapshot_counts().delta_since(before), AllocCounts::ZERO);
        if seq == 2 {
            assert_eq!(report.command, Some((req, Err("INVALID_COMMAND"))));
            assert_eq!(fx.core.target_positions, start);
        } else {
            assert!(matches!(report.command, Some((id, Ok(_))) if id == req), "{report:?}");
        }
        broker.poll(|_, _| true);
    }
}
