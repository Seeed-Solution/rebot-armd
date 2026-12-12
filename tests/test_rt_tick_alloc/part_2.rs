
/// I16 Item 3: Zero heap allocations and zero frees on `armd-control` for:
/// 1. Short-stall error formatting in `GripperMotion::step_into` on an obstructed calibration
///    stroke (and `SubState::Failed` handoff in `apply_action_step` on `macro_sub`).
/// 2. `GripPhase::Squeeze` entering squeeze, collecting samples across both normal settle windows
///    and >256-sample decimation windows, and computing medians in-place at settle completion.
#[test]
fn gripper_short_stall_error_and_grasp_squeeze_settle_are_zero_alloc() {
    use armd::motion::{
        ActiveTrajectory, GripperCommand, GripperMotion, GripperRequest, LearnMode, Reference,
        StepCtx, StepOut, StepStatus, GRIPPER_SQUEEZE_SAMPLE_CAP,
    };
    use armd::model::ArmConfig;

    // Positive control proving `Counting` detects real heap allocations and deallocations on
    // this thread so `(0, 0)` assertions below cannot pass vacuously.
    let (_, probe_a, probe_f) = counted(|| {
        let v: Vec<u8> = vec![0xAB; 64];
        std::hint::black_box(&v);
    });
    assert!(probe_a > 0 && probe_f > 0, "Counting positive control failed: ({probe_a}, {probe_f})");

    let cfg = ArmConfig::rebot_dm();
    let dof = cfg.dof;
    let g_idx = cfg.gripper_index().unwrap();
    let policy = cfg.gripper_policy.clone().unwrap();
    let limit = cfg.limits[g_idx].clone();

    // 1. Obstructed calibration stroke short-stall in `step_into`:
    //    Closing from -5.4 toward 5% (-0.285), stalled at -3.0 (>= 0.25 rad short of target).
    let mut cal_gm = GripperMotion::try_with_close_speed_limit(
        GripperRequest {
            command: GripperCommand::Move,
            fraction: Some(0.05),
            grasp: false,
            speed: 0.30,
            timeout_s: None,
            tag: None,
        },
        policy.clone(),
        limit.clone(),
        -5.4,
        g_idx,
        Some(0.30),
    )
    .unwrap()
    .with_baseline(None, LearnMode::Calibration);

    let mut out = StepOut {
        positions: Vec::with_capacity(dof),
        velocities: Vec::with_capacity(dof),
        ..Default::default()
    };
    let mut commanded = vec![0.0f32; dof];
    let mut measured = vec![0.0f32; dof];
    let cmd_vel = vec![0.0f32; dof];
    let meas_vel = vec![0.0f32; dof];
    let mut torques = vec![0.0f32; dof];
    let loads = vec![0.0f32; dof];
    commanded[g_idx] = -2.8;
    measured[g_idx] = -3.0;
    torques[g_idx] = 0.70;

    let stalled_ctx = StepCtx {
        dt: 0.02,
        time_scale: 1.0,
        measured: &measured,
        measured_velocities: &meas_vel,
        commanded: &commanded,
        commanded_velocities: &cmd_vel,
        torques: &torques,
        loads: &loads,
        feedback_fresh: true,
        torque_feedback: true,
        load_feedback: false,
        gripper_stalled: true,
        gripper_stall_sign: 1.0,
        gripper_force_capped: false,
    };

    let ((), allocs, frees) = counted(|| cal_gm.step_into(&stalled_ctx, &mut out));
    assert_eq!((allocs, frees), (0, 0), "obstructed calibration short-stall step_into touched allocator");
    match &out.status {
        StepStatus::Failed { code, message } => {
            assert_eq!(*code, "GRIPPER_TIMEOUT");
            assert!(
                message.as_str().contains("Gripper stalled short of target")
                    && message.as_str().contains("-3.000"),
                "unexpected short-stall message: {message}"
            );
        }
        other => panic!("expected GRIPPER_TIMEOUT short-stall failure, got {other:?}"),
    }

    // 2. Grasp squeeze: enter squeeze, accumulate >256 samples (exercising both normal and
    //    bounded 2x decimation paths) and finish settle with in-place median sorting, all (0, 0).
    let mut long_policy = policy.clone();
    long_policy.settle_ms = 5_000; // 5 s; with dt=0.01 s -> 500 samples (> GRIPPER_SQUEEZE_SAMPLE_CAP = 256)
    let mut grasp_gm = GripperMotion::try_with_close_speed_limit(
        GripperRequest {
            command: GripperCommand::Close,
            fraction: None,
            grasp: true,
            speed: 0.30,
            timeout_s: Some(30.0),
            tag: None,
        },
        long_policy,
        limit.clone(),
        -5.4,
        g_idx,
        Some(0.30),
    )
    .unwrap();

    grasp_gm.apply_close_torque_override(Some(0.30)).unwrap();
    commanded[g_idx] = -2.0;
    measured[g_idx] = -2.0;
    torques[g_idx] = 0.24;
    let enter_ctx = StepCtx {
        dt: 0.01,
        time_scale: 1.0,
        measured: &measured,
        measured_velocities: &meas_vel,
        commanded: &commanded,
        commanded_velocities: &cmd_vel,
        torques: &torques,
        loads: &loads,
        feedback_fresh: true,
        torque_feedback: true,
        load_feedback: false,
        gripper_stalled: true,
        gripper_stall_sign: 1.0,
        gripper_force_capped: false,
    };
    let ((), a_enter, f_enter) = counted(|| grasp_gm.step_into(&enter_ctx, &mut out));
    assert_eq!((a_enter, f_enter), (0, 0), "entering GripPhase::Squeeze touched allocator");
    assert_eq!(out.status, StepStatus::Running);

    let mut settle_ticks = 0usize;
    let mut settled_done = None;
    let mut total_a = 0u64;
    let mut total_f = 0u64;
    for tick in 0..800 {
        commanded[g_idx] = out.positions[g_idx];
        // Wire advance, cap trip, unloaded ramp ticks, then a full settle window.
        torques[g_idx] = match tick {
            0..=3 => 0.24,
            4 => 0.32,
            5..=14 => 0.0,
            _ => 0.12 + ((tick % 7) as f32) * 0.005,
        };
        let sq_ctx = StepCtx {
            dt: 0.01,
            time_scale: 1.0,
            measured: &measured,
            measured_velocities: &meas_vel,
            commanded: &commanded,
            commanded_velocities: &cmd_vel,
            torques: &torques,
            loads: &loads,
            feedback_fresh: true,
            torque_feedback: true,
            load_feedback: false,
            gripper_stalled: true,
            gripper_stall_sign: 1.0,
            gripper_force_capped: false,
        };
        let ((), a, f) = counted(|| grasp_gm.step_into(&sq_ctx, &mut out));
        total_a += a;
        total_f += f;
        settle_ticks += 1;
        if let StepStatus::Done { holding, gripper_gap_rad, .. } = out.status {
            settled_done = Some((holding, gripper_gap_rad));
            break;
        }
    }
    assert!(
        settle_ticks > GRIPPER_SQUEEZE_SAMPLE_CAP,
        "expected > {GRIPPER_SQUEEZE_SAMPLE_CAP} squeeze ticks to cover decimation, got {settle_ticks}"
    );
    assert_eq!(
        (total_a, total_f),
        (0, 0),
        "grasp squeeze sample collection / settle median touched allocator"
    );
    let (holding, gap) = settled_done.expect("grasp squeeze did not finish settle");
    assert_eq!(holding, Some(true));
    assert!((gap.unwrap() - 2.0).abs() < 1e-3);

    // 3. Full `SupervisorInner::tick_publish` coverage under `rt_executor_owned = true`:
    //    3a. Grasp squeeze entry, every steady squeeze tick, AND the settle completion tick
    //        perform `(0, 0)` allocs/frees (retiring `ActiveTrajectory` off-thread).
    {
        let mut inner = supervisor(false);
        inner.rt_executor_owned = true;
        inner.commanded_positions[g_idx] = -2.0;
        inner.measured_positions[g_idx] = -2.0;
        inner.target_positions[g_idx] = -2.0;
        let ep = inner.safety.epoch_id();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        let (grasp_id, _) = SupervisorInner::start_gripper(
            admitted,
            GripperRequest {
                command: GripperCommand::Close,
                fraction: None,
                grasp: true,
                speed: 0.30,
                timeout_s: Some(10.0),
                tag: None,
            },
            ep,
        )
        .unwrap();
        warm(&mut inner, 3);
        // Latch stall so the next tick enters `GripPhase::Squeeze`, then step through all settle ticks.
        inner.gripper_stalled = true;
        inner.gripper_stall_sign = 1.0;
        let mut steady_squeeze_ticks = 0usize;
        let mut done_status = None;
        for _ in 0..80 {
            let (a, f) = tick_counted(&mut inner);
            let act = inner.last_action.as_ref().unwrap();
            assert_eq!(act.id, grasp_id);
            assert_eq!((a, f), (0, 0), "grasp squeeze/settle tick_publish touched allocator");
            if act.is_running() {
                steady_squeeze_ticks += 1;
            } else {
                done_status = Some(act.clone());
                break;
            }
        }
        assert!(steady_squeeze_ticks >= 10, "expected >= 10 steady squeeze ticks, got {steady_squeeze_ticks}");
        let done = done_status.expect("grasp squeeze did not finish via tick_publish");
        assert_eq!(done.state.as_str(), "done", "{done:?}");
        assert!(inner.pop_retired_trajectory().is_some(), "expected retired trajectory after grasp settle");
    }

    //    3b. Obstructed calibration macro stroke short-stall tick performs `(0, 0)` allocs/frees
    //        (retiring `Box<GripperMotion>` + `Box<MoveSamples>` off-thread).
    {
        let mut inner = supervisor(false);
        inner.rt_executor_owned = true;
        inner.commanded_positions[g_idx] = -2.0;
        inner.measured_positions[g_idx] = -2.0;
        inner.target_positions[g_idx] = -2.0;
        let ep = inner.safety.epoch_id();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        let cal_id = SupervisorInner::begin_orchestrated_action(admitted, "gripper_calibrate", None, ep).unwrap();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::start_macro_gripper_learning_within(
            admitted,
            cal_id,
            GripperRequest {
                command: GripperCommand::Move,
                fraction: Some(0.05),
                grasp: false,
                speed: 0.30,
                timeout_s: None,
                tag: None,
            },
            LearnMode::Calibration,
            None,
            false,
        )
        .unwrap();
        warm(&mut inner, 3);
        inner.gripper_stalled = true;
        inner.gripper_stall_sign = 1.0;
        let (a_fail, f_fail) = tick_counted(&mut inner);
        assert_eq!((a_fail, f_fail), (0, 0), "obstructed calibration short-stall tick touched allocator");
        match inner.macro_run.as_ref().map(|m| &m.sub) {
            Some(armd::macro_action::SubState::Failed { code, message }) => {
                assert_eq!(code.as_str(), "GRIPPER_TIMEOUT");
                assert!(message.as_str().contains("Gripper stalled short of target"), "{message}");
            }
            other => panic!("expected macro SubState::Failed(GRIPPER_TIMEOUT), got {other:?}"),
        }
        assert!(inner.pop_retired_trajectory().is_some(), "expected retired trajectory after macro short-stall");
    }

    //    3c. Non-macro direct gripper short-stall tick (`apply_action_step` -> `action_msg_spares`
    //        + `ObservationSpares.action_msg`) performs `(0, 0)` allocs/frees on `armd-control`.
    {
        let mut inner = supervisor(false);
        inner.rt_executor_owned = true;
        inner.commanded_positions[g_idx] = -2.0;
        inner.measured_positions[g_idx] = -2.0;
        inner.target_positions[g_idx] = -2.0;
        let ep = inner.safety.epoch_id();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        let (act_id, _) = SupervisorInner::start_gripper(
            admitted,
            GripperRequest {
                command: GripperCommand::Move,
                fraction: Some(0.0),
                grasp: false,
                speed: 0.30,
                timeout_s: None,
                tag: None,
            },
            ep,
        )
        .unwrap();
        warm(&mut inner, 3);
        inner.gripper_stalled = true;
        inner.gripper_stall_sign = 1.0;
        let (a_fail, f_fail) = tick_counted(&mut inner);
        assert_eq!((a_fail, f_fail), (0, 0), "non-macro gripper short-stall tick touched allocator");
        let act = inner.last_action.as_ref().unwrap();
        assert_eq!(act.id, act_id);
        assert_eq!(act.state.as_str(), "failed");
        assert_eq!(act.code.as_deref(), Some("GRIPPER_TIMEOUT"));
        assert!(
            act.message.as_deref().is_some_and(|m| m.contains("Gripper stalled short of target")),
            "{:?}",
            act.message
        );
        assert!(inner.pop_retired_trajectory().is_some(), "expected retired trajectory after direct short-stall");
    }

    //    3d. Back-to-back RT-started (`CoreOps::commit_primitive` -> `begin_action_rt`, never
    //        refilling spares) failures across 3 consecutive actions: every RT start
    //        (`previous_action` move + spare recycling), every observation publish (`out.action`
    //        + `out.previous_action` `None -> Some` & replacement), every short-stall failure
    //        tick, and non-running `finish_action` spare recycling performs `(0, 0)` allocs/frees.
    {
        use armd::rt_core::broker::{plan_slots, BootId, ClientId, CommandKind, Descriptor, RequestId, Stamp};
        use armd::rt_core::ids::ArmId;
        use armd::rt_core::ops::{CommitCtx, CoreOps, PlanSlot};

        let mut inner = supervisor(false);
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).unwrap();
        inner.commanded_positions[g_idx] = -2.0;
        inner.measured_positions[g_idx] = -2.0;
        inner.target_positions[g_idx] = -2.0;
        warm(&mut inner, 3);

        let boot = BootId::fresh();
        inner.set_boot_id(boot);
        let (mut pw, _pr) = plan_slots(1, PlanSlot::default);
        let h_plan = pw.stage(|_| {}).unwrap();
        let mut last_id = 0u64;

        for round in 1..=3usize {
            let mut jog_target = inner.commanded_positions.clone();
            jog_target[0] += 0.05;
            let now = Instant::now();
            let ctx = CommitCtx {
                arm: ArmId::LOCAL,
                boot,
                now,
                stop_generation: 0,
            };
            let auth = inner.authority(&ctx);
            let mut snap = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&inner);
            snap.authority = armd::rt_core::requests::motion::PlanAuthority {
                boot,
                epoch: auth.epoch,
                lease_generation: auth.lease_generation,
                stop_generation: auth.stop_generation,
                deadline: now + Duration::from_secs(10),
            };
            let jog_slot = armd::rt_core::requests::motion::prepare_motion(
                &snap,
                &armd::rt_core::requests::motion::MotionRequest::jog(jog_target, Some(1.0), None),
            ).unwrap().slot;
            let d = Descriptor {
                stamp: Stamp {
                    arm: ArmId::LOCAL,
                    boot,
                    request: RequestId(round as u64),
                    client: ClientId(1),
                    client_seq: round as u64,
                    authority: auth,
                    deadline: now + Duration::from_secs(10),
                },
                kind: CommandKind::Install { plan: h_plan },
            };
            // `commit_install_slot` enters `install_jog_at` -> `begin_action_rt` (no off-RT spare refill).
            let (res, a_start, f_start) = counted(|| inner.commit_install_slot(&d, &jog_slot, &ctx));
            let act_id = res.unwrap().action().unwrap().0;
            last_id = act_id;
            assert_eq!(
                (a_start, f_start),
                (0, 0),
                "round {round} commit_primitive/begin_action_rt touched allocator"
            );
            // Replace the quintic with a boxed GripperMotion off-RT (outside `counted`) so the
            // failure goes through `apply_action_step` short-stall with that RT-started `act_id`.
            let gm = GripperMotion::try_with_close_speed_limit(
                GripperRequest {
                    command: GripperCommand::Move,
                    fraction: Some(0.0),
                    grasp: false,
                    speed: 0.30,
                    timeout_s: None,
                    tag: None,
                },
                policy.clone(),
                limit.clone(),
                -2.0,
                g_idx,
                Some(0.30),
            )
            .unwrap();
            let _old_quintic = inner.active_trajectory.replace(ActiveTrajectory::new(
                Some(act_id),
                Reference::Gripper(Box::new(gm)),
            ));
            // Running ticks publish `previous_action` (`None -> Some` on round 2; replacement on round 3).
            for _ in 0..3 {
                let (a_run, f_run) = tick_counted(&mut inner);
                assert_eq!((a_run, f_run), (0, 0), "round {round} running tick_publish touched allocator");
            }
            // Trigger short-stall failure and verify `(0, 0)` on the failure tick.
            inner.gripper_stalled = true;
            inner.gripper_stall_sign = 1.0;
            let (a_fail, f_fail) = tick_counted(&mut inner);
            assert_eq!((a_fail, f_fail), (0, 0), "round {round} short-stall failure tick touched allocator");
            let act = inner.last_action.as_ref().unwrap();
            assert_eq!(act.id, act_id);
            assert_eq!(act.state.as_str(), "failed");
            assert_eq!(act.code.as_deref(), Some("GRIPPER_TIMEOUT"));
            assert!(
                act.message.as_deref().is_some_and(|m| m.contains("Gripper stalled short of target")),
                "round {round}: {:?}",
                act.message
            );
            if round >= 2 {
                let prev = inner.previous_action.as_ref().map(|(a, _)| a).expect("expected previous_action");
                assert!(
                    prev.message.as_deref().is_some_and(|m| m.contains("Gripper stalled short of target")),
                    "round {round} prev: {:?}",
                    prev.message
                );
            }
            // Drain retired trajectory off-thread and reset stall latch for the next round.
            assert!(inner.pop_retired_trajectory().is_some(), "round {round}: expected retired trajectory");
            inner.gripper_stalled = false;
            inner.gripper_stall_sign = 0.0;
        }
        // Non-running `finish_action` recycles an unused message buffer into `action_msg_spares` with `(0, 0)`.
        let spare_msg = String::with_capacity(256);
        let (_, a_noop, f_noop) = counted(|| {
            inner.finish_action(last_id, "failed", Some("GRIPPER_TIMEOUT"), Some(spare_msg), None, None, None);
        });
        assert_eq!((a_noop, f_noop), (0, 0), "non-running finish_action touched allocator");
    }
}
