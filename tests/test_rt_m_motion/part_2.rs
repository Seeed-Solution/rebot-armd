
// ============================================================================
// 8. Round 2 M1: Prepared plan authority (boot, epoch, lease, stop_gen, deadline)
// ============================================================================

#[test]
fn m1_prepared_plan_authority_and_deadline_enforced_at_install() {
    // 8a. ArmSupervisor::home queued behind a saturated Tokio blocking pool past its bounded
    //     deadline is refused with DEADLINE_EXPIRED and produces zero motion.
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .max_blocking_threads(2)
        .enable_all()
        .build()
        .unwrap();
    rt.block_on(async {
        let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()));
        sup.set_lease_enabled(false).await;
        sup.set_motion_plan_deadline(Duration::from_millis(45)).await;
        {
            let mut inner = sup.inner().write().await;
            let stamp = inner.current_admission_stamp();
            SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
            inner.commanded_positions = vec![0.8, 0.4];
            inner.measured_positions = vec![0.8, 0.4];
            inner.target_positions = vec![0.8, 0.4];
        }
        let ep = sup.get_observation().await.epoch_id;
        // Saturate the 2-thread blocking pool past the 45ms motion deadline.
        let entered = Arc::new(std::sync::Barrier::new(3));
        let mut blockers = Vec::new();
        for _ in 0..2 {
            let b = entered.clone();
            blockers.push(tokio::task::spawn_blocking(move || {
                b.wait();
                std::thread::sleep(Duration::from_millis(160));
            }));
        }
        entered.wait();
        let stamp = sup.capture_admission_stamp();
        let err = sup.home(stamp, None, Some(ep)).await.unwrap_err();
        for h in blockers { h.await.unwrap(); }
        match err {
            armd::ArmError::Rejected { code, .. } => assert_eq!(code, "DEADLINE_EXPIRED"),
            other => panic!("expected DEADLINE_EXPIRED behind saturated blocking pool, got {other:?}"),
        }
        assert!(sup.inner().read().await.active_trajectory.is_none(), "expired home must not start motion");
        assert_eq!(sup.get_observation().await.commanded_positions, vec![0.8, 0.4]);

        // 8c. Executor broker: a pre-Stop prepared plan staged into a post-Stop descriptor is refused
        //     with STOPPED inside the single install path (no motion starts).
        {
            let period = Duration::from_millis(5);
            let period_ns = period.as_nanos() as u64;
            let clock = ScriptedClock::new();
            let (drv, _) = MotionTestDriver::new(vec![0.8, 0.4], Duration::from_millis(4), Duration::from_millis(4), Some(clock.clone()));
            let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(drv)));
            let handle = start_scripted_executor(&sup, period, clock.clone(), true).await;
            clock.run_steps(period_ns, 2);
            let _ = submit_enable_and_wait(&sup, &handle, &clock, period_ns, 1);

            let pre_stop_snap = MotionPlanSnapshot::from_published(
                &sup.hub().latest().unwrap(),
                sup.hub().motion_config().unwrap(),
            ).unwrap();
            let pre_stop_home = req::prepare_motion(&pre_stop_snap, &MotionRequest::home(Some(0.5))).unwrap();
            let pre_stop_jog = req::prepare_motion(&pre_stop_snap, &MotionRequest::jog(vec![0.5, 0.2], Some(0.5), None)).unwrap();

            // Client Stop advances stop_generation on the executor.
            let sg = handle.stop_requests().request();
            clock.run_steps(period_ns, 2);
            assert_eq!(handle.stop_requests().applied(), sg);
            let _ = drain_replies(&handle);

            // Stage pre-Stop prepared plans under the NEW post-Stop broker authority!
            let post_stop_auth = auth_from_hub(&sup, &handle);
            assert_eq!(post_stop_auth.stop_generation, sg);
            let r_home = handle.broker().lock().unwrap().submit(
                ClientId(1), 2, post_stop_auth, clock.now() + Duration::from_secs(10),
                Submit::InstallHome(&|s: &mut PlanSlot| req::stage_home(s, &pre_stop_home.slot)),
            ).unwrap();
            clock.run_steps(period_ns, 2);
            let rs = drain_replies(&handle);
            assert!(rs.iter().any(|r| matches!(r, Reply::Refused { request, code: "STOPPED", .. } if *request == r_home)), "{rs:?}");

            let r_jog = handle.broker().lock().unwrap().submit(
                ClientId(1), 3, post_stop_auth, clock.now() + Duration::from_secs(10),
                Submit::Install(&|s: &mut PlanSlot| req::stage_jog(s, &pre_stop_jog.slot)),
            ).unwrap();
            clock.run_steps(period_ns, 2);
            let rs = drain_replies(&handle);
            assert!(rs.iter().any(|r| matches!(r, Reply::Refused { request, code: "STOPPED", .. } if *request == r_jog)), "{rs:?}");
            assert_eq!(sup.hub().latest().unwrap().obs.commanded_positions, vec![0.8, 0.4]);
            assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
            drop(handle);
        }

        // 8d. Single install function verifies ALL 5 PlanAuthority fields (boot, deadline,
        //     stop_generation, epoch, lease_generation) and refresh_for_drift_retry preserves them.
        {
            let mut inner = SupervisorInner::new(parkable_2dof_config());
            let stamp = inner.current_admission_stamp();
            SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
            inner.commanded_positions = vec![0.8, 0.4];
            inner.measured_positions = vec![0.8, 0.4];
            inner.target_positions = vec![0.8, 0.4];
            let lease_gen = inner.acquire_lease("conn-a").unwrap();
            let snap = MotionPlanSnapshot::from_supervisor(&inner);
            let base = req::prepare_motion(&snap, &MotionRequest::home(Some(0.4))).unwrap();
            let ep = inner.safety.epoch_id();

            // Wrong boot + BootId(0) fail-closed.
            let mut wrong_boot = base.slot;
            wrong_boot.authority.boot = armd::rt_core::broker::BootId(inner.boot_id().0.wrapping_add(1).max(1));
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &wrong_boot, None, Some(ep), false), Err(MotionInstallError::WrongTarget));
            let mut zero_boot = base.slot;
            zero_boot.authority.boot = armd::rt_core::broker::BootId(0);
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &zero_boot, None, Some(ep), false), Err(MotionInstallError::WrongTarget));

            // Expired deadline.
            let mut expired = base.slot;
            expired.authority.deadline = std::time::Instant::now() - Duration::from_millis(1);
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &expired, None, Some(ep), false), Err(MotionInstallError::DeadlineExpired));

            // Stale stop_generation.
            let mut stale_stop = base.slot;
            stale_stop.authority.stop_generation = inner.current_stop_gen() + 1;
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &stale_stop, None, Some(ep), false), Err(MotionInstallError::Stopped));

            // Stale epoch.
            let mut stale_epoch = base.slot;
            stale_epoch.authority.epoch = ep + 1;
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &stale_epoch, None, Some(ep), false), Err(MotionInstallError::EpochMismatch));

            // Stale lease_generation.
            let mut stale_lease = base.slot;
            stale_lease.authority.lease_generation = lease_gen + 1;
            let s = inner.current_admission_stamp();
            assert_eq!(req::install_home(&mut inner, s, &stale_lease, None, Some(ep), false), Err(MotionInstallError::LeaseLost));

            // refresh_for_drift_retry preserves original authority & deadline without extending.
            let orig_auth = snap.authority;
            inner.commanded_positions[0] += 0.05;
            let refreshed = MotionPlanSnapshot::refresh_for_drift_retry(&inner, &snap).unwrap();
            assert_eq!(refreshed.authority, orig_auth, "drift retry must preserve original request authority and deadline");
        }
    });
}

// ============================================================================
// 9. Round 2 M2: Off-thread lease-expiry watchdog park (0 alloc), bare JointQuintic
//    refusal on RT, legacy watchdog park off SupervisorLock, and MIT park off WS lock
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m2_off_thread_watchdog_park_bare_quintic_refusal_mit_handback_and_zero_alloc() {
    use armd::driver::rt_contract::testing::{PostReadySetup, arm_executor_stepped};

    let period = Duration::from_millis(5);
    let period_ns = period.as_nanos() as u64;

    // 9a. Bare broker `Primitive::JointQuintic` without `PreparedMotionSlot` is refused on
    //     armd-control without planning and with AllocCounts::ZERO.
    {
        let clock = ScriptedClock::new();
        let (drv, _) = MotionTestDriver::new(vec![0.4, 0.2], Duration::from_millis(4), Duration::from_millis(4), Some(clock.clone()));
        let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(drv)));
        let handle = start_scripted_executor(&sup, period, clock.clone(), true).await;
        clock.run_steps(period_ns, 2);
        let auth = submit_enable_and_wait(&sup, &handle, &clock, period_ns, 1);
        let prim = armd::rt_core::ops::Primitive::joint_quintic(&[0.4, 0.2], &[0.1, 0.1], 0.5).unwrap();
        let req_id = handle.broker().lock().unwrap().submit(
            ClientId(1), 2, auth, clock.now() + Duration::from_secs(10),
            Submit::Install(&move |s: &mut PlanSlot| s.set(prim)),
        ).unwrap();
        clock.run_steps(period_ns, 3);
        let rs = drain_replies(&handle);
        assert!(rs.iter().any(|r| matches!(r, Reply::Refused { request, code: "INVALID_COMMAND", .. } if *request == req_id)), "{rs:?}");
        assert_eq!(sup.hub().latest().unwrap().obs.commanded_positions, vec![0.4, 0.2]);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
        drop(handle);
    }

    // 9b. Executor lease-expiry NormalUnload: holds at measured position while off-RT armd-persist
    //     prepares the park plan, installs via shared `install_watchdog_park`, ignores client Stop,
    //     parks to rest, disables torque, and runs with strictly AllocCounts::ZERO on armd-control!
    {
        let mut cfg = parkable_2dof_config();
        cfg.lease_timeout_ms = 60;
        let clock = ScriptedClock::new();
        let (drv, knobs) = MotionTestDriver::new(vec![0.6, 0.3], Duration::from_millis(4), Duration::from_millis(4), Some(clock.clone()));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.commanded_positions = vec![0.6, 0.3];
            inner.measured_positions = vec![0.6, 0.3];
            inner.target_positions = vec![0.6, 0.3];
        }
        let setup = PostReadySetup::new(|inner, _| {
            inner.lease_enabled = true;
            inner.acquire_lease("client-wd").unwrap();
            inner.last_heartbeat = Instant::now() - Duration::from_millis(200);
        });
        let mut exec_cfg = ExecutorConfig::for_tests(period);
        exec_cfg.alloc_timing = true;
        let mut hooks = PersistTestHooks::default();
        hooks.clock = Some(clock.clone());
        hooks.after_release_fixture_setup = Some(setup.hook());
        let handle = sup.start_executor_with_hooks(exec_cfg, hooks).await.unwrap();
        arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
        setup.apply_stepped(|| clock.run_steps(period_ns, 1));
        let before_watchdog = handle.stats().total_allocs();

        // The next release triggers watchdog park preparation and holds at the measured pose.
        clock.run_steps(period_ns, 1);
        let snap1 = sup.hub().latest().unwrap();
        assert_ne!(snap1.rt.watchdog_park_pending_gen, 0, "must defer watchdog park planning off armd-control");
        assert_eq!(snap1.obs.commanded_positions, vec![0.6, 0.3], "must hold at measured position while preparing");
        assert!(snap1.obs.is_torqued);

        // Client Stop during the off-thread prepare window must NOT cancel the watchdog park.
        let sg = handle.stop_requests().request();
        clock.run_steps(period_ns, 1);
        assert_eq!(handle.stop_requests().applied(), sg);

        // Let armd-persist prepare off-thread and push the Copy WatchdogParkPlan, then run to Idle!
        let mut reached_idle = false;
        for _ in 0..800 {
            clock.run_steps(period_ns, 2);
            let s = sup.hub().latest().unwrap();
            if s.obs.safety_state == SafetyState::Idle && !s.obs.is_torqued {
                reached_idle = true;
                break;
            }
            if s.rt.watchdog_park_pending_gen != 0 {
                std::thread::sleep(Duration::from_millis(2));
            }
        }
        assert!(reached_idle, "executor off-thread watchdog park did not reach Idle: {:?}", sup.hub().latest().map(|s| s.obs.safety_state.clone()));
        assert!(knobs.disable_started.load(Ordering::Acquire));
        let end_snap = sup.hub().latest().unwrap();
        assert!(end_snap.obs.positions.iter().all(|p| p.abs() < 1e-2), "ended at rest: {:?}", end_snap.obs.positions);
        assert_eq!(handle.stats().total_allocs().delta_since(before_watchdog), AllocCounts::ZERO, "lease-expiry watchdog park must perform zero alloc/free on armd-control");
        drop(handle);
    }

    // 9c. Legacy watchdog park off SupervisorLock: heavy workspace + resting pose, expires under
    //     control_tick -> parks to rest and disables torque with write-lock hold <= 2 ms.
    {
        let mut cfg = dm_config_with_planning_load();
        cfg.lease_timeout_ms = 40;
        let mut q0 = cfg.resting_positions().to_vec();
        q0[0] += 0.25;
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        {
            let mut inner = sup.inner().write().await;
            let _ = inner.acquire_lease("client-legacy-wd").unwrap();
            inner.commanded_positions = q0.clone();
            inner.measured_positions = q0.clone();
            inner.target_positions = q0.clone();
            inner.last_heartbeat = std::time::Instant::now() - Duration::from_millis(120);
        }
        let _ = tokio::task::spawn_blocking(|| {}).await;
        let _ = sup.inner().take_log();
        sup.inner().set_hold_history_enabled(true);
        let mut reached_idle = false;
        for _ in 0..400 {
            sup.control_tick(0.02).await;
            let obs = sup.get_observation().await;
            if obs.safety_state == SafetyState::Idle && !obs.is_torqued {
                reached_idle = true;
                break;
            }
            if sup.inner().read().await.active_trajectory.is_none() {
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        }
        let holds = sup.inner().take_hold_history();
        sup.inner().set_hold_history_enabled(false);
        assert!(reached_idle, "legacy off-lock watchdog park did not complete");
        assert!(!holds.is_empty(), "expected recorded SupervisorLock holds during legacy watchdog park");
        for h in &holds {
            assert_eq!(
                h.io_timing.map_or(0, |io| io.sleep_us),
                0,
                "legacy watchdog SupervisorLock guard must never sleep: {h:?}"
            );
            if let Some(cpu) = h.cpu_hold {
                assert!(
                    cpu <= Duration::from_millis(2),
                    "legacy watchdog on-CPU guard hold must stay <= 2 ms (cpu={cpu:?}, wall={:?}, hold={h:?})",
                    h.hold(),
                );
            } else if h.involuntary_csw == 0 && h.voluntary_csw == 0 {
                assert!(
                    h.hold() <= Duration::from_millis(2),
                    "legacy watchdog unpreempted guard hold must stay <= 2 ms (wall={:?}, hold={h:?})",
                    h.hold(),
                );
            }
        }
        let stats = sup.tick_stats();
        eprintln!(
            "LEGACY_WATCHDOG_TIMING holds={} lock_us.max={} writer_hold_us.max={}",
            holds.len(),
            stats.lock_us.max,
            stats.writer_hold_us.max,
        );
    }

    // 9d. Legacy MIT stationary park: install_park defers to WaitingMitHandback WITHOUT calling
    //     blocking `set_joint_modes_confirmed` under the WS write lock; tick hands back off WS lock.
    {
        let limits: Vec<DamiaoLimits> = ArmConfig::rebot_dm().damiao_ranges.unwrap().iter().map(|r| r.limits()).collect();
        let bus = FakeBus::with_clock(&limits, armd::transport::MockClock::new());
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7]).with_joint_limits(limits.clone()).unwrap();
        bus.with(|s| { s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 2000); s.push_all_feedback(); });
        drv.read_joint_states().unwrap();
        let mut inner = SupervisorInner::new(mit_config_j4()).with_driver(Box::new(drv));
        let l = limits[3];
        let rec = MitQualificationFile {
            version: mit::QUALIFICATION_VERSION,
            joints: vec![MitJointQualification {
                profile_id: "rebot_b601dm".into(), joint: 4, joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
                zero_fingerprint: mit::zero_fingerprint(0.0), motor_id: 4, reply_id: 0x14, esc_id: 4, mst_id: 0x14, sw_ver: SW_VER,
                pmax: l.p_max, vmax: l.v_max, tmax: l.t_max, timeout_raw: 2000, timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                timeout_unit_verified: true, tested_response: "disabled".into(), measured_expiry_ms: 101.0, worst_latency_ms: 8.0,
                load_envelope: "unloaded, supported".into(), max_kp: 15.0, max_kd: 0.5, effort_ceiling_nm: 4.0,
                date: "2026-11-22T00:00:00Z".into(), trace_id: "test".into(),
            }],
            invalidated: None,
        };
        inner.set_calibration(Some(armd::calibration::CalibrationFile { mit_qualification: serde_json::to_value(&rec).ok(), ..Default::default() }));
        let stamp = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
        for _ in 0..10 {
            inner.tick(0.01);
            if inner.mit_active() { break; }
        }
        assert!(inner.mit_active());
        assert!(inner.commanded_velocities.iter().all(|&v| v == 0.0), "stationary MIT arm");

        let snap = MotionPlanSnapshot::from_supervisor(&inner);
        let park_plan = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
        assert!(park_plan.slot.for_mit_deferral);
        let stamp = inner.current_admission_stamp();
        let ep = inner.safety.epoch_id();
        let installed = req::install_park(&mut inner, stamp, &park_plan.slot, None, Some(ep), false).unwrap();
        let park_id = match installed {
            MotionInstalled::DeferredContinuation { action_id, .. } => action_id,
            other => panic!("stationary MIT park must defer handback off WS write lock, got {other:?}"),
        };
        assert_eq!(inner.park_continuation().unwrap().phase, ParkContinuationPhase::WaitingMitHandback);
        assert!(inner.mit_active(), "MIT handback must NOT have executed synchronously under WS write lock");

        for _ in 0..10 {
            inner.tick(0.01);
            if !inner.mit_active() && inner.park_continuation().is_some_and(|c| c.phase == ParkContinuationPhase::ReadyForPlan) {
                break;
            }
        }
        assert!(!inner.mit_active(), "control tick completes MIT handback off WS write lock");
        assert_eq!(inner.park_continuation().unwrap().phase, ParkContinuationPhase::ReadyForPlan);
        let cont_plan = req::prepare_motion(&MotionPlanSnapshot::from_supervisor(&inner), &MotionRequest::park()).unwrap();
        req::install_park_continuation(&mut inner, park_id, &cont_plan.slot, None, Some(ep), false).unwrap();
        assert!(inner.park_continuation().is_none() && inner.pending_normal_unload);
    }

    // 9e. Round 3 Item 3: RT watchdog park settle-timeout branches (`at_pose` grace extension +
    //     grace expiry `WatchdogTimeout`, AND `!at_pose` immediate `WatchdogTimeout`) must execute
    //     on `armd-control` with strictly `AllocCounts::ZERO` (no diagnostic `String` allocations).
    for test_at_pose_grace in [true, false] {
        let step_period = Duration::from_millis(20);
        let step_period_ns = step_period.as_nanos() as u64;
        let mut cfg = parkable_2dof_config();
        cfg.lease_timeout_ms = 60;
        let clock = ScriptedClock::new();
        let (drv, knobs) = MotionTestDriver::new(vec![0.12, 0.05], Duration::from_millis(4), Duration::from_millis(4), Some(clock.clone()));
        if test_at_pose_grace {
            // Reach resting pose [0.0, 0.0] (`at_pose == true`), but report velocity > max_velocity
            // (0.015 rad/s) so the stationary settle window never completes -> exercises grace grant
            // AND post-grace WatchdogTimeout latch.
            knobs.reported_vel_j0_bits.store(0.05f32.to_bits(), Ordering::Relaxed);
        } else {
            // Keep measured joint 0 outside resting_pose tolerance (0.08 rad) yet well below
            // following_error bound so `at_pose == false` -> immediate WatchdogTimeout without grace.
            knobs.override_q0_bits.store(0.12f32.to_bits(), Ordering::Relaxed);
        }
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.commanded_positions = vec![0.12, 0.05];
            inner.measured_positions = vec![0.12, 0.05];
            inner.target_positions = vec![0.12, 0.05];
        }
        let setup = PostReadySetup::new(|inner, _| {
            inner.lease_enabled = true;
            inner.acquire_lease("client-wd-settle-timeout").unwrap();
            inner.last_heartbeat = Instant::now() - Duration::from_millis(200);
        });
        let mut exec_cfg = ExecutorConfig::for_tests(step_period);
        exec_cfg.alloc_timing = true;
        let mut hooks = PersistTestHooks::default();
        hooks.clock = Some(clock.clone());
        hooks.after_release_fixture_setup = Some(setup.hook());
        let handle = sup.start_executor_with_hooks(exec_cfg, hooks).await.unwrap();
        arm_executor_stepped(&handle, || clock.run_steps(step_period_ns, 1)).await;
        setup.apply_stepped(|| clock.run_steps(step_period_ns, 1));
        let before_watchdog = handle.stats().total_allocs();

        // The next release expires the lease and defers watchdog park planning off-thread.
        clock.run_steps(step_period_ns, 1);
        assert_ne!(sup.hub().latest().unwrap().rt.watchdog_park_pending_gen, 0);

        // Wait for off-thread watchdog park to be planned and installed by armd-persist.
        let mut installed = false;
        for _ in 0..80 {
            clock.run_steps(step_period_ns, 1);
            let s = sup.hub().latest().unwrap();
            if s.rt.watchdog_park_pending_gen == 0 && s.obs.safety_state.is_operational() {
                installed = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(installed, "off-thread watchdog park must install before settle-timeout check");

        // Advance past WATCHDOG_PARK_TIMEOUT (10 s) + WATCHDOG_PARK_SETTLE_GRACE (5 s) = ~16 s.
        let mut saw_grace_still_operational = false;
        let mut latched_watchdog_fault = false;
        let mut fault_step = 0usize;
        for step in 1..=950 {
            clock.run_steps(step_period_ns, 1);
            let s = sup.hub().latest().unwrap();
            if test_at_pose_grace && step == 560 {
                // ~11.2 s: initial 10 s budget expired, 5 s grace must keep the arm operational.
                assert!(
                    s.obs.safety_state.is_operational(),
                    "grace window must keep arm operational past initial 10 s budget; got {:?}",
                    s.obs.safety_state
                );
                saw_grace_still_operational = true;
            }
            if matches!(s.obs.safety_state, SafetyState::Fault(armd::safety::FaultReason::WatchdogTimeout)) {
                assert!(s.obs.is_torqued, "torque must remain held on WatchdogTimeout");
                latched_watchdog_fault = true;
                fault_step = step;
                break;
            }
        }
        if test_at_pose_grace {
            assert!(saw_grace_still_operational, "at-pose settle timeout must grant grace window first");
            assert!(fault_step > 560, "at-pose fault must occur only after 5 s grace expires (step={fault_step})");
        } else {
            assert!(fault_step < 560, "off-pose timeout must latch immediately without 5 s grace (step={fault_step})");
        }
        assert!(latched_watchdog_fault, "settle timeout (test_at_pose_grace={test_at_pose_grace}) must latch WatchdogTimeout");
        assert!(!knobs.disable_started.load(Ordering::Acquire), "must not cut torque when settle timed out");
        assert_eq!(
            handle.stats().total_allocs().delta_since(before_watchdog),
            AllocCounts::ZERO,
            "RT settle-timeout branch (test_at_pose_grace={test_at_pose_grace}) must perform zero heap alloc/free on armd-control"
        );
        drop(handle);
    }
}

// ============================================================================
// 10. Round 2 M3: Park's first disable frame rechecks pending Stop / stop_gen
//     at the driver's transmit gate (`DamiaoArmDriver::send`)
// ============================================================================

#[test]
fn m3_client_park_first_disable_frame_rechecks_stop_at_driver_tx_gate() {
    use armd::driver::FeetechArmDriver;
    use armd::protocol::feetech;
    use armd::rt_core::urgent::{EstopGate, StopRequests};
    use armd::transport::{CanFrame, CanTransport, DriverClock, Transport, TransportError};

    struct RaceStopCan {
        inner: FakeBus,
        nonblocking_rt: bool,
        fire_stop_on_receive: Arc<AtomicBool>,
        fire_stop_on_first_disable_tx: Arc<AtomicBool>,
        would_block_and_stop_on_first_disable_tx: Arc<AtomicBool>,
        stops: StopRequests,
        disable_tx_count: Arc<std::sync::atomic::AtomicUsize>,
    }

    impl CanTransport for RaceStopCan {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let is_disable = frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD];
            if is_disable && self.would_block_and_stop_on_first_disable_tx.swap(false, Ordering::SeqCst) {
                let _ = self.stops.request();
                return Err(TransportError::WouldBlock);
            }
            if is_disable {
                self.disable_tx_count.fetch_add(1, Ordering::SeqCst);
            }
            let r = self.inner.transmit(frame);
            if is_disable && self.fire_stop_on_first_disable_tx.swap(false, Ordering::SeqCst) {
                let _ = self.stops.request();
            }
            r
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.receive_timestamped().map(|(f, _)| f)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            if self.fire_stop_on_receive.swap(false, Ordering::SeqCst) {
                let _ = self.stops.request();
            }
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
        fn supports_bounded_flush(&self) -> bool { true }
        fn supports_nonblocking_rt(&self) -> bool { self.nonblocking_rt }
    }

    let limits: Vec<DamiaoLimits> = ArmConfig::rebot_dm().damiao_ranges.unwrap()[..2].iter().map(|r| r.limits()).collect();

    // 10a. Direct driver-boundary checks on `DamiaoArmDriver::begin_client_park_disable`.
    {
        let clock = armd::transport::MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        let stops = StopRequests::default();
        let req_estop = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let app_estop = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let fire_rx = Arc::new(AtomicBool::new(false));
        let fire_tx = Arc::new(AtomicBool::new(false));
        let wb_stop = Arc::new(AtomicBool::new(false));
        let disable_tx = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let can = RaceStopCan {
            inner: bus.clone(),
            nonblocking_rt: true,
            fire_stop_on_receive: fire_rx.clone(),
            fire_stop_on_first_disable_tx: fire_tx.clone(),
            would_block_and_stop_on_first_disable_tx: wb_stop.clone(),
            stops: stops.clone(),
            disable_tx_count: disable_tx.clone(),
        };
        let mut drv = DamiaoArmDriver::new_without_timeout_check(can, vec![1, 2]).with_joint_limits(limits.clone()).unwrap();
        drv.set_estop_gate(EstopGate::new(req_estop, app_estop).with_stops(stops.clone()));
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        arm_joints[1] = 1;
        drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(false)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 2,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        drv.set_torque(true).unwrap();
        // Accumulate K=3 causal rest samples so the rest-pose gate is confirmed before testing
        // client-park Stop linearization at the driver TX choke point.
        for _ in 0..3 {
            clock.advance(Duration::from_millis(12));
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        assert_eq!(drv.enable_state(), EnableState::Enabled);
        assert_eq!(disable_tx.load(Ordering::SeqCst), 0);

        // (1) Client Stop fires inside `begin_client_park_disable`'s RX drain RIGHT BEFORE motor 0 TX:
        //     Step 3/Step 5 inside `send(TxKind::ClientParkDisable)` inhibits motor 0 -> 0 frames sent,
        //     driver stays Enabled with no torque transition mutation.
        fire_rx.store(true, Ordering::SeqCst);
        let err = drv.begin_client_park_disable(None, Some(0)).unwrap_err();
        assert!(armd::driver::is_estop_inhibited(&err), "expected EstopInhibited, got {err:?}");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 0, "zero disable frames may transmit when Stop races motor 0");
        assert_eq!(drv.enable_state(), EnableState::Enabled);
        assert!(!drv.torque_transition_pending());

        // (2) Stop generation already applied (`pending() == false`), but caller passes stale `expected_stop_gen`:
        //     Step 5 `current_stop_stamp() != expected_stamp` still refuses motor 0 -> 0 frames sent.
        let sg = stops.current();
        assert_eq!(sg, 1);
        stops.mark_applied(sg);
        let err2 = drv.begin_client_park_disable(Some(0), Some(0)).unwrap_err();
        assert!(armd::driver::is_estop_inhibited(&err2), "stale stop_gen must be refused: {err2:?}");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 0);
        assert_eq!(drv.enable_state(), EnableState::Enabled);

        // (3) WouldBlock on motor 0 followed by client Stop BEFORE motor 1:
        //     per-motor recheck refuses motor 1 -> 0 disable frames transmitted, driver stays Enabled.
        wb_stop.store(true, Ordering::SeqCst);
        let err3 = drv.begin_client_park_disable(Some(0), Some(sg)).unwrap_err();
        assert!(armd::driver::is_estop_inhibited(&err3), "WouldBlock + Stop before motor 1 must return EstopInhibited, got {err3:?}");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 0, "motor 1 disable must NOT transmit after motor 0 WouldBlock + Stop");
        assert_eq!(drv.enable_state(), EnableState::Enabled);
        assert!(!drv.torque_transition_pending());

        // (4) Motor 0 transmits disable, then client Stop arrives BEFORE motor 1:
        //     per-motor recheck blocks motor 1's disable write (only motor 0 transmitted) and reports error.
        let sg_wb = stops.current();
        assert!(sg_wb > sg && stops.pending());
        stops.mark_applied(sg_wb);
        fire_tx.store(true, Ordering::SeqCst);
        let err4 = drv.begin_client_park_disable(Some(0), Some(sg_wb)).unwrap_err();
        assert!(!armd::driver::is_estop_inhibited(&err4), "partial disable must not be masked as clean pre-tx inhibit: {err4:?}");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 1, "motor 1 must NOT transmit once Stop arrives after motor 0");

        // (5) Watchdog park (`begin_torque_budgeted(false, 0)`) ignores pending client Stop and disables all motors.
        let sg2 = stops.current();
        assert!(sg2 > sg_wb && stops.pending());
        stops.mark_applied(sg2);
        for _ in 0..3 {
            clock.advance(Duration::from_millis(12));
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        drv.set_torque(false).unwrap();
        drv.set_torque(true).unwrap();
        for _ in 0..3 {
            clock.advance(Duration::from_millis(12));
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let _ = stops.request();
        assert!(stops.pending());
        disable_tx.store(0, Ordering::SeqCst);
        drv.begin_torque_budgeted(false, 0).expect("watchdog disable must ignore client Stop");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 2);
    }

    // 10b. End-to-end `SupervisorInner::begin_park_disable_transition` on Damiao:
    //      motor 0 hits WouldBlock and fires client Stop right before motor 1 -> zero disable frames
    //      transmitted, torque stays ON, !disable_pending, park cancelled STOPPED.
    {
        let clock = armd::transport::MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        let stops = StopRequests::default();
        let fire_rx = Arc::new(AtomicBool::new(false));
        let fire_tx = Arc::new(AtomicBool::new(false));
        let wb_stop = Arc::new(AtomicBool::new(false));
        let disable_tx = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let can = RaceStopCan {
            inner: bus.clone(),
            nonblocking_rt: false,
            fire_stop_on_receive: fire_rx,
            fire_stop_on_first_disable_tx: fire_tx,
            would_block_and_stop_on_first_disable_tx: wb_stop.clone(),
            stops: stops.clone(),
            disable_tx_count: disable_tx.clone(),
        };
        let drv = DamiaoArmDriver::new_without_timeout_check(can, vec![1, 2]).with_joint_limits(limits.clone()).unwrap();
        let mut inner = SupervisorInner::new(parkable_2dof_config()).with_driver(Box::new(drv));
        inner.attach_stop_requests(stops.clone());
        bus.with(|s| s.push_all_feedback());
        let stamp = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
        inner.tick(0.01);

        let snap = MotionPlanSnapshot::from_supervisor(&inner);
        let park = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
        let stamp = inner.current_admission_stamp();
        let ep = inner.safety.epoch_id();
        req::install_park(&mut inner, stamp, &park.slot, None, Some(ep), false).unwrap();

        let mut armed = false;
        for _ in 0..320 {
            clock.advance(Duration::from_millis(10));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.01);
            if !armed && inner.unload_settle.as_ref().is_some_and(|u| u.held_s >= 0.70) {
                armed = true;
                wb_stop.store(true, Ordering::SeqCst);
            }
            if !inner.pending_normal_unload && !inner.torque_transition_pending() {
                break;
            }
        }
        assert!(armed, "Damiao unload_settle must reach >= 0.70s");
        assert!(!wb_stop.load(Ordering::SeqCst), "motor 0 WouldBlock + Stop race must have fired during park disable");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 0, "zero disable frames transmitted on motor 0 WouldBlock + Stop");
        assert!(inner.is_torqued && !inner.disable_pending, "torque must remain held and disable_pending false");
        assert_eq!(inner.last_action.as_ref().and_then(|a| a.code.as_deref()), Some("STOPPED"));
        assert_ne!(inner.safety.fault_code(), Some(FaultCode::DriverWriteFailed));
    }

    // 10b2. Regression (client park Stop fence across partial retry):
    //       motor 0 transmits disable, then client Stop arrives BEFORE motor 1's first write ->
    //       owner must NEVER hand motor 1 to an unstamped background/periodic retry across
    //       subsequent ticks (disable_tx stays == 1, torque_intent stays On, DriverWriteFailed latched).
    for rt_owned in [false, true] {
        let clock = armd::transport::MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        let stops = StopRequests::default();
        let fire_rx = Arc::new(AtomicBool::new(false));
        let fire_tx = Arc::new(AtomicBool::new(false));
        let wb_stop = Arc::new(AtomicBool::new(false));
        let disable_tx = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let can = RaceStopCan {
            inner: bus.clone(),
            nonblocking_rt: rt_owned,
            fire_stop_on_receive: fire_rx,
            fire_stop_on_first_disable_tx: fire_tx.clone(),
            would_block_and_stop_on_first_disable_tx: wb_stop,
            stops: stops.clone(),
            disable_tx_count: disable_tx.clone(),
        };
        let drv = DamiaoArmDriver::new_without_timeout_check(can, vec![1, 2]).with_joint_limits(limits.clone()).unwrap();
        let mut inner = SupervisorInner::new(parkable_2dof_config()).with_driver(Box::new(drv));
        inner.attach_stop_requests(stops.clone());
        bus.with(|s| s.push_all_feedback());
        let stamp = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
        inner.tick(0.01);

        let snap = MotionPlanSnapshot::from_supervisor(&inner);
        let park = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
        let stamp = inner.current_admission_stamp();
        let ep = inner.safety.epoch_id();
        req::install_park(&mut inner, stamp, &park.slot, None, Some(ep), false).unwrap();
        if rt_owned {
            inner.rt_executor_owned = true;
        }

        let mut armed = false;
        for _ in 0..320 {
            clock.advance(Duration::from_millis(10));
            bus.with(|s| s.push_all_feedback());
            if rt_owned {
                let b = armd::rt_core::ops::ServiceBudget {
                    now: clock.now(),
                    deadline: clock.now() + Duration::from_millis(2),
                    max_rx_frames: 32,
                };
                let _ = armd::rt_core::ops::CoreOps::poll_hardware(&mut inner, &b);
            }
            inner.tick(0.01);
            if !armed && inner.unload_settle.as_ref().is_some_and(|u| u.held_s >= 0.70) {
                armed = true;
                fire_tx.store(true, Ordering::SeqCst);
            }
            if !inner.pending_normal_unload && !inner.torque_transition_pending() {
                break;
            }
        }
        assert!(armed, "rt_owned={rt_owned}: unload_settle must reach >= 0.70s");
        assert!(!fire_tx.load(Ordering::SeqCst), "rt_owned={rt_owned}: Stop after motor 0 must have fired");
        assert_eq!(disable_tx.load(Ordering::SeqCst), 1, "rt_owned={rt_owned}: only motor 0 disabled before Stop");
        assert_eq!(inner.safety.fault_code(), Some(FaultCode::DriverWriteFailed));
        assert_eq!(inner.torque_intent, armd::TorqueIntent::On);

        // Advance > 600 ms (past both immediate RT retry and 250 ms legacy fallback) with fresh rest feedback:
        // motor 1 must NEVER receive a first disable write from any background retry after Stop.
        for _ in 0..35 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            if rt_owned {
                let b = armd::rt_core::ops::ServiceBudget {
                    now: clock.now(),
                    deadline: clock.now() + Duration::from_millis(2),
                    max_rx_frames: 32,
                };
                let _ = armd::rt_core::ops::CoreOps::poll_hardware(&mut inner, &b);
            }
            inner.tick(0.02);
        }
        assert_eq!(
            disable_tx.load(Ordering::SeqCst),
            1,
            "rt_owned={rt_owned}: motor 1 must NEVER receive its first disable from retry after Stop"
        );
        assert_eq!(inner.torque_intent, armd::TorqueIntent::On);
    }

    // 10c. SO-ARM101 / Feetech (`FeetechArmDriver`) per-servo Stop / stop_gen gate:
    //      direct driver checks (pending Stop, stale stop_gen, WouldBlock on servo 1 + Stop before
    //      servo 2, Stop after servo 1, watchdog fallback) + end-to-end `begin_park_disable_transition`.
    {
        struct RaceStopFeetechTransport {
            clock: Arc<armd::transport::MockClock>,
            rx: std::collections::VecDeque<u8>,
            torque_enabled: [bool; 2],
            disable_writes: Arc<std::sync::atomic::AtomicUsize>,
            wb_and_stop_on_first_disable: Arc<AtomicBool>,
            stop_after_first_disable: Arc<AtomicBool>,
            stops: StopRequests,
        }

        impl RaceStopFeetechTransport {
            fn feetech_resp(id: u8, params: &[u8]) -> Vec<u8> {
                let len = (params.len() + 2) as u8;
                let mut sum: u32 = u32::from(id) + u32::from(len);
                for &b in params { sum += u32::from(b); }
                let checksum = !(sum as u8);
                let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                pkt.extend_from_slice(params);
                pkt.push(checksum);
                pkt
            }
        }

        impl Transport for RaceStopFeetechTransport {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone()) }
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
                if self.rx.is_empty() {
                    return Err(TransportError::WouldBlock);
                }
                let n = buf.len().min(self.rx.len());
                for b in buf.iter_mut().take(n) {
                    *b = self.rx.pop_front().unwrap();
                }
                Ok(n)
            }
            fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
                // Feetech WRITE packet: [0xFF, 0xFF, id, 4, INST_WRITE(3), REG_TORQUE_ENABLE(40), val, csum]
                if buf.len() >= 8
                    && buf[0] == 0xFF
                    && buf[1] == 0xFF
                    && buf[4] == feetech::INST_WRITE
                    && buf[5] == feetech::REG_TORQUE_ENABLE
                {
                    let id = buf[2];
                    let val = buf[6];
                    if val == 0 {
                        if self.wb_and_stop_on_first_disable.swap(false, Ordering::SeqCst) {
                            let _ = self.stops.request();
                            return Err(TransportError::WouldBlock);
                        }
                        self.disable_writes.fetch_add(1, Ordering::SeqCst);
                        if (1..=2).contains(&id) {
                            self.torque_enabled[(id - 1) as usize] = false;
                        }
                        if self.stop_after_first_disable.swap(false, Ordering::SeqCst) {
                            let _ = self.stops.request();
                        }
                    } else if (1..=2).contains(&id) {
                        self.torque_enabled[(id - 1) as usize] = true;
                    }
                } else if buf.len() >= 8
                    && buf[0] == 0xFF
                    && buf[1] == 0xFF
                    && buf[4] == feetech::INST_READ
                    && buf[5] == feetech::REG_TORQUE_ENABLE
                {
                    let id = buf[2];
                    let val = if (1..=2).contains(&id) && self.torque_enabled[(id - 1) as usize] { 1u8 } else { 0u8 };
                    self.rx.extend(Self::feetech_resp(id, &[val]));
                } else if buf.len() >= 8
                    && buf[0] == 0xFF
                    && buf[1] == 0xFF
                    && buf[2] == feetech::BROADCAST_ID
                    && buf[4] == feetech::INST_SYNC_READ
                {
                    let reg = buf[5];
                    let data_len = buf[6];
                    let ids = &buf[7..buf.len() - 1];
                    for &id in ids {
                        if reg == feetech::REG_TORQUE_ENABLE && data_len == 1 {
                            let val = if (1..=2).contains(&id) && self.torque_enabled[(id - 1) as usize] { 1u8 } else { 0u8 };
                            self.rx.extend(Self::feetech_resp(id, &[val]));
                        } else if reg == feetech::REG_PRESENT_POSITION_L && data_len == 8 {
                            // Neutral position (2048 steps = 0 rad), velocity 0, load 0, voltage 120, temp 25.
                            let pos = 2048u16.to_le_bytes();
                            self.rx.extend(Self::feetech_resp(id, &[pos[0], pos[1], 0, 0, 0, 0, 120, 25]));
                        }
                    }
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clear_input_buffer(&mut self) { self.rx.clear(); }
        }

        let mut config = parkable_2dof_config();
        let rest = config.resting_pose.as_mut().unwrap();
        rest.support_torque_limits.clear();
        rest.support_load_limits = vec![(0, 0.25)];

        // Direct FeetechArmDriver checks
        {
            let clock = Arc::new(armd::transport::MockClock::new());
            let stops = StopRequests::default();
            let req_estop = Arc::new(std::sync::atomic::AtomicU64::new(0));
            let app_estop = Arc::new(std::sync::atomic::AtomicU64::new(0));
            let disable_writes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let wb_stop = Arc::new(AtomicBool::new(false));
            let stop_after = Arc::new(AtomicBool::new(false));
            let transport = RaceStopFeetechTransport {
                clock: clock.clone(),
                rx: std::collections::VecDeque::new(),
                torque_enabled: [false, false],
                disable_writes: disable_writes.clone(),
                wb_and_stop_on_first_disable: wb_stop.clone(),
                stop_after_first_disable: stop_after.clone(),
                stops: stops.clone(),
            };
            let mut drv = FeetechArmDriver::new(transport, vec![1, 2])
                .with_calibrated(true)
                .with_tx_echo(Some(false));
            drv.set_estop_gate(EstopGate::new(req_estop, app_estop).with_stops(stops.clone()));
            let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
            arm_joints[0] = 0;
            arm_joints[1] = 1;
            drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
                safety_stopped: Arc::new(AtomicBool::new(false)),
                has_resting_pose: true,
                arm_joints,
                arm_joints_len: 2,
                rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
                rest_pose_tolerance_rad: 0.08,
            });
            drv.set_rest_envelope(armd::driver::RestPoseEnvelope::from_config(&config));
            drv.read_joint_states().unwrap();
            drv.set_torque(true).unwrap();
            for _ in 0..3 {
                clock.advance(Duration::from_millis(12));
                drv.read_joint_states().unwrap();
            }
            assert_eq!(drv.enable_state(), EnableState::Enabled);
            assert_eq!(disable_writes.load(Ordering::SeqCst), 0);

            // (1) Pending client Stop before servo 1 -> EstopInhibited, 0 writes, stays Enabled.
            let sg1 = stops.request();
            let err1 = drv.begin_client_park_disable(None, Some(0)).unwrap_err();
            assert!(armd::driver::is_estop_inhibited(&err1), "expected EstopInhibited, got {err1:?}");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 0);
            assert_eq!(drv.enable_state(), EnableState::Enabled);

            // (2) Applied Stop with stale expected_stop_gen -> EstopInhibited, 0 writes.
            stops.mark_applied(sg1);
            let err2 = drv.begin_client_park_disable(None, Some(0)).unwrap_err();
            assert!(armd::driver::is_estop_inhibited(&err2), "stale stop_gen must be refused: {err2:?}");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 0);
            assert_eq!(drv.enable_state(), EnableState::Enabled);

            // (3) WouldBlock on servo 1 followed by Stop before servo 2 -> EstopInhibited, 0 writes!
            wb_stop.store(true, Ordering::SeqCst);
            let err3 = drv.begin_client_park_disable(None, Some(sg1)).unwrap_err();
            assert!(armd::driver::is_estop_inhibited(&err3), "WouldBlock + Stop before servo 2 must return EstopInhibited, got {err3:?}");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 0, "servo 2 disable must NOT write after servo 1 WouldBlock + Stop");
            assert_eq!(drv.enable_state(), EnableState::Enabled);

            // (4) Servo 1 succeeds, then Stop arrives before servo 2 -> servo 2 MUST NOT write!
            let sg2 = stops.current();
            assert!(sg2 > sg1 && stops.pending());
            stops.mark_applied(sg2);
            stop_after.store(true, Ordering::SeqCst);
            let err4 = drv.begin_client_park_disable(None, Some(sg2)).unwrap_err();
            assert!(!armd::driver::is_estop_inhibited(&err4), "partial servo disable must report error: {err4:?}");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 1, "servo 2 must NOT be disabled after Stop arrives mid-batch");

            // (5) Safety/watchdog `set_torque(false)` ignores pending client Stop and disables all servos.
            let sg3 = stops.current();
            assert!(sg3 > sg2 && stops.pending());
            stops.mark_applied(sg3);
            for _ in 0..3 {
                clock.advance(Duration::from_millis(12));
                drv.read_joint_states().unwrap();
            }
            drv.set_torque(false).unwrap();
            drv.read_joint_states().unwrap();
            drv.set_torque(true).unwrap();
            for _ in 0..3 {
                clock.advance(Duration::from_millis(12));
                drv.read_joint_states().unwrap();
            }
            let _ = stops.request();
            assert!(stops.pending());
            disable_writes.store(0, Ordering::SeqCst);
            drv.set_torque(false).expect("watchdog/safety disable must ignore client Stop");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 2);
            assert_eq!(drv.enable_state(), EnableState::Disabled);
        }

        // End-to-end `SupervisorInner::begin_park_disable_transition` on FeetechArmDriver:
        // servo 1 WouldBlock + Stop before servo 2 -> 0 writes, torque stays ON, park cancelled STOPPED.
        {
            let clock = Arc::new(armd::transport::MockClock::new());
            let stops = StopRequests::default();
            let disable_writes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let wb_stop = Arc::new(AtomicBool::new(false));
            let stop_after = Arc::new(AtomicBool::new(false));
            let transport = RaceStopFeetechTransport {
                clock: clock.clone(),
                rx: std::collections::VecDeque::new(),
                torque_enabled: [false, false],
                disable_writes: disable_writes.clone(),
                wb_and_stop_on_first_disable: wb_stop.clone(),
                stop_after_first_disable: stop_after,
                stops: stops.clone(),
            };
            let drv = FeetechArmDriver::new(transport, vec![1, 2])
                .with_calibrated(true)
                .with_tx_echo(Some(false));
            let mut inner = SupervisorInner::new(config).with_driver(Box::new(drv));
            inner.attach_stop_requests(stops.clone());
            inner.tick(0.01);
            let stamp = inner.current_admission_stamp();
            SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
            inner.tick(0.01);

            let snap = MotionPlanSnapshot::from_supervisor(&inner);
            let park = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
            let stamp = inner.current_admission_stamp();
            let ep = inner.safety.epoch_id();
            req::install_park(&mut inner, stamp, &park.slot, None, Some(ep), false).unwrap();

            let mut armed = false;
            for _ in 0..320 {
                clock.advance(Duration::from_millis(10));
                inner.tick(0.01);
                if !armed && inner.unload_settle.as_ref().is_some_and(|u| u.held_s >= 0.70) {
                    armed = true;
                    wb_stop.store(true, Ordering::SeqCst);
                }
                if !inner.pending_normal_unload && !inner.torque_transition_pending() {
                    break;
                }
            }
            assert!(armed, "Feetech unload_settle must reach >= 0.70s");
            assert!(!wb_stop.load(Ordering::SeqCst), "Feetech servo 1 WouldBlock + Stop race must have fired");
            assert_eq!(disable_writes.load(Ordering::SeqCst), 0, "zero Feetech disable writes on servo 1 WouldBlock + Stop");
            assert!(inner.is_torqued && !inner.disable_pending, "Feetech torque must stay held");
            assert_eq!(inner.last_action.as_ref().and_then(|a| a.code.as_deref()), Some("STOPPED"));
            assert_ne!(inner.safety.fault_code(), Some(FaultCode::DriverWriteFailed));
        }
    }
}

// ============================================================================
// 11. M4: 9-DOF Profile (8-joint URDF chain + gripper) Inline Motion & >9 Rejection
// ============================================================================

struct TempUrdfFile(std::path::PathBuf);
impl Drop for TempUrdfFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn write_eight_joint_urdf() -> TempUrdfFile {
    let mut xml = String::from("<robot name=\"arm8\">\n  <link name=\"base_link\"/>\n");
    for i in 1..=8 {
        let parent = if i == 1 { "base_link".to_string() } else { format!("link{}", i - 1) };
        let child = format!("link{i}");
        xml.push_str(&format!(
            "  <link name=\"{child}\"><inertial><origin xyz=\"0.025 0 0\" rpy=\"0 0 0\"/><mass value=\"0.1\"/><inertia ixx=\"1e-4\" ixy=\"0\" ixz=\"0\" iyy=\"1e-4\" iyz=\"0\" izz=\"1e-4\"/></inertial></link>\n\
             \x20 <joint name=\"joint{i}\" type=\"revolute\">\n\
             \x20   <parent link=\"{parent}\"/>\n\
             \x20   <child link=\"{child}\"/>\n\
             \x20   <origin xyz=\"0.05 0 0\" rpy=\"0 0 0\"/>\n\
             \x20   <axis xyz=\"0 0 1\"/>\n\
             \x20   <limit lower=\"-3.14\" upper=\"3.14\" effort=\"10\" velocity=\"2.0\"/>\n\
             \x20 </joint>\n"
        ));
    }
    xml.push_str("</robot>\n");
    let pid = std::process::id();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let path = std::env::temp_dir().join(format!("armd_m4_8dof_{pid}_{nanos}.urdf"));
    std::fs::write(&path, xml).expect("write temp 8-joint URDF");
    TempUrdfFile(path)
}

fn nine_dof_urdf_plus_gripper_config(urdf_path: &std::path::Path) -> ArmConfig {
    let dm = ArmConfig::rebot_dm();
    let mut v = serde_json::to_value(&dm).unwrap();
    let o = v.as_object_mut().unwrap();
    o.insert("profile_id".into(), "urdf_8dof_plus_gripper".into());
    o.insert("kinematics".into(), "Urdf".into());
    o.insert("gravity_model".into(), "Urdf".into());
    o.insert("urdf".into(), urdf_path.to_str().unwrap().into());
    o.remove("urdf_sha256");
    o.remove("model_offsets_rad");
    o.insert(
        "chain".into(),
        json!({
            "base_link": "base_link",
            "tip_link": "link8",
            "joints": (1..=8).map(|i| json!({
                "urdf_joint": format!("joint{i}"),
                "offset_rad": 0.0
            })).collect::<Vec<_>>(),
        }),
    );
    o.remove("workspace");
    let mut cfg: ArmConfig = serde_json::from_value(v).unwrap();
    cfg.dof = 9;
    cfg.zero_reference = None;
    cfg.joint_names = (1..=8).map(|i| format!("j{i}")).chain(std::iter::once("gripper".into())).collect();
    cfg.limits = (0..9)
        .map(|i| JointLimit {
            name: if i < 8 { format!("j{}", i + 1) } else { "gripper".into() },
            min_position: -3.0,
            max_position: 3.0,
            max_velocity: if i < 8 { 2.0 } else { 3.0 },
            max_acceleration: 5.0,
            planning_min_position: None,
            planning_max_position: None,
        })
        .collect();
    cfg.home_positions = vec![0.0; 9];
    cfg.gripper_joint = Some(8);
    cfg.gripper_policy = None;
    cfg.grasp = None;
    cfg.gravity_comp = None;
    cfg.torque_guard = None;
    cfg.damiao_ranges = None;
    cfg.expected_timeout_counts = None;
    cfg.servo_max_velocity = None;
    cfg.planned_max_velocity = None;
    cfg.speed_cap = None;
    cfg.power_budget = None;
    cfg.joint_tracking = None;
    cfg.lease_timeout_ms = 60_000;
    cfg.resting_pose = Some(RestingPosePolicy {
        positions: Some(vec![0.0; 9]),
        position_tolerances: vec![0.08; 9],
        max_total_deviation: 0.72,
        max_velocity: 0.05,
        joint_max_velocities: vec![],
        support_torque_limits: vec![(0, 1.0)],
        support_load_limits: vec![],
        feedback_max_age_ms: 200,
    });
    cfg.load_arm_model(None).expect("load 8-joint URDF chain");
    cfg.validate().expect("9-DOF profile (8-joint URDF + gripper) must validate");
    cfg
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m4_nine_dof_urdf_chain_plus_gripper_motion_and_over_limit_rejection() {
    let urdf = write_eight_joint_urdf();
    let cfg = nine_dof_urdf_plus_gripper_config(&urdf.0);
    assert_eq!(cfg.arm_dof(), 8);
    assert_eq!(cfg.dof, 9);
    assert_eq!(cfg.gripper_index(), Some(8));

    // 11a. >9 DOF profile is refused at profile load with a clear error (no silent drop).
    let mut bad_cfg = ArmConfig::default();
    bad_cfg.dof = armd::model::MAX_MOTION_DOF + 1;
    bad_cfg.limits = (0..bad_cfg.dof)
        .map(|i| JointLimit::new(format!("j{}", i + 1), -3.0, 3.0, 2.0, 5.0))
        .collect();
    bad_cfg.home_positions = vec![0.0; bad_cfg.dof];
    let err = bad_cfg.validate().expect_err("DOF > MAX_MOTION_DOF must fail validation");
    assert!(
        err.contains("exceeds maximum supported"),
        "expected clear over-limit error, got: {err}"
    );

    // 11b. RT executor refuses 9-DOF explicitly (503 UNSUPPORTED_RT_CONFIG) instead of truncating.
    let (drv_rt, _) = MotionTestDriver::new(vec![0.0; 9], Duration::ZERO, Duration::ZERO, None);
    let sup_rt = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv_rt)));
    let rt_err = sup_rt
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .err()
        .expect("RT executor must reject 9-DOF profile explicitly");
    assert!(
        matches!(rt_err, ArmError::Rejected { status: 503, ref code, .. } if code == "UNSUPPORTED_RT_CONFIG"),
        "unexpected RT executor rejection: {rt_err:?}"
    );

    // 11c. Direct motion planning & install (jog, home, park) move ALL 9 joints
    //      (including joint 8 and gripper at index 8) without silent drop.
    let (drv, _) = MotionTestDriver::new(vec![0.0; 9], Duration::ZERO, Duration::ZERO, None);
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    let epoch = sup.get_observation().await.epoch_id;

    let target9 = vec![0.10, -0.10, 0.15, -0.15, 0.20, -0.20, 0.25, -0.35, 0.45];
    {
        let mut inner = sup.inner().write().await;
        let snap = MotionPlanSnapshot::from_supervisor(&inner);
        let plan = req::prepare_motion(&snap, &MotionRequest::jog(target9.clone(), Some(0.2), Some(0.5))).unwrap();
        let stamp = inner.current_admission_stamp();
        req::install_jog(&mut inner, stamp, &plan.slot, plan.heap_traj, Some(epoch), false).unwrap();
        let (caps, cap_dof) = inner
            .active_trajectory
            .as_ref()
            .and_then(|t| t.motion_vel_caps)
            .expect("9-DOF inline motion_vel_caps populated");
        assert_eq!(cap_dof, 9);
        assert!((caps[7] - 1.0).abs() < 1e-5, "arm joint 8 cap scaled by 0.5: {}", caps[7]);
        assert!((caps[8] - 3.0).abs() < 1e-5, "gripper cap unscaled: {}", caps[8]);
    }
    for _ in 0..200 {
        let mut inner = sup.inner().write().await;
        inner.tick(0.01);
        if inner.active_trajectory.is_none() {
            break;
        }
    }
    assert!(sup.inner().read().await.active_trajectory.is_none(), "9-DOF jog trajectory must finish");
    let obs_after_jog = sup.get_observation().await;
    assert_eq!(obs_after_jog.commanded_positions.len(), 9);
    for (i, (&got, &want)) in obs_after_jog.commanded_positions.iter().zip(&target9).enumerate() {
        assert!((got - want).abs() < 1e-3, "joint {i} did not reach target {want}: got {got}");
    }

    // Home returns all 9 joints (including j8 and gripper) back to 0.0.
    let stamp = sup.capture_admission_stamp();
    sup.home(stamp, Some(0.2), Some(epoch)).await.expect("9-DOF home");
    for _ in 0..200 {
        let mut inner = sup.inner().write().await;
        inner.tick(0.01);
        if inner.active_trajectory.is_none() {
            break;
        }
    }
    assert!(sup.inner().read().await.active_trajectory.is_none(), "9-DOF home trajectory must finish");
    let obs_after_home = sup.get_observation().await;
    for (i, &got) in obs_after_home.commanded_positions.iter().enumerate() {
        assert!(got.abs() < 1e-3, "joint {i} did not home to 0.0: got {got}");
    }

    // Direct ArmSupervisor::jog on 9-DOF profile.
    let direct_target = vec![0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.22, -0.33];
    let stamp = sup.capture_admission_stamp();
    sup.jog(stamp, direct_target.clone(), Some(0.15), Some(epoch)).await.expect("direct 9-DOF jog");
    for _ in 0..200 {
        let mut inner = sup.inner().write().await;
        inner.tick(0.01);
        if inner.active_trajectory.is_none() {
            break;
        }
    }
    assert!(sup.inner().read().await.active_trajectory.is_none(), "9-DOF direct jog must finish");
    let obs_direct = sup.get_observation().await;
    assert!((obs_direct.commanded_positions[7] - 0.22).abs() < 1e-3);
    assert!((obs_direct.commanded_positions[8] - (-0.33)).abs() < 1e-3);

    // Unload (park) moves all 9 joints back to resting pose, settles all 9 in UnloadSettleSample,
    // and disables torque cleanly to SafetyState::Idle.
    {
        let mut inner = sup.inner().write().await;
        let snap = MotionPlanSnapshot::from_supervisor(&inner);
        let plan = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
        let stamp = inner.current_admission_stamp();
        req::install_park(&mut inner, stamp, &plan.slot, plan.heap_traj, Some(epoch), false).unwrap();
    }
    let mut saw_9dof_settle = false;
    for _ in 0..300 {
        let mut inner = sup.inner().write().await;
        inner.tick(0.01);
        if let Some(sample) = inner.unload_settle.as_ref().and_then(|u| u.samples.back()) {
            assert_eq!(sample.dof, 9, "UnloadSettleSample must track all 9 joints");
            assert!(sample.positions[8].is_finite(), "gripper settle sample must be finite");
            saw_9dof_settle = true;
        }
        if !inner.pending_normal_unload && !inner.is_torqued {
            break;
        }
    }
    assert!(saw_9dof_settle, "park settle must record 9-DOF UnloadSettleSample");
    let final_obs = sup.get_observation().await;
    assert_eq!(final_obs.safety_state, SafetyState::Idle);
    assert!(!final_obs.is_torqued);
    for (i, &got) in final_obs.commanded_positions.iter().enumerate() {
        assert!(got.abs() < 1e-3, "joint {i} did not reach resting pose 0.0: got {got}");
    }
}
