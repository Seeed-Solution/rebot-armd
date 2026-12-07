use super::*;
use armd::driver::rt_contract::ReleaseSchedule;
use armd::model::ArmConfig;
use armd::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldControl, SafeHoldReason};
use armd::rt_core::urgent::EstopState;

#[test]
fn scheduled_feetech_safe_hold_ticks_allocate_nothing_and_advance_feedback_and_holds() {
    let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    let mut servo_cfg = cfg.feetech.clone().unwrap();
    servo_cfg.calibrated = true;
    let rest: Vec<_> = cfg
        .resting_positions()
        .iter()
        .zip(&servo_cfg.joints)
        .map(|(&q, calib)| calib.steps_to_rad(i32::from(calib.rad_to_steps(q))))
        .collect();
    cfg.home_positions.clone_from(&rest);
    cfg.resting_pose.as_mut().unwrap().positions = Some(rest.clone());

    let bus = Bus::new(true);
    {
        let mut wire = bus.wire.lock().unwrap();
        for (axis, (regs, &pos)) in wire.regs.iter_mut().zip(&rest).enumerate() {
            let calib = &servo_cfg.joints[axis];
            let raw = calib.rad_to_steps(pos);
            regs[usize::from(REG_PRESENT_POSITION)..][..2].copy_from_slice(&raw.to_le_bytes());
            regs[usize::from(REG_GOAL_POSITION)..][..2].copy_from_slice(&raw.to_le_bytes());
            regs[usize::from(REG_MODEL_L)..][..2]
                .copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
            regs[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2].copy_from_slice(&4095u16.to_le_bytes());
            let current = calib
                .protection_current_raw
                .unwrap_or(servo_cfg.protection_current_raw);
            regs[usize::from(REG_PROTECTION_CURRENT_L)..][..2]
                .copy_from_slice(&current.to_le_bytes());
            regs[usize::from(REG_OVERLOAD_TORQUE)] = calib.overload_torque_raw.unwrap_or(40);
            regs[usize::from(REG_PRESENT_TEMPERATURE)] = 30;
        }
    }

    let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect())
        .with_config(servo_cfg)
        .with_gripper_index(cfg.gripper_index())
        .with_feetech_qualification();
    let estop = Arc::new(EstopState::new());
    let applied = Arc::new(AtomicU64::new(0));
    driver.set_estop_state(estop.clone());
    driver.set_estop_gate(EstopGate::new(Arc::default(), applied.clone()));
    driver.set_rest_envelope(armd::driver::RestPoseEnvelope::from_config(&cfg));

    let mut probes = [armd::driver::rt_contract::AxisProbe::Unknown; AXES];
    let probe_report = driver
        .rt_ext_mut()
        .unwrap()
        .startup_probe(bus.clock.now() + Duration::from_millis(250), &mut probes);
    assert!(probe_report.complete, "startup_probe failed: {probe_report:?}");
    bus.clock.inner.advance(Duration::from_millis(160));

    // Enable driver via scheduled releases (staging ReleaseSchedule on every release).
    let mut seq = 1u64;
    let mut enabled = false;
    for idx in 0..80u64 {
        let now = bus.clock.now();
        let cutoff = now + Duration::from_millis(18);
        let io = ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 3,
        };
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver.rt_ext_mut().unwrap().set_release_schedule(Some(ReleaseSchedule {
            index: idx,
            scheduled_at: now,
            cutoff,
        }));
        if idx == 1 {
            assert!(matches!(
                driver.begin_torque_budgeted(true, 64).unwrap(),
                TorqueProgress::Pending { .. }
            ));
        }
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        if idx >= 1 {
            if let TorqueProgress::Done(outcome) = driver.poll_torque_budgeted(cutoff, 64).unwrap() {
                assert_eq!(outcome, TorqueOutcome::Confirmed);
                enabled = true;
            }
        }
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock.inner.advance(RELEASE_PERIOD);
        seq += 1;
        if enabled {
            break;
        }
    }
    assert!(enabled, "qualified scheduled enable did not finish");

    // Enter SAFE-HOLD directly and step 12 ticks under no_alloc.
    let mut bufs = SafeHoldBuffers::from_config(&cfg, RELEASE_PERIOD);
    bufs.attach_stop_mirrors(estop, applied, None);
    for (axis, &pos) in rest.iter().enumerate() {
        bufs.last_fresh_positions[axis] = Some(pos);
    }
    let ctrl = SafeHoldControl::new();
    ctrl.mark_active(SafeHoldReason::TeardownWhileEnergized);
    bufs.prepare_driver_on_entry(&mut driver);

    let seqs_before = driver.feedback_seqs();
    let goals_before = bus.wire.lock().unwrap().goals;
    for tick in 0..12 {
        if tick > 0 {
            bus.clock.inner.advance(RELEASE_PERIOD);
        }
        let now = bus.clock.now();
        let deadline = now + RELEASE_PERIOD;
        no_alloc(|| {
            bufs.step_driver(&mut driver, &ctrl, deadline, &mut || bus.clock.now());
        });
        if tick >= 3 {
            assert_eq!(
                driver.rest_pose_gate_status(),
                RestPoseGateStatus::Confirmed,
                "tick={tick} must keep K=3 rest gate Confirmed across odd and even hold ticks"
            );
        }
    }

    let seqs_after = driver.feedback_seqs();
    for axis in 0..AXES {
        assert!(
            seqs_after[axis] > seqs_before[axis],
            "axis {axis} feedback_seq did not advance under SAFE-HOLD"
        );
    }
    assert!(ctrl.hold_tx_count() >= 4, "hold_tx_count={}", ctrl.hold_tx_count());
    assert!(bus.wire.lock().unwrap().goals > goals_before);
    assert_eq!(driver.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
}
