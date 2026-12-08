
// -------------------------------------------------------------------------
// 26. place::plan with orientation: None preserves start pitch/roll while updating yaw
// -------------------------------------------------------------------------
#[test]
fn test_place_plan_orientation_none_preserves_start_pitch_roll_and_updates_yaw() {
    let config = load_so101_config();
    let mut input = plan_input_at_home(&config);

    // Initial non-vertical orientation with non-zero roll, pitch, yaw
    let start_roll = 0.05;
    let start_pitch = 0.85; // ~48.7 degrees down
    let start_yaw = 0.10;
    let r_start = kinematics::rpy_to_r(start_roll, start_pitch, start_yaw);
    let (start_goal, yaw_free_start) = motion::resolve_goal_ex(&input, &GoalSpec::AbsoluteEx {
        p: [0.20, 0.05, 0.18],
        r: Some(r_start),
        auto_yaw: true,
    });
    let start_path = motion::plan_cartesian_ex(&input, start_goal, Speed { linear: 0.05, angular: 1.0 }, yaw_free_start).unwrap();
    input.q0 = std::array::from_fn(|i| f64::from(start_path.last()[i]));

    let fk_before = input.arm.fk(&input.q0);
    let [roll_before, pitch_before, _] = kinematics::r_to_rpy(&fk_before.r);
    assert!((roll_before - start_roll).abs() < 1e-2);
    assert!((pitch_before - start_pitch).abs() < 1e-2);

    // Place to target at [0.20, -0.06, 0.12] with orientation: None
    let target = [0.20, -0.06, 0.12];
    let req = PlaceRequest {
        target,
        approach_m: 0.05,
        pose: None,
        orientation: None,
        auto_yaw: None,
        yaw_outward: false,
        speed_scale: 0.5,
        release: true,
        retreat: true,
        tag: None,
        approach: armd::backlash::Request::Profile,
    };
    let pending = PendingPlace {
        input,
        request: req,
        open_rad: config.gripper_policy.as_ref().unwrap().open_rad,
        held_spill_safe: false,
        spill_max_tilt_deg: 8.0,
        table_clearance: None,
        suction: None,
    };

    let planned = place::plan(pending).expect("place::plan with orientation: None should succeed");
    let [r_plan_roll, r_plan_pitch, r_plan_yaw] = kinematics::r_to_rpy(&planned.r_place);

    // Pitch and roll MUST be preserved from start pose (no forced 45° tilt override!)
    assert!((r_plan_roll - roll_before).abs() < 1e-2, "Roll must be preserved: got {}, expected {}", r_plan_roll, roll_before);
    assert!((r_plan_pitch - pitch_before).abs() < 1e-2, "Pitch must be preserved: got {}, expected {}", r_plan_pitch, pitch_before);

    // Yaw MUST be updated towards target azimuth
    let expected_target_yaw = (-0.06_f64).atan2(0.20);
    assert!((r_plan_yaw - expected_target_yaw).abs() < 0.15, "Yaw must update towards target: got {}, expected ~{}", r_plan_yaw, expected_target_yaw);
}

#[tokio::test]
async fn test_so101_persistent_gripper_hw_overload_reverse_escape_and_re_squeeze() {
    let config = load_so101_config();
    let supervisor = Arc::new(ArmSupervisor::new(config));
    {
        let mut inner = supervisor.inner().write().await;
        inner.lease_enabled = false;
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.measured_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        inner.commanded_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        inner.target_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
        // Inject motor error 0x20 on gripper (joint 5)
        inner.motor_errors = vec![
            None,
            None,
            None,
            None,
            None,
            Some(armd::model::MotorError {
                code: 0x20,
                name: "Overload".into(),
            }),
        ];
        inner.last_can_feedback_instant = Some(std::time::Instant::now());
    }

    // Tick: HW overload rises, gripper latches stall
    supervisor.tick(0.01).await;
    assert!(supervisor.is_gripper_stalled().await, "SO-ARM101 gripper must latch stall on 0x20");

    // Reverse servo command (opening jaw towards open_rad=1.5)
    let rev_targets = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.8];
    let servo_res = supervisor.servo(supervisor.capture_admission_stamp(), rev_targets, 1).await;
    assert!(servo_res.is_ok(), "Reverse servo command must be accepted");
    assert!(!supervisor.is_gripper_stalled().await, "Reverse servo command un-stalls gripper");

    // Ticks while 0x20 persists: escaping known stall must not re-latch
    for _ in 0..5 {
        {
            let mut inner = supervisor.inner().write().await;
            inner.last_can_feedback_instant = Some(std::time::Instant::now());
        }
        supervisor.tick(0.01).await;
        assert!(!supervisor.is_gripper_stalled().await, "Must not re-latch while escaping known stall");
    }

    // Squeeze command towards closed_rad=0.0
    let squeeze_targets = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.2];
    let sq_res = supervisor.servo(supervisor.capture_admission_stamp(), squeeze_targets, 1).await;
    assert!(sq_res.is_ok(), "Squeeze command accepted");

    // Tick: since 0x20 still asserted and pushing into stall, it must re-latch!
    {
        let mut inner = supervisor.inner().write().await;
        inner.last_can_feedback_instant = Some(std::time::Instant::now());
    }
    supervisor.tick(0.01).await;
    assert!(supervisor.is_gripper_stalled().await, "Must re-latch when pushing into stall with 0x20");
}

#[tokio::test]
async fn test_so101_feetech_driver_backed_arm_joint_0x20_overload_triggers_estop() {
    let config = load_so101_config();

    // Custom MockTransport wrapper for FeetechArmDriver
    struct SharedTransport(Arc<Mutex<MockTransport>>);
    impl Transport for SharedTransport {
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            Transport::clock(&*self.0.lock().unwrap())
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().read(buf)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().write(buf)
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.0.lock().unwrap().flush()
        }
        fn clear_input_buffer(&mut self) {
            self.0.lock().unwrap().clear_input_buffer();
        }
    }

    let mock = Arc::new(Mutex::new(MockTransport::new()));
    let servo_ids = vec![1, 2, 3, 4, 5, 6];
    let driver = FeetechArmDriver::new(SharedTransport(mock.clone()), servo_ids)
        .with_gripper_index(Some(5))
        .with_calibrated(true);

    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));
    supervisor.inner().write().await.lease_enabled = false;

    let build_resp = |id: u8, err: u8| -> Vec<u8> {
        let pos = 2048u16.to_le_bytes();
        let spd = 0u16.to_le_bytes();
        let load = 0u16.to_le_bytes();
        let params = [pos[0], pos[1], spd[0], spd[1], load[0], load[1], 70, 35];
        let cs = calculate_checksum(id, (params.len() + 2) as u8, err, &params);
        let mut pkt = vec![0xFF, 0xFF, id, (params.len() + 2) as u8, err];
        pkt.extend_from_slice(&params);
        pkt.push(cs);
        pkt
    };

    let sync_read_chunk0 = feetech::build_sync_read(&[1, 2, 3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    let sync_read_chunk1 = feetech::build_sync_read(&[4, 5, 6], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    let sync_read_en = feetech::build_sync_read(&[1, 2, 3, 4, 5, 6], feetech::REG_TORQUE_ENABLE, 1).unwrap();

    let mut rx_c0_normal = Vec::new();
    for id in 1..=3 {
        rx_c0_normal.extend_from_slice(&build_resp(id, 0x00));
    }
    let mut rx_c1_normal = Vec::new();
    for id in 4..=6 {
        rx_c1_normal.extend_from_slice(&build_resp(id, 0x00));
    }
    let mut rx_tq = Vec::new();
    for id in 1..=6 {
        let cs = calculate_checksum(id, 3, 0x00, &[1]);
        rx_tq.extend_from_slice(&[0xFF, 0xFF, id, 3, 0x00, 1, cs]);
    }

    {
        let mut m = mock.lock().unwrap();
        m.stage_reply(&sync_read_chunk0, &rx_c0_normal);
        m.stage_reply(&sync_read_chunk1, &rx_c1_normal);
        m.stage_reply(&sync_read_en, &rx_tq);
        for id in 1..=6 {
            let req_en = feetech::build_read(id, feetech::REG_TORQUE_ENABLE, 1);
            let cs = calculate_checksum(id, 3, 0x00, &[1]);
            let resp_en = vec![0xFF, 0xFF, id, 3, 0x00, 1, cs];
            m.stage_reply(&req_en, &resp_en);
        }
    }

    supervisor.enable_torque(supervisor.capture_admission_stamp()).await.unwrap();
    assert!(supervisor.inner().read().await.is_torqued);

    supervisor.tick(0.02).await;
    let obs = supervisor.get_observation().await;
    assert_eq!(obs.safety_state, SafetyState::Armed);

    // Stale period: ticks pass without new packets
    mock.lock().unwrap().clear_write_responses();
    mock.lock().unwrap().advance_clock(Duration::from_millis(5));
    supervisor.tick(0.02).await;
    let obs_stale = supervisor.get_observation().await;
    assert_eq!(obs_stale.safety_state, SafetyState::Armed);
    assert!(obs_stale.fault.is_none());
    assert_eq!(obs.feedback_age_ms.len(), 6);
    assert_eq!(obs_stale.feedback_age_ms.len(), 6);
    assert!(obs_stale.feedback_age_ms.iter().enumerate().all(|(i, age)| {
        age.zip(obs.feedback_age_ms[i])
            .is_some_and(|(after, before)| after >= before + 5)
    }));

    // Rising edge: Arm joint 1 (servo ID 1) reports 0x20 Overload
    let mut rx_c0_overload = Vec::new();
    rx_c0_overload.extend_from_slice(&build_resp(1, 0x20));
    for id in 2..=3 {
        rx_c0_overload.extend_from_slice(&build_resp(id, 0x00));
    }

    {
        let mut m = mock.lock().unwrap();
        m.clear_write_responses();
        // Wait LINE_IDLE_QUIET (20 ms) after the stale-period SYNC_READ timeout poisoned the line.
        m.advance_clock(Duration::from_millis(20));
        m.stage_reply(&sync_read_chunk0, &rx_c0_overload);
        m.stage_reply(&sync_read_chunk1, &rx_c1_normal);
        m.stage_reply(&sync_read_en, &rx_tq);
    }

    // Tick: Arm joint 0x20 triggers HardwareFault
    let obs_fault = supervisor.tick(0.02).await;
    assert!(obs_fault.fault.is_some(), "Arm joint 0x20 rising edge must fault supervisor");
    let fault = obs_fault.fault.unwrap();
    assert_eq!(fault.code, FaultCode::HardwareFault);
    assert!(fault.message.contains("0x20: Overload"));
}
