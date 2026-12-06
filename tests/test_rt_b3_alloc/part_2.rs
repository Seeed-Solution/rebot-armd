
// ============================================================================
// B3 round 3: one latch, one clear_check, one recoverability rule, inline allocs
// ============================================================================

#[test]
fn clear_check_table_over_every_fault_kind_and_unknown_bit_fail_closed() {
    let base_met = ClearContext::all_conditions_met();
    let driver_met = ClearContext { has_driver: true, ..base_met };

    // 1. Exhaustive table covering EVERY FaultKind variant: condition unmet -> refused; met -> cleared.
    let table: Vec<(
        FaultKind,
        FaultDetail,
        ClearContext,
        ClearRefusal,
        ClearContext,
    )> = vec![
        // ThermalTrip: above threshold
        (
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 86.0, limit: 75.0 },
            ClearContext { thermal_below_threshold: false, ..driver_met },
            ClearRefusal::TemperatureConfirmationRequired,
            driver_met,
        ),
        // ThermalTrip: below threshold, but cooldown dwell time not elapsed
        (
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 86.0, limit: 75.0 },
            ClearContext {
                thermal_below_threshold: true,
                thermal_cooldown_elapsed_ms: 400,
                thermal_cooldown_required_ms: 1000,
                ..driver_met
            },
            ClearRefusal::ThermalCooldownNotElapsed { elapsed_ms: 400, required_ms: 1000 },
            ClearContext {
                thermal_below_threshold: true,
                thermal_cooldown_elapsed_ms: 1000,
                thermal_cooldown_required_ms: 1000,
                ..driver_met
            },
        ),
        // BusLoss: stale/missing feedback
        (
            FaultKind::BusLoss,
            FaultDetail::BusLoss,
            ClearContext { feedback_fresh: false, ..driver_met },
            ClearRefusal::FreshFeedbackRequired,
            driver_met,
        ),
        // CanTxStalled: pending frames in TX queue -> refused; drained + fresh feedback -> cleared
        (
            FaultKind::CanTxStalled,
            FaultDetail::CanTxStalled(Some(armd::safety::TxStallDetail {
                queued: 4,
                dropped: 0,
                age_ms: 60,
                limit_ms: 45,
                consecutive_ticks: 3,
                is_hold: false,
            })),
            ClearContext { tx_queue_drained: false, ..driver_met },
            ClearRefusal::TxQueueNotDrained,
            driver_met,
        ),
        // CanTxStalled: drained queue but stale/missing feedback -> refused; both met -> cleared
        (
            FaultKind::CanTxStalled,
            FaultDetail::CanTxStalled(None),
            ClearContext { feedback_fresh: false, tx_queue_drained: true, ..driver_met },
            ClearRefusal::FreshFeedbackRequired,
            driver_met,
        ),
        // CanTxStalled: drained queue + fresh feedback, no TX probe yet -> TxProbeRequired
        (
            FaultKind::CanTxStalled,
            FaultDetail::CanTxStalled(None),
            ClearContext { tx_probe_confirmed: false, tx_probe_sent: false, ..driver_met },
            ClearRefusal::TxProbeRequired,
            driver_met,
        ),
        // CanTxStalled: TX probe sent, awaiting post-probe feedback -> TxProbeFeedbackRequired
        (
            FaultKind::CanTxStalled,
            FaultDetail::CanTxStalled(None),
            ClearContext { tx_probe_confirmed: false, tx_probe_sent: true, ..driver_met },
            ClearRefusal::TxProbeFeedbackRequired,
            driver_met,
        ),
        // WatchdogTimeout: active lease with stale heartbeat -> refused; fresh heartbeat -> cleared
        (
            FaultKind::WatchdogTimeout,
            FaultDetail::WatchdogTimeout,
            ClearContext { has_active_lease: true, lease_heartbeat_fresh: false, ..base_met },
            ClearRefusal::WatchdogHeartbeatRequired,
            ClearContext { has_active_lease: true, lease_heartbeat_fresh: true, ..base_met },
        ),
        // WatchdogTimeout: no active lease -> cleared
        (
            FaultKind::WatchdogTimeout,
            FaultDetail::WatchdogTimeout,
            ClearContext { has_active_lease: true, lease_heartbeat_fresh: false, ..base_met },
            ClearRefusal::WatchdogHeartbeatRequired,
            ClearContext { has_active_lease: false, lease_heartbeat_fresh: false, ..base_met },
        ),
        // JointLimit: measured joints outside limits (plus margin) -> refused; back within limits -> cleared
        (
            FaultKind::JointLimit,
            FaultDetail::JointLimitExceeded {
                joint_idx: 1,
                joint_name: BoundedText::new("joint_2"),
                value: 3.5,
                min: -2.0,
                max: 2.0,
            },
            ClearContext {
                joint_limit_violation: Some(armd::safety::JointLimitClearViolation::OutOfBounds {
                    joint_idx: 1,
                    joint_name: BoundedText::new("joint_2"),
                    value: 3.5,
                    min: -2.0,
                    max: 2.0,
                    margin: armd::supervisor::JOINT_LIMIT_CLEAR_MARGIN_RAD,
                }),
                ..base_met
            },
            ClearRefusal::JointLimitsNotSatisfied(armd::safety::JointLimitClearViolation::OutOfBounds {
                joint_idx: 1,
                joint_name: BoundedText::new("joint_2"),
                value: 3.5,
                min: -2.0,
                max: 2.0,
                margin: armd::supervisor::JOINT_LIMIT_CLEAR_MARGIN_RAD,
            }),
            ClearContext { joint_limit_violation: None, ..base_met },
        ),
        // CollisionLatched: keeps existing rule (enable state unknown / hw fault / stale feedback)
        (
            FaultKind::CollisionLatched,
            FaultDetail::formatted(FaultCode::Collision, |b| b.push_str("COLLISION: escalated")),
            ClearContext { enable_state_known: false, ..driver_met },
            ClearRefusal::EnableStateUnknown,
            driver_met,
        ),
        // ESTOP: keeps existing rule (fresh feedback / enable state known)
        (
            FaultKind::Estop,
            FaultDetail::Estop,
            ClearContext { feedback_fresh: false, ..driver_met },
            ClearRefusal::FreshFeedbackRequired,
            driver_met,
        ),
        // J7FeedbackStale: requires provably fresh J7 pos-force feedback (<= 100 ms)
        (
            FaultKind::J7FeedbackStale,
            FaultDetail::J7FeedbackStale(None),
            ClearContext { j7_feedback_fresh: false, ..driver_met },
            ClearRefusal::J7FeedbackStale,
            driver_met,
        ),
        // Other: keeps existing rule (active hardware error)
        (
            FaultKind::Other,
            FaultDetail::Static(StaticFault::InvalidTelemetry),
            ClearContext {
                hardware_error: Some(ClearFaultDriverError::JointTimeout(1)),
                ..driver_met
            },
            ClearRefusal::DriverError(ClearFaultDriverError::JointTimeout(1)),
            driver_met,
        ),
    ];

    // Confirm EVERY FaultKind::ALL variant appears in the table.
    for kind in FaultKind::ALL {
        assert!(
            table.iter().any(|(k, ..)| *k == kind),
            "clear_check table missing FaultKind::{kind:?}"
        );
    }

    for (kind, detail, unmet, expected_refusal, met) in table {
        let mut sm = SafetyManager::new();
        sm.latch(kind, detail);
        assert!(sm.has_latched_fault_kind(kind));
        assert_eq!(sm.clear_check(&unmet), Err(expected_refusal), "kind={kind:?} unmet must refuse");
        assert_eq!(
            sm.clear_with_check(&unmet),
            Err(expected_refusal),
            "kind={kind:?} clear_with_check unmet must not reset record"
        );
        assert!(sm.has_latched_fault_kind(kind), "kind={kind:?} must remain latched after refusal");
        assert_eq!(sm.clear_check(&met), Ok(()), "kind={kind:?} met must pass clear_check");
        assert_eq!(sm.clear_with_check(&met), Ok(SafetyState::Idle), "kind={kind:?} met must clear");
        assert_eq!(sm.latched_fault_kinds(), 0, "kind={kind:?} record must be fully reset");
    }

    // 2. Fail closed on any unknown kind bit without an explicit rule.
    let mut sm_unknown = SafetyManager::new();
    sm_unknown.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
    sm_unknown.record_unknown_kind_bit_for_test(1u16 << FaultKind::COUNT);
    assert!(!sm_unknown.recoverable(), "unknown kind bit must be non-recoverable (fail closed)");
    assert_eq!(sm_unknown.clear_check(&base_met), Err(ClearRefusal::UnknownFaultKind));
    assert_eq!(sm_unknown.clear_with_check(&base_met), Err(ClearRefusal::UnknownFaultKind));

    // 3. Supervisor end-to-end checks for JointLimit, WatchdogTimeout heartbeat, and ThermalTrip cooldown dwell.
    let mut cfg = ArmConfig::rebot_dm();
    cfg.max_temperature = 75.0;
    cfg.lease_timeout_ms = 30;
    let mut inner = SupervisorInner::new(cfg.clone());
    inner.thermal_cooldown_duration = Duration::from_millis(40);
    inner.temperatures = vec![30.0; cfg.dof];
    // JointLimit: out of bounds -> refused naming joint/position/limits; back within limits + margin -> cleared.
    let j0_lim = inner.config.limits[0].clone();
    let over_q = j0_lim.max_position + 0.2;
    inner.measured_positions[0] = over_q;
    inner.safety.latch(
        FaultKind::JointLimit,
        FaultDetail::formatted(FaultCode::JointLimit, |b| b.push_str("joint 1 out of bounds")),
    );
    let jl_err = inner.clear_fault().unwrap_err().to_string();
    assert!(
        jl_err.contains(&j0_lim.name)
            && jl_err.contains(&format!("{over_q:.4}"))
            && jl_err.contains(&format!("{:.4}", j0_lim.min_position))
            && jl_err.contains(&format!("{:.4}", j0_lim.max_position))
            && jl_err.contains("within limits"),
        "JointLimit refusal must name joint, position, and limits: {jl_err}"
    );
    assert_eq!(
        inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)),
        Err(ClearFaultError::Rejected(ClearRefusal::JointLimitsNotSatisfied(
            armd::safety::JointLimitClearViolation::OutOfBounds {
                joint_idx: 0,
                joint_name: BoundedText::new(&j0_lim.name),
                value: over_q,
                min: j0_lim.min_position,
                max: j0_lim.max_position,
                margin: armd::supervisor::JOINT_LIMIT_CLEAR_MARGIN_RAD,
            }
        )))
    );
    // Just inside outward margin (0.005 < JOINT_LIMIT_CLEAR_MARGIN_RAD = 0.01) -> clears.
    inner.measured_positions[0] = j0_lim.max_position + 0.005;
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);

    // WatchdogTimeout: active (non-expired) lease with stale heartbeat -> refused; fresh heartbeat or expired lease -> cleared.
    let _gen = inner.acquire_lease("client-w").unwrap();
    inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
    inner.last_heartbeat = Instant::now() - Duration::from_millis(45);
    assert!(inner.is_lease_active(), "lease must still be active when testing stale heartbeat");
    assert_eq!(
        inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)),
        Err(ClearFaultError::Rejected(ClearRefusal::WatchdogHeartbeatRequired))
    );
    assert!(inner.clear_fault().unwrap_err().to_string().contains("Fresh heartbeat"));
    // Once the lease expires (acquired_at >= lease_timeout), it counts as NO lease -> clears!
    std::thread::sleep(Duration::from_millis(45));
    assert!(!inner.is_lease_active());
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);

    // ThermalTrip with non-zero cooldown dwell: hot -> refused, cool < 40 ms -> refused, cool >= 40 ms -> cleared.
    inner.temperatures[0] = 85.0;
    inner.apply_stop_policy(StopPolicy::ThermalTrip);
    assert!(inner.clear_fault().is_err());
    inner.temperatures[0] = 50.0;
    assert_eq!(
        inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)),
        Err(ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed {
            elapsed_ms: 0,
            required_ms: 40,
        }))
    );
    std::thread::sleep(Duration::from_millis(50));
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
}

#[test]
fn paired_fault_kinds_refuse_clear_until_both_conditions_hold_and_report_most_severe() {
    let driver_met = ClearContext { has_driver: true, ..ClearContext::all_conditions_met() };

    // Pair 1: ThermalTrip + BusLoss (both latch orders, unit clear_check + live detector without skip!)
    for thermal_first in [true, false] {
        let mut sm = SafetyManager::new();
        if thermal_first {
            sm.latch(FaultKind::ThermalTrip, FaultDetail::ThermalTrip { joint_idx: 0, temperature: 88.0, limit: 75.0 });
            sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
        } else {
            sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
            sm.latch(FaultKind::ThermalTrip, FaultDetail::ThermalTrip { joint_idx: 0, temperature: 88.0, limit: 75.0 });
        }
        assert_eq!(sm.fault_code(), Some(FaultCode::ThermalTrip), "ThermalTrip outranks BusLoss");
        assert!(!sm.recoverable());
        // Only bus fresh (still hot) -> refused
        assert_eq!(
            sm.clear_check(&ClearContext { thermal_below_threshold: false, ..driver_met }),
            Err(ClearRefusal::TemperatureConfirmationRequired)
        );
        // Only cooled (bus stale) -> refused
        assert_eq!(
            sm.clear_check(&ClearContext { feedback_fresh: false, ..driver_met }),
            Err(ClearRefusal::FreshFeedbackRequired)
        );
        // Both hold -> cleared
        assert_eq!(sm.clear_with_check(&driver_met), Ok(SafetyState::Idle));
    }

    // Real supervisor detector check: BusLoss detector does NOT skip when ThermalTrip is already active!
    let mut cfg = ArmConfig::rebot_dm();
    cfg.max_temperature = 75.0;
    let temp = Arc::new(Mutex::new(85.0f32));
    let bus_age = Arc::new(Mutex::new(Some(Duration::from_millis(10))));
    struct AgeTempDriver {
        dof: usize,
        temp: Arc<Mutex<f32>>,
        age: Arc<Mutex<Option<Duration>>>,
    }
    impl ArmDriver for AgeTempDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true, torque_feedback: false, temperature_feedback: true,
                torque_feedforward: false, enable_feedback: true, load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Enabled }
        fn is_feedback_valid(&self) -> bool { self.age.lock().unwrap().is_some_and(|a| a <= Duration::from_millis(250)) }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![*self.age.lock().unwrap(); self.dof] }
        fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
            self.dof == dof && self.age.lock().unwrap().is_some_and(|a| a <= max_age)
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let t = *self.temp.lock().unwrap();
            Ok((0..self.dof).map(|_| JointState { temperature: t, ..JointState::default() }).collect())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            if !enable {
                return Err(ArmDriverError::HardwareFault("bus busy".into()));
            }
            Ok(())
        }
    }
    let mut sup_inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(AgeTempDriver {
        dof: cfg.dof,
        temp: Arc::clone(&temp),
        age: Arc::clone(&bus_age),
    }));
    sup_inner.lease_enabled = false;
    sup_inner.is_torqued = true;
    sup_inner.feedback_numeric_valid = true;
    let _ = sup_inner.safety.set_torque(true).unwrap();
    sup_inner.tick(0.02); // latches ThermalTrip
    assert!(sup_inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    // Now bus drops while ThermalTrip is already active -> BusLoss detector MUST still latch BusLoss!
    *bus_age.lock().unwrap() = Some(Duration::from_millis(700));
    sup_inner.tick(0.02);
    assert!(sup_inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    assert!(sup_inner.safety.has_latched_fault_kind(FaultKind::BusLoss), "bus-loss detector must not skip when ThermalTrip is active");
    assert_eq!(sup_inner.safety.fault_code(), Some(FaultCode::ThermalTrip));
    // Clear disable_pending for clear_fault test (driver stayed enabled in mock)
    sup_inner.disable_pending = false;
    // Cool temperature while bus still stale -> refused!
    *temp.lock().unwrap() = 50.0;
    assert!(sup_inner.clear_fault().is_err(), "ThermalTrip+BusLoss must stay refused while bus stale");
    // Restore bus while hot -> refused!
    *bus_age.lock().unwrap() = Some(Duration::from_millis(10));
    *temp.lock().unwrap() = 85.0;
    assert!(sup_inner.clear_fault().is_err(), "ThermalTrip+BusLoss must stay refused while hot");
    // Both cooled and fresh -> clears!
    *temp.lock().unwrap() = 50.0;
    assert_eq!(sup_inner.clear_fault().unwrap(), SafetyState::Idle);

    // Pair 2: ThermalTrip + WatchdogTimeout (both latch orders)
    for thermal_first in [true, false] {
        let mut sm = SafetyManager::new();
        if thermal_first {
            sm.latch(FaultKind::ThermalTrip, FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 });
            sm.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
        } else {
            sm.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
            sm.latch(FaultKind::ThermalTrip, FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 });
        }
        assert_eq!(sm.fault_code(), Some(FaultCode::ThermalTrip));
        assert!(!sm.recoverable());
        // Cooled, but active lease heartbeat stale -> refused
        assert_eq!(
            sm.clear_check(&ClearContext { has_active_lease: true, lease_heartbeat_fresh: false, ..driver_met }),
            Err(ClearRefusal::WatchdogHeartbeatRequired)
        );
        // Fresh heartbeat, but still hot -> refused
        assert_eq!(
            sm.clear_check(&ClearContext {
                has_active_lease: true,
                lease_heartbeat_fresh: true,
                thermal_below_threshold: false,
                ..driver_met
            }),
            Err(ClearRefusal::TemperatureConfirmationRequired)
        );
        // Both hold -> cleared
        assert_eq!(
            sm.clear_with_check(&ClearContext { has_active_lease: true, lease_heartbeat_fresh: true, ..driver_met }),
            Ok(SafetyState::Idle)
        );
    }

    // Pair 3: JointLimit + BusLoss (both latch orders)
    for jl_first in [true, false] {
        let mut sm = SafetyManager::new();
        let jl_detail = FaultDetail::JointLimitExceeded {
            joint_idx: 2,
            joint_name: BoundedText::new("joint_3"),
            value: 4.0,
            min: -2.0,
            max: 2.0,
        };
        if jl_first {
            sm.latch(FaultKind::JointLimit, jl_detail);
            sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
        } else {
            sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
            sm.latch(FaultKind::JointLimit, jl_detail);
        }
        assert_eq!(sm.fault_code(), Some(FaultCode::BusLoss), "BusLoss outranks JointLimit");
        assert!(!sm.recoverable());
        let jl_violation = armd::safety::JointLimitClearViolation::OutOfBounds {
            joint_idx: 0,
            joint_name: BoundedText::new("joint_1"),
            value: 3.2,
            min: -2.0,
            max: 2.0,
            margin: armd::supervisor::JOINT_LIMIT_CLEAR_MARGIN_RAD,
        };
        // Bus fresh, joints still outside limits -> refused
        assert_eq!(
            sm.clear_check(&ClearContext { joint_limit_violation: Some(jl_violation), ..driver_met }),
            Err(ClearRefusal::JointLimitsNotSatisfied(jl_violation))
        );
        // Joints back within limits, bus still stale -> refused
        assert_eq!(
            sm.clear_check(&ClearContext { feedback_fresh: false, ..driver_met }),
            Err(ClearRefusal::FreshFeedbackRequired)
        );
        // Both hold -> cleared
        assert_eq!(sm.clear_with_check(&driver_met), Ok(SafetyState::Idle));
    }

    // Pair 4: ThermalTrip + JointLimit
    let jl_violation = armd::safety::JointLimitClearViolation::OutOfBounds {
        joint_idx: 0,
        joint_name: BoundedText::new("joint_1"),
        value: 3.2,
        min: -2.0,
        max: 2.0,
        margin: armd::supervisor::JOINT_LIMIT_CLEAR_MARGIN_RAD,
    };
    let mut sm = SafetyManager::new();
    sm.latch(FaultKind::JointLimit, FaultDetail::formatted(FaultCode::JointLimit, |b| b.push_str("jl")));
    sm.latch(FaultKind::ThermalTrip, FaultDetail::ThermalTrip { joint_idx: 0, temperature: 90.0, limit: 75.0 });
    assert_eq!(sm.fault_code(), Some(FaultCode::ThermalTrip));
    assert_eq!(
        sm.clear_check(&ClearContext { joint_limit_violation: Some(jl_violation), ..driver_met }),
        Err(ClearRefusal::JointLimitsNotSatisfied(jl_violation))
    );
    assert_eq!(
        sm.clear_check(&ClearContext { thermal_below_threshold: false, ..driver_met }),
        Err(ClearRefusal::TemperatureConfirmationRequired)
    );
    assert_eq!(sm.clear_with_check(&driver_met), Ok(SafetyState::Idle));
}

#[test]
fn mit_expiry_recovery_with_thermal_trip_recorded_is_refused_until_cooldown() {
    use armd::mit::{self, MitJointQualification, MitQualificationFile};
    use armd::protocol::damiao;
    use armd::tracking::{JointTrackingConfig, TrackingStrategy};

    const DT: f64 = 0.02;
    let clock = MockClock::new();
    let limits = dm_limits();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        s.immediate_replies = true;
        s.tx_step = Duration::from_micros(50);
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits.clone())
        .unwrap();
    seed_standalone_rest_gate(&mut drv, &bus, &clock);
    drv.set_torque(false).unwrap();
    drv.check_mapping_ranges();

    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
    let j4 = &mut jt.joints[3];
    j4.strategy = TrackingStrategy::Mit;
    j4.kp = 10.0;
    j4.kd = 0.3;
    j4.hold_kp = Some(12.0);
    j4.hold_kd = Some(0.4);
    j4.effort_limit_nm = 3.0;
    j4.gravity_scale = 1.0;
    let mut cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(jt),
        max_temperature: 75.0,
        ..ArmConfig::rebot_dm()
    };
    cfg.max_temperature = 75.0;

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    let l4 = limits[3];
    let rec = MitQualificationFile {
        version: mit::QUALIFICATION_VERSION,
        joints: vec![MitJointQualification {
            profile_id: "rebot_b601dm".into(),
            joint: 4,
            joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
            zero_fingerprint: mit::zero_fingerprint(0.0),
            motor_id: 4,
            reply_id: 0x14,
            esc_id: 4,
            mst_id: 0x14,
            sw_ver: mit_support::SW_VER,
            pmax: l4.p_max,
            vmax: l4.v_max,
            tmax: l4.t_max,
            timeout_raw: 2000,
            timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
            timeout_unit_verified: true,
            tested_response: "disabled".into(),
            measured_expiry_ms: 101.0,
            worst_latency_ms: 8.0,
            load_envelope: "unloaded, supported".into(),
            max_kp: 15.0,
            max_kd: 0.5,
            effort_ceiling_nm: 4.0,
            date: "2026-11-22T00:00:00Z".into(),
            trace_id: "b3-fix3-test".into(),
        }],
        invalidated: None,
    };
    inner.set_calibration(Some(armd::calibration::CalibrationFile {
        mit_qualification: serde_json::to_value(&rec).ok(),
        ..Default::default()
    }));
    inner.lease_enabled = false;
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(adm).unwrap();
    for _ in 0..10 {
        inner.tick(DT);
        if inner.mit_active() {
            break;
        }
    }
    assert!(inner.mit_active(), "MIT should be active before injected TX failure");
    inner.tick(DT);

    // Inject partial TX failure -> MIT enters MitOwner::Lost (BusLoss) and J4 command watchdog expires (0x0D).
    bus.with(|s| s.fail_tx_after = Some(3));
    inner.tick(DT);
    assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
    bus.with(|s| s.fail_tx_after = None);
    for _ in 0..8 {
        clock.advance(Duration::from_millis(50));
        inner.tick(DT);
    }
    assert!(bus.with(|s| s.motors[3].state_override == Some(0xD) && !s.motors[3].enabled));

    // Now motor 0 overheats -> ThermalTrip is ALSO recorded while MitOwner::Lost!
    bus.with(|s| s.motors[0].temperature_c = 85);
    inner.temperatures[0] = 85.0;
    inner.safety.latch(
        FaultKind::ThermalTrip,
        FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 },
    );
    assert!(inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    assert!(inner.safety.has_latched_fault_kind(FaultKind::BusLoss));
    assert_eq!(inner.safety.fault_code(), Some(FaultCode::ThermalTrip));

    // Attempt confirmed MIT recovery while motor 0 is STILL 85°C -> MUST be refused with ZERO recovery commands!
    bus.clear_log();
    let hot_err = inner.clear_fault_confirmed(true).unwrap_err();
    assert!(
        hot_err.to_string().contains("Temperature must be confirmed below the reset threshold"),
        "MIT recovery with hot ThermalTrip must be refused by clear_check, got: {hot_err}"
    );
    let recovery_frames = bus
        .tx_log()
        .iter()
        .filter(|f| (1..=7).contains(&f.id) && [damiao::CMD_DISABLE, damiao::CMD_CLEAR_FAULTS].contains(&f.data))
        .count();
    assert_eq!(recovery_frames, 0, "hot ThermalTrip must block MIT recovery before any motor commands are sent");
    assert!(inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    assert!(inner.safety.has_latched_fault_kind(FaultKind::BusLoss));

    // Cool motor 0 below reset threshold and accumulate K=3 rest-pose samples across >= 20 ms ->
    // confirmed MIT recovery now passes clear_check and clears all at once!
    bus.with(|s| s.motors[0].temperature_c = 35);
    for i in 0..3 {
        if i > 0 {
            clock.advance(Duration::from_millis(12));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(DT);
    }
    let mut cleared = false;
    for _ in 0..6 {
        match inner.clear_fault_confirmed(true) {
            Ok(SafetyState::Idle) => { cleared = true; break; }
            Ok(other) => panic!("unexpected state after MIT recovery: {other:?}"),
            Err(_) => { clock.advance(Duration::from_millis(20)); inner.tick(DT); }
        }
    }
    assert!(cleared, "MIT recovery must succeed once ThermalTrip cooled down: {:?}", inner.clear_fault_confirmed(true));
    assert_eq!(inner.safety.latched_fault_kinds(), 0);
    assert!(!inner.is_torqued);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn recoverable_worst_of_across_record_other_details_observation_and_ws_api() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::tungstenite::Message;

    // 1. Unit tests for worst-of recoverability across kinds AND across two `Other` details in BOTH orders.
    let mut sm = SafetyManager::new();
    sm.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
    assert!(sm.recoverable());
    assert!(sm.fault().unwrap().recoverable);

    // ControlDeadline (recoverable Other) alone -> recoverable == true.
    let mut sm_cd = SafetyManager::new();
    sm_cd.latch(FaultKind::Other, FaultDetail::Static(StaticFault::ControlDeadline));
    assert!(sm_cd.recoverable());
    assert_eq!(sm_cd.fault_code(), Some(FaultCode::ControlDeadline));

    // ControlDeadline (recoverable) THEN HardwareFault (non-recoverable) -> recoverable == false!
    sm_cd.latch(
        FaultKind::Other,
        FaultDetail::formatted(FaultCode::HardwareFault, |b| b.push_str("motor fault 0x0A")),
    );
    assert!(!sm_cd.recoverable());
    assert!(!sm_cd.fault().unwrap().recoverable);
    assert_eq!(sm_cd.fault_code(), Some(FaultCode::HardwareFault));

    // HardwareFault (non-recoverable) THEN ControlDeadline (recoverable) -> MUST STAY recoverable == false!
    let mut sm_rev = SafetyManager::new();
    sm_rev.latch(
        FaultKind::Other,
        FaultDetail::formatted(FaultCode::HardwareFault, |b| b.push_str("motor fault 0x0B")),
    );
    assert!(!sm_rev.recoverable());
    sm_rev.latch(FaultKind::Other, FaultDetail::Static(StaticFault::ControlDeadline));
    assert!(!sm_rev.recoverable(), "recoverable Other after non-recoverable Other must keep recoverable == false");
    assert!(!sm_rev.fault().unwrap().recoverable);
    assert_eq!(sm_rev.fault_code(), Some(FaultCode::HardwareFault));

    // Pool exhausted + WatchdogTimeout -> ThermalTrip: observation.fault.recoverable MUST be false.
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    {
        let mut inner = sup.inner().write().await;
        let _held = inner.safety.drain_fault_arc_pool_for_test();
        inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
        assert!(inner.safety.recoverable());
        inner.safety.latch(
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 88.0, limit: 75.0 },
        );
        assert!(!inner.safety.recoverable());
        drop(_held);
    }
    let obs = sup.get_observation().await;
    let fi = obs.fault.expect("observation.fault must be present");
    assert_eq!(fi.code, FaultCode::ThermalTrip);
    assert!(!fi.recoverable, "observation.fault.recoverable must match SafetyManager::recoverable()");

    // 2. WebSocket operator-auth API uses SafetyManager::recoverable() (two Other faults in reverse order!).
    let sup_ws = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let router = armd::api::create_router(sup_ws.clone(), OperatorAuth::enforced("123456", 1800));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(serde_json::json!({"type":"acquire_lease","seq":1,"client_id":"prog"}).to_string().into())).await.unwrap();
    let lease_gen = loop {
        let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
        let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
        if v["type"] == "lease_granted" { break v["generation"].as_u64().unwrap(); }
    };

    // Latch non-recoverable HardwareFault, THEN recoverable ControlDeadline under FaultKind::Other.
    {
        let mut inner = sup_ws.inner().write().await;
        inner.safety.latch(
            FaultKind::Other,
            FaultDetail::formatted(FaultCode::HardwareFault, |b| b.push_str("motor overcurrent")),
        );
        inner.safety.latch(FaultKind::Other, FaultDetail::Static(StaticFault::ControlDeadline));
        assert!(!inner.safety.recoverable());
    }
    let ep = sup_ws.get_observation().await.epoch_id;
    let cmd = serde_json::json!({
        "type": "command", "request_id": 1, "path": "/api/v1/safety/clear_fault",
        "body": {}, "generation": lease_gen, "epoch_id": ep, "client_id": "prog"
    });
    ws.send(Message::Text(cmd.to_string().into())).await.unwrap();
    let reply = loop {
        let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
        let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
        if v["type"] == "command_reject" || v["type"] == "command_ack" { break v; }
    };
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], "OPERATOR_REQUIRED", "WS API must use SafetyManager::recoverable(): {reply}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn watchdog_latch_and_executor_clear_retry_zero_alloc_on_tagged_live_releases() {
    use armd::driver::rt_contract::testing::{PostReadySetup, arm_executor};

    let _serial = global_log().guard.lock().await;

    // Part A: Live RtExecutor watchdog latching (`latch_watchdog_fault`) -> 0 heap ops on the SPECIFIC tagged release.
    let mut wd_cfg = ArmConfig::rebot_dm();
    wd_cfg.resting_pose = None;
    wd_cfg.joint_tracking = None;
    wd_cfg.lease_timeout_ms = 25;
    let sup_wd = Arc::new(ArmSupervisor::new(wd_cfg.clone()));
    {
        let mut g = sup_wd.inner().write().await;
        g.lease_enabled = false;
        g.feedback_numeric_valid = true;
        g.measured_positions = wd_cfg.home_positions.clone();
        g.commanded_positions = wd_cfg.home_positions.clone();
        g.target_positions = wd_cfg.home_positions.clone();
        g.measured_velocities = vec![0.0; g.config.dof];
        g.temperatures = vec![30.0; g.config.dof];
    }
    let mut exec_cfg = ExecutorConfig::for_tests(Duration::from_millis(4));
    exec_cfg.alloc_timing = true;
    let setup = PostReadySetup::new(|inner, now| {
        inner.lease_enabled = true;
        inner.last_heartbeat = now - Duration::from_millis(26);
    });
    let handle_wd = sup_wd.start_executor_with_hooks(exec_cfg.clone(), PersistTestHooks {
        after_release_fixture_setup: Some(setup.hook()),
        ..Default::default()
    }).await.unwrap();
    arm_executor(&handle_wd).await;
    setup.request();
    wait_until_async(Duration::from_secs(2), || {
        sup_wd.hub().latest().is_some_and(|s| matches!(s.obs.safety_state, SafetyState::Fault(FaultReason::WatchdogTimeout)))
            && handle_wd.stats().last_fault_latch_release_seq.load(Ordering::Acquire) > 0
    }).await;
    let wd_seq = handle_wd.stats().last_fault_latch_release_seq.load(Ordering::Acquire);
    let wd_sample = expect_release_sample(&sup_wd, wd_seq, "watchdog latch").await;
    assert_ne!(wd_sample.release_flags & RELEASE_FLAG_WATCHDOG_LATCH, 0, "expected WATCHDOG_LATCH flag on release {wd_seq}");
    assert_eq!(wd_sample.usage.lock_alloc_calls, 0, "watchdog latch release allocated: {wd_sample:?}");
    assert_eq!(handle_wd.stats().wake_alloc_calls.load(Ordering::Relaxed), 0);
    handle_wd.stop_and_join();

    // Part B: Live RtExecutor clear retry with `driver_config_error` (`reapply_driver_limits_bounded`)
    // -> 0 heap ops on BOTH the refused retry release AND the resolved clear release!
    struct DynamicRtLimitsDriver {
        dof: usize,
        pos_limits: Arc<Mutex<Vec<Option<(f32, f32)>>>>,
        clock: MockClock,
    }
    armd::memory_rt_ext!(DynamicRtLimitsDriver);

    impl ArmDriver for DynamicRtLimitsDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true, torque_feedback: false, temperature_feedback: false,
                torque_feedforward: false, enable_feedback: true, load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Disabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); self.dof] }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            out.clear(); for _ in 0..self.dof { out.push(Some(Duration::ZERO)); }
        }
        fn feedback_all_within(&self, dof: usize, _: Duration) -> bool { self.dof == dof }
        fn feedback_joints_within(&self, joints: &[usize], _: Duration) -> bool {
            joints.iter().all(|&j| j < self.dof)
        }
        fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
            out.clear(); for _ in 0..self.dof { out.push(Some(0)); }
        }
        fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            let now = Instant::now();
            out.clear(); for _ in 0..self.dof { out.push(Some(now)); }
        }
        fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
            self.pos_limits.lock().unwrap().get(joint).copied().flatten()
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState::default(); self.dof])
        }
        fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
            out.clear(); for _ in 0..self.dof { out.push(JointState::default()); } Ok(())
        }
        fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _: Instant, _: u16) -> Result<(u16, bool), ArmDriverError> {
            self.read_joint_states_into(out)?; Ok((self.dof as u16, false))
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
        fn clear_fault_disables_arm_joint(&self, _: usize) -> bool { false }
        fn clock_now(&self) -> Instant { self.clock.now() }
    }

    let mut cfg = ArmConfig::default();
    cfg.dof = 1;
    cfg.joint_names = vec!["j1".into()];
    cfg.limits = vec![armd::model::JointLimit::new("j1", -2.0, 2.0, 2.0, 5.0)];
    cfg.home_positions = vec![0.0];
    cfg.resting_pose = None;
    let lim_ctl = Arc::new(Mutex::new(vec![Some((0.5, 1.5))])); // conflicts with home_positions [0.0]
    let sup_lim = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(DynamicRtLimitsDriver {
        dof: 1,
        pos_limits: Arc::clone(&lim_ctl),
        clock: MockClock::new(),
    })));
    {
        let mut g = sup_lim.inner().write().await;
        g.lease_enabled = false;
        g.feedback_numeric_valid = true;
        assert!(g.driver_config_error.is_some());
        assert!(g.safety.has_latched_fault_kind(FaultKind::JointLimit));
    }
    let handle_lim = sup_lim.start_executor(exec_cfg).await.unwrap();
    wait_until_async(Duration::from_secs(1), || handle_lim.stats().steps.load(Ordering::Relaxed) >= 6).await;

    // Refused retry while limits still conflict -> 0 alloc on the EXACT tagged release!
    let err = sup_lim.clear_fault().await.unwrap_err();
    assert!(err.to_string().contains("Driver limit configuration error"), "{err}");
    let retry_refuse_seq = handle_lim.stats().last_clear_release_seq.load(Ordering::Acquire);
    let retry_refuse_sample = expect_release_sample(&sup_lim, retry_refuse_seq, "executor clear retry refusal").await;
    assert_ne!(retry_refuse_sample.release_flags & RELEASE_FLAG_CLEAR_REFUSED, 0);
    assert_eq!(retry_refuse_sample.usage.lock_alloc_calls, 0, "executor clear retry refusal allocated: {retry_refuse_sample:?}");

    // Resolve driver limits -> retry applies limits inline, retires error off-thread, clears with 0 alloc!
    *lim_ctl.lock().unwrap() = vec![Some((-1.0, 1.0))];
    assert_eq!(sup_lim.clear_fault().await.unwrap(), SafetyState::Idle);
    let retry_ok_seq = handle_lim.stats().last_clear_release_seq.load(Ordering::Acquire);
    assert!(retry_ok_seq > retry_refuse_seq);
    let retry_ok_sample = expect_release_sample(&sup_lim, retry_ok_seq, "executor clear retry resolved").await;
    assert_ne!(retry_ok_sample.release_flags & RELEASE_FLAG_CLEAR_OK, 0);
    assert_eq!(retry_ok_sample.usage.lock_alloc_calls, 0, "executor clear retry resolved allocated: {retry_ok_sample:?}");
    assert_eq!(handle_lim.stats().wake_alloc_calls.load(Ordering::Relaxed), 0);
    handle_lim.stop_and_join();
}

#[test]
fn arm_driver_error_write_bounded_and_clear_fault_error_cover_all_variants_zero_alloc() {
    use armd::driver::{MitFenceTripReason, TxFailKind};

    // Compile-time exhaustive witness: adding a variant to `ArmDriverError` updates this list.
    fn variant_tag(e: &ArmDriverError) -> &'static str {
        match e {
            ArmDriverError::Transport(_) => "Transport",
            ArmDriverError::Protocol(_) => "Protocol",
            ArmDriverError::ProtocolStatic(_) => "ProtocolStatic",
            ArmDriverError::FeetechPositionOutsideLimits(_) => "FeetechPositionOutsideLimits",
            ArmDriverError::FeetechEnableSurveyExpired(_) => "FeetechEnableSurveyExpired",
            ArmDriverError::FeetechGoalMismatch(_) => "FeetechGoalMismatch",
            ArmDriverError::AmbiguousDuplicateReply(_) => "AmbiguousDuplicateReply",
            ArmDriverError::FeetechReadbackFailed { .. } => "FeetechReadbackFailed",
            ArmDriverError::JointCountMismatch { .. } => "JointCountMismatch",
            ArmDriverError::HardwareFault(_) => "HardwareFault",
            ArmDriverError::Timeout(_) => "Timeout",
            ArmDriverError::TxDeferred { .. } => "TxDeferred",
            ArmDriverError::EstopInhibited => "EstopInhibited",
            ArmDriverError::MitFenceTripped(_) => "MitFenceTripped",
            ArmDriverError::TorqueTransitionPending => "TorqueTransitionPending",
            ArmDriverError::PendingTxDisabledUnderMitFence => "PendingTxDisabledUnderMitFence",
            ArmDriverError::PosForceModeUnconfirmed { .. } => "PosForceModeUnconfirmed",
            ArmDriverError::PosForceFeedbackStale { .. } => "PosForceFeedbackStale",
            ArmDriverError::PosForceFeedbackStaleBeforeTransmit { .. } => "PosForceFeedbackStaleBeforeTransmit",
            ArmDriverError::PosForceTargetUnavailable { .. } => "PosForceTargetUnavailable",
            ArmDriverError::PosForceTargetNotFinite { .. } => "PosForceTargetNotFinite",
            ArmDriverError::PosForceSpeedZero { .. } => "PosForceSpeedZero",
            ArmDriverError::PosForceReadbackTxFailed { .. } => "PosForceReadbackTxFailed",
            ArmDriverError::CtrlModeReadbackMismatch { .. } => "CtrlModeReadbackMismatch",
            ArmDriverError::CtrlModeReadbackMissing { .. } => "CtrlModeReadbackMissing",
            ArmDriverError::CtrlModeReadbackAmbiguous { .. } => "CtrlModeReadbackAmbiguous",
            ArmDriverError::PosForcePreEnableRefreshMissing { .. } => "PosForcePreEnableRefreshMissing",
            ArmDriverError::PosForcePreEnableRefreshTxFailed { .. } => "PosForcePreEnableRefreshTxFailed",
            ArmDriverError::PosForcePreEnableHoldUnsafe { .. } => "PosForcePreEnableHoldUnsafe",
            ArmDriverError::PosForcePreEnableHoldUnavailable { .. } => "PosForcePreEnableHoldUnavailable",
            ArmDriverError::TimeoutReadbackMismatch { .. } => "TimeoutReadbackMismatch",
            ArmDriverError::TimeoutReadbackMissing { .. } => "TimeoutReadbackMissing",
            ArmDriverError::TimeoutReadbackAmbiguous { .. } => "TimeoutReadbackAmbiguous",
            ArmDriverError::TimeoutReadbackTxFailed { .. } => "TimeoutReadbackTxFailed",
            ArmDriverError::PosForcePreEnableHoldBudgetExhausted { .. } => "PosForcePreEnableHoldBudgetExhausted",
            ArmDriverError::PosForcePreEnableHoldTxFailed { .. } => "PosForcePreEnableHoldTxFailed",
            ArmDriverError::TxQueueFull { .. } => "TxQueueFull",
            ArmDriverError::TorqueOffWouldDrop => "TorqueOffWouldDrop",
            ArmDriverError::DisableRequestExpired => "DisableRequestExpired",
            ArmDriverError::RangeCheckUnverified => "RangeCheckUnverified",
            ArmDriverError::MotorNoReply { .. } => "MotorNoReply",
            ArmDriverError::EnableRegisterPreflight(_) => "EnableRegisterPreflight",
            ArmDriverError::RangeCheckMismatch => "RangeCheckMismatch",
            ArmDriverError::RxDrainTimeout => "RxDrainTimeout",
            ArmDriverError::EnableTimeout { .. } => "EnableTimeout",
            ArmDriverError::MotorHardwareFault { .. } => "MotorHardwareFault",
            ArmDriverError::DisableMitFenceUnconfirmed => "DisableMitFenceUnconfirmed",
            ArmDriverError::LeaseFenced => "LeaseFenced",
            ArmDriverError::EnableAuthorityExpired => "EnableAuthorityExpired",
            ArmDriverError::EnableFreshenTimeout { .. } => "EnableFreshenTimeout",
            ArmDriverError::EnableFreshenUnsafeGripper { .. } => "EnableFreshenUnsafeGripper",
            ArmDriverError::PartialDisable { .. } => "PartialDisable",
            ArmDriverError::WatchdogContinuityAbort { .. } => "WatchdogContinuityAbort",
            ArmDriverError::WatchdogBudgetInsufficient { .. } => "WatchdogBudgetInsufficient",
            ArmDriverError::WatchdogContinuityMissed { .. } => "WatchdogContinuityMissed",
        }
    }

    let mut samples: Vec<ArmDriverError> = vec![
        ArmDriverError::Transport(TransportError::Timeout),
        ArmDriverError::Transport(TransportError::WouldBlock),
        ArmDriverError::Transport(TransportError::NoBufferSpace),
        ArmDriverError::Transport(TransportError::NotOpen),
        ArmDriverError::Transport(TransportError::ChecksumMismatch { expected: 0xAA, actual: 0x55 }),
        ArmDriverError::Transport(TransportError::FrameTooShort { expected: 8, actual: 3 }),
        ArmDriverError::Transport(TransportError::InvalidCanFrame { reason: "dlc > 8", id: 0x101 }),
        ArmDriverError::Transport(TransportError::CanBusErrorFrame { id: 0x2000_0004 }),
        ArmDriverError::Transport(TransportError::SocketCanOs {
            op: "send",
            errno: None,
            kind: std::io::ErrorKind::BrokenPipe,
        }),
        ArmDriverError::Protocol("bad register reply".into()),
        ArmDriverError::ProtocolStatic("FEETECH_LINE_BUSY"),
        ArmDriverError::FeetechPositionOutsideLimits(armd::model::FeetechLimitRefusal {
            setting_mismatch: None,
            unreadable_mask: 0,
            joints: [None; armd::rt_core::mailbox::MAX_DOF],
        }),
        ArmDriverError::FeetechEnableSurveyExpired(armd::driver::FeetechEnableSurveyExpiredInfo {
            unreadable_mask: 0b01,
            setting_mismatch: None,
            expiry_diag: armd::driver::FeetechEnableExpiryDiag {
                phase: armd::driver::FeetechEnableExpiryPhase::Survey,
                elapsed_ms: 750,
                window_ms: 750,
                retries: 1,
                release_deferrals: 2,
                axis_count: 2,
                axes: [armd::driver::FeetechAxisExpiryProof::new(1, 0, None, Some(20));
                    armd::driver::FEETECH_EXPIRY_MAX_AXES],
            },
        }),
        ArmDriverError::FeetechGoalMismatch(armd::driver::FeetechGoalMismatchInfo {
            servo_id: 4, register: "goal", observed: Some(0), expected: 2114, expiry_diag: None,
        }),
        ArmDriverError::AmbiguousDuplicateReply(2),
        ArmDriverError::FeetechReadbackFailed { servo_id: 2, error_code: "FEETECH_READ_TIMEOUT" },
        ArmDriverError::JointCountMismatch { expected: 7, actual: 6 },
        ArmDriverError::HardwareFault("motor 2 overvoltage".into()),
        ArmDriverError::Timeout(4),
        ArmDriverError::TxDeferred { pending: 5 },
        ArmDriverError::EstopInhibited,
        ArmDriverError::MitFenceTripped(MitFenceTripReason::FeedbackStale {
            joint: 2,
            age: Some(Duration::from_millis(50)),
            deadline: Duration::from_millis(45),
        }),
        ArmDriverError::MitFenceTripped(MitFenceTripReason::TransmitFailed {
            joint: 3,
            completed_joints: 2,
            total_joints: 7,
            kind: TxFailKind::Enobufs,
        }),
        ArmDriverError::MitFenceTripped(MitFenceTripReason::TxBudgetExceededPreflight {
            needed: 7,
            remaining: 4,
            max: 16,
        }),
        ArmDriverError::TorqueTransitionPending,
        ArmDriverError::PendingTxDisabledUnderMitFence,
        ArmDriverError::PosForceModeUnconfirmed { joint: 6 },
        ArmDriverError::PosForceFeedbackStale { joint: 6 },
        ArmDriverError::PosForceFeedbackStaleBeforeTransmit { joint: 6 },
        ArmDriverError::PosForceTargetUnavailable { joint: 6 },
        ArmDriverError::PosForceTargetNotFinite { joint: 6 },
        ArmDriverError::PosForceSpeedZero { joint: 6 },
        ArmDriverError::PosForceReadbackTxFailed { joint: 6, kind: TxFailKind::WouldBlock },
        ArmDriverError::CtrlModeReadbackMismatch { joint: 6, expected: 3, observed: 2 },
        ArmDriverError::CtrlModeReadbackMissing { joint: 0, timeout_ms: 50 },
        ArmDriverError::CtrlModeReadbackAmbiguous { joint: 0 },
        ArmDriverError::PosForcePreEnableRefreshMissing { joint: 6 },
        ArmDriverError::PosForcePreEnableRefreshTxFailed { joint: 6, kind: TxFailKind::WouldBlock },
        ArmDriverError::PosForcePreEnableHoldUnsafe { joint: 6, still: false, off: true, status: 0 },
        ArmDriverError::PosForcePreEnableHoldUnavailable { joint: 6 },
        ArmDriverError::TimeoutReadbackMismatch { joint: 0, expected: 2000, observed: 0 },
        ArmDriverError::TimeoutReadbackMissing { joint: 0, timeout_ms: 50 },
        ArmDriverError::TimeoutReadbackAmbiguous { joint: 0 },
        ArmDriverError::TimeoutReadbackTxFailed { joint: 0, kind: TxFailKind::WouldBlock },
        ArmDriverError::PosForcePreEnableHoldBudgetExhausted { joint: 6 },
        ArmDriverError::PosForcePreEnableHoldTxFailed { joint: 6, kind: TxFailKind::Enobufs },
        ArmDriverError::TxQueueFull { queued: 30, new: 7, capacity: 32 },
        ArmDriverError::TorqueOffWouldDrop,
        ArmDriverError::DisableRequestExpired,
        ArmDriverError::RangeCheckUnverified,
        ArmDriverError::MotorNoReply { joint_mask: 1 },
        ArmDriverError::EnableRegisterPreflight("ambiguous register reply"),
        ArmDriverError::RangeCheckMismatch,
        ArmDriverError::RxDrainTimeout,
        ArmDriverError::EnableTimeout {
            feedback_valid: true,
            statuses: [1, 1, 0, 1, 1, 1, 1, 0],
            dof: 7,
        },
        ArmDriverError::MotorHardwareFault { joint: 2, motor_id: 3, status: 0x08 },
        ArmDriverError::DisableMitFenceUnconfirmed,
        ArmDriverError::LeaseFenced,
        ArmDriverError::EnableAuthorityExpired,
        ArmDriverError::EnableFreshenTimeout { joint: 6 },
        ArmDriverError::EnableFreshenUnsafeGripper {
            joint: 6,
            still: false,
            off: true,
            status: 0,
        },
        ArmDriverError::PartialDisable {
            reason: armd::driver::PartialDisableReason::Estop,
            applied_mask: 0b0000_0011,
            uncertain_mask: 0,
            remaining_mask: 0b0111_1100,
            dof: 7,
        },
        ArmDriverError::WatchdogContinuityAbort {
            joint: 0,
            age_ms: 60,
        },
        ArmDriverError::WatchdogBudgetInsufficient {
            max_frames: 4,
            required: 8,
        },
        ArmDriverError::WatchdogContinuityMissed { joint: 0 },
    ];
    #[cfg(unix)]
    {
        samples.push(ArmDriverError::Transport(TransportError::SocketCanOs {
            op: "send",
            errno: Some(libc::ENETDOWN),
            kind: std::io::ErrorKind::Other,
        }));
        samples.push(ArmDriverError::Transport(TransportError::Io(
            std::io::Error::from_raw_os_error(libc::ENETDOWN),
        )));
    }

    alloc::time_this_thread();
    for err in &samples {
        let tag = variant_tag(err);
        let _ = alloc::take();
        let mut buf = BoundedText::<256>::empty();
        err.write_bounded(&mut buf);
        let wb_allocs = alloc::take();
        assert_eq!(wb_allocs.calls, 0, "write_bounded allocated for {tag}: {wb_allocs:?}");

        let _ = alloc::take();
        let cf = err.to_clear_fault_error();
        let cf_allocs = alloc::take();
        assert_eq!(cf_allocs.calls, 0, "to_clear_fault_error allocated for {tag}: {cf_allocs:?}");

        let expected = err.to_string();
        assert_eq!(buf.to_string(), expected, "write_bounded text mismatch for {tag}");
        assert_eq!(cf.to_string(), expected, "ClearFaultDriverError text mismatch for {tag}");
    }

    // Enable proof expiry diagnostic fits in SAFETY_LOG_TEXT_CAPACITY (448 B) with zero heap allocations.
    let expiry_err = ArmDriverError::FeetechGoalMismatch(armd::driver::FeetechGoalMismatchInfo {
        servo_id: 1,
        register: "Enable proof expired",
        observed: None,
        expected: 2035,
        expiry_diag: Some(armd::driver::FeetechEnableExpiryDiag {
            phase: armd::driver::FeetechEnableExpiryPhase::Verify,
            elapsed_ms: 750,
            window_ms: 750,
            retries: 2,
            release_deferrals: 5,
            axis_count: 6,
            axes: [armd::driver::FeetechAxisExpiryProof::new(1, 1, Some(24), Some(36));
                armd::driver::FEETECH_EXPIRY_MAX_AXES],
        }),
    });
    let _ = alloc::take();
    let mut expiry_buf = BoundedText::<{ armd::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
    expiry_err.write_bounded(&mut expiry_buf);
    let expiry_allocs = alloc::take();
    assert_eq!(expiry_allocs.calls, 0, "expiry write_bounded allocated: {expiry_allocs:?}");
    assert_eq!(expiry_buf.to_string(), expiry_err.to_string());

    let survey_expiry_err =
        ArmDriverError::FeetechEnableSurveyExpired(armd::driver::FeetechEnableSurveyExpiredInfo {
            unreadable_mask: 0b11_1111,
            setting_mismatch: None,
            expiry_diag: armd::driver::FeetechEnableExpiryDiag {
                phase: armd::driver::FeetechEnableExpiryPhase::Survey,
                elapsed_ms: 750,
                window_ms: 750,
                retries: 2,
                release_deferrals: 4,
                axis_count: 6,
                axes: [armd::driver::FeetechAxisExpiryProof::new(1, 0, None, Some(24));
                    armd::driver::FEETECH_EXPIRY_MAX_AXES],
            },
        });
    let _ = alloc::take();
    let mut survey_buf = BoundedText::<{ armd::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
    survey_expiry_err.write_bounded(&mut survey_buf);
    let survey_allocs = alloc::take();
    assert_eq!(survey_allocs.calls, 0, "survey expiry write_bounded allocated: {survey_allocs:?}");
    assert_eq!(survey_buf.to_string(), survey_expiry_err.to_string());

    #[cfg(unix)]
    {
        let os_err = ArmDriverError::Transport(TransportError::SocketCanOs {
            op: "send",
            errno: Some(libc::ENETDOWN),
            kind: std::io::ErrorKind::Other,
        });
        assert_eq!(
            os_err.to_string(),
            format!("Transport error: SocketCAN send failed: {}", std::io::Error::from_raw_os_error(libc::ENETDOWN))
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_latch_advances_epoch_and_stale_clear_refuses_newer_estop_with_epoch_mismatch() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::tungstenite::Message;

    // 1. Unit invariant: EVERY latch (new kind, E-stop over existing fault, or repeat of same kind
    // including repeat E-stop) advances epoch_id with 0 heap allocations.
    let mut sm = SafetyManager::new();
    alloc::time_this_thread();
    let e0 = sm.epoch_id();
    let _ = alloc::take();
    let e1 = sm.latch(FaultKind::Estop, FaultDetail::Estop);
    let e2 = sm.latch(FaultKind::Estop, FaultDetail::Estop);
    let e3 = sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
    let e4 = sm.latch(FaultKind::Estop, FaultDetail::Estop);
    let e5 = sm.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
    let latch_allocs = alloc::take();
    assert_eq!((e1, e2, e3, e4, e5), (e0 + 1, e0 + 2, e0 + 3, e0 + 4, e0 + 5));
    assert_eq!(latch_allocs.calls, 0, "repeated/stacked latches must do 0 heap ops: {latch_allocs:?}");
    assert_eq!(
        sm.clear_check(&ClearContext { expected_epoch: Some(e4), ..ClearContext::all_conditions_met() }),
        Err(ClearRefusal::EpochMismatch { expected: e5, received: e4 })
    );
    assert!(sm.has_latched_fault_kind(FaultKind::Estop));
    assert!(sm.has_latched_fault_kind(FaultKind::BusLoss));

    // 2. Live WebSocket operator session: E-stop A -> read epoch e -> E-stop B -> clear with e ->
    // refused with EPOCH_MISMATCH and latch kept (both applied and pending E-stop B, and E-stop over fault).
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let router = armd::api::create_router(sup.clone(), OperatorAuth::enforced("123456", 1800));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

    let http = reqwest::Client::new();
    let unlock: serde_json::Value = http
        .post(format!("http://{addr}/api/v1/auth/unlock"))
        .json(&serde_json::json!({"pin": "123456"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let op_token = unlock["token"].as_str().unwrap().to_string();

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(serde_json::json!({"type": "auth", "token": op_token}).to_string().into())).await.unwrap();
    loop {
        let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
        let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
        if v["type"] == "auth_ack" {
            assert_eq!(v["role"], "operator", "{v}");
            break;
        }
    }
    ws.send(Message::Text(serde_json::json!({"type":"acquire_lease","seq":1,"client_id":"op"}).to_string().into())).await.unwrap();
    let lease_gen = loop {
        let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
        let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
        if v["type"] == "lease_granted" { break v["generation"].as_u64().unwrap(); }
    };

    async fn send_clear(
        ws: &mut tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>,
        req_id: u64,
        lease_gen: u64,
        epoch_id: u64,
    ) -> serde_json::Value {
        let cmd = serde_json::json!({
            "type": "command",
            "request_id": req_id,
            "path": "/api/v1/safety/clear_fault",
            "body": {},
            "generation": lease_gen,
            "epoch_id": epoch_id,
            "client_id": "op"
        });
        ws.send(Message::Text(cmd.to_string().into())).await.unwrap();
        loop {
            let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
            if v["type"] == "command_reject" || v["type"] == "command_ack" {
                return v;
            }
        }
    }

    // (a) E-stop A -> client reads epoch e -> second E-stop B -> clear with e -> EPOCH_MISMATCH, latch kept.
    let (st_a, ep_a) = sup.trigger_e_stop().await;
    assert_eq!(st_a, SafetyState::EStop);
    assert_eq!(sup.get_observation().await.epoch_id, ep_a);

    let (st_b, ep_b) = sup.trigger_e_stop().await;
    assert_eq!(st_b, SafetyState::EStop);
    assert_eq!(ep_b, ep_a + 1, "second E-stop B must advance epoch");

    let rej_stale = send_clear(&mut ws, 10, lease_gen, ep_a).await;
    assert_eq!(rej_stale["type"], "command_reject", "{rej_stale}");
    assert_eq!(rej_stale["code"], "EPOCH_MISMATCH", "{rej_stale}");
    assert_eq!(rej_stale["epoch_id"], ep_b, "{rej_stale}");
    assert_eq!(sup.get_observation().await.safety_state, SafetyState::EStop);
    assert!(sup.e_stop_latched.load(Ordering::SeqCst), "stale clear must keep E-stop latch");

    // (b) Pending (unconsumed) E-stop C arrives before operator WS clear carrying ep_b ->
    // WS consumes pending E-stop before reading epoch -> refused with EPOCH_MISMATCH, latch kept!
    {
        let inner = sup.inner().read().await;
        inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    }
    let rej_pending = send_clear(&mut ws, 11, lease_gen, ep_b).await;
    assert_eq!(rej_pending["type"], "command_reject", "{rej_pending}");
    assert_eq!(rej_pending["code"], "EPOCH_MISMATCH", "{rej_pending}");
    let ep_c = ep_b + 1;
    assert_eq!(rej_pending["epoch_id"], ep_c, "{rej_pending}");
    assert_eq!(sup.get_observation().await.safety_state, SafetyState::EStop);
    assert!(sup.e_stop_latched.load(Ordering::SeqCst), "pending E-stop C must stay latched");

    // Clear with exact latest epoch ep_c succeeds.
    let ok_c = send_clear(&mut ws, 12, lease_gen, ep_c).await;
    assert_eq!(ok_c["type"], "command_ack", "{ok_c}");
    assert_eq!(sup.get_observation().await.safety_state, SafetyState::Idle);
    assert!(!sup.e_stop_latched.load(Ordering::SeqCst));

    // (c) E-stop over existing fault (BusLoss) advances epoch -> clear with pre-E-stop fault epoch is refused!
    {
        let mut inner = sup.inner().write().await;
        inner.safety.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
    }
    let ep_fault = sup.get_observation().await.epoch_id;
    let (st_es_over_fault, ep_es_over_fault) = sup.trigger_e_stop().await;
    assert_eq!(st_es_over_fault, SafetyState::Fault(FaultReason::BusLoss));
    assert_eq!(ep_es_over_fault, ep_fault + 1, "E-stop over existing fault must advance epoch");

    let rej_over_fault = send_clear(&mut ws, 13, lease_gen, ep_fault).await;
    assert_eq!(rej_over_fault["type"], "command_reject", "{rej_over_fault}");
    assert_eq!(rej_over_fault["code"], "EPOCH_MISMATCH", "{rej_over_fault}");
    assert_eq!(rej_over_fault["epoch_id"], ep_es_over_fault, "{rej_over_fault}");
    assert_eq!(sup.get_observation().await.safety_state, SafetyState::Fault(FaultReason::BusLoss));
    assert!(sup.e_stop_latched.load(Ordering::SeqCst));
}

#[test]
fn clear_check_runs_before_motor_reset_on_legacy_and_executor_paths() {
    use armd::protocol::damiao;

    for use_executor in [false, true] {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap();
        seed_standalone_rest_gate(&mut drv, &bus, &clock);
        drv.set_torque(false).unwrap();
        drv.check_mapping_ranges();
        let mut cfg = ArmConfig::rebot_dm();
        cfg.max_temperature = 75.0;
        cfg.resting_pose = None;
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.safety.set_off_thread_reclaim(use_executor);
        inner.tick(0.02);

        // Latch ThermalTrip (hot 85 C) + JointLimit + motor 0 fault bit (0x0A) with torque off
        // (so `disable_pending` is false and per-kind `clear_check` conditions gate the motor reset).
        assert!(!inner.disable_pending);
        bus.with(|s| {
            s.motors[0].state_override = Some(0x0A);
            s.motors[0].temperature_c = 85;
            s.motors[0].q = cfg.limits[0].max_position + 0.3;
            s.push_all_feedback();
        });
        let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        inner.safety.latch(
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 },
        );
        inner.safety.latch(
            FaultKind::JointLimit,
            FaultDetail::formatted(FaultCode::JointLimit, |b| b.push_str("joint 1 out of bounds")),
        );

        alloc::time_this_thread();
        let count_resets = || {
            bus.tx_log()
                .iter()
                .filter(|f| f.data == damiao::CMD_CLEAR_FAULTS)
                .count()
        };

        // 1. Hot ThermalTrip MUST refuse BEFORE any motor reset command is transmitted!
        bus.clear_log();
        if use_executor {
            let _ = alloc::take();
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(alloc::take().calls, 0, "executor thermal refusal before reset allocated");
            assert_eq!(err, ClearFaultError::Rejected(ClearRefusal::TemperatureConfirmationRequired));
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert!(err.to_string().contains("Temperature must be confirmed below the reset threshold"), "{err}");
        }
        assert_eq!(count_resets(), 0, "use_executor={use_executor}: hot ThermalTrip must block motor reset");

        // 2. Cool motor 0, keep joint 0 out of limits -> JointLimit MUST refuse BEFORE any motor reset!
        bus.with(|s| {
            s.motors[0].temperature_c = 35;
            s.push_all_feedback();
        });
        let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        bus.clear_log();
        if use_executor {
            let _ = alloc::take();
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(alloc::take().calls, 0, "executor joint-limit refusal before reset allocated");
            assert!(matches!(
                err,
                ClearFaultError::Rejected(ClearRefusal::JointLimitsNotSatisfied(_))
            ), "expected JointLimitsNotSatisfied, got {err:?}");
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert!(err.to_string().contains("within limits"), "{err}");
        }
        assert_eq!(count_resets(), 0, "use_executor={use_executor}: JointLimit must block motor reset");

        // 3. Bring joint 0 back within limits, but inject a pending E-stop -> EStopActive MUST refuse BEFORE reset!
        bus.with(|s| {
            s.motors[0].q = cfg.home_positions[0];
            s.push_all_feedback();
        });
        let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
        bus.clear_log();
        if use_executor {
            let _ = alloc::take();
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(alloc::take().calls, 0, "executor pending-estop refusal before reset allocated");
            assert_eq!(err, ClearFaultError::EStopActive);
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert_eq!(err, SafetyError::EStopActive);
        }
        assert_eq!(count_resets(), 0, "use_executor={use_executor}: pending E-stop must block motor reset");

        // 4. Now every OTHER recorded kind passes -> motor reset IS permitted once, and clear_check
        // re-evaluates after reset returning HardwareResetSent.
        bus.clear_log();
        if use_executor {
            let _ = alloc::take();
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(alloc::take().calls, 0, "executor HardwareResetSent allocated");
            assert_eq!(err, ClearFaultError::Rejected(ClearRefusal::HardwareResetSent));
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert!(err.to_string().contains("Hardware reset sent"), "{err}");
        }
        assert!(count_resets() >= 1, "use_executor={use_executor}: permitted reset must transmit CMD_CLEAR_FAULTS");

        // 5. Motor clears fault bit & sends K=3 fresh fault-free feedback samples across >= 20 ms ->
        // subsequent clear passes full clear_check!
        bus.with(|s| {
            s.motors[0].state_override = None;
        });
        for i in 0..3 {
            if i > 0 {
                clock.advance(Duration::from_millis(12));
            }
            bus.with(|s| s.push_all_feedback());
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        }
        // Two-stage clear because step 3 consumed pending E-stop into `e_stop_latched`.
        if use_executor {
            let s1 = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap();
            assert_eq!(s1, SafetyState::EStop);
            inner.safety.drain_retired_state_arcs_off_thread();
            let s2 = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap();
            assert_eq!(s2, SafetyState::Idle);
        } else {
            let s1 = inner.clear_fault().unwrap();
            assert_eq!(s1, SafetyState::EStop);
            let s2 = inner.clear_fault().unwrap();
            assert_eq!(s2, SafetyState::Idle);
        }
    }
}
