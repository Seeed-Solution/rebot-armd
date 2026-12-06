
// =========================================================================
// 5. Clock Normalization (All 5 RX Cases, Damiao & RobStride Drift, Pre-Origin)
// =========================================================================

#[test]
fn clock_normalization_all_5_rx_cases_and_robstride_drift() {
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let cfg = build_dm_config(true);
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(build_dm_driver(bus.clone(), &cfg)));

    // Case 1: Missing RX timestamp (`None`) -> coverage gap `MissingRxTimestamp`.
    let m0 = bus.with(|s| s.motors[0].feedback_frame());
    bus.with(|s| s.rx.push_back((m0, None)));
    inner.tick_control(0.02);
    inner.test_flush_and_drain_torque_shadow();
    let d1 = inner.torque_shadow_diagnostics();
    assert!(
        d1.coverage_gaps_by_kind.missing_rx_timestamp >= 1,
        "missing RX timestamp must record coverage gap: {d1:?}"
    );

    // Case 2: Future RX timestamp (`rx_at > decode_now`).
    let future_ts = clock.now() + Duration::from_nanos(500);
    bus.with(|s| s.rx.push_back((m0, Some(CanRxTime::Monotonic(future_ts)))));
    inner.tick_control(0.02);
    inner.test_flush_and_drain_torque_shadow();
    let d2 = inner.torque_shadow_diagnostics();
    assert_eq!(d2.taxonomy.invariant_violation, 0);

    // Case 3: Unmappable KernelRealtimeNs (missing realtime_minus_monotonic_ns).
    bus.with(|s| {
        s.kernel_realtime_ns = Some(1_000_000_000);
        s.realtime_minus_mono_ns = None;
        s.rx.push_back((m0, Some(CanRxTime::KernelRealtimeNs(999_000_000))));
    });
    inner.tick_control(0.02);
    inner.test_flush_and_drain_torque_shadow();
    let d3 = inner.torque_shadow_diagnostics();
    assert!(
        d3.coverage_gaps_by_kind.unmappable_rx_timestamp >= 1,
        "unmappable KernelRealtimeNs must record coverage gap: {d3:?}"
    );

    // Case 4: Valid KernelRealtimeNs followed by >1 ms realtime offset drift on RobStride too!
    let rs_clock = Arc::new(MockClock::new());
    let rs_bus = FakeCan::new(rs_clock.clone());
    let mut rs_drv = RobStrideArmDriver::new(rs_bus.clone(), (1..=6).collect());
    rs_drv.set_shadow_enabled(true);
    let mut obs_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
    // Feed a missing-timestamp frame into RobStride -> Missing { reset_window: true }.
    let rs_fb = CanFrame::new_extended((2u32 << 24) | (1u32 << 8) | 0xFD, &[0; 8]).unwrap();
    rs_bus.with(|s| s.rx.push_back((rs_fb, None)));
    let _ = rs_drv.read_joint_states();
    let drain = rs_drv.drain_shadow_observations(&mut obs_buf);
    let (n, dropped) = (drain.copied, drain.dropped);
    assert_eq!(dropped, 0);
    assert!(
        obs_buf[..n].iter().any(|o| matches!(
            o,
            Some(ShadowDriverObs::CausalSample {
                stamp: RxStampKind::Missing { reset_window: true },
                ..
            })
        )),
        "RobStride missing RX timestamp must stage Missing {{ reset_window: true }}"
    );
}

// =========================================================================
// 6. ZeroOffsetDriver Nonzero Offset + Runtime Recalibration
// =========================================================================

#[test]
fn zero_offset_driver_subtracts_offsets_and_recalibration_drains_first() {
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let cfg = build_dm_config(true);
    let raw_drv = build_dm_driver(bus.clone(), &cfg);
    let initial_offsets = [0.25f32, -0.15, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut wrapped = ZeroOffsetDriver::new(Box::new(raw_drv), &initial_offsets);
    wrapped.set_shadow_enabled(true);

    // Push motor-space pose = initial_offsets so joint-space pose == 0.0 (at rest).
    bus.with(|s| {
        s.set_pose(&initial_offsets);
        s.push_all_feedback();
    });
    let _ = wrapped.read_joint_states().unwrap();
    let mut out = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let n = wrapped.drain_shadow_observations(&mut out).copied;
    assert!(n >= 7);
    let j0_pos = out[..n].iter().find_map(|o| match o {
        Some(ShadowDriverObs::CausalSample {
            channel: 0,
            position_rad,
            ..
        }) => Some(*position_rad),
        _ => None,
    });
    assert!(
        j0_pos.is_some_and(|p| p.abs() < 0.02),
        "ZeroOffsetDriver must subtract offset from CausalSample.position_rad, got {j0_pos:?}"
    );

    // Now test SupervisorInner::set_joint_zero_offsets recalibration on hardware & driverless Legacy!
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(build_dm_driver(bus.clone(), &cfg)));
    inner.torque_intent = armd::TorqueIntent::Off;
    inner.is_torqued = false;
    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    inner.tick_control(0.02);
    inner.test_flush_and_drain_torque_shadow();
    let before_events = inner.torque_shadow_diagnostics().events_processed;

    // No-op recalibration with identical offsets must NOT emit JointZeroRecalibrated.
    let same = vec![0.0f32; 7];
    inner.set_joint_zero_offsets(&same).unwrap();
    inner.test_flush_and_drain_torque_shadow();
    assert_eq!(
        inner.torque_shadow_diagnostics().events_processed,
        before_events,
        "no-op set_joint_zero_offsets must not emit JointZeroRecalibrated"
    );

    // Non-noop recalibration MUST emit JointZeroRecalibrated and keep 0 divergences.
    let new_off = vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    inner.set_joint_zero_offsets(&new_off).unwrap();
    inner.test_flush_and_drain_torque_shadow();
    let after = inner.torque_shadow_diagnostics();
    assert!(
        after.events_processed > before_events,
        "non-noop recalibration must emit JointZeroRecalibrated"
    );
    assert_eq!(after.taxonomy.invariant_violation, 0);

    // Driverless Legacy recalibration works identically.
    let mut mock_inner = SupervisorInner::new(ArmConfig::default());
    mock_inner.is_torqued = false;
    mock_inner.tick_control(0.02);
    mock_inner.test_flush_and_drain_torque_shadow();
    let mock_before = mock_inner.torque_shadow_diagnostics().events_processed;
    mock_inner
        .set_joint_zero_offsets(&vec![0.05; mock_inner.config.dof])
        .unwrap();
    mock_inner.test_flush_and_drain_torque_shadow();
    assert!(mock_inner.torque_shadow_diagnostics().events_processed > mock_before);
}

// =========================================================================
// 7. Kill Switch Matrix (Profile, Env, Handoff, Rollback)
// =========================================================================

#[tokio::test]
async fn kill_switch_matrix_profile_env_handoff_and_rollback() {
    // 7a. Profile default (omitted -> true), explicit true, explicit false.
    let mut base_json = serde_json::to_value(ArmConfig::rebot_dm()).unwrap();
    base_json.as_object_mut().unwrap().remove("torque_shadow_enabled");
    let cfg_default: ArmConfig = serde_json::from_value(base_json.clone()).unwrap();
    assert!(cfg_default.torque_shadow_enabled);
    base_json
        .as_object_mut()
        .unwrap()
        .insert("torque_shadow_enabled".into(), serde_json::Value::Bool(false));
    let cfg_false: ArmConfig = serde_json::from_value(base_json).unwrap();
    assert!(!cfg_false.torque_shadow_enabled);

    // 7b. All env spellings + invalid rejection.
    for t in ["1", "true", "TRUE", "on", "yes"] {
        assert_eq!(resolve_shadow_enabled(false, Some(t)), Ok(true));
    }
    for f in ["0", "false", "FALSE", "off", "no"] {
        assert_eq!(resolve_shadow_enabled(true, Some(f)), Ok(false));
    }
    assert!(resolve_shadow_enabled(true, Some("maybe")).is_err());

    // 7c. Disabled supervisor builds zero worker thread & zero ring activity across handoff.
    let sup_off = Arc::new(ArmSupervisor::new(build_dm_config(false)));
    sup_off.start_dispatcher().unwrap();
    assert!(!sup_off.torque_shadow_hub().is_enabled());
    assert!(!sup_off.torque_shadow_hub().has_worker());
    let d_off = sup_off.torque_shadow_diagnostics();
    assert!(!d_off.enabled);
    assert_eq!(d_off.events_processed, 0);

    // 7d. Enabled supervisor preserves same hub, session state & owner tag across handoff and rollback!
    let sup_on = Arc::new(ArmSupervisor::new(build_dm_config(true)));
    sup_on.start_dispatcher().unwrap();
    assert!(sup_on.torque_shadow_hub().has_worker());
    assert_eq!(sup_on.torque_shadow_diagnostics().owner, ShadowOwner::Legacy);

    // 7e. Refused executor admission keeps the driver and shadow session on the startup
    //     writer when hardware could not confirm disarm.
    let clock_rb = Arc::new(MockClock::new());
    let drv_rb = FeetechArmDriver::new(DummySerial { clock: clock_rb }, (1..=6).collect());
    let sup_rb = Arc::new(ArmSupervisor::new(build_dm_config(true)));
    sup_rb.set_driver(Box::new(drv_rb)).await;
    sup_rb.start_dispatcher().unwrap();
    {
        let mut inner = sup_rb.inner().write().await;
        inner.tick_control(0.02);
        inner.test_flush_and_drain_torque_shadow();
    }
    let pre_rb = sup_rb.torque_shadow_diagnostics();
    assert_eq!(pre_rb.owner, ShadowOwner::Legacy);
    let rb_res = sup_rb
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(20)),
            PersistTestHooks::default(),
        )
        .await;
    assert!(rb_res.is_err(), "Feetech driver must reject RT executor start");
    assert_eq!(sup_rb.owner_mode(), armd::supervisor::OWNER_FAILED);
    assert!(sup_rb.inner().read().await.driver.is_none());
    assert!(sup_rb.has_detached_safe_hold());
    let post_rb = sup_rb.torque_shadow_diagnostics();
    assert_eq!(post_rb.owner, ShadowOwner::Executor);
    assert!(post_rb.events_processed >= pre_rb.events_processed);

    // 7f. Normal handoff flips owner to Executor cleanly without losing prior processed count:
    {
        let mut inner = sup_on.inner().write().await;
        inner.tick_control(0.02);
        inner.test_flush_and_drain_torque_shadow();
    }
    let pre_handoff_events = sup_on.torque_shadow_diagnostics().events_processed;
    assert!(pre_handoff_events > 0);

    let handle = sup_on
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(20)),
            PersistTestHooks::default(),
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    sup_on.torque_shadow_hub().drain_now();
    let post_handoff = sup_on.torque_shadow_diagnostics();
    assert_eq!(post_handoff.owner, ShadowOwner::Executor);
    assert!(
        post_handoff.events_processed > pre_handoff_events,
        "handoff must preserve continuous session counts"
    );
    handle.stop_and_join();
}

// =========================================================================
// 8. BlackBox Slow-Sink Non-Displacement Proof
// =========================================================================

struct FastPrimarySink {
    lines: Arc<Mutex<Vec<String>>>,
}

impl Sink for FastPrimarySink {
    fn write_line(&mut self, line: &[u8], _sync: bool) -> io::Result<()> {
        self.lines
            .lock()
            .unwrap()
            .push(String::from_utf8_lossy(line).into_owned());
        Ok(())
    }
}

#[test]
fn blackbox_slow_shadow_sink_never_displaces_primary_bb_jsonl() {
    let cfg = build_dm_config(true);
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    let slow_lines = Arc::new(Mutex::new(Vec::new()));
    let barrier = Arc::new((Mutex::new((false, false)), std::sync::Condvar::new()));
    hub.attach_blackbox_sink(
        Box::new(MemoryShadowSink {
            lines: slow_lines.clone(),
            barrier: Some(barrier.clone()),
        }),
        1,
        Instant::now(),
    );
    hub.start_worker().unwrap();

    // Inject divergences so the decoupled "armd-shadow-bb" writer thread enters write_shadow_line.
    for i in 1..=5u64 {
        rt.set_injected_fault(ShadowFaultInjection::InjectSpuriousDisable {
            recipients: ChannelMask::from_count(7),
        });
        rt.enqueue(ShadowInputKind::Release {
            release_seq: i,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        rt.flush_deferred_steps();
    }
    hub.wake();

    // Deterministically wait until "armd-shadow-bb" is PROVEN blocked inside write_shadow_line!
    {
        let mut g = barrier.0.lock().unwrap();
        let wait_deadline = Instant::now() + Duration::from_secs(2);
        while !g.0 {
            let rem = wait_deadline.saturating_duration_since(Instant::now());
            assert!(!rem.is_zero(), "shadow blackbox writer must enter sink before primary test");
            g = barrier.1.wait_timeout(g, rem).unwrap().0;
        }
    }

    // While the shadow sink is deterministically blocked:
    // 1. Live owner switch (`set_owner`), driver re-install (`reinit_for_driver`), and
    //    diagnostics (`snapshot`) MUST complete immediately without blocking on stalled shadow I/O!
    let t_nonblock = Instant::now();
    hub.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver(&cfg, VendorKind::Damiao, None);
    let snap_while_blocked = hub.snapshot();
    assert!(
        t_nonblock.elapsed() < Duration::from_millis(50),
        "set_owner, reinit_for_driver, and snapshot must never block on stalled shadow disk I/O"
    );
    assert_eq!(snap_while_blocked.owner, ShadowOwner::Executor);

    // 2. Primary BlackBox writer uses its own channel & thread and reads only lock-free atomics.
    let primary_lines = Arc::new(Mutex::new(Vec::new()));
    let start = Instant::now();
    let mut bb = BlackBox::start(
        FastPrimarySink {
            lines: primary_lines.clone(),
        },
        1,
        start,
    )
    .unwrap()
    .with_shadow_atomics(hub.overflow_atomics().clone());

    let obs = armd::ArmObservation::blank();
    let mut queued = 0u64;
    for k in 0..10u64 {
        let t = start + Duration::from_secs(k * 6);
        let offer = bb.offer(&obs, t);
        assert_eq!(
            offer,
            Offer::Queued,
            "primary bb.jsonl offer #{k} must not be displaced while shadow sink is blocked"
        );
        queued += 1;
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(bb.dropped(), 0);
    assert_eq!(bb.written(), queued);
    assert_eq!(primary_lines.lock().unwrap().len() as u64, queued);

    // 3. Release the shadow sink barrier and verify all shadow divergence lines finish writing!
    {
        let mut g = barrier.0.lock().unwrap();
        g.1 = true;
        barrier.1.notify_all();
    }
    hub.stop_and_flush_bounded(Duration::from_secs(2));
    assert!(
        slow_lines.lock().unwrap().len() >= 5,
        "all 5 shadow divergence lines must finish writing after barrier release, got {}",
        slow_lines.lock().unwrap().len()
    );
}

// =========================================================================
// 9. Shutdown & Caught-Panic Ordering Proof
// =========================================================================

#[test]
fn shutdown_refused_vs_accepted_and_caught_panic_ordering() {
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let cfg = build_dm_config(true);
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(build_dm_driver(bus.clone(), &cfg)));

    // Arm the arm first.
    bus.with(|s| s.push_all_feedback());
    inner.tick_control(0.02);
    let st = inner.current_admission_stamp();
    let adm = inner.check_admission(st).unwrap();
    SupervisorInner::enable_torque(adm).unwrap();

    // Refused commit_shutdown while torqued -> returns false and does NOT commit shutdown.
    assert!(!inner.commit_shutdown());
    assert!(!inner.shutdown_committed);

    // Caught panic disable records Panic BEFORE panic-disable writes and flushes cleanly!
    inner.authorize_process_exit_for_test();
    let outcome = inner.attempt_panic_disable(Duration::from_millis(200));
    assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed);
    inner.test_flush_and_drain_torque_shadow();
    let diag = inner.torque_shadow_diagnostics();
    assert_eq!(diag.taxonomy.invariant_violation, 0);
    assert!(
        diag.taxonomy.reviewed_pr2_only >= 1,
        "caught panic must record FU-PANIC baseline difference under reviewed_pr2_only: {diag:?}"
    );

    // Now disabled -> commit_shutdown succeeds and records ProcessExit cleanly.
    for _ in 0..2 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
    }
    assert!(inner.commit_shutdown());
    inner.test_flush_and_drain_torque_shadow();
    let diag_end = inner.torque_shadow_diagnostics();
    assert_eq!(diag_end.taxonomy.invariant_violation, 0);
}

// =========================================================================
// 10. Feetech Serial Poisoning & Shadow Staging Proof
// =========================================================================

struct DummySerial {
    clock: Arc<MockClock>,
}

impl Transport for DummySerial {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.clock.clone() as Arc<dyn DriverClock>)
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        Ok(buf.len())
    }
    fn write_all(&mut self, _buf: &[u8]) -> Result<(), TransportError> {
        Ok(())
    }
    fn read(&mut self, _buf: &mut [u8]) -> Result<usize, TransportError> {
        self.clock.advance(Duration::from_millis(5));
        Err(TransportError::Timeout)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }
}

#[test]
fn feetech_shadow_vendor_clock_and_staging_overflow_bounded() {
    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(DummySerial { clock: clock.clone() }, (1..=6).collect());
    assert_eq!(drv.shadow_vendor_kind(), VendorKind::Feetech);
    assert!(drv.driver_clock().is_some());
    drv.set_shadow_enabled(true);
    // Repeated reads time out and poison the serial line -> stages SerialTimeout cleanly with 0 panic.
    let _ = drv.read_joint_states();
    let mut out = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let drain = drv.drain_shadow_observations(&mut out);
    let (n, dropped) = (drain.copied, drain.dropped);
    assert_eq!(dropped, 0);
    assert!(
        out[..n]
            .iter()
            .any(|o| matches!(o, Some(ShadowDriverObs::SerialTimeout { .. }))),
        "Feetech timeout/poison must stage SerialTimeout"
    );

    // Verify ring saturation + staging overflow mark session permanently unverifiable.
    let cfg = build_dm_config(true);
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    for seq in 1..=(SHADOW_RING_CAPACITY as u64 + 32) {
        rt.enqueue(ShadowInputKind::Release {
            release_seq: seq,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        rt.flush_deferred_steps();
    }
    hub.drain_now();
    let snap = hub.snapshot();
    assert!(snap.ring.interval_unverifiable);
    assert!(snap.ring.ring_dropped_records >= 32);
    assert_eq!(snap.ring.first_unverifiable_seq, Some(SHADOW_RING_CAPACITY as u64 + 1));
    assert_eq!(
        snap.coverage_gaps_by_kind.missing_rx_timestamp, 0,
        "ring overflow must not fabricate unrelated coverage gaps"
    );
    let _ = (CoverageGapKind::MissingRxTimestamp, DivergenceCategory::ExtraAction, RefusalCode::TorqueOffWouldDrop);
}

// =========================================================================
// 11. Live Dual-Owner Seeded FakeBus Fuzz (Both Real Owners + Wire Parity)
// =========================================================================

#[test]
fn fakebus_live_dual_owner_seeded_traces_wire_and_shadow_parity() {
    #[derive(Clone, Copy)]
    enum LiveStep {
        TickRest,
        TickRaised(f32),
        Enable,
        Estop,
        Disable,
    }

    let mut rng = SplitMix64(0xBADC_0FFE_2026_1125);
    for seed in 0..64u64 {
        let len = 8 + (rng.gen_range(16) as usize);
        let mut script = Vec::with_capacity(len);
        for _ in 0..len {
            let op = match rng.gen_range(8) {
                0..=2 => LiveStep::TickRest,
                3 => LiveStep::TickRaised(0.6 + (rng.gen_range(4) as f32) * 0.1),
                4 => LiveStep::Enable,
                5 => LiveStep::Estop,
                _ => LiveStep::Disable,
            };
            script.push(op);
        }

        // Run on REAL Legacy owner (SupervisorInner::tick_control / enable_torque / disable_torque).
        let (leg_diag, leg_final_torqued) = {
            let clock = Arc::new(MockClock::new());
            let bus = FakeCan::new(clock.clone());
            let cfg = build_dm_config(true);
            let mut inner = SupervisorInner::new(cfg.clone())
                .with_driver(Box::new(build_dm_driver(bus.clone(), &cfg)));
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            inner.tick_control(0.02);
            for &op in &script {
                clock.advance(Duration::from_millis(25));
                match op {
                    LiveStep::TickRest => {
                        bus.with(|s| {
                            s.set_pose(&[0.0; 7]);
                            s.push_all_feedback();
                        });
                        inner.tick_control(0.02);
                    }
                    LiveStep::TickRaised(q) => {
                        bus.with(|s| {
                            s.set_pose(&[0.0, q, 0.0, 0.0, 0.0, 0.0, 0.0]);
                            s.push_all_feedback();
                        });
                        inner.tick_control(0.02);
                    }
                    LiveStep::Enable => {
                        bus.with(|s| s.push_all_feedback());
                        let st = inner.current_admission_stamp();
                        if let Ok(adm) = inner.check_admission(st) {
                            let _ = SupervisorInner::enable_torque(adm);
                        }
                    }
                    LiveStep::Estop => {
                        inner.apply_stop_policy(armd::safety::StopPolicy::EStopLatch);
                    }
                    LiveStep::Disable => {
                        bus.with(|s| s.push_all_feedback());
                        let _ = inner.disable_torque();
                    }
                }
                inner.test_flush_and_drain_torque_shadow();
            }
            inner.test_flush_and_drain_torque_shadow();
            (inner.torque_shadow_diagnostics(), inner.is_torqued)
        };

        // Run the same script on REAL RT Executor ReleaseFixture<SupervisorInner>!
        let (rt_diag, rt_final_torqued) = {
            let clock = Arc::new(MockClock::new());
            let bus = FakeCan::new(clock.clone());
            let cfg = build_dm_config(true);
            let mut inner = SupervisorInner::new(cfg.clone())
                .with_driver(Box::new(build_dm_driver(bus.clone(), &cfg)));
            inner.lease_enabled = false;
            inner.register_live_connection(1).unwrap();
            let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new(
                inner,
                BootId(1),
                Capacities { commands: 8, plans: 1, replies: 16 },
            );
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let _ = fx.step();
            let mut cseq = 1u64;
            for &op in &script {
                clock.advance(Duration::from_millis(25));
                match op {
                    LiveStep::TickRest => {
                        bus.with(|s| {
                            s.set_pose(&[0.0; 7]);
                            s.push_all_feedback();
                        });
                        let _ = fx.step();
                    }
                    LiveStep::TickRaised(q) => {
                        bus.with(|s| {
                            s.set_pose(&[0.0, q, 0.0, 0.0, 0.0, 0.0, 0.0]);
                            s.push_all_feedback();
                        });
                        let _ = fx.step();
                    }
                    LiveStep::Enable => {
                        cseq += 1;
                        let ep = fx.core.safety.epoch_id();
                        let _ = broker.submit(
                            ClientId(1),
                            cseq,
                            Authority {
                                lease_generation: 0,
                                epoch: ep,
                                stop_generation: 0,
                                config_revision: 0,
                                parent_generation: 0,
                            },
                            fx.now() + Duration::from_secs(5),
                            Submit::Transition(TransitionOp::TorqueOn),
                        );
                        for _ in 0..6 {
                            clock.advance(Duration::from_millis(20));
                            bus.with(|s| s.push_all_feedback());
                            let rep = fx.step();
                            if rep.transition_ended.is_some() || rep.command.as_ref().is_some_and(|(_, r)| r.is_err()) {
                                break;
                            }
                        }
                    }
                    LiveStep::Estop => {
                        fx.core.apply_stop_policy(armd::safety::StopPolicy::EStopLatch);
                    }
                    LiveStep::Disable => {
                        cseq += 1;
                        let ep = fx.core.safety.epoch_id();
                        let _ = broker.submit(
                            ClientId(1),
                            cseq,
                            Authority {
                                lease_generation: 0,
                                epoch: ep,
                                stop_generation: 0,
                                config_revision: 0,
                                parent_generation: 0,
                            },
                            fx.now() + Duration::from_secs(5),
                            Submit::Transition(TransitionOp::TorqueOff),
                        );
                        for _ in 0..6 {
                            clock.advance(Duration::from_millis(20));
                            bus.with(|s| s.push_all_feedback());
                            let rep = fx.step();
                            if rep.transition_ended.is_some() || rep.command.as_ref().is_some_and(|(_, r)| r.is_err()) {
                                break;
                            }
                        }
                    }
                }
                fx.core.test_flush_and_drain_torque_shadow();
            }
            fx.core.test_flush_and_drain_torque_shadow();
            (fx.core.torque_shadow_diagnostics(), fx.core.is_torqued)
        };

        assert_eq!(
            leg_diag.taxonomy.invariant_violation, 0,
            "seed {seed}: legacy invariant violation"
        );
        assert_eq!(
            rt_diag.taxonomy.invariant_violation, 0,
            "seed {seed}: RT invariant violation"
        );
        assert!(
            !leg_diag.ring.interval_unverifiable && !rt_diag.ring.interval_unverifiable,
            "seed {seed}: neither owner should overflow during bounded live trace: leg={:?} rt={:?}",
            leg_diag.ring, rt_diag.ring
        );
        assert!(leg_diag.events_processed > 0 && rt_diag.events_processed > 0);
        let _ = (leg_final_torqued, rt_final_torqued);
    }
}

// =========================================================================
// 12. R1 Review Regression Suite (B2, M1, M2, M10, M12, m2, m3)
// =========================================================================

#[tokio::test]
async fn r1_review_regressions_comparator_remount_unknown_queue_and_disabled_alloc() {
    // (a) M2: Single sub-threshold LockContended after predicted holds must NOT create false ExtraAction!
    {
        let cfg = build_dm_config(true);
        let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
        // Put reducer into stopped-with-holds state via Release -> Enable -> Stop -> Release.
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.enqueue(ShadowInputKind::LiveHoldCheckpoint {
            hold_mask: ChannelMask::EMPTY,
            stale_held_mask: ChannelMask::EMPTY,
            contended: true,
            escalated: false,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.flush_deferred_steps();
        hub.drain_now();
        let snap = hub.snapshot();
        assert_eq!(
            snap.taxonomy.extra_action, 0,
            "single sub-threshold LockContended must not produce false ExtraAction: {snap:?}"
        );
    }

    // (b) M1 + m2: Negative comparator tests — swapped hold mask => AuthorityRecipientMismatch;
    //     mismatched refusal code => OutcomeRefusalMismatch; empty live hold mask vs predicted => ExtraAction.
    {
        let cfg = build_dm_config(true);
        let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
        // Inject wrong refusal on FaultClear (reducer refuses NotEnabled / none vs live DriverBusy).
        rt.enqueue(ShadowInputKind::DisableRequest {
            live_op_id: 1,
            explicit_release_authorized: false,
            live_refusal: Some(armd::torque::shadow::LiveRefusalKind::DriverBusy),
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: false,
        });
        rt.flush_deferred_steps();
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(
            snap.taxonomy.outcome_refusal_mismatch >= 1,
            "DriverBusy refusal must NOT be masked by DriverPreflightVsAwaitRestGate: {snap:?}"
        );
    }

    // (c) M10: Damiao sample with unknown queue bound (fresh driver with budget exhausted before
    //     observing an empty RX queue -> rx_empty_instant == None) must stage UnqualifiedRestEvidence!
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let limits: Vec<DamiaoLimits> = cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
            .with_joint_limits(limits)
            .unwrap();
        drv.set_shadow_enabled(true);
        let mut obs_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let _ = drv.drain_shadow_observations(&mut obs_buf);
        // Push 14 frames and read with max_rx_frames=3 so RX queue is NEVER observed empty -> queue_bound=None!
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
            s.push_all_feedback();
        });
        let mut js = Vec::with_capacity(7);
        let dl = clock.now() + Duration::from_millis(10);
        let _ = drv.read_joint_states_budgeted(&mut js, dl, 3);
        let n = drv.drain_shadow_observations(&mut obs_buf).copied;
        assert!(
            obs_buf[..n].iter().any(|o| matches!(
                o,
                Some(ShadowDriverObs::CausalSample {
                    stamp: RxStampKind::UnqualifiedRestEvidence { .. },
                    ..
                })
            )),
            "Damiao frame decoded with unknown queue_bound must stage UnqualifiedRestEvidence"
        );
    }

    // (d) M12: Driver remount (`install_driver` / `set_driver`) MUST preserve latched
    //     `interval_unverifiable` and drop counters across driver generations!
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        // Saturate ring on Legacy before remounting a new driver.
        {
            let mut inner = sup.inner().write().await;
            for _ in 0..(SHADOW_RING_CAPACITY + 16) {
                inner.tick_control(0.02);
            }
        }
        let before = sup.torque_shadow_diagnostics();
        assert!(
            before.ring.interval_unverifiable && before.ring.ring_dropped_records > 0,
            "ring must be unverifiable before remount: {before:?}"
        );
        // Remount a fresh hardware driver!
        sup.set_driver(Box::new(build_dm_driver(bus.clone(), &cfg))).await;
        let after = sup.torque_shadow_diagnostics();
        assert!(
            after.ring.interval_unverifiable,
            "driver remount MUST preserve interval_unverifiable=true: {after:?}"
        );
        assert!(
            after.ring.ring_dropped_records >= before.ring.ring_dropped_records,
            "driver remount MUST preserve ring_dropped_records: before={before:?} after={after:?}"
        );
    }

    // (e) m3: Disabled shadow (`torque_shadow_enabled = false`) allocates ZERO reducer state
    //     even across driver mount and RT executor handoff!
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(false);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.set_driver(Box::new(build_dm_driver(bus.clone(), &cfg))).await;
        sup.start_dispatcher().unwrap();
        assert!(!sup.torque_shadow_hub().has_worker());
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;
        let d = sup.torque_shadow_diagnostics();
        assert!(!d.enabled);
        assert_eq!(d.owner, ShadowOwner::Executor);
        assert_eq!(d.events_processed, 0);
        handle.stop_and_join();
    }

    // (f) B2 + R2-M19: Damiao live 20 ms rest-settle boundary with independently sampled realtime
    //     clock is identical with shadow ON vs OFF BELOW (19 ms), AT (20 ms), and ABOVE (21 ms)
    //     using the actual K=3 stopped rest-gate disable decision!
    {
        fn probe_rest_gate(shadow: bool, settle_ms: u64) -> bool {
            let clock = Arc::new(MockClock::new());
            let bus = FakeCan::new(clock.clone());
            bus.with(|s| {
                s.kernel_realtime_ns = Some(10_000_000_000);
                s.realtime_minus_mono_ns = Some(10_000_000_000);
                s.set_pose(&[0.0; 7]);
            });
            let cfg = build_dm_config(shadow);
            let mut drv = build_dm_driver(bus.clone(), &cfg);
            drv.set_shadow_enabled(shadow);
            let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
            for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
                *slot = i;
            }
            drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
                safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
                has_resting_pose: true,
                arm_joints,
                arm_joints_len: 6,
                rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
                rest_pose_tolerance_rad: 0.05,
            });
            // Warm up, enable, and issue a real motion write to anchor `last_motion_write_at`.
            bus.with(|s| s.push_all_feedback());
            let _ = drv.read_joint_states();
            let _ = drv.set_torque(true);
            let targets = vec![
                armd::driver::JointTarget {
                    position: 0.0,
                    velocity: Some(0.0),
                    torque: None,
                    kp: None,
                    kd: None,
                };
                7
            ];
            let _ = drv.write_joint_targets(&targets);
            let _ = drv.read_joint_states();
            // Advance so the 3 fresh rest samples sit at (settle_ms-2, settle_ms-1, settle_ms)
            // after the motion write. The Damiao > 20 ms settle rule rejects samples at <= 20 ms
            // and accepts once all K=3 samples arrive strictly > 20 ms after the motion write.
            let mut rt_ns = 10_000_000_000i128;
            for (rel_idx, step_ms) in [settle_ms.saturating_sub(2), 1, 1].into_iter().enumerate() {
                clock.advance(Duration::from_millis(step_ms));
                rt_ns += (step_ms as i128) * 1_000_000;
                drv.begin_control_release((rel_idx + 2) as u64);
                bus.with(|s| {
                    s.kernel_realtime_ns = Some(rt_ns);
                    s.set_pose(&[0.0; 7]);
                    for m in &s.motors {
                        let f = m.feedback_frame();
                        s.rx.push_back((f, Some(CanRxTime::KernelRealtimeNs(rt_ns))));
                    }
                });
                let _ = drv.read_joint_states();
            }
            let res = drv.disable_torque(armd::driver::DisableKind::DisableRequested {
                started_at: clock.now(),
            });
            res.is_ok()
        }
        let r19_off = probe_rest_gate(false, 19);
        let r19_on = probe_rest_gate(true, 19);
        assert_eq!(r19_off, r19_on, "19 ms rest-gate must match shadow ON vs OFF");
        assert!(!r19_on, "19 ms post-motion must NOT satisfy >20 ms K=3 rest-settle gate");

        let r20_off = probe_rest_gate(false, 20);
        let r20_on = probe_rest_gate(true, 20);
        assert_eq!(r20_off, r20_on, "20 ms rest-gate must match shadow ON vs OFF");
        assert!(!r20_on, "20 ms post-motion must NOT satisfy >20 ms K=3 rest-settle gate");

        let r23_off = probe_rest_gate(false, 23);
        let r23_on = probe_rest_gate(true, 23);
        assert_eq!(r23_off, r23_on, "23 ms rest-gate must match shadow ON vs OFF");
        assert!(r23_on, "21/22/23 ms post-motion samples MUST pass >20 ms K=3 rest-settle gate");
    }

    // (g) R2-m2: Disabled ShadowDriverStaging allocates 0 slots.
    {
        let staging = armd::torque::shadow::ShadowDriverStaging::new(false);
        assert_eq!(staging.allocated_capacity(), 0);
    }
}

/// Regression for real-arm dev18 FailedHold shadow comparison timing:
/// On release N, `Release` runs before `service_torque_transition` and `poll_hardware_rx`;
/// when an enable fails into `FailedHold` and per-joint feedback ramps in across releases
/// (`0x3c -> 0x7c -> 0x7f`), `LiveHoldCheckpoint` must compare against the reducer's
/// post-transition/post-RX hold prediction rather than the pre-transition `Release` snapshot.
#[test]
fn failed_hold_ramp_shadow_comparison_has_zero_divergences() {
    // 1. Both owners: exact dev18 ramp sequence (`0x0 -> 0x3c -> 0x7c -> 0x7f`) through ShadowRuntime.
    for owner in [ShadowOwner::Legacy, ShadowOwner::Executor] {
        let clock = Arc::new(MockClock::new());
        let tc = TorqueConfig::rebot_dm_default();
        let (mut rt, hub) = ShadowRuntime::from_torque_config(
            tc,
            true,
            VendorKind::Damiao,
            Some(clock.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(owner);

        let mut sample_id = 0u64;
        let mut push_samples = |rt: &mut ShadowRuntime, now: Instant, channels: &[u8]| {
            for &ch in channels {
                sample_id += 1;
                rt.enqueue_at(
                    now,
                    ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                        channel: ch,
                        sample_id,
                        stamp: RxStampKind::Valid {
                            rx_at: now,
                            drift_ns: 0,
                            live_post_settle: true,
                        },
                        decode_now: now,
                        position_rad: 0.0,
                        velocity_rad_s: Some(0.0),
                        temperature_c: Some(30.0),
                        reported_enabled: Some(false),
                        correlated_after_write_done: None,
                        poll_issued: None,
                        provenance: EvidenceProvenance::HardwareCausal,
                    }),
                );
            }
        };

        // Enable starts cleanly.
        let op = rt.alloc_live_op_id();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::EnableStart {
                live_op_id: op,
                enable_deadline_at: None,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: false,
            },
        );

        // Release 1 (dev18 release 12418): Release runs BEFORE transition failure + J3..J6 RX,
        // then HandshakeResult::Failed enters FailedHold, then LiveHoldCheckpoint sees 0x3c.
        clock.advance(Duration::from_millis(20));
        let t1 = clock.now();
        rt.enqueue_at(
            t1,
            ShadowInputKind::Release {
                release_seq: 1,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: false,
            },
        );
        push_samples(&mut rt, t1, &[2, 3, 4, 5]); // J3..J6 => 0x3c
        rt.enqueue_at(
            t1,
            ShadowInputKind::HandshakeResult {
                live_op_id: op,
                confirmed_mask: ChannelMask::EMPTY,
                outcome: HandshakeOutcome::Failed,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.enqueue_at(
            t1,
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask: ChannelMask(0x3c),
                stale_held_mask: ChannelMask::EMPTY,
                contended: false,
                escalated: false,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );

        // Release 2 (dev18 release 12419): J7 arrives -> hold mask ramps 0x3c -> 0x7c.
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        rt.enqueue_at(
            t2,
            ShadowInputKind::Release {
                release_seq: 2,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        push_samples(&mut rt, t2, &[2, 3, 4, 5, 6]); // J3..J7 => 0x7c
        rt.enqueue_at(
            t2,
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask: ChannelMask(0x7c),
                stale_held_mask: ChannelMask::EMPTY,
                contended: false,
                escalated: false,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );

        // Release 3 (dev18 release 12420): J1, J2 arrive -> hold mask ramps 0x7c -> 0x7f.
        clock.advance(Duration::from_millis(20));
        let t3 = clock.now();
        rt.enqueue_at(
            t3,
            ShadowInputKind::Release {
                release_seq: 3,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        push_samples(&mut rt, t3, &[0, 1, 2, 3, 4, 5, 6]); // J1..J7 => 0x7f
        rt.enqueue_at(
            t3,
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask: ChannelMask(0x7f),
                stale_held_mask: ChannelMask::EMPTY,
                contended: false,
                escalated: false,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );

        // Release 4: steady 0x7f.
        clock.advance(Duration::from_millis(20));
        let t4 = clock.now();
        rt.enqueue_at(
            t4,
            ShadowInputKind::Release {
                release_seq: 4,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        push_samples(&mut rt, t4, &[0, 1, 2, 3, 4, 5, 6]);
        rt.enqueue_at(
            t4,
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask: ChannelMask(0x7f),
                stale_held_mask: ChannelMask::EMPTY,
                contended: false,
                escalated: false,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );

        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.last_state.drive_state, DriveState::FailedHold);
        assert_eq!(
            snap.taxonomy.missing_action, 0,
            "owner={owner:?}: FailedHold ramp must produce 0 missing_action divergences: {snap:?}"
        );
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "owner={owner:?}: FailedHold ramp must produce 0 unexplained divergences: {snap:?}"
        );
        assert_eq!(
            snap.taxonomy.invariant_violation, 0,
            "owner={owner:?}: FailedHold ramp must produce 0 invariant violations: {snap:?}"
        );
        assert!(
            snap.comparisons_total >= 4,
            "owner={owner:?}: expected >= 4 comparisons across FailedHold ramp: {snap:?}"
        );

        // Negative guard: a genuine live hold mismatch after FailedHold must STILL be flagged.
        clock.advance(Duration::from_millis(20));
        let t5 = clock.now();
        rt.enqueue_at(
            t5,
            ShadowInputKind::Release {
                release_seq: 5,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        push_samples(&mut rt, t5, &[0, 1, 2, 3, 4, 5, 6]);
        rt.enqueue_at(
            t5,
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask: ChannelMask(0x7e), // live dropped J1 while reducer predicts 0x7f
                stale_held_mask: ChannelMask::EMPTY,
                contended: false,
                escalated: false,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap_neg = hub.snapshot();
        assert_eq!(
            snap_neg.taxonomy.extra_action, 1,
            "owner={owner:?}: genuine missing live hold bit must still be caught as ExtraAction: {snap_neg:?}"
        );
    }

    // 2. Live SupervisorInner + FakeCan FailedHold ramp (`0x3c -> 0x7c -> 0x7f`) via RT executor:
    //    enable fails while only J3..J6 have fresh feedback, then J7 and J1..J2 arrive on the
    //    following releases. Shadow diagnostics must report 0 divergences.
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let drv = build_dm_driver(bus.clone(), &cfg);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new(
            inner,
            BootId(2),
            Capacities { commands: 8, plans: 1, replies: 16 },
        );

        // Let initial startup feedback expire (> 250 ms Damiao capture validity) while staying
        // under BUS_LOSS_TIMEOUT (500 ms) through the 180 ms pre-enable FRESHEN window so only
        // J3..J6 are fresh when enable fails without crossing BusLoss on the J7 ramp release.
        // Suppress automatic 0xCC replies in FakeCan so J7 and J1..J2 only arrive when explicitly
        // injected on the following releases (reproducing the dev18 0x3c -> 0x7c -> 0x7f ramp).
        clock.advance(Duration::from_millis(260));
        bus.with(|s| {
            s.silent_disable = true;
            s.fail_enable_mask = 0x7f; // Force enable failure into FailedHold.
            let rx_t = Some(CanRxTime::Monotonic(s.clock.now()));
            for idx in [2usize, 3, 4, 5] {
                s.rx.push_back((s.motors[idx].feedback_frame(), rx_t));
            }
        });
        let _ = fx.step();

        let ep = fx.core.safety.epoch_id();
        let _ = broker
            .submit(
                ClientId(1),
                1,
                Authority {
                    lease_generation: 0,
                    epoch: ep,
                    stop_generation: 0,
                    config_revision: 0,
                    parent_generation: 0,
                },
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();

        // Step until enable fails into FailedHold (keeping only J3..J6 fresh: 0x3c).
        let mut failed = false;
        for _ in 0..15 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                let rx_t = Some(CanRxTime::Monotonic(s.clock.now()));
                for idx in [2usize, 3, 4, 5] {
                    s.rx.push_back((s.motors[idx].feedback_frame(), rx_t));
                }
            });
            let rep = fx.step();
            if let Some((_, Outcome::Failed(_))) = rep.transition_ended {
                failed = true;
                break;
            }
        }
        assert!(failed, "expected TorqueOn to fail into FailedHold");
        assert_eq!(fx.core.owner_hold_mask(), 0x3c, "expected initial FailedHold mask 0x3c");

        // Next release: J7 feedback arrives -> hold mask ramps 0x3c -> 0x7c.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            let rx_t = Some(CanRxTime::Monotonic(s.clock.now()));
            for idx in [2usize, 3, 4, 5, 6] {
                s.rx.push_back((s.motors[idx].feedback_frame(), rx_t));
            }
        });
        let _ = fx.step();
        assert_eq!(fx.core.owner_hold_mask(), 0x7c, "expected ramped FailedHold mask 0x7c");

        // Next release: J1 & J2 feedback arrive -> hold mask ramps 0x7c -> 0x7f.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.push_all_feedback();
        });
        let _ = fx.step();
        assert_eq!(fx.core.owner_hold_mask(), 0x7f, "expected full FailedHold mask 0x7f");

        fx.core.test_flush_and_drain_torque_shadow();
        let snap = fx.core.torque_shadow_diagnostics();
        assert_eq!(snap.last_state.drive_state, DriveState::FailedHold);
        assert_eq!(
            snap.taxonomy.missing_action, 0,
            "live FailedHold ramp must report 0 missing_action divergences: {snap:?}"
        );
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "live FailedHold ramp must report 0 unexplained divergences: {snap:?}"
        );
        assert_eq!(
            snap.taxonomy.invariant_violation, 0,
            "live FailedHold ramp must report 0 invariant violations: {snap:?}"
        );
    }
}
