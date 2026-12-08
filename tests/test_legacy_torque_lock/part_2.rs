
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_torque_off_cannot_clobber_active_protective_disable() {
    let bus = WallClockDelayedBus::new();
    let (addr, sup, stop_flag, _) = spawn_legacy_rig(bus.clone(), false).await;
    let (mut ws, gen) = common::controller(addr).await;

    // Arm, then trigger a thermal protective disable while disable TX returns WouldBlock so
    // `active_disable_kind = Some(DisableProtective { Thermal })` and `disable_pending = true`
    // remain armed without a `torque_transition` (the exact Blocker 3 window).
    {
        let mut inner = sup.inner().write().await;
        let stamp = inner.current_admission_stamp();
        inner
            .check_admission(stamp)
            .and_then(armd::SupervisorInner::enable_torque)
            .unwrap();
        for _ in 0..4 {
            inner.tick_control(0.02);
        }
        bus.with(|s| s.fail_disable_tx = true);
        inner.apply_stop_policy(armd::StopPolicy::ThermalTrip);
        bus.with(|s| s.fail_disable_tx = false);
        assert!(
            inner.disable_pending,
            "failed ThermalTrip TX must leave protective disable_pending armed"
        );
    }
    let ep = sup.get_observation().await.epoch_id;
    let reply = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": false})).await;
    stop_flag.store(true, Ordering::Relaxed);

    assert_eq!(
        reply["type"], "command_reject",
        "WS torque-off must not replace active protective disable: {reply}"
    );
    // Verify the active protective disable was NOT replaced or cleared.
    let inner = sup.inner().read().await;
    assert!(
        inner.disable_pending,
        "protective disable work must remain active and unreplaced"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_real_socket_deadline_cleans_up_enable_and_detaches_dispatched_disable() {
    // Subcase 1 (R2 Major 1 + Major 5): Real WebSocket `/api/v1/torque {"enable": true}` over
    // TCP with a 120 ms deadline override and paused ticker -> serialized JSON `command_reject`
    // has `code == "DEADLINE_EXPIRED"` AND Damiao's `torque_hs` is cancelled so holds succeed.
    {
        let bus = WallClockDelayedBus::new();
        bus.with(|s| s.push_all_feedback());
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let sup = Arc::new(
            ArmSupervisor::new(ArmConfig {
                lease_timeout_ms: 5_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(dm)),
        );
        sup.set_legacy_torque_deadline_for_test(Some(Duration::from_millis(120)));
        sup.control_tick(0.02).await;

        let router = create_router(sup.clone(), OperatorAuth::disabled());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });

        let (mut ws, gen) = common::controller(addr).await;
        // Withhold motor 3 longer than our 120 ms WS deadline, and keep control loop paused.
        bus.with(|s| s.motors[2].enable_reply_delay = Duration::from_millis(450));
        let ep = sup.get_observation().await.epoch_id;
        let reply = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;

        assert_eq!(reply["type"], "command_reject", "{reply}");
        assert_eq!(
            reply["code"], "DEADLINE_EXPIRED",
            "real WS socket must serialize DEADLINE_EXPIRED on stalled enable: {reply}"
        );
        let mut inner = sup.inner().write().await;
        assert!(!inner.torque_transition_pending(), "enable transition must be cleaned up");
        assert!(
            !inner
                .driver
                .as_ref()
                .unwrap()
                .read()
                .unwrap()
                .torque_transition_pending(),
            "Damiao driver torque_hs must be cancelled on real WS deadline"
        );
        inner.tick_control(0.02);
    }

    // Subcase 2: Real WebSocket `/api/v1/torque {"enable": false}` over TCP with 120 ms deadline
    // during partially dispatched disable -> JSON `DEADLINE_EXPIRED`, disable stays Detached,
    // and resuming control ticks completes hardware torque-off.
    {
        let bus = WallClockDelayedBus::new();
        bus.with(|s| s.push_all_feedback());
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let sup = Arc::new(
            ArmSupervisor::new(ArmConfig {
                lease_timeout_ms: 5_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(dm)),
        );
        sup.set_legacy_torque_deadline_for_test(Some(Duration::from_millis(75)));
        {
            let mut inner = sup.inner().write().await;
            let stamp = inner.current_admission_stamp();
            inner
                .check_admission(stamp)
                .and_then(armd::SupervisorInner::enable_torque)
                .unwrap();
            for _ in 0..4 {
                inner.tick_control(0.02);
            }
        }
        let router = create_router(sup.clone(), OperatorAuth::disabled());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            axum::serve(listener, router).await.unwrap();
        });

        let (mut ws, gen) = common::controller(addr).await;
        bus.with(|s| s.motors[4].disable_reply_delay = Duration::from_millis(260));
        let ep = sup.get_observation().await.epoch_id;
        let sup_bg = sup.clone();
        let tick_helper = tokio::spawn(async move {
            for _ in 0..4 {
                tokio::time::sleep(Duration::from_millis(12)).await;
                sup_bg.control_tick(0.02).await;
            }
        });
        let reply = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": false})).await;
        let _ = tick_helper.await;

        assert_eq!(reply["type"], "command_reject", "{reply}");
        assert_eq!(
            reply["code"], "DEADLINE_EXPIRED",
            "real WS socket must serialize DEADLINE_EXPIRED on delayed dispatched disable: {reply}"
        );
        assert!(
            sup.inner().read().await.torque_transition_pending(),
            "dispatched disable must remain active as Detached after real WS deadline"
        );
        tokio::time::sleep(Duration::from_millis(220)).await;
        for _ in 0..10 {
            sup.control_tick(0.02).await;
            if !sup.inner().read().await.torque_transition_pending() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let inner = sup.inner().read().await;
        assert!(!inner.torque_transition_pending());
        assert!(!inner.is_torqued);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_damiao_mid_rx_lease_expiry_emits_zero_post_expiry_enable_tx() {
    // R2 Blocker 1: If the lease expires DURING RX intake inside `poll_torque_budgeted` right
    // before Damiao's 50 ms retry `send_enable_masked`, the driver's pre-TX `enable_tx_deadline`
    // fence MUST abort with ZERO post-expiry `CMD_ENABLE` frames transmitted on the bus.
    let clock = MockClock::new();
    let bus = WallClockDelayedBus::with_clock(clock.clone());
    bus.with(|s| s.push_all_feedback());
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();
    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig {
            lease_timeout_ms: 80,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(dm)),
    );
    sup.inner()
        .write()
        .await
        .tick_control_legacy_with_clock(0.02, &mut || clock.now());
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let (mut ws, gen) = common::controller(addr).await;
    // Refresh lease timestamp right before sending WS command so slow CI scheduling between
    // controller() and send() cannot expire the 80 ms lease prior to WS admission.
    {
        let mut inner = sup.inner().write().await;
        if let Some(lease) = inner.active_lease.as_mut() {
            lease.acquired_at = Instant::now();
        }
    }
    // Motor 3 drops enable so Damiao arms its 50 ms retry timer.
    bus.with(|s| {
        s.motors[2].drop_enable = true;
        s.enable_tx_instants.clear();
    });
    let ep = sup.get_observation().await.epoch_id;
    common::send(
        &mut ws,
        json!({"type": "command", "request_id": 401, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
    )
    .await;

    // Wait for WS admission to install the pending transition and dispatch the first enable pass.
    let wait_dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < wait_dl {
        if sup.inner().read().await.torque_transition_pending() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    assert!(sup.inner().read().await.torque_transition_pending());
    // Anchor the live lease onto `clock.now()` so all subsequent enable/expiry timing is driven
    // deterministically by `MockClock` rather than host wall-clock scheduling.
    let lease_expiry = {
        let mut inner = sup.inner().write().await;
        let lease = inner.active_lease.as_mut().expect("controller holds lease");
        lease.acquired_at = clock.now();
        lease.acquired_at + Duration::from_millis(80)
    };
    // Step once immediately so the initial CMD_ENABLE wave goes out while lease is valid.
    sup.inner()
        .write()
        .await
        .tick_control_legacy_with_clock(0.02, &mut || clock.now());
    assert!(bus.enable_tx_count() > 0, "initial CMD_ENABLE wave must have been sent");

    // Advance `clock` to 55 ms after lease acquisition (past Damiao's 50 ms retry interval, still
    // 25 ms before the 80 ms lease expiry), then inject a 40 ms one-shot delay inside
    // `receive_timestamped` so the lease expires MID-RX right before `send_enable_masked` runs
    // inside `poll_torque_budgeted`!
    clock.advance(Duration::from_millis(55));
    bus.with(|s| {
        s.rx_delay_once = Duration::from_millis(40);
        s.push_all_feedback();
    });
    sup.inner()
        .write()
        .await
        .tick_control_legacy_with_clock(0.02, &mut || clock.now());

    let reply = common::next_of(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert!(
        reply["code"] == "LEASE_LOST" || reply["code"] == "NO_LEASE",
        "expected LEASE_LOST rejection when lease expired mid-RX: {reply}"
    );
    let post_expiry_tx = bus.with(|s| {
        s.enable_tx_instants
            .iter()
            .filter(|&&t| t >= lease_expiry)
            .count()
    });
    assert_eq!(
        post_expiry_tx, 0,
        "driver pre-TX authority fence must emit ZERO CMD_ENABLE frames at/after lease expiry"
    );
    assert!(
        !sup.inner().read().await.safety.state().is_operational(),
        "arm must not enter Armed after mid-RX lease expiry"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_feetech_synchronous_enable_preserves_calibration_and_safety_checks() {
    use armd::driver::FeetechArmDriver;
    use armd::protocol::feetech::{
        calculate_checksum, INST_PING, INST_SYNC_READ, INST_WRITE, REG_TORQUE_ENABLE,
    };
    use armd::transport::Transport;

    struct CheckingFeetechState {
        rx: VecDeque<u8>,
        torque_on_writes: usize,
    }

    #[derive(Clone)]
    struct CheckingFeetechTransport(Arc<Mutex<CheckingFeetechState>>);

    impl CheckingFeetechTransport {
        fn new() -> Self {
            Self(Arc::new(Mutex::new(CheckingFeetechState {
                rx: VecDeque::with_capacity(256),
                torque_on_writes: 0,
            })))
        }

        fn push_status(rx: &mut VecDeque<u8>, id: u8, params: &[u8]) {
            let len = (params.len() + 2) as u8;
            let cksum = calculate_checksum(id, len, 0, params);
            rx.push_back(0xFF);
            rx.push_back(0xFF);
            rx.push_back(id);
            rx.push_back(len);
            rx.push_back(0);
            for &b in params {
                rx.push_back(b);
            }
            rx.push_back(cksum);
        }
    }

    impl Transport for CheckingFeetechTransport {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            let mut s = self.0.lock().unwrap();
            if s.rx.is_empty() {
                return Err(TransportError::WouldBlock);
            }
            let n = buf.len().min(s.rx.len());
            for slot in buf.iter_mut().take(n) {
                *slot = s.rx.pop_front().unwrap();
            }
            Ok(n)
        }

        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            let mut s = self.0.lock().unwrap();
            if buf.len() >= 6 && buf[0] == 0xFF && buf[1] == 0xFF {
                let id = buf[2];
                let inst = buf[4];
                match inst {
                    INST_PING => Self::push_status(&mut s.rx, id, &[]),
                    INST_SYNC_READ => {
                        let data_len = buf.get(6).copied().unwrap_or(8) as usize;
                        let ids = &buf[7..buf.len().saturating_sub(1)];
                        for &sid in ids {
                            let mut payload = vec![0u8; data_len];
                            if data_len >= 2 {
                                payload[0] = 0x00;
                                payload[1] = 0x08;
                            }
                            if data_len >= 8 {
                                payload[6] = 74;
                                payload[7] = 25;
                            }
                            Self::push_status(&mut s.rx, sid, &payload);
                        }
                    }
                    INST_WRITE if buf.len() >= 8 && buf[5] == REG_TORQUE_ENABLE && buf[6] == 1 => {
                        s.torque_on_writes += 1;
                    }
                    _ => {}
                }
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }

        fn clears_input_buffer(&self) -> bool {
            true
        }

        fn clear_input_buffer(&mut self) {
            self.0.lock().unwrap().rx.clear();
        }
    }

    // Serial Feetech driver stays on the validated synchronous enable path: uncalibrated arm MUST
    // be refused BEFORE any `REG_TORQUE_ENABLE = 1` packet is written, and `begin_torque_budgeted(true)`
    // returns `UNSUPPORTED`.
    let transport = CheckingFeetechTransport::new();
    let mut cfg = armd::protocol::feetech::FeetechConfig::default();
    cfg.calibrated = false;
    let mut driver =
        FeetechArmDriver::new(transport.clone(), vec![1, 2, 3, 4, 5, 6]).with_config(cfg);
    driver.read_joint_states().unwrap();
    assert!(matches!(
        driver.begin_torque_budgeted(true, 6),
        Err(armd::driver::ArmDriverError::ProtocolStatic(_))
    ));

    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::default()
        })
        .with_driver(Box::new(driver)),
    );
    sup.control_tick(0.02).await;

    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let (mut ws, gen) = common::controller(addr).await;
    let ep = sup.get_observation().await.epoch_id;
    let reply = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;

    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], "CLEAR_FAULT_REJECTED", "{reply}");
    assert!(
        reply["message"].as_str().unwrap_or("").contains("uncalibrated"),
        "expected uncalibrated refusal detail: {reply}"
    );
    assert_eq!(
        transport.0.lock().unwrap().torque_on_writes,
        0,
        "uncalibrated Feetech arm must emit ZERO torque-on writes"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rest_torque_endpoint_preserves_409_lease_rejection_without_write_guard() {
    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    let bus = WallClockDelayedBus::new();
    let (addr, sup, stop_flag, _) = spawn_legacy_rig(bus.clone(), true).await;
    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. Without a controller lease -> 409 LEASE_REQUIRED (no write guard hold).
    sup.inner().set_hold_history_enabled(true);
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/torque")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"enable":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::CONFLICT);
    let body = axum::body::to_bytes(resp.into_body(), 4096).await.unwrap();
    let json_no_lease: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(json_no_lease["code"], "LEASE_REQUIRED", "{json_no_lease}");

    // 2. With an active WS controller lease -> 409 LEASE_ACTIVE.
    let (_ws, _gen) = common::controller(addr).await;
    let resp2 = app
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/torque")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"enable":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp2.status(), StatusCode::CONFLICT);
    let body2 = axum::body::to_bytes(resp2.into_body(), 4096).await.unwrap();
    let json_with_lease: serde_json::Value = serde_json::from_slice(&body2).unwrap();
    assert_eq!(json_with_lease["code"], "LEASE_ACTIVE", "{json_with_lease}");
    let holds = sup.inner().take_hold_history();
    sup.inner().set_hold_history_enabled(false);
    stop_flag.store(true, Ordering::Relaxed);
    assert!(
        holds.iter().all(|h| h.command != Some("/api/v1/torque")),
        "REST /api/v1/torque rejection must never enter the torque write guard"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_contended_estop_and_lease_revocation_never_stall_and_drain_cancelling() {
    // Subcase 1 (R3 B3): E-stop arriving while driver mutex is contended during pending enable
    // MUST NOT block on `d.lock()`, latches EStop immediately, retains `DetachedCancel`, and
    // drains `drv.abort_enable()` with ZERO enable TX once contention clears.
    {
        let bus = WallClockDelayedBus::new();
        let (addr, sup, stop_flag, _) = spawn_legacy_rig(bus.clone(), false).await;
        let (mut ws, gen) = common::controller(addr).await;
        bus.with(|s| s.motors[6].drop_enable = true);
        let ep = sup.get_observation().await.epoch_id;
        common::send(
            &mut ws,
            json!({"type": "command", "request_id": 501, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        )
        .await;
        let dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < dl {
            if sup.inner().read().await.torque_transition_pending() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let tx_at_estop = {
            let mut inner = sup.inner().write().await;
            let t0 = Instant::now();
            inner.with_contended_driver_for_test(|s| {
                assert!(s.request_and_consume_estop_for_test());
            });
            let elapsed = t0.elapsed();
            assert!(
                elapsed <= Duration::from_millis(5),
                "contended E-stop must not block on driver mutex (elapsed={elapsed:?})"
            );
            assert!(
                inner.torque_transition_pending(),
                "contended E-stop must retain DetachedCancel until drv.abort_enable() runs"
            );
            bus.enable_tx_count()
        };
        let reply = common::next_of(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "{reply}");
        assert_eq!(reply["code"], "ESTOP_ACTIVE", "{reply}");

        // Next tick drains DetachedCancel with ZERO enable TX and clears Damiao torque_hs.
        sup.control_tick(0.02).await;
        stop_flag.store(true, Ordering::Relaxed);
        assert_eq!(bus.enable_tx_count(), tx_at_estop);
        let inner = sup.inner().read().await;
        assert!(!inner.torque_transition_pending());
        assert!(!inner.driver.as_ref().unwrap().read().unwrap().torque_transition_pending());
    }

    // Subcase 2 (R3 M2): Lease revocation while driver mutex is contended during pending enable
    // MUST settle LEASE_LOST, retain DetachedCancel, and drain `drv.abort_enable()` on next tick.
    {
        let bus = WallClockDelayedBus::new();
        let (addr, sup, stop_flag, _) = spawn_legacy_rig(bus.clone(), false).await;
        let (mut ws, gen) = common::controller(addr).await;
        bus.with(|s| s.motors[6].drop_enable = true);
        let ep = sup.get_observation().await.epoch_id;
        common::send(
            &mut ws,
            json!({"type": "command", "request_id": 502, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        )
        .await;
        let dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < dl {
            if sup.inner().read().await.torque_transition_pending() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let tx_at_revoke = {
            let mut inner = sup.inner().write().await;
            inner.with_contended_driver_for_test(|s| {
                let (cid, g) = {
                    let lease = s.active_lease.as_ref().expect("active lease");
                    (lease.client_id.clone(), lease.generation)
                };
                let _ = s.release_lease(&cid, g);
            });
            assert!(
                inner.torque_transition_pending(),
                "contended lease revocation must retain DetachedCancel until drv.abort_enable() runs"
            );
            bus.enable_tx_count()
        };
        let reply = common::next_of(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "{reply}");
        assert!(
            reply["code"] == "LEASE_LOST" || reply["code"] == "NO_LEASE",
            "{reply}"
        );
        sup.control_tick(0.02).await;
        stop_flag.store(true, Ordering::Relaxed);
        assert_eq!(bus.enable_tx_count(), tx_at_revoke);
        let inner = sup.inner().read().await;
        assert!(!inner.torque_transition_pending());
        assert!(!inner.driver.as_ref().unwrap().read().unwrap().torque_transition_pending());
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_disable_transport_error_preserves_clear_fault_rejected_wire_code() {
    // R2 Major 4 + R3 Major 9: Legacy WS torque-off transport failure must preserve exact
    // `CLEAR_FAULT_REJECTED` wire code + `"Torque disable transmission failed: "` prefix.
    let bus = WallClockDelayedBus::new();
    let (addr, sup, stop_flag, ticks) = spawn_legacy_rig(bus.clone(), true).await;
    let (mut ws, gen) = common::controller(addr).await;

    // Arm cleanly first and let K=3 rest-pose samples accumulate on live 50 Hz ticks.
    let ep = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let t0 = ticks.load(Ordering::Acquire);
    while ticks.load(Ordering::Acquire) < t0 + 4 {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // Inject disable TX failure so CMD_DISABLE fails on transport.
    bus.with(|s| s.fail_disable_tx = true);
    let ep = sup.get_observation().await.epoch_id;
    let reply = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": false})).await;
    stop_flag.store(true, Ordering::Relaxed);

    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(
        reply["code"], "CLEAR_FAULT_REJECTED",
        "legacy WS disable transport failure must map to CLEAR_FAULT_REJECTED: {reply}"
    );
    let msg = reply["message"].as_str().unwrap_or("");
    assert!(
        msg.starts_with("Torque disable transmission failed: "),
        "disable transport failure reply must preserve exact base prefix: {reply}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_preflight_rejection_still_tags_torque_direction() {
    // R2 Minor 2: A syntactically valid `{"enable": false}` rejected in preflight (stale epoch)
    // must still tag its `/api/v1/torque` guard hold with `direction == Some("off")`.
    let bus = WallClockDelayedBus::new();
    let (addr, sup, stop_flag, _) = spawn_legacy_rig(bus.clone(), false).await;
    let (mut ws, gen) = common::controller(addr).await;

    let ep = sup.get_observation().await.epoch_id;
    sup.inner().set_hold_history_enabled(true);
    let reply = common::rpc(
        &mut ws,
        gen,
        ep.wrapping_add(999),
        "/api/v1/torque",
        json!({"enable": false}),
    )
    .await;
    let holds = sup.inner().take_hold_history();
    sup.inner().set_hold_history_enabled(false);
    stop_flag.store(true, Ordering::Relaxed);

    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], "EPOCH_MISMATCH", "{reply}");
    assert!(
        holds
            .iter()
            .any(|h| h.command == Some("/api/v1/torque") && h.direction == Some("off")),
        "preflight-rejected valid torque-off must still record direction='off': {holds:?}"
    );
}
