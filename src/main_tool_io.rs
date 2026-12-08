/// External end-effector I/O runtime spawn (disabled in this release pending safety review).
fn spawn_tool_io_runtime(
    _supervisor: &Arc<ArmSupervisor>,
    backend: Option<ToolIoBackendConfig>,
    active_tool_is_suction: bool,
    _active_tool_id: &str,
) -> Option<Arc<armd::tool_io::ToolIoRuntime>> {
    if backend.is_some() || active_tool_is_suction {
        warn!("tool I/O is disabled in this release (pending safety review); electronic-sucker not started");
    }
    None
}

/// Authorize and execute tool I/O teardown after daemon shutdown finalization.
///
/// Shutdown commit (`commit_shutdown_from_cached_proof`) confirms disarm, NOT park/rest pose.
/// Venting on exit is authorized ONLY when disarm is confirmed AND independent fresh feedback
/// proves the arm is at the resting pose (`try_is_at_rest_position`); otherwise vacuum is
/// retained (keepalive disabled, no vent or stop).
async fn shutdown_tool_io_after_finalize(
    supervisor: &ArmSupervisor,
    tool_io: &mut Option<Arc<armd::tool_io::ToolIoRuntime>>,
    confirmed_disarmed: bool,
    reason: &str,
) {
    let at_verified_rest = confirmed_disarmed && supervisor.try_is_at_rest_position();
    shutdown_tool_io_runtime(tool_io, at_verified_rest, reason).await;
}

/// Vent and shut down external tool I/O on verified-rest SAFE-HOLD release or daemon exit.
///
/// When `arm_parked_safely` is `false` (shutdown did not confirm both disarm and fresh resting
/// pose), stops keepalive without venting so the controller's bounded watchdog timeout governs
/// release instead of dropping a suspended payload.
async fn shutdown_tool_io_runtime(
    tool_io: &mut Option<Arc<armd::tool_io::ToolIoRuntime>>,
    arm_parked_safely: bool,
    reason: &str,
) {
    let Some(rt) = tool_io.take() else { return };
    let ee = rt.handle();
    if ee.state().is_holding_output() {
        if arm_parked_safely {
            info!("Releasing suction end-effector (vent pulse) after {reason}");
            if let Err(e) = rt.release_all_and_wait_vent(rt.config().vent_ms).await {
                warn!("Suction release after {reason} failed ({e}); issuing emergency_cut fallback");
                let _ = ee.emergency_cut().await;
            }
        } else {
            ee.set_keepalive_enabled(false);
            warn!("Shutdown did not verify both disarm and fresh rest pose while suction active ({reason}); retaining vacuum and disabling keepalive before exit");
        }
    }
    rt.shutdown().await;
}

#[cfg(test)]
mod tool_io_cli_tests {
    use super::*;

    fn applied_electronic_sucker_config() -> ArmConfig {
        let pack_path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
        );
        apply_cli_tool_with_env(ArmConfig::rebot_dm(), Some(pack_path), None).unwrap()
    }

    #[test]
    fn cli_tool_url_parses_and_rejects_empty() {
        let cli = parse_cli_args_from([
            "--tool",
            "kits/recamera-b601dm/tools/electronic-sucker/tool.json",
            "--tool-url",
            "ws://10.8.0.137/ws",
        ])
        .unwrap();
        assert_eq!(
            cli.tool.as_deref(),
            Some("kits/recamera-b601dm/tools/electronic-sucker/tool.json")
        );
        assert_eq!(cli.tool_url.as_deref(), Some("ws://10.8.0.137/ws"));
        assert!(parse_cli_args_from(["--tool-url"]).is_err());
        assert!(parse_cli_args_from(["--tool-url", "   "]).is_err());
    }

    #[test]
    fn tool_url_rejected_for_stock_jaw_gripper() {
        let stock = ArmConfig::rebot_dm();
        assert!(resolve_tool_io_config_with_env(&stock, Some("ws://10.8.0.137/ws"), None).is_err());
        assert!(resolve_tool_io_config_with_env(&stock, Some("sim://127.0.0.1:8090"), None).is_err());
    }

    #[test]
    fn leftover_env_tool_url_ignored_on_stock_config_while_explicit_cli_flag_fails() {
        let stock = ArmConfig::rebot_dm();
        assert_eq!(
            resolve_tool_io_config_with_env(&stock, None, Some("ws://10.8.0.137/ws")),
            Ok(None),
            "leftover exported ARMD_TOOL_URL must be ignored on stock config"
        );
        assert_eq!(
            resolve_tool_io_config_with_env(&stock, None, Some("sim://127.0.0.1:8090")),
            Ok(None),
            "leftover exported sim:// ARMD_TOOL_URL must be ignored on stock config"
        );
        assert!(resolve_tool_io_config_with_env(&stock, Some("ws://10.8.0.137/ws"), None).is_err());
        let doc = include_str!("../docs/agent_action_api.md");
        assert!(
            !doc.contains("`ws://` / `wss://`"),
            "agent_action_api.md must not document unsupported wss:// scheme"
        );
        let init_script = include_str!("../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");
        assert!(
            init_script.contains("unset ARMD_TOOL_URL"),
            "K92rebot-teleop must ignore/unset leftover ARMD_TOOL_URL when no tool is configured"
        );
    }

    #[test]
    fn shipped_electronic_sucker_pack_applies_without_jaw_policy() {
        let applied = applied_electronic_sucker_config();
        assert_eq!(applied.active_tool.id, "electronic_sucker");
        assert_eq!(applied.active_tool.kind, "suction");
        assert!(applied.gripper_policy.is_none());
        assert!(applied.damiao_gripper.is_none());
        // Suction preserves baseline GraspSetup for depth measurement & calibration.
        assert!(applied.grasp.is_some());
        assert!(!applied.dynamics_qualified);
        assert!(applied.active_tool.commissioning_required);
    }

    #[test]
    fn tool_url_dispatches_electronic_sucker_and_bare_ip() {
        let applied = applied_electronic_sucker_config();
        match resolve_tool_io_config_with_env(&applied, Some("ws://10.8.0.137/ws"), None)
            .unwrap()
            .expect("ws url must resolve")
        {
            ToolIoBackendConfig::ElectronicSucker(cfg) => {
                assert_eq!(cfg.host, "10.8.0.137");
                assert_eq!(cfg.control_ws_url(false), "ws://10.8.0.137/ws?role=control");
            }
            other => panic!("expected ElectronicSucker backend, got {other:?}"),
        }
        match resolve_tool_io_config_with_env(&applied, Some("10.8.0.137"), None)
            .unwrap()
            .expect("bare IP must resolve")
        {
            ToolIoBackendConfig::ElectronicSucker(cfg) => {
                assert_eq!(cfg.host, "10.8.0.137");
                assert_eq!(cfg.port, 80);
            }
            other => panic!("expected ElectronicSucker backend, got {other:?}"),
        }
        match resolve_tool_io_config_with_env(&applied, Some("10.8.0.137:8080"), None)
            .unwrap()
            .expect("bare IP:port must resolve")
        {
            ToolIoBackendConfig::ElectronicSucker(cfg) => {
                assert_eq!(cfg.host, "10.8.0.137");
                assert_eq!(cfg.port, 8080);
            }
            other => panic!("expected ElectronicSucker backend, got {other:?}"),
        }
        assert!(resolve_tool_io_config_with_env(&applied, Some("http://10.8.0.137"), None).is_err());
    }

    #[test]
    fn tool_url_dispatches_sim_io_backend() {
        let applied = applied_electronic_sucker_config();
        match resolve_tool_io_config_with_env(&applied, Some("sim://127.0.0.1:8090"), None)
            .unwrap()
            .expect("sim:// url must resolve")
        {
            ToolIoBackendConfig::SimIo(cfg) => {
                assert_eq!(cfg.io_url, "http://127.0.0.1:8090/sim/io");
            }
            other => panic!("expected SimIo backend, got {other:?}"),
        }
    }

    struct ShutdownMockSuction {
        state_tx: tokio::sync::watch::Sender<armd::tool_io::EndEffectorIoState>,
        keepalive: std::sync::atomic::AtomicBool,
        calls: std::sync::Mutex<Vec<String>>,
    }

    impl ShutdownMockSuction {
        fn holding() -> Arc<Self> {
            let mut st = armd::tool_io::EndEffectorIoState::disconnected("suction");
            st.link = armd::tool_io::EndEffectorLinkState::Ready;
            st.vacuum = true;
            st.actuating_mask = 0b11;
            let (state_tx, _) = tokio::sync::watch::channel(st);
            Arc::new(Self {
                state_tx,
                keepalive: std::sync::atomic::AtomicBool::new(true),
                calls: std::sync::Mutex::new(Vec::new()),
            })
        }

        fn calls(&self) -> Vec<String> {
            self.calls.lock().unwrap().clone()
        }

        fn keepalive(&self) -> bool {
            self.keepalive.load(Ordering::Acquire)
        }
    }

    impl armd::tool_io::EndEffectorIo for ShutdownMockSuction {
        fn kind(&self) -> &'static str { "suction" }
        fn state_watch(&self) -> tokio::sync::watch::Receiver<armd::tool_io::EndEffectorIoState> {
            self.state_tx.subscribe()
        }
        fn engage(&self, zone: armd::tool_io::EndEffectorZone, hold_ms: Option<u32>) -> armd::tool_io::BoxFuture<'_, Result<(), armd::tool_io::EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push(format!("engage:{zone:?}:{hold_ms:?}"));
                Ok(())
            })
        }
        fn release(&self, zone: armd::tool_io::EndEffectorZone, vent_ms: Option<u32>) -> armd::tool_io::BoxFuture<'_, Result<(), armd::tool_io::EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push(format!("release:{zone:?}:{vent_ms:?}"));
                self.state_tx.send_modify(|s| {
                    s.vacuum = false;
                    s.actuating_mask = 0;
                    s.venting_mask = 0b11;
                });
                Ok(())
            })
        }
        fn emergency_cut(&self) -> armd::tool_io::BoxFuture<'_, Result<(), armd::tool_io::EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push("emergency_cut".into());
                Ok(())
            })
        }
        fn takeover(&self) -> armd::tool_io::BoxFuture<'_, Result<(), armd::tool_io::EndEffectorError>> {
            Box::pin(async { Ok(()) })
        }
        fn set_keepalive_enabled(&self, enabled: bool) {
            self.keepalive.store(enabled, Ordering::Release);
        }
        fn shutdown(&self) -> armd::tool_io::BoxFuture<'_, ()> {
            Box::pin(async {})
        }
    }

    #[tokio::test]
    async fn shutdown_vent_requires_fresh_rest_evidence_in_addition_to_confirmed_disarm() {
        let cfg = applied_electronic_sucker_config();
        let io_cfg = armd::tool_io::ToolIoSafetyConfig {
            vent_ms: 10,
            ..Default::default()
        };

        // 1. Confirmed disarm (finalize_shutdown -> Ok(())) while arm is AWAY from rest:
        //    MUST NOT vent; must retain vacuum (no release / no emergency_cut, keepalive disabled).
        {
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            {
                let mut inner = sup.inner().write().await;
                inner.measured_positions[0] = 0.5;
                inner.commanded_positions = inner.measured_positions.clone();
                inner.target_positions = inner.measured_positions.clone();
            }
            let handle = sup
                .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .unwrap();
            let deadline = std::time::Instant::now() + Duration::from_secs(2);
            while sup.hub().latest().is_none() {
                assert!(std::time::Instant::now() < deadline);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            let mut detached_sig = false;
            assert!(
                sup.request_daemon_shutdown_until(
                    std::time::Instant::now() + Duration::from_secs(2),
                    &mut detached_sig,
                )
                .await
                .unwrap()
            );
            let mut server = tokio::spawn(async { Ok(()) });
            let shutdown_res = finalize_shutdown(&sup, &mut server, Some(handle), None).await;
            assert!(shutdown_res.is_ok(), "disarmed off-rest shutdown still commits: {shutdown_res:?}");
            assert!(!sup.try_is_at_rest_position(), "off-rest arm must not pass rest check");

            let mock = ShutdownMockSuction::holding();
            let mut tool_io = Some(armd::tool_io::ToolIoRuntime::new(mock.clone(), io_cfg));
            shutdown_tool_io_after_finalize(&sup, &mut tool_io, shutdown_res.is_ok(), "safe shutdown park").await;
            assert!(
                mock.calls().is_empty(),
                "shutdown success away from rest must NOT vent vacuum: {:?}",
                mock.calls()
            );
            assert!(!mock.keepalive());
        }

        // 2. Confirmed disarm at rest with STALE feedback -> MUST NOT vent.
        {
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let handle = sup
                .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .unwrap();
            let deadline = std::time::Instant::now() + Duration::from_secs(2);
            while sup.hub().latest().is_none() {
                assert!(std::time::Instant::now() < deadline);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            let mut detached_sig = false;
            assert!(
                sup.request_daemon_shutdown_until(
                    std::time::Instant::now() + Duration::from_secs(2),
                    &mut detached_sig,
                )
                .await
                .unwrap()
            );
            let mut server = tokio::spawn(async { Ok(()) });
            let shutdown_res = finalize_shutdown(&sup, &mut server, Some(handle), None).await;
            assert!(shutdown_res.is_ok());
            tokio::time::sleep(Duration::from_millis(120)).await;
            assert!(!sup.try_is_at_rest_position(), "stale feedback must not prove rest");

            let mock = ShutdownMockSuction::holding();
            let mut tool_io = Some(armd::tool_io::ToolIoRuntime::new(mock.clone(), io_cfg));
            shutdown_tool_io_after_finalize(&sup, &mut tool_io, shutdown_res.is_ok(), "safe shutdown park").await;
            assert!(
                mock.calls().is_empty(),
                "shutdown with stale feedback must NOT vent vacuum: {:?}",
                mock.calls()
            );
            assert!(!mock.keepalive());
        }

        // 3. Confirmed disarm at rest with FRESH feedback -> MUST vent.
        {
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let handle = sup
                .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .unwrap();
            let deadline = std::time::Instant::now() + Duration::from_secs(2);
            while sup.hub().latest().is_none() {
                assert!(std::time::Instant::now() < deadline);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            let mut detached_sig = false;
            assert!(
                sup.request_daemon_shutdown_until(
                    std::time::Instant::now() + Duration::from_secs(2),
                    &mut detached_sig,
                )
                .await
                .unwrap()
            );
            let mut server = tokio::spawn(async { Ok(()) });
            let shutdown_res = finalize_shutdown(&sup, &mut server, Some(handle), None).await;
            assert!(shutdown_res.is_ok());

            let mock = ShutdownMockSuction::holding();
            let mut tool_io = Some(armd::tool_io::ToolIoRuntime::new(mock.clone(), io_cfg));
            shutdown_tool_io_after_finalize(&sup, &mut tool_io, shutdown_res.is_ok(), "safe shutdown park").await;
            assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
        }

        // 4. Unconfirmed disarm even at fresh rest -> MUST NOT vent.
        {
            let sup = Arc::new(ArmSupervisor::new(cfg));
            let handle = sup
                .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .unwrap();
            let deadline = std::time::Instant::now() + Duration::from_secs(2);
            while sup.hub().latest().is_none() {
                assert!(std::time::Instant::now() < deadline);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            let mock = ShutdownMockSuction::holding();
            let mut tool_io = Some(armd::tool_io::ToolIoRuntime::new(mock.clone(), io_cfg));
            shutdown_tool_io_after_finalize(&sup, &mut tool_io, false, "safe shutdown park").await;
            handle.stop_and_join();
            assert!(mock.calls().is_empty(), "unconfirmed disarm must NOT vent");
            assert!(!mock.keepalive());
        }
    }

    #[derive(Clone, Default)]
    struct TestLogCapture(Arc<std::sync::Mutex<Vec<u8>>>);

    struct TestLogWriter(Arc<std::sync::Mutex<Vec<u8>>>);

    impl std::io::Write for TestLogWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for TestLogCapture {
        type Writer = TestLogWriter;
        fn make_writer(&'a self) -> Self::Writer {
            TestLogWriter(Arc::clone(&self.0))
        }
    }

    #[test]
    fn spawn_tool_io_runtime_is_disabled_for_suction_and_silent_for_stock() {
        const DISABLED_WARN: &str =
            "tool I/O is disabled in this release (pending safety review); electronic-sucker not started";

        let capture = TestLogCapture::default();
        let subscriber = tracing_subscriber::fmt()
            .with_max_level(tracing::Level::WARN)
            .with_writer(capture.clone())
            .with_ansi(false)
            .finish();

        tracing::subscriber::with_default(subscriber, || {
            // Stock config: returns None, leaves tool_io unattached, logs no warning.
            let stock_sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
            assert!(spawn_tool_io_runtime(&stock_sup, None, false, "default").is_none());
            assert!(stock_sup.tool_io().is_none());
            assert!(
                capture.0.lock().unwrap().is_empty(),
                "stock config must not log a tool_io warning"
            );

            // Configured suction tool without backend and with both backend variants:
            // returns None, never attaches tool_io, never panics/aborts (even without a Tokio runtime),
            // and logs the disabled warning once per call.
            let suction_cfg = applied_electronic_sucker_config();
            let suction_sup = Arc::new(ArmSupervisor::new(suction_cfg.clone()));

            assert!(spawn_tool_io_runtime(&suction_sup, None, true, "electronic_sucker").is_none());
            assert!(suction_sup.tool_io().is_none());

            let es_backend = resolve_tool_io_config_with_env(
                &suction_cfg,
                Some("ws://10.8.0.137/ws"),
                None,
            )
            .unwrap();
            assert!(es_backend.is_some());
            assert!(
                spawn_tool_io_runtime(&suction_sup, es_backend, true, "electronic_sucker")
                    .is_none()
            );
            assert!(suction_sup.tool_io().is_none());

            let sim_backend = resolve_tool_io_config_with_env(
                &suction_cfg,
                Some("sim://127.0.0.1:8090"),
                None,
            )
            .unwrap();
            assert!(sim_backend.is_some());
            assert!(
                spawn_tool_io_runtime(&suction_sup, sim_backend, true, "electronic_sucker")
                    .is_none()
            );
            assert!(suction_sup.tool_io().is_none());
        });

        let logs = String::from_utf8(capture.0.lock().unwrap().clone()).unwrap();
        assert_eq!(
            logs.matches(DISABLED_WARN).count(),
            3,
            "expected one disabled warning per suction/backend call, got logs:\n{logs}"
        );
    }
}
