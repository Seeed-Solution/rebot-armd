/// Spawn the off-RT external end-effector I/O adapter and `BoundedRetention` safety interlock.
fn spawn_tool_io_runtime(
    supervisor: &Arc<ArmSupervisor>,
    backend: Option<ToolIoBackendConfig>,
    active_tool_is_suction: bool,
    active_tool_id: &str,
) -> Option<Arc<armd::tool_io::ToolIoRuntime>> {
    let rt = backend.map(|cfg| {
        let ee: armd::tool_io::EndEffectorHandle = match cfg {
            ToolIoBackendConfig::ElectronicSucker(es) => {
                info!(
                    "Starting Electronic-Sucker WS adapter + BoundedRetention safety interlock (off-RT) -> {}",
                    es.control_ws_url(false)
                );
                Arc::new(armd::tool_io::ElectronicSuckerWsAdapter::spawn(es))
            }
            ToolIoBackendConfig::SimIo(sim) => {
                info!(
                    "Starting MuJoCo SimIoAdapter + BoundedRetention safety interlock (off-RT) -> {}",
                    sim.io_url
                );
                Arc::new(armd::tool_io::SimIoAdapter::spawn(sim))
            }
        };
        let rt = armd::tool_io::ToolIoRuntime::new(ee, armd::tool_io::ToolIoSafetyConfig::default());
        supervisor.set_tool_io(rt.clone());
        rt.spawn_interlock(supervisor.clone());
        rt
    });
    if rt.is_none() && active_tool_is_suction {
        warn!(
            "Active tool '{}' has kind='suction' without --tool-url / ARMD_TOOL_URL; external suction controller is not attached",
            active_tool_id
        );
    }
    rt
}

/// Vent and shut down external tool I/O on verified-rest SAFE-HOLD release or daemon exit.
///
/// When `arm_parked_safely` is `false` (abnormal shutdown where the arm may not be at rest),
/// stops keepalive instead of dropping the payload immediately so the controller's bounded
/// watchdog timeout governs release.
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
            warn!("Arm shutdown returned error while suction active ({reason}); disabled keepalive before exit");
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
    fn shipped_electronic_sucker_pack_applies_without_jaw_policy() {
        let applied = applied_electronic_sucker_config();
        assert_eq!(applied.active_tool.id, "electronic_sucker");
        assert_eq!(applied.active_tool.kind, "suction");
        assert!(applied.gripper_policy.is_none());
        assert!(applied.damiao_gripper.is_none());
        assert!(applied.grasp.is_none());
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
}
