#[derive(Debug, Default)]
struct CliArgs {
    follower: Option<String>,
    follower_port: Option<String>,
    owner: Option<String>,
    port: Option<u16>,
    config: Option<String>,
    cell: Option<String>,
    cell_host: Option<String>,
    tool: Option<String>,
    tool_url: Option<String>,
    tool_info: Option<String>,
    robot: Option<String>,
    log_dir: Option<String>,
    blackbox_dir: Option<String>,
    episodes_dir: Option<String>,
    operator_pin: Option<String>,
    operator_pin_file: Option<String>,
    no_operator_auth: bool,
    feetech_qualification: bool,
    #[cfg(feature = "rt-probe")]
    rt_probe: bool,
    test_fail_executor_startup: bool,
}

fn parse_cli_args() -> Result<CliArgs, String> {
    parse_cli_args_from(std::env::args().skip(1))
}

fn parse_cli_args_from<I, S>(iter: I) -> Result<CliArgs, String>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let mut args = iter.into_iter().map(Into::into);
    let mut cli = CliArgs::default();
    while let Some(arg) = args.next() {
        if arg == "--help" || arg == "-h" {
            println!("armd - Robotic arm daemon\n\nUSAGE: armd [OPTIONS]\n\n\
                --follower <MODEL>           rebot-rs, rebot-dm, so-arm101 (Linux), fashionstar / star-arm102 (Linux, doc_based_unqualified), sim, mock (default)\n\
                                             Opt-in: so-arm100 (Linux)\n\
                --follower-port <PORT>       CAN interface, serial device, or udp://HOST:PORT for sim (default udp://127.0.0.1:47600)\n\
                --owner <OWNER>              auto (default) or executor (precedence: CLI > ARMD_RT_OWNER > arm.armd_owner > auto)\n\
                --config <JSON>              ArmConfig profile (must match follower joint count)\n\
                --cell <JSON>                Multi-arm cell topology file (rebot-cell/v1; or ARMD_CELL; off by default)\n\
                --cell-host <ID>             Local host ID inside --cell hosts map (or ARMD_CELL_HOST; default auto-identify)\n\
                --tool <JSON>                Tool pack manifest (tool.json; or ARMD_TOOL)\n\
                --tool-url <IP_OR_URL>       External end-effector URL (e.g. 10.8.0.137, ws://10.8.0.137/ws, or sim://127.0.0.1:8090; or ARMD_TOOL_URL)\n\
                --tool-info <JSON>           Validate tool.json and print single-line summary JSON to stdout\n\
                --robot <ID>                 Target robot profile for --tool-info (b601dm, so101, so100, b601rs)\n\
                --port <PORT>                HTTP / WebSocket port (default 8765)\n\
                --log-dir <DIR>              rotating log armd.log (default /userdata/rebot-teleop/logs when /userdata exists; off disables)\n\
                --blackbox-dir <DIR>         black box and boot record (default /userdata/rebot-teleop/blackbox when /userdata exists; off disables)\n\
                --episodes-dir <DIR>         episode store (teach v1) (default /userdata/rebot-teleop/episodes when /userdata exists, else ./data/episodes; off disables recording and replay)\n\
                --operator-pin <PIN>         operator unlock PIN (or ARMD_OPERATOR_PIN; enforces operator auth)\n\
                --operator-pin-file <PATH>   path to write generated PIN with 0600 permissions (or ARMD_OPERATOR_PIN_FILE; default /userdata/rebot-teleop/operator.pin)\n\
                --no-operator-auth           disable operator auth (unsafe on real hardware; mock/sim default is disabled)\n\
                --feetech-qualification     enable SO-ARM100 startup checks on Linux (or ARMD_FEETECH_QUALIFICATION=1)\n\
                                             Both options are no-ops for SO-ARM101, which always uses the startup checks\n\
                --rt-probe                  enable measurement-only RT release probe (rt-probe feature builds only; default off)\n\
                --test-fail-executor-startup ATTENDED TEST ONLY: fail the RT executor's control-thread spawn before locking or opening the hardware device (rebot-dm with owner executor only; never in a service config)\n\
                --help                       Print help\n\n\
                Leader-following is not implemented. Hardware failures never fall back to mock.");
            std::process::exit(0);
        }
        if arg == "--leader" || arg == "--leader-port" {
            return Err(
                "Leader-following is not implemented; refusing to start a simulated leader".into(),
            );
        }
        if arg == "--test-fail-executor-startup" {
            cli.test_fail_executor_startup = true;
            continue;
        }
        if arg == "--no-operator-auth" {
            cli.no_operator_auth = true;
            continue;
        }
        if arg == "--feetech-qualification" {
            cli.feetech_qualification = true;
            continue;
        }
        #[cfg(feature = "rt-probe")]
        if arg == "--rt-probe" {
            cli.rt_probe = true;
            continue;
        }
        if !matches!(
            arg.as_str(),
            "--follower"
                | "--follower-port"
                | "--owner"
                | "--port"
                | "--config"
                | "--cell"
                | "--cell-host"
                | "--tool"
                | "--tool-url"
                | "--tool-info"
                | "--robot"
                | "--log-dir"
                | "--blackbox-dir"
                | "--episodes-dir"
                | "--operator-pin"
                | "--operator-pin-file"
        ) {
            return Err(format!("Unknown argument: {arg}"));
        }
        let value = args
            .next()
            .filter(|value| !value.starts_with("--"))
            .ok_or_else(|| format!("Missing value for {arg}"))?;
        match arg.as_str() {
            "--follower" => cli.follower = Some(value),
            "--follower-port" => cli.follower_port = Some(value),
            "--owner" => {
                if value.trim().is_empty() {
                    return Err("--owner must not be empty".into());
                }
                cli.owner = Some(value);
            }
            "--config" => cli.config = Some(value),
            "--cell" => {
                if value.trim().is_empty() {
                    return Err("--cell must not be empty".into());
                }
                cli.cell = Some(value);
            }
            "--cell-host" => {
                if value.trim().is_empty() {
                    return Err("--cell-host must not be empty".into());
                }
                cli.cell_host = Some(value);
            }
            "--tool" => {
                if value.is_empty() {
                    return Err("--tool must not be empty".into());
                }
                cli.tool = Some(value);
            }
            "--tool-url" => {
                if value.trim().is_empty() {
                    return Err("--tool-url must not be empty".into());
                }
                cli.tool_url = Some(value);
            }
            "--tool-info" => {
                if value.is_empty() {
                    return Err("--tool-info must not be empty".into());
                }
                cli.tool_info = Some(value);
            }
            "--robot" => {
                if value.is_empty() {
                    return Err("--robot must not be empty".into());
                }
                cli.robot = Some(value);
            }
            "--log-dir" => cli.log_dir = Some(value),
            "--blackbox-dir" => cli.blackbox_dir = Some(value),
            "--episodes-dir" => cli.episodes_dir = Some(value),
            "--operator-pin" => {
                if value.is_empty() {
                    return Err("--operator-pin must not be empty".into());
                }
                cli.operator_pin = Some(value);
            }
            "--operator-pin-file" => cli.operator_pin_file = Some(value),
            "--port" => {
                cli.port = Some(
                    value
                        .parse::<u16>()
                        .map_err(|_| format!("Invalid port: {value}"))?,
                )
            }
            _ => unreachable!(),
        }
    }
    Ok(cli)
}

/// `--test-fail-executor-startup` makes the RT executor's control-thread spawn fail once so the
/// daemon exits before locking or opening the hardware device. It requires follower `rebot-dm`,
/// and it logs an ERROR when armed.
fn validate_test_fail_executor_startup(
    armed: bool,
    follower: &str,
) -> Result<(), String> {
    if !armed {
        return Ok(());
    }
    if follower != "rebot-dm" {
        return Err(format!(
            "--test-fail-executor-startup is only permitted with '--follower rebot-dm' (got '--follower {follower}')"
        ));
    }
    error!(
        "--test-fail-executor-startup is ARMED: the RT executor start will fail before locking or opening the device; attended tests only, restart armd without this flag afterwards"
    );
    Ok(())
}

fn resolve_operator_auth(follower: &str, cli: &CliArgs) -> Result<OperatorAuth, String> {
    let is_mock_or_sim = matches!(follower, "mock" | "sim");
    if let Some(pin) = cli.operator_pin.as_deref() {
        if pin.is_empty() {
            return Err("--operator-pin must not be empty".into());
        }
    }
    if cli.no_operator_auth {
        if !is_mock_or_sim {
            warn!("Operator authentication disabled by --no-operator-auth");
        }
        return Ok(OperatorAuth::disabled());
    }
    let env_pin = std::env::var("ARMD_OPERATOR_PIN").ok().filter(|s| !s.is_empty());
    let configured_pin = cli.operator_pin.as_deref().or(env_pin.as_deref());
    if let Some(pin) = configured_pin {
        info!("Operator authentication enforced (configured PIN)");
        return Ok(OperatorAuth::enforced(pin, armd::auth::DEFAULT_TTL_S));
    }
    if is_mock_or_sim {
        return Ok(OperatorAuth::disabled());
    }
    let pin = armd::auth::generate_pin_6_digits()
        .map_err(|e| format!("Failed to generate operator PIN: {e}"))?;
    let pin_path = armd::auth::resolve_pin_file_path(cli.operator_pin_file.as_deref());
    armd::auth::write_pin_file_atomic(&pin_path, &pin)
        .map_err(|e| format!("Failed to write operator PIN file {}: {e}", pin_path.display()))?;
    info!("Operator authentication enforced; PIN written to {}", pin_path.display());
    Ok(OperatorAuth::enforced(pin, armd::auth::DEFAULT_TTL_S))
}

/// Called while holding the supervisor write lock so stop authority cannot race motion.
#[cfg(test)]
fn request_shutdown(inner: &mut SupervisorInner) -> bool {
    inner.request_shutdown()
}

/// Requests SCHED_FIFO 50 for the calling thread and reads the policy back
/// (`control_thread` in `GET /api/v1/diagnostics/tick`).
/// Boot record, then the black box; any failure leaves armd running without them.
fn start_blackbox(supervisor: &ArmSupervisor, cli_dir: Option<&str>, system: &armd::diagnostics::boot::SystemInfo, started: std::time::Instant) {
    use armd::diagnostics::{self, DiagnosticsState};
    let Some(dir) = diagnostics::resolve_dir(cli_dir, "ARMD_BLACKBOX_DIR", diagnostics::DEFAULT_BLACKBOX_DIR) else {
        return;
    };
    let result = diagnostics::prepare_dir(&dir)
        .and_then(|()| diagnostics::boot::record_boot(&dir, system))
        .and_then(|rec| diagnostics::blackbox::open(&dir, rec.boot, started).map(|bb| (rec, bb)));
    match result {
        Ok((rec, bb)) => {
            #[cfg(not(target_arch = "wasm32"))]
            let bb = bb.with_shadow_atomics(supervisor.torque_shadow_overflow_atomics());
            info!("Previous start: {}", diagnostics::boot::summary(&rec));
            info!("Black box recording to {} (boot {})", dir.display(), rec.boot);
            if let Err(e) = diagnostics::blackbox::spawn_recorder(supervisor, bb) {
                warn!("Black box off: {e}");
                return;
            }
            // Start decoupled shadow blackbox AFTER primary recorder is live; file open happens
            // inside the `"armd-shadow-bb"` thread so shadow disk I/O never gates primary startup.
            #[cfg(not(target_arch = "wasm32"))]
            if let Err(e) = supervisor.torque_shadow_hub().attach_blackbox_dir(&dir, rec.boot, started) {
                warn!("Torque shadow blackbox {} unavailable ({e})", dir.display());
            }
            DiagnosticsState::set_global(DiagnosticsState { blackbox_dir: Some(dir), boot: rec.boot });
        }
        Err(e) => warn!("Black box directory {} unavailable ({e}); black box off", dir.display()),
    }
}

#[cfg(test)]
fn read_app_config_armd_owner_from_path(path: &std::path::Path) -> Result<Option<String>, String> {
    armd::rt_core::executor::StartupOwnerSource::read_saved(path, false)
        .map(|saved| saved.map(|(owner, _)| owner))
}

fn read_env_rt_owner_os(raw: Option<&std::ffi::OsStr>) -> Result<Option<String>, String> {
    let Some(os) = raw else {
        return Ok(None);
    };
    let Some(s) = os.to_str() else {
        return Err(
            "ARMD_RT_OWNER must be valid UTF-8 ('auto' or 'executor')".into(),
        );
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        Ok(None)
    } else {
        Ok(Some(trimmed.to_string()))
    }
}

fn resolve_serial_port(requested: Option<&str>) -> String {
    if let Some(p) = requested {
        return p.to_string();
    }
    let probes = ["/dev/ttySC0", "/dev/ttyACM0", "/dev/ttyUSB0"];
    for p in probes {
        if std::path::Path::new(p).exists() {
            return p.to_string();
        }
    }
    "/dev/ttySC0".to_string()
}

#[cfg(test)]
fn resolve_follower_config(follower: &str, config_path: Option<&str>) -> Result<ArmConfig, String> {
    resolve_follower_config_with_path(follower, config_path).map(|(cfg, _)| cfg)
}

#[test]
fn rebot_dm_startup_requires_explicit_timeout_counts() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("profile.json");
    let mut profile = serde_json::to_value(ArmConfig::rebot_dm()).unwrap();
    let mut resolve = |expected, axis| {
        if let Some(expected) = expected {
            profile["expected_timeout_counts"] = expected;
        } else {
            profile.as_object_mut().unwrap().remove("expected_timeout_counts");
        }
        std::fs::write(&path, serde_json::to_vec(&profile).unwrap()).unwrap();
        let err = resolve_follower_config("rebot-dm", path.to_str()).unwrap_err();
        assert!(err.contains("expected_timeout_counts") && err.contains(axis), "{err}");
    };
    resolve(None, "axis 1");
    // A short list is rejected by the generic profile validation first.
    resolve(Some(serde_json::json!([2000, 2000, 2000, 2000, 2000, 2000])), "7 entries");
    resolve(Some(serde_json::json!([2000, 2000, 2000, 2000, 2000, 2000, null])), "axis 7");
    assert_eq!(
        resolve_follower_config("rebot-dm", None).unwrap().expected_timeout_counts.unwrap()[6],
        Some(0),
    );
}

fn resolve_follower_config_with_path(
    follower: &str,
    config_path: Option<&str>,
) -> Result<(ArmConfig, Option<std::path::PathBuf>), String> {
    let expected_dof = match follower {
        "rebot-dm" => Some(7),
        "rebot-rs" | "so-arm101" | "so-arm100" | "fashionstar" | "star-arm102" => Some(6),
        "sim" | "mock" => None,
        other => return Err(format!("Unknown follower model: {other}")),
    };
    let (mut config, loaded_profile_path) = if let Some(path) = config_path {
        let config = ArmConfig::from_profile_file(path)?;
        if config.kinematics.is_none() || config.workspace.is_none() {
            tracing::warn!("Profile {path} has no kinematics/workspace: the Cartesian workspace check and Cartesian actions are off");
        }
        (config, Some(std::path::PathBuf::from(path)))
    } else if follower == "rebot-rs" {
        return Err(
            "Follower 'rebot-rs' requires --config <path> (e.g. profiles/rebot_b601_rs.json); refusing to fall back to unconfigured defaults"
                .into(),
        );
    } else if matches!(follower, "fashionstar" | "star-arm102") {
        return Err(format!(
            "Follower '{follower}' requires --config <path> (e.g. profiles/star_arm102.json); refusing to fall back to unconfigured defaults"
        ));
    } else if follower == "so-arm101" || follower == "so-arm100" {
        let name = if follower == "so-arm100" { "so_arm100.json" } else { "so_arm101.json" };
        let candidates = [
            format!("/userdata/rebot-teleop/profile/{name}"),
            format!("profiles/{name}"),
            format!("/usr/share/rebot-teleop/profile/{name}"),
        ];
        if std::path::Path::new(&candidates[0]).exists() {
            if let Some(bundled) = candidates[1..].iter().find(|p| std::path::Path::new(p).exists()) {
                tracing::warn!("User profile {} overrides bundled profile {}", candidates[0], bundled);
            }
        }
        let path = candidates.iter().find(|p| std::path::Path::new(p).exists())
            .unwrap_or(&candidates[1]);
        tracing::info!("Loaded profile for {follower} from {path}");
        (ArmConfig::from_profile_file(path)?, Some(std::path::PathBuf::from(path)))
    } else if follower == "rebot-dm" || follower == "sim" {
        (ArmConfig::rebot_dm(), None)
    } else {
        (ArmConfig::default(), None)
    };
    config.validate()?;
    if expected_dof.is_some_and(|dof| config.dof != dof) {
        return Err(format!(
            "Profile DOF {} does not match {follower} hardware DOF {}",
            config.dof,
            expected_dof.unwrap()
        ));
    }
    // After the DOF check: the count list is validated against the profile DOF.
    if follower == "rebot-dm" {
        armd::driver::validate_damiao_timeout_counts(config.expected_timeout_counts.as_deref(), config.dof)?;
    }
    config.validate_step1_driver_parity(follower)?;
    config.validate_rsfs_transport_profile(follower)?;
    Ok((config, loaded_profile_path))
}

fn apply_cli_tool(config: ArmConfig, cli_tool: Option<&str>) -> Result<ArmConfig, String> {
    let env_tool = std::env::var_os("ARMD_TOOL").filter(|s| !s.is_empty());
    apply_cli_tool_with_env(config, cli_tool, env_tool.as_deref())
}

fn apply_cli_tool_with_env(
    config: ArmConfig,
    cli_tool: Option<&str>,
    env_tool: Option<&std::ffi::OsStr>,
) -> Result<ArmConfig, String> {
    let path: std::path::PathBuf = match cli_tool {
        Some(p) => std::path::PathBuf::from(p),
        None => match env_tool {
            Some(p) if !p.is_empty() => std::path::PathBuf::from(p),
            _ => return Ok(config),
        },
    };
    let pack = armd::tool::load_tool_file(&path)?;
    armd::tool::validate_reserved_stock_pack(&pack, None)?;
    let updated = armd::tool::apply_tool_overlay(&config, &pack)?;
    info!(
        "Loaded tool '{}' (digest {}, dynamics_qualified={}) from {}",
        updated.active_tool.id,
        updated.active_tool.config_digest,
        updated.dynamics_qualified,
        path.display()
    );
    Ok(updated)
}

#[allow(dead_code)]
#[derive(Debug, Clone, PartialEq, Eq)]
enum ToolIoBackendConfig {
    ElectronicSucker(armd::tool_io::ElectronicSuckerConfig),
    SimIo(armd::tool_io::SimIoConfig),
}

fn resolve_tool_io_config(
    config: &ArmConfig,
    cli_tool_url: Option<&str>,
) -> Result<Option<ToolIoBackendConfig>, String> {
    let env_url = std::env::var("ARMD_TOOL_URL")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    resolve_tool_io_config_with_env(config, cli_tool_url, env_url.as_deref())
}

fn resolve_tool_io_config_with_env(
    config: &ArmConfig,
    cli_tool_url: Option<&str>,
    env_tool_url: Option<&str>,
) -> Result<Option<ToolIoBackendConfig>, String> {
    let cli_url = cli_tool_url.map(str::trim).filter(|s| !s.is_empty());
    let env_url = env_tool_url.map(str::trim).filter(|s| !s.is_empty());
    let (url, from_cli) = match (cli_url, env_url) {
        (Some(u), _) => (u, true),
        (None, Some(u)) => (u, false),
        (None, None) => return Ok(None),
    };
    if config.active_tool.kind != "suction" {
        if !from_cli {
            warn!(
                "Ignoring exported ARMD_TOOL_URL ({url}): active tool '{}' has kind '{}' (requires a suction tool pack)",
                config.active_tool.id, config.active_tool.kind
            );
            return Ok(None);
        }
        return Err(format!(
            "--tool-url requires an active suction tool pack (--tool with kind='suction'); active tool '{}' has kind '{}'",
            config.active_tool.id, config.active_tool.kind
        ));
    }
    if url.starts_with("sim://") || url.starts_with("SIM://") {
        let cfg = armd::tool_io::SimIoConfig::from_url(url)?;
        return Ok(Some(ToolIoBackendConfig::SimIo(cfg)));
    }
    let cfg = armd::tool_io::ElectronicSuckerConfig::from_url(url)?;
    if cfg.is_mdns_host() {
        warn!(
            "Tool URL host '{}' ends with '.local'; musl static builds on reCamera cannot resolve mDNS names — prefer a static IP such as ws://10.8.0.137/ws",
            cfg.host
        );
    }
    Ok(Some(ToolIoBackendConfig::ElectronicSucker(cfg)))
}

fn run_tool_info(path: &str, robot: Option<&str>) -> Result<String, String> {
    let pack = armd::tool::load_tool_file(path)?;
    let summary = armd::tool::resolve_tool_config_summary(&pack, robot)?;
    serde_json::to_string(&summary).map_err(|e| format!("serialize tool info: {e}"))
}

fn resolve_hardware_follower_device(
    follower: &str,
    requested: Option<&str>,
    config: &ArmConfig,
) -> Option<String> {
    match follower {
        "rebot-rs" | "rebot-dm" => Some(requested.unwrap_or("can0").to_string()),
        "so-arm101" | "so-arm100" => Some(resolve_serial_port(requested)),
        "fashionstar" | "star-arm102" => main_rsfs::resolve_fashionstar_device(config, requested),
        "mock" | "sim" => None,
        _ => None,
    }
}

fn resolve_cell_context(
    cli: &CliArgs,
    config: &ArmConfig,
    loaded_profile_path: Option<&std::path::Path>,
    follower: &str,
    resolved_hw_device: Option<&str>,
    port: u16,
) -> Result<Option<Arc<armd::cell::CellContext>>, String> {
    let env_cell = std::env::var("ARMD_CELL")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    let env_cell_host = std::env::var("ARMD_CELL_HOST")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    resolve_cell_context_with_env(
        cli,
        config,
        loaded_profile_path,
        follower,
        resolved_hw_device,
        port,
        env_cell.as_deref(),
        env_cell_host.as_deref(),
    )
}

fn resolve_cell_context_with_env(
    cli: &CliArgs,
    config: &ArmConfig,
    loaded_profile_path: Option<&std::path::Path>,
    follower: &str,
    resolved_hw_device: Option<&str>,
    port: u16,
    env_cell: Option<&str>,
    env_cell_host: Option<&str>,
) -> Result<Option<Arc<armd::cell::CellContext>>, String> {
    let cell_host = cli
        .cell_host
        .as_deref()
        .or(env_cell_host)
        .or(config.cell_host.as_deref())
        .map(str::trim)
        .filter(|s| !s.is_empty());

    let cell_path = if let Some(p) = cli.cell.as_deref() {
        Some(std::path::PathBuf::from(p))
    } else if let Some(p) = env_cell {
        Some(std::path::PathBuf::from(p))
    } else if let Some(p) = config.cell.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        let candidate = std::path::Path::new(p);
        if candidate.is_absolute() {
            Some(candidate.to_path_buf())
        } else if let Some(dir) = loaded_profile_path.and_then(std::path::Path::parent).filter(|d| !d.as_os_str().is_empty()) {
            Some(dir.join(candidate))
        } else {
            Some(candidate.to_path_buf())
        }
    } else {
        None
    };

    let Some(path) = cell_path else {
        if cell_host.is_some() {
            return Err(
                "--cell-host / ARMD_CELL_HOST / profile cell_host requires a cell config (--cell, ARMD_CELL, or profile 'cell')"
                    .into(),
            );
        }
        return Ok(None);
    };

    let cell_cfg = armd::cell::CellConfig::from_json_file(&path)?;
    let local_port = (port != 0).then_some(port);
    let ctx = armd::cell::CellContext::resolve_local(
        cell_cfg,
        cell_host,
        local_port,
        config,
        Some(follower),
        resolved_hw_device,
    )?;
    info!(
        "Loaded cell '{}' from {} (host={}, role={}, arm={:?}, coordinator={}, digest={})",
        ctx.config.cell_id,
        path.display(),
        ctx.local_host_id,
        ctx.local_role(),
        ctx.local_arm_id,
        ctx.config.coordinator,
        ctx.config_digest
    );
    Ok(Some(Arc::new(ctx)))
}

/// The system allocator, timed on the control thread with `ARMD_ALLOC_TIMING=1`
/// (src/diagnostics/alloc.rs).
#[global_allocator]
static GLOBAL: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;
