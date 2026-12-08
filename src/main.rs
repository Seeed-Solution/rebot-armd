use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;
use tracing::{error, info, warn};
use tracing_subscriber::{layer::SubscriberExt, util::SubscriberInitExt};

use armd::{create_router_with_auth, ArmConfig, ArmSupervisor, OperatorAuth};
#[cfg(test)]
use armd::SupervisorInner;
#[cfg(test)]
use std::sync::atomic::Ordering;

#[cfg(all(target_os = "linux", feature = "testing"))]
mod mock_startup_driver;
mod main_rsfs;

include!("main_cli.rs");
include!("main_tool_io.rs");

/// Finalizes daemon shutdown after `supervisor.request_shutdown_until(deadline)` confirmed readiness.
///
/// The API server stays live until the active owner's final shutdown commit succeeds within ONE
/// shared `deadline`. Resolves the authoritative active writer dynamically from `supervisor`
/// (Executor, Legacy, or DetachedSafeHold) so post-handback Legacy and detached startup-loser
/// SAFE-HOLD writers are always reached on deliberate process exit (B3 / B4).
#[cfg(test)]
async fn finalize_shutdown(
    supervisor: &Arc<ArmSupervisor>,
    server_handle: &mut tokio::task::JoinHandle<std::io::Result<()>>,
    executor_handle: Option<armd::rt_core::executor::RtExecutorHandle>,
    legacy_control_stop: Option<Arc<std::sync::atomic::AtomicBool>>,
) -> Result<(), String> {
    let deadline = std::time::Instant::now()
        + armd::supervisor::PANIC_DISABLE_TIMEOUT
        + Duration::from_millis(100);
    finalize_shutdown_with_hook_until(
        supervisor,
        server_handle,
        executor_handle,
        legacy_control_stop,
        deadline,
        || async {},
    )
    .await
}

#[cfg(test)]
async fn finalize_shutdown_with_hook<F, Fut>(
    supervisor: &Arc<ArmSupervisor>,
    server_handle: &mut tokio::task::JoinHandle<std::io::Result<()>>,
    executor_handle: Option<armd::rt_core::executor::RtExecutorHandle>,
    legacy_control_stop: Option<Arc<std::sync::atomic::AtomicBool>>,
    after_legacy_commit_before_abort: F,
) -> Result<(), String>
where
    F: FnOnce() -> Fut,
    Fut: std::future::Future<Output = ()>,
{
    let deadline = std::time::Instant::now()
        + armd::supervisor::PANIC_DISABLE_TIMEOUT
        + Duration::from_millis(100);
    finalize_shutdown_with_hook_until(
        supervisor,
        server_handle,
        executor_handle,
        legacy_control_stop,
        deadline,
        after_legacy_commit_before_abort,
    )
    .await
}

async fn finalize_shutdown_with_hook_until<F, Fut>(
    supervisor: &Arc<ArmSupervisor>,
    server_handle: &mut tokio::task::JoinHandle<std::io::Result<()>>,
    _executor_handle: Option<armd::rt_core::executor::RtExecutorHandle>,
    legacy_control_stop: Option<Arc<std::sync::atomic::AtomicBool>>,
    deadline: std::time::Instant,
    after_legacy_commit_before_abort: F,
) -> Result<(), String>
where
    F: FnOnce() -> Fut,
    Fut: std::future::Future<Output = ()>,
{
    // Reserve part of the ONE shared `deadline` for fallback emergency ProcessExit disable so
    // initial commit attempts never exhaust the entire budget and fallback never mints a fresh
    // timeout (DRV-F1 B11).
    let now = std::time::Instant::now();
    let total_rem = deadline.saturating_duration_since(now);
    let commit_deadline = now + total_rem / 2;

    // Resolve authoritative active writer dynamically from `supervisor` (never preferring a stale
    // startup `executor_handle` once handback switched ownership to Legacy — DRV-F1 B3).
    let active = supervisor.active_writer_endpoint();
    match active {
        armd::supervisor::WriterEndpoint::DetachedSafeHold { .. }
            if !supervisor.shutdown_needs_process_exit() =>
        {
            info!("SAFE-HOLD released at rest; clean shutdown");
        }
        armd::supervisor::WriterEndpoint::DetachedSafeHold { .. }
        | armd::supervisor::WriterEndpoint::Transferring => {
            error!("Final shutdown with detached SAFE-HOLD or transferring writer: issuing deliberate ProcessExit protective disable");
            server_handle.abort();
            let outcome = supervisor.emergency_process_exit_disable_until(deadline).await;
            outcome.log(
                "Detached SAFE-HOLD process-exit torque-off",
                armd::supervisor::PANIC_DISABLE_TIMEOUT,
            );
            return Err(format!(
                "Daemon exiting from detached SAFE-HOLD (process-exit torque-off: {outcome:?})"
            ));
        }
        armd::supervisor::WriterEndpoint::Executor(handle) => {
            let h_commit = handle.clone();
            let commit_res = tokio::task::spawn_blocking(move || {
                h_commit.shutdown_and_join_until(commit_deadline)
            })
            .await;
            match commit_res {
                Ok(Ok(())) => {
                    server_handle.abort();
                    info!("armd stopped after shutdown readiness confirmation");
                    return Ok(());
                }
                Ok(Err(e)) => {
                    error!("Final shutdown commit refused/timed out by RT owner: {e}");
                    server_handle.abort();
                    let outcome = supervisor
                        .emergency_process_exit_disable_until(deadline)
                        .await;
                    outcome.log(
                        "Refused final shutdown torque-off",
                        armd::supervisor::PANIC_DISABLE_TIMEOUT,
                    );
                    return Err(format!(
                        "Final shutdown commit refused by RT owner: {e} (torque-off: {outcome:?})"
                    ));
                }
                Err(je) => {
                    error!("Final shutdown commit task failed: {je}");
                    server_handle.abort();
                    let outcome = supervisor
                        .emergency_process_exit_disable_until(deadline)
                        .await;
                    outcome.log(
                        "Failed final shutdown torque-off",
                        armd::supervisor::PANIC_DISABLE_TIMEOUT,
                    );
                    return Err(format!(
                        "Final shutdown commit task failed: {je} (torque-off: {outcome:?})"
                    ));
                }
            }
        }
        armd::supervisor::WriterEndpoint::Legacy {
            control_stop: ep_stop,
            ..
        } => {
            if let Some(control_stop) = ep_stop.or(legacy_control_stop) {
                let lock_rem = commit_deadline.saturating_duration_since(std::time::Instant::now());
                let confirmed = match tokio::time::timeout(lock_rem, supervisor.inner().write()).await
                {
                    Ok(mut inner) => inner.commit_shutdown_until(commit_deadline),
                    Err(_) => false,
                };
                if !confirmed {
                    error!("Final legacy shutdown recheck refused or timed out: hardware disable is not confirmed");
                    server_handle.abort();
                    supervisor.estop_state.latch();
                    supervisor.signal_legacy_stop(&control_stop);
                    let outcome = supervisor
                        .emergency_process_exit_disable_until(deadline)
                        .await;
                    outcome.log(
                        "Refused legacy final shutdown torque-off",
                        armd::supervisor::PANIC_DISABLE_TIMEOUT,
                    );
                    #[cfg(not(target_arch = "wasm32"))]
                    supervisor
                        .torque_shadow_hub()
                        .stop_and_flush_bounded(Duration::from_millis(100));
                    return Err(format!(
                        "Final legacy shutdown recheck refused: hardware disable is not confirmed (torque-off: {outcome:?})"
                    ));
                }
                after_legacy_commit_before_abort().await;
                server_handle.abort();
                supervisor.signal_legacy_stop(&control_stop);
                #[cfg(not(target_arch = "wasm32"))]
                supervisor
                    .torque_shadow_hub()
                    .stop_and_flush_bounded(Duration::from_millis(100));
                info!("armd stopped after shutdown readiness confirmation");
                return Ok(());
            }
        }
    }

    server_handle.abort();
    #[cfg(not(target_arch = "wasm32"))]
    supervisor
        .torque_shadow_hub()
        .stop_and_flush_bounded(Duration::from_millis(100));
    info!("armd stopped after shutdown readiness confirmation");
    Ok(())
}

#[allow(clippy::too_many_arguments)]
async fn transfer_control_owner(
    supervisor: &Arc<ArmSupervisor>,
    follower: &str,
    period: Duration,
    rt_sched: armd::rt_core::sched::RtSchedConfig,
    memory_lock: armd::rt_core::sched::MemoryLock,
    alloc_timing: bool,
    apply_rt_sched: bool,
    panic_policy: armd::rt_core::executor::PanicPolicy,
    hooks: armd::rt_core::executor::PersistTestHooks,
    sub_release_margin: Duration,
    workers: armd::rt_core::executor::PrespawnedExecutor,
) -> Result<Option<armd::rt_core::executor::RtExecutorHandle>, String> {
    let cfg = armd::rt_core::executor::ExecutorConfig {
        period,
        boot: armd::rt_core::broker::BootId(1),
        capacities: armd::rt_core::broker::Capacities::default(),
        rt_sched,
        memory_lock,
        alloc_timing,
        panic_policy,
        apply_rt_sched,
        sub_release_margin,
    };
    match supervisor.transfer_to_executor(cfg, hooks, workers).await {
        Ok(handle) => {
            info!("RT executor owns ArmCore and bus (follower={follower})");
            Ok(Some(handle))
        }
        Err(e) if supervisor.has_detached_safe_hold() => {
            // B4: Keep daemon alive while a detached startup loser exclusively holds an
            // energized/unknown driver in SAFE-HOLD until deliberate process-exit signal.
            error!(
                "RT executor startup failed on follower '{follower}' while detached writer holds driver in SAFE-HOLD ({e}); keeping daemon alive pending deliberate process shutdown"
            );
            supervisor
                .set_owner_reason(armd::OwnerReason::StartupFailedDetachedSafeHold)
                .await;
            Ok(None)
        }
        Err(e) => Err(format!("Failed to start RT executor: {e}. Resolve the startup error and restart armd.")),
    }
}

fn executor_cli_hooks(
    #[cfg_attr(not(feature = "testing"), allow(unused_variables))] follower: &str,
    cli: &CliArgs,
) -> Result<armd::rt_core::executor::PersistTestHooks, String> {
    let hooks = armd::rt_core::executor::PersistTestHooks {
        fail_control_spawn: cli.test_fail_executor_startup,
        ..Default::default()
    };
    #[cfg(feature = "testing")]
    if let ("mock", Some(dir)) = (follower, std::env::var_os("ARMD_MOCK_TEST_STARTUP_DIR")) {
        return mock_startup_gate(std::path::PathBuf::from(dir), hooks);
    }
    Ok(hooks)
}

fn startup_sub_release_margin(period: Duration) -> Result<Duration, String> {
    let raw = match std::env::var("ARMD_SUB_RELEASE_MARGIN_MS") {
        Ok(value) => Some(value),
        Err(std::env::VarError::NotPresent) => None,
        Err(std::env::VarError::NotUnicode(_)) => {
            return Err("ARMD_SUB_RELEASE_MARGIN_MS must be valid UTF-8. Set a valid margin or unset it and restart armd.".into());
        }
    };
    armd::rt_core::ops::parse_sub_release_margin_ms(raw.as_deref(), period)
        .map_err(|e| format!("{e}. Set a valid margin or unset ARMD_SUB_RELEASE_MARGIN_MS and restart armd."))
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
async fn start_control_owner_with_hooks(
    supervisor: &Arc<ArmSupervisor>,
    follower: &str,
    period: Duration,
    rt_sched: armd::rt_core::sched::RtSchedConfig,
    memory_lock: armd::rt_core::sched::MemoryLock,
    alloc_timing: bool,
    apply_rt_sched: bool,
    panic_policy: armd::rt_core::executor::PanicPolicy,
    hooks: armd::rt_core::executor::PersistTestHooks,
) -> Result<Option<armd::rt_core::executor::RtExecutorHandle>, String> {
    let margin = startup_sub_release_margin(period)?;
    let workers = armd::rt_core::executor::PrespawnedExecutor::prespawn(&hooks)
        .map_err(|error| error.to_string())?;
    transfer_control_owner(
        supervisor, follower, period, rt_sched, memory_lock, alloc_timing,
        apply_rt_sched, panic_policy, hooks, margin, workers,
    ).await
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
async fn start_control_owner_for_cli(
    supervisor: &Arc<ArmSupervisor>,
    follower: &str,
    period: Duration,
    rt_sched: armd::rt_core::sched::RtSchedConfig,
    memory_lock: armd::rt_core::sched::MemoryLock,
    alloc_timing: bool,
    apply_rt_sched: bool,
    panic_policy: armd::rt_core::executor::PanicPolicy,
    cli: &CliArgs,
) -> Result<Option<armd::rt_core::executor::RtExecutorHandle>, String> {
    let hooks = executor_cli_hooks(follower, cli)?;
    start_control_owner_with_hooks(
        supervisor, follower, period, rt_sched, memory_lock, alloc_timing,
        apply_rt_sched, panic_policy, hooks,
    ).await
}

#[cfg(feature = "testing")]
fn mock_startup_gate(
    dir: std::path::PathBuf,
    mut hooks: armd::rt_core::executor::PersistTestHooks,
) -> Result<armd::rt_core::executor::PersistTestHooks, String> {
    use std::sync::{atomic::AtomicBool, Condvar, Mutex};
    let gate = Arc::new((AtomicBool::new(false), Mutex::new(false), Condvar::new()));
    hooks.pause_in_startup_init = Some(gate.clone());
    hooks.panic_disable_timeout = Some(Duration::from_secs(3));
    if dir.join("refuse").exists() {
        hooks.fail_init = Some(true);
        hooks.panic_disable_timeout = Some(Duration::from_millis(500));
    }
    std::thread::Builder::new()
        .name("mock-startup-gate".into())
        .spawn(move || {
            let until = std::time::Instant::now() + Duration::from_secs(10);
            while std::time::Instant::now() < until {
                if gate.0.load(std::sync::atomic::Ordering::Acquire) {
                    let _ = std::fs::write(dir.join("entered"), b"");
                    if dir.join("release").exists() {
                        break;
                    }
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            *gate.1.lock().unwrap() = true;
            gate.2.notify_all();
        })
        .map_err(|e| e.to_string())?;
    Ok(hooks)
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let started = std::time::Instant::now();
    let _ = armd::supervisor::init_process_identity();
    let system = armd::diagnostics::boot::SystemInfo::read();
    let cli = parse_cli_args()?;

    if let Some(tool_path) = cli.tool_info.as_deref() {
        match run_tool_info(tool_path, cli.robot.as_deref()) {
            Ok(line) => {
                println!("{line}");
                std::process::exit(0);
            }
            Err(err) => {
                eprintln!("{err}");
                std::process::exit(1);
            }
        }
    }
    if cli.robot.is_some() {
        return Err("--robot is only valid with --tool-info".into());
    }

    // stdout as before (the init script redirects it); a copy in a rotating file on
    // /userdata that survives a reboot.
    let log_dir = armd::diagnostics::resolve_dir(cli.log_dir.as_deref(), "ARMD_LOG_DIR", armd::diagnostics::DEFAULT_LOG_DIR);
    let mut log_warning = None;
    let log_file = log_dir.as_deref().and_then(|dir| match armd::diagnostics::open_log(dir) {
        Ok(file) => Some(file),
        Err(e) => {
            log_warning = Some(format!("Log directory {} unavailable ({e}); logging to stdout only", dir.display()));
            None
        }
    });
    let stdout_writer = armd::diagnostics::logwriter::NonBlocking::spawn("armd-log-stdout", std::io::stdout()).ok();
    tracing_subscriber::registry()
        .with(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "armd=info,tower_http=info".into()),
        )
        // Both writers run on threads of their own: the control tick logs while it holds the
        // supervisor lock, and a write to stdout or the flash took up to 45 ms (logwriter.rs).
        .with(stdout_writer.clone().map(|w| tracing_subscriber::fmt::layer().with_writer(w)))
        .with(stdout_writer.is_none().then(tracing_subscriber::fmt::layer))
        .with(log_file.and_then(|file| armd::diagnostics::logwriter::NonBlocking::spawn("armd-log-file", file).ok())
            .map(|w| tracing_subscriber::fmt::layer().with_ansi(false).with_writer(w)))
        .init();
    // Writes the queued log lines when main returns, also with an error.
    let _flush_log = armd::diagnostics::logwriter::FlushOnDrop(Duration::from_millis(500));
    if let Some(warning) = log_warning {
        warn!("{warning}");
    }
    // Memory lock before any other thread starts (MCL_FUTURE covers later mappings too).
    let rt_sched = armd::rt_core::sched::RtSchedConfig::from_env()?;
    let memory_lock = armd::rt_core::sched::lock_memory(&rt_sched);
    match &memory_lock {
        armd::rt_core::sched::MemoryLock::Locked => info!("Process memory locked (mlockall MCL_CURRENT|MCL_FUTURE)"),
        m => warn!("Process memory not locked ({}); MIT tracking, when configured, is refused", m.describe()),
    }
    #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
    if cli.rt_probe {
        armd::rt_core::probe::enable();
        info!("RT release probe enabled (--rt-probe)");
    }
    let follower = cli.follower.as_deref().unwrap_or("mock");
    #[cfg(not(unix))]
    if follower == "sim" {
        return Err("Sim follower requires a Unix host for device-lock custody".into());
    }
    let env_rt_owner = if cli.owner.is_none() {
        read_env_rt_owner_os(std::env::var_os("ARMD_RT_OWNER").as_deref())?
    } else {
        None
    };
    let config_rt_owner = if cli.owner.is_none() && env_rt_owner.is_none() {
        armd::rt_core::executor::StartupOwnerSource::read_environment_config()?
    } else {
        None
    };
    armd::rt_core::executor::RequestedRtOwner::resolve(
        cli.owner.as_deref(),
        env_rt_owner.as_deref(),
        config_rt_owner.as_ref().map(|(owner, _)| owner.as_str()),
    )?;
    validate_test_fail_executor_startup(cli.test_fail_executor_startup, follower)?;
    match std::env::var(armd::grasp_select::snapshot::SIM_CHORD_ONLY_ENV) {
        Ok(raw) => {
            armd::grasp_select::snapshot::validate_sim_chord_only_env(follower, Some(&raw))?;
        }
        Err(std::env::VarError::NotPresent) => {}
        Err(std::env::VarError::NotUnicode(_)) => {
            return Err(format!(
                "{} must be valid UTF-8 and is only permitted with '--follower sim'",
                armd::grasp_select::snapshot::SIM_CHORD_ONLY_ENV
            )
            .into());
        }
    }
    let feetech_opt_in = cli.feetech_qualification
        || std::env::var_os("ARMD_FEETECH_QUALIFICATION").is_some_and(|value| value == "1");
    use armd::rt_core::executor::FollowerRefusal;
    match armd::rt_core::executor::follower_admission_with_feetech_qualification(follower, feetech_opt_in) {
        Ok(()) => {}
        Err(FollowerRefusal::Unknown(message)) => return Err(message.into()),
        Err(FollowerRefusal::Pending(message)) => {
            eprintln!("{message}");
            std::process::exit(2);
        }
    }
    let (config, loaded_profile_path) =
        resolve_follower_config_with_path(follower, cli.config.as_deref())?;
    let mut config = apply_cli_tool(config, cli.tool.as_deref())?;
    let tool_io_cfg = resolve_tool_io_config(&config, cli.tool_url.as_deref())?;
    let active_tool_is_suction = config.active_tool.kind == "suction";
    let active_tool_id = config.active_tool.id.clone();
    let resolved_owner = armd::rt_core::executor::resolve_startup_owner_with_feetech_qualification(
        cli.owner.as_deref(),
        env_rt_owner.as_deref(),
        config_rt_owner.as_ref().map(|(owner, _)| owner.as_str()),
        follower,
        &config,
        feetech_opt_in,
    )?;
    let feetech_qualification = resolved_owner.feetech_qualification;
    if feetech_qualification {
        info!("Feetech startup checks active for {follower}");
    }
    let mut source = config_rt_owner.map(|(_, source)| source).unwrap_or_else(|| {
        armd::rt_core::executor::StartupOwnerSource {
            source: resolved_owner.source,
            file: None,
            key: Some(resolved_owner.source.as_str()),
            alias_reason: None,
        }
    });
    source.alias_reason = resolved_owner.alias_reason;
    if let (Some("saved_legacy"), Some(file), Some(key)) =
        (source.alias_reason, source.file.as_deref(), source.key)
    {
        warn!(
            "Saved owner setting `legacy` in {} ({key}) is deprecated and ignored; runs as executor. Change it to `executor` in the console settings.",
            file.display()
        );
    }
    let mock_owner_test_mode = match std::env::var("ARMD_MOCK_TEST_OWNER_MODE") {
        Ok(raw) if !raw.trim().is_empty() => {
            if follower != "mock" {
                return Err(format!(
                    "ARMD_MOCK_TEST_OWNER_MODE is only permitted with '--follower mock' (got '--follower {follower}')"
                )
                .into());
            }
            let norm = raw.trim().to_ascii_lowercase();
            if norm != "failed" {
                return Err(format!(
                    "ARMD_MOCK_TEST_OWNER_MODE must be 'failed', got {norm:?}"
                )
                .into());
            }
            true
        }
        Ok(_) | Err(std::env::VarError::NotPresent) => false,
        Err(std::env::VarError::NotUnicode(_)) => {
            return Err("ARMD_MOCK_TEST_OWNER_MODE must be valid UTF-8".into());
        }
    };
    info!(
        "Startup owner resolved: effective={} reason={} follower={follower}",
        resolved_owner.effective.as_str(),
        resolved_owner.reason.as_str()
    );
    #[cfg(not(target_arch = "wasm32"))]
    {
        let shadow_env = std::env::var(armd::torque::shadow::ENV_TORQUE_SHADOW).ok();
        config.torque_shadow_enabled = armd::torque::shadow::resolve_shadow_enabled(
            config.torque_shadow_enabled,
            shadow_env.as_deref(),
        )?;
    }
    config.validate_step1_driver_parity(follower)?;
    if follower == "mock" && cli.follower_port.is_some() {
        return Err("--follower-port requires a hardware follower".into());
    }
    if let Ok(raw) = std::env::var(armd::supervisor::mock_servo::MOCK_SERVO_ENV) {
        if !raw.trim().is_empty() {
            if follower == "mock" {
                let active = armd::supervisor::mock_servo::MockServoModel::parse(
                    &raw,
                    config.arm_dof(),
                    &config.home_positions,
                )
                .map_err(|e| format!("Invalid {}: {e}", armd::supervisor::mock_servo::MOCK_SERVO_ENV))?;
                if active.is_some() {
                    info!("Mock follower servo model enabled ({}={})", armd::supervisor::mock_servo::MOCK_SERVO_ENV, raw.trim());
                }
            } else {
                warn!("{} is ignored for non-mock follower '--follower {follower}'", armd::supervisor::mock_servo::MOCK_SERVO_ENV);
            }
        }
    }
    let period = Duration::from_secs_f64(1.0 / f64::from(config.control_frequency_hz));
    let port = match cli.port {
        Some(port) => port,
        None => match std::env::var("PORT") {
            Ok(value) => value
                .parse::<u16>()
                .map_err(|_| format!("Invalid PORT: {value}"))?,
            Err(_) => 8765,
        },
    };
    // Resolve hardware device path once so cell validation and driver mounting use the exact same device.
    let resolved_hw_device = resolve_hardware_follower_device(follower, cli.follower_port.as_deref(), &config);
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let validated_robstride = if follower == "rebot-rs" {
        Some(main_rsfs::prepare_robstride_startup(&config)?)
    } else {
        None
    };
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let validated_fashionstar = if matches!(follower, "fashionstar" | "star-arm102") {
        Some(main_rsfs::prepare_fashionstar_startup(
            follower,
            &config,
            cli.follower_port.as_deref(),
        )?)
    } else {
        None
    };
    // Validate optional multi-arm cell config before binding ports or mounting hardware.
    let cell_context = resolve_cell_context(
        &cli,
        &config,
        loaded_profile_path.as_deref(),
        follower,
        resolved_hw_device.as_deref(),
        port,
    )?;
    let sub_release_margin = if mock_owner_test_mode {
        Duration::ZERO
    } else {
        startup_sub_release_margin(period)?
    };
    let hooks = if mock_owner_test_mode {
        Default::default()
    } else {
        executor_cli_hooks(follower, &cli)?
    };
    let mut workers = if mock_owner_test_mode {
        None
    } else {
        Some(armd::rt_core::executor::PrespawnedExecutor::prespawn(&hooks)?)
    };
    // Bind before mounting hardware; an unavailable API must not leave a hardware loop running.
    let bind_ip: std::net::IpAddr = match std::env::var("ARMD_BIND_HOST") {
        Ok(s) if !s.trim().is_empty() => s
            .trim()
            .parse()
            .map_err(|_| format!("Invalid ARMD_BIND_HOST: {s}"))?,
        _ => std::net::IpAddr::V4(std::net::Ipv4Addr::UNSPECIFIED),
    };
    let listener = tokio::net::TcpListener::bind(SocketAddr::new(bind_ip, port)).await?;
    let listen_addr = listener.local_addr()?;
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let damiao_limits: Option<Vec<_>> = config.damiao_ranges.as_ref().map(|r| r.iter().map(|r| r.limits()).collect());
    let config_dof = config.dof;
    let feetech_config = config.feetech.clone();
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let gripper_drive = armd::driver::gripper_drive_from_profile(&config)?;
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let damiao_tx_budget = config.damiao_tx_budget();
    #[cfg_attr(not(target_os = "linux"), allow(unused_variables))]
    let expected_timeout_counts = config.expected_timeout_counts.clone();
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, feetech_qualification));
    if let Some(workers) = workers.as_mut() {
        supervisor.reserve_executor_drop_worker(workers);
    }
    supervisor.set_owner_reason(resolved_owner.reason).await;
    let _ = supervisor.legacy_safe_hold_control().startup_owner_source.set(source);
    // Install the process-wide lock-free/zero-alloc tiered panic coordinator strictly BEFORE
    // mounting or enabling any hardware (FU-PANIC / DRV-F1).
    armd::panic_coord::install_process_panic_coordinator(Arc::clone(
        supervisor.internal_fault_lane(),
    ));
    if workers.is_some() {
        supervisor.torque_shadow_hub().start_worker().map_err(|e| {
            format!("Cannot start torque shadow worker: {e}. Check OS thread limits and restart armd.")
        })?;
    }
    // before the control loop: frees retired observations, feeds telemetry and recordings
    supervisor.start_dispatcher().map_err(|e| {
        format!("Cannot start dispatcher: {e}. Check OS thread limits and restart armd.")
    })?;
    supervisor.set_follower(follower).await;
    if let Some(cell_ctx) = cell_context {
        supervisor.set_cell(Some(cell_ctx)).await?;
    }
    start_blackbox(&supervisor, cli.blackbox_dir.as_deref(), &system, started);
    let episodes = armd::recording::EpisodeStore::resolve(cli.episodes_dir.as_deref());
    match episodes.dir() {
        Some(dir) => info!("Episodes directory {}", dir.display()),
        None => info!("Episode storage off: recording and replay are refused"),
    }
    supervisor.set_episodes_dir(episodes.dir().map(std::path::Path::to_path_buf)).await;
    let calib_path = armd::calibration::path_from_env();
    let grasp_setup_path = armd::grasp::setup_path_from_env();
    let pending_marker_state = armd::calibration::inspect_pending_commit_marker(&calib_path);
    let pending_calib_commit = !matches!(
        pending_marker_state,
        armd::calibration::PendingMarkerState::Absent
    );
    if !pending_calib_commit {
        armd::grasp::load_into(&supervisor, &grasp_setup_path).await;
    }
    // after the grasp setup: the calibration wins for camera_mount and camera_tilt_deg
    // (when a pending calibration/zero commit marker is present or unreadable,
    // calibration::load_into_with_marker_state quarantines startup into Reconciling without
    // installing uncertain calibration/offsets).
    if let Err(e) = armd::calibration::load_into_with_marker_state(
        &supervisor,
        &calib_path,
        Some(&grasp_setup_path),
        &pending_marker_state,
    )
    .await
    {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, e).into());
    }
    // after the calibration: legacy episodes are adopted with the joint zero in effect;
    // skip adoption during quarantined startup so fallback zeros are never stamped onto sidecars.
    if !pending_calib_commit {
        supervisor.load_episodes().await;
    }
    if let Err(e) = armd::keepout::load_into(&supervisor, &armd::keepout::path_from_env()).await {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, e).into());
    }
    if !pending_calib_commit {
        armd::poses::load_into(&supervisor, &armd::poses::path_from_env()).await;
    }
    armd::sequences::load_into(&supervisor, &armd::sequences::path_from_env()).await;
    if !pending_calib_commit {
        armd::calib_hover::load_into(&supervisor, &calib_path).await;
    }
    armd::collision::load_into(&supervisor, &armd::collision::path_from_env()).await;
    armd::tool::load_commissioning_into(&supervisor, &armd::tool::commissioning_path_from_env()).await;
    let operator_auth = resolve_operator_auth(follower, &cli)?;
    supervisor.set_operator_auth_enforced(operator_auth.is_enforced()).await;
    let alloc_timing = std::env::var("ARMD_ALLOC_TIMING").is_ok_and(|v| v == "1");
    #[cfg(unix)]
    let signals = {
        let sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
            .map_err(|e| format!("Cannot install SIGTERM handler: {e}. Check OS signal resources and restart armd."))?;
        let sigint = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())
            .map_err(|e| format!("Cannot install SIGINT handler: {e}. Check OS signal resources and restart armd."))?;
        futures_util::stream::unfold((sigterm, sigint), |(mut term, mut interrupt)| async move {
            tokio::select! {
                _ = term.recv() => {},
                _ = interrupt.recv() => {},
            }
            Some(((), (term, interrupt)))
        })
    };
    #[cfg(windows)]
    let signals = {
        let interrupt = tokio::signal::windows::ctrl_c()
            .map_err(|e| format!("Cannot install Ctrl-C handler: {e}. Check OS signal resources and restart armd."))?;
        futures_util::stream::unfold(interrupt, |mut interrupt| async move {
            interrupt.recv().await.map(|()| ((), interrupt))
        })
    };
    tokio::pin!(signals);
    use futures_util::StreamExt;

    // Start the coordinator before it can open a transport. The async runtime stays
    // free to receive signals and serve SilentWait while the writer settles startup.
    let starter = supervisor.clone();
    let startup_follower = follower.to_owned();
    let follower_port = cli.follower_port;
    let gripper_calib_path = armd::gripper_calib::path_from_env();
    let runtime = tokio::runtime::Handle::current();
    let (startup_result, mut starting_owner) = tokio::sync::oneshot::channel();
    std::thread::Builder::new()
        .name("armd-startup".into())
        .spawn(move || {
            let result = runtime.block_on(async move {
                let supervisor = starter;
                let follower = startup_follower.as_str();
                match follower {
                    "rebot-rs" | "rebot-dm" => {
                        #[cfg(target_os = "linux")]
                        {
                            let port = resolved_hw_device.as_deref().unwrap_or("can0");
                            let open = || -> Result<_, Box<dyn std::error::Error>> {
                                let lock = armd::rt_core::executor::StartupDeviceLock::can(port)?;
                                Ok(armd::transport::SocketCanTransport::open_locked(port, lock.into_file())?)
                            };
                            if follower == "rebot-dm" {
                                let driver = armd::driver::DamiaoArmDriver::open_with_startup_config(
                                    (1..=7).collect(),
                                    expected_timeout_counts,
                                    damiao_limits,
                                    gripper_drive,
                                    open,
                                )
                                .map_err(|e| format!("Cannot prepare Damiao on {port}: {e}. Check the profile and CAN interface, then restart armd."))?
                                .with_tx_budget(damiao_tx_budget);
                                supervisor
                                    .try_mount_startup_driver(Box::new(driver))
                                    .await
                                    .map_err(|e| -> Box<dyn std::error::Error> { e.into() })?;
                            } else {
                                let rs_cfg = validated_robstride.expect("RobStride config validated before mount");
                                let driver = main_rsfs::open_robstride_driver(port, rs_cfg)?;
                                supervisor.try_mount_startup_driver(Box::new(driver)).await?;
                            }
                            info!("Mounted {} on {}", follower, port);
                        }
                        #[cfg(not(target_os = "linux"))]
                        return Err(format!("{follower} requires Linux SocketCAN").into());
                    }
                    "fashionstar" | "star-arm102" => {
                        #[cfg(target_os = "linux")]
                        {
                            let fs_cfg = validated_fashionstar.expect("FashionStar config validated before mount");
                            let port = fs_cfg.port.clone();
                            let baud_rate = fs_cfg.baud_rate;
                            let driver = main_rsfs::open_fashionstar_driver(follower, fs_cfg)?;
                            supervisor.try_mount_startup_driver(Box::new(driver)).await?;
                            info!("Mounted {follower} on {port} ({baud_rate} baud, doc_based_unqualified)");
                        }
                        #[cfg(not(target_os = "linux"))]
                        return Err(format!("{follower} requires Linux bounded half-duplex serial transport").into());
                    }
                    #[cfg(target_os = "linux")]
                    "so-arm100" | "so-arm101" => {
                        let cfg = feetech_config.ok_or_else(|| format!("{follower} requires feetech configuration in profile"))?;
                        let port = resolved_hw_device.as_deref().ok_or_else(|| format!("No device resolved for {follower}"))?;
                        let lock = armd::rt_core::executor::StartupDeviceLock::serial(port)
                            .map_err(|err| format!("Cannot acquire Feetech serial device {port}: {err}"))?;
                        let transport = lock.open(|| armd::transport::SerialTransport::open_default(port, 1_000_000))?;
                        let driver = armd::driver::FeetechArmDriver::new(transport, (1..=6).collect())
                            .with_port_name(port)
                            .with_config(cfg)
                            .with_feetech_qualification();
                        supervisor.try_mount_startup_driver(Box::new(driver)).await?;
                        info!("Mounted {follower} on {port}");
                    }
                    #[cfg(unix)]
                    "sim" => {
                        let addr = follower_port.as_deref().unwrap_or(armd::sim_driver::DEFAULT_SIM_ADDR);
                        let is_feetech = feetech_config.is_some();
                        let address = addr.to_owned();
                        let bootstrap = move || armd::sim_driver::SimArmDriver::connect_locked(&address, config_dof, |peer| {
                            armd::rt_core::executor::StartupDeviceLock::sim(peer).map(|lock| lock.into_file())
                        });
                        let driver = match workers.as_ref() {
                            Some(workers) => workers.bootstrap_transport(bootstrap)?,
                            None => bootstrap()?,
                        };
                        let driver = driver.with_load_only_feedback(is_feetech);
                        supervisor.try_mount_startup_driver(Box::new(driver)).await?;
                        if is_feetech {
                            info!("Mounted sim follower (physics simulator at {addr}, SO-ARM Feetech load-only feedback semantics)");
                        } else {
                            info!("Mounted sim follower (physics simulator at {addr}, B601-DM semantics)");
                        }
                    }
                    "mock" => {
                        #[cfg(all(target_os = "linux", feature = "testing"))]
                        if let (false, Some(dir)) = (mock_owner_test_mode, std::env::var_os("ARMD_MOCK_TEST_STARTUP_DIR")) {
                            let disables = std::path::Path::new(&dir).join("disables");
                            if disables.is_file() {
                                let driver = mock_startup_driver::MockStartupDriver::open(&disables, config_dof)?
                                    .with_energized_start();
                                supervisor.try_mount_startup_driver(Box::new(driver)).await?;
                            }
                        }
                        info!("Follower configured as mock simulation");
                    }
                    _ => unreachable!(),
                }
                if !pending_calib_commit {
                    armd::gripper_calib::load_into(&supervisor, &gripper_calib_path).await;
                    if follower == "rebot-dm" {
                        supervisor.legacy_safe_hold_control().request_startup_timeout_restore();
                    }
                } else {
                    if follower == "rebot-dm" {
                        let report = armd::driver::StartupTimeoutRestoreReport {
                            skipped_reason: Some("pending calibration commit".into()),
                            ..Default::default()
                        };
                        let _ = supervisor.legacy_safe_hold_control().startup_timeout_restore.set(report);
                    }
                    armd::gripper_calib::cleanup_staged_artifacts(&gripper_calib_path);
                }
                let started = if mock_owner_test_mode {
                    supervisor.force_owner_failed_for_mock_test().await?;
                    warn!("Mock test mode: forced OWNER_FAILED (startup_failed_detached_safe_hold)");
                    None
                } else {
                    transfer_control_owner(
                        &supervisor,
                        follower,
                        period,
                        rt_sched,
                        memory_lock,
                        alloc_timing,
                        true,
                        armd::rt_core::executor::PanicPolicy::AbortProcess,
                        hooks,
                        sub_release_margin,
                        workers.expect("executor workers reserved"),
                    )
                    .await?
                };
                Ok::<_, Box<dyn std::error::Error>>(started)
            });
            let _ = startup_result.send(result.map_err(|e| e.to_string()));
        })
        .map_err(|e| format!("Cannot start owner startup coordinator: {e}. Check OS thread limits and restart armd."))?;
    let mut shutdown_during_startup = false;
    let (release_server_stop, mut release_server_shutdown) = tokio::sync::oneshot::channel();
    let start_server = || {
        info!("armd API server listening on http://{listen_addr}");
        let router = create_router_with_auth(supervisor.clone(), operator_auth);
        tokio::spawn(async move {
            axum::serve(
                listener,
                router.into_make_service_with_connect_info::<SocketAddr>(),
            )
            .with_graceful_shutdown(async move {
                let _ = (&mut release_server_shutdown).await;
            })
            .await
        })
    };
    let mut start_server = Some(start_server);
    let mut early_server = None;
    let started = loop {
        tokio::select! {
            biased;
            _ = signals.next() => {
                supervisor.revoke_startup_activation();
                info!("Shutdown signal received during owner startup; activation revoked");
                shutdown_during_startup = true;
                break starting_owner.await?;
            }
            started = &mut starting_owner => break started?,
            _ = tokio::time::sleep(Duration::from_millis(20)), if start_server.is_some() => {
                if supervisor.startup_bus_silent() {
                    early_server = Some(start_server.take().expect("pending API startup")());
                }
            }
        }
    };
    if shutdown_during_startup && started.is_err()
        && supervisor.legacy_safe_hold_control().silent_startup_cancel_completed()
    {
        if let Some(server) = early_server {
            server.abort();
        }
        return Ok(());
    }
    let executor_handle = started?;
    armd::gripper_calib::spawn_baseline_persister(supervisor.clone());
    let mut tool_io = spawn_tool_io_runtime(
        &supervisor,
        tool_io_cfg,
        active_tool_is_suction,
        &active_tool_id,
    );
    let mut server_handle = match early_server {
        Some(server) => server,
        None => start_server.expect("pending API startup")(),
    };
    let mut server_finished = false;
    let mut shutdown_deadline;
    let mut detached_safe_hold_sig_seen = false;
    let late_startup_close = supervisor.wait_for_late_startup_close();
    tokio::pin!(late_startup_close);
    let release_close = supervisor.wait_for_safe_hold_release_close();
    tokio::pin!(release_close);
    loop {
        if shutdown_during_startup {
            shutdown_during_startup = false;
        } else {
            tokio::select! {
                _ = &mut release_close => {
                    info!("released from SAFE-HOLD at verified rest by operator");
                    let _ = release_server_stop.send(());
                    if !server_finished {
                        let _ = tokio::time::timeout(Duration::from_millis(250), &mut server_handle).await;
                    }
                    shutdown_tool_io_runtime(&mut tool_io, true, "verified-rest SAFE-HOLD release").await;
                    return Ok(());
                }
                _ = &mut late_startup_close => {
                    server_handle.abort();
                    if let Some(rt) = tool_io.take() {
                        rt.shutdown().await;
                    }
                    info!("Startup writer closed the confirmed-disarmed transport; exiting");
                    return Ok(());
                }
                result = &mut server_handle, if !server_finished => {
                    server_finished = true;
                    warn!("HTTP server exited: {:?}", result);
                    continue;
                }
                _ = signals.next() => {}
            }
        }

        // B3: Start ONE absolute deadline at daemon shutdown request entry and carry it across
        // admission (`request_shutdown_until`), commit (`CommitShutdown`), and teardown.
        shutdown_deadline = std::time::Instant::now()
            + armd::supervisor::PANIC_DISABLE_TIMEOUT
            + Duration::from_millis(100);
        match supervisor
            .request_daemon_shutdown_until(shutdown_deadline, &mut detached_safe_hold_sig_seen)
            .await
        {
            Ok(true) => break,
            Ok(false) if detached_safe_hold_sig_seen => {
                warn!("Shutdown signal received while detached SAFE-HOLD holds driver: arm stays held; send shutdown signal again for deliberate ProcessExit protective disable");
            }
            Ok(false) => {
                warn!("Shutdown refused: hardware disable is not confirmed. Stop is latched; control loop and API remain available. Explicit fault recovery and rearming are required before further motion.");
                if let Some(record) = armd::driver::feetech_shutdown_report() {
                    warn!("{record}");
                }
            }
            Err(e) => {
                warn!("Shutdown request failed/timed out ({e}); keeping daemon active");
            }
        }
    }

    let shutdown_res = finalize_shutdown_with_hook_until(
        &supervisor,
        &mut server_handle,
        executor_handle,
        None,
        shutdown_deadline,
        || async {},
    )
    .await;
    shutdown_tool_io_after_finalize(&supervisor, &mut tool_io, shutdown_res.is_ok(), "safe shutdown park").await;
    shutdown_res.map_err(|e| -> Box<dyn std::error::Error> { e.into() })?;
    Ok(())
}

#[cfg(test)]
mod shutdown_tests {
    use super::*;
    use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
    use armd::model::JointState;
    use armd::safety::{FaultReason, SafetyState};

    struct ConfirmedDriver(EnableState);
    #[cfg(feature = "testing")]
    armd::memory_rt_ext!(ConfirmedDriver);

    impl ArmDriver for ConfirmedDriver {
        #[cfg(feature = "testing")]
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState {
            self.0
        }
        fn is_enabled(&self) -> bool {
            self.0 == EnableState::Enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn has_driver_fresh_position_api(&self) -> bool {
            true
        }
        fn fresh_joint_positions_into(
            &self,
            joints: &[usize],
            _max_age: Duration,
            out: &mut [f32],
        ) -> bool {
            if out.len() < joints.len() {
                return false;
            }
            out[..joints.len()].fill(0.0);
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 6]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState::default(); 6])
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            self.0 = if enable {
                EnableState::Enabled
            } else {
                EnableState::Disabled
            };
            Ok(())
        }
    }

    struct ToggleableRtDriver {
        state: Arc<std::sync::Mutex<EnableState>>,
        enable_sent: Arc<std::sync::atomic::AtomicUsize>,
        disable_sent: Arc<std::sync::atomic::AtomicUsize>,
    }

    #[cfg(feature = "testing")]
    armd::memory_rt_ext!(ToggleableRtDriver);

    impl ArmDriver for ToggleableRtDriver {
        #[cfg(feature = "testing")]
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState {
            *self.state.lock().unwrap()
        }
        fn is_enabled(&self) -> bool {
            *self.state.lock().unwrap() == EnableState::Enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn has_driver_fresh_position_api(&self) -> bool {
            true
        }
        fn fresh_joint_positions_into(
            &self,
            joints: &[usize],
            _max_age: Duration,
            out: &mut [f32],
        ) -> bool {
            if out.len() < joints.len() {
                return false;
            }
            out[..joints.len()].fill(0.0);
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 7]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState::default(); 7])
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            out.clear();
            out.resize(7, JointState::default());
            Some(())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            if enable {
                self.enable_sent.fetch_add(1, Ordering::SeqCst);
            } else {
                self.disable_sent.fetch_add(1, Ordering::SeqCst);
            }
            *self.state.lock().unwrap() = if enable {
                EnableState::Enabled
            } else {
                EnableState::Disabled
            };
            Ok(())
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    include!("shutdown_tests.rs");
}
