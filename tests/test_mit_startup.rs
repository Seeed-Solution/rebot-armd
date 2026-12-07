//! Socket-free startup coverage. This binary owns the process-global RT readiness fixture.

#![cfg(feature = "testing")]

#[path = "mit_support/mod.rs"]
mod mit_support;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::api::rest::{get_owner_status, OwnerStatusResponse};
use armd::auth::{OperatorGrant, OperatorRequirement};
use armd::calibration::CalibrationFile;
use armd::diagnostics::tick::ControlThreadSched;
use armd::driver::{gripper_drive_from_profile, DamiaoArmDriver, TxBudget};
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::{ArmConfig, OwnerReason, TrackingStrategy};
use armd::protocol::damiao;
use armd::rt_core::broker::{ClientId, DeliveryDecision, Reply, TransitionOp};
use armd::rt_core::executor::{
    resolve_startup_owner, ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle,
    RtOwner,
};
use armd::rt_core::publish::PublishedModeProgress;
use armd::rt_core::requests::config::{capture_config_admission, run_executor_mit_hand_back};
use armd::rt_core::requests::lease::{
    prepare_torque, ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
};
use armd::rt_core::sched::{self, RtReadiness};
use armd::rt_core::urgent::{UrgentStop, UrgentStopOutcome};
use armd::supervisor::{
    ArmError, ArmSupervisor, MitHandBackReason, PanicDisableOutcome, OWNER_EXECUTOR,
};
use armd::transport::MockClock;
use axum::{
    body::{to_bytes, Body},
    extract::State,
    http::{Request, StatusCode},
};
use mit_support::{FakeBus, SW_VER};
use tower::ServiceExt;

const J4: usize = 3;
const PERIOD: Duration = Duration::from_millis(20);
const COMMAND_TIMEOUT: Duration = Duration::from_secs(3);
const TIMEOUT_COUNTS: u32 = 2000;

fn mit_profile() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    let tracking = cfg.joint_tracking.as_mut().unwrap();
    tracking.enabled = true;
    let j4 = &mut tracking.joints[J4];
    j4.strategy = TrackingStrategy::Mit;
    j4.kp = 10.0;
    j4.kd = 0.3;
    j4.hold_kp = Some(12.0);
    j4.hold_kd = Some(0.4);
    j4.effort_limit_nm = 3.0;
    cfg
}

#[test]
fn mit_profile_uses_the_startup_owner_resolution_gate() {
    let profile = mit_profile();
    assert_eq!(mit::mit_joint_mask(&profile), 1 << J4);
    let auto = resolve_startup_owner(None, None, None, "rebot-dm", &profile).unwrap();
    assert_eq!(auto.effective, RtOwner::Executor);
    assert_eq!(auto.reason, OwnerReason::AutoQualified);
    let explicit =
        resolve_startup_owner(Some("executor"), None, None, "rebot-dm", &profile).unwrap();
    assert_eq!(explicit.effective, RtOwner::Executor);
    assert_eq!(explicit.reason, OwnerReason::ExplicitCli);
}

struct PacedMockClock {
    mock: MockClock,
}

impl PacedMockClock {
    fn new() -> Self {
        Self {
            mock: MockClock::new(),
        }
    }

    fn mock(&self) -> MockClock {
        self.mock.clone()
    }
}

impl ExecutorClock for PacedMockClock {
    fn now(&self) -> Instant {
        self.mock.now()
    }

    fn now_ns(&self) -> u64 {
        u64::try_from(self.mock.elapsed().as_nanos()).expect("clock overflow")
    }

    fn sleep_until_ns(&self, target: u64, stop: &AtomicBool) -> bool {
        let now = self.now_ns();
        if target <= now || stop.load(Ordering::Acquire) {
            return false;
        }
        self.sleep(Duration::from_nanos(target - now), stop);
        true
    }

    fn sleep(&self, duration: Duration, stop: &AtomicBool) {
        if !stop.load(Ordering::Acquire) {
            std::thread::sleep(duration);
            self.mock.advance(duration);
        }
    }
}

async fn mount(initial_mit: bool, enabled: bool) -> (Arc<ArmSupervisor>, FakeBus) {
    mount_with_clock(initial_mit, enabled, None).await
}

async fn mount_with_clock(
    initial_mit: bool,
    enabled: bool,
    clock: Option<MockClock>,
) -> (Arc<ArmSupervisor>, FakeBus) {
    let cfg = mit_profile();
    let limits: Vec<_> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|range| range.limits())
        .collect();
    let j4_limits = limits[J4];
    let qualification = MitQualificationFile {
        version: mit::QUALIFICATION_VERSION,
        joints: vec![MitJointQualification {
            profile_id: "rebot_b601dm".into(),
            joint: 4,
            joint_name: cfg.joint_names[J4].clone(),
            zero_fingerprint: mit::zero_fingerprint(0.0),
            motor_id: 4,
            reply_id: 0x14,
            esc_id: 4,
            mst_id: 0x14,
            sw_ver: SW_VER,
            pmax: j4_limits.p_max,
            vmax: j4_limits.v_max,
            tmax: j4_limits.t_max,
            timeout_raw: TIMEOUT_COUNTS,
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
            trace_id: "test".into(),
        }],
        invalidated: None,
    };
    let bus = match clock {
        Some(clock) => FakeBus::with_clock(&limits, clock),
        None => FakeBus::new(&limits),
    };
    bus.with(|state| {
        state.immediate_replies = true;
        state.poll_feeds_watchdog = false;
        for (idx, motor) in state.motors.iter_mut().enumerate() {
            let timeout = if idx == 6 { 0 } else { TIMEOUT_COUNTS };
            motor.set_reg_u32(damiao::RID_TIMEOUT, timeout);
            let mode = match idx {
                6 => damiao::CTRL_MODE_POS_FORCE,
                J4 if initial_mit => damiao::CTRL_MODE_MIT,
                _ => damiao::CTRL_MODE_POS_VEL,
            };
            motor.set_reg_u32(damiao::RID_CTRL_MODE, mode);
            motor.enabled = enabled;
        }
        state.push_all_feedback();
    });
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(&cfg).unwrap())
        .unwrap()
        .with_tx_budget(TxBudget {
            max_frames: 16,
            ..TxBudget::default()
        });
    driver.check_mapping_ranges();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(driver)).await.unwrap();
    sup.inner()
        .write()
        .await
        .set_calibration(Some(CalibrationFile {
            mit_qualification: serde_json::to_value(qualification).ok(),
            ..Default::default()
        }));
    (sup, bus)
}

fn mode_writes(bus: &FakeBus) -> usize {
    bus.tx_log()
        .iter()
        .filter(|frame| {
            frame.id == 0x7FF
                && frame.data[2] == damiao::REG_WRITE
                && frame.data[3] == damiao::RID_CTRL_MODE
        })
        .count()
}

fn readiness(memory_locked: bool) {
    sched::set_readiness(RtReadiness::from_sched(&ControlThreadSched {
        policy: "fifo".into(),
        priority: 45,
        realtime: true,
        requested_priority: Some(45),
        cpu: None,
        memory_locked: Some(memory_locked),
        memory_lock: Some(if memory_locked { "locked" } else { "failed" }.into()),
        errors: vec![],
    }));
}

async fn wait_for_fresh_snapshot(sup: &ArmSupervisor) {
    let deadline = Instant::now() + COMMAND_TIMEOUT;
    loop {
        match sup.fresh_snapshot(None).await {
            Ok(_) => return,
            Err(ArmError::Rejected { ref code, .. }) if code == "OBSERVATION_UNAVAILABLE" => {
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for fresh snapshot"
                );
                tokio::time::sleep(PERIOD).await;
            }
            Err(err) => panic!("unexpected error waiting for fresh snapshot: {err:?}"),
        }
    }
}

async fn start(sup: &ArmSupervisor) -> RtExecutorHandle {
    sup.start_dispatcher().unwrap();
    let exec = sup
        .start_executor(ExecutorConfig::for_tests(PERIOD))
        .await
        .unwrap();
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    wait_for_fresh_snapshot(sup).await;
    exec
}

async fn start_paced(sup: &ArmSupervisor, clock: Arc<PacedMockClock>) -> RtExecutorHandle {
    sup.start_dispatcher().unwrap();
    let exec = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(PERIOD),
            PersistTestHooks {
                clock: Some(clock),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    wait_for_fresh_snapshot(sup).await;
    exec
}

async fn command_enable(
    sup: &ArmSupervisor,
    conn: ConnectionHandle,
    generation: u64,
    request: u64,
) -> TorqueWsOutcome {
    let epoch = sup.get_observation().await.epoch_id;
    sup.torque_ws(
        conn,
        generation,
        Some(epoch),
        true,
        request,
        Ok(true),
        OwnerAuthPolicy::None,
        OperatorGrant::unenforced(),
        capture_config_admission(sup, conn.id(), generation, None),
    )
    .await
    .unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_startup_enable_requires_scheduler_and_fresh_admission_proof() {
    let (sup, bus) = mount(false, false).await;
    let exec = start(&sup).await;
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    exec.open_connection_sync(conn.id()).unwrap().unwrap();
    let _sink = exec
        .register_connection_reply_sink(
            ClientId(conn.id()),
            Arc::new(|_, _| DeliveryDecision::Delivered),
            Some(16),
        )
        .unwrap();
    let LeaseOutcome::Granted { generation, .. } =
        sup.acquire_lease_ws(conn, "MIT startup", 1).await.unwrap()
    else {
        panic!("startup lease was not granted");
    };

    readiness(false);
    bus.clear_log();
    let rejected = command_enable(&sup, conn, generation, 2).await;
    let TorqueWsOutcome::Rejected { error, .. } = rejected else {
        panic!("expected scheduling refusal, got {rejected:?}");
    };
    assert!(error.message.contains("MIT_UNQUALIFIED"), "{error:?}");
    assert!(error.message.contains("locked memory"), "{error:?}");
    assert!(!sup.get_observation().await.is_torqued);
    assert!(!bus
        .tx_log()
        .iter()
        .any(|frame| frame.data == damiao::CMD_ENABLE));
    assert_eq!(mode_writes(&bus), 0);

    readiness(true);
    let enable = command_enable(&sup, conn, generation, 3).await;
    assert!(
        matches!(
            enable,
            TorqueWsOutcome::Accepted {
                is_torqued: true,
                ..
            }
        ),
        "{enable:?}"
    );

    let deadline = Instant::now() + COMMAND_TIMEOUT;
    loop {
        let snapshot = sup.fresh_snapshot(None).await.unwrap();
        if snapshot.rt.owner.mode_switch.is_some_and(|mode| {
            mode.progress == PublishedModeProgress::Confirmed && mode.confirmed_mask == 1 << J4
        }) {
            break;
        }
        assert!(Instant::now() < deadline, "MIT activation did not confirm");
        tokio::time::sleep(PERIOD).await;
    }
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );

    // Complete the rearm handback, then exercise the next owner admission without the
    // qualification that the public route would normally perform for that request.
    run_executor_mit_hand_back(
        &sup,
        MitHandBackReason::Rearm,
        capture_config_admission(&sup, conn.id(), generation, None),
        Some((conn.to_holder_label(), generation)),
        OperatorRequirement::NotRequired,
        ClientId(conn.id()),
        COMMAND_TIMEOUT,
    )
    .await
    .unwrap();
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_POS_VEL
    );
    let enable_count = bus
        .tx_log()
        .iter()
        .filter(|frame| frame.data == damiao::CMD_ENABLE)
        .count();
    let snap = sup.fresh_snapshot(None).await.unwrap();
    let now = Instant::now();
    let replay = prepare_torque(
        &snap.owner,
        conn,
        generation,
        Some(snap.obs.epoch_id),
        true,
        4,
        sup.capture_admission_stamp(),
        now,
        now + COMMAND_TIMEOUT,
    )
    .unwrap();
    drop(snap);
    let reply = exec
        .submit_transition_async(
            replay.client,
            replay.client_seq,
            replay.authority,
            replay.deadline,
            TransitionOp::TorqueOn,
        )
        .await
        .unwrap();
    assert!(
        matches!(
            reply,
            Reply::Refused {
                code: "MIT_UNQUALIFIED",
                ..
            }
        ),
        "{reply:?}"
    );

    assert_eq!(
        bus.tx_log()
            .iter()
            .filter(|f| f.data == damiao::CMD_ENABLE)
            .count(),
        enable_count,
    );

    let rearm = command_enable(&sup, conn, generation, 5).await;
    assert!(
        matches!(
            rearm,
            TorqueWsOutcome::Accepted {
                is_torqued: true,
                ..
            }
        ),
        "{rearm:?}"
    );
    let stop_before = sup.stop_generation();
    let stop = sup
        .urgent_stop(UrgentStop {
            connection: conn.to_holder_label(),
            lease_generation: generation,
            epoch: Some(sup.get_observation().await.epoch_id),
            request_id: 6,
            request_id_valid: true,
            body_error: None,
        })
        .await
        .unwrap();
    assert!(
        matches!(
            stop,
            UrgentStopOutcome::Applied { stop_generation, is_torqued: true, .. }
                if stop_generation > stop_before
        ),
        "{stop:?}"
    );
    tokio::task::spawn_blocking(move || exec.emergency_disable_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_disabled_restart_preserves_mode_until_qualification() {
    let (sup, bus) = mount(true, false).await;
    let exec = start(&sup).await;
    assert!(!sup.get_observation().await.is_torqued);
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert!(!bus.with(|state| state.motors[J4].enabled));
    assert_eq!(mode_writes(&bus), 0);
    // Startup feedback is insufficient for a bare handback. The refusal must retain
    // the executor and leave the motor's physical mode untouched.
    let refused = sup.handback_to_legacy(COMMAND_TIMEOUT).await.unwrap_err();
    assert!(
        matches!(
            refused,
            ArmError::Rejected { ref code, .. } if code == "HANDBACK_REQUIRES_LIVE_RECEIVER"
        ),
        "{refused:?}"
    );
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert_eq!(mode_writes(&bus), 0);
    tokio::task::spawn_blocking(move || exec.stop_and_join())
        .await
        .unwrap();
}

async fn owner_status(sup: &Arc<ArmSupervisor>) -> OwnerStatusResponse {
    get_owner_status(State(sup.clone())).await.0
}

async fn wait_for(check: impl Fn() -> bool) {
    let deadline = Instant::now() + COMMAND_TIMEOUT;
    while !check() {
        assert!(Instant::now() < deadline, "condition did not become true");
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

async fn shutdown_detached(sup: &Arc<ArmSupervisor>) {
    assert_eq!(
        sup.emergency_process_exit_disable_until(Instant::now() + COMMAND_TIMEOUT)
            .await,
        PanicDisableOutcome::Confirmed
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_energized_restart_enters_safe_hold_and_preserves_mode() {
    let (sup, bus) = mount(true, true).await;
    bus.clear_log();
    assert!(sup
        .start_executor(ExecutorConfig::for_tests(PERIOD))
        .await
        .is_err());
    wait_for(|| sup.is_detached_safe_hold_active()).await;
    let status = owner_status(&sup).await;
    assert_eq!(status.start_state, "energized");
    assert_eq!(status.safe_hold_reason, Some("startup_energized"));
    assert!(sup.observation().await.unwrap().is_torqued);
    assert!(bus.with(|state| state.motors[J4].enabled));
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert_eq!(mode_writes(&bus), 0);
    assert!(!bus
        .tx_log()
        .iter()
        .any(|frame| frame.data == damiao::CMD_DISABLE));
    let router = armd::create_router(sup.clone(), armd::OperatorAuth::disabled());
    let refusal = router
        .oneshot(
            Request::post("/api/v1/torque")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"enable":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(refusal.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = to_bytes(refusal.into_body(), 4096).await.unwrap();
    let body: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(body["code"], "INTERNAL_FAULT");
    shutdown_detached(&sup).await;
}

#[derive(Clone, Copy)]
enum SilentRecovery {
    AllDisarmed,
    AllEnergized,
    PartialOff,
    PartialOn,
}

// Startup is a synchronous wait inside its owner task. Unmute the fixture
// on assertion failure so the test runtime can still join that task.
struct WakeOnDrop(FakeBus);

impl Drop for WakeOnDrop {
    fn drop(&mut self) {
        self.0.with(|state| {
            for motor in &mut state.motors {
                motor.silent = false;
            }
        });
    }
}

async fn silent_start_powers_on(recovery: SilentRecovery) {
    let (sup, bus) = mount(false, false).await;
    let _wake = WakeOnDrop(bus.clone());
    let survey_attempts = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let owner_weak = Arc::downgrade(&sup);
    bus.with(|state| {
        for motor in &mut state.motors {
            motor.silent = true;
        }
        let attempts = survey_attempts.clone();
        state.on_tx = Some(Arc::new(move || {
            if owner_weak.upgrade().is_some_and(|owner| !owner.test_estop_latched()) {
                attempts.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        }));
    });
    bus.clear_log();
    let owner = sup.clone();
    let start = tokio::spawn(async move {
        owner
            .start_executor(ExecutorConfig::for_tests(PERIOD))
            .await
    });
    let deadline = Instant::now() + COMMAND_TIMEOUT;
    while owner_status(&sup).await.start_state != "silent" {
        assert!(Instant::now() < deadline, "silent survey did not publish");
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let request = ConnectionHandle::from_ws_id(1).unwrap();
    let error = sup
        .torque_ws(
            request,
            0,
            None,
            true,
            1,
            Ok(true),
            OwnerAuthPolicy::None,
            OperatorGrant::unenforced(),
            sup.capture_admission_stamp(),
        )
        .await
        .unwrap_err();
    assert!(
        matches!(error, ArmError::Rejected { ref code, ref message, .. }
        if code == "ARM_SILENT" && message.contains("Check motor power and bus connections"))
    );
    assert!(!start.is_finished());
    assert!(bus
        .tx_log()
        .iter()
        .all(|frame| frame.id == 0x7ff && frame.data[2] == 0xcc));

    bus.with(|state| {
        state.motors[0].silent = false;
        state.motors[0].enabled = matches!(recovery, SilentRecovery::PartialOn);
    });
    // Commissioning transmits only survey queries before the startup SAFE-HOLD
    // latch. Status polling after that latch belongs to the periodic writer.
    let survey_txs = || survey_attempts.load(std::sync::atomic::Ordering::Relaxed);
    // The second whole survey only gets J1. Wait until all seven queries have
    // been sent before waking the other motors for the third survey.
    if !matches!(recovery, SilentRecovery::PartialOn) {
        wait_for(|| survey_txs() >= 14).await;
        let status = owner_status(&sup).await;
        assert!(!start.is_finished());
        assert!(!status.writer_hung);
        assert_eq!(status.start_state, "silent");
        if matches!(
            recovery,
            SilentRecovery::AllDisarmed | SilentRecovery::AllEnergized
        ) {
            bus.with(|state| {
                for motor in &mut state.motors {
                    motor.silent = false;
                    motor.enabled = matches!(recovery, SilentRecovery::AllEnergized);
                }
            });
        }
    }
    let outcome = tokio::time::timeout(COMMAND_TIMEOUT, start)
        .await
        .unwrap()
        .unwrap();
    let status = owner_status(&sup).await;
    if matches!(
        recovery,
        SilentRecovery::PartialOff | SilentRecovery::PartialOn
    ) {
        assert_eq!(
            survey_txs(),
            if matches!(recovery, SilentRecovery::PartialOn) {
                14
            } else {
                21
            }
        );
        assert!(outcome.is_err());
        assert_eq!(status.start_state, "contradictory");
        assert_eq!(status.safe_hold_reason, Some("startup_energized"));
        bus.with(|state| {
            for motor in &mut state.motors {
                motor.silent = false;
            }
        });
        shutdown_detached(&sup).await;
    } else if matches!(recovery, SilentRecovery::AllEnergized) {
        assert!(outcome.is_err());
        assert_eq!(status.start_state, "energized");
        assert_eq!(status.safe_hold_reason, Some("startup_energized"));
        shutdown_detached(&sup).await;
    } else {
        let exec = outcome.unwrap();
        assert_eq!(status.start_state, "disarmed_confirmed");
        assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
        exec.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn silent_start_with_staggered_boot_becomes_disarmed() {
    silent_start_powers_on(SilentRecovery::AllDisarmed).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn silent_start_with_staggered_boot_becomes_energized() {
    silent_start_powers_on(SilentRecovery::AllEnergized).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn silent_start_followed_by_two_partial_surveys_becomes_contradictory() {
    silent_start_powers_on(SilentRecovery::PartialOff).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn silent_start_followed_by_partial_on_enters_safe_hold_without_another_survey() {
    silent_start_powers_on(SilentRecovery::PartialOn).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn faulted_start_refuses_enable_with_joint_cause_and_fix() {
    use armd::rt_core::requests::lease::LeaseClearFaultOutcome;

    let clock = Arc::new(PacedMockClock::new());
    let (sup, bus) = mount_with_clock(false, false, Some(clock.mock())).await;
    let profile = mit_profile();
    bus.with(|state| {
        for (motor, &position) in state.motors.iter_mut().zip(profile.resting_positions()) {
            motor.q = position;
        }
        state.motors[J4].state_override = Some(0xd);
        state.push_all_feedback();
    });
    bus.clear_log();
    let exec = start_paced(&sup, clock).await;
    assert_eq!(owner_status(&sup).await.start_state, "faulted");
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    exec.open_connection_sync(conn.id()).unwrap().unwrap();
    let _sink = exec
        .register_connection_reply_sink(
            ClientId(conn.id()),
            Arc::new(|_, _| DeliveryDecision::Delivered),
            Some(16),
        )
        .unwrap();
    let LeaseOutcome::Granted { generation, .. } = sup
        .acquire_lease_ws(conn, "faulted startup", 1)
        .await
        .unwrap()
    else {
        panic!("startup lease was not granted");
    };
    let TorqueWsOutcome::Rejected { error, .. } = command_enable(&sup, conn, generation, 2).await
    else {
        panic!("faulted startup admitted enable");
    };
    assert_eq!(error.code.as_deref(), Some("MOTOR_FAULT"));
    assert!(
        error.message.contains(&mit_profile().joint_names[J4]),
        "{}",
        error.message
    );
    assert!(
        error.message.contains("CAN Communication Loss"),
        "{}",
        error.message
    );
    assert!(
        error.message.contains("clear the fault in the cockpit"),
        "{}",
        error.message
    );
    assert_eq!(bus.with(|state| state.motors[J4].state_override), Some(0xd));
    assert!(!bus
        .tx_log()
        .iter()
        .any(|frame| frame.data == damiao::CMD_ENABLE || frame.data == damiao::CMD_CLEAR_FAULTS));
    let epoch = sup.get_observation().await.epoch_id;
    let clear = |epoch| {
        sup.clear_fault_ws(
            conn,
            generation,
            Some(epoch),
            true,
            None,
            false,
            OwnerAuthPolicy::ClearFault,
            OperatorGrant::unenforced(),
        )
    };
    assert!(matches!(
        clear(epoch + 1).await.unwrap().unwrap(),
        LeaseClearFaultOutcome::EpochMismatch { .. }
    ));
    assert_eq!(bus.with(|state| state.motors[J4].state_override), Some(0xd));
    bus.with(|state| state.push_all_feedback());
    let confirmed = clear(epoch).await.unwrap().unwrap();
    assert!(matches!(confirmed, LeaseClearFaultOutcome::Cleared { .. }), "{confirmed:?}");
    assert_eq!(bus.with(|state| state.motors[J4].state_override), None);
    assert!(bus.tx_log().iter().any(|frame| frame.data == damiao::CMD_CLEAR_FAULTS));
    readiness(false);
    let after_clear = command_enable(&sup, conn, generation, 3).await;
    assert!(
        matches!(after_clear, TorqueWsOutcome::Rejected { ref error, .. }
            if error.message.contains("MIT_UNQUALIFIED")),
        "{after_clear:?}"
    );
    exec.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_safe_hold_refreshes_stale_on_axes_before_holding() {
    let (sup, bus) = mount(false, true).await;
    const SILENT: usize = 1;
    bus.with(|state| {
        state.motors[SILENT].silent = true;
        state.status_reply_delay = Duration::from_micros(270);
        state.position_reply_delay = Duration::from_micros(270);
    });
    bus.clear_log();
    assert!(sup.start_executor(ExecutorConfig::for_tests(PERIOD)).await.is_err());
    wait_for(|| bus.with(|state| state.motors.iter().enumerate()
        .all(|(axis, motor)| axis == SILENT || motor.commands >= 2))).await;
    let frames = bus.tx_log();
    let survey = (1..=7).map(damiao::build_refresh_frame).collect::<Vec<_>>();
    // First release only polls. The silent-axis poll is the final TX in each
    // subsequent release, after measured holds to the six responding axes.
    assert_eq!(&frames[..7], survey.as_slice());
    assert_eq!(&frames[7..14], survey.as_slice());
    let next_poll = frames[14..].iter().position(|frame| *frame == survey[SILENT]).unwrap();
    assert_eq!(next_poll, 6);
    assert!(frames[14..20].iter().all(|frame| frame.id != 0x7ff));
    assert_eq!(owner_status(&sup).await.unheld_axis_mask, 1 << SILENT);
    assert_eq!(bus.with(|state| state.motors[SILENT].commands), 0);
    bus.with(|state| state.motors[SILENT].silent = false);
    shutdown_detached(&sup).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_safe_hold_confirms_estop_after_polls_restore_full_hold() {
    let (sup, bus) = mount(false, true).await;
    bus.with(|state| {
        state.motors[6].additional_status_delay = Duration::from_millis(140);
        state.status_reply_delay = Duration::from_micros(270);
        state.position_reply_delay = Duration::from_micros(270);
    });
    bus.clear_log();
    assert!(sup.start_executor(ExecutorConfig::for_tests(PERIOD)).await.is_err());
    let poll = damiao::build_refresh_frame(1);
    wait_for(|| bus.with(|state| state.motors.iter().all(|motor| motor.commands >= 2))).await;
    assert!(bus.tx_log().iter().filter(|&&frame| frame == poll).count() >= 2);
    let (state, _) = sup.trigger_e_stop_checked().await.unwrap();
    assert_eq!(state, armd::SafetyState::EStop);
    assert_eq!(owner_status(&sup).await.unheld_axis_mask, 0);
    shutdown_detached(&sup).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_safe_hold_polls_an_unheld_axis_and_detects_its_loss() {
    let (sup, bus) = mount(false, true).await;
    const UNHELD: usize = 1;
    bus.with(|state| {
        state.motors[UNHELD].state_override = Some(2);
        state.status_reply_delay = Duration::from_micros(270);
        state.position_reply_delay = Duration::from_micros(270);
    });
    bus.clear_log();
    assert!(sup.start_executor(ExecutorConfig::for_tests(PERIOD)).await.is_err());
    let poll = damiao::build_refresh_frame((UNHELD + 1) as u16);
    wait_for(|| bus.tx_log().iter().filter(|&&frame| frame == poll).count() >= 28).await;
    assert!(!owner_status(&sup).await.bus_loss_latched);
    let polls_before_on = bus.tx_log().iter().filter(|&&frame| frame == poll).count();
    bus.with(|state| state.motors[UNHELD].state_override = Some(1));
    wait_for(|| bus.tx_log().iter().filter(|&&frame| frame == poll).count() >= polls_before_on + 3).await;
    assert_eq!(bus.with(|state| state.motors[UNHELD].commands), 0);
    bus.with(|state| state.motors[UNHELD].silent = true);
    let deadline = Instant::now() + COMMAND_TIMEOUT;
    while !owner_status(&sup).await.bus_loss_latched {
        assert!(Instant::now() < deadline, "loss of the polled axis did not latch");
        tokio::time::sleep(PERIOD).await;
    }
    bus.with(|state| {
        state.motors[UNHELD].silent = false;
        state.motors[UNHELD].state_override = None;
    });
    shutdown_detached(&sup).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_safe_hold_drops_off_axis_and_never_holds_unknown_axis() {
    let (sup, bus) = mount(false, true).await;
    const UNKNOWN: usize = 1;
    const DROPPED: usize = 0;
    const J7: usize = 6;
    bus.with(|state| {
        state.motors[UNKNOWN].state_override = Some(2);
        state.status_reply_delay = Duration::from_micros(270);
        state.position_reply_delay = Duration::from_micros(270);
    });
    bus.clear_log();
    assert!(sup
        .start_executor(ExecutorConfig::for_tests(PERIOD))
        .await
        .is_err());
    wait_for(|| {
        bus.with(|state| state.motors[DROPPED].commands >= 2 && state.motors[J7].commands >= 2)
    })
    .await;
    assert_eq!(owner_status(&sup).await.unheld_axis_mask, 1 << UNKNOWN);
    assert_eq!(bus.with(|state| state.motors[UNKNOWN].commands), 0);
    assert!(matches!(
        sup.trigger_e_stop_checked().await,
        Err(armd::ArmError::Rejected { ref code, .. }) if code == "ESTOP_UNCONFIRMED"
    ));

    bus.with(|state| state.motors[DROPPED].enabled = false);
    let deadline = Instant::now() + COMMAND_TIMEOUT;
    while owner_status(&sup).await.unheld_axis_mask & (1 << DROPPED) == 0 {
        assert!(Instant::now() < deadline, "Off axis did not drop");
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let (dropped_count, j7_count) = bus.with(|state| {
        state.motors[DROPPED].enabled = true;
        state.push_feedback(DROPPED);
        (state.motors[DROPPED].commands, state.motors[J7].commands)
    });
    wait_for(|| bus.with(|state| state.motors[J7].commands >= j7_count + 2)).await;
    assert_eq!(
        bus.with(|state| state.motors[DROPPED].commands),
        dropped_count
    );
    assert_eq!(bus.with(|state| state.motors[UNKNOWN].commands), 0);
    assert_eq!(
        owner_status(&sup).await.unheld_axis_mask,
        (1 << UNKNOWN) | (1 << DROPPED)
    );
    assert!(!bus
        .tx_log()
        .iter()
        .any(|frame| frame.data == damiao::CMD_ENABLE));
    bus.with(|state| state.motors[UNKNOWN].state_override = None);
    shutdown_detached(&sup).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn silent_wait_refuses_rest_enable_latches_estop_and_revokes_cleanly() {
    let (sup, bus) = mount(false, false).await;
    let _wake = WakeOnDrop(bus.clone());
    bus.with(|state| {
        for motor in &mut state.motors {
            motor.silent = true;
        }
    });
    bus.clear_log();
    let owner = sup.clone();
    let start = tokio::spawn(async move {
        owner
            .start_executor(ExecutorConfig::for_tests(PERIOD))
            .await
    });
    wait_for(|| sup.startup_bus_silent()).await;

    let app = armd::create_router(sup.clone(), armd::OperatorAuth::disabled());
    let status = app
        .clone()
        .oneshot(
            Request::get("/api/v1/owner/status")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(status.status(), StatusCode::OK);
    let body = to_bytes(status.into_body(), 8192).await.unwrap();
    let body: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(body["start_state"], "silent");
    assert_eq!(body["effective_owner"], "transferring");

    let refused = app
        .clone()
        .oneshot(
            Request::post("/api/v1/torque")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"enable":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(refused.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = to_bytes(refused.into_body(), 4096).await.unwrap();
    let body: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(body["code"], "ARM_SILENT");
    assert_eq!(
        body["message"],
        "Arm not powered / bus silent. Check motor power and bus connections."
    );

    let (requested, latched) = sup.estop_state.snapshot();
    assert!(!latched);
    assert_silent_wait_ws_estop(app.clone(), &sup).await;
    assert_eq!(sup.estop_state.snapshot(), (requested + 1, true));

    let estop = tokio::time::timeout(
        COMMAND_TIMEOUT,
        app.oneshot(
            Request::post("/api/v1/safety/e_stop")
                .body(Body::empty())
                .unwrap(),
        ),
    )
    .await
    .expect("SilentWait must return an E-stop receipt without waiting for Ready")
    .unwrap();
    assert_eq!(estop.status(), StatusCode::ACCEPTED);
    let body = to_bytes(estop.into_body(), 4096).await.unwrap();
    let body: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(body["safety_state"], "EStop");
    assert_eq!(body["epoch_id"], sup.estop_epoch());
    assert_eq!(body["latched"], true);
    assert_eq!(body["hardware_confirmed"], false);
    assert_eq!(sup.estop_state.snapshot(), (requested + 2, true));
    assert!(matches!(
        sup.trigger_e_stop_checked().await,
        Err(ArmError::Rejected { status: 503, code, .. }) if code == "ESTOP_UNCONFIRMED"
    ));
    assert!(!start.is_finished());

    // The daemon uses this entry point for SIGTERM during startup.
    sup.revoke_startup_activation();
    assert!(tokio::time::timeout(COMMAND_TIMEOUT, start)
        .await
        .unwrap()
        .unwrap()
        .is_err());
    assert!(sup.executor_handle().is_none());
    assert!(!sup.has_detached_safe_hold());
    assert!(sup.legacy_safe_hold_control().silent_startup_cancel_completed());
    // SilentWait is allowed to survey. E-stop and startup cancellation must add
    // no actuator frames, including disable, hold, and register writes.
    let probe_frames: Vec<_> = (1..=7).map(damiao::build_refresh_frame).collect();
    let tx_log = bus.tx_log();
    assert!(tx_log.starts_with(&probe_frames), "{tx_log:?}");
    assert!(
        tx_log.iter().all(|frame| probe_frames.contains(frame)),
        "{tx_log:?}"
    );
    assert!(sup.test_estop_latched());
}

async fn assert_silent_wait_ws_estop(app: axum::Router, sup: &ArmSupervisor) {
    use futures_util::{SinkExt, StreamExt};
    use serde_json::{json, Value};
    use tokio::io::DuplexStream;
    use tokio_tungstenite::tungstenite::Message;

    struct DuplexListener(Option<DuplexStream>);

    impl axum::serve::Listener for DuplexListener {
        type Io = DuplexStream;
        type Addr = ();

        async fn accept(&mut self) -> (DuplexStream, ()) {
            match self.0.take() {
                Some(stream) => (stream, ()),
                None => std::future::pending().await,
            }
        }

        fn local_addr(&self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let (client, server) = tokio::io::duplex(16_384);
    let server = tokio::spawn(async move {
        axum::serve(DuplexListener(Some(server)), app).await.unwrap();
    });
    tokio::time::timeout(COMMAND_TIMEOUT, async {
        let (mut ws, upgrade) =
            tokio_tungstenite::client_async("ws://localhost/api/v1/ws?obs_hz=5", client)
                .await
                .expect("SilentWait WebSocket upgrade");
        assert_eq!(upgrade.status(), StatusCode::SWITCHING_PROTOCOLS);

        let requests = [
            json!({"type":"acquire_lease", "seq":1}),
            json!({"type":"command", "path":"/api/v1/torque", "request_id":2, "body":{"enable":true}}),
            json!({"type":"estop", "request_id":3}),
        ];
        let protection = ["lease_rejected", "command_reject", "epoch_sync"];
        for (request, reply_type) in requests.into_iter().zip(protection) {
            ws.send(Message::Text(request.to_string().into())).await.unwrap();
            let reply = loop {
                let message = ws.next().await.expect("socket closed").expect("socket error");
                if let Message::Text(text) = message {
                    let reply: Value = serde_json::from_str(&text).unwrap();
                    if reply["type"] == reply_type {
                        break reply;
                    }
                }
            };
            match reply_type {
                "lease_rejected" => assert_eq!(reply["seq"], 1),
                "command_reject" => assert_eq!(reply["request_id"], 2),
                "epoch_sync" => {
                    assert_eq!(reply["request_id"], 3);
                    assert_eq!(reply["safety_state"], "EStop");
                    assert_eq!(reply["epoch_id"], sup.estop_epoch());
                    assert_eq!(reply["latched"], true);
                    assert_eq!(reply["hardware_confirmed"], false);
                    continue;
                }
                _ => unreachable!(),
            }
            assert_eq!(reply["status"], 503);
            assert_eq!(reply["code"], "ARM_SILENT");
        }
        ws.close(None).await.unwrap();
    })
    .await
    .expect("SilentWait WebSocket must respond without waiting for Ready");
    server.abort();
    let _ = server.await;
}
