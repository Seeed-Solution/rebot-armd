#![cfg(feature = "testing")]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::FeetechArmDriver;
use armd::model::ArmConfig;
use armd::protocol::feetech::*;
use armd::rt_core::broker::{Authority, ClientId, Reply, TransitionOp};
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PanicPolicy, PersistTestHooks};
use armd::safety::FaultCode;
use armd::transport::{BoundedIoError, DriverClock, MockClock, Transport, TransportError};
use armd::ArmSupervisor;
use axum::body::Body;
use axum::http::{Request, StatusCode};
use serde_json::Value;
use tower::ServiceExt;

const AXES: usize = 6;
const FIRST_ID: u8 = 1;
const RELEASE_PERIOD: Duration = Duration::from_millis(20);

struct BusWire {
    regs: [[u8; 128]; AXES],
    rx: Vec<u8>,
    silent_mask: u8,
    goals: u64,
    disables: u64,
    torque_off_reads: u64,
    total_writes: u64,
    closed: bool,
}

impl BusWire {
    fn new_at_rest(cfg: &ArmConfig) -> Self {
        let servo_cfg = cfg.feetech.as_ref().expect("SO-ARM101 feetech config");
        let mut regs = [[0u8; 128]; AXES];
        for (axis, (reg, &pos)) in regs.iter_mut().zip(&cfg.home_positions).enumerate() {
            let calib = &servo_cfg.joints[axis];
            let raw = calib.rad_to_steps(pos);
            reg[usize::from(REG_PRESENT_POSITION)..][..2].copy_from_slice(&raw.to_le_bytes());
            reg[usize::from(REG_GOAL_POSITION)..][..2].copy_from_slice(&raw.to_le_bytes());
            reg[usize::from(REG_MODEL_L)..][..2]
                .copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
            reg[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2].copy_from_slice(&4095u16.to_le_bytes());
            let current = calib
                .protection_current_raw
                .unwrap_or(servo_cfg.protection_current_raw);
            reg[usize::from(REG_PROTECTION_CURRENT_L)..][..2]
                .copy_from_slice(&current.to_le_bytes());
            reg[usize::from(REG_OVERLOAD_TORQUE)] = calib.overload_torque_raw.unwrap_or(40);
            reg[usize::from(REG_PRESENT_VOLTAGE)] = 120;
            reg[usize::from(REG_PRESENT_TEMPERATURE)] = 30;
            reg[usize::from(REG_LOCK)] = 1;
        }
        Self {
            regs,
            rx: Vec::new(),
            silent_mask: 0,
            goals: 0,
            disables: 0,
            torque_off_reads: 0,
            total_writes: 0,
            closed: false,
        }
    }

    fn set_axis_rad(&mut self, cfg: &ArmConfig, axis: usize, pos: f32) {
        let calib = &cfg.feetech.as_ref().unwrap().joints[axis];
        let raw = calib.rad_to_steps(pos);
        self.regs[axis][usize::from(REG_PRESENT_POSITION)..][..2]
            .copy_from_slice(&raw.to_le_bytes());
    }

    fn push_reply(&mut self, id: u8, error: u8, params: &[u8]) {
        let len = (params.len() + 2) as u8;
        let checksum = calculate_checksum(id, len, error, params);
        self.rx.extend_from_slice(&[0xff, 0xff, id, len, error]);
        self.rx.extend_from_slice(params);
        self.rx.push(checksum);
    }

    fn handle_packet(&mut self, packet: &[u8]) -> Result<(), BoundedIoError> {
        if packet.len() < 6 || packet[0] != 0xff || packet[1] != 0xff {
            return Err(BoundedIoError::WriteZero);
        }
        let id = packet[2];
        let inst = packet[4];
        let params = &packet[5..packet.len() - 1];

        self.total_writes += 1;
        self.rx.extend_from_slice(packet);

        match inst {
            INST_PING => {
                let axis = usize::from(id.saturating_sub(FIRST_ID));
                if axis < AXES && self.silent_mask & (1 << axis) == 0 {
                    self.push_reply(id, 0, &[]);
                }
            }
            INST_READ if params.len() == 2 => {
                let axis = usize::from(id.saturating_sub(FIRST_ID));
                let reg = usize::from(params[0]);
                let len = usize::from(params[1]);
                if axis < AXES && self.silent_mask & (1 << axis) == 0 && reg + len <= 128 {
                    let data = self.regs[axis][reg..reg + len].to_vec();
                    self.push_reply(id, 0, &data);
                }
            }
            INST_SYNC_READ if params.len() >= 3 => {
                let reg = usize::from(params[0]);
                let len = usize::from(params[1]);
                for &sid in &params[2..] {
                    let axis = usize::from(sid.saturating_sub(FIRST_ID));
                    if axis < AXES && self.silent_mask & (1 << axis) == 0 && reg + len <= 128 {
                        if params[0] == REG_TORQUE_ENABLE
                            && len >= 3
                            && self.regs[axis][usize::from(REG_TORQUE_ENABLE)] == 0
                        {
                            self.torque_off_reads += 1;
                        }
                        let data = self.regs[axis][reg..reg + len].to_vec();
                        self.push_reply(sid, 0, &data);
                    }
                }
            }
            INST_WRITE if params.len() >= 2 => {
                let reg = usize::from(params[0]);
                let data = &params[1..];
                if id == BROADCAST_ID {
                    for axis in 0..AXES {
                        if reg + data.len() <= 128 {
                            self.regs[axis][reg..reg + data.len()].copy_from_slice(data);
                        }
                    }
                    if params[0] == REG_TORQUE_ENABLE && data.first() == Some(&0) {
                        self.disables += 1;
                    }
                } else {
                    let axis = usize::from(id.saturating_sub(FIRST_ID));
                    if axis < AXES && reg + data.len() <= 128 {
                        self.regs[axis][reg..reg + data.len()].copy_from_slice(data);
                        if params[0] == REG_TORQUE_ENABLE && data.first() == Some(&0) {
                            self.disables += 1;
                        }
                        if self.silent_mask & (1 << axis) == 0 {
                            self.push_reply(id, 0, &[]);
                        }
                    }
                }
            }
            INST_SYNC_WRITE if params.len() >= 2 => {
                let reg = usize::from(params[0]);
                let width = usize::from(params[1]);
                let mut wrote_disable = false;
                let mut wrote_goal = false;
                for row in params[2..].chunks_exact(1 + width) {
                    let axis = usize::from(row[0].saturating_sub(FIRST_ID));
                    let data = &row[1..];
                    if axis < AXES && reg + width <= 128 {
                        self.regs[axis][reg..reg + width].copy_from_slice(data);
                        if params[0] == REG_GOAL_POSITION {
                            self.regs[axis][usize::from(REG_TORQUE_ENABLE)] = 1;
                            wrote_goal = true;
                        } else if params[0] == REG_TORQUE_ENABLE && data.first() == Some(&0) {
                            wrote_disable = true;
                        }
                    }
                }
                if wrote_goal {
                    self.goals += 1;
                }
                if wrote_disable {
                    self.disables += 1;
                }
            }
            _ => {}
        }
        Ok(())
    }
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
            std::thread::sleep(duration.min(Duration::from_millis(2)));
            self.mock.advance(duration);
        }
    }
}

struct ScriptedBus {
    wire: Arc<Mutex<BusWire>>,
    clock: Option<MockClock>,
}

impl ScriptedBus {
    fn wall(wire: Arc<Mutex<BusWire>>) -> Self {
        Self { wire, clock: None }
    }

    fn with_clock(wire: Arc<Mutex<BusWire>>, clock: MockClock) -> Self {
        Self {
            wire,
            clock: Some(clock),
        }
    }

    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, MockClock::now)
    }
}

impl Drop for ScriptedBus {
    fn drop(&mut self) {
        self.wire.lock().unwrap().closed = true;
    }
}

impl Transport for ScriptedBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.clock
            .as_ref()
            .map(|c| Arc::new(c.clone()) as Arc<dyn DriverClock>)
    }

    fn supports_bounded_io(&self) -> bool {
        true
    }

    fn tx_wire_budget(&self, _len: usize) -> Duration {
        Duration::from_micros(100)
    }

    fn tx_wire_min_time(&self, _len: usize) -> Duration {
        Duration::ZERO
    }

    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }

    fn write_bounded_fenced(
        &mut self,
        buf: &[u8],
        deadline: Instant,
        pre_write_check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if !pre_write_check() {
            return Err(BoundedIoError::Fenced);
        }
        if self.now() >= deadline {
            return Err(BoundedIoError::BudgetExhausted);
        }
        let mut wire = self.wire.lock().unwrap();
        wire.handle_packet(buf)
    }

    fn read_bounded(&mut self, buf: &mut [u8], deadline: Instant) -> Result<usize, BoundedIoError> {
        let n = self.try_read_nonblocking(buf)?;
        if n == 0 {
            if let Some(rem) = deadline.checked_duration_since(self.now()) {
                let step = rem.min(Duration::from_millis(1));
                if let Some(clock) = &self.clock {
                    clock.advance(step);
                } else {
                    std::thread::sleep(step);
                }
            }
            return self.try_read_nonblocking(buf);
        }
        Ok(n)
    }

    fn read_bounded_fenced(
        &mut self,
        buf: &mut [u8],
        deadline: Instant,
        pre_read_check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        if !pre_read_check() {
            return Err(BoundedIoError::Fenced);
        }
        self.read_bounded(buf, deadline)
    }

    fn try_read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, BoundedIoError> {
        let mut wire = self.wire.lock().unwrap();
        let n = buf.len().min(wire.rx.len());
        if n == 0 {
            return Ok(0);
        }
        buf[..n].copy_from_slice(&wire.rx[..n]);
        wire.rx.drain(..n);
        Ok(n)
    }

    fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
        self.wire.lock().unwrap().rx.clear();
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.try_read_nonblocking(buf)
            .map_err(|_| TransportError::Timeout)
    }

    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        self.wire
            .lock()
            .unwrap()
            .handle_packet(buf)
            .map_err(|_| TransportError::Timeout)?;
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn clear_input_buffer(&mut self) {
        self.wire.lock().unwrap().rx.clear();
    }
}

fn so_arm101_config() -> ArmConfig {
    let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    cfg.lease_timeout_ms = 60_000;
    let mut servo_cfg = cfg.feetech.clone().unwrap();
    servo_cfg.calibrated = true;
    let rest: Vec<_> = cfg
        .resting_positions()
        .iter()
        .zip(&servo_cfg.joints)
        .map(|(&q, calib)| calib.steps_to_rad(i32::from(calib.rad_to_steps(q))))
        .collect();
    cfg.home_positions.clone_from(&rest);
    cfg.resting_pose.as_mut().unwrap().positions = Some(rest);
    cfg.feetech = Some(servo_cfg);
    cfg
}

async fn until(label: &str, mut cond: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !cond() {
        assert!(Instant::now() < deadline, "condition timed out: {label}");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

async fn wait_release_available(sup: &Arc<ArmSupervisor>) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let axum::Json(status) =
            armd::api::rest::get_owner_status(axum::extract::State(sup.clone())).await;
        if status.safe_hold_release == Some("available") {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "safe_hold_release never became available (last={:?})",
            status.safe_hold_release
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

async fn setup_scheduled_feetech_in_safe_hold(
) -> (ArmConfig, Arc<ArmSupervisor>, Arc<Mutex<BusWire>>) {
    let cfg = so_arm101_config();
    let servo_cfg = cfg.feetech.clone().unwrap();
    let wire = Arc::new(Mutex::new(BusWire::new_at_rest(&cfg)));
    let driver = FeetechArmDriver::new(
        ScriptedBus::wall(wire.clone()),
        (FIRST_ID..FIRST_ID + AXES as u8).collect(),
    )
    .with_config(servo_cfg)
    .with_calibrated(true)
    .with_gripper_index(cfg.gripper_index())
    .with_tx_echo(Some(true))
    .with_feetech_qualification();

    let sup = Arc::new(
        ArmSupervisor::new_with_feetech_qualification(cfg.clone(), true)
            .with_driver(Box::new(driver)),
    );
    sup.set_lease_enabled(false).await;
    let mut exec_cfg = ExecutorConfig::for_tests(RELEASE_PERIOD);
    exec_cfg.panic_policy = PanicPolicy::StopExecutor;
    let tail_panic = Arc::new(AtomicBool::new(false));
    let handle = sup
        .start_executor_with_hooks(
            exec_cfg,
            PersistTestHooks {
                panic_in_release_tail_once: Some(tail_panic.clone()),
                ..Default::default()
            },
        )
        .await
        .expect("executor startup");
    handle.open_connection_async(1).await.unwrap().unwrap();

    let obs0 = sup.observation().await.expect("initial observation");
    let authority = Authority {
        epoch: obs0.epoch_id,
        ..Authority::default()
    };

    // Enable torque over real 50 Hz scheduled executor releases.
    let enable = handle
        .submit_transition_async(
            ClientId(1),
            1,
            authority,
            Instant::now() + Duration::from_secs(2),
            TransitionOp::TorqueOn,
        )
        .await
        .expect("TorqueOn submit");
    assert!(
        !matches!(enable, Reply::Refused { .. }),
        "TorqueOn failed: {enable:?}"
    );
    until("TorqueOn goals", || {
        let w = wire.lock().unwrap();
        w.regs
            .iter()
            .all(|r| r[usize::from(REG_TORQUE_ENABLE)] == 1)
            && w.goals > 0
    })
    .await;

    // Start SAFE-HOLD from settled, fresh at-rest feedback.
    let rest = cfg.resting_positions().to_vec();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let obs = sup.observation().await.expect("observation");
        let settled = obs.feedback_valid
            && obs
                .feedback_age_ms
                .iter()
                .all(|a| a.is_some_and(|ms| ms < 50))
            && obs.velocities.iter().all(|v| v.abs() < 0.01)
            && obs
                .positions
                .iter()
                .zip(&rest)
                .all(|(p, r)| (p - r).abs() < 0.01);
        if settled {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "arm never settled at rest after TorqueOn"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    // Let the 500 ms Feetech enable-drift monitor (feetech/rt.rs ENABLE_DRIFT_WINDOW) expire:
    // inside it a > 0.3 rad present-vs-goal step is a runaway and trips a protective
    // torque-off, which the off-rest case below would otherwise trigger.
    tokio::time::sleep(Duration::from_millis(600)).await;

    // Fail one executor release tail while energized: the executor has staged scheduled
    // releases, so the Feetech schedule stays enabled when the detached SAFE-HOLD writer
    // takes the driver.
    tail_panic.store(true, Ordering::Release);
    until("detached SAFE-HOLD", || {
        sup.is_detached_safe_hold_active() && sup.active_safe_hold_control().ticks() >= 2
    })
    .await;
    assert_eq!(
        wire.lock().unwrap().disables,
        0,
        "injected tail failure must send zero disable frames"
    );
    (cfg, sup, wire)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn scheduled_feetech_safe_hold_advances_feedback_holds_and_releases_at_rest() {
    let (_cfg, sup, wire) = setup_scheduled_feetech_in_safe_hold().await;
    let ctrl = sup.active_safe_hold_control();

    let obs_before = sup.observation().await.expect("SAFE-HOLD observation");
    let seqs_before = obs_before
        .safe_hold
        .as_ref()
        .unwrap()
        .feedback_sequences
        .clone();
    let hold_tx_before = ctrl.hold_tx_count();
    let goals_before = wire.lock().unwrap().goals;
    let ticks_before = ctrl.ticks();

    // Advance over N >= 10 SAFE-HOLD ticks (~200 ms) so both odd rest-rounds and even hold slots run.
    until("N hold ticks", || ctrl.ticks() >= ticks_before + 10).await;

    let obs_after = sup
        .observation()
        .await
        .expect("SAFE-HOLD observation after N ticks");
    let sh = obs_after.safe_hold.as_ref().expect("obs.safe_hold");
    assert_eq!(sh.feedback_sequences.len(), AXES);
    for axis in 0..AXES {
        assert!(
            sh.feedback_sequences[axis] > seqs_before[axis],
            "axis {axis} feedback_seq did not advance: {} -> {}",
            seqs_before[axis],
            sh.feedback_sequences[axis]
        );
    }
    assert!(
        ctrl.hold_tx_count() > hold_tx_before,
        "hold_tx_count did not advance: {hold_tx_before} -> {}",
        ctrl.hold_tx_count()
    );
    assert!(
        wire.lock().unwrap().goals > goals_before,
        "scheduled Feetech hold goal TX did not reach bus"
    );

    // obs.fault / obs.faults present with non-recoverable status and static repair text.
    let fault = obs_after
        .fault
        .expect("obs.fault must be populated in SAFE-HOLD");
    assert_eq!(fault.code, FaultCode::Other);
    assert!(!fault.recoverable);
    assert!(fault.message.as_str().contains("control_panic"));
    assert!(fault.message.as_str().contains("SAFE-HOLD Release"));
    assert!(fault.message.as_str().contains("at rest"));
    assert!(fault.message.as_str().contains("restart"));
    assert!(obs_after.faults.as_slice().contains(&FaultCode::Other));

    // Wait for verified-rest availability, then POST /api/v1/safety/safe_hold_release.
    wait_release_available(&sup).await;

    let auth = armd::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = armd::api::create_router_with_auth(sup.clone(), auth);
    let req = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty())
        .unwrap();
    let resp = tokio::time::timeout(Duration::from_secs(3), router.oneshot(req))
        .await
        .expect("safe_hold_release timed out")
        .unwrap();
    let status = resp.status();
    let body = axum::body::to_bytes(resp.into_body(), 4096).await.unwrap();
    assert_eq!(
        status,
        StatusCode::NO_CONTENT,
        "expected 204 from safe_hold_release, got {status}: {}",
        String::from_utf8_lossy(&body)
    );

    tokio::time::timeout(
        Duration::from_secs(1),
        sup.wait_for_safe_hold_release_close(),
    )
    .await
    .expect("SAFE-HOLD writer did not close after release");

    let (all_off, disables, off_reads, closed, writes_at_close) = {
        let w = wire.lock().unwrap();
        (
            w.regs
                .iter()
                .all(|r| r[usize::from(REG_TORQUE_ENABLE)] == 0),
            w.disables,
            w.torque_off_reads,
            w.closed,
            w.total_writes,
        )
    };
    assert!(
        all_off,
        "every servo must have TORQUE_ENABLE=0 after release"
    );
    assert_eq!(
        disables, 1,
        "expected exactly one SYNC_WRITE torque-off batch"
    );
    assert!(
        off_reads >= (AXES as u64) * 2,
        "expected >= 2 TORQUE_ENABLE=0 readbacks per axis, got {off_reads}"
    );
    assert!(
        closed,
        "transport must close after confirmed SAFE-HOLD release"
    );
    tokio::time::sleep(Duration::from_millis(50)).await;
    assert_eq!(wire.lock().unwrap().total_writes, writes_at_close);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn scheduled_feetech_safe_hold_release_refuses_off_rest_and_stale_with_zero_disable_frames() {
    let (cfg, sup, wire) = setup_scheduled_feetech_in_safe_hold().await;
    let ctrl = sup.active_safe_hold_control();

    // First wait for rest proof at rest pose.
    wait_release_available(&sup).await;

    let auth = armd::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();

    // Case 1: off-rest pose -> 409 off_rest and zero disable frames.
    let rest_j1 = cfg.resting_positions()[1];
    wire.lock().unwrap().set_axis_rad(&cfg, 1, rest_j1 + 0.5);
    let t0 = ctrl.ticks();
    until("off-rest ticks", || ctrl.ticks() >= t0 + 6).await;

    let router = armd::api::create_router_with_auth(sup.clone(), auth.clone());
    let req = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty())
        .unwrap();
    let resp = router.oneshot(req).await.unwrap();
    assert_eq!(resp.status(), StatusCode::CONFLICT);
    let body: Value =
        serde_json::from_slice(&axum::body::to_bytes(resp.into_body(), 4096).await.unwrap())
            .unwrap();
    assert_eq!(body["code"], "off_rest", "unexpected off-rest body: {body}");
    assert_eq!(
        wire.lock().unwrap().disables,
        0,
        "off-rest must send zero disable frames"
    );
    assert!(wire
        .lock()
        .unwrap()
        .regs
        .iter()
        .all(|r| r[usize::from(REG_TORQUE_ENABLE)] == 1));

    // Case 2: stale / silent bus -> refused and zero disable frames.
    wire.lock().unwrap().set_axis_rad(&cfg, 1, rest_j1);
    wait_release_available(&sup).await;
    wire.lock().unwrap().silent_mask = (1 << AXES) - 1;
    tokio::time::sleep(Duration::from_millis(160)).await;
    let t1 = ctrl.ticks();
    until("stale ticks", || ctrl.ticks() >= t1 + 2).await;

    let router = armd::api::create_router_with_auth(sup.clone(), auth);
    let req = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty())
        .unwrap();
    let resp = router.oneshot(req).await.unwrap();
    assert!(
        matches!(
            resp.status(),
            StatusCode::CONFLICT | StatusCode::SERVICE_UNAVAILABLE
        ),
        "expected refusal on stale/silent bus, got {}",
        resp.status()
    );
    let body: Value =
        serde_json::from_slice(&axum::body::to_bytes(resp.into_body(), 4096).await.unwrap())
            .unwrap();
    assert!(
        matches!(body["code"].as_str(), Some("stale_feedback" | "bus_loss")),
        "expected stale_feedback or bus_loss, got {body}"
    );
    assert_eq!(
        wire.lock().unwrap().disables,
        0,
        "stale bus must send zero disable frames"
    );
    assert!(wire
        .lock()
        .unwrap()
        .regs
        .iter()
        .all(|r| r[usize::from(REG_TORQUE_ENABLE)] == 1));

    // Restore bus and perform clean ProcessExit teardown so the background thread exits.
    wire.lock().unwrap().silent_mask = 0;
    let deadline = Instant::now() + Duration::from_secs(2);
    ctrl.request_process_exit_disable(deadline);
    let _ = ctrl.wait_process_exit_until(deadline);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn detached_safe_hold_released_at_rest_does_not_need_process_exit() {
    let cfg = so_arm101_config();
    let servo_cfg = cfg.feetech.clone().unwrap();
    let clock = Arc::new(PacedMockClock::new());
    let wire = Arc::new(Mutex::new(BusWire::new_at_rest(&cfg)));
    let driver = FeetechArmDriver::new(
        ScriptedBus::with_clock(wire.clone(), clock.mock()),
        (FIRST_ID..FIRST_ID + AXES as u8).collect(),
    )
    .with_config(servo_cfg)
    .with_calibrated(true)
    .with_gripper_index(cfg.gripper_index())
    .with_tx_echo(Some(true));

    let sup = Arc::new(
        ArmSupervisor::new_with_feetech_qualification(cfg, false)
            .with_driver(Box::new(driver)),
    );
    sup.set_lease_enabled(false).await;
    sup.enable_torque(sup.capture_admission_stamp())
        .await
        .expect("legacy TorqueOn");

    let mut exec_cfg = ExecutorConfig::for_tests(RELEASE_PERIOD);
    exec_cfg.panic_policy = PanicPolicy::StopExecutor;
    let res = sup
        .start_executor_with_hooks(
            exec_cfg,
            PersistTestHooks {
                panic_in_startup_setup: true,
                clock: Some(clock),
                ..Default::default()
            },
        )
        .await;
    assert!(res.is_err(), "startup setup panic must fail start_executor");
    assert!(matches!(
        sup.active_writer_endpoint(),
        armd::supervisor::WriterEndpoint::DetachedSafeHold { .. }
    ));

    let ctrl = sup.active_safe_hold_control();
    until("detached SAFE-HOLD ticks", || {
        sup.is_detached_safe_hold_active() && ctrl.ticks() >= 2
    })
    .await;
    assert!(
        sup.shutdown_needs_process_exit(),
        "active DetachedSafeHold before release must require ProcessExit"
    );

    wait_release_available(&sup).await;
    let auth = armd::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = armd::api::create_router_with_auth(sup.clone(), auth);
    let req = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty())
        .unwrap();
    let resp = tokio::time::timeout(Duration::from_secs(3), router.oneshot(req))
        .await
        .expect("safe_hold_release timed out")
        .unwrap();
    assert_eq!(resp.status(), StatusCode::NO_CONTENT);

    tokio::time::timeout(
        Duration::from_secs(1),
        sup.wait_for_safe_hold_release_close(),
    )
    .await
    .expect("SAFE-HOLD writer did not close after release");

    assert!(matches!(
        sup.active_writer_endpoint(),
        armd::supervisor::WriterEndpoint::DetachedSafeHold { .. }
    ));
    assert!(
        !sup.shutdown_needs_process_exit(),
        "DetachedSafeHold released at rest must not require ProcessExit"
    );
    assert!(
        !ctrl.process_exit_requested(),
        "process_exit_requested must remain false after clean SAFE-HOLD release"
    );
}
