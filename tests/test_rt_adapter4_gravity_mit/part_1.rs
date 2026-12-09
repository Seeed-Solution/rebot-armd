#[path = "../mit_support/mod.rs"]
mod mit_support;

#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use armd::auth::{OperatorAuth, OperatorGrant, OperatorRequirement};
use armd::calibration::{CalibrationDeps, CalibrationFile};
use armd::diagnostics::alloc::AllocCounts;
use armd::driver::{CommissioningExt, MitExt, ModeSwitchExt,
    gripper_drive_from_profile, ArmDriver, ArmDriverError, DamiaoArmDriver, DisableKind,
    DriverCapabilities, EnableState, JointMode, JointTarget, TxBudget,
};
use armd::grasp::GraspDeps;
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::{ArmConfig, ControlMode, JointState, JointTrackingConfig, KeepoutBox, TrackingStrategy};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::broker::{ClientId, DeliveryDecision, Reply};
use armd::rt_core::executor::{
    ExecutorClock, ExecutorConfig, ExecutorStats, PanicPolicy, PersistTestHooks, RtExecutorHandle,
    ESTOP_ACK_CAPACITY, MAINT_QUEUE_CAPACITY, RECLAIM_STATE_CAPACITY, RECLAIM_TRAJ_CAPACITY,
};
use armd::rt_core::requests::config::{
    capture_config_admission, gravity_comp_command_with_auth, run_executor_mit_hand_back,
};
use armd::rt_core::urgent::URGENT_STOP_CAPACITY;
use armd::safety::{FaultCode, FaultKind, SafetyState};
use armd::supervisor::{ArmSupervisor, PendingZeroCheckPersist, ZeroCheckPersistContext};
use armd::transport::{CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, RxClockSample, TransportError};
use futures_util::{SinkExt, StreamExt};
use mit_support::{FakeBus, SW_VER};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

const TIMEOUT_2000_COUNTS: u32 = 2000; // 100 ms at 50 us/count
const PERIOD_50HZ: Duration = Duration::from_millis(20);
const RAISED_POSE: [f32; 7] = [0.20, 0.35, -0.35, 0.15, -0.15, 0.10, -0.14];
/// Raised pose strictly inside B601-DM workspace (`INSPECT` with J7 open) for user-exit tests.
const INSIDE_RAISED_POSE: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -0.14];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OwnerKind {
    Legacy,
    Executor,
}

fn b601_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn rest_pose_of(cfg: &ArmConfig) -> [f32; 7] {
    let mut out = [0.0f32; 7];
    if let Some(ref rp) = cfg.resting_pose {
        if let Some(first) = rp.positions.as_ref() {
            for (i, q) in first.iter().enumerate().take(7) {
                out[i] = *q;
            }
        }
    }
    out[6] = -0.14;
    out
}

fn mit_config_j4() -> ArmConfig {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    for j in &mut jt.joints {
        j.strategy = TrackingStrategy::Position;
    }
    let j4 = &mut jt.joints[3];
    j4.strategy = TrackingStrategy::Mit;
    j4.kp = 10.0;
    j4.kd = 0.3;
    j4.hold_kp = Some(12.0);
    j4.hold_kd = Some(0.4);
    j4.effort_limit_nm = 3.0;
    j4.gravity_scale = 1.0;
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.joint_tracking = Some(jt);
    cfg
}

fn valid_mit_qualification_j4(cfg: &ArmConfig) -> MitQualificationFile {
    let limits = b601_limits();
    let l = limits[3];
    MitQualificationFile {
        version: mit::QUALIFICATION_VERSION,
        joints: vec![MitJointQualification {
            profile_id: "rebot_b601dm".into(),
            joint: 4,
            joint_name: cfg.joint_names[3].clone(),
            zero_fingerprint: mit::zero_fingerprint(0.0),
            motor_id: 4,
            reply_id: 0x14,
            esc_id: 4,
            mst_id: 0x14,
            sw_ver: SW_VER,
            pmax: l.p_max,
            vmax: l.v_max,
            tmax: l.t_max,
            timeout_raw: TIMEOUT_2000_COUNTS,
            timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
            timeout_unit_verified: true,
            tested_response: "disabled".into(),
            measured_expiry_ms: 101.0,
            worst_latency_ms: 8.0,
            load_envelope: "unloaded, supported".into(),
            max_kp: 15.0,
            max_kd: 0.5,
            effort_ceiling_nm: 4.0,
            date: "2026-11-26T00:00:00Z".into(),
            trace_id: "adapter4-test".into(),
        }],
        invalidated: None,
    }
}

fn configure_damiao_bus(pose: [f32; 7], tx_step: Duration, arm_timeout_counts: u32) -> FakeBus {
    configure_damiao_bus_with_clock(pose, tx_step, arm_timeout_counts, None)
}

fn configure_damiao_bus_with_clock(
    pose: [f32; 7],
    tx_step: Duration,
    arm_timeout_counts: u32,
    clock: Option<MockClock>,
) -> FakeBus {
    let limits = b601_limits();
    let bus = match clock {
        Some(c) => FakeBus::with_clock(&limits, c),
        None => FakeBus::new(&limits),
    };
    bus.with(|s| {
        s.tx_step = tx_step;
        s.poll_feeds_watchdog = false;
        // Real 1 Mbps CAN register/feedback replies arrive in <1 ms (within the next 50 Hz RX drain),
        // rather than stalling for 2 full 20 ms ticks (40-60 ms > 50 ms REGISTER_REPLY_TIMEOUT).
        s.immediate_replies = true;
        s.follow_commands = false;
        s.tx_log.reserve(16_384);
        s.tx_times.reserve(16_384);
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = pose[i];
            m.v = 0.0;
            m.tau = 0.0;
            m.enabled = false;
            m.set_reg_u32(
                damiao::RID_TIMEOUT,
                if i < 6 { arm_timeout_counts } else { 0 },
            );
            m.set_reg_u32(
                damiao::RID_CTRL_MODE,
                if i == 6 {
                    damiao::CTRL_MODE_POS_FORCE
                } else {
                    damiao::CTRL_MODE_POS_VEL
                },
            );
        }
        s.push_all_feedback();
    });
    bus
}

fn build_damiao_driver_with_hook(
    bus: FakeBus,
    cfg: &ArmConfig,
    hook: Option<Arc<dyn Fn(&CanFrame) + Send + Sync>>,
) -> DamiaoArmDriver<FakeBus> {
    let limits = b601_limits();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(cfg).unwrap())
        .unwrap();
    if let Some(h) = hook {
        drv = drv.with_before_final_tx_gate_hook(h);
    }
    let mut b = TxBudget::default();
    b.max_frames = 16;
    drv.set_tx_budget(b);
    drv.set_rt_mode(true);
    let _ = drv.check_mapping_ranges();
    let _ = drv.read_joint_states();
    drv
}

fn build_damiao_driver(bus: FakeBus, cfg: &ArmConfig) -> DamiaoArmDriver<FakeBus> {
    build_damiao_driver_with_hook(bus, cfg, None)
}

fn build_standalone_mit_recovery_driver<C: CanTransport>(
    can: C,
    rest: &[f32; 7],
) -> DamiaoArmDriver<C> {
    let limits = b601_limits();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(can, vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    let mut tb = TxBudget::default();
    tb.max_frames = 16;
    drv.set_tx_budget(tb);
    let mut rest_arr = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
    rest_arr[..7].copy_from_slice(rest);
    let mut arm_j = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_j.iter_mut().take(6).enumerate() {
        *slot = i;
    }
    drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints: arm_j,
        arm_joints_len: 6,
        rest_positions: rest_arr,
        rest_pose_tolerance_rad: 0.25,
    });
    drv.set_rt_mode(true);
    drv
}

fn pause_hub(sup: &Arc<ArmSupervisor>) -> (mpsc::SyncSender<()>, thread::JoinHandle<()>) {
    let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
    let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
    let hub = sup.hub().clone();
    let jh = thread::spawn(move || {
        let _guard = hub.reader_guard();
        let _ = held_tx.send(());
        let _ = rel_rx.recv();
    });
    held_rx
        .recv_timeout(Duration::from_secs(2))
        .expect("acquire hub reader_guard");
    (rel_tx, jh)
}

struct SyncMitSimLikeDriver {
    pose: [f32; 7],
    enabled: bool,
    modes: Vec<JointMode>,
    mode_history: Arc<Mutex<Vec<Vec<JointMode>>>>,
    fail_next_switch: Arc<AtomicBool>,
}

armd::memory_rt_ext!(SyncMitSimLikeDriver);

impl ArmDriver for SyncMitSimLikeDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: true,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(7);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        out.clear();
        for i in 0..7 {
            out.push(JointState {
                position: self.pose[i],
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Ok(())
    }
    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }
    fn disable_torque(&mut self, _kind: DisableKind) -> Result<(), ArmDriverError> {
        self.enabled = false;
        Ok(())
    }
    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn is_enabled(&self) -> bool {
        self.enabled
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        dof == 7 && max_age >= Duration::from_millis(2)
    }
    fn feedback_joints_within(&self, joints: &[usize], max_age: Duration) -> bool {
        max_age >= Duration::from_millis(2) && joints.iter().all(|&j| j < 7)
    }
    fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
        if max_age < Duration::from_millis(2) || out.len() < joints.len() {
            return false;
        }
        for (slot, &j) in out.iter_mut().zip(joints.iter()) {
            let Some(&p) = self.pose.get(j) else { return false };
            *slot = p;
        }
        true
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::from_millis(2)); 7]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        for _ in 0..7 {
            out.push(Some(Duration::from_millis(2)));
        }
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        for _ in 0..7 {
            out.push(Some(2));
        }
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        for i in 0..7 {
            out.push(JointState {
                position: self.pose[i],
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Some(())
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
    }
    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
    }
    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool {
        out.clear();
        false
    }
    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool {
        out.clear();
        let code = u8::from(self.enabled);
        for _ in 0..7 {
            out.push(code);
        }
        true
    }
    fn clear_fault_disables_arm_joint(&self, _arm_dof: usize) -> bool {
        false
    }
    fn has_hardware_fault(&self) -> bool {
        false
    }
    armd::ext_accessors!(mode_switch, joint_mode);
}
impl armd::driver::ModeSwitchExt for SyncMitSimLikeDriver { fn supports_nonblocking_mode_switch(&self) -> bool { false } }
impl armd::driver::JointModeExt for SyncMitSimLikeDriver {
    fn supports_mit_mode_switch(&self) -> bool { true }
    fn take_recovery_writes_into(&mut self, out: &mut Vec<usize>) { out.clear(); }
    fn set_joint_modes(
        &mut self,
        modes: &[JointMode],
        _hold: &[JointTarget],
    ) -> Result<(), ArmDriverError> {
        if self.fail_next_switch.swap(false, Ordering::SeqCst) {
            return Err(ArmDriverError::HardwareFault(
                "injected sync mode switch failure".into(),
            ));
        }
        self.modes = modes.to_vec();
        self.mode_history.lock().unwrap().push(modes.to_vec());
        Ok(())
    }
}

struct LiveRig {
    kind: OwnerKind,
    sup: Arc<ArmSupervisor>,
    bus: FakeBus,
    stats: Arc<ExecutorStats>,
    tx_wall_times: Arc<std::sync::Mutex<Vec<(Instant, u64)>>>,
    exec: Option<RtExecutorHandle>,
    legacy_stop: Option<Arc<AtomicBool>>,
    legacy_thread: Option<std::thread::JoinHandle<()>>,
    base_url: String,
    ws_url: String,
    server_jh: tokio::task::JoinHandle<()>,
    _dir: tempfile::TempDir,
}

impl LiveRig {
    async fn start(
        kind: OwnerKind,
        cfg: ArmConfig,
        pose: [f32; 7],
        auth: OperatorAuth,
        mit_qual: Option<MitQualificationFile>,
        pre_arm: bool,
    ) -> Self {
        Self::start_inner(kind, cfg, pose, auth, mit_qual, pre_arm, None, None).await
    }

    async fn start_with_clock(
        kind: OwnerKind,
        cfg: ArmConfig,
        pose: [f32; 7],
        auth: OperatorAuth,
        mit_qual: Option<MitQualificationFile>,
        pre_arm: bool,
        clock: MockClock,
    ) -> Self {
        Self::start_inner(kind, cfg, pose, auth, mit_qual, pre_arm, None, Some(clock)).await
    }

    async fn start_with_hook(
        kind: OwnerKind,
        cfg: ArmConfig,
        pose: [f32; 7],
        auth: OperatorAuth,
        mit_qual: Option<MitQualificationFile>,
        pre_arm: bool,
        before_final_tx_gate_hook: Option<Arc<dyn Fn(&CanFrame) + Send + Sync>>,
    ) -> Self {
        Self::start_inner(
            kind,
            cfg,
            pose,
            auth,
            mit_qual,
            pre_arm,
            before_final_tx_gate_hook,
            None,
        )
        .await
    }

    async fn start_inner(
        kind: OwnerKind,
        mut cfg: ArmConfig,
        pose: [f32; 7],
        auth: OperatorAuth,
        mit_qual: Option<MitQualificationFile>,
        pre_arm: bool,
        before_final_tx_gate_hook: Option<Arc<dyn Fn(&CanFrame) + Send + Sync>>,
        clock: Option<MockClock>,
    ) -> Self {
        let dir = tempfile::tempdir().unwrap();
        cfg.control_frequency_hz = 50;
        if cfg.lease_timeout_ms >= 2500 {
            cfg.lease_timeout_ms = 600_000;
        }
        if let Some(gc) = cfg.gravity_comp.as_mut() {
            // Shorten ramp/exit hold slightly so multi-owner tests stay deterministic and snappy
            // while still exercising multi-tick RampIn -> Active -> Exiting -> ModeSwitch.
            gc.ramp_in_s = 0.06;
            gc.exit_hold_ms = 60;
        }
        let bus = configure_damiao_bus_with_clock(
            pose,
            Duration::from_micros(300),
            TIMEOUT_2000_COUNTS,
            clock,
        );
        let tx_wall_times = Arc::new(std::sync::Mutex::new(Vec::with_capacity(65_536)));
        let stats_slot: Arc<std::sync::OnceLock<Arc<ExecutorStats>>> =
            Arc::new(std::sync::OnceLock::new());
        {
            let times_cb = Arc::clone(&tx_wall_times);
            let stats_cb = Arc::clone(&stats_slot);
            bus.with(|s| {
                s.on_tx = Some(Arc::new(move || {
                    let rel = stats_cb
                        .get()
                        .map_or(0, |st| st.releases_started.load(Ordering::Relaxed));
                    times_cb.lock().unwrap().push((Instant::now(), rel));
                }));
            });
        }
        let drv = build_damiao_driver_with_hook(bus.clone(), &cfg, before_final_tx_gate_hook);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        {
            let mut inner = sup.inner().write().await;
            inner.operator_auth_enforced = auth.is_enforced();
            if let Some(qual) = mit_qual {
                inner.set_calibration(Some(CalibrationFile {
                    mit_qualification: serde_json::to_value(&qual).ok(),
                    ..Default::default()
                }));
            }
        }
        if pre_arm && kind == OwnerKind::Legacy {
            bus.with(|s| {
                s.immediate_replies = true;
                s.push_all_feedback();
            });
            sup.enable_torque(sup.capture_admission_stamp())
                .await
                .expect("pre_arm enable_torque");
            bus.with(|s| {
                s.push_all_feedback();
            });
        }

        let (exec, legacy_stop, legacy_thread) = match kind {
            OwnerKind::Executor => {
                let mut ecfg = ExecutorConfig::for_tests(PERIOD_50HZ);
                ecfg.alloc_timing = true;
                ecfg.panic_policy = PanicPolicy::StopExecutor;
                let handle = sup.start_executor(ecfg).await.expect("start_executor");
                let _ = stats_slot.set(Arc::clone(handle.stats()));
                let dl = Instant::now() + Duration::from_secs(3);
                while sup.hub().latest().is_none() {
                    assert!(Instant::now() < dl, "timed out waiting for StateHub snapshot");
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                if pre_arm {
                    use armd::rt_core::requests::lease::{ConnectionHandle, LeaseOutcome};

                    let connection = ConnectionHandle::try_new(u64::MAX - 1, "fixture startup").unwrap();
                    handle.open_connection_async(connection.id()).await.unwrap().unwrap();
                    let lease = sup.acquire_lease_ws(connection, "fixture startup", 1).await.unwrap();
                    assert!(matches!(lease, LeaseOutcome::Granted { .. }), "{lease:?}");
                    armd::driver::rt_contract::testing::arm_executor_as(&handle, connection.id()).await;
                    handle.disconnect_connection_async(connection).await.unwrap();
                }
                (Some(handle), None, None)
            }
            OwnerKind::Legacy => {
                let stop = Arc::new(AtomicBool::new(false));
                let stop_t = Arc::clone(&stop);
                let sup_t = Arc::clone(&sup);
                let stats = Arc::new(ExecutorStats::default());
                let _ = stats_slot.set(Arc::clone(&stats));
                let rt = tokio::runtime::Handle::current();
                let jh = std::thread::Builder::new()
                    .name("legacy-adapter4-test".into())
                    .spawn(move || {
                        sup_t.run_legacy_control_loop_blocking(
                            PERIOD_50HZ,
                            stop_t,
                            stats,
                            rt,
                            None,
                        );
                    })
                    .unwrap();
                let dl = Instant::now() + Duration::from_secs(3);
                while sup.hub().latest().is_none() {
                    assert!(Instant::now() < dl, "timed out waiting for legacy StateHub snapshot");
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                (None, Some(stop), Some(jh))
            }
        };

        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:1").unwrap();
        let setup_path = dir.path().join("grasp_setup.json");
        let calib_path = dir.path().join("calibration.json");
        let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps = CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let router = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            auth,
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_jh = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });
        let base_url = format!("http://{addr}");
        let ws_url = format!("ws://{addr}/api/v1/ws");

        let stats = Arc::clone(stats_slot.get().expect("stats initialized"));
        Self {
            kind,
            sup,
            bus,
            stats,
            tx_wall_times,
            exec,
            legacy_stop,
            legacy_thread,
            base_url,
            ws_url,
            server_jh,
            _dir: dir,
        }
    }

    fn clear_bus_log(&self) {
        self.bus.with(|s| {
            let mut times = self.tx_wall_times.lock().unwrap();
            s.tx_log.clear();
            s.tx_times.clear();
            times.clear();
        });
    }

    fn snapshot_bus_log(&self) -> (Vec<CanFrame>, Vec<Option<(Instant, u64)>>, usize, bool) {
        self.bus.with(|s| {
            let times = self.tx_wall_times.lock().unwrap();
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            let en = s.motors.iter().all(|m| m.enabled);
            let tx_meta: Vec<Option<(Instant, u64)>> = times.iter().copied().map(Some).collect();
            (s.tx_log.clone(), tx_meta, exp, en)
        })
    }

    fn assert_rt_clean(&self, context: &str) {
        if let Some(ref h) = self.exec {
            assert_eq!(
                h.stats().total_allocs(),
                AllocCounts::ZERO,
                "{context}: RT thread must have 0 heap allocs/deallocs"
            );
            assert_eq!(
                self.sup.inner().control_thread_attempts(),
                0,
                "{context}: RT thread must have 0 SupervisorLock attempts"
            );
        }
    }

    async fn shutdown(self) {
        self.shutdown_inner(false).await;
    }

    async fn shutdown_emergency(self) {
        self.shutdown_inner(true).await;
    }

    async fn shutdown_inner(mut self, emergency: bool) {
        self.server_jh.abort();
        match self.kind {
            OwnerKind::Executor => {
                if let Some(exec) = self.exec.take() {
                    tokio::task::spawn_blocking(move || {
                        if emergency {
                            let _ = exec.emergency_disable_and_join();
                        } else {
                            exec.stop_and_join();
                        }
                    })
                    .await
                    .unwrap();
                }
            }
            OwnerKind::Legacy => {
                let sh = self.sup.legacy_safe_hold_control();
                sh.request_process_exit_disable(Instant::now() + Duration::from_secs(2));
                if let Some(stop) = self.legacy_stop.take() {
                    stop.store(true, Ordering::Release);
                }
                if let Some(jh) = self.legacy_thread.take() {
                    tokio::task::spawn_blocking(move || {
                        let _ = jh.join();
                    })
                    .await
                    .unwrap();
                }
            }
        }
    }
}

type WsStream =
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

async fn ws_connect(url: &str) -> WsStream {
    let (ws, _) = tokio_tungstenite::connect_async(url).await.unwrap();
    ws
}

async fn ws_send_wait_types(ws: &mut WsStream, frame: Value, want_types: &[&str]) -> Value {
    let expected_req_id = frame.get("request_id").cloned();
    ws.send(Message::Text(frame.to_string().into())).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let rem = deadline.saturating_duration_since(Instant::now());
        assert!(!rem.is_zero(), "timed out waiting for WS types {want_types:?}");
        let msg = tokio::time::timeout(rem, ws.next())
            .await
            .expect("WS recv timeout")
            .expect("WS stream ended")
            .expect("WS frame err");
        if let Message::Text(t) = msg {
            let v: Value = serde_json::from_str(&t).unwrap();
            // Major 6 invariant: P-F1 session terminals (SESSION_REQUEST_ID_BIT) must NEVER
            // be rendered as unsolicited synthetic `obs.action` frames on WebSocket connections.
            if let Some(aid) = v
                .get("action")
                .and_then(|a| a.get("id"))
                .and_then(Value::as_u64)
            {
                assert_eq!(
                    aid & armd::rt_core::reply_router::SESSION_REQUEST_ID_BIT,
                    0,
                    "unsolicited synthetic obs.action frame for session terminal on WS: {v}"
                );
            }
            let ty = v.get("type").and_then(Value::as_str).unwrap_or("");
            if want_types.contains(&ty)
                && (expected_req_id.is_none()
                    || v.get("request_id") == expected_req_id.as_ref()
                    || !matches!(ty, "command_ack" | "command_reject"))
            {
                return v;
            }
        }
    }
}

async fn ws_rpc(
    ws: &mut WsStream,
    req_id: u64,
    gen: u64,
    epoch: u64,
    path: &str,
    body: Value,
) -> Value {
    ws_send_wait_types(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": epoch,
            "path": path,
            "body": body,
        }),
        &["command_ack", "command_reject"],
    )
    .await
}

async fn unlock_operator_token(base_url: &str, pin: &str) -> String {
    let resp: Value = reqwest::Client::new()
        .post(format!("{base_url}/api/v1/auth/unlock"))
        .json(&json!({ "pin": pin }))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    resp["token"].as_str().unwrap().to_string()
}

struct WireAudit {
    max_gap: [Duration; 6],
    wrong_mode_frames: usize,
    disable_frames: usize,
    j7_total_frames: usize,
    j7_max_per_release: usize,
}

/// Audits `FakeBus` wire traffic across an energized window using per-frame `(timestamp, release_id)`.
fn audit_bus_log(
    tx_log: &[CanFrame],
    tx_meta: &[Option<(Instant, u64)>],
    initial_modes: [u32; 6],
    window_start: Instant,
    window_end: Instant,
) -> WireAudit {
    assert_eq!(
        tx_log.len(),
        tx_meta.len(),
        "audit_bus_log requires complete per-frame metadata without truncation ({} vs {})",
        tx_log.len(),
        tx_meta.len()
    );
    let mut active_mode = initial_modes;
    let mut last_ctrl = [window_start; 6];
    let mut max_gap = [Duration::ZERO; 6];
    let mut wrong_mode_frames = 0usize;
    let mut disable_frames = 0usize;
    let mut j7_total_frames = 0usize;
    let mut j7_per_release: std::collections::HashMap<u64, usize> = std::collections::HashMap::new();

    for (idx, (frame, meta_opt)) in tx_log.iter().zip(tx_meta.iter()).enumerate() {
        let (t, release_id) = meta_opt.unwrap_or_else(|| {
            panic!("audit_bus_log missing metadata for frame #{idx}: {frame:?}")
        });
        if t < window_start || t > window_end {
            continue;
        }
        if frame.data == damiao::CMD_DISABLE {
            disable_frames += 1;
            continue;
        }
        if frame.id == 0x7FF
            && frame.data[2] == damiao::REG_WRITE
            && frame.data[3] == damiao::RID_CTRL_MODE
        {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            if (1..=6).contains(&id) {
                let val = u32::from_le_bytes([
                    frame.data[4],
                    frame.data[5],
                    frame.data[6],
                    frame.data[7],
                ]);
                active_mode[(id - 1) as usize] = val;
            }
            continue;
        }
        if frame.id == 0x307 {
            j7_total_frames += 1;
            *j7_per_release.entry(release_id).or_insert(0) += 1;
            continue;
        }
        if (0x101..=0x106).contains(&frame.id) {
            let j = (frame.id - 0x101) as usize;
            if active_mode[j] != damiao::CTRL_MODE_POS_VEL {
                wrong_mode_frames += 1;
            }
            max_gap[j] = max_gap[j].max(t.saturating_duration_since(last_ctrl[j]));
            last_ctrl[j] = t;
        } else if (1..=6).contains(&frame.id)
            && frame.data != damiao::CMD_ENABLE
            && frame.data != damiao::CMD_CLEAR_FAULTS
            && frame.data != damiao::CMD_SET_ZERO
        {
            let j = (frame.id - 1) as usize;
            if active_mode[j] != damiao::CTRL_MODE_MIT {
                wrong_mode_frames += 1;
            }
            max_gap[j] = max_gap[j].max(t.saturating_duration_since(last_ctrl[j]));
            last_ctrl[j] = t;
        }
    }
    for j in 0..6 {
        max_gap[j] = max_gap[j].max(window_end.saturating_duration_since(last_ctrl[j]));
    }
    let j7_max_per_release = j7_per_release.values().copied().max().unwrap_or(0);
    WireAudit {
        max_gap,
        wrong_mode_frames,
        disable_frames,
        j7_total_frames,
        j7_max_per_release,
    }
}

/// Helper: induce J4 0xD expiry on a live `LiveRig` and wait until `SafetyState::Fault(_)` latches.
async fn induce_j4_mit_expiry_fault(rig: &LiveRig, owner: OwnerKind) {
    rig.bus.with(|s| {
        s.motors[3].silent = true;
    });
    tokio::time::sleep(Duration::from_millis(90)).await;
    rig.bus.with(|s| {
        s.motors[3].silent = false;
        s.motors[3].enabled = false;
        s.motors[3].state_override = Some(0xD);
        s.push_feedback(3);
    });
    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let obs = rig.sup.get_observation().await;
        if matches!(obs.safety_state, SafetyState::Fault(_)) {
            break;
        }
        assert!(
            Instant::now() < dl,
            "{owner:?}: J4 0xD expiry did not latch Fault: {:?}",
            obs.safety_state
        );
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
}

// ============================================================================
// 1. Dual-owner REST parity: POST /api/v1/mode/gravity_comp
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_rest_gravity_comp_parity() {
    let mut results = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            INSIDE_RAISED_POSE,
            OperatorAuth::enforced("123456", 1800),
            None,
            false,
        )
        .await;
        let client = reqwest::Client::new();
        let url = format!("{}/api/v1/mode/gravity_comp", rig.base_url);

        // 1. Operator locked -> 403 OPERATOR_REQUIRED
        let r_unauth = client.post(&url).json(&json!({"enable": true})).send().await.unwrap();
        let s_unauth = r_unauth.status().as_u16();
        let b_unauth: Value = r_unauth.json().await.unwrap();
        assert_eq!(s_unauth, 403, "{owner:?}: {b_unauth}");
        assert_eq!(b_unauth["code"], "OPERATOR_REQUIRED", "{owner:?}: {b_unauth}");

        // 2. Unlocked operator, no active lease -> 409 LEASE_REQUIRED
        let tok = unlock_operator_token(&rig.base_url, "123456").await;
        let r_nolease = client
            .post(&url)
            .bearer_auth(&tok)
            .json(&json!({"enable": true}))
            .send()
            .await
            .unwrap();
        let s_nolease = r_nolease.status().as_u16();
        let b_nolease: Value = r_nolease.json().await.unwrap();
        assert_eq!(s_nolease, 409, "{owner:?}: {b_nolease}");
        assert_eq!(b_nolease["code"], "LEASE_REQUIRED", "{owner:?}: {b_nolease}");

        // 3. Unlocked operator + active WS lease -> 409 LEASE_ACTIVE
        let mut ws = ws_connect(&rig.ws_url).await;
        let _granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "rest-parity", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let r_active = client
            .post(&url)
            .bearer_auth(&tok)
            .json(&json!({"enable": true}))
            .send()
            .await
            .unwrap();
        let s_active = r_active.status().as_u16();
        let b_active: Value = r_active.json().await.unwrap();
        assert_eq!(s_active, 409, "{owner:?}: {b_active}");
        assert_eq!(b_active["code"], "LEASE_ACTIVE", "{owner:?}: {b_active}");

        rig.assert_rt_clean(&format!("rest parity {owner:?}"));
        results.push((
            s_unauth,
            b_unauth["code"].clone(),
            s_nolease,
            b_nolease["code"].clone(),
            s_active,
            b_active["code"].clone(),
        ));
        rig.shutdown().await;
    }
    assert_eq!(results[0], results[1], "REST gravity_comp parity mismatch between Legacy and Executor");
}

// ============================================================================
// 2. Dual-owner WS hardware gravity comp lifecycle, auth, & TIMEOUT<=40ms parity
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_ws_gravity_comp_hardware_lifecycle_and_auth_parity() {
    let mut summaries = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            INSIDE_RAISED_POSE,
            OperatorAuth::enforced("123456", 1800),
            None,
            false,
        )
        .await;

        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-ws-parity", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // 1. Operator locked -> 403 OPERATOR_REQUIRED
        let rej_op = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        assert_eq!(rej_op["type"], "command_reject", "{owner:?}: {rej_op}");
        assert_eq!(rej_op["status"], 403, "{owner:?}: {rej_op}");
        assert_eq!(rej_op["code"], "OPERATOR_REQUIRED", "{owner:?}: {rej_op}");

        // Unlock operator on same WS connection
        let tok = unlock_operator_token(&rig.base_url, "123456").await;
        let auth_ack = ws_send_wait_types(
            &mut ws,
            json!({"type": "auth", "seq": 2, "token": tok}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(auth_ack["role"], "operator", "{owner:?}: {auth_ack}");

        // 2. Disarmed -> 412 NOT_ARMED (even with malformed damping_kd, state blocker takes
        //    precedence identically across Legacy and Executor: R1 Major 9).
        let rej_disarmed = ws_rpc(
            &mut ws,
            2,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true, "damping_kd": [0.0]}),
        )
        .await;
        assert_eq!(rej_disarmed["type"], "command_reject", "{owner:?}: {rej_disarmed}");
        assert_eq!(rej_disarmed["status"], 412, "{owner:?}: {rej_disarmed}");
        assert_eq!(rej_disarmed["code"], "NOT_ARMED", "{owner:?}: {rej_disarmed}");

        // 3. Arm via WS /api/v1/torque
        let arm_ack = ws_rpc(&mut ws, 3, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: {arm_ack}");
        assert_eq!(arm_ack["is_torqued"], true, "{owner:?}: {arm_ack}");

        // Wait 2 ticks to establish fresh energized baseline, then start continuous wire audit window
        tokio::time::sleep(Duration::from_millis(50)).await;
        let audit_start = Instant::now();
        rig.clear_bus_log();

        // 4. Invalid scale -> 400 INVALID_COMMAND
        let rej_scale = ws_rpc(
            &mut ws,
            4,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true, "scale": 99.0}),
        )
        .await;
        assert_eq!(rej_scale["type"], "command_reject", "{owner:?}: {rej_scale}");
        assert_eq!(rej_scale["status"], 400, "{owner:?}: {rej_scale}");
        assert_eq!(rej_scale["code"], "INVALID_COMMAND", "{owner:?}: {rej_scale}");

        // 5. Wrong epoch -> 409 EPOCH_MISMATCH
        let rej_epoch = ws_rpc(
            &mut ws,
            5,
            gen,
            epoch + 99,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(rej_epoch["type"], "command_reject", "{owner:?}: {rej_epoch}");
        assert_eq!(rej_epoch["status"], 409, "{owner:?}: {rej_epoch}");
        assert_eq!(rej_epoch["code"], "EPOCH_MISMATCH", "{owner:?}: {rej_epoch}");

        // 6. Hardware gravity_comp enter (POS_VEL -> MIT via ModeSwitch + RampIn -> Active)
        let ack_enter = ws_rpc(
            &mut ws,
            6,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(ack_enter["type"], "command_ack", "{owner:?}: {ack_enter}");
        assert_eq!(ack_enter["control_mode"], "gravity_comp", "{owner:?}: {ack_enter}");
        assert_eq!(ack_enter["is_torqued"], true, "{owner:?}: {ack_enter}");

        // Verify all J1..J6 switched to MIT on wire
        rig.bus.with(|s| {
            for j in 0..6 {
                assert_eq!(
                    s.motors[j].ctrl_mode(),
                    damiao::CTRL_MODE_MIT,
                    "{owner:?}: J{} must be in MIT mode after gravity_comp enter",
                    j + 1
                );
            }
        });

        // Wait through RampIn -> Active
        let dl = Instant::now() + Duration::from_secs(2);
        loop {
            let obs = rig.sup.get_observation().await;
            if obs.gravity_comp.phase.as_deref() == Some("active") {
                break;
            }
            assert!(Instant::now() < dl, "{owner:?}: gravity_comp never reached Active: {:?}", obs.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        // 7. Idempotent re-enter (even with invalid damping_kd, idempotence takes precedence: R1 Major 9)
        let ack_reenter = ws_rpc(
            &mut ws,
            7,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true, "damping_kd": [0.0]}),
        )
        .await;
        assert_eq!(ack_reenter["type"], "command_ack", "{owner:?}: {ack_reenter}");
        assert_eq!(ack_reenter["control_mode"], "gravity_comp", "{owner:?}: {ack_reenter}");

        // 8. Hardware gravity_comp exit (stiff hold Exiting -> MIT -> POS_VEL)
        let ack_exit = ws_rpc(
            &mut ws,
            8,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": false}),
        )
        .await;
        assert_eq!(ack_exit["type"], "command_ack", "{owner:?}: {ack_exit}");
        assert_eq!(ack_exit["is_torqued"], true, "{owner:?}: {ack_exit}");

        // Wait until POS_VEL handback finishes on both owners
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let obs = rig.sup.get_observation().await;
            if obs.gravity_comp.phase.is_none() && obs.control_mode == ControlMode::Position {
                break;
            }
            assert!(Instant::now() < dl, "{owner:?}: gravity_comp exit never returned to position: {:?}", obs.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        // Verify all J1..J6 confirmed back in POS_VEL
        rig.bus.with(|s| {
            for j in 0..6 {
                assert_eq!(
                    s.motors[j].ctrl_mode(),
                    damiao::CTRL_MODE_POS_VEL,
                    "{owner:?}: J{} must be back in POS_VEL after gravity_comp exit",
                    j + 1
                );
            }
        });

        // 9. Idempotent re-exit -> command_ack position
        let ack_reexit = ws_rpc(
            &mut ws,
            9,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": false}),
        )
        .await;
        assert_eq!(ack_reexit["type"], "command_ack", "{owner:?}: {ack_reexit}");
        assert_eq!(ack_reexit["control_mode"], "position", "{owner:?}: {ack_reexit}");

        let audit_end = Instant::now();
        let (tx_log, tx_meta, expiries, all_enabled) = rig.snapshot_bus_log();
        assert_eq!(expiries, 0, "{owner:?}: 0 Damiao TIMEOUT=2000 watchdog expiries allowed");
        assert!(all_enabled, "{owner:?}: all motors must stay enabled");

        let audit = audit_bus_log(
            &tx_log,
            &tx_meta,
            [damiao::CTRL_MODE_POS_VEL; 6],
            audit_start,
            audit_end,
        );
        assert_eq!(audit.wrong_mode_frames, 0, "{owner:?}: 0 wrong-mode frames allowed");
        assert_eq!(audit.disable_frames, 0, "{owner:?}: 0 CMD_DISABLE frames allowed");
        assert!(
            audit.j7_total_frames > 0,
            "{owner:?}: J7 must actually emit 0x307 frames during active window"
        );
        assert!(
            audit.j7_max_per_release <= 1,
            "{owner:?}: J7 must emit <= 1 0x307 frame per release ID (got {})",
            audit.j7_max_per_release
        );
        // Both Legacy and Executor run PR0C ModeSwitch with 50 Hz (20 ms) releases;
        // enforce the strict 40 ms watchdog-continuity bound on every arm motor (0 ms slack).
        let gap_bound = Duration::from_millis(40);
        for j in 0..6 {
            assert!(
                audit.max_gap[j] <= gap_bound,
                "{owner:?}: J{} max gap {:?} exceeded {:?} (all: {:?})",
                j + 1,
                audit.max_gap[j],
                gap_bound,
                audit.max_gap
            );
        }

        rig.assert_rt_clean(&format!("ws gravity_comp lifecycle {owner:?}"));

        summaries.push(json!([
            rej_op["status"],
            rej_op["code"],
            rej_disarmed["status"],
            rej_disarmed["code"],
            rej_scale["status"],
            rej_scale["code"],
            rej_epoch["status"],
            rej_epoch["code"],
            ack_enter["control_mode"],
            ack_reenter["control_mode"],
            ack_reexit["control_mode"],
        ]));
        rig.shutdown().await;
    }

    assert_eq!(
        summaries[0], summaries[1],
        "WS gravity_comp reply/error parity mismatch between Legacy and Executor"
    );
}

// ============================================================================
// 3. Dual-owner safety exit (lease loss) & ambiguous ModeSwitch -> SAFE-HOLD
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_gravity_comp_safety_exits_and_ambiguous_safe_hold_parity() {
    // Part A: Lease loss while floating -> stiff hold Exiting -> POS_VEL handback on both owners.
    let mut lease_exit_codes = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            RAISED_POSE,
            OperatorAuth::disabled(),
            None,
            true,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-lease-exit", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        let ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");

        // Wait for Active
        let dl = Instant::now() + Duration::from_secs(2);
        while rig.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
            assert!(Instant::now() < dl);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }

        // Release lease while floating -> must exit cleanly back to POS_VEL with 0 expiries
        let _rel = ws_send_wait_types(
            &mut ws,
            json!({"type": "release_lease", "generation": gen, "seq": 2}),
            &["lease_released"],
        )
        .await;

        let dl = Instant::now() + Duration::from_secs(3);
        let obs = loop {
            let o = rig.sup.get_observation().await;
            if o.gravity_comp.phase.is_none() && o.control_mode == ControlMode::Position {
                break o;
            }
            assert!(Instant::now() < dl, "{owner:?}: lease-loss gravity_comp exit stalled: {:?}", o.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        let exit_code = obs.gravity_comp.last_exit.as_ref().map(|e| e.code);
        assert_eq!(exit_code.as_ref().map(|c| c.as_str()), Some("LEASE_LOST"), "{owner:?}: {obs:?}");
        rig.bus.with(|s| {
            s.run_watchdogs();
            let exp: usize = s.motors.iter().map(|m| m.watchdog_expiry_count).sum();
            assert_eq!(exp, 0, "{owner:?}: 0 expiries during lease-loss exit");
            for j in 0..6 {
                assert_eq!(s.motors[j].ctrl_mode(), damiao::CTRL_MODE_POS_VEL);
            }
        });
        rig.assert_rt_clean(&format!("lease-loss exit {owner:?}"));
        lease_exit_codes.push(exit_code);
        rig.shutdown().await;
    }
    assert_eq!(lease_exit_codes[0], lease_exit_codes[1]);

    // Part B: Ambiguous ModeSwitch during hardware gravity-comp enter on BOTH Legacy and Executor
    // Damiao -> SAFE-HOLD (R1 Major 10 convergence), 0 CMD_DISABLE frames, confirmed axes held alive.
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(
            owner,
            ArmConfig::rebot_dm(),
            RAISED_POSE,
            OperatorAuth::disabled(),
            None,
            true,
        )
        .await;
        // Exercise ambiguity through the production WS `/api/v1/mode/gravity_comp` route
        // on BOTH OWNER_LEGACY and OWNER_EXECUTOR (verifies R2 B1 convergence).
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "gc-ambig"}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Make J2 drop its REG_WRITE ACK -> ModeSwitch terminates Ambiguous & escalates SAFE-HOLD.
        rig.bus.clear_log();
        rig.bus.with(|s| {
            s.motors[1].no_write_ack = true;
        });

        let rej = ws_rpc(
            &mut ws,
            1,
            gen,
            epoch,
            "/api/v1/mode/gravity_comp",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(
            rej["type"], "command_reject",
            "{owner:?}: ambiguous WS enter must return command_reject: {rej}"
        );
        assert_eq!(rej["status"], 409, "{owner:?}: {rej}");

        let disables = rig.bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert_eq!(disables, 0, "{owner:?}: SAFE-HOLD on ModeSwitch ambiguity must emit 0 CMD_DISABLE frames");
        assert!(
            rig.sup.internal_fault_lane().is_fenced(),
            "{owner:?}: ambiguous WS ModeSwitch must fence internal_fault_lane (SAFE-HOLD)"
        );
        if let Some(ref h) = rig.exec {
            let dl_sh = Instant::now() + Duration::from_millis(500);
            while !h.is_in_safe_hold() && Instant::now() < dl_sh {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(h.is_in_safe_hold(), "{owner:?}: Executor must enter SAFE-HOLD");
        }
        drop(ws);
        rig.assert_rt_clean(&format!("ambiguous WS ModeSwitch SAFE-HOLD {owner:?}"));
        rig.shutdown_emergency().await;
    }
}
