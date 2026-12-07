//! WS end-to-end executor tests, real RtRecorder & tick-ordering tests, off-axis abort +
//! 1-tick freeze + inspect-latch test, and complete admission refusal suite.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds,
    StopOutput, TorqueEvidence, TorqueReg,
};
use armd::driver::{
    ArmDriver, ArmDriverError, BoundedTxExt, DriverCapabilities, EnableState, JointTarget,
};
use armd::model::{JointState, ServoIdentificationProfile};
use armd::poses::NamedPose;
use armd::rt_core::recorder::RAW_SAMPLE_OP_ID_BIT;
use armd::rt_core::requests::actions::ActionSnapshot;
use armd::servo_identification::{
    prepare_from_snapshot, CODE_INSUFFICIENT_EXCITATION, PATH as IDENTIFY_SERVO_PATH,
};
use armd::{ArmConfig, ArmSupervisor, OperatorAuth};
use serde_json::{json, Value};

use crate::open_gripper_baseline;

async fn next_ws_json(
    rx: &mut (impl futures_util::Stream<
        Item = Result<
            tokio_tungstenite::tungstenite::Message,
            tokio_tungstenite::tungstenite::Error,
        >,
    > + Unpin),
) -> Value {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;
    loop {
        if let Some(Ok(Message::Text(raw))) = rx.next().await {
            return serde_json::from_str(&raw).unwrap();
        }
    }
}

fn qualified_mock_config(base: ArmConfig, servo_id: Option<ServoIdentificationProfile>) -> ArmConfig {
    let mut cfg = base;
    if let Some(col) = cfg.collision.as_mut() {
        col.enabled = true;
    }
    cfg.servo_identification = servo_id.map(Box::new);
    cfg
}

async fn start_mock_executor_ws_with_config(
    config: ArmConfig,
    spec: &str,
    auth: OperatorAuth,
) -> (
    Arc<ArmSupervisor>,
    armd::rt_core::executor::RtExecutorHandle,
    std::net::SocketAddr,
    tokio::task::JoinHandle<()>,
) {
    let baseline = open_gripper_baseline(&config);
    let sup = Arc::new(ArmSupervisor::new(config));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_timeout = Duration::from_secs(60);
        inner.collision.enabled = true;
        inner.commanded_positions = baseline.clone();
        inner.measured_positions = baseline;
        inner.set_mock_servo_spec(Some(spec)).unwrap();
        inner.tick(0.02);
    }
    let exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .expect("start mock executor");

    let router = armd::api::create_router(sup.clone(), auth);
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    assert!(
        addr.port() >= 19000,
        "ephemeral test port must be >= 19000 (got {})",
        addr.port()
    );
    let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if sup.hub().latest().is_some() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    (sup, exec, addr, server)
}

async fn arm_torque_ws<S>(ws: &mut S, sup: &ArmSupervisor, request_id: u64, generation: u64)
where
    S: futures_util::Sink<
            tokio_tungstenite::tungstenite::Message,
            Error = tokio_tungstenite::tungstenite::Error,
        > + futures_util::Stream<
            Item = Result<
                tokio_tungstenite::tungstenite::Message,
                tokio_tungstenite::tungstenite::Error,
            >,
        > + Unpin,
{
    use futures_util::SinkExt;
    use tokio_tungstenite::tungstenite::Message;
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": request_id,
            "path": "/api/v1/torque", "body": {"enable": true},
            "epoch_id": ep, "generation": generation
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(ws).await;
            if f["request_id"] == request_id {
                assert_eq!(f["type"], "command_ack", "arm torque failed: {f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if sup.get_observation().await.is_torqued {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// End-to-end test through the real `RtRecorder` + `RecorderAssembly` + executor tick ordering
/// (NOT `run_deterministic_mock_capture`): verifies raw-sample memory gating (Finding 9),
/// hardware poll-before-push timestamp ordering (`feedback_rx_s <= command_release_s`, Finding 5),
/// and full WS Damiao J4 parameter recovery.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_e2e_through_real_recorder_and_tick_ordering_plus_raw_sample_gating() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    let config = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::b601_dm()),
    );
    let (sup, exec, addr, server) =
        start_mock_executor_ws_with_config(config, "damiao_posvel", OperatorAuth::disabled()).await;

    // 1. Ordinary teach recording (`op_id` without RAW_SAMPLE_OP_ID_BIT) must NOT retain raw samples (Finding 9).
    let ordinary_op = 0x1001u64;
    let ack_ord = exec
        .start_recorder_session(ordinary_op, 128, 0)
        .await
        .unwrap()
        .unwrap();
    tokio::time::sleep(Duration::from_millis(120)).await;
    let fence_ord = exec
        .stop_recorder_session(ordinary_op, ack_ord.session_id, false, "test_ordinary", 0)
        .await
        .unwrap()
        .unwrap();
    let col_ord = exec.recorder_assembly().collect_session(fence_ord);
    assert!(
        !col_ord.frames.is_empty(),
        "ordinary recording must still collect RecordFrames"
    );
    assert!(
        col_ord.samples.is_empty(),
        "ordinary recording must not retain raw RecorderSamples (got {})",
        col_ord.samples.len()
    );

    // 2. Identification recording (`op_id | RAW_SAMPLE_OP_ID_BIT`) retains raw samples with hardware
    //    poll-before-push ordering (`feedback_rx_s[j] <= command_release_s`) and `sequence_verified`.
    let raw_op = 0x2002u64 | RAW_SAMPLE_OP_ID_BIT;
    let ack_raw = exec
        .start_recorder_session(raw_op, 128, 0)
        .await
        .unwrap()
        .unwrap();
    tokio::time::sleep(Duration::from_millis(140)).await;
    let fence_raw = exec
        .stop_recorder_session(raw_op, ack_raw.session_id, false, "test_raw", 0)
        .await
        .unwrap()
        .unwrap();
    let col_raw = exec.recorder_assembly().collect_session(fence_raw);
    assert!(
        col_raw.samples.len() >= 4,
        "raw session must collect samples (got {})",
        col_raw.samples.len()
    );
    for s in &col_raw.samples {
        assert!(s.sequence_verified, "mock/driver sequence_verified must be true");
        assert!(s.capture_raw);
        assert!(
            s.telemetry.cmd_submit_valid && s.telemetry.cmd_submit_t <= s.timestamp + 1e-6,
            "cmd_submit_t ({}) must be valid and <= timestamp ({})",
            s.telemetry.cmd_submit_t,
            s.timestamp
        );
        for j in 0..6 {
            assert!(
                s.feedback_rx_s[j].is_finite() && s.feedback_rx_s[j] <= s.telemetry.cmd_submit_t + 1e-6,
                "poll-before-push violated on J{}: rx={} > cmd_submit_t={}",
                j + 1,
                s.feedback_rx_s[j],
                s.telemetry.cmd_submit_t
            );
        }
    }

    // 3. Full WS identify_servo E2E on Damiao J4 through real executor + recorder + tick ordering.
    let (ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let (mut writer, mut reader) = ws.split();
    let (tx, mut rx) = tokio::sync::mpsc::unbounded_channel();
    let drain = tokio::spawn(async move {
        while let Some(Ok(Message::Text(raw))) = reader.next().await {
            let f: Value = serde_json::from_str(&raw).unwrap();
            if f["request_id"].is_u64()
                || f["type"] == "lease_granted"
                || f["type"] == "action_terminal"
            {
                let _ = tx.send(f);
            }
        }
    });

    writer
        .send(Message::Text(
            json!({ "type": "acquire_lease", "seq": 1, "client_id": "e2e-rec" })
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
    let generation = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx.recv().await.unwrap();
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    let ep = sup.get_observation().await.epoch_id;
    writer
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 1,
                "path": "/api/v1/torque", "body": {"enable": true},
                "epoch_id": ep, "generation": generation
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx.recv().await.unwrap();
            if f["request_id"] == 1 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline && !sup.get_observation().await.is_torqued {
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    let ep = sup.get_observation().await.epoch_id;
    writer
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 2,
                "path": IDENTIFY_SERVO_PATH,
                "body": {"joints": [3], "step_repeats": 2, "settle_s": 0.4},
                "epoch_id": ep, "generation": generation
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    let action_id = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx.recv().await.unwrap();
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    let finished = tokio::time::timeout(Duration::from_secs(30), async {
        let mut seq = 10u64;
        loop {
            seq += 1;
            let _ = writer
                .send(Message::Text(
                    json!({ "type": "heartbeat", "seq": seq, "generation": generation })
                        .to_string()
                        .into(),
                ))
                .await;
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == action_id && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    })
    .await
    .unwrap();

    assert_eq!(finished.state.as_str(), "done", "E2E recorder run failed: {finished:?}");
    let meas = finished.measurement.expect("measurement attached");
    assert_eq!(meas["complete"], true);
    assert_eq!(meas["capture_complete"], true);
    assert_eq!(meas["sequence_unverified"], false);
    assert!(meas["proposal"].is_object());
    let fitted_tau = meas["joints"][0]["tau_s"].as_f64().unwrap();
    let fit_delay = meas["joints"][0]["delay_ticks"].as_u64().unwrap();
    let rel_err = (fitted_tau - 0.185).abs() / 0.185;
    eprintln!("E2E_RECORDER DAMIAO J4: true_tau=0.1850 fit_tau={fitted_tau:.4} (err={:.2}%) delay={fit_delay}", rel_err * 100.0);
    assert!(rel_err <= 0.20, "E2E Damiao J4 tau={fitted_tau} err={:.2}%", rel_err * 100.0);
    assert!(fit_delay <= 1, "E2E Damiao J4 delay={fit_delay}");

    drain.abort();
    server.abort();
    exec.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_identify_servo_auth_and_feetech_0_05_refusal() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    // 1. Operator authorization + profile speed_scale refusal.
    let auth = OperatorAuth::enforced("123456", 1800);
    let (token, _) = auth.unlock("123456").unwrap();
    let config = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::b601_dm()),
    );
    let (sup, exec, addr, server) =
        start_mock_executor_ws_with_config(config, "damiao_posvel", auth).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "servo-auth-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let generation = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    // Without operator token -> OPERATOR_REQUIRED.
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 1,
            "path": IDENTIFY_SERVO_PATH, "body": {"joints": [3]},
            "epoch_id": ep, "generation": generation
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let rej = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 1 {
                break f;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(rej["type"], "command_reject", "{rej}");
    assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{rej}");

    ws.send(Message::Text(
        json!({ "type": "auth", "token": token }).to_string().into(),
    ))
    .await
    .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "auth_ack" {
                assert_eq!(f["role"], "operator", "{f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws, &sup, 2, generation).await;

    // speed_scale > 0.3 -> INVALID_COMMAND; speed_scale 0.2 > B601-DM max 0.1 -> SERVO_ID_NOT_QUALIFIED.
    for (req_id, spd, expected_code) in [(3, 0.5, "INVALID_COMMAND"), (4, 0.2, "SERVO_ID_NOT_QUALIFIED")] {
        let ep = sup.get_observation().await.epoch_id;
        ws.send(Message::Text(
            json!({
                "type": "command", "request_id": req_id,
                "path": IDENTIFY_SERVO_PATH, "body": {"joints": [3], "speed_scale": spd},
                "epoch_id": ep, "generation": generation
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let f = tokio::time::timeout(Duration::from_secs(5), async {
            loop {
                let m = next_ws_json(&mut ws).await;
                if m["request_id"] == req_id {
                    break m;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(f["type"], "command_reject", "{f}");
        assert_eq!(f["code"], expected_code, "{f}");
    }

    server.abort();
    exec.stop_and_join();

    // 2. Feetech preset over WS at 0.05 rad -> refused with exact INSUFFICIENT_EXCITATION and 0 motion.
    let cfg_f = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::so_arm101()),
    );
    let (sup_f, exec_f, addr_f, server_f) =
        start_mock_executor_ws_with_config(cfg_f, "feetech_sts3215", OperatorAuth::disabled()).await;
    let (ws_f, _) = connect_async(format!("ws://{addr_f}/api/v1/ws")).await.unwrap();
    let (mut writer_f, mut reader_f) = ws_f.split();
    let (tx_f, mut rx_f) = tokio::sync::mpsc::unbounded_channel();
    let drain_f = tokio::spawn(async move {
        while let Some(Ok(Message::Text(raw))) = reader_f.next().await {
            let f: Value = serde_json::from_str(&raw).unwrap();
            if f["request_id"].is_u64()
                || f["type"] == "lease_granted"
                || f["type"] == "action_terminal"
            {
                let _ = tx_f.send(f);
            }
        }
    });
    writer_f
        .send(Message::Text(
            json!({ "type": "acquire_lease", "seq": 1, "client_id": "feetech-test" })
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
    let gen_f = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx_f.recv().await.unwrap();
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    let ep_f = sup_f.get_observation().await.epoch_id;
    writer_f
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 1,
                "path": "/api/v1/torque", "body": {"enable": true},
                "epoch_id": ep_f, "generation": gen_f
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx_f.recv().await.unwrap();
            if f["request_id"] == 1 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    let deadline_f = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline_f && !sup_f.get_observation().await.is_torqued {
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    let ep_f = sup_f.get_observation().await.epoch_id;
    writer_f
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 2,
                "path": IDENTIFY_SERVO_PATH,
                "body": {"joints": [0], "step_amplitude_rad": 0.05, "speed_scale": 0.3, "step_repeats": 1, "settle_s": 0.2},
                "epoch_id": ep_f, "generation": gen_f
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    let action_id_f = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx_f.recv().await.unwrap();
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    let finished_f = tokio::time::timeout(Duration::from_secs(30), async {
        let mut seq = 10u64;
        loop {
            seq += 1;
            let _ = writer_f
                .send(Message::Text(
                    json!({ "type": "heartbeat", "seq": seq, "generation": gen_f })
                        .to_string()
                        .into(),
                ))
                .await;
            let obs = sup_f.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == action_id_f && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(80)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(finished_f.state.as_str(), "failed", "{finished_f:?}");
    assert_eq!(
        finished_f.code.as_ref().map(|c| c.as_str()),
        Some(CODE_INSUFFICIENT_EXCITATION),
        "{finished_f:?}"
    );
    let meas_f = finished_f.measurement.expect("diagnostics attached on refusal");
    assert_eq!(meas_f["joints"][0]["max_observed_motion_rad"].as_f64(), Some(0.0));
    assert!(meas_f["proposal"].is_null());

    drain_f.abort();
    server_f.abort();
    exec_f.stop_and_join();
}

/// Minimal in-memory `ArmDriver` for deterministic off-axis abort verification:
/// records every commanded target write and injects a `+0.03 rad` excursion on idle J2 on trigger.
struct OffAxisInjectDriver {
    dof: usize,
    states: Vec<JointState>,
    baseline: Vec<f32>,
    is_enabled: bool,
    seqs: Vec<u64>,
    rx_at: Vec<Option<Instant>>,
    inject_j2_excursion: Arc<AtomicBool>,
    written_j1_log: Arc<Mutex<Vec<(u64, f32)>>>,
    write_tick: Arc<AtomicU64>,
}

impl OffAxisInjectDriver {
    fn new(
        baseline: Vec<f32>,
        inject_j2_excursion: Arc<AtomicBool>,
        written_j1_log: Arc<Mutex<Vec<(u64, f32)>>>,
        write_tick: Arc<AtomicU64>,
    ) -> Self {
        let dof = baseline.len();
        let states = baseline
            .iter()
            .map(|&p| JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect();
        let now = Instant::now();
        Self {
            dof,
            states,
            baseline,
            is_enabled: false,
            seqs: vec![1; dof],
            rx_at: vec![Some(now); dof],
            inject_j2_excursion,
            written_j1_log,
            write_tick,
        }
    }
}

impl BoundedTxExt for OffAxisInjectDriver {
    fn last_target_tx_sent_mask(&self) -> u64 {
        (1u64 << self.dof) - 1
    }
}

impl RtDriverExt for OffAxisInjectDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: 16,
            max_rx_per_release: 16,
            worst_unit_time: Duration::from_micros(200),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(50),
            evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }

    fn startup_probe(
        &mut self,
        _deadline: Instant,
        out: &mut [armd::driver::rt_contract::AxisProbe],
    ) -> armd::driver::rt_contract::ProbeReport {
        armd::driver::rt_contract::testing::disarmed_probe(out)
    }

    fn begin_release(&mut self, _io: ReleaseIo) {}

    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: true,
        }
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let n = self.dof.min(out.len());
        let ev = TorqueEvidence {
            state: if self.is_enabled {
                TorqueReg::On
            } else {
                TorqueReg::Off
            },
            request_seq: 1,
            last_torque_tx_seq: 1,
            at: Some(Instant::now()),
            reads: 2,
        };
        out[..n].fill(ev);
        n
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let tick = self.write_tick.fetch_add(1, Ordering::SeqCst) + 1;
        if let Some(t0) = hold.first() {
            self.written_j1_log.lock().unwrap().push((tick, t0.position));
            self.states[0].position = t0.position;
        }
        Ok(StopOutput::Sent {
            mask: (1u64 << hold.len()) - 1,
        })
    }
}

impl ArmDriver for OffAxisInjectDriver {
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> {
        Some(self)
    }

    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> {
        Some(self)
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }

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

    fn has_per_frame_feedback_seq(&self) -> bool {
        true
    }

    fn feedback_seqs(&self) -> Vec<u64> {
        self.seqs.clone()
    }

    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.dof]
    }

    fn enable_state(&self) -> EnableState {
        if self.is_enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn check_hardware_status(&self) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend_from_slice(&self.states);
        Some(())
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let now = Instant::now();
        for j in 0..self.dof {
            self.seqs[j] = self.seqs[j].saturating_add(1);
            self.rx_at[j] = Some(now);
        }
        // Inject a +0.03 rad off-axis excursion on idle J2 (index 1) when armed by test.
        self.states[1].position = if self.inject_j2_excursion.load(Ordering::SeqCst) {
            self.baseline[1] + 0.03
        } else {
            self.baseline[1]
        };
        Ok(self.states.clone())
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let tick = self.write_tick.fetch_add(1, Ordering::SeqCst) + 1;
        if let Some(t0) = targets.first() {
            self.written_j1_log.lock().unwrap().push((tick, t0.position));
            self.states[0].position = t0.position;
        }
        Ok(())
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.is_enabled = enabled;
        Ok(())
    }

    fn clear_fault(&mut self) -> Result<(), ArmDriverError> {
        Ok(())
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
        for (slot, &i) in out.iter_mut().zip(joints.iter()) {
            let Some(st) = self.states.get(i) else {
                return false;
            };
            *slot = st.position;
        }
        true
    }

    fn is_enabled(&self) -> bool {
        self.is_enabled
    }
}

/// Finding 1 + 2 + 4: Off-axis motion on idle J2 aborts immediately, freezes commanded J1
/// positions within 1 tick after the abort tick, skips fitting (diagnostics only, no proposal),
/// and latches `SERVO_ID_INSPECT_REQUIRED` until `inspected: true` is supplied.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_identify_servo_off_axis_abort_freezes_commanded_within_one_tick_and_latches_inspect() {
    use futures_util::SinkExt;
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    let config = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::b601_dm()),
    );
    let baseline = open_gripper_baseline(&config);
    let inject_j2 = Arc::new(AtomicBool::new(false));
    let written_j1_log = Arc::new(Mutex::new(Vec::<(u64, f32)>::new()));
    let write_tick = Arc::new(AtomicU64::new(0));
    let driver = OffAxisInjectDriver::new(
        baseline.clone(),
        Arc::clone(&inject_j2),
        Arc::clone(&written_j1_log),
        Arc::clone(&write_tick),
    );

    let sup = Arc::new(ArmSupervisor::new(config));
    sup.set_driver(Box::new(driver)).await;
    {
        let mut inner = sup.inner().write().await;
        inner.lease_timeout = Duration::from_secs(60);
        inner.collision.enabled = true;
        inner.commanded_positions = baseline.clone();
        inner.measured_positions = baseline.clone();
        inner.tick(0.02);
    }
    let exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .expect("start driver-backed executor");
    let router = armd::api::create_router(sup.clone(), OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    assert!(addr.port() >= 19000);
    let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    let fb_deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < fb_deadline {
        if sup
            .hub()
            .latest()
            .is_some_and(|s| s.rt.owner.feedback_valid)
        {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "off-axis-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws, &sup, 1, gen).await;

    // Slow speed scale so J1 trajectory spans ~25 ticks (~0.5 s), giving ample time to inject mid-motion.
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {
                "joints": [0],
                "step_amplitude_rad": 0.02,
                "speed_scale": 0.02,
                "step_repeats": 2,
                "settle_s": 1.0,
                "operator_present": true
            },
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let aid = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    // Wait until J1 is actively moving mid-child, then inject +0.03 rad off-axis excursion on J2.
    let base_j1 = baseline[0];
    let start_wait = Instant::now();
    while start_wait.elapsed() < Duration::from_secs(5) {
        let obs = sup.get_observation().await;
        if (obs.commanded_positions[0] - base_j1).abs() > 0.002 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let inject_tick = write_tick.load(Ordering::SeqCst);
    inject_j2.store(true, Ordering::SeqCst);

    let finished = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == aid && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    let abort_done_tick = write_tick.load(Ordering::SeqCst);
    // Let a few more ticks run to confirm commanded J1 remains strictly frozen.
    tokio::time::sleep(Duration::from_millis(120)).await;

    assert_eq!(finished.state.as_str(), "failed", "{finished:?}");
    assert_eq!(
        finished.code.as_ref().map(|c| c.as_str()),
        Some("OFF_AXIS_MOTION"),
        "{finished:?}"
    );
    let meas = finished.measurement.expect("diagnostics attached on abort");
    assert_eq!(meas["complete"], false);
    assert!(
        meas["joints"].as_array().is_some_and(|a| a.is_empty()),
        "aborted run must NOT fit joints: {meas}"
    );
    assert!(meas["proposal"].is_null());
    assert!(sup.servo_id_proposals().safety_abort_latched().is_some());

    // Verify commanded J1 positions froze within 1 tick of abort_done_tick (no further motion after abort).
    let log = written_j1_log.lock().unwrap().clone();
    let post_abort: Vec<(u64, f32)> = log
        .iter()
        .copied()
        .filter(|&(t, _)| t >= abort_done_tick.saturating_add(1))
        .collect();
    assert!(
        post_abort.len() >= 3,
        "expected >= 3 ticks after abort (inject={inject_tick}, abort_done={abort_done_tick}, total={})",
        log.len()
    );
    let frozen_pos = post_abort[0].1;
    for &(t, p) in &post_abort {
        assert!(
            (p - frozen_pos).abs() < 1e-6,
            "commanded J1 kept moving after abort tick {abort_done_tick}: tick {t} pos={p} vs frozen={frozen_pos}"
        );
    }
    // Also verify J1 aborted well before reaching the full 0.02 rad target (stopped mid-move).
    assert!(
        (frozen_pos - base_j1).abs() < 0.019,
        "expected J1 to freeze mid-trajectory before target, got delta={:.4}",
        (frozen_pos - base_j1).abs()
    );

    // Restore J2 to baseline and verify latch refuses next run without `inspected: true`.
    inject_j2.store(false, Ordering::SeqCst);
    tokio::time::sleep(Duration::from_millis(80)).await;
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 3,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0], "operator_present": true},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let rej_latch = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 3 {
                break f;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(rej_latch["type"], "command_reject", "{rej_latch}");
    assert_eq!(rej_latch["code"], "SERVO_ID_INSPECT_REQUIRED", "{rej_latch}");

    // With `inspected: true`, admission succeeds and clears the latch!
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 4,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0], "operator_present": true, "inspected": true, "settle_s": 0.3},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let ack_inspected = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 4 {
                break f;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(ack_inspected["type"], "command_ack", "{ack_inspected}");
    assert!(sup.servo_id_proposals().safety_abort_latched().is_none());

    // Stop cleanly before teardown.
    let ep = sup.get_observation().await.epoch_id;
    let _ = ws
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 5,
                "path": "/api/v1/motion/stop", "body": {},
                "epoch_id": ep, "generation": gen
            })
            .to_string()
            .into(),
        ))
        .await;
    tokio::time::sleep(Duration::from_millis(80)).await;

    server.abort();
    exec.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_identify_servo_stop_and_lease_loss_abort_diagnostics_only() {
    use futures_util::SinkExt;
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    // 1. Explicit stop mid-run aborts cleanly with diagnostics only (no fit, no proposal).
    let cfg = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::b601_dm()),
    );
    let (sup, exec, addr, server) =
        start_mock_executor_ws_with_config(cfg, "damiao_posvel", OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "stop-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws, &sup, 1, gen).await;
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0, 1], "step_repeats": 2, "settle_s": 1.0},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let aid = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    tokio::time::sleep(Duration::from_millis(250)).await;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 3,
            "path": "/api/v1/motion/stop", "body": {},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let stopped = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == aid && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    })
    .await
    .unwrap();
    assert_ne!(stopped.state.as_str(), "done", "stopped run must not report done: {stopped:?}");
    assert!(sup.servo_id_proposals().latest_valid().is_none());
    server.abort();
    exec.stop_and_join();

    // 2. Lease loss mid-run aborts cleanly without fit or proposal.
    let cfg2 = qualified_mock_config(
        ArmConfig::rebot_dm(),
        Some(ServoIdentificationProfile::b601_dm()),
    );
    let (sup2, exec2, addr2, server2) =
        start_mock_executor_ws_with_config(cfg2, "damiao_posvel", OperatorAuth::disabled()).await;
    let (mut ws2, _) = connect_async(format!("ws://{addr2}/api/v1/ws")).await.unwrap();
    ws2.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "lease-loss-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen2 = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws2).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws2, &sup2, 1, gen2).await;
    let ep2 = sup2.get_observation().await.epoch_id;
    ws2.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0, 1], "step_repeats": 2, "settle_s": 1.0},
            "epoch_id": ep2, "generation": gen2
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let aid2 = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws2).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    tokio::time::sleep(Duration::from_millis(250)).await;
    let _ = ws2
        .send(Message::Text(
            json!({ "type": "release_lease", "seq": 2, "generation": gen2 })
                .to_string()
                .into(),
        ))
        .await;
    drop(ws2);

    let aborted = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let obs = sup2.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == aid2 && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    })
    .await
    .unwrap();
    assert_ne!(aborted.state.as_str(), "done", "lease-lost run must not report done: {aborted:?}");
    assert!(sup2.servo_id_proposals().latest_valid().is_none());

    server2.abort();
    exec2.stop_and_join();
}

/// Complete admission refusal matrix covering Findings 2 & 3:
/// user-saved `inspect`, profile `ui.presets.inspect`, missing profile block on real follower,
/// J5 on B601-DM, amplitude over profile & tracking limits, missing `operator_present`,
/// collision guard off (even on mock), closed gripper jaws, and safety-abort latch.
#[tokio::test]
async fn admission_refusals_real_and_mock_followers() {
    async fn fresh_base_snap(sup: &ArmSupervisor, baseline: &[f32]) -> ActionSnapshot {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = true;
        inner.torque_intent = armd::TorqueIntent::On;
        inner.collision.enabled = true;
        inner.commanded_positions = baseline.to_vec();
        inner.measured_positions = baseline.to_vec();
        inner.tick(0.02);
        let stamp = inner.current_admission_stamp();
        ActionSnapshot::from_inner(&inner, stamp, Instant::now() + Duration::from_secs(10))
    }

    let mut config = ArmConfig::rebot_dm();
    if let Some(c) = config.collision.as_mut() {
        c.enabled = true;
    }
    let baseline = open_gripper_baseline(&config);
    let sup = Arc::new(ArmSupervisor::new(config.clone()));

    // Baseline mock snapshot passes admission and defaults to B601-DM qualified axes [0,1,2,3,5] (no J5!).
    let snap_base = fresh_base_snap(&sup, &baseline).await;
    let ok_plan = prepare_from_snapshot(&sup, &snap_base, &json!({})).expect("baseline admitted");
    assert_eq!(ok_plan.joints, vec![0, 1, 2, 3, 5], "J5 must be excluded by default on B601-DM");

    // 1. User-saved pose named "inspect" MUST NOT be accepted -> START_POSE_OUT_OF_TOLERANCE.
    let mut user_inspect_pos = baseline.clone();
    user_inspect_pos[0] += 0.4;
    let mut user_inspect_snap = fresh_base_snap(&sup, &baseline).await;
    user_inspect_snap.measured_positions = user_inspect_pos.clone();
    user_inspect_snap.commanded_positions = user_inspect_pos.clone();
    let mut env = (*user_inspect_snap.env).clone();
    env.poses.poses.push(NamedPose {
        name: "inspect".into(),
        positions: user_inspect_pos.clone(),
        ..Default::default()
    });
    user_inspect_snap.env = Arc::new(env);
    let err = prepare_from_snapshot(&sup, &user_inspect_snap, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("START_POSE_OUT_OF_TOLERANCE"),
        "user-saved inspect pose must be refused, got {err:?}"
    );

    // 1b. Profile-owned `ui.presets.inspect` IS accepted!
    let mut prof_inspect_snap = fresh_base_snap(&sup, &baseline).await;
    prof_inspect_snap.measured_positions = user_inspect_pos.clone();
    prof_inspect_snap.commanded_positions = user_inspect_pos.clone();
    let mut env_pi = (*prof_inspect_snap.env).clone();
    env_pi.poses.poses.push(NamedPose {
        name: "inspect".into(),
        positions: user_inspect_pos.clone(),
        ..Default::default()
    });
    env_pi.config.ui = Some(json!({ "presets": { "inspect": user_inspect_pos } }));
    prof_inspect_snap.env = Arc::new(env_pi);
    prepare_from_snapshot(&sup, &prof_inspect_snap, &json!({"allow_pose_name": "inspect"}))
        .expect("profile-owned ui.presets.inspect must be admitted");

    // 2. Missing `servo_identification` block on real follower -> SERVO_ID_NOT_QUALIFIED.
    let mut no_block_hw = fresh_base_snap(&sup, &baseline).await;
    let mut env_nb = (*no_block_hw.env).clone();
    env_nb.driver_present = true;
    env_nb.config.servo_identification = None;
    no_block_hw.env = Arc::new(env_nb);
    let err = prepare_from_snapshot(&sup, &no_block_hw, &json!({"operator_present": true})).unwrap_err();
    assert!(
        format!("{err:?}").contains("SERVO_ID_NOT_QUALIFIED"),
        "missing profile block on real follower must be refused, got {err:?}"
    );

    // 3. J5 (index 4) requested on B601-DM -> SERVO_ID_NOT_QUALIFIED.
    let snap_j5 = fresh_base_snap(&sup, &baseline).await;
    let err = prepare_from_snapshot(&sup, &snap_j5, &json!({"joints": [4]})).unwrap_err();
    assert!(
        format!("{err:?}").contains("SERVO_ID_NOT_QUALIFIED"),
        "J5 on B601-DM must be refused, got {err:?}"
    );

    // 4. Amplitude over profile max_amplitude_rad (0.02 on B601-DM) -> SERVO_ID_NOT_QUALIFIED.
    let snap_amp = fresh_base_snap(&sup, &baseline).await;
    let err = prepare_from_snapshot(&sup, &snap_amp, &json!({"step_amplitude_rad": 0.03})).unwrap_err();
    assert!(
        format!("{err:?}").contains("SERVO_ID_NOT_QUALIFIED"),
        "amplitude > profile max must be refused, got {err:?}"
    );

    // 4b. Amplitude >= profile following_error.max_error_rad (no 0.05 floor!) -> AMPLITUDE_EXCEEDS_TRACKING_LIMIT.
    let mut tight_fe = fresh_base_snap(&sup, &baseline).await;
    let mut env_fe = (*tight_fe.env).clone();
    env_fe.config.following_error.max_error_rad = 0.02;
    tight_fe.env = Arc::new(env_fe);
    let err = prepare_from_snapshot(&sup, &tight_fe, &json!({"step_amplitude_rad": 0.02})).unwrap_err();
    assert!(
        format!("{err:?}").contains("AMPLITUDE_EXCEEDS_TRACKING_LIMIT"),
        "amplitude >= following_error limit must be refused, got {err:?}"
    );

    // 5. Real follower without `operator_present: true` -> OPERATOR_CONFIRMATION_REQUIRED.
    let mut hw_snap = fresh_base_snap(&sup, &baseline).await;
    let mut env_hw = (*hw_snap.env).clone();
    env_hw.driver_present = true;
    hw_snap.env = Arc::new(env_hw);
    let err = prepare_from_snapshot(&sup, &hw_snap, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("OPERATOR_CONFIRMATION_REQUIRED"),
        "real follower without operator_present must be refused, got {err:?}"
    );

    // 6. Collision guard off on follower that supports it (even mock!) -> COLLISION_GUARD_REQUIRED.
    let mut guard_off_cfg = ArmConfig::rebot_dm();
    guard_off_cfg.collision.as_mut().unwrap().enabled = false;
    let sup_off = Arc::new(ArmSupervisor::new(guard_off_cfg));
    let snap_off = {
        let mut inner = sup_off.inner().write().await;
        inner.is_torqued = true;
        inner.torque_intent = armd::TorqueIntent::On;
        inner.collision.enabled = false;
        inner.commanded_positions = baseline.clone();
        inner.measured_positions = baseline.clone();
        inner.tick(0.02);
        let stamp = inner.current_admission_stamp();
        ActionSnapshot::from_inner(&inner, stamp, Instant::now() + Duration::from_secs(10))
    };
    let err = prepare_from_snapshot(&sup_off, &snap_off, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("COLLISION_GUARD_REQUIRED"),
        "collision guard off on 6-DOF gravity-modeled follower must be refused even on mock, got {err:?}"
    );

    // 7. Closed / clamped gripper jaws (even when `held` is None after restart) -> GRIPPER_NOT_EMPTY.
    let mut closed_jaw = fresh_base_snap(&sup, &baseline).await;
    closed_jaw.measured_positions[6] = 0.0; // B601-DM closed_rad = 0.0 (open_rad = -5.7)
    let err = prepare_from_snapshot(&sup, &closed_jaw, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("GRIPPER_NOT_EMPTY"),
        "closed gripper jaws must be refused, got {err:?}"
    );

    // 7b. Software held object -> GRIPPER_NOT_EMPTY; gripper joint index -> INVALID_COMMAND.
    let mut held_snap = fresh_base_snap(&sup, &baseline).await;
    held_snap.owner.held = Some(armd::rt_core::publish::PublishedHeld {
        label: armd::model::HolderLabel::new("cube"),
        spill_safe: false,
    });
    let err = prepare_from_snapshot(&sup, &held_snap, &json!({})).unwrap_err();
    assert!(format!("{err:?}").contains("GRIPPER_NOT_EMPTY"), "{err:?}");
    let snap_gripper_joint = fresh_base_snap(&sup, &baseline).await;
    let err = prepare_from_snapshot(&sup, &snap_gripper_joint, &json!({"joints": [6]})).unwrap_err();
    assert!(format!("{err:?}").contains("INVALID_COMMAND"), "{err:?}");

    // 8. Safety-abort latch refuses until `inspected: true` is supplied.
    sup.servo_id_proposals().latch_safety_abort("OFF_AXIS_MOTION: test");
    let snap_latched = fresh_base_snap(&sup, &baseline).await;
    let err = prepare_from_snapshot(&sup, &snap_latched, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("SERVO_ID_INSPECT_REQUIRED"),
        "latched abort without inspected must be refused, got {err:?}"
    );
    let snap_inspected = fresh_base_snap(&sup, &baseline).await;
    let ok_inspected = prepare_from_snapshot(&sup, &snap_inspected, &json!({"inspected": true}))
        .expect("inspected: true must pass latch");
    assert!(ok_inspected.inspected);
    sup.servo_id_proposals().clear_safety_abort();
}
