#![cfg(feature = "policy-runtime")]

use std::fs;
use std::net::SocketAddr;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tempfile::tempdir;
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message;

use armd::api::create_router_with_sandbox;
use armd::api::sandbox::SandboxState;
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, GripperPolicy, JointLimit, JointState, PolicyObservation};
use armd::motion::PolicyStats;
use armd::policy_runtime::{
    compute_release_digest, compute_residual_release_digest, encode_rmlp_bytes, load_backend,
    preflight_rmlp_pair_budget, prepare_policy, spawn_executor_policy_runner, spawn_policy_runner,
    Activation, CommitGateDecision, CommitGateParams, ExecutorPolicyRunParams, MlpBackend,
    MlpLayerSpec, PolicyBackend, PolicyError, PolicyMode, PolicyRunStart, PolicySnapshot,
    PreparedPolicy, StrictPolicyContract, EMPTY_CALIBRATION_DIGEST, MAX_PARAMS,
};
use armd::rt_core::broker::{Authority, ClientId, Reply};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::lease::ConnectionHandle;
use armd::rt_core::requests::policy::{BeginPolicySpec, PolicyCommand, ReservePolicyLoadSpec};
use armd::{ArmError, ArmSupervisor, OperatorAuth};

fn make_6dof_config() -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.dof = 6;
    cfg.profile_id = Some("so-arm101".into());
    cfg.joint_names = (1..=6).map(|i| format!("j{i}")).collect();
    cfg.limits = (1..=6)
        .map(|i| JointLimit::new(format!("j{i}"), -2.0, 2.0, 2.0, 10.0))
        .collect();
    cfg.home_positions = vec![0.0; 6];
    cfg.lease_timeout_ms = 5_000;
    cfg
}

fn identity_layer(dim: usize, gain: f32, bias: f32) -> MlpLayerSpec {
    let mut w = vec![0.0f32; dim * dim];
    for i in 0..dim {
        w[i * dim + i] = gain;
    }
    MlpLayerSpec::new(dim, dim, Activation::None, w, vec![bias; dim])
}

fn const_layer(in_dim: usize, out_dim: usize, bias: Vec<f32>) -> MlpLayerSpec {
    MlpLayerSpec::new(in_dim, out_dim, Activation::None, vec![0.0f32; in_dim * out_dim], bias)
}

fn write_file_rel(dir: &Path, rel: &str, bytes: &[u8]) {
    let p = dir.join(rel);
    if let Some(parent) = p.parent() {
        fs::create_dir_all(parent).unwrap();
    }
    fs::write(&p, bytes).unwrap();
}

fn write_residual_pack(
    dir: &Path,
    base_rel: &str,
    base_bytes: &[u8],
    res_rel: &str,
    res_bytes: &[u8],
    manifest: &Value,
) -> String {
    let pj_bytes = serde_json::to_vec_pretty(manifest).unwrap();
    fs::write(dir.join("policy.json"), &pj_bytes).unwrap();
    write_file_rel(dir, base_rel, base_bytes);
    write_file_rel(dir, res_rel, res_bytes);
    let norm = |s: &str| s.trim_start_matches("./").to_string();
    compute_residual_release_digest(&pj_bytes, base_bytes, &norm(base_rel), res_bytes, &norm(res_rel))
}

fn valid_residual_manifest(
    base_file: &str,
    res_file: &str,
    scale: Value,
    max_residual: Value,
    input_includes_base_action: bool,
) -> Value {
    json!({
        "format": "rebot-onnx-policy/v1",
        "name": "residual_test",
        "robot": "so-arm101",
        "unit_mode": "rad",
        "action_dim": 6,
        "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
        "model_file": base_file,
        "residual": {
            "model_file": res_file,
            "scale": scale,
            "max_residual": max_residual,
            "input_includes_base_action": input_includes_base_action
        }
    })
}

fn hex_encode(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

fn hex_decode(s: &str) -> Vec<u8> {
    assert_eq!(s.len() % 2, 0);
    let val = |c: u8| match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        b'A'..=b'F' => c - b'A' + 10,
        _ => panic!("invalid hex char {}", c as char),
    };
    s.as_bytes().chunks_exact(2).map(|c| (val(c[0]) << 4) | val(c[1])).collect()
}

struct DummyRealDriver {
    q: Vec<f32>,
    torqued: bool,
}

impl DummyRealDriver {
    fn new(dof: usize) -> Self {
        Self { q: vec![0.0; dof], torqued: false }
    }
}

impl ArmDriver for DummyRealDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: false,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> EnableState {
        if self.torqued { EnableState::Enabled } else { EnableState::Disabled }
    }
    fn is_feedback_valid(&self) -> bool { true }
    fn has_driver_fresh_position_api(&self) -> bool { true }
    fn fresh_joint_positions_into(&self, joints: &[usize], _max_age: Duration, out: &mut [f32]) -> bool {
        for (dst, &j) in out.iter_mut().zip(joints) {
            let Some(&p) = self.q.get(j) else { return false; };
            *dst = p;
        }
        true
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend(self.q.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }));
        Some(())
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); self.q.len()] }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self.q.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }).collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(self.q.len()) {
            self.q[i] = t.position;
        }
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.torqued = enabled;
        Ok(())
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> { Some(self) }
}

impl armd::driver::rt_contract::RtDriverExt for DummyRealDriver {
    fn startup_probe(
        &mut self,
        _deadline: Instant,
        axes: &mut [armd::driver::rt_contract::AxisProbe],
    ) -> armd::driver::rt_contract::ProbeReport {
        use armd::driver::rt_contract::*;
        axes.fill(AxisProbe::Answered {
            torque: if self.torqued { TorqueReg::On } else { TorqueReg::Off },
            fault: None, mode: None, position_fresh: true, at: Instant::now(),
        });
        ProbeReport::PASSIVE
    }
    fn rt_io_bounds(&self) -> armd::driver::rt_contract::RtIoBounds {
        use armd::driver::rt_contract::*;
        RtIoBounds {
            unit: IoUnit::CanFrame, max_tx_per_release: 16, max_rx_per_release: 16,
            worst_unit_time: Duration::from_micros(500), axis_watchdog: None,
            stall_limit: Duration::from_millis(100), evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _io: armd::driver::rt_contract::ReleaseIo) {}
    fn end_release(&mut self) -> armd::driver::rt_contract::ReleaseIoUsed {
        armd::driver::rt_contract::ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
    }
    fn torque_evidence_into(&self, out: &mut [armd::driver::rt_contract::TorqueEvidence]) -> usize {
        use armd::driver::rt_contract::*;
        let n = self.q.len().min(out.len());
        let state = if self.torqued { TorqueReg::On } else { TorqueReg::Off };
        out[..n].fill(TorqueEvidence { state, request_seq: 1, last_torque_tx_seq: 1, at: Some(Instant::now()), reads: 1 });
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<armd::driver::rt_contract::StopOutput, ArmDriverError> {
        Ok(armd::driver::rt_contract::StopOutput::Sent { mask: (1u64 << hold.len()) - 1 })
    }
}

struct ScriptedBackend {
    in_dim: usize,
    out_dim: usize,
    calls: Arc<AtomicUsize>,
    seen_inputs: Arc<Mutex<Vec<Vec<f32>>>>,
    outputs: Vec<Vec<f32>>,
}

impl ScriptedBackend {
    fn new(in_dim: usize, out_dim: usize, outputs: Vec<Vec<f32>>) -> (Self, Arc<AtomicUsize>, Arc<Mutex<Vec<Vec<f32>>>>) {
        let calls = Arc::new(AtomicUsize::new(0));
        let seen = Arc::new(Mutex::new(Vec::new()));
        (Self { in_dim, out_dim, calls: calls.clone(), seen_inputs: seen.clone(), outputs }, calls, seen)
    }
}

impl PolicyBackend for ScriptedBackend {
    fn backend_name(&self) -> &'static str { "mlp" }
    fn input_dim(&self) -> usize { self.in_dim }
    fn output_dim(&self) -> usize { self.out_dim }
    fn infer(&mut self, input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
        let idx = self.calls.fetch_add(1, Ordering::SeqCst);
        self.seen_inputs.lock().unwrap().push(input.to_vec());
        output.copy_from_slice(&self.outputs[idx.min(self.outputs.len() - 1)]);
        Ok(())
    }
}

async fn start_ws_server(sup: Arc<ArmSupervisor>, sandbox: Arc<SandboxState>, auth: OperatorAuth) -> SocketAddr {
    let router = create_router_with_sandbox(sup, auth, sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router.into_make_service_with_connect_info::<SocketAddr>()).await.unwrap();
    });
    addr
}

async fn ws_next_matching<S>(ws: &mut S, mut pred: impl FnMut(&Value) -> bool) -> Value
where
    S: futures_util::Stream<Item = Result<Message, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("WS timeout")
            .expect("WS closed")
            .expect("WS err");
        if let Message::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if pred(&v) {
                return v;
            }
        }
    }
    panic!("matching WS message did not arrive before timeout");
}

async fn ws_acquire_lease<S>(ws: &mut S, client_id: &str) -> (u64, u64)
where
    S: futures_util::Sink<Message, Error = tokio_tungstenite::tungstenite::Error>
        + futures_util::Stream<Item = Result<Message, tokio_tungstenite::tungstenite::Error>>
        + Unpin,
{
    ws.send(Message::Text(
        json!({"type": "acquire_lease", "client_id": client_id, "force": true, "seq": 1})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let rep = ws_next_matching(ws, |v| v["type"] == "lease_granted").await;
    let gen = rep["generation"].as_u64().unwrap();
    let ep = rep["epoch_id"].as_u64().unwrap_or(1);
    (gen, ep)
}

async fn ws_send_cmd<S>(ws: &mut S, req_id: u64, client_id: &str, gen: u64, ep: u64, path: &str, body: Value) -> Value
where
    S: futures_util::Sink<Message, Error = tokio_tungstenite::tungstenite::Error>
        + futures_util::Stream<Item = Result<Message, tokio_tungstenite::tungstenite::Error>>
        + Unpin,
{
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": req_id, "client_id": client_id,
            "generation": gen, "epoch_id": ep, "path": path, "body": body
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    ws_next_matching(ws, |v| v["request_id"] == req_id).await
}

#[test]
fn legacy_omitted_and_null_residual_digest_load_run_and_omit_telemetry() {
    assert_eq!(
        compute_release_digest(br#"{"hello":1}"#, b"\x08\x01", "sub/model.onnx"),
        "e2c302076321dddd3806d044bc73024b31a3c852ef9fdc00d14e6ca961f14803"
    );

    let cfg = make_6dof_config();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.05)]).unwrap();
    let m_omitted = json!({
        "format": "rebot-onnx-policy/v1", "name": "legacy_omitted", "unit_mode": "rad",
        "action_dim": 6, "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"], "model_file": "model.rmlp"
    });
    let dir_o = tempdir().unwrap();
    let pj_o = serde_json::to_vec(&m_omitted).unwrap();
    fs::write(dir_o.path().join("policy.json"), &pj_o).unwrap();
    fs::write(dir_o.path().join("model.rmlp"), &base_rmlp).unwrap();
    let snap_o = PolicySnapshot::load_from_dir(dir_o.path()).unwrap();
    assert!(snap_o.residual_model.is_none());
    assert_eq!(snap_o.release_digest, compute_release_digest(&pj_o, &base_rmlp, "model.rmlp"));
    let mut prep_o = prepare_policy(dir_o.path(), &cfg).unwrap();
    assert!(!prep_o.residual_enabled());
    let out_o = prep_o.step_infer(&[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]).unwrap();

    let dir_n = tempdir().unwrap();
    let mut m_null = m_omitted;
    m_null["residual"] = Value::Null;
    let pj_n = serde_json::to_vec(&m_null).unwrap();
    fs::write(dir_n.path().join("policy.json"), &pj_n).unwrap();
    fs::write(dir_n.path().join("model.rmlp"), &base_rmlp).unwrap();
    let snap_n = PolicySnapshot::load_from_dir(dir_n.path()).unwrap();
    assert!(snap_n.residual_model.is_none());
    assert_eq!(snap_n.release_digest, compute_release_digest(&pj_n, &base_rmlp, "model.rmlp"));
    let mut prep_n = prepare_policy(dir_n.path(), &cfg).unwrap();
    assert!(!prep_n.residual_enabled());
    assert_eq!(out_o, prep_n.step_infer(&[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]).unwrap());

    // Default false residual_enabled is omitted on serialization; true round-trips.
    assert!(serde_json::to_value(PolicyObservation::default()).unwrap().get("residual_enabled").is_none());
    assert!(serde_json::to_value(PolicyStats::default()).unwrap().get("residual_enabled").is_none());
    let obs_t = serde_json::to_value(PolicyObservation { residual_enabled: true, ..PolicyObservation::default() }).unwrap();
    assert_eq!(obs_t.get("residual_enabled"), Some(&json!(true)));
    assert!(serde_json::from_value::<PolicyObservation>(obs_t).unwrap().residual_enabled);
    let stats_t = serde_json::to_value(PolicyStats { residual_enabled: true, ..PolicyStats::default() }).unwrap();
    assert_eq!(stats_t.get("residual_enabled"), Some(&json!(true)));
    assert!(serde_json::from_value::<PolicyStats>(stats_t).unwrap().residual_enabled);
}

#[test]
fn residual_three_entry_digest_order_and_canonical_paths() {
    let dir = tempdir().unwrap();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.0)]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.01; 6])]).unwrap();
    let manifest = valid_residual_manifest("./models/base.rmlp", "./models/residual.rmlp", json!(1.0), json!(0.1), false);
    let expected = write_residual_pack(dir.path(), "models/base.rmlp", &base_rmlp, "models/residual.rmlp", &res_rmlp, &manifest);

    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    assert_eq!(snap.model_rel_posix, "models/base.rmlp");
    assert_eq!(snap.residual_model.as_ref().unwrap().model_rel_posix, "models/residual.rmlp");
    assert_eq!(snap.release_digest, expected);

    // Order policy.json -> base -> residual is distinct from swapped order.
    let swapped = compute_residual_release_digest(
        &snap.policy_json_bytes, &res_rmlp, "models/residual.rmlp", &base_rmlp, "models/base.rmlp",
    );
    assert_ne!(snap.release_digest, swapped);

    let mut mutated = res_rmlp;
    *mutated.last_mut().unwrap() ^= 0x01;
    fs::write(dir.path().join("models/residual.rmlp"), &mutated).unwrap();
    assert_ne!(PolicySnapshot::load_from_dir(dir.path()).unwrap().release_digest, snap.release_digest);
}

#[test]
fn residual_manifest_validation_and_path_containment() {
    let cfg = make_6dof_config();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.0)]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.01; 6])]).unwrap();
    let parse_code = |m: &Value| -> String {
        let err = StrictPolicyContract::parse(&serde_json::to_vec(m).unwrap()).unwrap_err();
        match ArmError::from(err) {
            ArmError::Rejected { code, .. } => code,
            other => panic!("unexpected ArmError: {other:?}"),
        }
    };

    // Unknown residual key, missing required keys, non-boolean flag -> INVALID_POLICY
    let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    m["residual"]["extra_key"] = json!(true);
    assert_eq!(parse_code(&m), "INVALID_POLICY");
    for key in ["model_file", "scale", "max_residual", "input_includes_base_action"] {
        let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
        m["residual"].as_object_mut().unwrap().remove(key);
        assert_eq!(parse_code(&m), "INVALID_POLICY", "missing {key}");
    }
    let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    m["residual"]["input_includes_base_action"] = json!(1);
    assert_eq!(parse_code(&m), "INVALID_POLICY");

    // Bounds & shapes for scale, max_residual, output-only normalization, chunking
    for bad in [json!(-0.1), json!(-1e-50), json!([1.0, 1.0]), json!("0.5")] {
        assert_eq!(parse_code(&valid_residual_manifest("model.rmlp", "res.rmlp", bad, json!(0.1), false)), "INVALID_POLICY");
    }
    for bad in [json!(0.0), json!(-0.1), json!(1e-50), json!(vec![0.1; 5]), json!(null)] {
        assert_eq!(parse_code(&valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), bad, false)), "INVALID_POLICY");
    }
    for bad_norm in [
        json!({}),
        json!({"action_mean": vec![0.0; 6]}),
        json!({"action_std": vec![1.0; 6]}),
        json!({"action_mean": vec![0.0; 6], "action_std": [1.0, 0.0, 1.0, 1.0, 1.0, 1.0]}),
        json!({"action_mean": vec![0.0; 5], "action_std": vec![1.0; 5]}),
        json!({"state_mean": vec![0.0; 6], "state_std": vec![1.0; 6], "action_mean": vec![0.0; 6], "action_std": vec![1.0; 6]}),
    ] {
        let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
        m["residual"]["normalization"] = bad_norm;
        assert_eq!(parse_code(&m), "INVALID_POLICY");
    }
    let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    m["chunking"] = json!({"chunk_size": 4, "replan_every": 2});
    assert_eq!(parse_code(&m), "INVALID_POLICY");

    // Unsupported model formats -> UNSUPPORTED_BACKEND
    for (b, r) in [("model.onnx", "res.rmlp"), ("model.mlp.json", "res.rmlp"), ("model.rmlp", "res.onnx"), ("model.rmlp", "res.mlp.json")] {
        assert_eq!(parse_code(&valid_residual_manifest(b, r, json!(1.0), json!(0.1), false)), "UNSUPPORTED_BACKEND");
    }

    // Lexical traversal & aliases -> INVALID_POLICY
    for bad_path in ["model.rmlp", "./model.rmlp", "../escape.rmlp", "/etc/passwd", "policy.json"] {
        assert_eq!(parse_code(&valid_residual_manifest("model.rmlp", bad_path, json!(1.0), json!(0.1), false)), "INVALID_POLICY");
    }

    // Filesystem containment: symlink escape, symlink alias, hardlink alias
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        let outside = tempdir().unwrap();
        fs::write(outside.path().join("outside.rmlp"), &res_rmlp).unwrap();

        let dir_esc = tempdir().unwrap();
        let m_esc = valid_residual_manifest("model.rmlp", "link_out.rmlp", json!(1.0), json!(0.1), false);
        fs::write(dir_esc.path().join("policy.json"), serde_json::to_vec(&m_esc).unwrap()).unwrap();
        fs::write(dir_esc.path().join("model.rmlp"), &base_rmlp).unwrap();
        symlink(outside.path().join("outside.rmlp"), dir_esc.path().join("link_out.rmlp")).unwrap();
        assert!(matches!(PolicySnapshot::load_from_dir(dir_esc.path()).unwrap_err(), PolicyError::InvalidPath(_)));

        for use_hardlink in [false, true] {
            let dir_a = tempdir().unwrap();
            let m_a = valid_residual_manifest("model.rmlp", "alias.rmlp", json!(1.0), json!(0.1), false);
            fs::write(dir_a.path().join("policy.json"), serde_json::to_vec(&m_a).unwrap()).unwrap();
            fs::write(dir_a.path().join("model.rmlp"), &base_rmlp).unwrap();
            if use_hardlink {
                fs::hard_link(dir_a.path().join("model.rmlp"), dir_a.path().join("alias.rmlp")).unwrap();
            } else {
                symlink(dir_a.path().join("model.rmlp"), dir_a.path().join("alias.rmlp")).unwrap();
            }
            assert!(matches!(PolicySnapshot::load_from_dir(dir_a.path()).unwrap_err(), PolicyError::InvalidPath(_)));
        }
    }

    // Dimension mismatch when input_includes_base_action=true (expects 12, model has 6)
    let dir_dim = tempdir().unwrap();
    let m_dim = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), true);
    write_residual_pack(dir_dim.path(), "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &m_dim);
    let err = prepare_policy(dir_dim.path(), &cfg).err().unwrap();
    assert!(matches!(err, PolicyError::DimensionMismatch { expected: 12, actual: 6 }));
    assert!(matches!(ArmError::from(err), ArmError::Rejected { ref code, .. } if code == "INVALID_POLICY"));
}

#[tokio::test]
async fn residual_combined_budget_refused_policy_too_large_before_warmup() {
    let cfg = make_6dof_config();
    // Each model: 1,062,918 params (< MAX_PARAMS individually, ~4.25 MB < MAX_MODEL_BYTES),
    // combined pair: 2,125,836 params > MAX_PARAMS (2,000,000).
    let make_big = |in_dim: usize| {
        encode_rmlp_bytes(&[
            MlpLayerSpec::new(in_dim, 1024, Activation::Relu, vec![0.0; in_dim * 1024], vec![0.0; 1024]),
            MlpLayerSpec::new(1024, 1024, Activation::Relu, vec![0.0; 1024 * 1024], vec![0.0; 1024]),
            MlpLayerSpec::new(1024, 6, Activation::None, vec![0.0; 1024 * 6], vec![0.0; 6]),
        ])
        .unwrap()
    };
    let base_rmlp = make_big(6);
    let res_rmlp = make_big(6);
    const { assert!(2 * 1_062_918 > MAX_PARAMS); }
    assert!(matches!(preflight_rmlp_pair_budget(&base_rmlp, &res_rmlp), Err(PolicyError::ResourceBudget(_))));

    let sandbox_dir = tempdir().unwrap();
    let pack_dir = sandbox_dir.path().join("policies").join("too_big_res");
    fs::create_dir_all(&pack_dir).unwrap();
    let manifest = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    write_residual_pack(&pack_dir, "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &manifest);

    let prep_err = prepare_policy(&pack_dir, &cfg).err().unwrap();
    assert!(matches!(
        ArmError::from(prep_err),
        ArmError::Rejected { status: 413, ref code, .. } if code == "POLICY_TOO_LARGE"
    ));

    let sup = Arc::new(ArmSupervisor::new(cfg));
    let _exec = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let addr = start_ws_server(sup, sandbox, OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();

    let (gen, ep) = ws_acquire_lease(&mut ws, "budget-c").await;

    let rej = ws_send_cmd(&mut ws, 2, "budget-c", gen, ep, "/api/v1/action/policy/start",
        json!({"policy_id": "too_big_res", "mode": "shadow", "fps": 20.0})).await;
    assert_eq!(rej["type"], "command_reject", "{rej}");
    assert_eq!(rej["status"], 413, "{rej}");
    assert_eq!(rej["code"], "POLICY_TOO_LARGE", "{rej}");
}

#[tokio::test]
async fn residual_tamper_precedence_gated_ws_start() {
    let cfg = make_6dof_config();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.0)]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.005; 6])]).unwrap();
    let manifest = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.05), false);

    let sandbox_dir = tempdir().unwrap();
    let pack_dir = sandbox_dir.path().join("policies").join("gated_res");
    fs::create_dir_all(&pack_dir).unwrap();
    let good_digest = write_residual_pack(&pack_dir, "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &manifest);

    let gate = json!({
        "schema_version": "rebot-release-gate/v1",
        "authorization_tier": "supervised_first_run",
        "policy_sha256": good_digest,
        "scene_id": "default", "tool_id": "default", "profile_id": "so-arm101",
        "calibration_digest": EMPTY_CALIBRATION_DIGEST,
        "runner_config": {"fps": 20, "max_speed_scale": 0.3, "unit_mode": "rad", "action_space": "joint_positions"},
        "sim_eval": {"seeds_total": 10, "seeds_passed": 10, "min_success_rate": 0.9, "collisions": 0, "keepout_violations": 0},
        "prerequisites": {"calibration_verified": true, "power_cut_witnessed": true, "shadow_run_passed": true}
    });
    fs::write(pack_dir.join("release_gate.json"), serde_json::to_vec_pretty(&gate).unwrap()).unwrap();

    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(DummyRealDriver::new(6))));
    let _exec = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let addr = start_ws_server(sup, sandbox, OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();

    let (gen, ep) = ws_acquire_lease(&mut ws, "gate-c").await;
    let en = ws_send_cmd(&mut ws, 2, "gate-c", gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(en["type"], "command_ack", "{en}");

    let start_body = json!({"policy_id": "gated_res", "mode": "live", "fps": 20.0, "max_seconds": 0.25, "i_am_at_the_arm": true});

    // 1. Same-size residual weight mutation -> RELEASE_GATE_INVALID
    let mut weight_mut = res_rmlp.clone();
    *weight_mut.last_mut().unwrap() ^= 0x40;
    fs::write(pack_dir.join("res.rmlp"), &weight_mut).unwrap();
    let r3 = ws_send_cmd(&mut ws, 3, "gate-c", gen, ep, "/api/v1/action/policy/start", start_body.clone()).await;
    assert_eq!((&r3["type"], &r3["status"], &r3["code"]), (&json!("command_reject"), &json!(403), &json!("RELEASE_GATE_INVALID")), "{r3}");

    // 2. Same-size residual BROKEN HEADER mutation -> RELEASE_GATE_INVALID BEFORE decode!
    let mut hdr_mut = res_rmlp.clone();
    hdr_mut[..4].copy_from_slice(b"XXXX");
    fs::write(pack_dir.join("res.rmlp"), &hdr_mut).unwrap();
    let r4 = ws_send_cmd(&mut ws, 4, "gate-c", gen, ep, "/api/v1/action/policy/start", start_body.clone()).await;
    assert_eq!((&r4["type"], &r4["status"], &r4["code"]), (&json!("command_reject"), &json!(403), &json!("RELEASE_GATE_INVALID")), "{r4}");

    // 3. Same-size base BROKEN HEADER mutation -> RELEASE_GATE_INVALID BEFORE decode!
    fs::write(pack_dir.join("res.rmlp"), &res_rmlp).unwrap();
    let mut base_hdr_mut = base_rmlp.clone();
    base_hdr_mut[..4].copy_from_slice(b"ZZZZ");
    fs::write(pack_dir.join("model.rmlp"), &base_hdr_mut).unwrap();
    let r5 = ws_send_cmd(&mut ws, 5, "gate-c", gen, ep, "/api/v1/action/policy/start", start_body.clone()).await;
    assert_eq!((&r5["type"], &r5["status"], &r5["code"]), (&json!("command_reject"), &json!(403), &json!("RELEASE_GATE_INVALID")), "{r5}");

    // 4. Restored valid bundle -> accepted with 3-entry digest!
    fs::write(pack_dir.join("model.rmlp"), &base_rmlp).unwrap();
    let r6 = ws_send_cmd(&mut ws, 6, "gate-c", gen, ep, "/api/v1/action/policy/start", start_body).await;
    assert_eq!(r6["type"], "command_ack", "{r6}");
    assert_eq!(r6["artifact_digest"], good_digest);
}

#[test]
fn residual_execution_layouts_clamping_scale_zero_and_warmup() {
    let cfg = make_6dof_config();
    let make_snap = |manifest: &Value| {
        let pj = serde_json::to_vec(manifest).unwrap();
        let contract = StrictPolicyContract::parse(&pj).unwrap();
        let snap = PolicySnapshot {
            dir_path: std::path::PathBuf::from("."),
            policy_json_bytes: pj,
            model_rel_posix: "model.rmlp".into(),
            model_bytes: Vec::new(),
            residual_model: None,
            release_digest: "0".repeat(64),
        };
        (snap, contract)
    };

    // input_includes_base_action = true, independent denorm, signed per-axis clamp, warmup & plan_chunk_step parity.
    let mut m = valid_residual_manifest("model.rmlp", "res.rmlp", json!([0.5, 2.0, 1.0, 0.0, 1.0, 1.0]), json!([0.1, 0.2, 0.15, 0.1, 0.05, 0.3]), true);
    m["normalization"] = json!({
        "state_mean": [0.1, -0.1, 0.0, 0.2, -0.2, 0.0], "state_std": [2.0, 2.0, 1.0, 1.0, 1.0, 1.0],
        "action_mean": [0.05, -0.05, 0.0, 0.1, 0.0, 0.0], "action_std": [0.5, 0.5, 1.0, 1.0, 1.0, 1.0]
    });
    m["residual"]["normalization"] = json!({
        "action_mean": [0.02, 0.0, -0.1, 0.5, 0.0, 0.0], "action_std": [0.5, 1.0, 2.0, 1.0, 1.0, 1.0]
    });
    let (snap, contract) = make_snap(&m);
    let base_raw = vec![0.4, -0.6, 0.2, 0.3, -0.1, 0.0];
    let res_raw = vec![0.1, 0.25, -0.2, 0.5, -0.02, 0.12];
    let (base_b, base_calls, _) = ScriptedBackend::new(6, 6, vec![base_raw.clone()]);
    let (res_b, res_calls, res_inputs) = ScriptedBackend::new(12, 6, vec![res_raw]);
    let mut prep = PreparedPolicy::from_backends(snap, contract, Box::new(base_b), Some(Box::new(res_b)), &cfg).unwrap();
    assert!(prep.residual_enabled());

    assert_eq!(prep.warmup(4, Duration::from_secs(2)).unwrap().n, 3);
    assert_eq!((base_calls.load(Ordering::SeqCst), res_calls.load(Ordering::SeqCst)), (4, 4));

    let measured = [0.3f32, -0.5, 0.1, 0.4, -0.3, 0.2];
    let out_step = prep.step_infer(&measured).unwrap();
    let expected_obs_in = [(0.3 - 0.1) / 2.0, (-0.5 + 0.1) / 2.0, 0.1, 0.2, -0.1, 0.2];
    let last_in = res_inputs.lock().unwrap().last().unwrap().clone();
    assert_eq!(last_in.len(), 12);
    for i in 0..6 {
        assert!((last_in[i] - expected_obs_in[i]).abs() < 1e-6);
        assert!((last_in[6 + i] - base_raw[i]).abs() < 1e-6);
    }
    let expected = [0.285f32, -0.15, 0.05, 0.4, -0.12, 0.12];
    for i in 0..6 {
        assert!((out_step[i] - expected[i]).abs() < 1e-6, "axis {i}: got {}, exp {}", out_step[i], expected[i]);
    }

    let now = Instant::now();
    prep.plan_chunk_step(&measured, None, 1, armd::policy_runtime::ChunkSource::from_joint(now, None), None).unwrap();
    let dec = prep.commit_gate(now, now, 50_000_000, None, &CommitGateParams {
        max_fresh_joint_age_ms: 200, max_cached_joint_age_ms: 200,
        max_fresh_vision_age_ms: None, max_cached_vision_age_ms: None,
        horizon_ms: 0, vision_generation: None, vision_target: None,
        live_ticket_ctx: None, embedding_clock_override_ms: None,
    }).unwrap();
    match dec {
        CommitGateDecision::Submit { target, .. } => {
            for i in 0..6 { assert!((target[i] - expected[i]).abs() < 1e-6); }
        }
        other => panic!("expected Submit, got {other:?}"),
    }

    // scale = 0 STILL executes and validates residual (call count + NaN check)
    let m0 = valid_residual_manifest("model.rmlp", "res.rmlp", json!(0.0), json!(0.1), false);
    let (snap0, contract0) = make_snap(&m0);
    let (b0, _, _) = ScriptedBackend::new(6, 6, vec![vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6]]);
    let (r0, r0_calls, r0_in) = ScriptedBackend::new(6, 6, vec![
        vec![5.0, -5.0, 2.0, -2.0, 1.0, -1.0],
        vec![0.0, f32::NAN, 0.0, 0.0, 0.0, 0.0],
    ]);
    let mut prep0 = PreparedPolicy::from_backends(snap0, contract0, Box::new(b0), Some(Box::new(r0)), &cfg).unwrap();
    assert_eq!(prep0.step_infer(&measured).unwrap(), vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
    assert_eq!(r0_calls.load(Ordering::SeqCst), 1);
    assert_eq!(r0_in.lock().unwrap()[0], measured.to_vec());
    assert!(matches!(prep0.step_infer(&measured), Err(PolicyError::NonFinite(_))));
    assert_eq!(r0_calls.load(Ordering::SeqCst), 2);
}

#[tokio::test]
async fn residual_non_finite_and_overflow_before_clamp_leave_servo_target_untouched() {
    let cfg = make_6dof_config();
    let make_prep = |mut manifest: Value, base_outs: Vec<Vec<f32>>, res_outs: Vec<Vec<f32>>| {
        manifest["residual"]["input_includes_base_action"] = json!(false);
        let pj = serde_json::to_vec(&manifest).unwrap();
        let contract = StrictPolicyContract::parse(&pj).unwrap();
        let snap = PolicySnapshot {
            dir_path: std::path::PathBuf::from("."),
            policy_json_bytes: pj,
            model_rel_posix: "model.rmlp".into(),
            model_bytes: Vec::new(),
            residual_model: None,
            release_digest: "0".repeat(64),
        };
        let (b, _, _) = ScriptedBackend::new(6, 6, base_outs);
        let (r, _, _) = ScriptedBackend::new(6, 6, res_outs);
        PreparedPolicy::from_backends(snap, contract, Box::new(b), Some(Box::new(r)), &cfg).unwrap()
    };
    let zeros = [0.0f32; 6];

    // Base raw NaN, residual raw Inf, base denorm overflow, residual denorm overflow, scaled overflow BEFORE clamp, sum overflow
    assert!(matches!(make_prep(valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false), vec![vec![f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]], vec![vec![0.0; 6]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));
    assert!(matches!(make_prep(valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false), vec![vec![0.0; 6]], vec![vec![0.0, f32::INFINITY, 0.0, 0.0, 0.0, 0.0]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));

    let mut m_bden = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    m_bden["normalization"] = json!({"action_mean": vec![0.0; 6], "action_std": vec![1e20f64; 6]});
    assert!(matches!(make_prep(m_bden, vec![vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0]], vec![vec![0.0; 6]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));

    let mut m_rden = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    m_rden["residual"]["normalization"] = json!({"action_mean": vec![0.0; 6], "action_std": vec![1e20f64; 6]});
    assert!(matches!(make_prep(m_rden, vec![vec![0.0; 6]], vec![vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));

    let m_ovf = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1e20), json!(0.1), false);
    assert!(matches!(make_prep(m_ovf, vec![vec![0.0; 6]], vec![vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));

    let m_sum = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(1e38), false);
    assert!(matches!(make_prep(m_sum, vec![vec![f32::MAX, 0.0, 0.0, 0.0, 0.0, 0.0]], vec![vec![1e38, 0.0, 0.0, 0.0, 0.0, 0.0]]).step_infer(&zeros), Err(PolicyError::NonFinite(_))));

    // Unit staging boundary: failed plan_chunk_step must NOT leave a staged target for commit_gate.
    {
        let mut p_stage = make_prep(
            valid_residual_manifest("model.rmlp", "res.rmlp", json!(1e20), json!(0.05), false),
            vec![vec![0.02; 6], vec![0.04; 6]],
            vec![vec![0.0; 6], vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0]],
        );
        let t0 = Instant::now();
        let src = armd::policy_runtime::ChunkSource::from_joint(t0, None);
        p_stage.plan_chunk_step(&zeros, None, 1, src, None).unwrap();
        assert!(matches!(
            p_stage.plan_chunk_step(&zeros, None, 2, src, None),
            Err(PolicyError::NonFinite(_))
        ));
        let dec = p_stage.commit_gate(t0, t0, 50_000_000, None, &CommitGateParams {
            max_fresh_joint_age_ms: 200, max_cached_joint_age_ms: 200,
            max_fresh_vision_age_ms: None, max_cached_vision_age_ms: None,
            horizon_ms: 0, vision_generation: None, vision_target: None,
            live_ticket_ctx: None, embedding_clock_override_ms: None,
        }).unwrap();
        assert!(matches!(dec, CommitGateDecision::Skip { .. }), "failed NON_FINITE step must not be staged: {dec:?}");
    }

    // Legacy live runner: step 1 valid, step 2 overflow-before-clamp -> NON_FINITE, step 2 never touches servo_target
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    let lease_gen = sup.acquire_lease("nf-legacy").await.unwrap();
    let aid = {
        let mut inner = sup.inner().write().await;
        let stamp = inner.current_admission_stamp();
        let epoch_id = inner.safety.epoch_id();
        let adm = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::begin_policy_run(adm, PolicyRunStart {
            epoch_id, connection_id: "nf-legacy".into(),
            lease_generation: lease_gen, policy_id: "nf_res".into(),
            artifact_digest: "0".repeat(64), backend: "mlp".into(), mode: PolicyMode::Live,
            sim_only: true, max_first_step_rad: Some(0.25), max_step_rad: Some(0.1),
            tag: None, i_am_at_the_arm: true, verified_release_gate: None,
        }).unwrap()
    };
    let prep_live = make_prep(
        valid_residual_manifest("model.rmlp", "res.rmlp", json!(1e20), json!(0.05), false),
        vec![vec![0.02; 6], vec![0.04; 6]],
        vec![vec![0.0; 6], vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0]],
    );
    tokio::time::timeout(Duration::from_secs(3), spawn_policy_runner(sup.clone(), aid, prep_live, 50.0, None, None, None)).await.unwrap().unwrap();
    {
        let inner = sup.inner().read().await;
        assert!(!inner.policy_run_active());
        let (writes, last_written, pre_teardown) = inner.test_servo_target_submission_audit();
        assert_eq!(writes, 1, "failing step 2 must never invoke set_servo_target");
        assert_eq!(last_written, vec![0.02; 6]);
        assert_eq!(pre_teardown, Some(vec![0.02; 6]), "servo_target before failure cleanup must still hold step 1");
        let obs = inner.policy_observation().unwrap();
        assert!(!obs.active && obs.residual_enabled && obs.steps == 1);
        assert_eq!(obs.stop_reason.as_deref(), Some("NON_FINITE"));
        assert_eq!(obs.last_shadow_target, Some(vec![0.02; 6]));
    }

    // Executor live runner: step 1 valid [0.02; 6], step 2 NaN -> exactly 1 submission, pre-teardown holds 0.02;
    // plus step 1 NaN -> 0 submissions, pre-teardown None.
    for (base_outs, res_outs, exp_writes, exp_pre_j0) in [
        (vec![vec![0.02; 6], vec![0.04; 6]], vec![vec![0.0; 6], vec![f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]], 1u64, Some(0.02f32)),
        (vec![vec![0.02; 6]], vec![vec![f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]], 0u64, None),
    ] {
        let sup_e = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup_e.enable_torque(sup_e.capture_admission_stamp()).await.unwrap();
        let lease_e = sup_e.acquire_lease("nf-exec").await.unwrap();
        let exec_h = sup_e.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
        let ep_e = sup_e.estop_epoch().max(1);
        let auth_e = Authority { lease_generation: lease_e, epoch: ep_e, stop_generation: sup_e.current_stop_gen(), config_revision: 0, parent_generation: 0 };
        let conn_e = ConnectionHandle::try_new(1, "nf-exec").unwrap();
        let _ = exec_h.open_connection_async(1).await.unwrap();
        let boot_e = exec_h.boot();
        let token_guard = sup_e.policy_cancel_slots().claim_slot().unwrap();
        let res_cmd = PolicyCommand::ReserveLoad(ReservePolicyLoadSpec {
            load_token: token_guard.token(), cancel_slot: token_guard.slot(), admission_request_id: 1,
            prepared_boot: boot_e, connection: conn_e, mode: PolicyMode::Live, sim_only: true,
            i_am_at_the_arm: true, operator: armd::auth::OperatorGrant::unenforced(),
            reservation_expires_at: Instant::now() + Duration::from_secs(5),
        });
        assert!(matches!(exec_h.submit_policy_command_async(ClientId(1), 1, auth_e, Instant::now() + Duration::from_secs(2), res_cmd, |_| {}).await.unwrap(), Reply::Ack { .. }));
        let prep_exec = make_prep(
            valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.05), false),
            base_outs,
            res_outs,
        );
        let begin_cmd = PolicyCommand::BeginPolicy(BeginPolicySpec {
            load_token: token_guard.token(), cancel_slot: token_guard.slot(), admission_request_id: 2,
            prepared_boot: boot_e, connection: conn_e, operator: armd::auth::OperatorGrant::unenforced(),
            calibration_revision: 0, policy_id: armd::model::HolderLabel::new("nf_exec"),
            artifact_digest: armd::model::HolderLabel::new(prep_exec.artifact_digest()),
            backend: armd::model::HolderLabel::new("mlp"), mode: PolicyMode::Live, sim_only: true,
            i_am_at_the_arm: true, max_first_step_rad: 0.25, max_step_rad: Some(0.1), max_input_age_ms: 200,
            max_vision_age_ms: None, vision_stale_hold: false, period_us: 20_000, deadline: None,
            has_verified_release_gate: false, gate_policy_sha256: armd::model::HolderLabel::new(""),
            gate_calibration_digest: armd::model::HolderLabel::new(""), gate_max_speed_scale: 1.0,
            gate_is_production_release: false, production_qualified_verified: false, residual_enabled: true,
        });
        let aid_e = match exec_h.submit_policy_command_async(ClientId(1), 2, auth_e, Instant::now() + Duration::from_secs(2), begin_cmd, |_| {}).await.unwrap() {
            Reply::Ack { action: Some(a), .. } => a.0,
            other => panic!("expected Ack, got {other:?}"),
        };
        let h_e = spawn_executor_policy_runner(ExecutorPolicyRunParams {
            supervisor: sup_e.clone(), handle: exec_h, client: ClientId(1), action_id: aid_e,
            lease_generation: lease_e, epoch_id: ep_e, mode: PolicyMode::Live, prepared: prep_exec,
            fps: 50.0, deadline: None, vision_source: None, sandbox: None, verified_release_gate: None,
            policy_live_allowed: true, has_driver: false, token_guard, pending_qual_guard: None,
            policy_run_use_guard: None,
        });
        tokio::time::timeout(Duration::from_secs(3), h_e).await.unwrap().unwrap();
        let dl = Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(snap) = sup_e.hub().latest() {
                if let Some(ref p) = snap.obs.policy {
                    if !p.active && p.action_id == aid_e {
                        assert!(p.residual_enabled && p.steps == exp_writes);
                        assert_eq!(p.stop_reason.as_deref(), Some("NON_FINITE"));
                        assert_eq!(sup_e.policy_cancel_slots().test_servo_target_writes(), exp_writes);
                        assert_eq!(sup_e.policy_cancel_slots().test_pre_teardown_servo_target_j0(), exp_pre_j0);
                        break;
                    }
                }
            }
            assert!(Instant::now() < dl, "timed out waiting for executor NON_FINITE terminal");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
}

#[tokio::test]
async fn residual_telemetry_active_terminal_and_omitted_when_false() {
    let cfg = make_6dof_config();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.01)]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.005; 6])]).unwrap();

    let sandbox_dir = tempdir().unwrap();
    let res_dir = sandbox_dir.path().join("policies").join("tel_res");
    fs::create_dir_all(&res_dir).unwrap();
    write_residual_pack(&res_dir, "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp,
        &valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.05), false));

    let base_dir = sandbox_dir.path().join("policies").join("tel_base");
    fs::create_dir_all(&base_dir).unwrap();
    fs::write(base_dir.join("policy.json"), serde_json::to_vec(&json!({
        "format": "rebot-onnx-policy/v1", "name": "tel_base", "unit_mode": "rad",
        "action_dim": 6, "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"], "model_file": "model.rmlp"
    })).unwrap()).unwrap();
    fs::write(base_dir.join("model.rmlp"), &base_rmlp).unwrap();

    let sup = Arc::new(ArmSupervisor::new(cfg));
    let _exec = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let addr = start_ws_server(sup.clone(), sandbox, OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();

    let (gen, ep) = ws_acquire_lease(&mut ws, "tel-c").await;

    // Residual run -> active obs, terminal obs, and policy_stats all carry residual_enabled: true
    let client = reqwest::Client::new();
    let start_res = ws_send_cmd(&mut ws, 2, "tel-c", gen, ep, "/api/v1/action/policy/start",
        json!({"policy_id": "tel_res", "mode": "shadow", "fps": 25.0, "max_seconds": 0.6})).await;
    assert_eq!(start_res["type"], "command_ack", "{start_res}");
    let res_aid = start_res["action_id"].as_u64().unwrap();
    let mut saw_active = false;
    for _ in 0..40 {
        let obs: Value = client.get(format!("http://{addr}/api/v1/observation")).send().await.unwrap().json().await.unwrap();
        if obs["policy"]["action_id"] == res_aid && obs["policy"]["active"] == true && obs["policy"]["steps"].as_u64().unwrap_or(0) >= 1 {
            assert_eq!(obs["policy"]["residual_enabled"], true, "active obs: {obs}");
            assert_eq!(obs["action"]["policy_stats"]["residual_enabled"], true, "active stats: {obs}");
            saw_active = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert!(saw_active, "expected active residual observation with steps >= 1");
    let term_res = ws_next_matching(&mut ws, |v| v["action"]["id"] == res_aid && v["action"]["state"] != "running").await;
    let ps = &term_res["action"]["policy_stats"];
    assert_eq!(ps["residual_enabled"], true, "terminal policy_stats: {ps}");
    assert!(ps["steps"].as_u64().unwrap_or(0) >= 1 && ps["infer_us"]["p50"].is_u64(), "{ps}");
    let obs_after: Value = client.get(format!("http://{addr}/api/v1/observation")).send().await.unwrap().json().await.unwrap();
    assert_eq!(obs_after["policy"]["active"], false, "{obs_after}");
    assert_eq!(obs_after["policy"]["action_id"], res_aid, "{obs_after}");
    assert_eq!(obs_after["policy"]["residual_enabled"], true, "{obs_after}");

    // Base-only run -> residual_enabled omitted in active obs, terminal obs, and policy_stats
    let start_base = ws_send_cmd(&mut ws, 3, "tel-c", gen, ep, "/api/v1/action/policy/start",
        json!({"policy_id": "tel_base", "mode": "shadow", "fps": 25.0, "max_seconds": 0.6})).await;
    assert_eq!(start_base["type"], "command_ack", "{start_base}");
    let base_aid = start_base["action_id"].as_u64().unwrap();
    let mut saw_b_active = false;
    for _ in 0..40 {
        let obs: Value = client.get(format!("http://{addr}/api/v1/observation")).send().await.unwrap().json().await.unwrap();
        if obs["policy"]["action_id"] == base_aid && obs["policy"]["active"] == true && obs["policy"]["steps"].as_u64().unwrap_or(0) >= 1 {
            assert!(obs["policy"].get("residual_enabled").is_none(), "base active obs: {obs}");
            assert!(obs["action"]["policy_stats"].get("residual_enabled").is_none(), "base active stats: {obs}");
            saw_b_active = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    assert!(saw_b_active, "expected active base observation");
    let term_base = ws_next_matching(&mut ws, |v| v["action"]["id"] == base_aid && v["action"]["state"] != "running").await;
    assert!(term_base["action"]["policy_stats"].get("residual_enabled").is_none(), "{term_base}");
    let obs_base_after: Value = client.get(format!("http://{addr}/api/v1/observation")).send().await.unwrap().json().await.unwrap();
    assert!(obs_base_after["policy"].get("residual_enabled").is_none(), "{obs_base_after}");
}

#[tokio::test]
async fn residual_vision_lease_loss_before_first_frame_carries_residual_enabled_in_policy_stats() {
    let cfg = make_6dof_config();
    // 6 proprio + 6 detector vision features = 12 input dims
    let base_rmlp = encode_rmlp_bytes(&[const_layer(12, 6, vec![0.01; 6])]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(12, 6, vec![0.005; 6])]).unwrap();
    let mut manifest = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.05), false);
    manifest["vision"] = json!({
        "source": "detector",
        "layout": "top1_box_norm_v1",
        "max_staleness_ms": 500,
        "on_stale": "hold",
        "on_target_lost": "hold"
    });

    let sandbox_dir = tempdir().unwrap();
    let pack_dir = sandbox_dir.path().join("policies").join("vis_res_early");
    fs::create_dir_all(&pack_dir).unwrap();
    write_residual_pack(&pack_dir, "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &manifest);

    let sup = Arc::new(ArmSupervisor::new(cfg));
    let _exec = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let addr = start_ws_server(sup, sandbox, OperatorAuth::disabled()).await;
    let (mut ws1, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let (mut ws2, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let (gen1, ep1) = ws_acquire_lease(&mut ws1, "m1-owner").await;

    let start = ws_send_cmd(&mut ws1, 2, "m1-owner", gen1, ep1, "/api/v1/action/policy/start",
        json!({"policy_id": "vis_res_early", "mode": "shadow", "fps": 25.0, "max_seconds": 5.0})).await;
    assert_eq!(start["type"], "command_ack", "{start}");
    let aid = start["action_id"].as_u64().unwrap();

    // Wait briefly so runner is spinning in vision Hold (0 frames -> 0 steps), then preempt lease.
    tokio::time::sleep(Duration::from_millis(60)).await;
    let _ = ws_acquire_lease(&mut ws2, "m1-thief").await;

    let term = ws_next_matching(&mut ws1, |v| v["action"]["id"] == aid && v["action"]["state"] != "running").await;
    let ps = &term["action"]["policy_stats"];
    assert_eq!(ps["residual_enabled"], true, "terminal policy_stats before step 1 must carry residual_enabled=true: {term}");
    assert_eq!(ps["steps"], 0, "expected 0 steps before first vision frame: {ps}");
    assert_eq!(ps["period_us"], 40_000, "{ps}");
    assert_eq!(term["policy"]["residual_enabled"], true, "{term}");

    let client = reqwest::Client::new();
    let obs: Value = client.get(format!("http://{addr}/api/v1/observation")).send().await.unwrap().json().await.unwrap();
    assert_eq!(obs["policy"]["active"], false, "{obs}");
    assert_eq!(obs["policy"]["residual_enabled"], true, "{obs}");
    let stats_slot = if obs["action"]["id"] == aid { &obs["action"]["policy_stats"] } else { &obs["previous_action"]["policy_stats"] };
    assert_eq!(stats_slot["residual_enabled"], true, "observation policy_stats must carry residual_enabled=true: {obs}");
}

#[tokio::test]
async fn residual_warmup_non_finite_surfaces_as_non_finite_at_ws_start() {
    let cfg = make_6dof_config();
    // Valid finite RMLP weights, but scale * residual overflows f32 during warmup before motion.
    let base_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.02; 6])]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![1e20, 0.0, 0.0, 0.0, 0.0, 0.0])]).unwrap();
    let manifest = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1e20), json!(0.05), false);

    let sandbox_dir = tempdir().unwrap();
    let pack_dir = sandbox_dir.path().join("policies").join("warmup_nf_res");
    fs::create_dir_all(&pack_dir).unwrap();
    write_residual_pack(&pack_dir, "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &manifest);

    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    let _exec = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.expect("start executor");
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let addr = start_ws_server(sup, sandbox, OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let (gen, ep) = ws_acquire_lease(&mut ws, "m2-c").await;

    let rej = ws_send_cmd(&mut ws, 2, "m2-c", gen, ep, "/api/v1/action/policy/start",
        json!({"policy_id": "warmup_nf_res", "mode": "live", "fps": 20.0})).await;
    assert_eq!(rej["type"], "command_reject", "{rej}");
    assert_eq!(rej["status"], 422, "{rej}");
    assert_eq!(rej["code"], "NON_FINITE", "warmup NonFinite must surface as NON_FINITE, got: {rej}");

    let obs: Value = reqwest::Client::new()
        .get(format!("http://{addr}/api/v1/observation"))
        .send().await.unwrap().json().await.unwrap();
    assert!(obs["policy"].is_null(), "refused warmup must not start a policy run: {obs}");
    assert!(obs["positions"].as_array().unwrap().iter().all(|v| v.as_f64().unwrap().abs() < 1e-6));
}

#[test]
fn load_backend_and_from_backend_refuse_residual_snapshots() {
    let cfg = make_6dof_config();
    let dir = tempdir().unwrap();
    let base_rmlp = encode_rmlp_bytes(&[identity_layer(6, 1.0, 0.0)]).unwrap();
    let res_rmlp = encode_rmlp_bytes(&[const_layer(6, 6, vec![0.01; 6])]).unwrap();
    let manifest = valid_residual_manifest("model.rmlp", "res.rmlp", json!(1.0), json!(0.1), false);
    write_residual_pack(dir.path(), "model.rmlp", &base_rmlp, "res.rmlp", &res_rmlp, &manifest);

    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();

    // 1. Public base `load_backend` must refuse residual contract/snapshot with INVALID_POLICY + "use prepare_policy".
    let err = load_backend(&snap, &contract).err().expect("load_backend must refuse residual");
    assert!(
        err.to_string().contains("use prepare_policy"),
        "expected guidance to use prepare_policy, got: {err}"
    );
    assert!(matches!(
        ArmError::from(err),
        ArmError::Rejected { status: 422, ref code, .. } if code == "INVALID_POLICY"
    ));

    // 2. Snapshot carrying residual_model with a non-residual contract is also refused by load_backend.
    let mut base_only_m = manifest;
    base_only_m.as_object_mut().unwrap().remove("residual");
    let base_contract = StrictPolicyContract::parse(&serde_json::to_vec(&base_only_m).unwrap()).unwrap();
    let err_snap = load_backend(&snap, &base_contract).err().expect("load_backend must refuse residual_model");
    assert!(err_snap.to_string().contains("use prepare_policy"), "{err_snap}");
    assert!(matches!(
        ArmError::from(err_snap),
        ArmError::Rejected { status: 422, ref code, .. } if code == "INVALID_POLICY"
    ));

    // 3. `PreparedPolicy::from_backend` also refuses residual bundles with guidance to use prepare_policy.
    let base_b = Box::new(MlpBackend::from_rmlp_bytes(&base_rmlp).unwrap());
    let err_fb = PreparedPolicy::from_backend(snap, contract, base_b, &cfg)
        .err()
        .expect("from_backend must refuse residual");
    assert!(err_fb.to_string().contains("use prepare_policy"), "{err_fb}");
    assert!(matches!(
        ArmError::from(err_fb),
        ArmError::Rejected { status: 422, ref code, .. } if code == "INVALID_POLICY"
    ));
}

/// Deterministic generator for `tests/fixtures/policy_residual_golden.json` (mirrored by RDP-2C).
///
/// Regenerate with:
///   REBOT_REGEN_RESIDUAL_GOLDEN=1 cargo test --features testing --test policy residual_golden_fixture_matches
fn build_residual_golden_fixture() -> Value {
    let std_cfg = make_6dof_config();
    let mut so101_cfg = make_6dof_config();
    so101_cfg.limits = vec![
        JointLimit::new("j1", -2.0, 2.0, 2.0, 10.0),
        JointLimit::new("j2", -1.5, 1.5, 2.0, 10.0),
        JointLimit::new("j3", -1.8, 1.8, 2.0, 10.0),
        JointLimit::new("j4", -1.6, 1.6, 2.0, 10.0),
        JointLimit::new("j5", -2.5, 2.5, 2.0, 10.0),
        JointLimit::new("j6", 0.0, 1.5, 2.0, 10.0),
    ];
    so101_cfg.gripper_joint = Some(5);
    so101_cfg.gripper_policy = Some(GripperPolicy {
        closed_rad: 0.0,
        open_rad: 1.5,
        ..GripperPolicy::rebot_dm()
    });

    let dense_base_6 = vec![
        MlpLayerSpec::new(6, 4, Activation::Relu, vec![
            0.5, -0.25, 0.125, 0.0, 0.25, -0.5,
            -0.25, 0.5, 0.25, -0.125, 0.0, 0.25,
            0.125, 0.25, -0.5, 0.5, -0.25, 0.125,
            0.25, 0.125, 0.25, -0.25, 0.5, -0.125,
        ], vec![0.1, -0.05, 0.2, 0.05]),
        MlpLayerSpec::new(4, 6, Activation::Tanh, vec![
            0.4, -0.2, 0.3, 0.1, -0.3, 0.5, -0.1, 0.2,
            0.2, 0.3, 0.4, -0.2, -0.1, -0.4, 0.2, 0.3,
            0.3, 0.1, -0.3, 0.4, -0.2, 0.2, 0.5, -0.1,
        ], vec![0.02, -0.03, 0.01, -0.02, 0.04, -0.01]),
    ];
    let dense_res_6 = vec![MlpLayerSpec::new(6, 6, Activation::Tanh, vec![
        0.3, -0.1, 0.0, 0.2, 0.0, -0.1, -0.2, 0.4, 0.1, 0.0, -0.1, 0.2,
        0.1, 0.0, -0.5, 0.2, 0.1, 0.0, 0.0, -0.3, 0.2, 0.4, -0.2, 0.1,
        0.2, 0.1, 0.0, -0.2, 0.3, -0.2, -0.1, 0.2, -0.2, 0.1, 0.0, 0.4,
    ], vec![0.05, -0.25, 0.3, -0.1, 0.15, -0.05])];
    let dense_res_12 = vec![MlpLayerSpec::new(
        12, 6, Activation::Tanh,
        (0..72).map(|i| (((i * 7 + 3) % 11) as f32 - 5.0) * 0.05).collect(),
        vec![0.04, -0.06, 0.08, -0.04, 0.02, -0.03],
    )];
    let dense_base_12 = vec![MlpLayerSpec::new(
        12, 6, Activation::Tanh,
        (0..72).map(|i| (((i * 5 + 1) % 9) as f32 - 4.0) * 0.04).collect(),
        vec![0.1, -0.05, 0.08, -0.02, 0.06, 0.2],
    )];
    let dense_res_18 = vec![MlpLayerSpec::new(
        18, 6, Activation::Tanh,
        (0..108).map(|i| (((i * 11 + 2) % 13) as f32 - 6.0) * 0.03).collect(),
        vec![0.15, -0.2, 0.25, -0.3, 0.1, 0.35],
    )];

    let mut m_normal = valid_residual_manifest("base.rmlp", "residual.rmlp", json!([0.5; 6][..]), json!([0.5; 6][..]), false);
    m_normal["normalization"] = json!({
        "state_mean": [0.1, -0.1, 0.05, -0.05, 0.0, 0.0], "state_std": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        "action_mean": [0.05, -0.05, 0.0, 0.02, -0.02, 0.0], "action_std": [0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
    });
    m_normal["residual"]["normalization"] = json!({
        "action_mean": [0.01, -0.01, 0.02, -0.02, 0.0, 0.01], "action_std": [0.25, 0.25, 0.25, 0.25, 0.25, 0.25]
    });
    let m_clamped = valid_residual_manifest("base.rmlp", "residual.rmlp", json!(2.0), json!([0.05, 0.06, 0.04, 0.07, 0.05, 0.03]), false);
    let m_scale_zero = valid_residual_manifest("base.rmlp", "residual.rmlp", json!(0.0), json!(0.1), false);
    let mut m_with_base_perm = valid_residual_manifest("base.rmlp", "residual.rmlp", json!(0.75), json!([0.1, 0.08, 0.12, 0.09, 0.1, 0.15]), true);
    m_with_base_perm["joint_names"] = json!(["j6", "j5", "j4", "j3", "j2", "j1"]);
    let m_so101_vision = json!({
        "format": "rebot-onnx-policy/v1", "name": "so101_norm_vision_residual", "robot": "so-arm101",
        "unit_mode": "so101_norm", "action_dim": 6, "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"], "model_file": "models/base.rmlp",
        "normalization": {
            "state_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 50.0], "state_std": [100.0, 100.0, 100.0, 100.0, 100.0, 50.0],
            "action_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 50.0], "action_std": [50.0, 50.0, 50.0, 50.0, 50.0, 25.0]
        },
        "vision": {"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200},
        "residual": {
            "model_file": "models/residual.rmlp", "scale": [1.0, 1.5, 1.0, 2.0, 0.5, 1.0],
            "max_residual": [10.0, 8.0, 12.0, 6.0, 10.0, 5.0], "input_includes_base_action": true,
            "normalization": {"action_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "action_std": [15.0, 15.0, 15.0, 15.0, 15.0, 10.0]}
        }
    });

    let specs: Vec<(&str, Value, Vec<MlpLayerSpec>, Vec<MlpLayerSpec>, ArmConfig, Vec<f32>, Option<Vec<f32>>)> = vec![
        ("normal_obs_only_rad", m_normal, dense_base_6.clone(), dense_res_6.clone(), std_cfg.clone(), vec![0.25, -0.4, 0.15, -0.2, 0.35, -0.1], None),
        ("clamped_signed_per_axis_rad", m_clamped, dense_base_6.clone(), dense_res_6.clone(), std_cfg.clone(), vec![0.4, -0.5, 0.3, -0.4, 0.2, -0.3], None),
        ("scale_zero_rad", m_scale_zero, dense_base_6.clone(), dense_res_6, std_cfg.clone(), vec![0.25, -0.4, 0.15, -0.2, 0.35, -0.1], None),
        ("with_base_action_and_permutation_rad", m_with_base_perm, dense_base_6, dense_res_12, std_cfg, vec![0.1, -0.2, 0.3, -0.4, 0.5, -0.6], None),
        ("so101_norm_with_base_action_and_vision", m_so101_vision, dense_base_12, dense_res_18, so101_cfg, vec![0.2, -0.3, 0.4, -0.1, 0.5, 0.75], Some(vec![0.5, 0.4, 0.2, 0.3, 0.9, 1.0])),
    ];

    let mut cases = Vec::with_capacity(specs.len());
    for (name, manifest, base_layers, res_layers, arm_cfg, measured, vision) in specs {
        let base_bytes = encode_rmlp_bytes(&base_layers).unwrap();
        let res_bytes = encode_rmlp_bytes(&res_layers).unwrap();
        let base_rel = manifest["model_file"].as_str().unwrap();
        let res_rel = manifest["residual"]["model_file"].as_str().unwrap();

        let dir = tempdir().unwrap();
        let digest = write_residual_pack(dir.path(), base_rel, &base_bytes, res_rel, &res_bytes, &manifest);
        let pj_str = fs::read_to_string(dir.path().join("policy.json")).unwrap();
        let out = prepare_policy(dir.path(), &arm_cfg).unwrap().step_infer_with_vision(&measured, vision.as_deref()).unwrap();

        let mut base_only_m = manifest.clone();
        base_only_m.as_object_mut().unwrap().remove("residual");
        let bdir = tempdir().unwrap();
        fs::write(bdir.path().join("policy.json"), serde_json::to_vec(&base_only_m).unwrap()).unwrap();
        write_file_rel(bdir.path(), base_rel, &base_bytes);
        let base_only_out = prepare_policy(bdir.path(), &arm_cfg).unwrap().step_infer_with_vision(&measured, vision.as_deref()).unwrap();

        let limits_json: Vec<Value> = arm_cfg.limits.iter().map(|l| json!({"name": l.name, "min_position": l.min_position, "max_position": l.max_position})).collect();
        let gripper_bounds = arm_cfg.gripper_policy.as_ref().map(|g| json!([g.closed_rad, g.open_rad]));
        cases.push(json!({
            "name": name, "manifest": manifest, "policy_json_text": pj_str,
            "base_rmlp_hex": hex_encode(&base_bytes), "residual_rmlp_hex": hex_encode(&res_bytes),
            "expected_release_digest": digest, "arm_limits": limits_json,
            "gripper_index": arm_cfg.gripper_index(), "gripper_bounds": gripper_bounds,
            "measured_arm_rad": measured, "vision_features": vision,
            "expected_base_only_arm_rad": base_only_out, "expected_arm_target_rad": out
        }));
    }

    json!({
        "schema_version": "rebot-residual-golden/v1",
        "generator": "tests/policy/residual.rs::build_residual_golden_fixture (REBOT_REGEN_RESIDUAL_GOLDEN=1 cargo test --features testing --test policy residual_golden_fixture_matches)",
        "tolerance": 1e-5,
        "cases": cases
    })
}

fn assert_golden_eq(on_disk: &Value, generated: &Value, tol: f64, path: &str) {
    match (on_disk, generated) {
        (Value::Number(a), Value::Number(b)) if a.is_f64() || b.is_f64() => {
            let (a, b) = (a.as_f64().unwrap(), b.as_f64().unwrap());
            assert!((a - b).abs() <= tol, "policy_residual_golden.json drifted from generator at {path}: {a} vs {b}");
        }
        (Value::Array(a), Value::Array(b)) => {
            assert_eq!(a.len(), b.len(), "policy_residual_golden.json drifted from generator at {path}: length");
            for (i, (x, y)) in a.iter().zip(b).enumerate() {
                assert_golden_eq(x, y, tol, &format!("{path}[{i}]"));
            }
        }
        (Value::Object(a), Value::Object(b)) => {
            assert!(a.keys().eq(b.keys()), "policy_residual_golden.json drifted from generator at {path}: keys");
            for (k, x) in a {
                assert_golden_eq(x, &b[k], tol, &format!("{path}.{k}"));
            }
        }
        _ => assert_eq!(on_disk, generated, "policy_residual_golden.json drifted from generator at {path}"),
    }
}

#[test]
fn residual_golden_fixture_matches() {
    let fixture_path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/policy_residual_golden.json");
    let generated_text = format!("{}\n", serde_json::to_string_pretty(&build_residual_golden_fixture()).unwrap());
    if std::env::var_os("REBOT_REGEN_RESIDUAL_GOLDEN").is_some() {
        fs::write(&fixture_path, &generated_text).unwrap();
    }
    let on_disk = fs::read_to_string(&fixture_path).expect("missing policy_residual_golden.json");
    let parsed: Value = serde_json::from_str(&on_disk).unwrap();
    // f32 results differ by an ulp across targets (aarch64 fuses mul-add, x86_64 does not), so numbers
    // compare within the fixture's declared tolerance; every other value and the structure must match.
    let generated: Value = serde_json::from_str(&generated_text).unwrap();
    let tol = parsed["tolerance"].as_f64().unwrap();
    assert_golden_eq(&parsed, &generated, tol, "$");

    let cases = parsed["cases"].as_array().unwrap();
    assert_eq!(cases.len(), 5);
    for case in cases {
        let name = case["name"].as_str().unwrap();
        let dir = tempdir().unwrap();
        fs::write(dir.path().join("policy.json"), case["policy_json_text"].as_str().unwrap().as_bytes()).unwrap();
        write_file_rel(dir.path(), case["manifest"]["model_file"].as_str().unwrap(), &hex_decode(case["base_rmlp_hex"].as_str().unwrap()));
        write_file_rel(dir.path(), case["manifest"]["residual"]["model_file"].as_str().unwrap(), &hex_decode(case["residual_rmlp_hex"].as_str().unwrap()));

        let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
        assert_eq!(snap.release_digest, case["expected_release_digest"].as_str().unwrap(), "case {name}");

        let lims = case["arm_limits"].as_array().unwrap();
        let mut cfg = ArmConfig::default();
        cfg.dof = lims.len();
        cfg.joint_names = lims.iter().map(|l| l["name"].as_str().unwrap().to_string()).collect();
        cfg.limits = lims.iter().map(|l| JointLimit::new(l["name"].as_str().unwrap().to_string(), l["min_position"].as_f64().unwrap() as f32, l["max_position"].as_f64().unwrap() as f32, 2.0, 10.0)).collect();
        if let Some(gi) = case["gripper_index"].as_u64() {
            cfg.gripper_joint = Some(gi as usize);
        }
        if let Some(gb) = case["gripper_bounds"].as_array() {
            cfg.gripper_policy = Some(GripperPolicy { closed_rad: gb[0].as_f64().unwrap() as f32, open_rad: gb[1].as_f64().unwrap() as f32, ..GripperPolicy::rebot_dm() });
        }
        let measured: Vec<f32> = case["measured_arm_rad"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();
        let vision: Option<Vec<f32>> = case["vision_features"].as_array().map(|a| a.iter().map(|v| v.as_f64().unwrap() as f32).collect());
        let expected: Vec<f32> = case["expected_arm_target_rad"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();

        let actual = prepare_policy(dir.path(), &cfg).unwrap().step_infer_with_vision(&measured, vision.as_deref()).unwrap();
        assert_eq!(actual.len(), expected.len());
        for i in 0..actual.len() {
            assert!((actual[i] - expected[i]).abs() <= 1e-6, "case {name} axis {i}: got {}, exp {}", actual[i], expected[i]);
        }

        // Independent reference verification (no production digest, MLP, unit, or residual helpers):
        // 1. Hand-computed SHA-256 over `path || NUL || decimal_byte_length || NUL || bytes`.
        let pj_bytes = case["policy_json_text"].as_str().unwrap().as_bytes();
        let base_rel = case["manifest"]["model_file"].as_str().unwrap().trim_start_matches("./");
        let res_rel = case["manifest"]["residual"]["model_file"].as_str().unwrap().trim_start_matches("./");
        let base_bytes = hex_decode(case["base_rmlp_hex"].as_str().unwrap());
        let res_bytes = hex_decode(case["residual_rmlp_hex"].as_str().unwrap());
        let mut digest_stream = Vec::new();
        for (p, b) in [("policy.json", pj_bytes), (base_rel, base_bytes.as_slice()), (res_rel, res_bytes.as_slice())] {
            digest_stream.extend_from_slice(p.as_bytes());
            digest_stream.push(0);
            digest_stream.extend_from_slice(b.len().to_string().as_bytes());
            digest_stream.push(0);
            digest_stream.extend_from_slice(b);
        }
        assert_eq!(
            ref_sha256_hex(&digest_stream),
            case["expected_release_digest"].as_str().unwrap(),
            "independent SHA-256 mismatch for case {name}"
        );

        // 2. Independent plain-f32 forward pass from raw RMLP bytes.
        let (ref_base_arm, ref_res_arm) = ref_eval_residual_case(case, &base_bytes, &res_bytes);
        let expected_base: Vec<f32> = case["expected_base_only_arm_rad"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();
        for i in 0..expected.len() {
            assert!((ref_base_arm[i] - expected_base[i]).abs() <= 1e-6, "independent base ref mismatch on {name}[{i}]: ref={}, exp={}", ref_base_arm[i], expected_base[i]);
            assert!((ref_res_arm[i] - expected[i]).abs() <= 1e-6, "independent residual ref mismatch on {name}[{i}]: ref={}, exp={}", ref_res_arm[i], expected[i]);
        }
    }
}

/// Independent FIPS 180-4 SHA-256 for golden digest verification (no production digest code).
fn ref_sha256_hex(msg: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    ];
    let bit_len = (msg.len() as u64) * 8;
    let mut buf = msg.to_vec();
    buf.push(0x80);
    while (buf.len() % 64) != 56 {
        buf.push(0);
    }
    buf.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in buf.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(chunk[4 * i..4 * i + 4].try_into().unwrap());
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g; g = f; f = e; e = d.wrapping_add(t1); d = c; c = b; b = a; a = t1.wrapping_add(t2);
        }
        for (slot, delta) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
            *slot = slot.wrapping_add(delta);
        }
    }
    let mut out = [0u8; 32];
    for (i, word) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&word.to_be_bytes());
    }
    hex_encode(&out)
}

/// Independent raw `RMLP\x01` f32 forward pass (no `MlpBackend`).
fn ref_eval_rmlp_f32(bytes: &[u8], input: &[f32]) -> Vec<f32> {
    assert_eq!(&bytes[..5], b"RMLP\x01");
    let n_layers = u32::from_le_bytes(bytes[5..9].try_into().unwrap()) as usize;
    let mut pos = 9usize;
    let mut x = input.to_vec();
    for _ in 0..n_layers {
        let in_d = u32::from_le_bytes(bytes[pos..pos + 4].try_into().unwrap()) as usize;
        let out_d = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let act = bytes[pos + 8];
        pos += 9;
        assert_eq!(x.len(), in_d);
        let w_end = pos + in_d * out_d * 4;
        let b_end = w_end + out_d * 4;
        let w: Vec<f32> = bytes[pos..w_end].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        let b: Vec<f32> = bytes[w_end..b_end].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        pos = b_end;
        let mut y = vec![0.0f32; out_d];
        for o in 0..out_d {
            let mut acc = b[o];
            for i in 0..in_d {
                acc += w[o * in_d + i] * x[i];
            }
            y[o] = match act {
                0 => acc,
                1 => acc.max(0.0),
                2 => acc.tanh(),
                other => panic!("unexpected activation tag {other} in golden"),
            };
        }
        x = y;
    }
    assert_eq!(pos, bytes.len());
    x
}

/// Independent reference evaluation of a golden fixture case (no production pipeline helpers).
fn ref_eval_residual_case(case: &Value, base_bytes: &[u8], res_bytes: &[u8]) -> (Vec<f32>, Vec<f32>) {
    let manifest = &case["manifest"];
    let lims = case["arm_limits"].as_array().unwrap();
    let arm_names: Vec<&str> = lims.iter().map(|l| l["name"].as_str().unwrap()).collect();
    let pol_names: Vec<&str> = manifest["joint_names"].as_array().unwrap().iter().map(|v| v.as_str().unwrap()).collect();
    let dim = pol_names.len();
    let arm_to_pol: Vec<usize> = pol_names.iter().map(|pn| arm_names.iter().position(|an| an == pn).unwrap()).collect();
    let measured: Vec<f32> = case["measured_arm_rad"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();
    let unit_mode = manifest["unit_mode"].as_str().unwrap();
    let gripper_bounds = case["gripper_bounds"].as_array().map(|g| (g[0].as_f64().unwrap(), g[1].as_f64().unwrap()));

    let mut obs_in = Vec::with_capacity(dim);
    for (p_idx, &a_idx) in arm_to_pol.iter().enumerate() {
        let q = measured[a_idx];
        let u = if unit_mode == "so101_norm" {
            if let (Some((c, o)), true) = (gripper_bounds, a_idx == dim - 1) {
                (100.0 * ((q as f64).clamp(c.min(o), c.max(o)) - c) / (o - c)).clamp(0.0, 100.0) as f32
            } else {
                let lo = lims[a_idx]["min_position"].as_f64().unwrap();
                let hi = lims[a_idx]["max_position"].as_f64().unwrap();
                (200.0 * ((q as f64).clamp(lo, hi) - lo) / (hi - lo) - 100.0).clamp(-100.0, 100.0) as f32
            }
        } else {
            q
        };
        let norm_u = match (manifest["normalization"]["state_mean"].as_array(), manifest["normalization"]["state_std"].as_array()) {
            (Some(m), Some(s)) => (u - m[p_idx].as_f64().unwrap() as f32) / s[p_idx].as_f64().unwrap() as f32,
            _ => u,
        };
        obs_in.push(norm_u);
    }
    if let Some(vf) = case["vision_features"].as_array() {
        obs_in.extend(vf.iter().map(|v| v.as_f64().unwrap() as f32));
    }

    let base_raw = ref_eval_rmlp_f32(base_bytes, &obs_in);
    let res_obj = &manifest["residual"];
    let mut res_in = obs_in;
    if res_obj["input_includes_base_action"].as_bool().unwrap() {
        res_in.extend_from_slice(&base_raw);
    }
    let res_raw = ref_eval_rmlp_f32(res_bytes, &res_in);

    let denorm = |raw: &[f32], obj: &Value| -> Vec<f32> {
        match (obj["action_mean"].as_array(), obj["action_std"].as_array()) {
            (Some(m), Some(s)) => (0..dim).map(|i| raw[i] * s[i].as_f64().unwrap() as f32 + m[i].as_f64().unwrap() as f32).collect(),
            _ => raw.to_vec(),
        }
    };
    let expand_vec = |v: &Value| -> Vec<f32> {
        if let Some(a) = v.as_array() { a.iter().map(|x| x.as_f64().unwrap() as f32).collect() }
        else { vec![v.as_f64().unwrap() as f32; dim] }
    };
    let base_u = denorm(&base_raw, &manifest["normalization"]);
    let res_u = denorm(&res_raw, &res_obj["normalization"]);
    let scale = expand_vec(&res_obj["scale"]);
    let max_r = expand_vec(&res_obj["max_residual"]);
    let combined_u: Vec<f32> = (0..dim).map(|i| base_u[i] + (scale[i] * res_u[i]).clamp(-max_r[i], max_r[i])).collect();

    let to_arm_rad = |pol_u: &[f32]| -> Vec<f32> {
        let mut arm = vec![0.0f32; dim];
        for (p_idx, &a_idx) in arm_to_pol.iter().enumerate() {
            let v = pol_u[p_idx];
            arm[a_idx] = if unit_mode == "so101_norm" {
                if let (Some((c, o)), true) = (gripper_bounds, a_idx == dim - 1) {
                    (c + ((v as f64).clamp(0.0, 100.0) / 100.0) * (o - c)) as f32
                } else {
                    let lo = lims[a_idx]["min_position"].as_f64().unwrap();
                    let hi = lims[a_idx]["max_position"].as_f64().unwrap();
                    (lo + ((v as f64).clamp(-100.0, 100.0) + 100.0) / 200.0 * (hi - lo)) as f32
                }
            } else {
                v
            };
        }
        arm
    };
    (to_arm_rad(&base_u), to_arm_rad(&combined_u))
}
