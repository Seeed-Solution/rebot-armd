//! Stage 2 end-to-end tests for external end-effector I/O:
//! - REST + WS `/api/v1/tool/io` and lease-free fault-allowed `/api/v1/tool/io/release`
//! - `GET /api/v1/observation` & `GET /api/v1/observation/schema` (`capabilities.tool_io` & `grasp_measure`)
//! - E-Stop `BoundedRetention` (30 s) + explicit vacuum-break override without lease
//! - Frozen J7 angle during `Home` / `Park` when `active_tool.kind == "suction"`

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Request, StatusCode};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio::sync::watch;
use tokio_tungstenite::{connect_async, tungstenite::Message as WsMessage};
use tower::ServiceExt;

use armd::tool_io::{
    ArmSafetyView, BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState,
    EndEffectorLinkState, EndEffectorZone, ToolIoRuntime, ToolIoSafetyConfig,
};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};

struct FakeSuction {
    state_tx: watch::Sender<EndEffectorIoState>,
    keepalive: AtomicBool,
    calls: Mutex<Vec<String>>,
}

impl FakeSuction {
    fn new() -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = EndEffectorLinkState::Ready;
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            keepalive: AtomicBool::new(true),
            calls: Mutex::new(Vec::new()),
        })
    }

    fn calls(&self) -> Vec<String> {
        self.calls.lock().unwrap().clone()
    }
}

impl EndEffectorIo for FakeSuction {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_tx.subscribe()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push(format!("engage:{zone:?}:{hold_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = true;
                s.actuating_mask = match zone {
                    EndEffectorZone::All => 0b11,
                    EndEffectorZone::Zone(1) => 0b01,
                    EndEffectorZone::Zone(2) => 0b10,
                    _ => 0,
                };
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push(format!("release:{zone:?}:{vent_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0b11;
            });
            Ok(())
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls.lock().unwrap().push("emergency_cut".into());
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async { Ok(()) })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async {})
    }
}

fn suction_config() -> ArmConfig {
    let base = ArmConfig::rebot_dm();
    let pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    armd::tool::apply_tool_overlay(&base, &pack).unwrap()
}

async fn json_body(resp: axum::response::Response) -> Value {
    let bytes = axum::body::to_bytes(resp.into_body(), usize::MAX)
        .await
        .unwrap();
    serde_json::from_slice(&bytes).unwrap()
}

#[tokio::test]
async fn rest_observation_schema_and_estop_override_release_flow() {
    let cfg = suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let fake = FakeSuction::new();
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    sup.set_tool_io(rt.clone());

    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. Schema advertises capabilities.tool_io=true and suction calibration/measurement/grasp/place
    //    capabilities once external tool I/O is attached, while jaw gripper remains false.
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation/schema")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let schema = json_body(resp).await;
    assert_eq!(schema["capabilities"]["tool_io"], true);
    assert_eq!(schema["capabilities"]["grasp_measure"], true);
    assert_eq!(schema["capabilities"]["measure_multiview"], true);
    assert_eq!(schema["capabilities"]["calibration_apply"], true);
    assert_eq!(schema["capabilities"]["calibration_verify"], true);
    assert_eq!(schema["capabilities"]["grasp"], true);
    assert_eq!(schema["capabilities"]["grasp_tasks"], true);
    assert_eq!(schema["capabilities"]["place"], true);
    assert_eq!(schema["capabilities"]["gripper"], false);
    assert_eq!(schema["active_tool"]["kind"], "suction");

    // 2. GET /api/v1/tool/io and GET /api/v1/observation expose tool_io state
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/tool/io")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let tio = json_body(resp).await;
    assert_eq!(tio["attached"], true);
    assert_eq!(tio["tool_io"]["link"], "ready");
    assert_eq!(tio["tool_io"]["vacuum"], false);

    // 3. POST /api/v1/tool/io without WS lease returns 409 LEASE_REQUIRED
    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/tool/io")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"action":"engage","zone":"all"}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::CONFLICT);
    let rej = json_body(resp).await;
    assert_eq!(rej["code"], "LEASE_REQUIRED");

    // 4. Engage vacuum under an active motion lease -> bystander POST /api/v1/tool/io/release
    //    MUST be refused with 409 LEASE_REQUIRED so nobody can drop a workpiece mid-air!
    {
        let mut inner = sup.inner().write().await;
        inner.acquire_lease("operator-a").unwrap();
    }
    rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    let hijack_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/tool/io/release")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"zone":"all","vent_ms":800}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(hijack_resp.status(), StatusCode::CONFLICT);
    let hijack = json_body(hijack_resp).await;
    assert_eq!(hijack["code"], "LEASE_REQUIRED");
    assert_eq!(fake.calls(), vec!["engage:All:Some(0)"]);

    // 5. Latch E-Stop via real HTTP route -> verify BoundedRetention holds vacuum (does NOT drop mid-air)
    let estop_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/safety/e_stop")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(estop_resp.status(), StatusCode::OK);
    rt.step_interlock(
        ArmSafetyView {
            e_stop_latched: true,
            lease_active: true,
            is_torqued: true,
            at_rest: true,
            ..Default::default()
        },
        Instant::now(),
    )
    .await;
    let obs_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(obs_resp.status(), StatusCode::OK);
    let obs = json_body(obs_resp).await;
    assert_eq!(obs["tool_io"]["vacuum"], true);
    assert_eq!(obs["tool_io"]["retention_active"], true);
    assert!(obs["tool_io"]["retention_remaining_s"].as_f64().unwrap() > 20.0);

    // 6. Explicit lease-free POST /api/v1/tool/io/release IS allowed DURING E-Stop and breaks vacuum!
    let rel_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/tool/io/release")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"zone":"all","vent_ms":800}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(rel_resp.status(), StatusCode::OK);
    let rel = json_body(rel_resp).await;
    assert_eq!(rel["ok"], true);
    assert_eq!(rel["tool_io"]["vacuum"], false);
    assert_eq!(rel["tool_io"]["retention_active"], false);
    assert_eq!(
        fake.calls(),
        vec!["engage:All:Some(0)", "release:All:Some(800)"]
    );
}

#[tokio::test]
async fn suction_mode_freezes_j7_during_park_and_home() {
    let mut cfg = suction_config();
    cfg.active_tool.commissioning_required = false;
    let sup = Arc::new(ArmSupervisor::new(cfg));

    // Place J7 at a non-zero angle (e.g. -1.25 rad) while J1..J6 are away from home
    let non_zero_j7 = -1.25_f32;
    {
        let mut inner = sup.inner().write().await;
        inner.measured_positions = vec![0.3, -0.2, 0.1, 0.0, 0.0, 0.0, non_zero_j7];
        inner.commanded_positions = inner.measured_positions.clone();
        inner.is_torqued = true;
        let _ = inner.safety.set_torque(true);
    }

    let prepared = {
        let inner = sup.inner().read().await;
        let snap = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&inner);
        armd::rt_core::requests::motion::prepare_motion(
            &snap,
            &armd::rt_core::requests::motion::MotionRequest::home(Some(Duration::from_secs(2).as_secs_f64())),
        )
        .unwrap()
    };
    // J1..J6 head toward home (0.0), while J7 MUST stay frozen at non_zero_j7!
    assert!((prepared.slot.target[0] - 0.0).abs() < 1e-4);
    assert!(
        (prepared.slot.target[6] - non_zero_j7).abs() < 1e-4,
        "suction Home must keep J7 frozen at {non_zero_j7}, got {}",
        prepared.slot.target[6]
    );

    // Park also keeps J7 frozen
    let park_prepared = {
        let inner = sup.inner().read().await;
        let snap = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&inner);
        armd::rt_core::requests::motion::prepare_motion(
            &snap,
            &armd::rt_core::requests::motion::MotionRequest::park(),
        )
        .unwrap()
    };
    assert!(
        (park_prepared.slot.target[6] - non_zero_j7).abs() < 1e-4,
        "suction Park must keep J7 frozen at {non_zero_j7}, got {}",
        park_prepared.slot.target[6]
    );
}

#[tokio::test]
async fn executor_rest_check_uses_live_positions_not_detached_shell() {
    for joint0 in [0.4, 0.0] {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        {
            let mut inner = sup.inner().write().await;
            inner.measured_positions[0] = joint0;
            inner.commanded_positions = inner.measured_positions.clone();
            inner.target_positions = inner.measured_positions.clone();
        }
        let handle = sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while sup.hub().latest().is_none() {
            assert!(Instant::now() < deadline);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let at_rest = ArmSafetyView::sample_from(&sup).at_rest;
        handle.stop_and_join();
        assert_eq!(at_rest, joint0 == 0.0, "rest must reflect live positions, J1={joint0}");
        // Once the writer is stopped, its old sample must cease to prove rest.
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(!sup.try_is_at_rest_position(), "stale feedback cannot authorize automatic venting");
    }
}

#[tokio::test]
async fn default_stock_gripper_observation_omits_tool_io_and_preserves_capabilities() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // Observation omits `tool_io` key completely when no external tool I/O is attached.
    let obs_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(obs_resp.status(), StatusCode::OK);
    let obs_json = json_body(obs_resp).await;
    assert!(
        !obs_json.as_object().unwrap().contains_key("tool_io"),
        "default gripper observation JSON must omit tool_io key"
    );

    // Schema advertises tool_io=false while preserving stock gripper capabilities.
    let schema_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation/schema")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(schema_resp.status(), StatusCode::OK);
    let schema = json_body(schema_resp).await;
    assert_eq!(schema["capabilities"]["tool_io"], false);
    assert_eq!(schema["capabilities"]["gripper"], true);
    assert_eq!(schema["active_tool"]["id"], "default");
    assert_eq!(schema["active_tool"]["is_stock"], true);

    // GET /api/v1/tool/io reports attached=false cleanly.
    let tio_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/v1/tool/io")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(tio_resp.status(), StatusCode::OK);
    let tio = json_body(tio_resp).await;
    assert_eq!(tio["attached"], false);
    assert!(tio["tool_io"].is_null());
}

#[test]
fn v1_tool_config_digest_matches_origin_main_canonical_contract() {
    // Clearing damiao_gripper on non-gripper packs must never alter the v1 canonical digest
    // contract shared with rebot-companion.
    let pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    let summary = armd::tool::resolve_tool_config_summary(&pack, Some("b601dm")).unwrap();
    let expected_canonical = r#"{"contact_opening_um":null,"dynamics":null,"edge_to_low_um":null,"extra_points_um":[],"grasp_height_um":null,"gripper_policy":null,"kind":"suction","max_grasp_width_um":null,"physical_contact_um":null,"robot_id":"b601dm","tcp_offset_um":[0,0,0],"tool_id":"electronic_sucker","v":1}"#;
    assert_eq!(summary.canonical_json, expected_canonical);

    let applied = armd::tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    assert_eq!(applied.active_tool.config_digest, summary.config_digest);
    assert!(applied.damiao_gripper.is_none());
    assert!(applied.gripper_policy.is_none());
    // Suction packs preserve baseline GraspSetup for depth measurement & calibration while
    // keeping jaw-specific v1 digest inputs null.
    assert!(applied.grasp.is_some());
}

async fn recv_ws_reply(
    ws: &mut (impl StreamExt<Item = Result<WsMessage, tokio_tungstenite::tungstenite::Error>> + Unpin),
    want_types: &[&str],
) -> Value {
    tokio::time::timeout(Duration::from_secs(3), async {
        while let Some(Ok(frame)) = ws.next().await {
            if let WsMessage::Text(txt) = frame {
                if let Ok(v) = serde_json::from_str::<Value>(txt.as_str()) {
                    if let Some(ty) = v.get("type").and_then(Value::as_str) {
                        if want_types.contains(&ty) {
                            return v;
                        }
                    }
                }
            }
        }
        panic!("WS stream closed before receiving one of {want_types:?}");
    })
    .await
    .expect("timed out waiting for WS reply")
}

#[tokio::test]
async fn ws_tool_io_release_escape_hatch_requires_operator_auth() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let fake = FakeSuction::new();
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    sup.set_tool_io(rt.clone());
    let auth = OperatorAuth::enforced("1234", 600);
    sup.set_operator_auth_enforced(true).await;

    rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    let _ = sup.trigger_e_stop().await;
    rt.step_interlock(
        ArmSafetyView {
            e_stop_latched: true,
            is_torqued: true,
            ..Default::default()
        },
        Instant::now(),
    )
    .await;

    let app = create_router(sup.clone(), auth.clone());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();

    // Unauthenticated WS client MUST be refused with 403 OPERATOR_REQUIRED (matching REST).
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 1,
            "path": "/api/v1/tool/io/release",
            "body": {"zone": "all", "vent_ms": 800}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(rej["type"], "command_reject", "unauthenticated release must be rejected: {rej}");
    assert_eq!(rej["status"], 403, "expected 403 status: {rej}");
    assert_eq!(rej["code"], "OPERATOR_REQUIRED", "expected OPERATOR_REQUIRED: {rej}");
    assert_eq!(fake.calls(), vec!["engage:All:Some(0)"]);

    // Authenticate WS session as operator, then retry -> must succeed.
    let (token, _) = auth.unlock("1234").unwrap();
    ws.send(WsMessage::Text(
        json!({"type": "auth", "token": token}).to_string().into(),
    ))
    .await
    .unwrap();
    let auth_ack = recv_ws_reply(&mut ws, &["auth_ack"]).await;
    assert_eq!(auth_ack["role"], "operator", "expected operator role: {auth_ack}");

    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "path": "/api/v1/tool/io/release",
            "body": {"zone": "all", "vent_ms": 800}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let ack = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "operator release must succeed: {ack}");
    assert_eq!(ack["ok"], true);
    assert_eq!(
        fake.calls(),
        vec!["engage:All:Some(0)", "release:All:Some(800)"]
    );

    server.abort();
}

/// Fake suction effector that can block one command while holding `ToolIoRuntime::commands`,
/// allowing deterministic reproduction of check-before-wait TOCTOU races.
struct GatedSuction {
    state_tx: watch::Sender<EndEffectorIoState>,
    calls: Mutex<Vec<String>>,
    gate_next: AtomicBool,
    entered: tokio::sync::Notify,
    proceed: tokio::sync::Notify,
}

impl GatedSuction {
    fn new() -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = EndEffectorLinkState::Ready;
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            calls: Mutex::new(Vec::new()),
            gate_next: AtomicBool::new(false),
            entered: tokio::sync::Notify::new(),
            proceed: tokio::sync::Notify::new(),
        })
    }

    fn arm_gate(&self) {
        self.gate_next.store(true, Ordering::Release);
    }

    fn calls(&self) -> Vec<String> {
        self.calls.lock().unwrap().clone()
    }
}

impl EndEffectorIo for GatedSuction {
    fn kind(&self) -> &'static str { "suction" }
    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> { self.state_tx.subscribe() }
    fn engage(&self, zone: EndEffectorZone, hold_ms: Option<u32>) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            if self.gate_next.swap(false, Ordering::AcqRel) {
                self.entered.notify_one();
                self.proceed.notified().await;
            }
            self.calls.lock().unwrap().push(format!("engage:{zone:?}:{hold_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = true;
                s.actuating_mask = 0b11;
            });
            Ok(())
        })
    }
    fn release(&self, zone: EndEffectorZone, vent_ms: Option<u32>) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            if self.gate_next.swap(false, Ordering::AcqRel) {
                self.entered.notify_one();
                self.proceed.notified().await;
            }
            self.calls.lock().unwrap().push(format!("release:{zone:?}:{vent_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0b11;
            });
            Ok(())
        })
    }
    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls.lock().unwrap().push("emergency_cut".into());
            Ok(())
        })
    }
    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> { Box::pin(async { Ok(()) }) }
    fn set_keepalive_enabled(&self, _enabled: bool) {}
    fn shutdown(&self) -> BoxFuture<'_, ()> { Box::pin(async {}) }
}

#[tokio::test]
async fn tool_io_rechecks_safety_lease_and_escape_hatch_after_acquiring_command_mutex() {
    // Part 1: WS /api/v1/tool/io engage admitted while safe, then E-Stop latches while awaiting mutex.
    {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        let gated = GatedSuction::new();
        let rt = ToolIoRuntime::new(gated.clone(), ToolIoSafetyConfig::default());
        sup.set_tool_io(rt.clone());
        let app = create_router(sup.clone(), OperatorAuth::disabled());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move { let _ = axum::serve(listener, app).await; });

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(WsMessage::Text(json!({"type": "acquire_lease", "client_id": "op-1"}).to_string().into()))
            .await
            .unwrap();
        let granted = recv_ws_reply(&mut ws, &["lease_granted"]).await;
        let gen = granted["generation"].as_u64().unwrap();

        // Hold ToolIoRuntime::commands via an in-flight release.
        gated.arm_gate();
        let rt_blocker = rt.clone();
        let blocker = tokio::spawn(async move { rt_blocker.release(EndEffectorZone::All, Some(10)).await });
        gated.entered.notified().await;

        // Send engage while arm is still safe (passes pre-wait check, blocks on commands mutex).
        ws.send(WsMessage::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "path": "/api/v1/tool/io",
                "body": {"action": "engage", "zone": "all", "hold_ms": 0}
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;

        // Latch E-Stop while engage is awaiting the command mutex, then release the blocker.
        let _ = sup.trigger_e_stop().await;
        gated.proceed.notify_waiters();
        blocker.await.unwrap().unwrap();

        let reply = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "engage after E-Stop during mutex wait must reject: {reply}");
        assert_eq!(reply["code"], "ESTOP_OR_FAULT", "expected ESTOP_OR_FAULT: {reply}");
        assert!(
            !gated.calls().iter().any(|c| c.starts_with("engage:")),
            "engage must NOT be sent after E-Stop: {:?}",
            gated.calls()
        );
        server.abort();
    }

    // Part 2: WS /api/v1/tool/io engage admitted with lease gen G, lease lost while awaiting mutex.
    {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        let gated = GatedSuction::new();
        let rt = ToolIoRuntime::new(gated.clone(), ToolIoSafetyConfig::default());
        sup.set_tool_io(rt.clone());
        let app = create_router(sup.clone(), OperatorAuth::disabled());
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move { let _ = axum::serve(listener, app).await; });

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(WsMessage::Text(json!({"type": "acquire_lease", "client_id": "op-2"}).to_string().into()))
            .await
            .unwrap();
        let granted = recv_ws_reply(&mut ws, &["lease_granted"]).await;
        let gen = granted["generation"].as_u64().unwrap();

        gated.arm_gate();
        let rt_blocker = rt.clone();
        let blocker = tokio::spawn(async move { rt_blocker.release(EndEffectorZone::All, Some(10)).await });
        gated.entered.notified().await;

        ws.send(WsMessage::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "path": "/api/v1/tool/io",
                "body": {"action": "engage", "zone": "all", "hold_ms": 0}
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;

        // Preempt lease from another holder while engage is waiting on commands mutex.
        {
            let mut inner = sup.inner().write().await;
            inner.preempt_lease("other-holder", "other-holder").unwrap();
        }
        gated.proceed.notify_waiters();
        blocker.await.unwrap().unwrap();

        let reply = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "engage after lease loss during mutex wait must reject: {reply}");
        assert_eq!(reply["code"], "LEASE_LOST", "expected LEASE_LOST: {reply}");
        assert!(
            !gated.calls().iter().any(|c| c.starts_with("engage:")),
            "engage must NOT be sent after lease loss: {:?}",
            gated.calls()
        );
        server.abort();
    }

    // Part 3: REST POST /api/v1/tool/io/release escape hatch admitted while disarmed+unleased,
    // then a lease is acquired & arm torqued while awaiting commands mutex -> must refuse LEASE_REQUIRED.
    {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        let gated = GatedSuction::new();
        let rt = ToolIoRuntime::new(gated.clone(), ToolIoSafetyConfig::default());
        sup.set_tool_io(rt.clone());
        let app = create_router(sup.clone(), OperatorAuth::disabled());

        gated.arm_gate();
        let rt_blocker = rt.clone();
        let blocker = tokio::spawn(async move { rt_blocker.engage(EndEffectorZone::All, Some(0)).await });
        gated.entered.notified().await;

        let req_task = tokio::spawn(async move {
            app.oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/api/v1/tool/io/release")
                    .header("content-type", "application/json")
                    .body(Body::from(r#"{"zone":"all","vent_ms":800}"#))
                    .unwrap(),
            )
            .await
            .unwrap()
        });
        tokio::time::sleep(Duration::from_millis(40)).await;

        // Normal leased operation begins while REST release is awaiting commands mutex.
        {
            let mut inner = sup.inner().write().await;
            inner.acquire_lease("operator-c").unwrap();
            inner.is_torqued = true;
        }
        gated.proceed.notify_waiters();
        blocker.await.unwrap().unwrap();

        let resp = req_task.await.unwrap();
        assert_eq!(resp.status(), StatusCode::CONFLICT, "stale escape-hatch release must be refused");
        let body = json_body(resp).await;
        assert_eq!(body["code"], "LEASE_REQUIRED", "expected LEASE_REQUIRED: {body}");
        assert!(
            !gated.calls().iter().any(|c| c.starts_with("release:")),
            "stale escape-hatch release must NOT send release: {:?}",
            gated.calls()
        );
    }
}

struct ConfigurableAgeDriver {
    age: Arc<Mutex<Duration>>,
}

#[cfg(feature = "testing")]
armd::memory_rt_ext!(ConfigurableAgeDriver);

impl armd::driver::ArmDriver for ConfigurableAgeDriver {
    #[cfg(feature = "testing")]
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> armd::driver::EnableState {
        armd::driver::EnableState::Disabled
    }
    fn is_enabled(&self) -> bool { false }
    fn is_feedback_valid(&self) -> bool {
        *self.age.lock().unwrap() <= Duration::from_millis(250)
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(*self.age.lock().unwrap()); 7]
    }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> {
        Ok(vec![armd::model::JointState::default(); 7])
    }
    fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> {
        Ok(())
    }
    fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
}

#[tokio::test]
async fn legacy_rest_check_rejects_stale_feedback_and_retains_vacuum() {
    // Part 1: Legacy mode without driver — stale published sample (> 100ms) cannot prove rest.
    {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        let fake = FakeSuction::new();
        let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig { vent_ms: 10, ..Default::default() });
        rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();

        {
            let mut inner = sup.inner().write().await;
            inner.is_torqued = true;
            inner.tick_publish(0.02, 1, false);
        }
        assert!(sup.try_is_at_rest_position(), "fresh legacy rest sample must pass");
        rt.step_interlock(ArmSafetyView::sample_from(&sup), Instant::now()).await;

        // Disarm while sample is stale (> feedback_max_age_ms = 100 ms): must RETAIN, not vent!
        {
            let mut inner = sup.inner().write().await;
            inner.is_torqued = false;
        }
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(
            !sup.try_is_at_rest_position(),
            "stale legacy cached positions must NOT prove rest"
        );
        let stale_view = ArmSafetyView::sample_from(&sup);
        assert!(!stale_view.at_rest, "stale ArmSafetyView must report at_rest=false");
        rt.step_interlock(stale_view, Instant::now()).await;
        assert!(rt.observation().retention_active, "must enter retention when rest feedback is stale");
        assert_eq!(fake.calls(), vec!["engage:All:Some(0)"], "must NOT vent on stale legacy rest");
    }

    // Part 2: Legacy mode with mounted driver — fresh tick but stale hardware feedback age (> 100 ms).
    {
        let sup = Arc::new(ArmSupervisor::new(suction_config()));
        let age = Arc::new(Mutex::new(Duration::from_millis(250)));
        sup.try_mount_startup_driver(Box::new(ConfigurableAgeDriver { age: age.clone() }))
            .await
            .unwrap();
        {
            let mut inner = sup.inner().write().await;
            inner.feedback_numeric_valid = true;
            inner.tick_publish(0.02, 1, false);
        }
        assert!(
            !sup.try_is_at_rest_position(),
            "legacy driver with 250ms feedback age must NOT prove rest"
        );
        {
            let inner = sup.inner().read().await;
            assert!(
                !inner.is_at_rest_position(),
                "SupervisorInner::is_at_rest_position must reject stale driver feedback"
            );
        }

        // Now refresh hardware feedback age to 5ms and tick -> must prove rest.
        *age.lock().unwrap() = Duration::from_millis(5);
        {
            let mut inner = sup.inner().write().await;
            inner.tick_publish(0.02, 2, false);
        }
        assert!(
            sup.try_is_at_rest_position(),
            "legacy driver with fresh 5ms feedback at rest must prove rest"
        );
    }
}

#[tokio::test]
async fn suction_home_park_j7_freeze_zeroes_start_velocity_and_allows_small_j7_drift() {
    use armd::rt_core::requests::motion::{
        prepare_motion, verify_motion_freshness, MotionInstallError, MotionPlanSnapshot,
        MotionRequest,
    };

    let mut cfg = suction_config();
    cfg.active_tool.commissioning_required = false;
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let non_zero_j7 = -1.25_f32;

    {
        let mut inner = sup.inner().write().await;
        inner.measured_positions = vec![0.3, -0.2, 0.1, 0.0, 0.0, 0.0, non_zero_j7];
        inner.commanded_positions = inner.measured_positions.clone();
        inner.commanded_velocities = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4];
        inner.is_torqued = true;
        let _ = inner.safety.set_torque(true);
    }

    for req in [
        MotionRequest::home(Some(2.0)),
        MotionRequest::park(),
    ] {
        let prepared = {
            let inner = sup.inner().read().await;
            let snap = MotionPlanSnapshot::from_supervisor(&inner);
            prepare_motion(&snap, &req).unwrap()
        };
        assert_eq!(
            prepared.slot.v0[6], 0.0,
            "frozen suction J7 must have zero start velocity for {:?}",
            req.kind
        );
        let dur = prepared.slot.duration;
        for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let t = dur * frac;
            let pos = prepared.slot.polynomials[6].position(t);
            let vel = prepared.slot.polynomials[6].velocity(t);
            assert!(
                (pos - f64::from(non_zero_j7)).abs() < 1e-6,
                "frozen J7 must stay stationary for {:?} at frac={frac}: got pos={pos} (want {non_zero_j7})",
                req.kind
            );
            assert!(
                vel.abs() < 1e-6,
                "frozen J7 velocity must remain 0 for {:?} at frac={frac}: got vel={vel}",
                req.kind
            );
        }

        // Small J7 drift (5e-5 rad, between EXACT_START_TOL 1e-6 and START_TOLERANCE) must NOT fail PLAN_STALE.
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions[6] = non_zero_j7 + 5e-5;
            let res = verify_motion_freshness(&inner, &prepared.slot);
            assert!(
                res.is_ok(),
                "small 5e-5 rad J7 drift must not trigger PLAN_STALE for {:?}: got {res:?}",
                req.kind
            );
            // Larger J7 drift (>= START_TOLERANCE) must fail StartDrifted (consistent with normal axes).
            inner.commanded_positions[6] = non_zero_j7 + 0.05;
            let drift_res = verify_motion_freshness(&inner, &prepared.slot);
            assert_eq!(
                drift_res,
                Err(MotionInstallError::StartDrifted),
                "large J7 drift must return StartDrifted for {:?}",
                req.kind
            );
            inner.commanded_positions[6] = non_zero_j7;
        }
    }

    // Legacy park fallback (`execute_stop(NormalUnload)`) must also freeze J7 with zero start velocity.
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions[6] = non_zero_j7;
        inner.commanded_velocities[6] = 0.4;
        inner.execute_stop(armd::safety::StopPolicy::NormalUnload);
        assert!(inner.active_trajectory.is_some(), "NormalUnload should install park trajectory");
        for step in 1..=15 {
            inner.tick_publish(0.02, step, false);
            assert!(
                (inner.commanded_positions[6] - non_zero_j7).abs() < 1e-5,
                "legacy park step {step} must keep frozen J7 stationary: pos={} (want {non_zero_j7})",
                inner.commanded_positions[6]
            );
            assert!(
                inner.commanded_velocities[6].abs() < 1e-5,
                "legacy park step {step} must keep frozen J7 velocity 0: vel={}",
                inner.commanded_velocities[6]
            );
        }
    }
}

#[tokio::test]
async fn suction_tool_io_disabled_in_release_reports_reason_and_refuses_commands() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let handle = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(5),
        ))
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. Observation omits `tool_io` when tool I/O is not attached.
    let obs_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(obs_resp.status(), StatusCode::OK);
    let obs_json = json_body(obs_resp).await;
    assert!(
        !obs_json.as_object().unwrap().contains_key("tool_io"),
        "observation must omit tool_io when disabled: {obs_json}"
    );

    // 2. Schema reports capabilities.tool_io=false and capabilities.tool_io_reason="disabled_in_release".
    let schema_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/observation/schema")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(schema_resp.status(), StatusCode::OK);
    let schema = json_body(schema_resp).await;
    assert_eq!(schema["active_tool"]["kind"], "suction");
    assert_eq!(schema["capabilities"]["tool_io"], false);
    assert_eq!(schema["capabilities"]["tool_io_reason"], "disabled_in_release");

    let direct_schema = sup.schema().await.unwrap();
    assert!(!direct_schema.capabilities.tool_io);
    assert_eq!(
        direct_schema.capabilities.tool_io_reason.as_deref(),
        Some("disabled_in_release")
    );

    // Stock config must omit `tool_io_reason`.
    let stock_sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let stock_schema = serde_json::to_value(stock_sup.schema().await.unwrap()).unwrap();
    assert_eq!(stock_schema["capabilities"]["tool_io"], false);
    assert!(
        !stock_schema["capabilities"]
            .as_object()
            .unwrap()
            .contains_key("tool_io_reason"),
        "stock schema must omit tool_io_reason: {}",
        stock_schema["capabilities"]
    );

    // 3. GET /api/v1/tool/io reports attached=false, tool_io=null, reason="disabled_in_release".
    let tio_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/tool/io")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(tio_resp.status(), StatusCode::OK);
    let tio = json_body(tio_resp).await;
    assert_eq!(tio["attached"], false);
    assert!(tio["tool_io"].is_null());
    assert_eq!(tio["reason"], "disabled_in_release");

    // 4. REST POST /api/v1/tool/io/release is refused with UNSUPPORTED.
    let rest_rel = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/tool/io/release")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"zone":"all","vent_ms":800}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(rest_rel.status(), StatusCode::BAD_REQUEST);
    let rest_rel_json = json_body(rest_rel).await;
    assert_eq!(rest_rel_json["code"], "UNSUPPORTED");

    // 5. WS /api/v1/tool/io and /api/v1/tool/io/release are refused with UNSUPPORTED.
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    ws.send(WsMessage::Text(
        json!({"type": "acquire_lease", "client_id": "op-disabled"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let granted = recv_ws_reply(&mut ws, &["lease_granted"]).await;
    let gen = granted["generation"].as_u64().unwrap();

    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 1,
            "generation": gen,
            "path": "/api/v1/tool/io",
            "body": {"action": "engage", "zone": "all", "hold_ms": 0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let ws_tio_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ws_tio_rej["type"], "command_reject");
    assert_eq!(ws_tio_rej["status"], 400);
    assert_eq!(ws_tio_rej["code"], "UNSUPPORTED");

    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "path": "/api/v1/tool/io/release",
            "body": {"zone": "all", "vent_ms": 800}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let ws_rel_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ws_rel_rej["type"], "command_reject");
    assert_eq!(ws_rel_rej["status"], 400);
    assert_eq!(ws_rel_rej["code"], "UNSUPPORTED");

    server.abort();
    handle.stop_and_join();
}
