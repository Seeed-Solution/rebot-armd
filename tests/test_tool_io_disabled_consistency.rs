//! Disabled-tool-I/O consistency tests (1.6.7 release state, tool I/O disabled as in `a6ceb4ce`).
//!
//! Verifies:
//! (a) Saving and running a sequence containing `Step::ToolIo` when tool I/O is unavailable is
//!     refused with a typed error (`400 UNSUPPORTED`) before any motion (no partial run).
//! (b) Suction calibration / measurement capabilities are not advertised, and calibration /
//!     measurement endpoints refuse when tool I/O is disabled or active tool kind != suction.

use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Request, StatusCode};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::{connect_async, tungstenite::Message as WsMessage};
use tower::ServiceExt;

use armd::calibration::{self, CalibrationDeps, ExecutorCalibAuth};
use armd::sequences;
use armd::{create_router, ArmConfig, ArmError, ArmSupervisor, OperatorAuth};

fn commissioned_suction_config() -> ArmConfig {
    let base = ArmConfig::rebot_dm();
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&base, &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

fn commissioned_screwdriver_config() -> ArmConfig {
    let base = ArmConfig::rebot_dm();
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    pack.id = "screwdriver-test".into();
    pack.kind = "screwdriver".into();
    pack.tcp_offset = Some([0.08, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&base, &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

async fn json_body(resp: axum::response::Response) -> Value {
    let bytes = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    serde_json::from_slice(&bytes).unwrap()
}

async fn recv_ws_reply<S>(ws: &mut S, want_types: &[&str]) -> Value
where
    S: StreamExt<Item = Result<WsMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        assert!(!remaining.is_zero(), "timed out waiting for {want_types:?}");
        let msg = tokio::time::timeout(remaining, ws.next())
            .await
            .expect("ws recv timeout")
            .expect("ws stream ended")
            .expect("ws error");
        if let WsMessage::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if let Some(ty) = v.get("type").and_then(Value::as_str) {
                if want_types.contains(&ty) {
                    return v;
                }
            }
        }
    }
}

struct RunningExecutor {
    handle: Option<armd::rt_core::executor::RtExecutorHandle>,
}

impl Drop for RunningExecutor {
    fn drop(&mut self) {
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

async fn start_executor(sup: &Arc<ArmSupervisor>) -> RunningExecutor {
    let handle = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(5),
        ))
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline, "executor did not publish");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    RunningExecutor {
        handle: Some(handle),
    }
}

async fn acquire_and_arm_ws(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    sup: &Arc<ArmSupervisor>,
    client_id: &str,
) -> (u64, u64) {
    ws.send(WsMessage::Text(
        json!({"type": "acquire_lease", "client_id": client_id})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let granted = recv_ws_reply(ws, &["lease_granted"]).await;
    let gen = granted["generation"].as_u64().unwrap();
    let epoch = sup.estop_epoch();
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 1,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/torque",
            "body": {"enable": true}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let ack = recv_ws_reply(ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");
    let deadline = Instant::now() + Duration::from_secs(2);
    while !sup.observation().await.unwrap().is_torqued {
        assert!(Instant::now() < deadline, "torque did not publish");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    (gen, sup.estop_epoch())
}

fn sample_q_end_cam() -> [f64; 4] {
    armd::kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -38.0))
}

fn sample_apply_body(dry_run: bool) -> Value {
    json!({
        "dry_run": dry_run,
        "intrinsics": {
            "fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0,
            "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
            "width": 640, "height": 360
        },
        "camera_mount": {
            "offset_m": [-0.073, 0.0, 0.066],
            "q_end_cam": sample_q_end_cam()
        },
        "table_z_m": 0.01
    })
}

fn sample_measure_multiview_body() -> Value {
    json!({
        "label": "cube",
        "target": {"box_norm": [0.4, 0.4, 0.6, 0.6]}
    })
}

#[tokio::test]
async fn disabled_tool_io_refuses_sequence_save_and_run_before_motion() {
    // Suction tool active, but tool_io is NOT attached (disabled in 1.6.7 release).
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    assert!(sup.tool_io().is_none());

    // Seed one pose and one pre-existing sequence (Pose -> ToolIo) as if loaded from disk.
    let (pose_id, existing_seq_id) = {
        let mut inner = sup.inner().write().await;
        let (p_pick, _) = armd::poses::save(
            &mut inner,
            &json!({
                "name": "pick",
                "positions": [0.20, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            }),
        )
        .unwrap();
        let (seq, _) = sequences::save(
            &mut inner,
            &json!({
                "name": "preexisting_suction_seq",
                "steps": [
                    {"type": "pose", "pose_id": p_pick.id, "speed_scale": 1.0, "gripper": "keep"},
                    {"type": "tool_io", "action": "engage", "zone": "all"}
                ]
            }),
        )
        .unwrap();
        (p_pick.id, seq.id)
    };

    let _exec = start_executor(&sup).await;
    let app = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn({
        let app = app.clone();
        async move {
            let _ = axum::serve(listener, app).await;
        }
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let (gen, epoch) = acquire_and_arm_ws(&mut ws, &sup, "seq-disabled-op").await;

    let initial_pos = sup.observation().await.unwrap().positions;
    assert!(initial_pos[0].abs() < 0.01, "unexpected start pos: {initial_pos:?}");

    // 1. Saving a sequence with Step::ToolIo via WS /api/v1/sequences/save must be refused with 400 UNSUPPORTED.
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/save",
            "body": {
                "name": "new_suction_seq",
                "steps": [
                    {"type": "pose", "pose_id": pose_id, "speed_scale": 1.0, "gripper": "keep"},
                    {"type": "tool_io", "action": "engage", "zone": "all"}
                ]
            }
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let save_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(save_rej["type"], "command_reject", "save must be refused: {save_rej}");
    assert_eq!(save_rej["status"], 400, "{save_rej}");
    assert_eq!(save_rej["code"], "UNSUPPORTED", "{save_rej}");
    assert_eq!(save_rej["step"], 1, "{save_rej}");

    // Confirm nothing was saved.
    let list_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/sequences")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(list_resp.status(), StatusCode::OK);
    let list = json_body(list_resp).await;
    assert_eq!(list["sequences"].as_array().unwrap().len(), 1, "{list}");

    // 2. Running the pre-existing sequence (step 0 = Pose, step 1 = ToolIo) via WS /api/v1/action/run_sequence
    //    must be refused synchronously with 400 UNSUPPORTED before any motion (no partial run).
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 3,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/action/run_sequence",
            "body": {"id": existing_seq_id, "repeat": 1}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let run_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(run_rej["type"], "command_reject", "run must be refused: {run_rej}");
    assert_eq!(run_rej["status"], 400, "{run_rej}");
    assert_eq!(run_rej["code"], "UNSUPPORTED", "{run_rej}");
    assert_eq!(run_rej["step"], 1, "{run_rej}");

    tokio::time::sleep(Duration::from_millis(80)).await;
    let obs_after_ws = sup.observation().await.unwrap();
    assert!(
        obs_after_ws.action.is_none() && obs_after_ws.previous_action.is_none(),
        "refused sequence must not start any action: action={:?} prev={:?}",
        obs_after_ws.action,
        obs_after_ws.previous_action
    );
    assert!(
        (obs_after_ws.positions[0] - initial_pos[0]).abs() < 0.01,
        "arm must not move when tool_io is disabled: before={initial_pos:?} after={:?}",
        obs_after_ws.positions
    );

    // 3. Direct begin_executor guard also refuses with 400 UNSUPPORTED before motion.
    let mut stamp = sup.capture_admission_stamp();
    stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &sup,
        stamp,
        Instant::now() + Duration::from_secs(10),
    )
    .await
    .unwrap();
    let plan = sequences::prepare_run_from_snapshot(
        &snap,
        &json!({"id": existing_seq_id}),
        stamp.estop_epoch,
        false,
    )
    .unwrap();
    let direct_err = sequences::begin_executor(&sup, stamp, plan)
        .await
        .unwrap_err();
    assert!(
        matches!(
            direct_err,
            ArmError::Detailed {
                status: 400,
                ref code,
                ..
            } if code == "UNSUPPORTED"
        ),
        "expected 400 UNSUPPORTED from begin_executor, got: {direct_err:?}"
    );
    let obs_final = sup.observation().await.unwrap();
    assert!(
        (obs_final.positions[0] - initial_pos[0]).abs() < 0.01,
        "arm must remain stationary after direct begin_executor refusal: {:?}",
        obs_final.positions
    );

    server.abort();
}

#[tokio::test]
async fn disabled_tool_io_hides_suction_calib_and_measure_caps_and_refuses_endpoints() {
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    assert!(sup.tool_io().is_none());

    let _exec = start_executor(&sup).await;
    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. GET /api/v1/observation/schema must NOT advertise suction calibration / measurement capabilities.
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
    let caps = &schema["capabilities"];
    assert_eq!(schema["active_tool"]["kind"], "suction");
    assert_eq!(caps["tool_io"], false, "{caps}");
    assert_eq!(caps["tool_io_reason"], "disabled_in_release", "{caps}");
    assert_eq!(caps["grasp_measure"], false, "{caps}");
    assert_eq!(caps["measure_multiview"], false, "{caps}");
    assert_eq!(caps["calibration_apply"], false, "{caps}");
    assert_eq!(caps["calibration_kinematics"], false, "{caps}");
    assert_eq!(caps["calibration_verify"], false, "{caps}");
    assert_eq!(caps["calibration_tools"]["camera"]["supported"], false, "{caps}");
    assert_eq!(caps["calibration_tools"]["kinematics"]["supported"], false, "{caps}");

    // 2. GET /api/v1/calibration agrees with schema (camera/kinematics unsupported, grasp null).
    let cal_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/calibration")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(cal_resp.status(), StatusCode::OK);
    let cal = json_body(cal_resp).await;
    assert_eq!(cal["calibration_tools"]["camera"]["supported"], false, "{cal}");
    assert_eq!(cal["calibration_tools"]["kinematics"]["supported"], false, "{cal}");
    assert!(cal["grasp"].is_null(), "{cal}");

    // 3. Direct calibration::apply_executor(dry_run: true) refuses with 400 UNSUPPORTED.
    let req = calibration::parse_apply(&sample_apply_body(true)).unwrap();
    let deps = CalibrationDeps::new(
        std::path::PathBuf::from("/tmp/unused-disabled-tool-io-cal.json"),
        None,
        armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:1").unwrap(),
    );
    let auth = ExecutorCalibAuth {
        admission: sup.capture_admission_stamp(),
        lease_holder: None,
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        txn_id: None,
        auth_check: Arc::new(|| Ok(())),
    };
    let dry_err = calibration::apply_executor(&sup, &deps, req, auth)
        .await
        .unwrap_err();
    assert_eq!(dry_err.status, 400, "{dry_err:?}");
    assert_eq!(dry_err.code, "UNSUPPORTED", "{dry_err:?}");

    // 4. WS calibration & measurement endpoints all refuse with 400 UNSUPPORTED.
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn({
        let app = app.clone();
        async move {
            let _ = axum::serve(listener, app).await;
        }
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let (gen, epoch) = acquire_and_arm_ws(&mut ws, &sup, "calib-disabled-op").await;
    let initial_pos = sup.observation().await.unwrap().positions;

    let cases = [
        (2, "/api/v1/calibration/apply", sample_apply_body(true), 400),
        (3, "/api/v1/calibration/apply", sample_apply_body(false), 400),
        (4, "/api/v1/calibration/restore", json!({"backup": "20260101T000000Z-apply"}), 400),
        (6, "/api/v1/action/measure_multiview", sample_measure_multiview_body(), 422),
        (7, "/api/v1/grasp/setup", json!({"table_z_m": 0.02}), 422),
    ];
    for (req_id, path, body, want_status) in cases {
        ws.send(WsMessage::Text(
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let reply = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "{path} must reject: {reply}");
        assert_eq!(reply["status"], want_status, "{path}: {reply}");
        assert_eq!(reply["code"], "UNSUPPORTED", "{path}: {reply}");
    }

    let final_pos = sup.observation().await.unwrap().positions;
    assert!(
        initial_pos
            .iter()
            .zip(final_pos.iter())
            .all(|(a, b)| (a - b).abs() < 0.01),
        "arm moved after refused calibration/measurement calls: {initial_pos:?} vs {final_pos:?}"
    );
    server.abort();
}

#[tokio::test]
async fn non_suction_tool_hides_suction_calib_caps_and_refuses_endpoints() {
    // 1. Non-gripper, non-suction tool (kind="screwdriver"): no suction or jaw calibration/measurement caps.
    let cfg = commissioned_screwdriver_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let _exec = start_executor(&sup).await;
    let app = create_router(sup.clone(), OperatorAuth::disabled());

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
    let caps = &schema["capabilities"];
    assert_eq!(schema["active_tool"]["kind"], "screwdriver");
    assert_eq!(caps["tool_io"], false, "{caps}");
    assert!(!caps.as_object().unwrap().contains_key("tool_io_reason"), "{caps}");
    assert_eq!(caps["grasp_measure"], false, "{caps}");
    assert_eq!(caps["measure_multiview"], false, "{caps}");
    assert_eq!(caps["calibration_apply"], false, "{caps}");
    assert_eq!(caps["calibration_kinematics"], false, "{caps}");
    assert_eq!(caps["calibration_verify"], false, "{caps}");
    assert_eq!(caps["calibration_tools"]["camera"]["supported"], false, "{caps}");
    assert_eq!(caps["calibration_tools"]["kinematics"]["supported"], false, "{caps}");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn({
        let app = app.clone();
        async move {
            let _ = axum::serve(listener, app).await;
        }
    });
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let (gen, epoch) = acquire_and_arm_ws(&mut ws, &sup, "screwdriver-op").await;

    for (req_id, path, body, want_status) in [
        (2, "/api/v1/calibration/apply", sample_apply_body(true), 400),
        (3, "/api/v1/calibration/restore", json!({"backup": "20260101T000000Z-apply"}), 400),
        (5, "/api/v1/action/measure_multiview", sample_measure_multiview_body(), 422),
    ] {
        ws.send(WsMessage::Text(
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let reply = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(reply["type"], "command_reject", "{path} must reject: {reply}");
        assert_eq!(reply["status"], want_status, "{path}: {reply}");
        assert_eq!(reply["code"], "UNSUPPORTED", "{path}: {reply}");
    }
    server.abort();

    // 2. Stock jaw gripper (kind="gripper", != "suction"): jaw calibration caps stay intact,
    //    tool_io stays false without disabled_in_release reason, and suction tool calibration payload is rejected.
    let stock_sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let _stock_exec = start_executor(&stock_sup).await;
    let stock_schema = serde_json::to_value(stock_sup.schema().await.unwrap()).unwrap();
    assert_eq!(stock_schema["active_tool"]["kind"], "gripper");
    assert_eq!(stock_schema["capabilities"]["tool_io"], false);
    assert!(
        !stock_schema["capabilities"]
            .as_object()
            .unwrap()
            .contains_key("tool_io_reason")
    );
    assert_eq!(stock_schema["capabilities"]["calibration_apply"], true);
    assert_eq!(stock_schema["capabilities"]["measure_multiview"], true);

    let mut suction_tool_apply = sample_apply_body(true);
    let pub_cfg = stock_sup.published_config().await.unwrap();
    let mount = armd::model::CameraMount {
        offset_m: Some([-0.073, 0.0, 0.066]),
        q_end_cam: Some(sample_q_end_cam()),
        ..pub_cfg.profile_camera_mount.clone()
    };
    let x_fp = armd::calibration::x_fingerprint(suction_tool_apply.get("intrinsics"), &mount);
    suction_tool_apply["tool"] = json!({
        "tool_id": "electronic-sucker",
        "tip_cam_m": [0.0, 0.0, 0.15],
        "gripper_opening": null,
        "x_fingerprint": x_fp
    });
    let req = calibration::parse_apply(&suction_tool_apply).unwrap();
    let deps = CalibrationDeps::new(
        std::path::PathBuf::from("/tmp/unused-disabled-tool-io-cal.json"),
        None,
        armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:1").unwrap(),
    );
    let auth = ExecutorCalibAuth {
        admission: stock_sup.capture_admission_stamp(),
        lease_holder: None,
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        txn_id: None,
        auth_check: Arc::new(|| Ok(())),
    };
    let stale_err = calibration::apply_executor(&stock_sup, &deps, req, auth)
        .await
        .unwrap_err();
    assert_eq!(stale_err.status, 409, "{stale_err:?}");
    assert_eq!(stale_err.code, "TOOL_STALE", "{stale_err:?}");
}

#[tokio::test]
async fn disabled_tool_io_refuses_suction_grasp_and_place_before_motion() {
    // Suction tool commissioned, but tool_io is NOT attached (1.6.7 disabled_in_release state).
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    assert!(sup.tool_io().is_none());

    let _exec = start_executor(&sup).await;
    let app = create_router(sup.clone(), OperatorAuth::disabled());

    // 1. Schema hides grasp/grasp_tasks/place alongside disabled_in_release.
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
    let caps = &schema["capabilities"];
    assert_eq!(caps["tool_io"], false, "{caps}");
    assert_eq!(caps["tool_io_reason"], "disabled_in_release", "{caps}");
    assert_eq!(caps["grasp"], false, "{caps}");
    assert_eq!(caps["grasp_tasks"], false, "{caps}");
    assert_eq!(caps["place"], false, "{caps}");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn({
        let app = app.clone();
        async move {
            let _ = axum::serve(listener, app).await;
        }
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let (gen, epoch) = acquire_and_arm_ws(&mut ws, &sup, "suction-disabled-op").await;
    let initial_pos = sup.observation().await.unwrap().positions;

    // 2. WS live /api/v1/action/grasp refuses synchronously with 503 TOOL_IO_NOT_READY.
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/action/grasp",
            "body": {"label": "pcb", "box_norm": [0.42, 0.42, 0.58, 0.58]}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let grasp_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(grasp_rej["type"], "command_reject", "{grasp_rej}");
    assert_eq!(grasp_rej["status"], 503, "{grasp_rej}");
    assert_eq!(grasp_rej["code"], "TOOL_IO_NOT_READY", "{grasp_rej}");

    // 3. WS dry_run /api/v1/action/grasp reports reachable=false with TOOL_IO_NOT_READY.
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 3,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/action/grasp",
            "body": {"label": "pcb", "box_norm": [0.42, 0.42, 0.58, 0.58], "dry_run": true}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let dry_ack = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(dry_ack["type"], "command_ack", "{dry_ack}");
    assert_eq!(dry_ack["reachable"], false, "{dry_ack}");
    assert_eq!(dry_ack["code"], "TOOL_IO_NOT_READY", "{dry_ack}");

    // 4. WS /api/v1/action/place refuses synchronously with 503 TOOL_IO_NOT_READY.
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 4,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/action/place",
            "body": {"position": [0.22, 0.0, 0.05]}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let place_rej = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(place_rej["type"], "command_reject", "{place_rej}");
    assert_eq!(place_rej["status"], 503, "{place_rej}");
    assert_eq!(place_rej["code"], "TOOL_IO_NOT_READY", "{place_rej}");

    // 5. No action started and arm never moved.
    tokio::time::sleep(Duration::from_millis(80)).await;
    let obs_after = sup.observation().await.unwrap();
    assert!(
        obs_after.action.is_none() && obs_after.previous_action.is_none(),
        "refused suction actions must not start any action: action={:?} prev={:?}",
        obs_after.action,
        obs_after.previous_action
    );
    assert!(
        initial_pos
            .iter()
            .zip(obs_after.positions.iter())
            .all(|(a, b)| (a - b).abs() < 0.01),
        "arm moved after refused suction grasp/place: {initial_pos:?} vs {:?}",
        obs_after.positions
    );
    server.abort();
}
