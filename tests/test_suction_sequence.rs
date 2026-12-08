//! Integration tests for `Step::ToolIo` in `sequences` (mutual exclusion, deterministic repeat
//! cycles on real `OWNER_EXECUTOR`, full `vent_ms` wait, fail-closed `TOOL_IO_NOT_READY`, and
//! cancel-vent vs E-Stop `BoundedRetention` cleanup).

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::model::ArmConfig;
use armd::motion::ActionStatus;
use armd::sequences::{self, Step, ToolIoAction, ToolIoZoneSpec};
use armd::supervisor::{ArmError, ArmSupervisor};
use armd::tool_io::{
    BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState,
    EndEffectorZone, ToolIoRuntime, ToolIoSafetyConfig,
};
use serde_json::json;
use tokio::sync::watch;

struct MockSuctionEe {
    state_tx: watch::Sender<EndEffectorIoState>,
    events: Mutex<Vec<(String, Instant)>>,
}

impl MockSuctionEe {
    fn new(link: EndEffectorLinkState) -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = link;
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            events: Mutex::new(Vec::new()),
        })
    }

    fn events(&self) -> Vec<(String, Instant)> {
        self.events.lock().unwrap().clone()
    }
}

impl EndEffectorIo for MockSuctionEe {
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
            let mask = match zone {
                EndEffectorZone::All => 0b11,
                EndEffectorZone::Zone(1) => 0b01,
                EndEffectorZone::Zone(2) => 0b10,
                EndEffectorZone::Zone(z) => return Err(EndEffectorError::InvalidZone(z.to_string())),
            };
            self.events
                .lock()
                .unwrap()
                .push((format!("engage:{zone:?}:{hold_ms:?}"), Instant::now()));
            self.state_tx.send_modify(|s| {
                s.vacuum = true;
                s.actuating_mask |= mask;
                s.venting_mask &= !mask;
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
            let mask = match zone {
                EndEffectorZone::All => 0b11,
                EndEffectorZone::Zone(1) => 0b01,
                EndEffectorZone::Zone(2) => 0b10,
                EndEffectorZone::Zone(z) => return Err(EndEffectorError::InvalidZone(z.to_string())),
            };
            self.events
                .lock()
                .unwrap()
                .push((format!("release:{zone:?}:{vent_ms:?}"), Instant::now()));
            self.state_tx.send_modify(|s| {
                s.actuating_mask &= !mask;
                s.vacuum = s.actuating_mask != 0;
                s.venting_mask |= mask;
            });
            Ok(())
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.events
                .lock()
                .unwrap()
                .push(("emergency_cut".to_string(), Instant::now()));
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

    fn set_keepalive_enabled(&self, _enabled: bool) {}

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async {})
    }
}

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

async fn start_executor_and_arm(sup: &Arc<ArmSupervisor>) -> (RunningExecutor, u64) {
    let handle = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(5),
        ))
        .await
        .unwrap();
    handle.attach_external_reply_sink(Arc::new(|_, _| {
        armd::rt_core::broker::DeliveryDecision::Delivered
    }));
    let deadline = Instant::now() + Duration::from_secs(2);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline, "Executor did not publish");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    use armd::rt_core::requests::lease::{
        ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
    };
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    sup.register_ws_connection(1).await.unwrap();
    let generation = match sup.acquire_lease_ws(conn, "seq-suction-test", 1).await.unwrap() {
        LeaseOutcome::Granted { generation, .. } => generation,
        other => panic!("lease: {other:?}"),
    };
    let armed = sup
        .torque_ws(
            conn,
            generation,
            Some(sup.estop_epoch()),
            true,
            1,
            Ok(true),
            OwnerAuthPolicy::None,
            armd::auth::OperatorGrant::unenforced(),
            sup.capture_admission_stamp(),
        )
        .await
        .unwrap();
    assert!(
        matches!(armed, TorqueWsOutcome::Accepted { is_torqued: true, .. }),
        "{armed:?}"
    );
    while !sup.observation().await.unwrap().is_torqued {
        assert!(Instant::now() < deadline, "armed state was not published");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    sup.tool_io().unwrap().spawn_interlock(sup.clone());
    (RunningExecutor { handle: Some(handle) }, generation)
}

async fn wait_action_terminal(sup: &Arc<ArmSupervisor>, id: u64) -> ActionStatus {
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        if let Ok(obs) = sup.observation().await {
            if let Some(a) = obs.action.filter(|a| a.id == id && !a.is_running()) {
                return a;
            }
            if let Some(a) = obs.previous_action.filter(|a| a.id == id && !a.is_running()) {
                return a;
            }
        }
        assert!(Instant::now() < deadline, "sequence action {id} timed out");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test]
async fn tool_io_step_validation_enforces_mutual_exclusion_and_bounds() {
    // Stock gripper rejects Step::ToolIo.
    let stock_sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    {
        let inner = stock_sup.inner().read().await;
        let err = sequences::check_steps(
            &inner,
            &json!([{"type": "tool_io", "action": "engage", "zone": "all"}]),
        )
        .unwrap_err();
        assert!(
            matches!(err, ArmError::Detailed { ref code, .. } if code == "INVALID_COMMAND"),
            "{err:?}"
        );
    }

    // Suction pack accepts Step::ToolIo (string or integer zone) and rejects Step::Gripper.
    let suction_sup = ArmSupervisor::new(commissioned_suction_config());
    let inner = suction_sup.inner().read().await;
    let steps = sequences::check_steps(
        &inner,
        &json!([
            {"type": "tool_io", "action": "engage", "zone": 1, "hold_ms": 15000},
            {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 800},
            {"type": "tool_io", "action": "emergency_cut"}
        ]),
    )
    .unwrap();
    assert_eq!(
        steps,
        vec![
            Step::ToolIo {
                action: ToolIoAction::Engage,
                zone: ToolIoZoneSpec::Zone1,
                hold_ms: Some(15000),
                vent_ms: None,
            },
            Step::ToolIo {
                action: ToolIoAction::Release,
                zone: ToolIoZoneSpec::All,
                hold_ms: None,
                vent_ms: Some(800),
            },
            Step::ToolIo {
                action: ToolIoAction::EmergencyCut,
                zone: ToolIoZoneSpec::All,
                hold_ms: None,
                vent_ms: None,
            },
        ]
    );
    assert!(sequences::check_steps(&inner, &json!([{"type": "gripper", "action": "open"}])).is_err());
    assert!(sequences::check_steps(&inner, &json!([{"type": "tool_io", "action": "engage", "vent_ms": 100}])).is_err());
    assert!(sequences::check_steps(&inner, &json!([{"type": "tool_io", "action": "release", "hold_ms": 100}])).is_err());
    assert!(sequences::check_steps(&inner, &json!([{"type": "tool_io", "action": "release", "vent_ms": 0}])).is_err());
    assert!(sequences::check_steps(&inner, &json!([{"type": "tool_io", "action": "emergency_cut", "zone": 1}])).is_err());
}

#[tokio::test]
async fn executor_suction_sequence_repeats_deterministically_and_waits_full_vent() {
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let ee = MockSuctionEe::new(EndEffectorLinkState::Ready);
    let rt = ToolIoRuntime::new(
        ee.clone(),
        ToolIoSafetyConfig {
            vent_ms: 120,
            ..Default::default()
        },
    );
    sup.set_tool_io(rt);

    // Seed two poses and a pick-and-place suction sequence before executor handoff.
    let seq_id = {
        let mut inner = sup.inner().write().await;
        let (p_pick, _) = armd::poses::save(&mut inner, &json!({
            "name": "pick",
            "positions": [0.10, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }))
        .unwrap();
        let (p_place, _) = armd::poses::save(&mut inner, &json!({
            "name": "place",
            "positions": [-0.10, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }))
        .unwrap();
        let (seq, _) = sequences::save(&mut inner, &json!({
            "name": "suction_cycle",
            "steps": [
                {"type": "pose", "pose_id": p_pick.id, "speed_scale": 1.0, "gripper": "keep"},
                {"type": "tool_io", "action": "engage", "zone": "all"},
                {"type": "wait", "s": 0.03},
                {"type": "pose", "pose_id": p_place.id, "speed_scale": 1.0, "gripper": "keep"},
                {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 120},
                {"type": "pose", "pose_id": p_pick.id, "speed_scale": 1.0, "gripper": "keep"}
            ]
        }))
        .unwrap();
        seq.id
    };

    let (_exec, _gen) = start_executor_and_arm(&sup).await;
    let mut stamp = sup.capture_admission_stamp();
    stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &sup,
        stamp,
        Instant::now() + Duration::from_secs(20),
    )
    .await
    .unwrap();
    let plan = sequences::prepare_run_from_snapshot(
        &snap,
        &json!({"id": seq_id, "repeat": 2}),
        stamp.estop_epoch,
        false,
    )
    .unwrap();
    let t0 = Instant::now();
    let (id, _) = sequences::begin_executor(&sup, stamp, plan).await.unwrap();
    let status = wait_action_terminal(&sup, id).await;
    assert_eq!(status.state, "done", "status={status:?}");
    let total_elapsed = t0.elapsed();
    // Two full 120 ms vent pulses must occur across the two repeats.
    assert!(
        total_elapsed >= Duration::from_millis(220),
        "expected >= 220 ms for two 120 ms vents, got {total_elapsed:?}"
    );
    let calls: Vec<String> = ee.events().into_iter().map(|(c, _)| c).collect();
    assert_eq!(
        calls,
        vec![
            "engage:All:None",
            "release:All:Some(120)",
            "engage:All:None",
            "release:All:Some(120)",
        ]
    );
}

#[tokio::test]
async fn executor_suction_sequence_fails_closed_when_tool_io_not_ready() {
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let ee = MockSuctionEe::new(EndEffectorLinkState::Disconnected);
    sup.set_tool_io(ToolIoRuntime::new(ee.clone(), ToolIoSafetyConfig::default()));

    let seq_id = {
        let mut inner = sup.inner().write().await;
        let (p_pick, _) = armd::poses::save(&mut inner, &json!({
            "name": "pick",
            "positions": [0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }))
        .unwrap();
        let (seq, _) = sequences::save(&mut inner, &json!({
            "name": "suction_unready",
            "steps": [
                {"type": "pose", "pose_id": p_pick.id, "speed_scale": 1.0, "gripper": "keep"},
                {"type": "tool_io", "action": "engage", "zone": "all"}
            ]
        }))
        .unwrap();
        seq.id
    };

    let (_exec, _gen) = start_executor_and_arm(&sup).await;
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
        &json!({"id": seq_id}),
        stamp.estop_epoch,
        false,
    )
    .unwrap();
    let (id, _) = sequences::begin_executor(&sup, stamp, plan).await.unwrap();
    let status = wait_action_terminal(&sup, id).await;
    assert_eq!(status.state, "failed", "{status:?}");
    assert_eq!(status.code.as_deref(), Some("TOOL_IO_NOT_READY"));
    assert_eq!(status.failed_step, Some(1));
    assert!(ee.events().is_empty());
    // Must fail BEFORE moving the arm on step 0.
    let obs = sup.observation().await.unwrap();
    assert!(obs.positions[0].abs() < 0.02, "arm must not move when tool_io is not ready: {:?}", obs.positions);
}

#[tokio::test]
async fn executor_suction_sequence_cancel_vents_and_estop_retains() {
    let cfg = commissioned_suction_config();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let ee = MockSuctionEe::new(EndEffectorLinkState::Ready);
    sup.set_tool_io(ToolIoRuntime::new(
        ee.clone(),
        ToolIoSafetyConfig {
            vent_ms: 40,
            ..Default::default()
        },
    ));

    let seq_id = {
        let mut inner = sup.inner().write().await;
        let (seq, _) = sequences::save(&mut inner, &json!({
            "name": "suction_hold",
            "steps": [
                {"type": "tool_io", "action": "engage", "zone": "all"},
                {"type": "wait", "s": 5.0},
                {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 40}
            ]
        }))
        .unwrap();
        seq.id
    };

    let (_exec, gen) = start_executor_and_arm(&sup).await;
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
        &json!({"id": seq_id}),
        stamp.estop_epoch,
        false,
    )
    .unwrap();
    let (id, _) = sequences::begin_executor(&sup, stamp, plan).await.unwrap();

    // Wait until engage has fired during the 5 s wait step, then issue normal stop -> must vent.
    let wait_deadline = Instant::now() + Duration::from_secs(2);
    while ee.events().is_empty() {
        assert!(Instant::now() < wait_deadline, "engage never fired");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let stop_out = sup
        .urgent_stop(armd::rt_core::urgent::UrgentStop {
            connection: armd::model::HolderLabel::new("connection:1"),
            lease_generation: gen,
            epoch: Some(sup.estop_epoch()),
            request_id: 2,
            request_id_valid: true,
            body_error: None,
        })
        .await
        .unwrap();
    assert!(
        matches!(stop_out, armd::rt_core::urgent::UrgentStopOutcome::Applied { .. }),
        "{stop_out:?}"
    );
    let status = wait_action_terminal(&sup, id).await;
    assert_eq!(status.state, "cancelled", "{status:?}");
    let vent_deadline = Instant::now() + Duration::from_secs(2);
    while ee.events().len() < 2 {
        assert!(Instant::now() < vent_deadline, "cancel must trigger vent cleanup: {:?}", ee.events());
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(ee.events()[1].0, "release:All:Some(40)");

    // Now start again and trigger E-Stop mid-hold -> must enter BoundedRetention (NO release/cut).
    let mut stamp2 = sup.capture_admission_stamp();
    stamp2.connection_id = 1;
    let snap2 = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &sup,
        stamp2,
        Instant::now() + Duration::from_secs(10),
    )
    .await
    .unwrap();
    let plan2 = sequences::prepare_run_from_snapshot(
        &snap2,
        &json!({"id": seq_id}),
        stamp2.estop_epoch,
        false,
    )
    .unwrap();
    let (id2, _) = sequences::begin_executor(&sup, stamp2, plan2).await.unwrap();
    let wait_deadline2 = Instant::now() + Duration::from_secs(2);
    while ee.events().len() < 3 {
        assert!(Instant::now() < wait_deadline2, "second engage never fired");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let _ = sup.trigger_e_stop().await;
    let _ = wait_action_terminal(&sup, id2).await;
    tokio::time::sleep(Duration::from_millis(120)).await;
    let calls: Vec<String> = ee.events().into_iter().map(|(c, _)| c).collect();
    assert_eq!(
        calls,
        vec![
            "engage:All:None",
            "release:All:Some(40)",
            "engage:All:None",
        ],
        "E-Stop mid-sequence must retain vacuum instead of dropping payload"
    );
    assert!(sup.tool_io().unwrap().is_retention_active());
}
