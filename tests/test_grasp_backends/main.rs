//! Dual-owner (`OWNER_LEGACY` and `OWNER_EXECUTOR`) integration tests for 1.6.4 grasp backends:
//! planner selection by grasp task, compatibility alias precedence/conflicts, 5-DOF / exec-off
//! `TASK_UNSUPPORTED`, unknown planner refusal at setup store, dry-run == live verdict parity,
//! zero dry-run mutations (`needs_model_switch`), and `capabilities.grasp_backends`.

#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::grasp::{
    self, BoxFuture, CamModel, DetectionFrame, DetectionSource, GraspSetup, ModeInfo, Planner,
    TASK_UNSUPPORTED,
};
use armd::kinematics::{self, Pose, Vec3};
use armd::model::{CameraMount, Capabilities, KeepoutBox, CAPABILITIES_VERSION};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::requests::actions::{ActionSnapshot, DEFAULT_ACTION_DEADLINE};
use armd::supervisor::OWNER_EXECUTOR;
use armd::{ArmConfig, ArmError, ArmSupervisor, SupervisorInner};
use serde_json::{json, Map, Value};

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Legacy,
    Executor,
}

impl Owner {
    const BOTH: [Self; 2] = [Self::Legacy, Self::Executor];
}

struct RecordingSource {
    mode: Mutex<Result<ModeInfo, String>>,
    mode_calls: AtomicUsize,
    set_models_calls: AtomicUsize,
    set_inference_calls: AtomicUsize,
}

impl RecordingSource {
    fn ok(mode: ModeInfo) -> Self {
        Self {
            mode: Mutex::new(Ok(mode)),
            mode_calls: AtomicUsize::new(0),
            set_models_calls: AtomicUsize::new(0),
            set_inference_calls: AtomicUsize::new(0),
        }
    }

    fn unreachable() -> Self {
        Self {
            mode: Mutex::new(Err("provider offline".into())),
            mode_calls: AtomicUsize::new(0),
            set_models_calls: AtomicUsize::new(0),
            set_inference_calls: AtomicUsize::new(0),
        }
    }
}

impl DetectionSource for RecordingSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }

    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        self.set_inference_calls.fetch_add(1, Ordering::SeqCst);
        Box::pin(async { Ok(()) })
    }

    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }

    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        self.mode_calls.fetch_add(1, Ordering::SeqCst);
        let res = self.mode.lock().unwrap().clone();
        Box::pin(async move { res })
    }

    fn set_models(&self, body: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> {
        self.set_models_calls.fetch_add(1, Ordering::SeqCst);
        let mut guard = self.mode.lock().unwrap();
        let Ok(m) = guard.as_mut() else {
            return Box::pin(async { Err("provider offline".into()) });
        };
        let Some(pm) = m.models.as_mut() else {
            return Box::pin(async { Ok((404, json!({"error": "not found"}))) });
        };
        if let Some(det) = body.get("detector") {
            match det.as_str() {
                Some(name) => {
                    pm.resident.detector = Some(name.to_string());
                    m.yolo_available = true;
                    m.model_kind = pm.catalogue_kinds.get(name).cloned();
                }
                None => {
                    pm.resident.detector = None;
                    m.yolo_available = false;
                    m.model_kind = None;
                }
            }
        }
        if let Some(dep) = body.get("depth") {
            match dep.as_str() {
                Some(name) => {
                    pm.resident.depth = Some(name.to_string());
                    m.depth_available = true;
                    if let Some(metric) = pm.catalogue_metric.get(name).copied() {
                        m.depth_metric = metric;
                    }
                }
                None => {
                    pm.resident.depth = None;
                    m.depth_available = false;
                    m.depth_metric = false;
                }
            }
        }
        pm.generation += 1;
        let gen = pm.generation;
        Box::pin(async move { Ok((202, json!({"generation": gen}))) })
    }
}

fn mounted_dm() -> (ArmConfig, GraspSetup) {
    let mut c = ArmConfig::rebot_dm();
    c.camera_mount = CameraMount {
        rot_deg: 90.0,
        tilt_deg: -38.0,
        offset_m: Some([-0.0731, 0.0005, 0.0660]),
        ..CameraMount::default()
    };
    let s = GraspSetup {
        fx_px: 824.0,
        fy_px: 824.0,
        camera_tilt_deg: -38.0,
        ..GraspSetup::default()
    };
    (c, s)
}

fn solve_camera_down(config: &ArmConfig, setup: &GraspSetup, lens: Vec3) -> [f64; 6] {
    let arm = &config.arm_model;
    let cam = CamModel::assumed(arm, setup, &config.camera_mount);
    let az = lens[1].atan2(lens[0]);
    let r0 = kinematics::mat_mul(
        &kinematics::axis_r(&[0.0, 0.0, 1.0], az),
        &grasp::look_down(&arm.fk(&INSPECT).r),
    );
    let r = grasp::camera_down(&r0, &cam.rec);
    let off = kinematics::mat_vec(&r, &cam.offset);
    let goal = Pose::new(r, kinematics::sub(&lens, &off));
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q = INSPECT;
    q[0] = az;
    for _ in 0..200 {
        let sol = arm.solve_dls(&goal, &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok {
            return q;
        }
    }
    panic!("camera-down start at {lens:?} unreachable");
}

fn banana(mid: [f64; 2], rc: f64, half_deg: f64, w: f64, turn_deg: f64) -> Vec<[f64; 2]> {
    let n = 12;
    let (h, t) = (half_deg.to_radians(), turn_deg.to_radians());
    let mut pts = Vec::new();
    for k in 0..=n {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc + w / 2.0) * a.cos(), (rc + w / 2.0) * a.sin()]);
    }
    for k in (0..=n).rev() {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc - w / 2.0) * a.cos(), (rc - w / 2.0) * a.sin()]);
    }
    pts.iter()
        .map(|p| {
            let x = p[0] - rc;
            let (xr, yr) = (x * t.cos() - p[1] * t.sin(), x * t.sin() + p[1] * t.cos());
            [mid[0] + xr, mid[1] + yr]
        })
        .collect()
}

struct Scene {
    #[allow(dead_code)]
    owner: Owner,
    sup: Arc<ArmSupervisor>,
    handle: Option<RtExecutorHandle>,
    start: Pose,
    cam: CamModel,
    setup: GraspSetup,
}

impl Scene {
    async fn start(owner: Owner, config: ArmConfig, setup: GraspSetup, q: Vec<f32>) -> Self {
        let dof = config.dof;
        let arm_dof = config.arm_dof();
        let cam = CamModel::assumed(&config.arm_model, &setup, &config.camera_mount);
        let q_arm: Vec<f64> = q.iter().take(arm_dof).map(|v| f64::from(*v)).collect();
        let start = config.arm_model.fk(&q_arm);
        let sup = Arc::new(ArmSupervisor::new(config));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            assert_eq!(q.len(), dof);
            inner.commanded_positions = q.clone();
            inner.measured_positions = q.clone();
            inner.target_positions = q;
            inner.set_grasp_setup(setup.clone());
        }
        let handle = match owner {
            Owner::Legacy => None,
            Owner::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                let hub = sup.hub();
                tokio::time::timeout(Duration::from_secs(2), async {
                    while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .expect("executor publishes initial observation");
                assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
                Some(h)
            }
        };
        Self { owner, sup, handle, start, cam, setup }
    }

    async fn start_dm(owner: Owner, tasks: Value, keepouts: Vec<KeepoutBox>, lens: Vec3) -> Self {
        let (mut cfg, mut setup) = mounted_dm();
        if !keepouts.is_empty() {
            cfg.workspace.as_mut().unwrap().keepout_boxes.extend(keepouts);
        }
        setup = setup.patched(&json!({"tasks": tasks})).expect("valid tasks setup");
        let q6 = solve_camera_down(&cfg, &setup, lens);
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q6[i] as f32 } else { 0.0 }).collect();
        Self::start(owner, cfg, setup, q7).await
    }

    async fn start_so101(owner: Owner, tasks: Value) -> Self {
        let cfg = armd::tool::baseline_arm_config_for_robot("so101").expect("so101 profile");
        let base_setup = cfg.grasp.clone().expect("so101 has grasp setup");
        let setup = base_setup.patched(&json!({"tasks": tasks})).expect("valid so101 tasks");
        let q6 = vec![0.0f32; cfg.dof];
        Self::start(owner, cfg, setup, q6).await
    }

    fn request(&self, poly: &[[f64; 2]], h: f64) -> Value {
        let table = self.setup.table_z_m;
        let norm = |p: [f64; 2]| self.cam.to_norm(p);
        let mut b = [1.0f64, 1.0, 0.0, 0.0];
        for z in [table, table + h] {
            for v in poly {
                let px = norm(self.cam.project(&self.start, &[v[0], v[1], z]).expect("in view"));
                b = [b[0].min(px[0]), b[1].min(px[1]), b[2].max(px[0]), b[3].max(px[1])];
            }
        }
        let contour: Vec<[f64; 2]> = poly
            .iter()
            .map(|v| norm(self.cam.project(&self.start, &[v[0], v[1], table + h / 2.0]).unwrap()))
            .collect();
        json!({
            "label": "banana",
            "box_norm": b,
            "frame_id": 7,
            "evidence": {"contour": contour, "height_m": [h * 0.9, h]}
        })
    }

    async fn prepare_live(&self, body: &Value) -> Result<grasp::PendingGrasp, ArmError> {
        let adm = self.sup.capture_admission_stamp();
        let snap = ActionSnapshot::capture(
            &self.sup,
            adm,
            Instant::now() + DEFAULT_ACTION_DEADLINE,
        )
        .await?;
        let epoch = snap.owner.authority.epoch;
        grasp::prepare_from_snapshot(&snap, body, epoch)
    }

    fn stop(mut self) {
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

fn strip_non_deterministic(mut m: Map<String, Value>, strip_task_fields: bool) -> Map<String, Value> {
    if strip_task_fields {
        m.remove("task_supported");
        m.remove("task_reason");
        m.remove("planner");
    }
    if let Some(Value::Object(search)) = m.get_mut("search") {
        search.remove("elapsed_ms");
    }
    if let Some(Value::Object(gs)) = m.get_mut("grasp_selection") {
        gs.remove("elapsed_ms");
    }
    m
}

fn mode_with_models(resident_det: Option<&str>, kind: &str, depth_metric: bool) -> ModeInfo {
    ModeInfo::parse(Some(&json!({
        "mode": "yolo",
        "available": {"yolo": true, "depth": true},
        "model": {"kind": kind},
        "depth_model": {"metric": depth_metric},
        "models": {
            "generation": 5,
            "swap": {"state": "idle", "generation": 5},
            "resident": {"detector": resident_det, "depth": null},
            "catalogue": [
                {"name": "det", "kind": "detect", "ion_mb": 12.0},
                {"name": "seg", "kind": "segment", "ion_mb": 19.5},
                {"name": "zd", "kind": "depth", "ion_mb": 20.5}
            ]
        },
        "ion": {"base_mb": 21.5, "used_mb": 33.5, "total_mb": 62.9, "reserve_mb": 8.0}
    })))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn default_compatibility_and_setup_round_trip_both_owners() {
    // Stored setup without `planner` round-trips byte-equal with no `"planner"` key.
    let base = GraspSetup::default();
    let patched = base
        .patched(&json!({"tasks": {"plain": {"overrides": {"approach_speed_mps": 0.08}}}}))
        .unwrap();
    let task_json = serde_json::to_value(&patched.tasks["plain"]).unwrap();
    assert_eq!(task_json, json!({"overrides": {"approach_speed_mps": 0.08}}));
    assert!(!task_json.as_object().unwrap().contains_key("planner"));
    let round_trip = base.patched(&serde_json::to_value(&patched).unwrap()).unwrap();
    assert_eq!(serde_json::to_string(&round_trip).unwrap(), serde_json::to_string(&patched).unwrap());

    let src = RecordingSource::ok(mode_with_models(Some("det"), "detect", false));
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({"plain": {}}), vec![], [0.30, 0.0, 0.26]).await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut req_none = sc.request(&poly, 0.035);
        req_none["dry_run"] = json!(true);

        let mut req_legacy = req_none.clone();
        req_legacy["strategy"] = json!("legacy");

        let mut req_task = req_none.clone();
        req_task["task"] = json!("plain");

        let d_none = grasp::dry_run_task(&sc.sup, &src, &req_none).await.fields();
        let d_legacy = grasp::dry_run_task(&sc.sup, &src, &req_legacy).await.fields();
        let d_task = grasp::dry_run_task(&sc.sup, &src, &req_task).await.fields();

        assert_eq!(d_none["reachable"], json!(true), "{owner:?}: {d_none:?}");
        assert!(
            !d_none.contains_key("planner")
                && !d_none.contains_key("strategy")
                && !d_none.contains_key("selected_candidate"),
            "{owner:?}: default dry-run must stay byte-identical to 1.6.3 (no added planner key): {d_none:?}"
        );
        assert_eq!(d_none, d_legacy, "{owner:?}: default vs strategy=legacy must be byte-identical");
        assert!(!d_task.contains_key("planner"), "{owner:?}: task omitting planner must omit planner key");
        assert_eq!(d_task["task_supported"], json!(true));
        assert!(d_task["task_reason"].is_null());
        assert_eq!(
            strip_non_deterministic(d_task, true),
            d_none,
            "{owner:?}: task without planner must match no-task dry-run"
        );
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn task_planner_selects_adaptive_and_matches_strategy_both_owners() {
    let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));
    for owner in Owner::BOTH {
        // Target at x=0.42 m (max_tool_tilt_deg=0): top-down fails reach, adaptive oblique succeeds.
        let sc = Scene::start_dm(
            owner,
            json!({"oblique": {"planner": "adaptive", "overrides": {"max_tool_tilt_deg": 0.0}}}),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let base_req = sc.request(&poly, 0.035);

        let mut dry_task = base_req.clone();
        dry_task["dry_run"] = json!(true);
        dry_task["task"] = json!("oblique");

        let mut dry_strat = base_req.clone();
        dry_strat["dry_run"] = json!(true);
        dry_strat["strategy"] = json!("adaptive");
        dry_strat["overrides"] = json!({"max_tool_tilt_deg": 0.0});

        let v_task = grasp::dry_run_task(&sc.sup, &src, &dry_task).await.fields();
        let v_strat = grasp::dry_run_task(&sc.sup, &src, &dry_strat).await.fields();

        assert_eq!(v_task["reachable"], json!(true), "{owner:?}: {v_task:?}");
        assert_eq!(v_task["planner"], json!("adaptive"));
        assert!(!v_strat.contains_key("planner"), "{owner:?}: strategy-only dry-run keeps 1.6.3 keys");
        assert_eq!(v_task["outcome"], json!("selected"));
        assert_eq!(v_task["task_supported"], json!(true));
        assert!(v_task["task_reason"].is_null());
        assert_eq!(
            strip_non_deterministic(v_task, true),
            strip_non_deterministic(v_strat, false),
            "{owner:?}: task planner=adaptive must match strategy=adaptive except planner/task/elapsed_ms"
        );

        // Live prepare + plan via task alone (no `strategy` field in body).
        let mut live_req = base_req.clone();
        live_req["task"] = json!("oblique");
        let pending = sc.prepare_live(&live_req).await.expect("live task prepare");
        assert_eq!(pending.request.planner, Planner::Adaptive);
        assert!(pending.adaptive.is_some());
        let planned = grasp::plan(pending).expect("live task plan");
        assert!(planned.adaptive.is_some(), "{owner:?}: oblique chord route selected");
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn alias_match_and_conflict_both_owners() {
    let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "td_explicit": {"planner": "top_down"},
                "ad_explicit": {"planner": "adaptive"},
                "omitted": {}
            }),
            vec![],
            [0.30, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let base_req = sc.request(&poly, 0.035);

        // Matching aliases accepted (both dry-run and live prepare).
        for (task, strat, want, expect_planner_key) in [
            ("td_explicit", "legacy", Planner::TopDown, Some("top_down")),
            ("ad_explicit", "adaptive", Planner::Adaptive, Some("adaptive")),
            ("omitted", "adaptive", Planner::Adaptive, None),
        ] {
            let mut body = base_req.clone();
            body["task"] = json!(task);
            body["strategy"] = json!(strat);
            let mut dry_body = body.clone();
            dry_body["dry_run"] = json!(true);
            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
            assert_eq!(dry["reachable"], json!(true), "{owner:?} {task}+{strat}: {dry:?}");
            assert_eq!(dry.get("planner").and_then(Value::as_str), expect_planner_key);
            let pending = sc.prepare_live(&body).await.expect("matching alias live prepare");
            assert_eq!(pending.request.planner, want);
        }

        // Conflicting aliases rejected with INVALID_COMMAND naming both values.
        for (task, strat, expect_a, expect_b) in [
            ("ad_explicit", "legacy", "adaptive", "legacy"),
            ("td_explicit", "adaptive", "top_down", "adaptive"),
        ] {
            let mut body = base_req.clone();
            body["task"] = json!(task);
            body["strategy"] = json!(strat);
            let mut dry_body = body.clone();
            dry_body["dry_run"] = json!(true);

            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
            assert_eq!(dry["reachable"], json!(false), "{owner:?} {task}+{strat}: {dry:?}");
            assert_eq!(dry["code"], json!("INVALID_COMMAND"), "{dry:?}");
            let msg = dry["message"].as_str().unwrap_or("");
            assert!(
                msg.contains(task) && msg.contains(expect_a) && msg.contains(expect_b),
                "{owner:?}: conflict message must name task and both planners: {msg}"
            );

            let err = sc.prepare_live(&body).await.err().expect("conflict must fail live");
            let api = armd::api::rest::ApiError::from(err);
            assert_eq!(api.code.as_deref().unwrap_or(&api.error), "INVALID_COMMAND");
            assert!(
                api.message.contains(task)
                    && api.message.contains(expect_a)
                    && api.message.contains(expect_b),
                "{owner:?}: live conflict message must name both: {}",
                api.message
            );
        }
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unsupported_planner_on_5dof_refuses_with_task_unsupported_and_no_macro_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_so101(owner, json!({"ad5": {"planner": "adaptive"}})).await;
        let src = RecordingSource::unreachable();
        let body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "frame_id": 1,
            "task": "ad5"
        });
        let mut dry_body = body.clone();
        dry_body["dry_run"] = json!(true);

        // Dry-run: TASK_UNSUPPORTED, task_supported: false, same reason naming task + planner + remedy,
        // without even needing to query the vision provider.
        let dry = grasp::dry_run_task(&sc.sup, &src, &dry_body).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["code"], json!(TASK_UNSUPPORTED), "{owner:?}: {dry:?}");
        assert_eq!(dry["task_supported"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["planner"], json!("adaptive"), "{owner:?}: {dry:?}");
        let reason = dry["task_reason"].as_str().expect("task_reason");
        assert_eq!(dry["message"].as_str(), Some(reason));
        assert!(
            reason.contains("ad5")
                && reason.contains("adaptive")
                && reason.contains("6-DOF")
                && reason.contains("top_down"),
            "{owner:?}: reason must name task, planner, cause, and remedy: {reason}"
        );
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0, "no provider read on static arm refusal");

        // Live prepare: identical TASK_UNSUPPORTED code & reason, zero BeginMacro.
        let err = sc.prepare_live(&body).await.err().expect("5-DOF adaptive task must fail live");
        let api = armd::api::rest::ApiError::from(err);
        assert_eq!(api.status.as_u16(), 422);
        assert_eq!(api.code.as_deref(), Some(TASK_UNSUPPORTED));
        assert_eq!(api.message, reason, "{owner:?}: live and dry-run reason must match verbatim");
        assert!(sc.sup.get_observation().await.action.is_none(), "no macro started");

        // Strategy-sourced adaptive (no task planner) keeps existing UNSUPPORTED code.
        let strat_body = json!({
            "label": "cup",
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "frame_id": 1,
            "strategy": "adaptive"
        });
        let strat_err = sc.prepare_live(&strat_body).await.err().expect("strategy adaptive on 5-DOF");
        let strat_api = armd::api::rest::ApiError::from(strat_err);
        assert_eq!(strat_api.code.as_deref().unwrap_or(&strat_api.error), "UNSUPPORTED");
        assert!(strat_api.message.contains("6-DOF"), "{}", strat_api.message);
        sc.stop();
    }
}

#[test]
fn unknown_planner_id_refused_at_task_save() {
    let base = GraspSetup::default();
    let err = base
        .patched(&json!({"tasks": {"bad": {"planner": "learned_v99"}}}))
        .expect_err("unknown planner id must be rejected at setup store");
    assert!(
        err.contains("learned_v99") || err.contains("unknown variant"),
        "unexpected error: {err}"
    );
    let err_type = base
        .patched(&json!({"tasks": {"bad": {"planner": 42}}}))
        .expect_err("non-string planner must be rejected");
    assert!(!err_type.is_empty());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dry_run_equals_live_verdict_on_same_snapshot_both_owners() {
    for owner in Owner::BOTH {
        // Blocking keep-out wall makes the adaptive task infeasible in the same phase live and dry-run.
        let wall = KeepoutBox {
            name: "wall".into(),
            min_m: [0.20, -0.20, 0.01],
            max_m: [0.45, 0.20, 0.22],
        };
        let sc = Scene::start_dm(
            owner,
            json!({
                "ad_block": {"planner": "adaptive"},
                "ad_metric": {"planner": "adaptive", "requires": {"depth": "metric"}}
            }),
            vec![wall],
            [0.30, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", false));

        let mut req = sc.request(&poly, 0.035);
        req["task"] = json!("ad_block");
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);

        let dry = grasp::dry_run_task(&sc.sup, &src, &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        let pending = sc.prepare_live(&req).await.expect("prepare succeeds before plan refusal");
        let live_err = grasp::plan(pending).err().expect("live plan refuses identically");
        match live_err {
            ArmError::Detailed { code, details, .. } => {
                assert_eq!(json!(code), dry["code"], "{owner:?}: dry-run vs live code");
                assert_eq!(details["failing_phase"], dry["failing_phase"], "{owner:?}: failing_phase");
            }
            other => panic!("{owner:?}: expected Detailed error, got {other:?}"),
        }
        sc.stop();

        // Requirement failure parity: non-metric depth refused identically in dry-run and live preflight.
        let sc2 = Scene::start_dm(
            owner,
            json!({"ad_metric": {"planner": "adaptive", "requires": {"depth": "metric"}}}),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly2 = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut req2 = sc2.request(&poly2, 0.035);
        req2["task"] = json!("ad_metric");
        let mut dry_req2 = req2.clone();
        dry_req2["dry_run"] = json!(true);

        let dry2 = grasp::dry_run_task(&sc2.sup, &src, &dry_req2).await.fields();
        assert_eq!(dry2["reachable"], json!(false), "{owner:?}: {dry2:?}");
        assert_eq!(dry2["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry2["task_supported"], json!(false));

        let pending2 = sc2.prepare_live(&req2).await.unwrap();
        let mut planned2 = grasp::plan(pending2).unwrap();
        let pre_err = grasp::preflight(&src, &mut planned2).await.expect_err("preflight refuses");
        let api2 = armd::api::rest::ApiError::from(pre_err);
        assert_eq!(api2.code.as_deref(), Some(TASK_UNSUPPORTED));
        assert!(
            api2.message.contains(dry2["task_reason"].as_str().unwrap()),
            "{owner:?}: live '{}' vs dry '{}'",
            api2.message,
            dry2["task_reason"]
        );
        sc2.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zero_dry_run_mutations_and_needs_model_switch_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "plain_ad": {
                    "planner": "adaptive"
                },
                "seg_ad": {
                    "planner": "adaptive",
                    "models": {"detector": "seg"},
                    "requires": {"model_kind": "segment"}
                },
                "seg_metric_bad": {
                    "planner": "adaptive",
                    "models": {"detector": "seg"},
                    "requires": {"model_kind": "segment", "depth": "metric"}
                },
                "over_ion": {
                    "planner": "adaptive",
                    "models": {"detector": "seg", "depth": "zd"}
                }
            }),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        // Enable leases with NO lease held to prove dry-run is lease-free and mutation-free.
        if owner == Owner::Legacy {
            sc.sup.inner().write().await.lease_enabled = true;
        }
        let q_before = sc.sup.get_observation().await.commanded_positions;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let src = RecordingSource::ok(mode_with_models(Some("det"), "detect", false));

        // 1. Compatible model switch needed -> needs_model_switch: true, zero set_models calls.
        let mut req = sc.request(&poly, 0.035);
        req["dry_run"] = json!(true);
        req["task"] = json!("seg_ad");
        let dry = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{owner:?}: {dry:?}");
        assert_eq!(dry["planner"], json!("adaptive"));
        assert_eq!(dry["task_supported"], json!(true));
        assert_eq!(dry["task_reason"], json!("needs model switch"));
        assert_eq!(dry["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);
        assert_eq!(src.set_inference_calls.load(Ordering::SeqCst), 0);
        assert!(sc.sup.get_observation().await.action.is_none());
        assert_eq!(sc.sup.get_observation().await.commanded_positions, q_before);

        // 2. Resident already matches -> needs_model_switch omitted.
        *src.mode.lock().unwrap() = Ok(mode_with_models(Some("seg"), "segment", false));
        let dry_same = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_same["task_supported"], json!(true), "{owner:?}: {dry_same:?}");
        assert!(dry_same["task_reason"].is_null());
        assert!(!dry_same.contains_key("needs_model_switch"));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 3. Switching detector while leaving non-metric depth unchanged fails unchanged reqs now.
        *src.mode.lock().unwrap() = Ok(mode_with_models(Some("det"), "detect", false));
        req["task"] = json!("seg_metric_bad");
        let dry_bad_depth = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_bad_depth["reachable"], json!(false), "{owner:?}: {dry_bad_depth:?}");
        assert_eq!(dry_bad_depth["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry_bad_depth["task_supported"], json!(false));
        assert_eq!(dry_bad_depth["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 4. Over-ION switch refused -> task_supported: false, TASK_UNSUPPORTED, still reports needs_model_switch, zero switches.
        req["task"] = json!("over_ion");
        let dry_over = grasp::dry_run_task(&sc.sup, &src, &req).await.fields();
        assert_eq!(dry_over["reachable"], json!(false), "{owner:?}: {dry_over:?}");
        assert_eq!(dry_over["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry_over["task_supported"], json!(false));
        assert_eq!(dry_over["needs_model_switch"], json!(true));
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // 5. Unreachable provider with adaptive chord task (no requires/models) fails closed in dry-run like live.
        let offline = RecordingSource::unreachable();
        req["task"] = json!("plain_ad");
        let dry_off = grasp::dry_run_task(&sc.sup, &offline, &req).await.fields();
        assert_eq!(dry_off["reachable"], json!(false), "{owner:?}: {dry_off:?}");
        assert_eq!(dry_off["code"], json!("DETECTION_UNAVAILABLE"));
        sc.stop();
    }
}

#[test]
fn capability_list_per_profile() {
    // 6-DOF rebot_dm: both top_down and adaptive available.
    let dm = Capabilities::from_config(&ArmConfig::rebot_dm());
    assert_eq!(dm.version, CAPABILITIES_VERSION);
    assert_eq!(dm.version, 12);
    assert!(dm.grasp && dm.grasp_select && dm.grasp_select_exec);
    assert_eq!(dm.grasp_backends.len(), 3);
    assert_eq!(dm.grasp_backends[0].name, "top_down");
    assert!(dm.grasp_backends[0].available && dm.grasp_backends[0].reason.is_none());
    assert_eq!(dm.grasp_backends[1].name, "adaptive");
    assert!(dm.grasp_backends[1].available && dm.grasp_backends[1].reason.is_none());

    assert_eq!(dm.grasp_backends[2].name, "ibvs_mask");
    assert!(dm.grasp_backends[2].available && dm.grasp_backends[2].reason.is_none());

    // 5-DOF so101 supports top-down only.
    let so101 = armd::tool::baseline_arm_config_for_robot("so101").expect("so101");
    let so = Capabilities::from_config(&so101);
    assert_eq!(so.version, 12);
    assert!(so.grasp && !so.grasp_select && !so.grasp_select_exec);
    assert_eq!(so.grasp_backends.len(), 3);
    assert_eq!(so.grasp_backends[0].name, "top_down");
    assert!(so.grasp_backends[0].available && so.grasp_backends[0].reason.is_none());
    assert_eq!(so.grasp_backends[1].name, "adaptive");
    assert!(!so.grasp_backends[1].available);
    assert!(
        so.grasp_backends[1].reason.as_deref().is_some_and(|r| r.contains("6-DOF")),
        "{:?}",
        so.grasp_backends[1]
    );

    assert_eq!(so.grasp_backends[2].name, "ibvs_mask");
    assert!(!so.grasp_backends[2].available);
    assert!(so.grasp_backends[2].reason.as_deref().unwrap().contains("6-DOF"));

    // Generic profile without grasp setup.
    let gen = Capabilities::from_config(&ArmConfig::default());
    assert_eq!(gen.version, 12);
    assert!(!gen.grasp && !gen.grasp_select_exec);
    assert_eq!(gen.grasp_backends.len(), 3);
    assert!(gen.grasp_backends.iter().all(|b| !b.available && b.reason.is_some()));
}

/// Table-driven dry-run / live first-refusal parity across all 7 scenarios on both owners
/// (`OWNER_LEGACY` and `OWNER_EXECUTOR`), with zero motion past preflight.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dry_run_live_first_refusal_parity_table_both_owners() {
    #[derive(Clone, Copy)]
    enum Row {
        UnloadRequiredSlot,
        DepthSlotWrongKind,
        ConflictingDetectorKind,
        ProviderOffline,
        InfeasibleGeometryAndUnmetReq,
        PlannerUnavailable5Dof,
        UnknownTask,
        AllGood,
    }

    let rows: [(&str, Row, Option<&str>, bool); 8] = [
        ("required_slot_unloaded", Row::UnloadRequiredSlot, Some(TASK_UNSUPPORTED), true),
        ("depth_slot_wrong_kind", Row::DepthSlotWrongKind, Some(TASK_UNSUPPORTED), true),
        ("conflicting_detector_kind", Row::ConflictingDetectorKind, Some(TASK_UNSUPPORTED), true),
        ("provider_offline", Row::ProviderOffline, Some("DETECTION_UNAVAILABLE"), false),
        ("infeasible_geom_and_unmet_req", Row::InfeasibleGeometryAndUnmetReq, Some("WORKSPACE_VIOLATION"), false),
        ("planner_unavailable_5dof", Row::PlannerUnavailable5Dof, Some(TASK_UNSUPPORTED), false),
        ("unknown_task", Row::UnknownTask, Some("INVALID_COMMAND"), false),
        ("all_good", Row::AllGood, None, false),
    ];

    let mut failures: Vec<String> = Vec::new();
    for owner in Owner::BOTH {
        for (name, row, expected_code, must_not_switch) in rows {
            let wall = KeepoutBox {
                name: "wall".into(),
                min_m: [0.20, -0.20, 0.01],
                max_m: [0.45, 0.20, 0.22],
            };
            let (sc, src, task_name) = match row {
                Row::UnloadRequiredSlot => {
                    // Statically contradictory task (models.depth: null + requires.depth: metric)
                    // is refused 422 TASK_UNSUPPORTED at task save AND at runtime on both owners
                    // when loaded from an older setup (with zero provider calls / zero switches).
                    let save_patch = json!({
                        "tasks": {
                            "unload_depth": {
                                "planner": "adaptive",
                                "models": {"depth": null},
                                "requires": {"depth": "metric"}
                            }
                        }
                    });
                    if owner == Owner::Executor {
                        let sc_save = Scene::start_dm(owner, json!({}), vec![], [0.42, 0.0, 0.26]).await;
                        let save_code: Option<String> = {
                            let router = armd::create_router(sc_save.sup.clone(), armd::OperatorAuth::disabled());
                            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
                            let addr = listener.local_addr().unwrap();
                            let srv = tokio::spawn(async move {
                                let _ = axum::serve(listener, router).await;
                            });
                            let (mut ws, gen_id) = common::controller(addr).await;
                            let epoch = sc_save.sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
                            let reply = common::rpc(&mut ws, gen_id, epoch, "/api/v1/grasp/setup", save_patch).await;
                            srv.abort();
                            if reply["type"] == "command_reject" {
                                assert_eq!(reply["status"], json!(422), "{owner:?}/{name}: {reply}");
                                reply["code"].as_str().map(str::to_string)
                            } else {
                                None
                            }
                        };
                        sc_save.stop();
                        if save_code.as_deref() != expected_code {
                            failures.push(format!(
                                "{owner:?}/{name}: task save code={save_code:?} expected={expected_code:?}"
                            ));
                        }
                    } else {
                        let err = GraspSetup::default()
                            .patched_arm(&save_patch)
                            .expect_err("task save must reject contradictory task");
                        let api = armd::api::rest::ApiError::from(err);
                        assert_eq!(api.status.as_u16(), 422, "{owner:?}/{name}: {api:?}");
                        if api.code.as_deref() != expected_code {
                            failures.push(format!(
                                "{owner:?}/{name}: task save code={:?} expected={expected_code:?}",
                                api.code
                            ));
                        }
                    }
                    // Now boot a scene that loaded this legacy contradictory task (both Legacy
                    // and OWNER_EXECUTOR) and verify dry-run/live parity with zero switches.
                    let sc = Scene::start_dm(
                        owner,
                        json!({
                            "unload_depth": {
                                "planner": "adaptive",
                                "models": {"depth": null},
                                "requires": {"depth": "metric"}
                            }
                        }),
                        vec![],
                        [0.42, 0.0, 0.26],
                    )
                    .await;
                    let mut m = mode_with_models(Some("seg"), "segment", true);
                    m.models.as_mut().unwrap().resident.depth = Some("zd".into());
                    (sc, RecordingSource::ok(m), "unload_depth")
                }
                Row::DepthSlotWrongKind => {
                    // Non-null depth slot pointing at a detector model passes static save and is
                    // refused by shared runtime preflight before switching on both owners.
                    let sc = Scene::start_dm(
                        owner,
                        json!({
                            "bad_depth_kind": {
                                "planner": "adaptive",
                                "models": {"depth": "det"},
                                "requires": {"depth": "metric"}
                            }
                        }),
                        vec![],
                        [0.42, 0.0, 0.26],
                    )
                    .await;
                    let mut m = mode_with_models(Some("seg"), "segment", true);
                    m.models.as_mut().unwrap().resident.depth = Some("zd".into());
                    (sc, RecordingSource::ok(m), "bad_depth_kind")
                }
                Row::ConflictingDetectorKind => {
                    let sc = Scene::start_dm(
                        owner,
                        json!({
                            "bad_kind": {
                                "planner": "adaptive",
                                "models": {"detector": "det"},
                                "requires": {"model_kind": "segment"}
                            }
                        }),
                        vec![],
                        [0.42, 0.0, 0.26],
                    )
                    .await;
                    let m = mode_with_models(Some("seg"), "segment", false);
                    (sc, RecordingSource::ok(m), "bad_kind")
                }
                Row::ProviderOffline => {
                    let sc = Scene::start_dm(
                        owner,
                        json!({"ad_off": {"planner": "adaptive"}}),
                        vec![],
                        [0.42, 0.0, 0.26],
                    )
                    .await;
                    (sc, RecordingSource::unreachable(), "ad_off")
                }
                Row::InfeasibleGeometryAndUnmetReq => {
                    let sc = Scene::start_dm(
                        owner,
                        json!({
                            "geom_and_req": {
                                "planner": "adaptive",
                                "requires": {"depth": "metric"}
                            }
                        }),
                        vec![wall],
                        [0.30, 0.0, 0.26],
                    )
                    .await;
                    let m = mode_with_models(Some("seg"), "segment", false);
                    (sc, RecordingSource::ok(m), "geom_and_req")
                }
                Row::PlannerUnavailable5Dof => {
                    let sc = Scene::start_so101(owner, json!({"ad5": {"planner": "adaptive"}})).await;
                    let m = mode_with_models(Some("seg"), "segment", true);
                    (sc, RecordingSource::ok(m), "ad5")
                }
                Row::UnknownTask => {
                    let sc = Scene::start_dm(owner, json!({}), vec![], [0.42, 0.0, 0.26]).await;
                    let m = mode_with_models(Some("seg"), "segment", true);
                    (sc, RecordingSource::ok(m), "does_not_exist")
                }
                Row::AllGood => {
                    let sc = Scene::start_dm(
                        owner,
                        json!({
                            "ok_ad": {
                                "planner": "adaptive",
                                "requires": {"model_kind": "segment"}
                            }
                        }),
                        vec![],
                        [0.42, 0.0, 0.26],
                    )
                    .await;
                    let m = mode_with_models(Some("seg"), "segment", true);
                    (sc, RecordingSource::ok(m), "ok_ad")
                }
            };

            let mut req = match row {
                Row::PlannerUnavailable5Dof => json!({
                    "label": "cup",
                    "box_norm": [0.45, 0.45, 0.55, 0.55],
                    "frame_id": 1
                }),
                Row::InfeasibleGeometryAndUnmetReq => {
                    let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
                    sc.request(&poly, 0.035)
                }
                _ => {
                    let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
                    sc.request(&poly, 0.035)
                }
            };
            req["task"] = json!(task_name);
            let mut dry_req = req.clone();
            dry_req["dry_run"] = json!(true);

            // 1. Dry-run verdict (zero mutations).
            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_req).await.fields();
            let dry_code = dry["code"].as_str().map(str::to_string);
            assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0, "{owner:?}/{name}: dry-run switched models");

            // 2. Live pre-BeginMacro sequence (prepare -> plan -> preflight, no motion started).
            let live_res: Result<(), ArmError> = async {
                let pending = sc.prepare_live(&req).await?;
                let mut planned = grasp::plan(pending)?;
                grasp::preflight(&src, &mut planned).await?;
                Ok(())
            }
            .await;
            let live_code = live_res.err().map(|e| {
                let api = armd::api::rest::ApiError::from(e);
                api.code.unwrap_or(api.error)
            });

            if dry_code.as_deref() != live_code.as_deref() || dry_code.as_deref() != expected_code {
                failures.push(format!(
                    "{owner:?}/{name}: dry={dry_code:?} live={live_code:?} expected={expected_code:?} switches={}",
                    src.set_models_calls.load(Ordering::SeqCst)
                ));
            } else if must_not_switch && src.set_models_calls.load(Ordering::SeqCst) != 0 {
                failures.push(format!(
                    "{owner:?}/{name}: doomed task mutated provider models (switches={})",
                    src.set_models_calls.load(Ordering::SeqCst)
                ));
            }
            assert!(sc.sup.get_observation().await.action.is_none(), "{owner:?}/{name}: no motion started");
            sc.stop();
        }
    }
    assert!(failures.is_empty(), "parity mismatches:\n{}", failures.join("\n"));
}

#[test]
fn task_save_refuses_unloading_required_slot_with_task_unsupported() {
    let base = GraspSetup::default();
    for bad_task in [
        json!({"bad": {"models": {"depth": null}, "requires": {"depth": "metric"}}}),
        json!({"bad": {"models": {"depth": null}, "requires": {"depth": "any"}}}),
        json!({"bad": {"models": {"detector": null}, "requires": {"model_kind": "segment"}}}),
    ] {
        let err = base
            .patched_arm(&json!({"tasks": bad_task}))
            .expect_err("task unloading required slot must be refused at save");
        let api = armd::api::rest::ApiError::from(err);
        assert_eq!(api.status.as_u16(), 422, "{bad_task}: {api:?}");
        assert_eq!(api.code.as_deref(), Some(TASK_UNSUPPORTED), "{bad_task}: {api:?}");
    }
    // Unloading an unrelated slot remains valid.
    assert!(base
        .patched_arm(&json!({"tasks": {"ok": {"models": {"depth": null}, "requires": {"model_kind": "segment"}}}}))
        .is_ok());
}

/// Major 5: a persisted 1.6.3-style `grasp_setup.json` containing one contradictory task plus
/// unrelated settings and valid tasks loads cleanly; `GET /api/v1/grasp/setup` lists the invalid
/// task with its reason; only that task refuses `TASK_UNSUPPORTED` while other settings/tasks work.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn persisted_legacy_setup_with_contradictory_task_loads_and_refuses_only_that_task_both_owners() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("grasp_setup.json");
    std::fs::write(
        &path,
        json!({
            "table_z_m": 0.015,
            "grasp_height_m": 0.025,
            "tasks": {
                "bad_legacy": {
                    "models": {"depth": null},
                    "requires": {"depth": "metric"}
                },
                "ok_legacy": {
                    "requires": {"model_kind": "segment"}
                }
            }
        })
        .to_string(),
    )
    .unwrap();

    for owner in Owner::BOTH {
        let (cfg, base_setup) = mounted_dm();
        let (loaded, outcome) = grasp::load_setup_for_tool(&path, &base_setup, &cfg.active_tool);
        assert_eq!(outcome, grasp::LoadOutcome::Loaded, "{owner:?}: file must not be discarded");
        assert!((loaded.table_z_m - 0.015).abs() < 1e-9);
        assert!((loaded.grasp_height_m - 0.025).abs() < 1e-9);
        let invalid = loaded.invalid_tasks();
        assert_eq!(invalid.len(), 1, "{invalid:?}");
        assert!(invalid.contains_key("bad_legacy"));
        assert!(!invalid.contains_key("ok_legacy"));

        let q6 = solve_camera_down(&cfg, &loaded, [0.30, 0.0, 0.26]);
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q6[i] as f32 } else { 0.0 }).collect();
        let sc = Scene::start(owner, cfg, loaded, q7).await;

        // `GET /api/v1/grasp/setup` reports `invalid_tasks.bad_legacy` and keeps custom settings.
        let router = armd::create_router(sc.sup.clone(), armd::OperatorAuth::disabled());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let srv = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });
        let resp: Value = reqwest::get(format!("http://{addr}/api/v1/grasp/setup"))
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        srv.abort();
        assert!((resp["setup"]["table_z_m"].as_f64().unwrap() - 0.015).abs() < 1e-9, "{resp}");
        assert!(resp["invalid_tasks"]["bad_legacy"].as_str().is_some_and(|s| s.contains("models.depth")), "{resp}");
        assert!(resp["invalid_tasks"].get("ok_legacy").is_none(), "{resp}");

        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let src = RecordingSource::ok(mode_with_models(Some("seg"), "segment", true));

        // Contradictory task refuses TASK_UNSUPPORTED in both dry-run and live (0 provider calls).
        let mut bad_req = sc.request(&poly, 0.035);
        bad_req["task"] = json!("bad_legacy");
        let mut bad_dry = bad_req.clone();
        bad_dry["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&sc.sup, &src, &bad_dry).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["code"], json!(TASK_UNSUPPORTED));
        assert_eq!(dry["task_supported"], json!(false));
        let live_err = sc.prepare_live(&bad_req).await.err().expect("live prepare refuses");
        let api = armd::api::rest::ApiError::from(live_err);
        assert_eq!(api.status.as_u16(), 422);
        assert_eq!(api.code.as_deref(), Some(TASK_UNSUPPORTED));
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0);
        assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0);

        // Valid sibling task works in both dry-run and live preflight.
        let mut ok_req = sc.request(&poly, 0.035);
        ok_req["task"] = json!("ok_legacy");
        let mut ok_dry = ok_req.clone();
        ok_dry["dry_run"] = json!(true);
        let dry_ok = grasp::dry_run_task(&sc.sup, &src, &ok_dry).await.fields();
        assert_eq!(dry_ok["reachable"], json!(true), "{owner:?}: {dry_ok:?}");
        assert_eq!(dry_ok["task_supported"], json!(true));
        let pending = sc.prepare_live(&ok_req).await.unwrap();
        let mut planned = grasp::plan(pending).unwrap();
        grasp::preflight(&src, &mut planned).await.unwrap();

        sc.stop();
    }
}

/// Major 2 & Minor 1: task-free `strategy: "adaptive"` dry-run keeps 1.6.3 behavior and does not
/// probe the vision provider even when offline.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn strategy_only_adaptive_dry_run_skips_provider_when_offline_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({}), vec![], [0.42, 0.0, 0.26]).await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let offline = RecordingSource::unreachable();
        let mut req = sc.request(&poly, 0.035);
        req["strategy"] = json!("adaptive");
        req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&sc.sup, &offline, &req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{owner:?}: {dry:?}");
        assert!(dry["code"].is_null(), "{owner:?}: {dry:?}");
        assert!(!dry.contains_key("planner"), "{owner:?}: 1.6.3 strategy dry-run omits planner");
        assert_eq!(offline.mode_calls.load(Ordering::SeqCst), 0, "{owner:?}: must not probe provider");
        sc.stop();
    }
}

/// Major 1: projected `requires.depth: metric` uses catalogue `metric` and retained resident
/// `depth_metric` before switching; undeclared switched depth models emit
/// `requirement_unverified: "depth_metric"` instead of passing silently.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn projected_depth_metric_catalogue_retained_and_unverified_both_owners() {
    let make_mode = |resident_det: &str, resident_depth: Option<&str>, depth_metric: bool, catalogue: Value| {
        ModeInfo::parse(Some(&json!({
            "mode": "yolo",
            "available": {"yolo": true, "depth": resident_depth.is_some()},
            "model": {"kind": if resident_det == "seg" { "segment" } else { "detect" }},
            "depth_model": resident_depth.map(|n| json!({"name": n, "metric": depth_metric})),
            "models": {
                "generation": 2,
                "swap": {"state": "idle", "generation": 2},
                "resident": {"detector": resident_det, "depth": resident_depth},
                "catalogue": catalogue,
            },
            "ion": {"base_mb": 20.0, "used_mb": 30.0, "total_mb": 100.0, "reserve_mb": 8.0}
        })))
    };

    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "sw_rel": {"planner": "adaptive", "models": {"depth": "zd_rel"}, "requires": {"depth": "metric"}},
                "sw_met": {"planner": "adaptive", "models": {"depth": "zd_met"}, "requires": {"depth": "metric"}},
                "keep_rel": {"planner": "adaptive", "models": {"detector": "seg", "depth": "zd_rel"}, "requires": {"depth": "metric"}},
                "sw_unk": {"planner": "adaptive", "models": {"depth": "zd_unk"}, "requires": {"depth": "metric"}}
            }),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);

        // 1. Catalogue declares metric: false -> both dry-run and live refuse TASK_UNSUPPORTED with 0 switches.
        let cat_declared = json!([
            {"name": "det", "kind": "detect", "ion_mb": 8.0},
            {"name": "seg", "kind": "segment", "ion_mb": 12.0},
            {"name": "zd_rel", "kind": "depth", "ion_mb": 15.0, "metric": false},
            {"name": "zd_met", "kind": "depth", "ion_mb": 15.0, "metric": true}
        ]);
        let src1 = RecordingSource::ok(make_mode("seg", None, false, cat_declared.clone()));
        let mut req1 = sc.request(&poly, 0.035);
        req1["task"] = json!("sw_rel");
        let mut dry1 = req1.clone();
        dry1["dry_run"] = json!(true);
        let d1 = grasp::dry_run_task(&sc.sup, &src1, &dry1).await.fields();
        assert_eq!(d1["reachable"], json!(false), "{owner:?}: {d1:?}");
        assert_eq!(d1["code"], json!(TASK_UNSUPPORTED));
        let p1 = sc.prepare_live(&req1).await.unwrap();
        let mut pl1 = grasp::plan(p1).unwrap();
        let e1 = grasp::preflight(&src1, &mut pl1).await.expect_err("live refuses non-metric catalogue depth");
        assert_eq!(armd::api::rest::ApiError::from(e1).code.as_deref(), Some(TASK_UNSUPPORTED));
        assert_eq!(src1.set_models_calls.load(Ordering::SeqCst), 0, "{owner:?}: must not switch before refusing");

        // 2. Catalogue declares metric: true -> dry-run accepts without requirement_unverified; live switches and passes.
        let src2 = RecordingSource::ok(make_mode("seg", None, false, cat_declared));
        let mut req2 = sc.request(&poly, 0.035);
        req2["task"] = json!("sw_met");
        let mut dry2 = req2.clone();
        dry2["dry_run"] = json!(true);
        let d2 = grasp::dry_run_task(&sc.sup, &src2, &dry2).await.fields();
        assert_eq!(d2["reachable"], json!(true), "{owner:?}: {d2:?}");
        assert_eq!(d2["needs_model_switch"], json!(true));
        assert!(!d2.contains_key("requirement_unverified"), "{owner:?}: {d2:?}");
        let p2 = sc.prepare_live(&req2).await.unwrap();
        let mut pl2 = grasp::plan(p2).unwrap();
        grasp::preflight(&src2, &mut pl2).await.unwrap();
        assert_eq!(src2.set_models_calls.load(Ordering::SeqCst), 1);

        // 3. Switching detector while explicitly retaining resident non-metric depth (no catalogue metric) -> 0 switches.
        let cat_no_metric = json!([
            {"name": "det", "kind": "detect", "ion_mb": 8.0},
            {"name": "seg", "kind": "segment", "ion_mb": 12.0},
            {"name": "zd_rel", "kind": "depth", "ion_mb": 15.0},
            {"name": "zd_unk", "kind": "depth", "ion_mb": 15.0}
        ]);
        let src3 = RecordingSource::ok(make_mode("det", Some("zd_rel"), false, cat_no_metric.clone()));
        let mut req3 = sc.request(&poly, 0.035);
        req3["task"] = json!("keep_rel");
        let mut dry3 = req3.clone();
        dry3["dry_run"] = json!(true);
        let d3 = grasp::dry_run_task(&sc.sup, &src3, &dry3).await.fields();
        assert_eq!(d3["reachable"], json!(false), "{owner:?}: {d3:?}");
        assert_eq!(d3["code"], json!(TASK_UNSUPPORTED));
        let p3 = sc.prepare_live(&req3).await.unwrap();
        let mut pl3 = grasp::plan(p3).unwrap();
        let e3 = grasp::preflight(&src3, &mut pl3).await.expect_err("live refuses retained non-metric depth");
        assert_eq!(armd::api::rest::ApiError::from(e3).code.as_deref(), Some(TASK_UNSUPPORTED));
        assert_eq!(src3.set_models_calls.load(Ordering::SeqCst), 0);

        // 4. Undeclared non-resident depth model -> dry-run emits needs_model_switch + requirement_unverified: "depth_metric".
        let src4 = RecordingSource::ok(make_mode("seg", None, false, cat_no_metric));
        let mut req4 = sc.request(&poly, 0.035);
        req4["task"] = json!("sw_unk");
        req4["dry_run"] = json!(true);
        let d4 = grasp::dry_run_task(&sc.sup, &src4, &req4).await.fields();
        assert_eq!(d4["reachable"], json!(true), "{owner:?}: {d4:?}");
        assert_eq!(d4["task_supported"], json!(true));
        assert_eq!(d4["needs_model_switch"], json!(true));
        assert_eq!(d4["requirement_unverified"], json!("depth_metric"));
        assert_eq!(src4.set_models_calls.load(Ordering::SeqCst), 0);

        sc.stop();
    }
}

/// Major 3: top-down task with static requirements + offline provider returns DETECTION_UNAVAILABLE
/// (not `task_supported: true`) in dry-run on both owners.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn top_down_task_with_requirements_offline_provider_returns_detection_unavailable_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({"td_seg": {"requires": {"model_kind": "segment"}}}),
            vec![],
            [0.30, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let offline = RecordingSource::unreachable();
        let mut req = sc.request(&poly, 0.035);
        req["task"] = json!("td_seg");
        req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&sc.sup, &offline, &req).await.fields();
        assert_eq!(dry["reachable"], json!(false), "{owner:?}: {dry:?}");
        assert_eq!(dry["code"], json!("DETECTION_UNAVAILABLE"), "{owner:?}: {dry:?}");
        assert_eq!(dry["task_supported"], json!(false), "{owner:?}: {dry:?}");
        sc.stop();
    }
}

/// M1: dry-run and live both validate declared catalogue slot kind for every named `models` slot
/// even when `requires` is completely absent (zero provider switches).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn models_slot_catalogue_kind_mismatch_without_requires_refused_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({
                "bad_depth_slot": {"planner": "adaptive", "models": {"depth": "seg"}},
                "bad_det_slot": {"planner": "adaptive", "models": {"detector": "zd"}}
            }),
            vec![],
            [0.42, 0.0, 0.26],
        )
        .await;
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        for task in ["bad_depth_slot", "bad_det_slot"] {
            let src = RecordingSource::ok(mode_with_models(Some("det"), "detect", false));
            let mut req = sc.request(&poly, 0.035);
            req["task"] = json!(task);
            let mut dry_req = req.clone();
            dry_req["dry_run"] = json!(true);
            let dry = grasp::dry_run_task(&sc.sup, &src, &dry_req).await.fields();
            assert_eq!(dry["reachable"], json!(false), "{owner:?}/{task}: {dry:?}");
            assert_eq!(dry["code"], json!(TASK_UNSUPPORTED), "{owner:?}/{task}: {dry:?}");
            assert_eq!(dry["task_supported"], json!(false), "{owner:?}/{task}: {dry:?}");
            let pending = sc.prepare_live(&req).await.unwrap();
            let mut planned = grasp::plan(pending).unwrap();
            let err = grasp::preflight(&src, &mut planned).await.expect_err("live refuses slot mismatch");
            assert_eq!(armd::api::rest::ApiError::from(err).code.as_deref(), Some(TASK_UNSUPPORTED));
            assert_eq!(src.set_models_calls.load(Ordering::SeqCst), 0, "{owner:?}/{task}: 0 switches");
        }
        sc.stop();
    }
}

/// M4: task-free dry-run preserves 1.6.3 validation order (`strategy` checked first) and
/// unified snapshot-based adaptive refusal fields across both owners.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn task_free_dry_run_preserves_163_errors_and_validation_order_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({}), vec![], [0.42, 0.0, 0.26]).await;
        let src = RecordingSource::unreachable();
        // 1. Invalid strategy + missing label -> strategy error reported first on both owners.
        let bad_strat = grasp::dry_run_task(
            &sc.sup,
            &src,
            &json!({"strategy": "bogus", "dry_run": true}),
        )
        .await
        .fields();
        assert_eq!(bad_strat["reachable"], json!(false), "{owner:?}: {bad_strat:?}");
        assert_eq!(bad_strat["code"], json!("INVALID_COMMAND"));
        assert!(
            bad_strat["message"].as_str().is_some_and(|m| m.contains("strategy")),
            "{owner:?}: strategy must be validated before label: {bad_strat:?}"
        );
        assert!(!bad_strat.contains_key("planner"));
        sc.stop();

        // 2. Task-free adaptive missing label uses the unified snapshot refusal shape.
        let sc_l = Scene::start_dm(owner, json!({}), vec![], [0.42, 0.0, 0.26]).await;
        let miss_lbl = grasp::dry_run_task(
            &sc_l.sup,
            &src,
            &json!({"strategy": "adaptive", "dry_run": true}),
        )
        .await
        .fields();
        assert_eq!(miss_lbl["reachable"], json!(false), "{owner:?}: {miss_lbl:?}");
        assert_eq!(miss_lbl["code"], json!("INVALID_COMMAND"));
        assert_eq!(miss_lbl["failing_phase"], json!("request"));
        assert!(
            miss_lbl["best_refusal"]["message"]
                .as_str()
                .is_some_and(|m| !m.starts_with('[')),
            "{owner:?}: best_refusal.message keeps raw message without prefix: {miss_lbl:?}"
        );
        sc_l.stop();

        // 3. Task-free adaptive on 5-DOF uses the unified snapshot refusal shape.
        let sc5 = Scene::start_so101(owner, json!({})).await;
        let five = grasp::dry_run_task(
            &sc5.sup,
            &src,
            &json!({"label": "cup", "box_norm": [0.45, 0.45, 0.55, 0.55], "strategy": "adaptive", "dry_run": true}),
        )
        .await
        .fields();
        assert_eq!(five["reachable"], json!(false), "{owner:?}: {five:?}");
        assert_eq!(five["failing_phase"], json!("snapshot"));
        assert!(
            five["best_refusal"]["message"]
                .as_str()
                .is_some_and(|m| !m.starts_with('[')),
            "{owner:?}: best_refusal.message keeps raw message without prefix: {five:?}"
        );
        sc5.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_dry_run_and_live_planning_use_registered_backend_both_owners() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(
            owner,
            json!({"pick": {"planner":"ibvs"}}),
            vec![],
            [0.30, 0.0, 0.26],
        )
        .await;
        let src = RecordingSource::unreachable();
        for strategy in ["ibvs_mask", "ibvs"] {
            let body = json!({"point_norm":[0.5,0.5], "strategy":strategy});
            let dry = grasp::dry_run_task(&sc.sup, &src, &body).await.fields();
            assert_eq!(dry["reachable"], true, "{owner:?}: {dry:?}");
            assert_eq!(dry["planner"], "ibvs_mask");
            let mut task = body.clone();
            task["task"] = json!("pick");
            let planned = grasp::plan(sc.prepare_live(&task).await.unwrap()).unwrap();
            assert_eq!(planned.request.planner, Planner::Plugin("ibvs_mask"));
            assert_eq!(planned.request.planner_source, grasp::PlannerSource::Task);
            assert!(planned.jaw.is_none() && planned.adaptive.is_none());
        }
        // An upward-facing optical axis cannot intersect the table. Admission can
        // still validate the current pose and start closed-loop acquisition.
        let mut pending = sc
            .prepare_live(&json!({"point_norm":[0.5,0.5],"strategy":"ibvs"}))
            .await
            .unwrap();
        let end = pending.input.arm.fk(&pending.input.q0);
        let tcp = armd::motion::end_to_tcp(&end, &pending.input.tcp_offset);
        pending.input.cam.q_end_cam = Some(kinematics::r_to_quat(&kinematics::transpose(&end.r)));
        let planned = grasp::plan(pending).unwrap();
        assert_eq!(
            planned.target,
            [
                tcp.p[0],
                tcp.p[1],
                sc.setup.table_z_m + sc.setup.grasp_height_m
            ]
        );
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0);
        sc.stop();

        let so = Scene::start_so101(owner, json!({"pick":{"planner":"ibvs_mask"}})).await;
        for (selector, code) in [
            (json!({"strategy":"ibvs"}), "UNSUPPORTED"),
            (json!({"task":"pick"}), TASK_UNSUPPORTED),
        ] {
            let mut body = selector;
            body["point_norm"] = json!([0.5, 0.5]);
            let fields = grasp::dry_run_task(&so.sup, &src, &body).await.fields();
            assert_eq!(fields["reachable"], false);
            assert_eq!(fields["code"], code);
            assert!(fields["message"].as_str().unwrap().contains("ibvs_mask"));
        }
        so.stop();
    }
}

#[test]
fn point_selection_defaults_clip_at_edges_and_preserve_explicit_fields() {
    let parse = |body: Value| grasp::parse_grasp(&body, &GraspSetup::default());
    let mid = parse(json!({"point_norm":[0.5,0.5]})).unwrap();
    assert_eq!(mid.label, "object");
    assert_eq!(mid.box_norm, [0.47, 0.47, 0.53, 0.53]);
    let edge = parse(json!({"label":null,"box_norm":null,"point_norm":[0,1]})).unwrap();
    assert_eq!(edge.box_norm, [0.0, 0.97, 0.03, 1.0]);
    let both =
        parse(json!({"point_norm":[0,1],"label":"cup","box_norm":[0.1,0.2,0.3,0.4]})).unwrap();
    assert_eq!(
        (both.label.as_str(), both.box_norm, both.point_norm),
        ("cup", [0.1, 0.2, 0.3, 0.4], None)
    );
    for bad in [
        json!([0.5]),
        json!([0, 1.01]),
        json!(["1", 0]),
        json!([true, 1]),
        json!([0, 0, 0]),
    ] {
        assert!(parse(json!({"point_norm":bad,"label":"cup","box_norm":[0,0,1,1]})).is_err());
    }
    assert!(parse(json!({"box_norm":[0,0,1,1]})).is_err());
    assert!(parse(json!({"label":"cup"})).is_err());
}
