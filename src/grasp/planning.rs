use std::sync::Arc;

use serde_json::Value;

use crate::api::rest::ApiError;
use crate::kinematics::{self, Mat3, Pose, Vec3};
use crate::motion::{self, GoalFrame, MotionError, PlanInput};
use crate::supervisor::{ArmError, ArmSupervisor};

use super::backend::{body_requests_adaptive, check_availability, parse_explicit_strategy};
use super::{
    box_centre, camera_down_mode, camera_down_pose, check_static_task_requirements, look_down,
    refuse_calibrated_request, run_preflight, CamModel, DetectionSource, GraspSetup,
    HeightProbeMode, ModeInfo, Planner, PlannerSource, PreflightMode, PreflightSpec, TaskModels,
    TaskRequires,
};

// ---- request ----

#[derive(Debug, Clone, PartialEq)]
pub struct GraspRequest {
    pub label: String,
    pub box_norm: [f64; 4],
    pub frame_id: Option<u64>,
    pub close_torque_nm: Option<f32>,
    /// Effective setup: base, then the task's overrides, then the request's (no `tasks`).
    pub setup: GraspSetup,
    pub tag: Option<String>,
    /// Name of the task in `GraspSetup.tasks`, when the request named one.
    pub task: Option<String>,
    /// The task's perception requirements (empty without a task).
    pub requires: TaskRequires,
    /// The task's model switch (None without a task or when it names no models).
    pub models: Option<TaskModels>,
    /// Resolved grasp planner backend (`top_down` or `adaptive`).
    pub planner: Planner,
    /// Where [`Self::planner`] came from (default, request `strategy` alias, or task `planner`).
    pub planner_source: PlannerSource,
    /// Request field `approach` for the final descent (src/backlash.rs, `grasp_final`).
    pub approach: crate::backlash::Request,
    /// Optional server-issued `measurement_ref` from `/api/v1/action/measure_multiview`.
    pub measurement_ref: Option<String>,
}

/// Body of `/api/v1/action/grasp`: `{label, box_norm, frame_id?, ts_ms?, task?, overrides?, tag?, close_torque_nm?}`.
/// The setup is `base`, then the overrides of `task`, then `overrides`.
pub fn parse_grasp(body: &Value, base: &GraspSetup) -> Result<GraspRequest, MotionError> {
    let bad = |m: &str| MotionError::InvalidCommand(m.to_string());
    let label = body.get("label").and_then(Value::as_str).filter(|l| !l.is_empty() && l.len() <= 64)
        .ok_or_else(|| bad("label must be a non-empty string of at most 64 bytes"))?.to_string();
    let b = body.get("box_norm").and_then(Value::as_array).filter(|b| b.len() == 4)
        .ok_or_else(|| bad("box_norm must be [x0, y0, x1, y1] in [0, 1]"))?;
    let mut box_norm = [0.0; 4];
    for (o, v) in box_norm.iter_mut().zip(b) {
        *o = v.as_f64().filter(|x| (0.0..=1.0).contains(x)).ok_or_else(|| bad("box_norm must be [x0, y0, x1, y1] in [0, 1]"))?;
    }
    if box_norm[2] <= box_norm[0] || box_norm[3] <= box_norm[1] { return Err(bad("box_norm needs x0 < x1 and y0 < y1")); }
    let frame_id = match body.get("frame_id") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_u64().ok_or_else(|| bad("frame_id must be a non-negative integer"))?),
    };
    if body.get("ts_ms").is_some_and(|v| !v.is_null() && !v.is_number()) { return Err(bad("ts_ms must be a number")); }
    let task = match body.get("task") {
        None | Some(Value::Null) => None,
        Some(Value::String(s)) => Some(s.clone()),
        _ => return Err(bad("task must be a string")),
    };
    let mut setup = base.without_tasks();
    let mut requires = TaskRequires::default();
    let mut models = None;
    let mut task_planner = None;
    if let Some(name) = &task {
        let t = base.tasks.get(name).ok_or_else(|| bad(&format!("unknown grasp task: {name}")))?;
        setup = setup.patched_request(&Value::Object(t.overrides.clone()))
            .map_err(|e| MotionError::InvalidCommand(format!("grasp task {name}: {e}")))?;
        requires = t.requires;
        models = t.models.clone();
        task_planner = t.planner;
    }
    let resolved = Planner::resolve(body, task.as_deref(), task_planner)?;
    match body.get("overrides") {
        None | Some(Value::Null) => {}
        Some(o) => setup = setup.patched_request(o).map_err(MotionError::InvalidCommand)?,
    }
    let tag = match body.get("tag") {
        None | Some(Value::Null) => None,
        Some(Value::String(s)) if s.len() <= 64 => Some(s.clone()),
        _ => return Err(bad("tag must be a string of at most 64 bytes")),
    };
    let approach = crate::backlash::parse_request(body)?;
    let measurement_ref = super::multiview::parse_measurement_ref(body)?;
    let close_torque_nm = match body.get("close_torque_nm") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_f64().map(|n| n as f32).filter(|n| n.is_finite() && *n > 0.0)
            .ok_or_else(|| bad("close_torque_nm must be a positive finite number"))?),
    };
    Ok(GraspRequest {
        label,
        close_torque_nm,
        box_norm,
        frame_id,
        setup,
        tag,
        task,
        requires,
        models,
        planner: resolved.planner,
        planner_source: resolved.source,
        approach,
        measurement_ref,
    })
}

/// Adaptive grasp preparation state captured under the owner snapshot (`strategy: "adaptive"`).
pub struct PendingAdaptive {
    pub snapshot: crate::grasp_select::Snapshot,
    pub start_positions: Vec<f32>,
    pub revisions: crate::grasp_select::AdaptiveRevisions,
    pub gripper_policy: crate::model::GripperPolicy,
    pub gripper_limit: crate::model::JointLimit,
    pub close_speed_limit: Option<f32>,
    pub has_gravity_model: bool,
}

/// Adaptive grasp planned state (`strategy: "adaptive"`) carrying the single authoritative
/// [`crate::grasp_select::AdaptiveRoute`], start positions, and captured revisions.
pub struct PlannedAdaptive {
    pub route: crate::grasp_select::AdaptiveRoute,
    pub start_positions: Vec<f32>,
    pub revisions: crate::grasp_select::AdaptiveRevisions,
    pub expected_generation: Option<u64>,
}

/// Insert `grasp_selection` nested under `details.grasp_selection` inside a synchronous planning
/// refusal's `ArmError::Detailed` map (flattened identically by REST `ApiErrorResponse` and WS
/// `rejection()`).
fn insert_grasp_selection_detail(
    map: &mut serde_json::Map<String, Value>,
    summary_json: Value,
) {
    let entry = map
        .entry("details")
        .or_insert_with(|| serde_json::json!({}));
    if let Some(d) = entry.as_object_mut() {
        d.insert("grasp_selection".into(), summary_json);
    } else {
        *entry = serde_json::json!({ "grasp_selection": summary_json });
    }
}

/// A request checked under the lock, ready to be planned outside it.
pub struct PendingGrasp {
    pub input: PlanInput,
    /// Boxed: the setup makes the request large.
    pub request: Box<GraspRequest>,
    pub open_rad: f32,
    pub physical_contact_end_m: Option<[f64; 3]>,
    /// Populated only when `strategy: "adaptive"` is requested (`None` for legacy).
    pub adaptive: Option<Box<PendingAdaptive>>,
    /// Legacy requests: the same snapshot state, for the shared admission of the top-down
    /// candidate ([`crate::grasp_select::admission::plan_legacy_top_down`]).
    pub shared: Option<Box<PendingAdaptive>>,
    /// Active tool is a vacuum suction end-effector (`active_tool.kind == "suction"`).
    pub suction: bool,
    /// Unconditional fresh-target verification gate for any request carrying `measurement_ref`
    /// (preserved across quality-gate and geometry-disagreement fallbacks).
    pub fresh_target_gate: Option<super::multiview::FreshTargetGate>,
    /// Correlation metadata for adaptive route-selection logs.
    pub log_ctx: crate::grasp_select::SelectionLogContext,
}

/// Resolve the runtime [`GraspSetup`] directly from an [`ArmConfig`] for a suction tool
/// (`active_tool.kind == "suction"`), whose `gripper_policy` is `None` so `env.grasp_setup` is
/// gated off when tool I/O is disabled in 1.6.7. Every suction entry point still fails closed via
/// [`check_suction_tool_io_ready`] before planning or motion when tool I/O is unavailable.
pub(crate) fn suction_grasp_setup_from_config(config: &crate::ArmConfig) -> Option<GraspSetup> {
    if config.active_tool.kind != "suction"
        || !config.has_cartesian_with_gripper()
        || config.kinematics.is_none()
    {
        return None;
    }
    let mut s = config.grasp.clone()?;
    s.camera_tilt_deg = f64::from(config.camera_mount.tilt_deg);
    Some(s)
}

/// Fail-closed check ensuring a suction tool has an attached and `ready` external tool I/O runtime.
pub fn check_suction_tool_io_ready(supervisor: &ArmSupervisor) -> Result<(), ArmError> {
    let Some(rt) = supervisor.tool_io() else {
        return Err(ArmError::Rejected {
            status: 503,
            code: "TOOL_IO_NOT_READY".into(),
            message: "Suction tool I/O runtime is not attached (--tool-url required)".into(),
        });
    };
    let obs = rt.observation();
    if obs.link != "ready" {
        return Err(ArmError::Rejected {
            status: 503,
            code: "TOOL_IO_NOT_READY".into(),
            message: format!("Suction tool I/O is not ready (link={})", obs.link),
        });
    }
    Ok(())
}

impl PendingGrasp {
    /// Attach a cooperative cancellation flag (e.g. WS connection close) to the planning snapshot.
    pub fn set_cancel(&mut self, cancel: Arc<std::sync::atomic::AtomicBool>) {
        if let Some(pa) = &mut self.adaptive {
            pa.snapshot.budget.cancel = Some(cancel.clone());
        }
        if let Some(sh) = &mut self.shared {
            sh.snapshot.budget.cancel = Some(cancel);
        }
    }

    /// Attach the caller's request id for correlating adaptive route-selection logs.
    pub fn set_request_id(&mut self, request_id: u64) {
        self.log_ctx.request_id = Some(Value::from(request_id));
    }

    /// Attach both cancellation flag and wire/admission/connection log context in one call.
    pub fn set_ws_request_context(
        &mut self,
        cancel: Arc<std::sync::atomic::AtomicBool>,
        wire_request_id: &Value,
        admission_request_id: u64,
        connection_id: u64,
    ) {
        self.set_cancel(cancel);
        self.log_ctx.request_id = (!wire_request_id.is_null()).then(|| wire_request_id.clone());
        self.log_ctx.admission_request_id = Some(admission_request_id);
        self.log_ctx.connection_id = Some(connection_id);
    }

    /// Attach cancellation flag and a numeric request id (convenience wrapper).
    pub fn set_request_context(&mut self, cancel: Arc<std::sync::atomic::AtomicBool>, request_id: u64) {
        self.set_cancel(cancel);
        self.set_request_id(request_id);
    }
}

/// A grasp whose coarse approach (legacy) or whole adaptive route was found reachable.
pub struct PlannedGrasp {
    pub input: PlanInput,
    pub request: GraspRequest,
    /// Estimated target on the grasp plane (base frame).
    pub target: Vec3,
    pub approach_duration: f64,
    /// Camera-down acquisition ([`camera_down_mode`]).
    pub camera_down: bool,
    /// Estimated duration of the camera-down → tool-vertical move (0 without camera-down).
    pub transition_duration: f64,
    pub tool_tilt_deg: f64,
    /// The provider's mode read by [`crate::grasp::preflight`] (a task with requirements or adaptive grasp);
    /// the orchestrator reads it itself when None.
    pub mode: Option<Result<ModeInfo, String>>,
    /// Populated only when `strategy: "adaptive"` is requested (`None` for legacy).
    pub adaptive: Option<Box<PlannedAdaptive>>,
    /// Legacy: the admitted jaw fit (re-checked on the live measured width).
    pub jaw: Option<crate::grasp_select::admission::JawAdmission>,
    /// Active tool is a vacuum suction end-effector (`active_tool.kind == "suction"`).
    pub suction: bool,
    /// Validated multiview measurement evidence applied to this grasp (None on single-view or
    /// fallback).
    pub multiview: Option<crate::grasp_select::MultiviewEvidence>,
    /// Where the target geometry came from (`"multiview"` or `"single_view"`).
    pub evidence_from: &'static str,
    /// Why a supplied `measurement_ref` fell back to single-view evidence, if it did.
    pub multiview_fallback_reason: Option<String>,
    /// Unconditional fresh-target verification gate for any request carrying `measurement_ref`.
    pub fresh_target_gate: Option<super::multiview::FreshTargetGate>,
    /// Set to `true` once [`super::multiview::verify_fresh_target`] passed in `preflight`.
    pub fresh_target_verified: bool,
    /// Pre-serialized `{"grasp_selection": ...}` measurement payload built off-lock at selection
    /// time for adaptive `TopDown` and `Chord` winners; moved into `ActionStatus.measurement` at
    /// synchronous admission without building JSON under any lock.
    pub selection_measurement: Option<Value>,
}

fn adaptive_prep_err(phase: &'static str, err: ArmError) -> ArmError {
    if matches!(err, ArmError::Detailed { .. }) {
        return err;
    }
    let api = ApiError::from(err);
    let status = api.status.as_u16();
    let code = api.code.unwrap_or(api.error);
    let raw_msg = api.message;
    let msg = if raw_msg.starts_with(&format!("[{phase}]")) {
        raw_msg.clone()
    } else {
        format!("[{phase}] {raw_msg}")
    };
    let refusal = crate::grasp_select::BestRefusal {
        candidate_id: None,
        phase: phase.to_string(),
        code: code.clone(),
        message: raw_msg,
        value: None,
        bound: None,
    };
    ArmError::Detailed {
        status,
        code,
        message: msg,
        details: Box::new(serde_json::json!({
            "failing_phase": phase,
            "outcome": "infeasible",
            "best_refusal": refusal.to_json(),
        })),
    }
}

/// [`adaptive_prep_err`] for failures after the request parsed with `planner == Adaptive`:
/// tags `details.adaptive_planner = true` (and `details.planner = "adaptive"` only when
/// task-sourced) so dry-run preserves adaptive error formatting without altering 1.6.3 replies
/// for requests without an explicit task planner.
fn adaptive_planner_err(phase: &'static str, source: PlannerSource, err: ArmError) -> ArmError {
    let mut wrapped = adaptive_prep_err(phase, err);
    if let ArmError::Detailed { details, .. } = &mut wrapped {
        if let Some(obj) = details.as_object_mut() {
            obj.insert("adaptive_planner".to_string(), serde_json::json!(true));
            if source == PlannerSource::Task {
                obj.entry("planner".to_string())
                    .or_insert_with(|| serde_json::json!(Planner::Adaptive.name()));
            }
        }
    }
    wrapped
}

/// Attach resolved multiview evidence (or fallback reason) to `pending`'s planning snapshot.
fn attach_multiview_resolution(
    pending: &mut PendingGrasp,
    res: crate::grasp_select::MultiviewResolution,
) {
    let (mv, reason) = match res {
        crate::grasp_select::MultiviewResolution::None => return,
        crate::grasp_select::MultiviewResolution::Applied(ev) => (Some(*ev), None),
        crate::grasp_select::MultiviewResolution::Fallback { reason } => (None, Some(reason)),
    };
    if let Some(pa) = pending.adaptive.as_mut() {
        pa.snapshot.multiview = mv.clone();
        pa.snapshot.multiview_fallback_reason = reason.clone();
        pa.snapshot.id = crate::grasp_select::snapshot::snapshot_id(&pa.snapshot);
    }
    if let Some(sh) = pending.shared.as_mut() {
        sh.snapshot.multiview = mv;
        sh.snapshot.multiview_fallback_reason = reason;
        sh.snapshot.id = crate::grasp_select::snapshot::snapshot_id(&sh.snapshot);
    }
}

fn binding_ctx_from_env(
    env: &crate::rt_core::requests::actions::ActionPrepEnv,
    owner: &crate::rt_core::publish::PublishedOwnerMeta,
    measured_positions: &[f32],
    pending: &PendingGrasp,
    epoch: u64,
    explicit_lease_gen: Option<u64>,
) -> super::multiview::BindingContext {
    let cam = CamModel::assumed(&pending.input.arm, &pending.request.setup, &pending.input.cam);
    let pose_end = pending.input.arm.fk(&pending.input.q0);
    let lease_generation = explicit_lease_gen.or_else(|| {
        (owner.authority.lease_generation != 0).then_some(owner.authority.lease_generation)
    });
    super::multiview::BindingContext {
        boot_id: owner.boot.0,
        epoch,
        lease_generation,
        workspace_revision: env.workspace_revision,
        calibration_revision: env.calibration_revision,
        poses_revision: env.poses_revision,
        grasp_setup_revision: env.grasp_setup_revision,
        gripper_calib_revision: env.gripper_calib_revision,
        power_budget_revision: env.power_budget_revision,
        arm_joints: measured_positions.to_vec(),
        arm_dof: env.config.arm_dof(),
        pose_end,
        cam,
    }
}

fn resolve_pending_multiview(
    store: Option<&crate::measure_multiview::MultiviewEvidenceStore>,
    pending: &mut PendingGrasp,
    ctx: &super::multiview::BindingContext,
) -> Result<(), ArmError> {
    let Some(ref_id) = pending.request.measurement_ref.as_deref() else {
        return Ok(());
    };
    let Some(store) = store else {
        return Err(MotionError::Unsupported(
            "measurement_ref requires a supervisor multiview evidence store".into(),
        )
        .into());
    };
    let (res, gate) = super::multiview::resolve(store, Some(ref_id), &pending.request, ctx)?;
    pending.fresh_target_gate = gate;
    attach_multiview_resolution(pending, res);
    Ok(())
}

/// [`shared_env`] from a published environment (0 `SupervisorLock`).
fn shared_env(
    env: &crate::rt_core::requests::actions::ActionPrepEnv,
    commanded_positions: &[f32],
    pending: &PendingGrasp,
    body: &Value,
    strict: bool,
) -> Result<Box<PendingAdaptive>, ArmError> {
    let unsupported = |m: &str| ArmError::from(MotionError::Unsupported(m.into()));
    let snapshot = crate::grasp_select::snapshot::capture_from_env_mode(env, pending, body, strict)?;
    let g_idx = env.config.gripper_index().ok_or_else(|| unsupported("Grasp needs a gripper joint"))?;
    let gripper_policy = env.config.gripper_policy.clone().ok_or_else(|| unsupported("Grasp needs a gripper policy"))?;
    let gripper_limit = env.config.limits.get(g_idx).cloned().ok_or_else(|| unsupported("Grasp needs a gripper joint limit"))?;
    Ok(Box::new(PendingAdaptive {
        snapshot,
        start_positions: commanded_positions.to_vec(),
        revisions: crate::grasp_select::AdaptiveRevisions {
            workspace_revision: env.workspace_revision,
            calibration_revision: env.calibration_revision,
            grasp_setup_revision: env.grasp_setup_revision,
            gripper_calib_revision: env.gripper_calib_revision,
            power_budget_revision: env.power_budget_revision,
        },
        gripper_policy,
        gripper_limit,
        close_speed_limit: env.gripper_close_speed_limit,
        has_gravity_model: env.config.gravity_model.is_some(),
    }))
}

fn prepare_from_env_parts(
    env: &crate::rt_core::requests::actions::ActionPrepEnv,
    commanded_positions: &[f32],
    plan_input: impl FnOnce() -> Result<PlanInput, ArmError>,
    body: &Value,
) -> Result<PendingGrasp, ArmError> {
    let req_adaptive = body_requests_adaptive(body);
    let wrap = |phase: &'static str, e: ArmError| {
        if req_adaptive {
            adaptive_prep_err(phase, e)
        } else {
            e
        }
    };
    if !body.is_object() {
        return Err(wrap("request", MotionError::InvalidCommand("Command body must be an object".into()).into()));
    }
    if env.config.active_tool.commissioning_required {
        return Err(wrap(
            "request",
            crate::safety::SafetyError::CommissioningRequired(
                "grasp (blocked while active tool requires commissioning; use jog/move_to/move_relative/gripper at speed_scale <= 0.2)".into(),
            )
            .into(),
        ));
    }
    let is_suction = env.config.active_tool.kind == "suction";
    let Some(base) = env
        .grasp_setup
        .clone()
        .or_else(|| suction_grasp_setup_from_config(&env.config))
    else {
        return Err(wrap(
            "snapshot",
            MotionError::Unsupported(
                "Grasp needs a profile with kinematics, a gripper policy (or suction tool) and a grasp setup".into(),
            )
            .into(),
        ));
    };
    if env.camera_calibrated {
        refuse_calibrated_request(&base, body).map_err(|e| wrap("request", e.into()))?;
    }
    let open_rad = if is_suction {
        0.0
    } else {
        let Some(policy) = env.config.gripper_policy.clone() else {
            return Err(wrap("snapshot", MotionError::Unsupported("Grasp needs a gripper policy".into()).into()));
        };
        policy.open_rad
    };
    let request = parse_grasp(body, &base).map_err(|e| wrap("request", e.into()))?;
    let adaptive = request.planner == Planner::Adaptive;
    let source = request.planner_source;
    check_availability(&request, &env.config).map_err(|e| if adaptive { adaptive_planner_err("snapshot", source, e) } else { e })?;
    if request.close_torque_nm.is_some() {
        let policy = env.config.gripper_policy.as_ref()
            .filter(|_| env.config.active_tool.kind == "gripper")
            .ok_or_else(|| MotionError::Unsupported("close_torque_nm requires a gripper tool".into()))?;
        policy.validate_close_torque_override(request.close_torque_nm)
            .map_err(|why| MotionError::InvalidCommand(why.into()))?;
    }
    check_static_task_requirements(&request)?;
    let input = plan_input().map_err(|e| if adaptive { adaptive_planner_err("request", source, e) } else { e })?;
    let mut pending = PendingGrasp {
        input,
        request: Box::new(request),
        open_rad,
        physical_contact_end_m: env.config.effective_physical_contact_end_m(),
        adaptive: None,
        shared: None,
        suction: is_suction,
        fresh_target_gate: None,
        log_ctx: crate::grasp_select::SelectionLogContext::default(),
    };
    if is_suction {
        if adaptive {
            return Err(adaptive_planner_err(
                "request",
                source,
                MotionError::Unsupported(
                    "Adaptive grasp strategy is not supported for suction tools; use top-down legacy strategy".into(),
                )
                .into(),
            ));
        }
        return Ok(pending);
    }
    let state = shared_env(env, commanded_positions, &pending, body, adaptive);
    if adaptive {
        pending.adaptive = Some(state.map_err(|e| adaptive_planner_err("snapshot", source, e))?);
    } else {
        pending.shared = Some(state?);
    }
    Ok(pending)
}

/// Prepare a `grasp` action from a published [`ActionSnapshot`] (0 `SupervisorLock` on
/// `OWNER_EXECUTOR`) for both `top_down` and `adaptive` planners.
pub fn prepare_from_snapshot(
    snap: &crate::rt_core::requests::actions::ActionSnapshot,
    body: &Value,
    epoch: u64,
) -> Result<PendingGrasp, ArmError> {
    prepare_from_snapshot_inner(snap, None, body, epoch)
}

/// [`prepare_from_snapshot`] resolving an optional `measurement_ref` against `store`.
pub fn prepare_from_snapshot_with_evidence(
    snap: &crate::rt_core::requests::actions::ActionSnapshot,
    store: &crate::measure_multiview::MultiviewEvidenceStore,
    body: &Value,
    epoch: u64,
) -> Result<PendingGrasp, ArmError> {
    prepare_from_snapshot_inner(snap, Some(store), body, epoch)
}

fn prepare_from_snapshot_inner(
    snap: &crate::rt_core::requests::actions::ActionSnapshot,
    store: Option<&crate::measure_multiview::MultiviewEvidenceStore>,
    body: &Value,
    epoch: u64,
) -> Result<PendingGrasp, ArmError> {
    if !body.is_object() {
        return Err(MotionError::InvalidCommand("Command body must be an object".into()).into());
    }
    let _ = parse_explicit_strategy(body)?;
    if epoch != snap.owner.authority.epoch {
        return Err(crate::safety::SafetyError::EpochMismatch {
            expected: snap.owner.authority.epoch,
            received: epoch,
        }
        .into());
    }
    let mut pending = prepare_from_env_parts(
        &snap.env,
        &snap.commanded_positions,
        || snap.plan_input_in(GoalFrame::EndLink),
        body,
    )?;
    pending.log_ctx.admission_request_id = Some(snap.stamp.admission.request_id);
    pending.log_ctx.connection_id = Some(snap.stamp.admission.connection_id);
    let adaptive = pending.request.planner == Planner::Adaptive;
    let source = pending.request.planner_source;
    let ctx = binding_ctx_from_env(
        &snap.env,
        &snap.owner,
        &snap.measured_positions,
        &pending,
        epoch,
        Some(snap.stamp.admission.lease_gen),
    );
    if let Err(e) = resolve_pending_multiview(store, &mut pending, &ctx) {
        return Err(if adaptive { adaptive_planner_err("evidence", source, e) } else { e });
    }
    Ok(pending)
}

/// Lease-free read-only preparation from a [`crate::rt_core::requests::actions::ReadOnlySnapshot`]
/// (0 `SupervisorLock` on `OWNER_EXECUTOR`, used by `dry_run_plan`).
fn prepare_from_read_only(
    ro: &crate::rt_core::requests::actions::ReadOnlySnapshot,
    store: &crate::measure_multiview::MultiviewEvidenceStore,
    body: &Value,
) -> Result<PendingGrasp, ArmError> {
    let mut pending = prepare_from_env_parts(
        &ro.env,
        &ro.commanded_positions,
        || ro.plan_input_in(GoalFrame::EndLink),
        body,
    )?;
    let adaptive = pending.request.planner == Planner::Adaptive;
    let source = pending.request.planner_source;
    let ctx = binding_ctx_from_env(
        &ro.env,
        &ro.owner,
        &ro.measured_positions,
        &pending,
        ro.owner.authority.epoch,
        None,
    );
    if let Err(e) = resolve_pending_multiview(Some(store), &mut pending, &ctx) {
        return Err(if adaptive { adaptive_planner_err("evidence", source, e) } else { e });
    }
    Ok(pending)
}

/// TCP height of the grasp plane (where box centres are assumed to lie).
pub(super) fn grasp_plane(setup: &GraspSetup) -> f64 { setup.table_z_m + setup.grasp_height_m }

/// Look-down approach pose above `target`.
pub(super) fn approach_pose(r_now: &Mat3, target: &Vec3, setup: &GraspSetup) -> Pose {
    Pose::new(look_down(r_now), [target[0], target[1], setup.table_z_m + setup.approach_height_m])
}

/// Sole constructor of a top-down [`PlannedGrasp`] (`adaptive: None, jaw: Some`), shared by
/// `strategy: "legacy"` and `strategy: "adaptive"` when [`crate::grasp_select::SelectedRoute::TopDown`]
/// is selected so both dispatch identically through the legacy orchestrator.
pub fn planned_top_down(
    input: PlanInput,
    request: GraspRequest,
    tr: crate::grasp_select::admission::TopDownRoute,
) -> PlannedGrasp {
    PlannedGrasp {
        input,
        request,
        target: tr.td.target,
        approach_duration: tr.approach_duration,
        camera_down: tr.td.camera_down,
        transition_duration: tr.transition_duration,
        tool_tilt_deg: tr.tool_tilt_deg,
        mode: None,
        adaptive: None,
        jaw: Some(tr.jaw),
        suction: false,
        multiview: None,
        evidence_from: "single_view",
        multiview_fallback_reason: None,
        fresh_target_gate: None,
        fresh_target_verified: false,
        selection_measurement: None,
    }
}

fn snapshot_multiview_outcome(
    s: &crate::grasp_select::Snapshot,
) -> (Option<crate::grasp_select::MultiviewEvidence>, &'static str, Option<String>) {
    match crate::grasp_select::snapshot::target(s) {
        Ok(t) if t.evidence_from == "multiview" => (s.multiview.clone(), "multiview", None),
        Ok(t) => (None, "single_view", t.multiview_fallback_reason),
        Err(_) => (None, "single_view", s.multiview_fallback_reason.clone()),
    }
}

/// Top-down planner for vacuum suction end-effectors (`active_tool.kind == "suction"`).
///
/// Enforces:
/// - `suction_full_envelope` (including both compliant cup lips) on `Approach` and `Transition`
///   against `table_z_m + TABLE_CLEARANCE_M` and unmodified `floor_z_m`;
/// - `suction_rigid_envelope` + compliant lip `floor_z_m - max_bellows_overtravel_m` split
///   on nominal vertical `Descend` down to `suction_descend_z_goal(table_z_m, grasp_height_m)`.
fn plan_suction_top_down(
    input: PlanInput,
    request: GraspRequest,
    physical_contact_end_m: Option<[f64; 3]>,
) -> Result<PlannedGrasp, ArmError> {
    use super::suction::{
        check_suction_lip_workspace, split_workspace_for_suction_descend,
        suction_compliant_descent, suction_descend_z_goal, suction_full_envelope,
        suction_rigid_envelope,
    };
    let s = &request.setup;
    let spec = s.suction_spec();
    let cam = CamModel::assumed(&input.arm, s, &input.cam);
    let base_env = super::envelope_with_contact(input.ws.as_ref(), &input.cam, &cam.rec, physical_contact_end_m);
    let full_env = suction_full_envelope(&base_env, &input.tcp_offset, &spec);
    let rigid_env = suction_rigid_envelope(&base_env, &input.tcp_offset, &spec);
    let table_bound = s.table_z_m + super::TABLE_CLEARANCE_M;

    let td = top_down_pose(&input, s, &cam, &full_env, &request.box_norm)?;
    let approach_speed = motion::Speed {
        linear: s.approach_speed_mps,
        angular: motion::DEFAULT_ANGULAR_RPS,
    };
    let mut approach_input = input.clone();
    approach_input.goal_frame = if td.camera_down {
        GoalFrame::EndLink
    } else {
        GoalFrame::Tcp
    };
    let yaw_free = input.arm.arm_dof() == 5;
    let approach_path = motion::plan_cartesian_ex(&approach_input, td.goal, approach_speed, yaw_free)?;
    crate::backlash::check_table_clear(
        &input.arm,
        &full_env,
        table_bound,
        approach_path.q.iter().map(|q| q.as_slice()),
    )
    .map_err(|v| ArmError::from(v.into_motion_error()))?;

    let mut cur = input.clone();
    cur.goal_frame = GoalFrame::Tcp;
    let last_app = approach_path.last();
    cur.q0 = std::array::from_fn(|i| f64::from(last_app[i]));

    let transition_duration = if td.camera_down {
        let tr_path = motion::plan_cartesian_ex(&cur, td.tool, approach_speed, yaw_free)?;
        crate::backlash::check_table_clear(
            &input.arm,
            &full_env,
            table_bound,
            tr_path.q.iter().map(|q| q.as_slice()),
        )
        .map_err(|v| ArmError::from(v.into_motion_error()))?;
        let last_tr = tr_path.last();
        cur.q0 = std::array::from_fn(|i| f64::from(last_tr[i]));
        tr_path.duration
    } else {
        0.0
    };

    // Nominal vertical descent verification (rigid points keep floor_z_m and table_z_m + 5 mm;
    // compliant lips may compress down to floor_z_m - max_bellows_overtravel_m).
    let z_nom = suction_descend_z_goal(s.table_z_m, s.grasp_height_m, &spec);
    let descend_goal = Pose::new(td.tool.r, [td.target[0], td.target[1], z_nom]);
    let descend_speed = motion::Speed {
        linear: s.descend_speed_mps,
        angular: motion::DEFAULT_ANGULAR_RPS,
    };
    let compliant = suction_compliant_descent(input.tcp_offset, physical_contact_end_m, &spec);
    let ws_lip = if let Some(ref ws) = cur.ws {
        let (ws_rigid, ws_lip) =
            split_workspace_for_suction_descend(ws, cur.tcp_offset, &compliant);
        cur.ws = Some(ws_rigid);
        Some(ws_lip)
    } else {
        None
    };
    let descend_path = motion::plan_cartesian_ex(&cur, descend_goal, descend_speed, yaw_free)?;
    if let Some(ref lip) = ws_lip {
        check_suction_lip_workspace(&cur, lip, &descend_path)?;
    }
    crate::backlash::check_table_clear(
        &input.arm,
        &rigid_env,
        table_bound,
        descend_path.q.iter().map(|q| q.as_slice()),
    )
    .map_err(|v| ArmError::from(v.into_motion_error()))?;

    Ok(PlannedGrasp {
        input,
        request,
        target: td.target,
        approach_duration: approach_path.duration,
        camera_down: td.camera_down,
        transition_duration,
        mode: None,
        adaptive: None,
        jaw: None,
        suction: true,
        tool_tilt_deg: 0.0,
        multiview: None,
        evidence_from: "single_view",
        multiview_fallback_reason: None,
        fresh_target_gate: None,
        fresh_target_verified: false,
        selection_measurement: None,
    })
}

/// Outside the lock: estimate the target from the box-centre ray and plan the approach
/// (legacy) or select & preflight the whole adaptive route (`strategy: "adaptive"`).
pub fn plan(pending: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
    let PendingGrasp {
        input,
        request,
        open_rad: _,
        physical_contact_end_m,
        adaptive,
        shared,
        suction,
        fresh_target_gate,
        log_ctx,
    } = pending;
    if suction {
        let mut out = plan_suction_top_down(input, *request, physical_contact_end_m)?;
        out.fresh_target_gate = fresh_target_gate;
        return Ok(out);
    }
    if let Some(pa) = adaptive {
        let sel = crate::grasp_select::select_adaptive_route(
            &pa.snapshot,
            &pa.gripper_policy,
            &pa.gripper_limit,
            pa.close_speed_limit,
            pa.has_gravity_model,
        );
        let (mv_ev, evidence_from, mv_fallback) = {
            let ef = sel
                .selection
                .evidence
                .get("evidence_from")
                .and_then(Value::as_str);
            let fr = sel
                .selection
                .evidence
                .get("multiview_fallback_reason")
                .and_then(Value::as_str)
                .map(str::to_string)
                .or_else(|| pa.snapshot.multiview_fallback_reason.clone());
            if ef == Some("multiview") {
                (pa.snapshot.multiview.clone(), "multiview", None)
            } else {
                (None, "single_view", fr)
            }
        };
        let summary = sel.summary();
        let summary_json = summary.to_json();
        summary.log_info_with_json(&summary_json, &log_ctx, None, false);
        if sel.selection.outcome == crate::grasp_select::Outcome::Selected {
            match sel.route {
                Some(crate::grasp_select::SelectedRoute::TopDown(tr)) => {
                    let mut out = planned_top_down(input, *request, tr);
                    out.multiview = mv_ev;
                    out.evidence_from = evidence_from;
                    out.multiview_fallback_reason = mv_fallback;
                    out.fresh_target_gate = fresh_target_gate;
                    out.selection_measurement = Some(serde_json::json!({ "grasp_selection": summary_json }));
                    return Ok(out);
                }
                Some(crate::grasp_select::SelectedRoute::Chord(route)) => {
                    let target = [route.target_centroid[0], route.target_centroid[1], route.plan.grasp.p[2]];
                    let approach_duration = route.budget.pregrasp_s;
                    return Ok(PlannedGrasp {
                        input,
                        request: *request,
                        target,
                        approach_duration,
                        camera_down: pa.snapshot.camera_down,
                        transition_duration: 0.0,
                        tool_tilt_deg: route.tilt_deg,
                        mode: None,
                        adaptive: Some(Box::new(PlannedAdaptive {
                            route,
                            start_positions: pa.start_positions,
                            revisions: pa.revisions,
                            expected_generation: None,
                        })),
                        jaw: None,
                        suction: false,
                        multiview: mv_ev,
                        evidence_from,
                        multiview_fallback_reason: mv_fallback,
                        fresh_target_gate,
                        fresh_target_verified: false,
                        selection_measurement: Some(serde_json::json!({ "grasp_selection": summary_json })),
                    });
                }
                None => {}
            }
        }
        let code = sel.selection.code.unwrap_or_else(|| "NO_CANDIDATE".into());
        let phase = sel.failing_phase.unwrap_or("selection");
        let base_msg = sel.selection.message.unwrap_or_else(|| "adaptive grasp infeasible".into());
        // Checked hints only (e.g. verified payload capacity bound).
        let checked_hint = sel.checked_hint;
        let message = match &checked_hint {
            Some(hint) => format!("[{phase}] {base_msg}; hint: {hint}"),
            None => format!("[{phase}] {base_msg}"),
        };
        let mut details = serde_json::Map::new();
        details.insert("failing_phase".into(), serde_json::json!(phase));
        details.insert("outcome".into(), serde_json::json!(sel.selection.outcome.name()));
        if request.measurement_ref.is_some() {
            details.insert("evidence_from".into(), serde_json::json!(evidence_from));
            if let Some(ref reason) = mv_fallback {
                details.insert("multiview_fallback_reason".into(), serde_json::json!(reason));
            }
        }
        insert_grasp_selection_detail(&mut details, summary_json);
        if let Some(hint) = checked_hint {
            details.insert("hint".into(), serde_json::json!(hint));
        }
        if let Some(r) = &sel.selection.best_refusal {
            details.insert("best_refusal".into(), r.to_json());
        }
        if let Some(m) = sel.selection.evidence.get("uncertainty").and_then(|u| u.get("error_margin")) {
            details.insert("error_margin".into(), m.clone());
        }
        return Err(ArmError::Detailed {
            status: 422,
            code,
            message,
            details: Box::new(Value::Object(details)),
        });
    }
    // Single shared top-down route builder + checker (legacy approach, optional camera-down
    // transition, nominal descent, table clearance, and shared jaw predicate).
    let shared = shared.ok_or_else(|| ArmError::from(MotionError::InvalidCommand("grasp admission state missing".into())))?;
    let (mv_ev, evidence_from, mv_fallback) = snapshot_multiview_outcome(&shared.snapshot);
    let mut work = crate::grasp_select::Work::default();
    let tr = crate::grasp_select::admission::plan_legacy_top_down(&shared.snapshot, None, &mut work).route?;
    let mut out = planned_top_down(input, *request, tr);
    out.multiview = mv_ev;
    out.evidence_from = evidence_from;
    out.multiview_fallback_reason = mv_fallback;
    out.fresh_target_gate = fresh_target_gate;
    Ok(out)
}

/// The top-down (legacy) grasp of a request, shared by the legacy plan, the adaptive
/// acquisition prefix and the top-down adaptive candidate: the box-centre target on the grasp
/// plane, the approach goal (camera-down pose in end_link, else the look-down pose in TCP), the
/// tool-vertical pose above the target and the grasp pose at `table_z_m + grasp_height_m`.
#[derive(Debug, Clone, Copy)]
pub struct TopDown {
    pub target: Vec3,
    pub goal: Pose,
    pub tool: Pose,
    pub grasp: Pose,
    pub camera_down: bool,
}

/// [`TopDown`] from the capture pose `input.q0`; `pts` are the end_link envelope points.
pub fn top_down_pose(input: &PlanInput, setup: &GraspSetup, cam: &CamModel, pts: &[Vec3], box_norm: &[f64; 4]) -> Result<TopDown, ArmError> {
    let pose_end = input.arm.fk(&input.q0);
    let centre = cam.to_px(box_centre(box_norm));
    let target = cam.plane_point(&pose_end, centre, grasp_plane(setup)).ok_or_else(|| ArmError::from(MotionError::InvalidCommand(
        "the box centre ray does not meet the table plane in front of the camera".into())))?;
    top_down_pose_at_target(input, setup, cam, pts, target)
}

/// [`TopDown`] anchored at an explicit base-frame target `[x, y, z]` (used by both [`top_down_pose`]
/// and multiview-measured targets where XY and grasp height are known from 3D triangulation).
pub fn top_down_pose_at_target(input: &PlanInput, setup: &GraspSetup, cam: &CamModel, pts: &[Vec3], target: Vec3) -> Result<TopDown, ArmError> {
    let pose_end = input.arm.fk(&input.q0);
    let pose_tcp = motion::end_to_tcp(&pose_end, &input.tcp_offset);
    let camera_down = camera_down_mode(setup, &input.cam).map_err(MotionError::InvalidCommand)?;
    let r_ref_p = if camera_down { &pose_end.p } else { &pose_tcp.p };
    let r_ref = if input.arm.arm_dof() == 5 { motion::apply_auto_yaw(r_ref_p, &target, pose_end.r) } else { pose_end.r };
    let (goal, tool) = if camera_down {
        let goal = camera_down_pose(&r_ref, &target, setup, cam, pts);
        (goal, approach_pose(&goal.r, &target, setup))
    } else {
        let goal = approach_pose(&r_ref, &target, setup);
        (goal, goal)
    };
    let grasp = Pose::new(tool.r, [target[0], target[1], target[2]]);
    Ok(TopDown { target, goal, tool, grasp, camera_down })
}

/// Tilt tool X down and radially outward while keeping the pregrasp height and TCP contact.
pub(crate) fn tilted_pregrasp(vertical: Pose, contact: Vec3, tilt_deg: f64) -> Pose {
    let azimuth = contact[1].atan2(contact[0]);
    let axis = [-azimuth.sin(), azimuth.cos(), 0.0];
    let tilt = kinematics::axis_r(&axis, -tilt_deg.to_radians());
    let r = kinematics::mat_mul(&tilt, &vertical.r);
    let a = kinematics::column(&r, 0);
    let distance = (vertical.p[2] - contact[2]) / -a[2];
    Pose::new(r, kinematics::sub(&contact, &a.map(|v| v * distance)))
}

/// Duration of the transition from the camera-down pose `from` to the tool-vertical pose
/// above `target`, from the planner's Cartesian speed bound (quintic peak 1.875 / T, +10 %);
/// joint speed limits can make it longer.
pub fn transition_estimate(from: &Pose, target: &Vec3, setup: &GraspSetup) -> f64 {
    let to = approach_pose(&from.r, target, setup);
    let length = kinematics::norm(&kinematics::sub(&to.p, &from.p));
    let theta = kinematics::angle_between(&to.r, &from.r);
    1.1 * 1.875 * (length / setup.approach_speed_mps).max(theta / motion::DEFAULT_ANGULAR_RPS)
}

/// Rough total duration of a legacy top-down grasp (shared by [`expected_duration`] and
/// `SelectedRoute::TopDown` dry-run JSON).
pub fn legacy_expected_duration(
    s: &GraspSetup,
    approach_duration: f64,
    camera_down: bool,
    transition_duration: f64,
) -> f64 {
    let descend = (s.approach_height_m - s.grasp_height_m) * 1.875 / s.descend_speed_mps;
    let lift = (s.lift_height_m - s.grasp_height_m) * 1.875 / s.descend_speed_mps;
    let mut probe = if s.height_probe_m > 0.0 { 2.0 * s.height_probe_m * 1.875 / s.approach_speed_mps + 1.5 } else { 0.0 };
    // lateral: B/2 + B + B/2 of motion and two frame sets, on top of a possible up fallback
    if s.height_probe_m > 0.0 && s.height_probe_mode == HeightProbeMode::Lateral { probe += 2.0 * 1.875 * s.lateral_probe_m / s.approach_speed_mps + 1.5; }
    let recentre = if s.recentre_height_m > 0.0 && !camera_down { 3.0 } else { 0.0 };
    let lift_check = s.post_lift_settle_ms as f64 / 1000.0;
    let base = lift_check + 6.5 + approach_duration + 4.0 * 1.5 + descend + 2.0 + lift + probe + recentre;
    // camera-down: the transition move and its re-check frame
    base + transition_duration + if camera_down { 1.5 } else { 0.0 }
}

/// Rough total duration for the ack.
pub fn expected_duration(planned: &PlannedGrasp) -> f64 {
    if let Some(pa) = &planned.adaptive {
        return pa.route.budget.nominal_total_s;
    }
    legacy_expected_duration(
        &planned.request.setup,
        planned.approach_duration,
        planned.camera_down,
        planned.transition_duration,
    )
}

/// Result of a grasp dry run.
#[derive(Debug, Clone, PartialEq)]
pub struct DryRun {
    pub reachable: bool,
    pub code: Option<String>,
    pub message: Option<String>,
    /// Resolved planner backend (`"top_down"` or `"adaptive"`), when the request parsed.
    pub planner: Option<Planner>,
    /// Requests with a task: whether the arm and provider serve it (true when it has no
    /// unmet requirements, false with `DETECTION_UNAVAILABLE` when requirements or models cannot
    /// be verified against an unreachable provider) and why not (`needs model switch`, supported,
    /// when the task's models differ from the resident ones).
    pub task: Option<(bool, Option<String>)>,
    /// True when the task's `models` would switch the provider's resident set (dry-run never switches).
    pub needs_model_switch: bool,
    /// Set when a required property of a switched model is not declared by the provider catalogue
    /// (e.g. `"depth_metric"`).
    pub requirement_unverified: Option<&'static str>,
    /// Adaptive planner: the selection reply ([`crate::grasp_select::Selection::to_json`])
    /// plus `legacy` (the legacy verdict on the same request).
    pub adaptive: Option<Value>,
    /// Top-down requests: the shared admission evidence merged into the reply (`jaw` on a pass;
    /// `best_refusal`, `failing_phase` and `error_margin` on an admission refusal).
    pub admission: Option<serde_json::Map<String, Value>>,
    /// Set when `measurement_ref` was supplied (`"multiview"` or `"single_view"` after fallback).
    pub evidence_from: Option<&'static str>,
    /// Set when a supplied `measurement_ref` fell back to single-view evidence.
    pub multiview_fallback_reason: Option<String>,
}

impl DryRun {
    /// The reply fields: `reachable`, `code`, `message`, resolved `planner`, and with a task
    /// `task_supported`, `task_reason` (plus `needs_model_switch: true` when a switch is needed).
    pub fn fields(&self) -> serde_json::Map<String, Value> {
        let mut m = serde_json::Map::new();
        m.insert("reachable".into(), serde_json::json!(self.reachable));
        m.insert("code".into(), serde_json::json!(self.code));
        m.insert("message".into(), serde_json::json!(self.message));
        if let Some(planner) = self.planner {
            m.insert("planner".into(), serde_json::json!(planner.name()));
        }
        if let Some((supported, reason)) = &self.task {
            m.insert("task_supported".into(), serde_json::json!(supported));
            m.insert("task_reason".into(), serde_json::json!(reason));
        }
        if self.needs_model_switch {
            m.insert("needs_model_switch".into(), serde_json::json!(true));
        }
        if let Some(unverified) = self.requirement_unverified {
            m.insert("requirement_unverified".into(), serde_json::json!(unverified));
        }
        if let Some(Value::Object(a)) = &self.adaptive {
            for (k, v) in a { m.insert(k.clone(), v.clone()); }
        }
        if self.adaptive.is_none() {
            for (k, v) in self.admission.iter().flatten() { m.insert(k.clone(), v.clone()); }
        }
        if let Some(ef) = self.evidence_from {
            m.entry("evidence_from".to_string()).or_insert_with(|| serde_json::json!(ef));
        }
        if let Some(ref reason) = self.multiview_fallback_reason {
            m.entry("multiview_fallback_reason".to_string()).or_insert_with(|| serde_json::json!(reason));
        }
        m
    }
}

/// Dry-run reachability check: prepare + plan only, no macro started, no orchestrator spawned.
/// Returns (reachable, code, message). The task requirements are not checked (see
/// [`dry_run_task`]).
pub async fn dry_run(supervisor: &Arc<ArmSupervisor>, body: &Value) -> (bool, Option<String>, Option<String>) {
    let res = dry_run_plan(supervisor, body, crate::grasp_select::SelectionLogContext::default()).await;
    (res.reachable, res.code, res.message)
}

/// [`dry_run`] plus the shared ordered preflight ([`run_preflight`] in [`PreflightMode::DryRun`]):
/// when prepare/plan already refused (`!reachable`), returns that first refusal unchanged without
/// probing the provider; when reachable, runs the exact same preflight sequence as live
/// [`super::preflight`] without switching models (reporting `needs_model_switch: true` when the
/// task's `models` would change the loaded set).
pub async fn dry_run_task(supervisor: &Arc<ArmSupervisor>, source: &dyn DetectionSource, body: &Value) -> DryRun {
    dry_run_task_with_context(
        supervisor,
        source,
        body,
        crate::grasp_select::SelectionLogContext::default(),
    )
    .await
}

/// [`dry_run_task`] carrying an optional numeric `request_id` for route-selection log correlation.
pub async fn dry_run_task_with_request_id(
    supervisor: &Arc<ArmSupervisor>,
    source: &dyn DetectionSource,
    body: &Value,
    request_id: Option<u64>,
) -> DryRun {
    dry_run_task_with_context(
        supervisor,
        source,
        body,
        crate::grasp_select::SelectionLogContext {
            request_id: request_id.map(Value::from),
            admission_request_id: None,
            connection_id: None,
        },
    )
    .await
}

/// [`dry_run_task`] carrying full wire log correlation metadata (`request_id`, `connection_id`).
pub async fn dry_run_task_with_context(
    supervisor: &Arc<ArmSupervisor>,
    source: &dyn DetectionSource,
    body: &Value,
    log_ctx: crate::grasp_select::SelectionLogContext,
) -> DryRun {
    let DryRunPlanResult {
        mut reachable,
        mut code,
        mut message,
        planner,
        selected_chord,
        task_refusal,
        preflight_spec,
        mut adaptive,
        admission,
        evidence_from,
        multiview_fallback_reason,
        fresh_target_gate,
    } = dry_run_plan(supervisor, body, log_ctx).await;

    let mut cached_mode = None;
    let mut gate_failed = false;
    if let Some(gate) = fresh_target_gate.as_ref() {
        if let Err(err) = super::multiview::verify_fresh_target(source, gate, &mut cached_mode).await {
            let api = ApiError::from(err);
            let err_code = api.code.unwrap_or(api.error);
            reachable = false;
            gate_failed = true;
            code = Some(err_code.clone());
            message = Some(api.message.clone());
            if let Some(Value::Object(ref mut obj)) = adaptive {
                let br = crate::grasp_select::BestRefusal {
                    candidate_id: None, phase: "evidence".into(), code: err_code, message: api.message, value: None, bound: None,
                };
                obj.insert("outcome".into(), serde_json::json!("infeasible"));
                obj.insert("failing_phase".into(), serde_json::json!("evidence"));
                obj.insert("best_refusal".into(), br.to_json());
            }
        }
    }

    if gate_failed || !reachable {
        return DryRun {
            reachable, code, message, planner, task: task_refusal.map(|r| (false, Some(r))),
            needs_model_switch: false, requirement_unverified: None, adaptive, admission, evidence_from, multiview_fallback_reason,
        };
    }

    let mut task = None;
    let mut needs_model_switch = false;
    let mut requirement_unverified = None;
    if let Some(spec) = preflight_spec {
        if let Ok(outcome) = run_preflight(source, &spec, selected_chord, PreflightMode::DryRun).await {
            task = outcome.task;
            needs_model_switch = outcome.needs_model_switch;
            requirement_unverified = outcome.requirement_unverified;
            if let Some(refusal) = outcome.refusal {
                if let Some(Value::Object(ref mut obj)) = adaptive {
                    let br = crate::grasp_select::BestRefusal {
                        candidate_id: None,
                        phase: refusal.phase.to_string(),
                        code: refusal.code.to_string(),
                        message: refusal.message.clone(),
                        value: None,
                        bound: None,
                    };
                    reachable = false;
                    code = Some(refusal.code.to_string());
                    message = Some(refusal.message);
                    obj.insert("outcome".into(), serde_json::json!("infeasible"));
                    obj.insert("failing_phase".into(), serde_json::json!(refusal.phase));
                    obj.insert("best_refusal".into(), br.to_json());
                } else if matches!(
                    refusal.code,
                    "DETECTION_UNAVAILABLE" | super::tasks::MEASUREMENT_REF_MODEL_SWITCH
                ) {
                    reachable = false;
                    code = Some(refusal.code.to_string());
                    message = Some(refusal.message);
                }
            }
        }
    }
    DryRun {
        reachable,
        code,
        message,
        planner,
        task,
        needs_model_switch,
        requirement_unverified,
        adaptive,
        admission,
        evidence_from,
        multiview_fallback_reason,
    }
}

/// Dry-run planning verdict before provider mode/requirement evaluation.
///
/// Read-only planning/selection path (acquires only a read lock on `SupervisorInner` on Legacy,
/// or a lock-free [`crate::rt_core::requests::actions::ReadOnlySnapshot`] on `OWNER_EXECUTOR`,
/// and runs off-lock in `spawn_blocking`): never starts motion or actuator output, so no
/// `Admitted` token is required.
struct DryRunPlanResult {
    reachable: bool,
    code: Option<String>,
    message: Option<String>,
    /// Populated only when a task explicitly selected `planner` (omitted otherwise to keep
    /// 1.6.3 default / `strategy` dry-run replies byte-identical).
    planner: Option<Planner>,
    /// True when the adaptive selector chose a chord route (`SelectedRoute::Chord`), matching
    /// `planned.adaptive.is_some()` in live `preflight`.
    selected_chord: bool,
    task_refusal: Option<String>,
    preflight_spec: Option<PreflightSpec>,
    adaptive: Option<Value>,
    admission: Option<serde_json::Map<String, Value>>,
    evidence_from: Option<&'static str>,
    multiview_fallback_reason: Option<String>,
    fresh_target_gate: Option<super::multiview::FreshTargetGate>,
}

/// The admission evidence of a legacy plan result: `jaw` on a pass, the structured refusal
/// fields of an admission refusal ([`ArmError::Detailed`] details), nothing otherwise.
fn admission_fields(r: &Result<PlannedGrasp, ArmError>) -> Option<serde_json::Map<String, Value>> {
    let mut m = serde_json::Map::new();
    match r {
        Ok(plan) => {
            m.insert("tool_tilt_deg".into(), serde_json::json!(plan.tool_tilt_deg));
            if let Some(jaw) = &plan.jaw {
                m.insert("jaw".into(), jaw.to_json());
            }
        }
        Err(ArmError::Detailed { details, .. }) => {
            for k in ["best_refusal", "failing_phase", "error_margin"] {
                if let Some(v) = details.get(k) { m.insert(k.into(), v.clone()); }
            }
        }
        Err(_) => {}
    }
    (!m.is_empty()).then_some(m)
}

async fn dry_run_plan(
    supervisor: &Arc<ArmSupervisor>,
    body: &Value,
    log_ctx: crate::grasp_select::SelectionLogContext,
) -> DryRunPlanResult {
    let rejected = |e: ArmError| {
        let api = ApiError::from(e);
        (false, api.code.or(Some(api.error)), Some(api.message))
    };
    // Preserve 1.6.3 validation order: validate `strategy` before body/snapshot checks.
    if body.is_object() {
        if let Err(e) = parse_explicit_strategy(body) {
            let (reachable, code, message) = rejected(e.into());
            return DryRunPlanResult {
                reachable,
                code,
                message,
                planner: None,
                selected_chord: false,
                task_refusal: None,
                preflight_spec: None,
                adaptive: None,
                admission: None,
                evidence_from: None,
                multiview_fallback_reason: None,
                fresh_target_gate: None,
            };
        }
    }
    // Adaptive requests carry `legacy` directly from `select_adaptive_route`'s single shared
    // `plan_legacy_top_down` call; top_down requests run `plan(pending)` once.
    let store = supervisor.multiview_evidence();
    let pending_res: Result<PendingGrasp, ArmError> =
        match crate::rt_core::requests::actions::ReadOnlySnapshot::capture(supervisor).await {
            Ok(ro) => prepare_from_read_only(&ro, store, body),
            Err(e) => Err(e),
        };
    let pending_res = pending_res.and_then(|p| {
        if p.suction {
            check_suction_tool_io_ready(supervisor)?;
        }
        Ok(p)
    });
    match pending_res {
        Ok(mut pending) => {
            let has_mv_ref = pending.request.measurement_ref.is_some();
            let fresh_target_gate = pending.fresh_target_gate.take();
            let planner = (pending.request.planner_source == PlannerSource::Task).then_some(pending.request.planner);
            let preflight_spec = Some(PreflightSpec::from_request(&pending.request));
            let pa = pending.adaptive.take();
            let joined = tokio::task::spawn_blocking(move || {
                match pa {
                    Some(pa) => {
                        let sel = crate::grasp_select::select_adaptive_route(
                            &pa.snapshot,
                            &pa.gripper_policy,
                            &pa.gripper_limit,
                            pa.close_speed_limit,
                            pa.has_gravity_model,
                        );
                        let summary = sel.summary();
                        let summary_json = summary.to_json();
                        summary.log_info_with_json(&summary_json, &log_ctx, None, true);
                        (None, Some((pa.snapshot, sel, summary_json)))
                    }
                    None => {
                        let legacy_mv = pending
                            .shared
                            .as_ref()
                            .map(|sh| snapshot_multiview_outcome(&sh.snapshot));
                        let legacy = plan(pending);
                        (Some((legacy, legacy_mv)), None)
                    }
                }
            }).await;
            match joined {
                Ok((Some((legacy, legacy_mv)), None)) => {
                    let admission = admission_fields(&legacy);
                    let (evidence_from, multiview_fallback_reason) = if has_mv_ref {
                        match legacy_mv {
                            Some((_, ef, fr)) => (Some(ef), fr),
                            None => (Some("single_view"), None),
                        }
                    } else {
                        (None, None)
                    };
                    let (reachable, code, message) = match legacy { Ok(_) => (true, None, None), Err(e) => rejected(e) };
                    DryRunPlanResult {
                        reachable, code, message, planner, selected_chord: false,
                        task_refusal: None, preflight_spec, adaptive: None, admission,
                        evidence_from, multiview_fallback_reason, fresh_target_gate,
                    }
                }
                Ok((None, Some((snap, sel, summary_json)))) => {
                    let selected_chord = matches!(sel.route, Some(crate::grasp_select::SelectedRoute::Chord(_)));
                    let v = sel.to_json_with_summary_json(&snap, summary_json);
                    let evidence_from = has_mv_ref.then(|| {
                        if v.get("evidence_from").and_then(Value::as_str) == Some("multiview") {
                            "multiview"
                        } else {
                            "single_view"
                        }
                    });
                    let multiview_fallback_reason = v
                        .get("multiview_fallback_reason")
                        .and_then(Value::as_str)
                        .map(str::to_string);
                    let reachable = sel.reachable();
                    let code = sel.selection.code;
                    let message = sel.selection.message;
                    DryRunPlanResult {
                        reachable, code, message, planner, selected_chord,
                        task_refusal: None, preflight_spec, adaptive: Some(v), admission: None,
                        evidence_from, multiview_fallback_reason, fresh_target_gate,
                    }
                }
                Ok(_) => DryRunPlanResult {
                    reachable: false,
                    code: Some("INTERNAL".into()),
                    message: Some("planner returned unexpected variant".into()),
                    planner,
                    selected_chord: false,
                    task_refusal: None,
                    preflight_spec,
                    adaptive: None,
                    admission: None,
                    evidence_from: None,
                    multiview_fallback_reason: None,
                    fresh_target_gate: None,
                },
                Err(e) => DryRunPlanResult {
                    reachable: false,
                    code: Some("INTERNAL".into()),
                    message: Some(format!("planner task failed: {e}")),
                    planner,
                    selected_chord: false,
                    task_refusal: None,
                    preflight_spec,
                    adaptive: None,
                    admission: None,
                    evidence_from: None,
                    multiview_fallback_reason: None,
                    fresh_target_gate: None,
                },
            }
        }
        Err(e) => {
            let (failing_phase, existing_refusal, err_planner, adaptive_tag, task_refusal) = match &e {
                ArmError::Detailed { details, .. } => {
                    let phase = details.get("failing_phase").and_then(Value::as_str).map(str::to_string);
                    let br = details.get("best_refusal").cloned();
                    let pl = details.get("planner").and_then(Value::as_str).and_then(Planner::from_name);
                    let tag = details.get("adaptive_planner").and_then(Value::as_bool) == Some(true);
                    let tr = (details.get("task_supported").and_then(Value::as_bool) == Some(false))
                        .then(|| details.get("task_reason").and_then(Value::as_str).map(str::to_string))
                        .flatten();
                    (phase, br, pl, tag, tr)
                }
                _ => (None, None, None, false, None),
            };
            let adaptive_err =
                adaptive_tag || err_planner == Some(Planner::Adaptive) || body_requests_adaptive(body);
            let (reachable, code, message) = rejected(e);
            let adaptive = adaptive_err.then(|| {
                let phase = failing_phase.as_deref().unwrap_or("request");
                let br = existing_refusal.unwrap_or_else(|| {
                    crate::grasp_select::BestRefusal {
                        candidate_id: None,
                        phase: phase.to_string(),
                        code: code.clone().unwrap_or_else(|| "INVALID_COMMAND".into()),
                        message: message.clone().unwrap_or_default(),
                        value: None,
                        bound: None,
                    }
                    .to_json()
                });
                serde_json::json!({
                    "strategy": "adaptive",
                    "outcome": "infeasible",
                    "failing_phase": phase,
                    "best_refusal": br,
                })
            });
            DryRunPlanResult {
                reachable,
                code,
                message,
                planner: err_planner,
                selected_chord: false,
                task_refusal,
                preflight_spec: None,
                adaptive,
                admission: None,
                evidence_from: None,
                multiview_fallback_reason: None,
                fresh_target_gate: None,
            }
        }
    }
}
