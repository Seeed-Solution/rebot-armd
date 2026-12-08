//! Place action (`/api/v1/action/place`, docs/agent_action_api.md).
//!
//! Puts a held object down at a named pose's TCP or at a base-frame position. An async
//! orchestrator (crate::macro_action) runs the phases as sub-motions of one `place` action:
//! `lift` (straight up to max(current z, target z + approach)), `approach` (above the target
//! at target z + approach, in the place orientation), `descend` (straight down to the
//! target), `open` (only with `release`), `retreat` (straight up by the approach height,
//! only with `retreat`), `done`. All Cartesian phases are planned once up front from the
//! predicted joint states, so an unreachable target or a keep-out violation is rejected
//! before the action starts; each phase is planned again from the commanded state when it
//! runs.
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::api::rest::ApiError;
use crate::kinematics::{self, Mat3, Pose, Vec3};
use crate::macro_action::{MacroCtx, Stop};
use crate::motion::{self, GoalFrame, GoalSpec, GripperCommand, MotionError, PlanInput, Speed};
use crate::supervisor::{ArmError, ArmSupervisor, SupervisorInner};

pub const DEFAULT_APPROACH_M: f64 = 0.08;
pub const APPROACH_RANGE_M: (f64, f64) = (0.02, 0.30);
pub use crate::poses::MIN_SPEED_SCALE;
/// Lift is skipped when the TCP is already this close to (or above) the lift height.
const LIFT_EPS_M: f64 = 1e-3;
/// One sub-motion wait never exceeds this.
const PHASE_TIMEOUT_S: f64 = 60.0;

#[derive(Debug, Clone, PartialEq)]
pub struct PlaceRequest {
    /// Named pose the target came from.
    pub pose: Option<String>,
    /// Place point (end_link position, base frame).
    pub target: Vec3,
    /// Requested or pose orientation; None = keep the current one.
    pub orientation: Option<Mat3>,
    pub approach_m: f64,
    pub release: bool,
    pub retreat: bool,
    pub auto_yaw: Option<bool>,
    /// `yaw: "outward"`: the place orientation's yaw is atan2(y, x) of the target and the
    /// approach and descent paths keep the yaw outward (`motion::PathOpts::yaw_outward`).
    pub yaw_outward: bool,
    pub speed_scale: f64,
    pub tag: Option<String>,
    /// Request field `approach` for the descent (src/backlash.rs, `place_final`).
    pub approach: crate::backlash::Request,
}

impl PlaceRequest {
    /// Cartesian speed of every phase: the move_to defaults scaled by `speed_scale`
    /// (the profile speed cap still applies in the planner).
    pub fn speed(&self) -> Speed {
        Speed { linear: motion::DEFAULT_LINEAR_MPS * self.speed_scale, angular: motion::DEFAULT_ANGULAR_RPS * self.speed_scale }
    }
}

fn invalid(m: impl Into<String>) -> ArmError { MotionError::InvalidCommand(m.into()).into() }

/// Body of `/api/v1/action/place` (named poses looked up in `inner`).
pub fn parse_place(inner: &SupervisorInner, body: &Value) -> Result<PlaceRequest, ArmError> {
    parse_place_with(&inner.config, &inner.poses.list, body)
}

fn parse_place_with(
    config: &crate::model::ArmConfig,
    poses: &crate::poses::PoseList,
    body: &Value,
) -> Result<PlaceRequest, ArmError> {
    let has = |k: &str| body.get(k).is_some_and(|v| !v.is_null());
    if has("pose") == has("position") { return Err(invalid("exactly one of pose or position is required")); }
    let requested = motion::parse_orientation(body)?;
    let (pose, target, orientation) = if has("pose") {
        let name = body["pose"].as_str().ok_or_else(|| invalid("pose must be a string"))?;
        let stored = poses.poses.iter().find(|p| p.name == name).ok_or_else(|| ArmError::Rejected {
            status: 404,
            code: "POSE_NOT_FOUND".into(),
            message: format!("No pose named '{name}'"),
        })?;
        // FK of the stored joint positions (live TCP for the active tool); cached-only pose
        // (without valid joint vector) is accepted only for legacy stock-on-stock.
        let tcp = match (config.tcp_pose_f32(&stored.positions), &stored.tcp) {
            (Some(pose), _) => pose,
            (None, Some(t)) => {
                let legacy_stock_only = config.active_tool.is_stock
                    && stored.tool_id.is_none()
                    && stored.tool_config_digest.is_none();
                if !legacy_stock_only {
                    return Err(invalid(format!(
                        "pose '{name}' has no valid joint vector for active tool '{}'",
                        config.active_tool.id
                    )));
                }
                Pose::new(kinematics::rpy_to_r(t.rpy[0], t.rpy[1], t.rpy[2]), t.position)
            }
            (None, None) if stored.positions.len() >= config.arm_dof() => return Err(invalid(format!("pose '{name}' positions are not a valid joint vector"))),
            (None, None) => return Err(invalid(format!("pose '{name}' has no TCP"))),
        };
        (Some(name.to_string()), tcp.p, Some(requested.unwrap_or(tcp.r)))
    } else {
        (None, motion::parse_position(body)?, requested)
    };
    let approach_m = motion::num(body, "approach_height_m")?.unwrap_or(DEFAULT_APPROACH_M);
    if !(APPROACH_RANGE_M.0..=APPROACH_RANGE_M.1).contains(&approach_m) {
        return Err(invalid(format!("approach_height_m must be in [{}, {}]", APPROACH_RANGE_M.0, APPROACH_RANGE_M.1)));
    }
    let auto_yaw = match body.get("auto_yaw") {
        None | Some(Value::Null) => None,
        Some(Value::Bool(b)) => Some(*b),
        Some(_) => return Err(invalid("auto_yaw must be boolean")),
    };
    let speed_scale = crate::poses::speed_scale(body)?;
    Ok(PlaceRequest {
        pose, target, orientation, approach_m,
        release: motion::flag(body, "release", true)?,
        retreat: motion::flag(body, "retreat", true)?,
        auto_yaw,
        yaw_outward: motion::parse_yaw_mode(body)?,
        speed_scale,
        tag: motion::tag(body)?,
        approach: crate::backlash::parse_request(body)?,
    })
}

/// Suction-specific placement parameters carried from `prepare` through `plan` and `phases`.
#[derive(Debug, Clone)]
pub struct SuctionPlaceContext {
    pub spec: crate::grasp::SuctionGraspSpec,
    /// Rigid-only table clearance enforced strictly during the final vertical `descend`.
    pub rigid_table_clearance: Option<(Vec<Vec3>, f64)>,
    pub physical_contact_end_m: Option<[f64; 3]>,
    pub contact_stop_nm: f64,
}

/// A request checked under the lock, ready to be planned outside it.
pub struct PendingPlace {
    pub input: PlanInput,
    pub request: PlaceRequest,
    pub open_rad: f32,
    pub held_spill_safe: bool,
    pub spill_max_tilt_deg: f64,
    pub table_clearance: Option<(Vec<Vec3>, f64)>,
    pub suction: Option<SuctionPlaceContext>,
}

/// A place whose phases were found feasible from the start state.
#[derive(Debug)]
pub struct PlannedPlace {
    pub input: PlanInput,
    pub request: PlaceRequest,
    /// Place orientation (requested, the pose's, or the start orientation).
    pub r_place: Mat3,
    /// Planned durations of lift, approach, descend, retreat (0 when skipped).
    pub durations: [f64; 4],
    pub orientation_levelled: bool,
    pub table_clearance: Option<(Vec<Vec3>, f64)>,
    pub suction: Option<SuctionPlaceContext>,
}

/// Prepare a `place` action from a published [`ActionSnapshot`] (0 `SupervisorLock` on
/// `OWNER_EXECUTOR`).
pub fn prepare_from_snapshot(
    snap: &crate::rt_core::requests::actions::ActionSnapshot,
    body: &Value,
    epoch: u64,
) -> Result<PendingPlace, ArmError> {
    if !body.is_object() {
        return Err(invalid("Command body must be an object"));
    }
    if snap.env.config.active_tool.commissioning_required {
        return Err(crate::safety::SafetyError::CommissioningRequired(
            "place (blocked while active tool requires commissioning; use jog/move_to/move_relative/gripper at speed_scale <= 0.2)".into(),
        )
        .into());
    }
    let is_suction = snap.env.config.active_tool.kind == "suction";
    if !snap.env.config.has_cartesian_with_gripper() || snap.env.config.kinematics.is_none() {
        return Err(MotionError::Unsupported("Place needs an arm with kinematics and a gripper policy (or suction tool)".into()).into());
    }
    let open_rad = if is_suction {
        0.0
    } else {
        let Some(policy) = snap.env.config.gripper_policy.as_ref() else {
            return Err(MotionError::Unsupported("Place needs a gripper policy".into()).into());
        };
        policy.open_rad
    };
    let request = parse_place_with(&snap.env.config, &snap.env.poses, body)?;
    if epoch != snap.owner.authority.epoch {
        return Err(crate::safety::SafetyError::EpochMismatch {
            expected: snap.owner.authority.epoch,
            received: epoch,
        }
        .into());
    }
    let input = snap.plan_input_in(GoalFrame::Tcp)?;
    let held_spill_safe = snap.owner.held.as_ref().is_some_and(|h| h.spill_safe);
    let suction_gs = if is_suction && snap.env.grasp_setup.is_none() {
        crate::grasp::suction_grasp_setup_from_config(&snap.env.config)
    } else {
        None
    };
    let gs = snap.env.grasp_setup.as_ref().or(suction_gs.as_ref());
    let spill_max_tilt_deg = gs.map_or(8.0, |s| s.spill_max_tilt_deg);
    let contact_end_m = snap.env.config.effective_physical_contact_end_m();
    let base_table_clearance = match (snap.env.workspace_policy.as_ref(), gs) {
        (Some(w), gs_opt) => {
            let rec = gs_opt
                .map(|s| crate::grasp::CamModel::assumed(&snap.env.config.arm_model, s, &snap.env.config.camera_mount).rec)
                .unwrap_or_else(|| crate::kinematics::rpy_to_r(0.0, 0.0, f64::from(snap.env.config.camera_mount.rot_deg).to_radians()));
            let pts = crate::grasp::envelope_with_contact(
                Some(w),
                &snap.env.config.camera_mount,
                &rec,
                contact_end_m,
            );
            let bound = gs_opt
                .map(|s| s.table_z_m + crate::grasp::TABLE_CLEARANCE_M)
                .unwrap_or_else(|| f64::from(w.floor_z_m));
            Some((pts, bound))
        }
        (None, Some(s)) => {
            let rec = crate::grasp::CamModel::assumed(&snap.env.config.arm_model, s, &snap.env.config.camera_mount).rec;
            let pts = crate::grasp::envelope_with_contact(
                None,
                &snap.env.config.camera_mount,
                &rec,
                contact_end_m,
            );
            Some((pts, s.table_z_m + crate::grasp::TABLE_CLEARANCE_M))
        }
        (None, None) => None,
    };
    let (table_clearance, suction) = if is_suction {
        let spec = gs.map_or_else(crate::grasp::SuctionGraspSpec::default, |s| s.suction_spec());
        let full_tc = base_table_clearance.as_ref().map(|(pts, bound)| {
            (
                crate::grasp::suction_full_envelope(pts, &input.tcp_offset, &spec),
                *bound,
            )
        });
        let rigid_tc = base_table_clearance.as_ref().map(|(pts, bound)| {
            (
                crate::grasp::suction_rigid_envelope(pts, &input.tcp_offset, &spec),
                *bound,
            )
        });
        let contact_stop_nm = gs
            .and_then(|s| s.descend_contact_stop_nm)
            .unwrap_or(spec.contact_stop_nm);
        (
            full_tc,
            Some(SuctionPlaceContext {
                spec,
                rigid_table_clearance: rigid_tc,
                physical_contact_end_m: contact_end_m,
                contact_stop_nm,
            }),
        )
    } else {
        (base_table_clearance, None)
    };
    Ok(PendingPlace {
        input,
        request,
        open_rad,
        held_spill_safe,
        spill_max_tilt_deg,
        table_clearance,
        suction,
    })
}

/// Height the lift phase goes to from `z`.
fn lift_z(z: f64, req: &PlaceRequest) -> f64 { z.max(req.target[2] + req.approach_m) }

fn above(req: &PlaceRequest) -> Vec3 { [req.target[0], req.target[1], req.target[2] + req.approach_m] }

/// Outside the lock: plan lift → approach → descend → retreat chained from the start state.
pub fn plan(pending: PendingPlace) -> Result<PlannedPlace, ArmError> {
    let PendingPlace { input, request, open_rad, held_spill_safe, spill_max_tilt_deg, table_clearance, suction } = pending;
    let speed = request.speed();
    let start = motion::start_pose(&input);
    let mut r_place = request.orientation.unwrap_or(start.r);
    let is_5dof = input.arm.arm_dof() == 5;
    let yaw_free = is_5dof && request.auto_yaw.unwrap_or(request.orientation.is_none());
    if yaw_free && request.orientation.is_none() && request.pose.is_none() {
        r_place = motion::apply_auto_yaw(&start.p, &request.target, r_place);
    } else if yaw_free && request.orientation.is_some() {
        r_place = motion::align_auto_yaw(&request.target, r_place);
    }
    if request.yaw_outward {
        r_place = motion::with_outward_yaw(&request.target, &r_place);
    }
    let mut orientation_levelled = false;
    if held_spill_safe {
        let tool_z = kinematics::column(&r_place, 0)[2];
        let tilt = (-tool_z).clamp(-1.0, 1.0).acos().to_degrees();
        if tilt > spill_max_tilt_deg {
            r_place = crate::grasp::look_down(&r_place);
            orientation_levelled = true;
        }
    }
    let mut cur = input.clone();
    let step = |cur: &mut PlanInput, goal: Pose, yaw_outward: bool| -> Result<motion::JointPath, ArmError> {
        let path = motion::plan_cartesian_opts(cur, goal, speed, motion::PathOpts { yaw_free, yaw_outward })?;
        let last = path.last();
        cur.q0 = std::array::from_fn(|i| f64::from(last[i]));
        Ok(path)
    };
    let check_table_with = |tc: Option<&(Vec<Vec3>, f64)>, q: &[[f32; 7]]| -> Result<(), ArmError> {
        if let Some((points, bound)) = tc {
            crate::backlash::check_table_clear(&input.arm, points, *bound, q.iter().map(|q| q.as_slice()))
                .map_err(|v| ArmError::from(v.into_motion_error()))?;
        }
        Ok(())
    };
    let z = lift_z(start.p[2], &request);
    let lift = if z - start.p[2] > LIFT_EPS_M {
        let lift_path = step(&mut cur, Pose::new(start.r, [start.p[0], start.p[1], z]), false)?;
        check_table_with(table_clearance.as_ref(), &lift_path.q)?;
        lift_path.duration
    } else {
        0.0
    };
    let approach_path = step(&mut cur, Pose::new(r_place, above(&request)), request.yaw_outward)?;
    check_table_with(table_clearance.as_ref(), &approach_path.q)?;
    let approach = approach_path.duration;
    let r_descend = if yaw_free && request.orientation.is_none() { motion::start_pose(&cur).r } else { r_place };
    let descend_path = if let Some(ref sc) = suction {
        let mut descend_in = cur.clone();
        let compliant = crate::grasp::suction_compliant_descent(
            descend_in.tcp_offset,
            sc.physical_contact_end_m,
            &sc.spec,
        );
        let ws_lip = if let Some(ref ws) = descend_in.ws {
            let (ws_rigid, ws_lip) = crate::grasp::split_workspace_for_suction_descend(
                ws,
                descend_in.tcp_offset,
                &compliant,
            );
            descend_in.ws = Some(ws_rigid);
            Some(ws_lip)
        } else {
            None
        };
        let path = motion::plan_cartesian_opts(
            &descend_in,
            Pose::new(r_descend, request.target),
            speed,
            motion::PathOpts { yaw_free, yaw_outward: request.yaw_outward },
        )?;
        if let Some(ref lip) = ws_lip {
            crate::grasp::check_suction_lip_workspace(&descend_in, lip, &path)?;
        }
        let last = path.last();
        cur.q0 = std::array::from_fn(|i| f64::from(last[i]));
        check_table_with(sc.rigid_table_clearance.as_ref(), &path.q)?;
        path
    } else {
        let path = step(&mut cur, Pose::new(r_descend, request.target), request.yaw_outward)?;
        check_table_with(table_clearance.as_ref(), &path.q)?;
        path
    };
    let descend = descend_path.duration;
    if request.release && suction.is_none() { cur.j7 = open_rad; }
    // as the runtime phase: straight up by approach_m from where descend ended, same orientation
    let retreat = if request.retreat {
        let p = motion::start_pose(&cur).p;
        let goal = motion::resolve_goal(&cur, &GoalSpec::Absolute { p: [p[0], p[1], p[2] + request.approach_m], r: None });
        let retreat_path = step(&mut cur, goal, false)?;
        check_table_with(table_clearance.as_ref(), &retreat_path.q)?;
        retreat_path.duration
    } else { 0.0 };
    Ok(PlannedPlace {
        input,
        request,
        r_place,
        durations: [lift, approach, descend, retreat],
        orientation_levelled,
        table_clearance,
        suction,
    })
}

/// Rough total duration for the ack (paths + 0.5 s settle each, gripper open 2 s or suction vent).
pub fn expected_duration(planned: &PlannedPlace) -> f64 {
    let moves: f64 = planned.durations.iter().filter(|d| **d > 0.0).map(|d| d + 0.5).sum();
    let release_s = if !planned.request.release {
        0.0
    } else if let Some(ref sc) = planned.suction {
        f64::from(sc.spec.vent_ms) / 1000.0 + 0.2
    } else {
        2.0
    };
    moves + release_s
}

/// Build the A7 [`BeginMacroSpec`] for a planned `place` macro (shared by Legacy and RT Executor).
pub fn begin_macro_spec(
    planned: &PlannedPlace,
    prepared_boot: crate::rt_core::broker::BootId,
    dof: usize,
    gripper_idx: Option<usize>,
    deadline: Instant,
) -> crate::rt_core::requests::actions::BeginMacroSpec {
    use crate::rt_core::requests::actions::{BeginMacroSpec, MacroKind};
    let mut start = vec![0.0f32; dof];
    let arm_dof = planned.input.arm.arm_dof().min(dof).min(6);
    for (i, dst) in start.iter_mut().take(arm_dof).enumerate() {
        *dst = planned.input.q0[i] as f32;
    }
    if let Some(g) = gripper_idx.filter(|&g| g < dof) {
        start[g] = planned.input.j7;
    }
    let mut spec = BeginMacroSpec::new(MacroKind::Place, prepared_boot);
    if let Ok(s) = spec.with_start(&start) {
        spec = s;
    }
    spec.check_workspace_revision = true;
    spec.macro_deadline = Some(deadline);
    spec.timeout_code = crate::safety::BoundedText::new("PLACE_TIMEOUT");
    spec.orientation_levelled = planned.orientation_levelled;
    if let Some(tag) = planned.request.tag.as_deref() {
        spec.tag = crate::model::HolderLabel::new(tag);
    }
    spec
}

/// Begin a planned place under a short write lock through the single owner-side
/// [`crate::rt_core::requests::actions::install_begin_macro`] function and spawn its orchestrator.
pub fn begin_with_stamp(
    inner: &mut SupervisorInner,
    stamp: crate::supervisor::AdmissionStamp,
    supervisor: &Arc<ArmSupervisor>,
    planned: PlannedPlace,
) -> Result<(u64, f64), ArmError> {
    if planned.suction.is_some() {
        crate::grasp::check_suction_tool_io_ready(supervisor)?;
    }
    use crate::rt_core::requests::actions::{
        install_begin_macro, ActionStamp, OwnerCheckCtx, DEFAULT_ACTION_DEADLINE,
    };
    let budget = expected_duration(&planned) * 2.0 + 20.0;
    let deadline = Instant::now() + Duration::from_secs_f64(budget);
    let spec = begin_macro_spec(
        &planned,
        inner.boot_id,
        inner.config.dof,
        inner.config.gripper_index(),
        deadline,
    );
    let action_stamp = ActionStamp {
        arm: inner.core.id(),
        boot: inner.boot_id,
        admission: stamp,
        config_revision: planned.input.workspace_revision,
        calibration_revision: None,
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: None,
        gripper_calib_revision: None,
        power_budget_revision: None,
        parent_generation: 0,
        deadline: Instant::now() + DEFAULT_ACTION_DEADLINE,
    };
    let owner_ctx = OwnerCheckCtx::for_legacy(inner);
    let id = install_begin_macro(
        inner,
        &action_stamp,
        &owner_ctx,
        &spec,
        planned.request.tag.clone(),
        None,
    )
    .map_err(|r| r.into_arm_error(inner))?;
    let duration = expected_duration(&planned)
        + inner.approach_estimate_s("place_final", planned.request.approach);
    spawn_with_deadline(supervisor.clone(), id, planned, stamp, deadline, budget);
    Ok((id, duration))
}

/// Start a place (tests, in-process agents): caller passes the `AdmissionStamp` captured at
/// admission (never re-sampled internally). Prepares via [`prepare_from_snapshot`], plans,
/// validates `stamp` under the owner lock through [`begin_with_stamp`], and spawns the
/// orchestrator. Returns (action id, expected duration).
pub async fn start(supervisor: &Arc<ArmSupervisor>, stamp: crate::supervisor::AdmissionStamp, body: &Value) -> Result<(u64, f64), ApiError> {
    let snap = crate::rt_core::requests::actions::ActionSnapshot::capture(
        supervisor,
        stamp,
        Instant::now() + crate::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
    )
    .await?;
    let pending = prepare_from_snapshot(&snap, body, stamp.estop_epoch)?;
    if pending.suction.is_some() {
        crate::grasp::check_suction_tool_io_ready(supervisor)?;
    }
    let planned = tokio::task::spawn_blocking(move || plan(pending)).await
        .map_err(|e| ArmError::Internal(format!("planner task failed: {e}")))??;
    let mut inner = supervisor.inner().write().await;
    Ok(begin_with_stamp(&mut inner, stamp, supervisor, planned)?)
}

/// Production broker-to-worker handoff for `place` on `OWNER_EXECUTOR` (A7 / P-F1):
/// submits `BeginMacro` carrying the caller's original `AdmissionStamp` and exact absolute
/// `deadline`, then spawns the orchestrator with the accepted parent `ActionId`, original
/// `stamp`, and exact `deadline` (0 `SupervisorLock`).
pub async fn begin_executor(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    planned: PlannedPlace,
) -> Result<(u64, f64), ArmError> {
    let ((id, duration), guard) = begin_executor_inner(
        supervisor,
        stamp,
        planned,
        crate::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOrGlobal,
        false,
        None,
    )
    .await?;
    let _ = guard.confirm_enqueued();
    Ok((id, duration))
}

pub(crate) async fn begin_executor_ws(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    planned: PlannedPlace,
    wire_tracker: Arc<crate::rt_core::reply_router::WsWireAckTracker>,
) -> Result<((u64, f64), crate::rt_core::reply_router::AckCommitGuard), ArmError> {
    begin_executor_inner(
        supervisor,
        stamp,
        planned,
        crate::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
        true,
        Some(wire_tracker),
    )
    .await
}

async fn begin_executor_inner(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    planned: PlannedPlace,
    policy: crate::rt_core::reply_router::ExternalDestinationPolicy,
    require_ack_commit: bool,
    wire_tracker: Option<Arc<crate::rt_core::reply_router::WsWireAckTracker>>,
) -> Result<((u64, f64), crate::rt_core::reply_router::AckCommitGuard), ArmError> {
    use crate::rt_core::requests::actions::{ActionStamp, DEFAULT_ACTION_DEADLINE};
    if planned.suction.is_some() {
        crate::grasp::check_suction_tool_io_ready(supervisor)?;
    }
    let handle = supervisor.executor_handle().ok_or_else(|| ArmError::Rejected {
        status: 503,
        code: "EXECUTOR_UNAVAILABLE".into(),
        message: "RT executor is not active".into(),
    })?;
    let boot = handle.boot();
    let arm = supervisor
        .hub()
        .latest()
        .map_or(crate::rt_core::ids::ArmId::LOCAL, |s| s.rt.owner.arm);
    let now = Instant::now();
    let budget = expected_duration(&planned) * 2.0 + 20.0;
    let deadline = now + Duration::from_secs_f64(budget);
    let (dof, gripper_idx) = supervisor
        .hub()
        .prep_env()
        .map_or((planned.input.limits.len(), planned.input.limits.len().checked_sub(1)), |e| {
            (e.config.dof, e.config.gripper_index())
        });
    let mut spec = begin_macro_spec(&planned, boot, dof, gripper_idx, deadline);
    spec.admission_request_id = stamp.request_id;
    let action_stamp = ActionStamp {
        arm,
        boot,
        admission: stamp,
        config_revision: planned.input.workspace_revision,
        calibration_revision: None,
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: None,
        gripper_calib_revision: None,
        power_budget_revision: None,
        parent_generation: 0,
        deadline: now + DEFAULT_ACTION_DEADLINE,
    };
    let (id, _req_id, ack_guard) = crate::macro_action::begin_macro_executor_with_barrier(
        supervisor,
        &action_stamp,
        spec,
        action_stamp.deadline,
        policy,
        require_ack_commit,
        wire_tracker,
    )
    .await?;
    let approach_extra = supervisor
        .hub()
        .prep_env()
        .and_then(|env| env.approach_plan("place_final", planned.request.approach).ok())
        .map_or(0.0, |p| {
            (1.875 * f64::from(p.policy.delta_rad()) / f64::from(p.policy.speed_rad_s))
                .max(crate::backlash::MIN_SEGMENT_S)
                + 0.5
        });
    let duration = expected_duration(&planned) + approach_extra;
    spawn_with_deadline(supervisor.clone(), id, planned, stamp, deadline, budget);
    Ok(((id, duration), ack_guard))
}

/// Spawn the orchestrator for an action begun with `SupervisorInner::begin_macro(stamp, "place", ..)`.
pub fn spawn(supervisor: Arc<ArmSupervisor>, id: u64, planned: PlannedPlace, stamp: crate::supervisor::AdmissionStamp) {
    let budget = expected_duration(&planned) * 2.0 + 20.0;
    let deadline = Instant::now() + Duration::from_secs_f64(budget);
    spawn_with_deadline(supervisor, id, planned, stamp, deadline, budget);
}

/// Spawn the `place` orchestrator with an explicit pre-committed `deadline` and `budget` (broker handoff).
pub fn spawn_with_deadline(
    supervisor: Arc<ArmSupervisor>,
    id: u64,
    planned: PlannedPlace,
    stamp: crate::supervisor::AdmissionStamp,
    deadline: Instant,
    budget: f64,
) {
    tokio::spawn(run(supervisor, id, planned, stamp, deadline, budget));
}

async fn phases(ctx: &MacroCtx, planned: &PlannedPlace) -> Result<(), Stop> {
    let req = &planned.request;
    let speed = req.speed();
    let is_5dof = planned.input.arm.arm_dof() == 5;
    let yaw_free = is_5dof && req.auto_yaw.unwrap_or(req.orientation.is_none());

    ctx.phase("lift", 0.05).await?;
    let p = ctx.tcp_pose().await.p;
    let z = lift_z(p[2], req);
    if z - p[2] > LIFT_EPS_M {
        ctx.move_arm_staged_in_with_table(
            GoalFrame::Tcp,
            "lift",
            GoalSpec::AbsoluteEx { p: [p[0], p[1], z], r: None, auto_yaw: yaw_free },
            speed,
            None,
            planned.table_clearance.clone(),
        )
        .await
        .map_err(|(s, _)| s)?;
    }

    ctx.phase("approach", 0.2).await?;
    let outward = |spec: GoalSpec| if req.yaw_outward { GoalSpec::YawOutward(Box::new(spec)) } else { spec };
    ctx.move_arm_staged_in_with_table(
        GoalFrame::Tcp,
        "approach",
        outward(GoalSpec::AbsoluteEx { p: above(req), r: Some(planned.r_place), auto_yaw: yaw_free }),
        speed,
        None,
        planned.table_clearance.clone(),
    )
    .await
    .map_err(|(s, _)| s)?;

    ctx.phase("descend", 0.55).await?;
    let r_descend = if yaw_free && req.orientation.is_none() { None } else { Some(planned.r_place) };
    if let Some(ref sc) = planned.suction {
        // Suction final vertical descent: rigid-only envelope + compliant-lip overtravel floor
        // allowance + 50 Hz J2/J3 ContactGuard so thin workpieces reach the table without
        // WORKSPACE_VIOLATION while rigid hardware stays strictly above floor_z_m / table+5mm.
        let final_approach = crate::macro_action::FinalApproach {
            use_: "place_final",
            request: req.approach,
            rules: crate::backlash::DescentRules {
                table: sc.rigid_table_clearance.clone(),
                ..crate::backlash::DescentRules::tcp_at(planned.input.tcp_offset)
            },
        };
        let lim = sc.contact_stop_nm as f32;
        let mut max_residual_nm = [0.0; crate::rt_core::mailbox::MAX_DOF];
        max_residual_nm[1] = lim;
        max_residual_nm[2] = lim;
        let guard = crate::macro_action::ContactGuard {
            max_residual_nm,
            stop_code: None,
        };
        let compliant = crate::grasp::suction_compliant_descent(
            planned.input.tcp_offset,
            sc.physical_contact_end_m,
            &sc.spec,
        );
        ctx.move_arm_staged_in_with_table_guarded_compliant(
            GoalFrame::Tcp,
            "descend",
            outward(GoalSpec::AbsoluteEx { p: req.target, r: r_descend, auto_yaw: yaw_free }),
            speed,
            Some(final_approach),
            sc.rigid_table_clearance.clone(),
            Some(guard),
            Some(compliant),
        )
        .await
        .map_err(|(s, _)| s)?;
    } else {
        // same-side approach (`place_final`, src/backlash.rs): the descent ends at the pre-target, the
        // short segment (phase final_approach) reaches the target, never rising to it from below
        let final_approach = crate::macro_action::FinalApproach {
            use_: "place_final",
            request: req.approach,
            rules: crate::backlash::DescentRules {
                table: planned.table_clearance.clone(),
                ..crate::backlash::DescentRules::tcp_at(planned.input.tcp_offset)
            },
        };
        ctx.move_arm_with_in(GoalFrame::Tcp, "descend", outward(GoalSpec::AbsoluteEx { p: req.target, r: r_descend, auto_yaw: yaw_free }), speed, Some(final_approach)).await?;
    }

    if req.release {
        if let Some(ref sc) = planned.suction {
            ctx.phase("release", 0.75).await?;
            let Some(rt) = ctx.sup.tool_io() else {
                return Err(crate::macro_action::fail(
                    "TOOL_IO_NOT_READY",
                    "Suction tool I/O runtime is not attached",
                ));
            };
            let obs = rt.observation();
            if obs.link != "ready" {
                return Err(crate::macro_action::fail(
                    "TOOL_IO_NOT_READY",
                    format!("Suction tool I/O is not ready for place release (link={})", obs.link),
                ));
            }
            // Wait the full physical vent_ms BEFORE retreating; NEVER follow release with emergency_cut!
            rt.release_all_and_wait_vent(sc.spec.vent_ms)
            .await
            .map_err(|e| {
                crate::macro_action::fail(
                    "TOOL_IO_ERROR",
                    format!("Suction release/vent failed: {e}"),
                )
            })?;
            ctx.check().await?;
        } else {
            ctx.gripper_phase("open", 0.75, GripperCommand::Open).await?;
        }
    }

    if req.retreat {
        ctx.phase("retreat", 0.85).await?;
        let p = ctx.tcp_pose().await.p;
        ctx.move_arm_staged_in_with_table(
            GoalFrame::Tcp,
            "retreat",
            GoalSpec::AbsoluteEx { p: [p[0], p[1], p[2] + req.approach_m], r: None, auto_yaw: yaw_free },
            speed,
            None,
            planned.table_clearance.clone(),
        )
        .await
        .map_err(|(s, _)| s)?;
    }
    Ok(())
}

async fn run(
    sup: Arc<ArmSupervisor>,
    id: u64,
    planned: PlannedPlace,
    stamp: crate::supervisor::AdmissionStamp,
    deadline: Instant,
    budget: f64,
) {
    use crate::rt_core::requests::actions::{FinishState, HeldUpdate};
    let ctx = MacroCtx {
        sup: sup.clone(),
        id,
        stamp,
        deadline,
        phase_timeout_s: PHASE_TIMEOUT_S,
        timeout_code: "PLACE_TIMEOUT",
        timeout_message: format!("Place did not finish within {budget:.0} s"),
    };
    let result = phases(&ctx, &planned).await;
    match result {
        // released: the jaws are open, nothing is held
        Ok(()) => {
            ctx.finish(
                FinishState::Done,
                None,
                None,
                planned.request.release.then_some(false),
                None,
                if planned.request.release {
                    HeldUpdate::Clear
                } else {
                    HeldUpdate::Unchanged
                },
            )
            .await;
        }
        Err(Stop::Fail(code, message)) => {
            ctx.finish(
                FinishState::Failed,
                Some(&code),
                Some(message),
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
        Err(Stop::Cancelled) => {
            ctx.finish(
                FinishState::Cancelled,
                None,
                None,
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
    }
    if !ctx.is_executor() {
        let inner = sup.inner().read().await;
        if let Some(a) = inner.last_action.as_ref().filter(|a| a.id == id) {
            let code = a.code.as_deref().unwrap_or(if a.state == "done" { "OK" } else { &a.state });
            let worst = a.motions.iter().max_by(|x, y| x.track_mm.total_cmp(&y.track_mm));
            tracing::info!("Place {id} {code}: phase_ms {:?}, worst motion {:?}", a.phase_ms, worst);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::ArmConfig;
    use crate::poses::NamedPose;

    #[test]
    fn parse_place_rejects_cached_only_pose_under_non_stock_tool_and_accepts_legacy_stock() {
        let cached_pose = NamedPose {
            id: "legacy_bin".into(),
            name: "legacy_bin".into(),
            positions: vec![],
            tcp: Some(crate::poses::PoseTcp {
                position: [0.22, 0.0, 0.12],
                rpy: [0.0, std::f64::consts::FRAC_PI_2, 0.0],
            }),
            saved_at_ms: 1,
            profile_id: None,
            arm_dof: Some(6),
            gripper_joint: Some(6),
            joint_names: None,
            stale: None,
            tool_id: None,
            tool_config_digest: None,
        };

        let mut stock_sup = SupervisorInner::new(ArmConfig::rebot_dm());
        stock_sup.poses.list.poses.push(cached_pose.clone());
        let ok_req = parse_place(&stock_sup, &serde_json::json!({"pose": "legacy_bin"}))
            .expect("legacy stock-on-stock cached pose must remain accepted");
        assert_eq!(ok_req.target, [0.22, 0.0, 0.12]);

        let mut non_stock_cfg = ArmConfig::rebot_dm();
        non_stock_cfg.active_tool.is_stock = false;
        non_stock_cfg.active_tool.id = "soft_finray_gripper".into();
        non_stock_cfg.active_tool.config_digest = "v1:test".into();
        let mut tool_sup = SupervisorInner::new(non_stock_cfg);
        tool_sup.poses.list.poses.push(cached_pose);
        let err = parse_place(&tool_sup, &serde_json::json!({"pose": "legacy_bin"})).unwrap_err();
        assert!(
            matches!(err, ArmError::Motion(MotionError::InvalidCommand(ref m)) if m.contains("no valid joint vector")),
            "expected INVALID_COMMAND on cached-only pose with non-stock tool, got {err:?}"
        );
    }
}
