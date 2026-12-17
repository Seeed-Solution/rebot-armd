//! Image-based visual servoing on a segmented object. All target coordinates in
//! the tracker are normalized. Oriented box dimensions are in exposure pixels.
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::time::{Duration, Instant};

use super::GraspOutcome;
use crate::grasp::{
    box_centre, table_violation, CamModel, DetectionFrame, GraspRequest, GraspSetup, MaskFocus,
    Orchestrator, PendingGrasp, PlannedGrasp, Planner, TABLE_CLEARANCE_M,
};
mod mask_geometry;
use crate::kinematics::{self as k, Mat3, Pose, Vec3};
use crate::macro_action::{arm_fail, fail, ContactGuard, FinalApproach, Stop, SubDone};
use crate::model::{ArmConfig, GripperPolicy, PlanningScope};
use crate::motion::{self, GoalFrame, GoalSpec, MotionError, PlanInput, Speed};
use crate::supervisor::ArmError;
use mask_geometry::Selector;

pub(in crate::grasp) fn availability(config: &ArmConfig) -> Result<(), String> {
    if config.active_tool.kind != "gripper" {
        return Err("requires a gripper tool".into());
    }
    Planner::Adaptive.availability(config)?;
    if !config
        .gripper_policy
        .as_ref()
        .is_some_and(GripperPolicy::is_calibrated)
    {
        return Err("requires calibrated gripper_policy.jaw_opening".into());
    }
    if config.camera_mount.offset_m.is_none() {
        return Err("requires camera_mount.offset_m for jaw width verification".into());
    }
    Ok(())
}

pub(in crate::grasp) fn plan(pending: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
    let input = pending.input;
    let request = *pending.request;
    if pending.suction || input.arm.arm_dof() != 6 || input.limits.len() != 7 {
        return Err(
            MotionError::Unsupported("ibvs_mask requires a 6-DOF arm and gripper".into()).into(),
        );
    }
    motion::check_planning_limits_f64(
        &input.q0,
        &input.limits,
        PlanningScope::first_n(6),
        Some(0.0),
    )?;
    let pose = input.arm.fk(&input.q0);
    let cam = CamModel::resolved(&input.arm, &request.setup, &input.cam, &request.view);
    // Validate a stationary Cartesian path with the configured IK, workspace and limits.
    // The first motion depends on the next camera exposure.
    let speed = Speed {
        linear: request.setup.approach_speed_mps,
        angular: motion::DEFAULT_ANGULAR_RPS,
    };
    motion::plan_cartesian(&input, pose, speed)?;
    let z = request.setup.table_z_m + request.setup.grasp_height_m;
    let pixel = cam.to_px(box_centre(&request.box_norm));
    let tcp = motion::end_to_tcp(&pose, &input.tcp_offset);
    let target = cam
        .plane_point(&pose, pixel, z)
        .unwrap_or([tcp.p[0], tcp.p[1], z]);
    Ok(PlannedGrasp {
        input,
        request,
        target,
        approach_duration: 0.0,
        camera_down: false,
        transition_duration: 0.0,
        tool_tilt_deg: 0.0,
        mode: None,
        adaptive: None,
        jaw: None,
        suction: false,
        multiview: None,
        evidence_from: "single_view",
        multiview_fallback_reason: None,
        fresh_target_gate: pending.fresh_target_gate,
        fresh_target_verified: false,
        selection_measurement: None,
    })
}

fn wrap_half_pi(v: f64) -> f64 {
    (v + FRAC_PI_2).rem_euclid(PI) - FRAC_PI_2
}
fn wrap_pi(v: f64) -> f64 {
    (v + PI).rem_euclid(TAU) - PI
}

#[derive(Clone, Copy, Debug)]
struct IbvsFeature {
    source_index: usize,
    center_u_norm: f64,
    center_v_norm: f64,
    area_norm: f64,
    major_len_px: f64,
    minor_len_px: f64,
    grasp_angle_rad: f64,
    image_w: f64,
    image_h: f64,
}

fn select_mask<'a>(
    frame: &'a DetectionFrame,
    selector: Selector<'_>,
) -> Result<Option<(&'a str, IbvsFeature)>, Stop> {
    let [image_w, image_h] = frame.image_size_px;
    mask_geometry::select(&frame.detections, frame.image_size_px, selector)
        .map_err(|_| {
            fail(
                "TARGET_AMBIGUOUS",
                "Multiple masks match the selected object",
            )
        })
        .map(|hit| {
            hit.map(|f| {
                (
                    f.label,
                    IbvsFeature {
                        source_index: f.source_index,
                        center_u_norm: f.center[0],
                        center_v_norm: f.center[1],
                        area_norm: f.area,
                        major_len_px: f.major_px,
                        minor_len_px: f.minor_px,
                        grasp_angle_rad: f.jaw_angle,
                        image_w,
                        image_h,
                    },
                )
            })
        })
}

fn predict_ibvs_feature(
    prev_pose: &Pose,
    cur_pose: &Pose,
    prev: &IbvsFeature,
    cam: &CamModel,
    z_plane: f64,
) -> (f64, f64, f64) {
    let unchanged = (prev.center_u_norm, prev.center_v_norm, prev.area_norm);
    let px = cam.to_px([prev.center_u_norm, prev.center_v_norm]);
    let origin = cam.origin(prev_pose);
    let ray = k::unit(&cam.ray_world_per_z(prev_pose, px));
    if !(ray[2] < -0.15 && origin[2] > z_plane + 0.03) {
        return unchanged;
    }
    let t = ((z_plane - origin[2]) / ray[2]).clamp(0.06, 0.80);
    let world = k::add(&origin, &ray.map(|v| v * t));
    let depth = |pose: &Pose| {
        k::dot(
            &k::column(&cam.rotation(pose), 2),
            &k::sub(&world, &cam.origin(pose)),
        )
    };
    let d_cur = depth(cur_pose);
    if d_cur <= 0.04 {
        return unchanged;
    }
    let Some(projected) = cam.project(cur_pose, &world) else {
        return unchanged;
    };
    let [u, v] = cam.to_norm(projected);
    if ![u, v].iter().all(|v| (-0.25..=1.25).contains(v)) {
        return unchanged;
    }
    let d_prev = depth(prev_pose);
    let scale = if d_prev > 0.04 {
        (d_prev / d_cur).powi(2).clamp(0.5, 2.5)
    } else {
        1.0
    };
    (u, v, prev.area_norm * scale)
}

fn track_ibvs_detection(
    pred_u: f64,
    pred_v: f64,
    pred_area: f64,
    target_label: &str,
    frame: &DetectionFrame,
) -> Result<Option<IbvsFeature>, Stop> {
    track_ibvs_detection_with_limits(
        pred_u,
        pred_v,
        pred_area,
        target_label,
        frame,
        0.18,
        0.35,
        2.8,
    )
}

fn track_ibvs_detection_with_limits(
    pred_u: f64,
    pred_v: f64,
    pred_area: f64,
    target_label: &str,
    frame: &DetectionFrame,
    max_dist: f64,
    min_ratio: f64,
    max_ratio: f64,
) -> Result<Option<IbvsFeature>, Stop> {
    select_mask(
        frame,
        Selector::Track {
            label: target_label,
            predicted: [pred_u, pred_v],
            area: pred_area,
            limits: (max_dist, min_ratio, max_ratio),
        },
    )
    .map(|hit| hit.map(|(_, f)| f))
}

fn acquire<'a>(
    request: &GraspRequest,
    frame: &'a DetectionFrame,
) -> Result<Option<(&'a str, IbvsFeature)>, Stop> {
    let selector = match request.point_norm {
        Some(point) => Selector::Click {
            point,
            label: (!request.anonymous_click).then_some(request.label.as_str()),
        },
        None => Selector::Box {
            bounds: request.box_norm,
            label: &request.label,
        },
    };
    select_mask(frame, selector)
}

fn confirmed_label<'a>(
    req: &GraspRequest,
    focus: &MaskFocus,
    frame: &'a DetectionFrame,
    feature: IbvsFeature,
) -> Result<&'a str, Stop> {
    let label = frame
        .detections
        .get(feature.source_index)
        .ok_or_else(target_lost)?
        .label
        .as_str();
    if label.trim().is_empty()
        || label == "obj"
        || focus.label.as_deref() != Some(label)
        || (!req.anonymous_click && req.label != label)
    {
        return Err(target_lost());
    }
    Ok(label)
}

fn base_yaw(p: Vec3, fallback: f64) -> f64 {
    if p[0].hypot(p[1]) >= 0.05 {
        p[1].atan2(p[0])
    } else {
        fallback
    }
}

fn ibvs_grasp_rotation(yaw: f64, pitch: f64, jaw_roll: f64) -> Mat3 {
    k::rpy_to_r(jaw_roll, pitch, yaw)
}

fn ibvs_jaw_roll(grasp_angle_rad: f64) -> f64 {
    wrap_half_pi(grasp_angle_rad)
}

#[derive(Debug)]
enum CenteringStep {
    Descend,
    Move(Pose),
}

#[derive(Clone, Copy)]
struct CenteringTarget {
    reference: [f64; 2],
    pitch: f64,
    cam_tilt: f64,
    max_iterations: usize,
    max_step_m: f64,
}

impl CenteringTarget {
    fn new(s: &GraspSetup) -> Self {
        let tilt = s.camera_tilt_deg.abs();
        Self {
            reference: if tilt < 5.0 && s.grip_pixel_norm != [0.5, 0.5] {
                s.grip_pixel_norm
            } else {
                [0.5, 0.49]
            },
            pitch: (90.0 - tilt).clamp(35.0, 80.0).to_radians(),
            cam_tilt: tilt.to_radians(),
            max_iterations: s.max_iterations as usize,
            max_step_m: s.max_step_m,
        }
    }

    fn error(self, f: &IbvsFeature) -> [f64; 2] {
        [
            f.center_u_norm - self.reference[0],
            f.center_v_norm - self.reference[1],
        ]
    }

    fn near_aligned(self, feat: &IbvsFeature, pose: &Pose, effective_close_height: f64) -> bool {
        let [eu, ev] = self.error(feat);
        let [_, pitch, _] = k::r_to_rpy(&pose.r);
        eu.hypot(ev) <= 0.055
            && (pitch - self.pitch).abs() <= 8f64.to_radians()
            && pose.p[2] <= effective_close_height + 0.035
    }
}

#[derive(Clone, Copy, Default)]
struct CenteringProgress {
    iter: usize,
    min_centering_z: Option<f64>,
    damped_after_backtrack: bool,
}

impl CenteringProgress {
    fn effective_close_height(self, floor_z: f64) -> f64 {
        let close_height = (floor_z + 0.09).max(0.11);
        self.min_centering_z
            .map_or(close_height, |z| close_height.max(z))
    }

    fn backtracked(&mut self, lost_z: f64, back_z: f64) {
        if lost_z < back_z - 0.005 {
            self.min_centering_z = Some(self.min_centering_z.map_or(back_z, |z| z.max(back_z)));
        }
        self.damped_after_backtrack = true;
    }
}

fn ibvs_centering_step(
    pose: &Pose,
    feat: &IbvsFeature,
    cam: &CamModel,
    floor_z: f64,
    target: CenteringTarget,
    progress: CenteringProgress,
) -> Result<CenteringStep, Stop> {
    let [_, pitch, yaw] = k::r_to_rpy(&pose.r);
    let [eu, ev] = target.error(feat);
    let err = eu.hypot(ev);
    let pitch_err = target.pitch - pitch;
    let deg = PI / 180.0;
    let effective_close_height = progress.effective_close_height(floor_z);
    let (err_tol, pitch_tol, step_scale) = if progress.damped_after_backtrack {
        (0.045, 8.0 * deg, 0.5)
    } else {
        (0.04, 6.0 * deg, 1.0)
    };
    if (pose.p[2] <= effective_close_height + 0.005
        && err <= err_tol
        && pitch_err.abs() <= pitch_tol)
        || (progress.iter >= 18
            && pose.p[2] <= effective_close_height + 0.025
            && err <= 0.055
            && pitch_err.abs() <= 8.0 * deg)
    {
        return Ok(CenteringStep::Descend);
    }
    if progress.iter >= target.max_iterations {
        return Err(fail(
            "CENTRING_FAILED",
            "IBVS centring reached max_iterations",
        ));
    }
    let dp = pitch_err.clamp(-12.0 * deg, 12.0 * deg);
    let next_yaw = yaw + wrap_pi(base_yaw(pose.p, yaw) - yaw).clamp(-15.0 * deg, 15.0 * deg);
    let h = (pose.p[2] - floor_z).clamp(0.06, 0.35);
    let gain = (0.65 * h).clamp(0.04, 0.22);
    let rotation = cam.rotation(pose);
    let mut dxy = [0.0; 2];
    for (axis, e) in [eu, ev].into_iter().enumerate() {
        let v = k::column(&rotation, axis);
        let len = v[0].hypot(v[1]);
        if len >= 1e-8 {
            for i in 0..2 {
                dxy[i] += gain * e * v[i] / len;
            }
        }
    }
    if dp.abs() > 0.01 {
        let cot = |p: f64| 1.0 / (p + target.cam_tilt).clamp(20.0 * deg, 89.0 * deg).tan();
        let forward = (h * (cot(pitch) - cot(pitch + dp))).clamp(-0.04, 0.045);
        dxy[0] += forward * yaw.cos();
        dxy[1] += forward * yaw.sin();
    }
    let scale = step_scale * target.max_step_m / dxy[0].hypot(dxy[1]).max(target.max_step_m);
    let mut dest = [
        pose.p[0] + scale * dxy[0],
        pose.p[1] + scale * dxy[1],
        pose.p[2],
    ];
    let r_now = pose.p[0].hypot(pose.p[1]);
    let r_next = dest[0].hypot(dest[1]);
    if err <= 0.08 && pitch_err.abs() <= 8.0 * deg && dest[2] > effective_close_height {
        dest[2] = (dest[2] - 0.035).max(effective_close_height);
    } else if r_next > 0.28 && r_next > r_now + 0.005 && dest[2] > effective_close_height + 0.04 {
        dest[2] = (dest[2] - 0.030).max(effective_close_height + 0.04);
    }
    Ok(CenteringStep::Move(Pose::new(
        ibvs_grasp_rotation(next_yaw, pitch + step_scale * dp, 0.0),
        dest,
    )))
}

fn bound_step(start: &Pose, goal: &mut Pose, max_step_m: f64) {
    let delta = k::sub(&goal.p, &start.p);
    let distance = k::norm(&delta);
    if distance > max_step_m {
        goal.p = k::add(&start.p, &delta.map(|v| v * (max_step_m / distance)));
    }
}

// Motion planning starts at the commanded joints. Tracking uses measured joints.
// A correction or recovery must satisfy the translation budget from both.
fn within_step(input: &PlanInput, measured: &Pose, goal: &Pose, limit: f64) -> bool {
    [measured.p, input.arm.fk(&input.q0).p]
        .iter()
        .all(|start| k::norm(&k::sub(&goal.p, start)) <= limit + 1e-12)
}

fn centering_candidates(pose: &Pose, next: Pose, effective_close_height: f64) -> Vec<Pose> {
    let mid = k::add(&pose.p, &next.p).map(|v| 0.5 * v);
    let from = k::r_to_rpy(&pose.r);
    let to = k::r_to_rpy(&next.r);
    let rotation = |scale: f64| {
        let [r, p, y] = std::array::from_fn(|i| from[i] + scale * wrap_pi(to[i] - from[i]));
        k::rpy_to_r(r, p, y)
    };
    let level_step = |scale: f64| {
        Pose::new(
            rotation(scale),
            [
                pose.p[0] + scale * (next.p[0] - pose.p[0]),
                pose.p[1] + scale * (next.p[1] - pose.p[1]),
                pose.p[2],
            ],
        )
    };
    let escape_rotation = |p, delta: f64| {
        ibvs_grasp_rotation(
            base_yaw(p, from[2]),
            (from[1].to_degrees() + delta)
                .clamp(20.0, 78.0)
                .to_radians(),
            0.0,
        )
    };
    let mut candidates = vec![
        next,
        Pose::new(rotation(0.5), mid),
        Pose::new(pose.r, next.p),
        Pose::new(pose.r, mid),
        Pose::new(escape_rotation(pose.p, 8.0), mid),
        Pose::new(escape_rotation(pose.p, -8.0), mid),
        Pose::new(pose.r, [mid[0], mid[1], pose.p[2] + 0.015]),
        level_step(0.25),
        level_step(0.125),
    ];
    if pose.p[2] > effective_close_height + 0.005 {
        let z1 = (pose.p[2] - 0.035).max(effective_close_height);
        let z2 = (pose.p[2] - 0.065).max(effective_close_height);
        candidates.extend([
            Pose::new(next.r, [next.p[0], next.p[1], z1]),
            Pose::new(rotation(0.5), [mid[0], mid[1], z1]),
            Pose::new(pose.r, [mid[0], mid[1], z2]),
            Pose::new(escape_rotation(mid, 8.0), [mid[0], mid[1], z1]),
            Pose::new(pose.r, [pose.p[0], pose.p[1], z1]),
        ]);
    }
    candidates
}

fn ibvs_forward_offset_with_base(base_m: f64, yaw: f64, roll: f64) -> f64 {
    (base_m + 0.032 * yaw.sin().abs() - 0.009 * roll.sin().abs()).clamp(-0.05, 0.06)
}

fn ibvs_descent_offset_xy(
    rot: &Mat3,
    yaw: f64,
    roll: f64,
    scale: f64,
    setup: &GraspSetup,
) -> [f64; 2] {
    let (sin_yaw, cos_yaw) = yaw.sin_cos();
    let forward = ibvs_forward_offset_with_base(setup.ibvs_forward_offset_m, yaw, roll);
    let lateral = setup.ibvs_lateral_offset_m;
    let roll_sin = roll.sin();
    let jaw_dir = || {
        let [x, y, _] = k::column(rot, 1);
        let len = x.hypot(y);
        if len < 1e-8 {
            [0.0; 2]
        } else {
            [x / len, y / len]
        }
    };
    // A negative ratio reverses the projected tool +Y axis for clockwise inner offsets.
    let (dir, ratio) = match setup.ibvs_roll_offset_dir.as_str() {
        "ccw_inner" => (jaw_dir(), (-roll_sin).max(0.0)),
        "cw_inner" => (jaw_dir(), -roll_sin.max(0.0)),
        "both_inner" => (jaw_dir(), -roll_sin),
        "ccw_left" => ([-sin_yaw, cos_yaw], (-roll_sin).max(0.0)),
        "ccw_right" => ([sin_yaw, -cos_yaw], (-roll_sin).max(0.0)),
        _ => ([0.0; 2], 0.0), // off
    };
    let mag = setup.ibvs_roll_offset_m * ratio;
    [
        (forward * cos_yaw - lateral * sin_yaw + mag * dir[0]) * scale,
        (forward * sin_yaw + lateral * cos_yaw + mag * dir[1]) * scale,
    ]
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct IbvsDescentCandidate {
    pitch: f64,
    roll: f64,
    offset_scale: f64,
    joint_margin: f64,
}

fn ibvs_descent_candidates(current_pitch: f64, want_roll: f64) -> Vec<IbvsDescentCandidate> {
    let steep = [90.0f64, 85.0, 75.0, 65.0].map(f64::to_radians);
    let shallow = [55f64.to_radians(), 52f64.to_radians(), current_pitch];
    let rolls = [want_roll, want_roll - PI.copysign(want_roll)];
    let mut out = Vec::new();
    let mut level = |pitches: &[f64], rolls: &[f64], scales: &[f64], joint_margin: f64| {
        for &pitch in pitches {
            for &roll in rolls {
                for &offset_scale in scales {
                    let candidate = IbvsDescentCandidate {
                        pitch,
                        roll,
                        offset_scale,
                        joint_margin,
                    };
                    if !out.contains(&candidate) {
                        out.push(candidate);
                    }
                }
            }
        }
    };
    level(&steep, &rolls, &[1.0], 0.015);
    level(&steep, &rolls, &[1.0], 0.0);
    level(&steep, &[0.5 * want_roll, 0.0], &[1.0], 0.0);
    level(&shallow, &[want_roll, 0.0], &[1.0, 0.5, 0.0], 0.0);
    out
}

fn max_width(configured: f64) -> f64 {
    if configured > 0.0 {
        configured
    } else {
        0.085
    }
}

mod aperture;
mod evidence;
pub(in crate::grasp) use evidence::{check_camera, check_generation};

fn lowest_offset_z(rot: &Mat3, envelope: &[Vec3]) -> f64 {
    envelope
        .iter()
        .map(|p| k::mat_vec(rot, p)[2])
        .fold(0.0, f64::min)
}

fn floor_z(setup: &GraspSetup, rot: &Mat3, envelope: &[Vec3]) -> f64 {
    setup.table_z_m + setup.grasp_height_m.max(TABLE_CLEARANCE_M) - lowest_offset_z(rot, envelope)
}

fn log_descent(
    grasp_id: u64,
    setup: &GraspSetup,
    envelope: &[Vec3],
    bottom: &Pose,
    pose: &Pose,
    feat: &IbvsFeature,
    progress: CenteringProgress,
) {
    let [roll, pitch, _] = k::r_to_rpy(&bottom.r);
    let [eu, ev] = CenteringTarget::new(setup).error(feat);
    let effective_close_height = progress.effective_close_height(floor_z(setup, &pose.r, envelope));
    tracing::info!(
        grasp_id,
        minor_len_px = feat.minor_len_px,
        eu,
        ev,
        err = eu.hypot(ev),
        iter = progress.iter,
        start_z_mm = pose.p[2] * 1000.0,
        close_z_mm = effective_close_height * 1000.0,
        pitch_deg = pitch.to_degrees(),
        roll_deg = roll.to_degrees(),
        table_z_mm = setup.table_z_m * 1000.0,
        grasp_h_mm = setup.grasp_height_m * 1000.0,
        lowest_mm = lowest_offset_z(&bottom.r, envelope) * 1000.0,
        bottom_z_mm = bottom.p[2] * 1000.0,
        "IBVS descent selected"
    );
}

fn within_margin(input: &PlanInput, q: &[f64; 6], margin: f64) -> bool {
    q.iter().zip(&input.limits).all(|(&v, limit)| {
        limit
            .effective_planning_range()
            .is_some_and(|(lo, hi)| v >= f64::from(lo) + margin && v <= f64::from(hi) - margin)
    })
}

fn solve_ik_multiseed(
    input: &PlanInput,
    goal_end: &Pose,
    q_seed: &[f64; 6],
    joint_margin: f64,
) -> Option<[f64; 6]> {
    let (lo, hi) = motion::ik_search_bounds(&input.limits, 6).ok()?;
    let mid: [f64; 6] = std::array::from_fn(|i| 0.5 * (lo[i] + hi[i]));
    let nudged = std::array::from_fn(|i| {
        let q = q_seed[i];
        if (q - lo[i]).min(hi[i] - q) <= 0.15 {
            (q + (mid[i] - q).clamp(-0.20, 0.20)).clamp(lo[i], hi[i])
        } else {
            q
        }
    });
    let mut base = nudged;
    base[0] = goal_end.p[1].atan2(goal_end.p[0]).clamp(lo[0], hi[0]);
    base[2..].copy_from_slice(&mid[2..]);
    let seeds = [*q_seed, nudged, base];
    for (i, seed) in seeds.iter().enumerate() {
        if seeds[..i].contains(seed) {
            continue;
        }
        let sol = input.arm.solve_dls(goal_end, seed, &lo, &hi, k::PAR.w);
        if sol.ok
            && within_margin(input, &sol.q, joint_margin)
            && input.ws.as_ref().is_none_or(|ws| {
                input
                    .arm
                    .workspace_violation_with_tcp(
                        &sol.q.map(|v| v as f32),
                        ws,
                        &input.cam,
                        input.tcp_offset,
                    )
                    .total
                    <= k::WORKSPACE_EPS
            })
        {
            return Some(sol.q);
        }
    }
    None
}

// IK checks alternate seeds at the goal. The sampled Cartesian path must also
// be executable from the real start, including the actual branch's joint margin.
fn checked_leg(
    input: &PlanInput,
    goal: Pose,
    margin: f64,
    setup: &GraspSetup,
    envelope: &[Vec3],
    linear: f64,
) -> Option<[f64; 6]> {
    let start = input.arm.fk(&input.q0);
    if table_violation(&start, &goal, envelope, setup.table_z_m).is_some() {
        return None;
    }
    solve_ik_multiseed(input, &goal, &input.q0, margin)?;
    let path = motion::plan_cartesian(
        input,
        goal,
        Speed {
            linear,
            angular: motion::DEFAULT_ANGULAR_RPS,
        },
    )
    .ok()?;
    crate::backlash::check_table_clear(
        &input.arm,
        envelope,
        setup.table_z_m + TABLE_CLEARANCE_M,
        path.q.iter().map(|q| q.as_slice()),
    )
    .ok()?;
    let q = path.last();
    let end = std::array::from_fn(|i| f64::from(q[i]));
    within_margin(input, &end, margin).then_some(end)
}

enum NextMotion {
    Center(Pose),
    Descend { pivot: Pose, bottom: Pose },
}

fn select_motion(
    input: &PlanInput,
    measured: Pose,
    feat: IbvsFeature,
    cam: &CamModel,
    setup: &GraspSetup,
    envelope: &[Vec3],
    progress: CenteringProgress,
) -> Result<NextMotion, Stop> {
    let target = CenteringTarget::new(setup);
    let floor = floor_z(setup, &measured.r, envelope);
    if let CenteringStep::Move(next) =
        ibvs_centering_step(&measured, &feat, cam, floor, target, progress)?
    {
        let effective_close_height = progress.effective_close_height(floor);
        for mut goal in centering_candidates(&measured, next, effective_close_height) {
            let goal_floor = floor_z(setup, &goal.r, envelope);
            goal.p[2] = goal.p[2].max(goal_floor);
            bound_step(&measured, &mut goal, setup.max_step_m);
            if goal.p[2] < goal_floor || !within_step(input, &measured, &goal, setup.max_step_m) {
                continue;
            }
            if poses_within(&goal, &measured, 1e-6, 1e-6) {
                continue;
            }
            if checked_leg(input, goal, 0.0, setup, envelope, setup.approach_speed_mps).is_some() {
                return Ok(NextMotion::Center(goal));
            }
        }
        if !target.near_aligned(&feat, &measured, effective_close_height) {
            let [eu, ev] = target.error(&feat);
            tracing::warn!(
                r_xy_mm = measured.p[0].hypot(measured.p[1]) * 1000.0,
                z_mm = measured.p[2] * 1000.0,
                close_z_mm = effective_close_height * 1000.0,
                pitch_deg = k::r_to_rpy(&measured.r)[1].to_degrees(),
                target_pitch_deg = target.pitch.to_degrees(),
                eu,
                ev,
                err = eu.hypot(ev),
                iter = progress.iter,
                next_r_xy_mm = next.p[0].hypot(next.p[1]) * 1000.0,
                next_z_mm = next.p[2] * 1000.0,
                "No reachable IBVS centring step"
            );
            return Err(fail("CENTRING_FAILED", "No reachable IBVS centring step"));
        }
    }
    plan_descent(input, measured, feat, setup, envelope)
}

fn plan_descent(
    input: &PlanInput,
    measured: Pose,
    feat: IbvsFeature,
    setup: &GraspSetup,
    envelope: &[Vec3],
) -> Result<NextMotion, Stop> {
    let [_, pitch, yaw] = k::r_to_rpy(&measured.r);
    let yaw = base_yaw(measured.p, yaw);
    let want_roll = ibvs_jaw_roll(feat.grasp_angle_rad);
    let mut descent_input = input.clone();
    for c in ibvs_descent_candidates(pitch, want_roll) {
        let rot = ibvs_grasp_rotation(yaw, c.pitch, c.roll);
        let floor = floor_z(setup, &rot, envelope);
        let [dx, dy] = ibvs_descent_offset_xy(&rot, yaw, c.roll, c.offset_scale, setup);
        let x = measured.p[0] + dx;
        let y = measured.p[1] + dy;
        let pivot = Pose::new(rot, [x, y, measured.p[2].max(floor)]);
        let Some(q) = checked_leg(input, pivot, 0.0, setup, envelope, setup.approach_speed_mps)
        else {
            continue;
        };
        descent_input.q0 = q;
        // The IK endpoint can round just below the table bound.
        for z in [floor, (floor + 0.001).min(pivot.p[2])] {
            let bottom = Pose::new(rot, [x, y, z]);
            if checked_leg(
                &descent_input,
                bottom,
                c.joint_margin,
                setup,
                envelope,
                setup.descend_speed_mps.min(0.025),
            )
            .is_some()
            {
                return Ok(NextMotion::Descend { pivot, bottom });
            }
        }
    }
    Err(fail(
        "IK_UNREACHABLE",
        "No IBVS descent candidate passed IK, workspace and table checks",
    ))
}

fn goal(pose: Pose) -> GoalSpec {
    GoalSpec::Absolute {
        p: pose.p,
        r: Some(pose.r),
    }
}

fn focus_box(u: f64, v: f64, half_w: f64, half_h: f64) -> [f64; 4] {
    [
        (u - half_w).clamp(0.0, 1.0),
        (v - half_h).clamp(0.0, 1.0),
        (u + half_w).clamp(0.0, 1.0),
        (v + half_h).clamp(0.0, 1.0),
    ]
}

// A completed child may have timed out while settling, or stopped at contact.
pub(super) fn require_settled(phase: &str, done: SubDone) -> Result<SubDone, Stop> {
    if done.settled != Some(true) {
        return Err(fail(
            "NOT_SETTLED",
            format!("IBVS {phase} finished without confirmed arm stability"),
        ));
    }
    Ok(done)
}

async fn move_settled(
    orch: &Orchestrator,
    phase: &str,
    dest: Pose,
    speed: f64,
) -> Result<SubDone, Stop> {
    let done = orch
        .move_arm_in(GoalFrame::EndLink, phase, goal(dest), speed)
        .await?;
    require_settled(phase, done)
}

async fn move_centring(
    orch: &Orchestrator,
    planned: &PlannedGrasp,
    dest: Pose,
) -> Result<(Instant, Option<Pose>), Stop> {
    let done = move_settled(orch, "centring", dest, orch.setup.approach_speed_mps).await?;
    let pose = evidence::settled_pose(orch, planned, &dest, done.at).await?;
    Ok((done.at + Duration::from_secs_f64(orch.setup.settle_delay_s), Some(pose)))
}

fn poses_within(a: &Pose, b: &Pose, position_m: f64, angle_rad: f64) -> bool {
    k::norm(&k::sub(&a.p, &b.p)) <= position_m && k::angle_between(&a.r, &b.r) <= angle_rad
}

async fn reachable_backtrack_pose(
    orch: &Orchestrator,
    input: &PlanInput,
    pose: Pose,
    tracked_history: &mut Vec<(Pose, IbvsFeature)>,
) -> Result<(Pose, IbvsFeature), Stop> {
    while let Some((back_pose, back_feat)) = tracked_history.pop() {
        if poses_within(&pose, &back_pose, 0.003, 0.02)
            || !within_step(input, &pose, &back_pose, orch.setup.max_step_m)
        {
            continue;
        }
        let input = input.clone();
        let setup = orch.setup.clone();
        let envelope = orch.envelope.clone();
        let reachable = tokio::task::spawn_blocking(move || {
            checked_leg(
                &input,
                back_pose,
                0.0,
                &setup,
                &envelope,
                setup.approach_speed_mps,
            )
            .is_some()
        })
        .await
        .map_err(|e| fail("INTERNAL", format!("IBVS planner failed: {e}")))?;
        if reachable {
            return Ok((back_pose, back_feat));
        }
    }
    Err(target_lost())
}

fn target_lost() -> Stop {
    fail(
        "TARGET_LOST",
        "IBVS target lost within the configured search limits",
    )
}

async fn gripper_move_phase(
    orch: &Orchestrator,
    policy: &GripperPolicy,
    width: f64,
    phase: &str,
    progress: f32,
    close_torque_nm: Option<f32>,
) -> Result<crate::macro_action::SubDone, Stop> {
    let j7 = policy.j7_for(width as f32);
    let fraction = (j7 - policy.closed_rad) / (policy.open_rad - policy.closed_rad);
    if !fraction.is_finite() {
        return Err(fail("UNSUPPORTED", "Invalid calibrated gripper range"));
    }
    orch.phase(phase, progress).await?;
    orch.gripper_move_with_torque(phase, f64::from(fraction.clamp(0.0, 1.0)), close_torque_nm)
        .await
}

pub(in crate::grasp) async fn execute(
    orch: &Orchestrator,
    planned: &PlannedGrasp,
    requires_lift_settled: bool,
) -> Result<GraspOutcome, Stop> {
    orch.sup.require_ibvs_simulation().await.map_err(arm_fail)?;
    let s = &orch.setup;
    let snap = orch.snapshot(orch.deadline).await?;
    check_camera(&snap.env, &planned.request).map_err(arm_fail)?;
    if orch.generation.is_none()
        || orch.instance_id.as_deref().is_none_or(str::is_empty)
        || !planned.request.view.accepts(orch.instance_id.as_deref())
    {
        return Err(fail(
            "DETECTION_UNAVAILABLE",
            "IBVS needs a camera instance and model generation",
        ));
    }
    let policy = orch
        .gripper_policy()
        .await
        .filter(GripperPolicy::is_calibrated)
        .ok_or_else(|| fail("NO_WIDTH_EVIDENCE", "IBVS requires calibrated jaw opening"))?;
    let max_w = max_width(s.max_grasp_width_m).min(f64::from(policy.opening_m(policy.open_rad)));
    let min_w = 0.025_f64.min(max_w);
    if !orch
        .held_width_m()
        .await
        .is_some_and(|w| (min_w..=max_w + 0.004).contains(&f64::from(w)))
    {
        gripper_move_phase(orch, &policy, 0.050_f64.min(max_w), "open", 0.02, None).await?;
    }
    let req = &planned.request;
    let mut focus = MaskFocus {
        label: (!req.anonymous_click).then(|| req.label.clone()),
        box_norm: req.box_norm,
        ttl_ms: 2000,
    };
    let mut after = req.frame_id;
    let mut not_before = Instant::now();
    let mut expected = None;
    let lost_timeout = Duration::from_secs_f64(s.lost_timeout_s);
    let mut lost_at = not_before + lost_timeout;
    let mut previous: Option<(Pose, IbvsFeature)> = None;
    let mut tracked_history: Vec<(Pose, IbvsFeature)> = Vec::new();
    let mut misses = 0;
    let mut backtrack_attempts: usize = 0;
    let mut total_backtracks: usize = 0;
    let mut progress = CenteringProgress::default();
    orch.phase("centring", 0.10).await?;
    loop {
        orch.set_mask_focus(focus.label.clone(), focus.box_norm, focus.ttl_ms)
            .await;
        let (frame, input, pose) = evidence::exposure(
            orch,
            planned,
            &mut after,
            &focus,
            not_before,
            lost_at,
            expected.as_ref(),
        )
        .await?;
        expected = Some(pose);
        let estimated = previous.map(|(prev_pose, prev)| {
            let (u, v, area) =
                predict_ibvs_feature(&prev_pose, &pose, &prev, &orch.cam, s.table_z_m + 0.02);
            IbvsFeature {
                center_u_norm: u,
                center_v_norm: v,
                area_norm: area,
                ..prev
            }
        });
        let feature = if let Some(est) = estimated {
            let (u, v, area) = (est.center_u_norm, est.center_v_norm, est.area_norm);
            let label = focus.label.as_deref().ok_or_else(target_lost)?;
            if misses < 3 {
                track_ibvs_detection(u, v, area, label, &frame)?
            } else {
                track_ibvs_detection_with_limits(u, v, area, label, &frame, 0.30, 0.20, 4.5)?
            }
        } else {
            acquire(req, &frame)?.map(|(label, feature)| {
                focus.label = Some(label.to_owned());
                feature
            })
        };
        let Some(feature) = feature else {
            misses += 1;
            if misses >= s.lost_frames || Instant::now() >= lost_at {
                return Err(target_lost());
            }
            if misses < 3 {
                continue;
            }
            if misses < (s.lost_frames / 2).max(4) || tracked_history.is_empty() {
                let center = estimated.map_or_else(
                    || req.point_norm.unwrap_or_else(|| box_centre(&req.box_norm)),
                    |est| [est.center_u_norm, est.center_v_norm],
                );
                focus.box_norm = focus_box(center[0], center[1], 0.12, 0.12);
                continue;
            }
            if progress.iter >= s.max_iterations as usize {
                return Err(fail(
                    "CENTRING_FAILED",
                    "IBVS backtracking reached max_iterations",
                ));
            }
            if backtrack_attempts >= 3 || total_backtracks >= 6 {
                return Err(target_lost());
            }
            let (back_pose, back_feat) =
                reachable_backtrack_pose(orch, &input, pose, &mut tracked_history).await?;
            tracing::warn!(
                "IBVS target lost, backtracking along the tracked trajectory to re-acquire"
            );
            if Instant::now() >= lost_at {
                return Err(target_lost());
            }
            (not_before, expected) = move_centring(orch, planned, back_pose).await?;
            progress.iter += 1;
            progress.backtracked(pose.p[2], back_pose.p[2]);
            previous = Some((back_pose, back_feat));
            focus.box_norm =
                focus_box(back_feat.center_u_norm, back_feat.center_v_norm, 0.12, 0.12);
            backtrack_attempts += 1;
            total_backtracks += 1;
            continue;
        };
        misses = 0;
        backtrack_attempts = 0;
        previous = Some((pose, feature));
        if tracked_history
            .last()
            .is_some_and(|(last, _)| poses_within(last, &pose, 0.002, 1f64.to_radians()))
        {
            tracked_history.pop();
        }
        tracked_history.push((pose, feature));
        let envelope = orch.envelope.clone();
        let cam = orch.cam.clone();
        let setup = s.clone();
        let motion = tokio::task::spawn_blocking(move || {
            select_motion(&input, pose, feature, &cam, &setup, &envelope, progress)
        })
        .await
        .map_err(|e| fail("INTERNAL", format!("IBVS planner failed: {e}")))??;
        match motion {
            NextMotion::Center(dest) => {
                (not_before, expected) = move_centring(orch, planned, dest).await?;
                progress.iter += 1;
                lost_at = not_before + lost_timeout;
                progress.damped_after_backtrack = false;
                let (u, v, _) =
                    predict_ibvs_feature(&pose, &dest, &feature, &orch.cam, s.table_z_m + 0.02);
                let half_w = (0.5 * feature.major_len_px / feature.image_w).max(0.03);
                let half_h = (0.5 * feature.major_len_px / feature.image_h).max(0.03);
                focus.box_norm = focus_box(u, v, half_w, half_h);
            }
            NextMotion::Descend { pivot, bottom } => {
                let label = confirmed_label(req, &focus, &frame, feature)?;
                log_descent(
                    orch.id,
                    s,
                    &orch.envelope,
                    &bottom,
                    &pose,
                    &feature,
                    progress,
                );
                let view = aperture::view(&frame, feature, pose)?;
                descend(orch, planned, &policy, max_w, view, pivot, bottom).await?;
                return Ok(GraspOutcome::new(
                    orch.close_and_lift_with_policy(planned, requires_lift_settled)
                        .await?,
                    label,
                    &req.setup,
                ));
            }
        }
    }
}

async fn descend(
    orch: &Orchestrator,
    planned: &PlannedGrasp,
    policy: &GripperPolicy,
    max_w: f64,
    view: crate::grasp::View,
    pivot: Pose,
    bottom: Pose,
) -> Result<(), Stop> {
    let s = &orch.setup;
    orch.phase("align", 0.55).await?;
    let aligned = move_settled(orch, "align", pivot, s.approach_speed_mps).await?;
    let settled = evidence::settled_pose(orch, planned, &pivot, aligned.at).await?;
    aperture::verify_preopen(orch, planned, policy, max_w, view, bottom, [pivot, settled]).await?;
    let speed = s.descend_speed_mps.min(0.025);
    let contact = s.descend_contact_stop_nm.map(|limit| {
        let mut max_residual_nm = [0.0; crate::rt_core::mailbox::MAX_DOF];
        max_residual_nm[1..=2].fill(limit as f32);
        ContactGuard {
            max_residual_nm,
            stop_code: None,
        }
    });
    let approach = FinalApproach {
        use_: "grasp_final",
        request: planned.request.approach,
        rules: crate::backlash::DescentRules::tcp_at(orch.tcp_offset),
    };
    orch.phase("descend", 0.75).await?;
    let (done, watch) = orch
        .move_arm_final_in_guarded(
            GoalFrame::EndLink,
            "descend",
            goal(bottom),
            speed,
            Some(approach),
            contact,
        )
        .await?;
    if watch.contact_joint.is_some() {
        let mut retreat = evidence::contact_pose(orch, planned, done.at).await?;
        retreat.p[2] += 0.006;
        // Contact ends descent early. Only a settled retreat permits closure.
        let lifted = move_settled(orch, "micro_lift", retreat, speed).await?;
        evidence::settled_pose(orch, planned, &retreat, lifted.at).await?;
    } else {
        require_settled("descend", done)?;
        evidence::settled_pose(orch, planned, &bottom, done.at).await?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
