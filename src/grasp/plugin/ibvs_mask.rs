//! Image-based visual servoing on a segmented object. All target coordinates in
//! the tracker are normalized. Oriented box dimensions are in exposure pixels.
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::time::{Duration, Instant};

use super::GraspStrategyPlugin;
use crate::grasp::{
    box_centre, iou, table_violation, BoxFuture, CamModel, Detection, DetectionFrame, GraspRequest,
    GraspSetup, MaskFocus, Orchestrator, PendingGrasp, PlannedGrasp, Planner, TABLE_CLEARANCE_M,
};
use crate::grasp_select::geometry::{centroid, signed_area, signed_dist};
use crate::kinematics::{self as k, Mat3, Pose, Vec3};
use crate::macro_action::{arm_fail, fail, ContactGuard, FinalApproach, Stop};
use crate::model::{ArmConfig, GripperPolicy, PlanningScope};
use crate::motion::{self, GoalFrame, GoalSpec, GripperCommand, MotionError, PlanInput, Speed};
use crate::mview_stereo::footprint::convex_hull;
use crate::supervisor::ArmError;

pub(super) struct IbvsMaskPlugin;

impl GraspStrategyPlugin for IbvsMaskPlugin {
    fn name(&self) -> &'static str {
        "ibvs_mask"
    }
    fn aliases(&self) -> &'static [&'static str] {
        &["ibvs"]
    }
    fn availability(&self, config: &ArmConfig) -> Result<(), String> {
        Planner::Adaptive.availability(config)
    }

    fn plan(&self, pending: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
        let input = pending.input;
        let request = *pending.request;
        if input.arm.arm_dof() != 6 || input.limits.len() != 7 {
            return Err(MotionError::Unsupported(
                "ibvs_mask requires a 6-DOF arm and gripper".into(),
            )
            .into());
        }
        motion::check_planning_limits_f64(
            &input.q0,
            &input.limits,
            PlanningScope::first_n(6),
            Some(0.0),
        )?;
        let pose = input.arm.fk(&input.q0);
        let cam = CamModel::assumed(&input.arm, &request.setup, &input.cam);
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
            multiview: None,
            evidence_from: "single_view",
            multiview_fallback_reason: None,
            fresh_target_gate: pending.fresh_target_gate,
            fresh_target_verified: false,
            selection_measurement: None,
        })
    }

    fn execute<'a>(
        &'a self,
        orch: &'a Orchestrator,
        planned: &'a PlannedGrasp,
    ) -> BoxFuture<'a, Result<(bool, Option<f32>), Stop>> {
        Box::pin(execute(orch, planned))
    }
}

fn wrap_half_pi(v: f64) -> f64 {
    (v + FRAC_PI_2).rem_euclid(PI) - FRAC_PI_2
}
fn wrap_pi(v: f64) -> f64 {
    (v + PI).rem_euclid(TAU) - PI
}

#[derive(Clone, Copy, Debug)]
struct IbvsFeature {
    center_u_norm: f64,
    center_v_norm: f64,
    area_norm: f64,
    major_len_px: f64,
    minor_len_px: f64,
    grasp_angle_rad: f64,
    image_w: f64,
    image_h: f64,
}

impl IbvsFeature {
    fn aspect(self) -> f64 {
        self.major_len_px / self.minor_len_px.max(1.0)
    }
}

fn spans(points: &[[f64; 2]], axis: f64) -> [f64; 2] {
    let (s, c) = axis.sin_cos();
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for &[x, y] in points {
        for (i, v) in [c * x + s * y, -s * x + c * y].into_iter().enumerate() {
            lo[i] = lo[i].min(v);
            hi[i] = hi[i].max(v);
        }
    }
    [hi[0] - lo[0], hi[1] - lo[1]]
}

fn min_area_axes(hull: &[[f64; 2]]) -> (f64, f64) {
    const TOL: f64 = 1e-6;
    let mut candidates = Vec::with_capacity(hull.len());
    let mut min_area = f64::INFINITY;
    for (p, q) in hull.iter().zip(hull.iter().cycle().skip(1)) {
        let theta = (q[1] - p[1]).atan2(q[0] - p[0]);
        let [a, b] = spans(hull, theta);
        let major = wrap_half_pi(if b > a { theta + FRAC_PI_2 } else { theta });
        let mut grasp = wrap_half_pi(major + FRAC_PI_2);
        if (a - b).abs() <= TOL * a.max(b) && major.abs() < grasp.abs() {
            grasp = major;
        }
        let area = a * b;
        min_area = min_area.min(area);
        candidates.push((area, major, grasp));
    }
    candidates
        .into_iter()
        .filter(|c| c.0 <= min_area * (1.0 + TOL))
        .min_by(|a, b| a.2.abs().total_cmp(&b.2.abs()))
        .map_or((0.0, 0.0), |(_, major, grasp)| (major, grasp))
}

fn analyze_detection(det: &Detection, [w, h]: [f64; 2]) -> Option<IbvsFeature> {
    if !(w.is_finite() && h.is_finite() && w > 0.0 && h > 0.0) {
        return None;
    }
    if let Some(Ok(pts)) = &det.contour_norm {
        let area_norm = signed_area(pts).abs();
        if pts.len() >= 3 && area_norm > 0.0 {
            let [u, v] = centroid(pts);
            let pixels: Vec<_> = pts.iter().map(|p| [p[0] * w, p[1] * h]).collect();
            let hull = convex_hull(&pixels);
            let (major, grasp_angle_rad) = min_area_axes(&hull);
            let [a, b] = spans(&hull, major);
            return Some(IbvsFeature {
                center_u_norm: u,
                center_v_norm: v,
                area_norm,
                major_len_px: a.max(b),
                minor_len_px: a.min(b),
                grasp_angle_rad,
                image_w: w,
                image_h: h,
            });
        }
    }
    let [x0, y0, x1, y1] = det.box_norm;
    let (bw, bh) = ((x1 - x0) * w, (y1 - y0) * h);
    if !(bw > 0.0 && bh > 0.0) {
        return None;
    }
    let [u, v] = box_centre(&det.box_norm);
    Some(IbvsFeature {
        center_u_norm: u,
        center_v_norm: v,
        area_norm: (x1 - x0) * (y1 - y0),
        major_len_px: bw.max(bh),
        minor_len_px: det
            .grasp_width_px
            .filter(|v| *v > 0.0)
            .unwrap_or(bw.min(bh)),
        grasp_angle_rad: det
            .angle_deg
            .map_or(0.0, |v| wrap_half_pi(v.to_radians() + FRAC_PI_2)),
        image_w: w,
        image_h: h,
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

fn matches_label(det: &Detection, label: &str) -> bool {
    label == "object" || det.label == label || det.label == "object"
}

fn track_ibvs_detection(
    pred_u: f64,
    pred_v: f64,
    pred_area: f64,
    prev_aspect: f64,
    target_label: &str,
    frame: &DetectionFrame,
) -> Option<IbvsFeature> {
    track_ibvs_detection_with_limits(
        pred_u,
        pred_v,
        pred_area,
        prev_aspect,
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
    prev_aspect: f64,
    target_label: &str,
    frame: &DetectionFrame,
    max_dist: f64,
    min_ratio: f64,
    max_ratio: f64,
) -> Option<IbvsFeature> {
    frame
        .detections
        .iter()
        .filter(|d| matches_label(d, target_label))
        .filter_map(|d| analyze_detection(d, frame.image_size_px))
        .filter_map(|f| {
            let ratio = f.area_norm / pred_area;
            let dist = (f.center_u_norm - pred_u).hypot(f.center_v_norm - pred_v);
            if !(min_ratio..=max_ratio).contains(&ratio) || dist > max_dist {
                return None;
            }
            let shape = if prev_aspect > 0.0 {
                (f.aspect() / prev_aspect).ln().abs()
            } else {
                0.0
            };
            Some((dist + 0.25 * ratio.ln().abs() + 0.15 * shape, f))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, f)| f)
}

// Use the actual mask containing the click. Its area can differ arbitrarily from the click ROI.
fn acquire(request: &GraspRequest, frame: &DetectionFrame) -> Option<IbvsFeature> {
    let candidates = frame
        .detections
        .iter()
        .filter(|d| matches_label(d, &request.label));
    candidates
        .clone()
        .filter_map(|d| {
            let overlap_score = if let Some(point) = request.point_norm {
                let [x0, y0, x1, y1] = d.box_norm;
                if !(x0..=x1).contains(&point[0]) || !(y0..=y1).contains(&point[1]) {
                    return None;
                }
                if let Some(Ok(pts)) = &d.contour_norm {
                    if pts.len() >= 3 && signed_dist(pts, point) > 1e-9 {
                        return None;
                    }
                }
                None
            } else {
                let overlap = iou(&request.box_norm, &d.box_norm);
                if overlap <= 0.0 {
                    return None;
                }
                Some(-overlap)
            };
            let feat = analyze_detection(d, frame.image_size_px)?;
            Some((overlap_score.unwrap_or(feat.area_norm), feat))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, f)| f)
        .or_else(|| {
            let [u, v] = request
                .point_norm
                .unwrap_or_else(|| box_centre(&request.box_norm));
            candidates
                .filter_map(|d| analyze_detection(d, frame.image_size_px))
                .filter_map(|feat| {
                    let dist = (feat.center_u_norm - u).hypot(feat.center_v_norm - v);
                    (dist <= 0.10).then_some((dist, feat))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, feat)| feat)
        })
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
    if progress.iter >= 22 {
        return Err(fail(
            "CENTRING_FAILED",
            "IBVS centring did not converge in 22 steps",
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
    let scale = step_scale * 0.045 / dxy[0].hypot(dxy[1]).max(0.045);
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

#[cfg(test)]
fn ibvs_forward_offset(yaw: f64, roll: f64) -> f64 {
    ibvs_forward_offset_with_base(0.005, yaw, roll).clamp(0.0, 0.030)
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

fn ibvs_pre_grasp_opening_m(
    tcp_z: f64,
    table_z_m: f64,
    minor_len_px: f64,
    fx: f64,
    fy: f64,
    max_grasp_width_m: f64,
    margin_m: f64,
) -> f64 {
    let depth = (tcp_z - table_z_m).clamp(0.06, 0.35);
    let est = minor_len_px * depth / (0.5 * (fx + fy).max(1.0));
    (est + margin_m).clamp(0.025, max_width(max_grasp_width_m).max(0.025))
}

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
            goal.p[2] = goal.p[2].max(floor_z(setup, &goal.r, envelope));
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

async fn move_centring(orch: &Orchestrator, dest: Pose) -> Result<Instant, Stop> {
    let done = orch
        .move_arm_in(
            GoalFrame::EndLink,
            "centring",
            goal(dest),
            orch.setup.approach_speed_mps,
        )
        .await?;
    Ok(done.at + Duration::from_secs_f64(orch.setup.settle_delay_s))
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
        if poses_within(&pose, &back_pose, 0.003, 0.02) {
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
        "IBVS target missing in seven consecutive fresh frames",
    )
}

async fn gripper_move_phase(
    orch: &Orchestrator,
    policy: &GripperPolicy,
    width: f64,
    phase: &str,
    progress: f32,
) -> Result<(), Stop> {
    let j7 = policy.j7_for(width as f32);
    let fraction = (j7 - policy.closed_rad) / (policy.open_rad - policy.closed_rad);
    if !fraction.is_finite() {
        return Err(fail("UNSUPPORTED", "Invalid calibrated gripper range"));
    }
    orch.phase(phase, progress).await?;
    orch.gripper_move(phase, f64::from(fraction.clamp(0.0, 1.0)))
        .await?;
    Ok(())
}

async fn execute(orch: &Orchestrator, planned: &PlannedGrasp) -> Result<(bool, Option<f32>), Stop> {
    let s = &orch.setup;
    let policy = orch
        .gripper_policy()
        .await
        .filter(GripperPolicy::is_calibrated);
    let mut max_w = max_width(s.max_grasp_width_m);
    if let Some(policy) = &policy {
        max_w = max_w.min(f64::from(policy.opening_m(policy.open_rad)));
        let min_w = 0.025_f64.min(max_w);
        if !orch
            .held_width_m()
            .await
            .is_some_and(|w| (min_w..=max_w + 0.004).contains(&f64::from(w)))
        {
            gripper_move_phase(
                orch,
                policy,
                0.050_f64.min(max_w).clamp(min_w, max_w),
                "open",
                0.02,
            )
            .await?;
        }
    } else {
        orch.gripper_phase("open", 0.02, GripperCommand::Open)
            .await?;
    }
    let req = &planned.request;
    let mut focus = MaskFocus {
        label: (req.label != "object").then(|| req.label.clone()),
        box_norm: req.box_norm,
        ttl_ms: 2000,
    };
    let mut after = req.frame_id;
    let mut not_before = Instant::now();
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
        let frame = orch.next_frame(&mut after, &focus, not_before).await?;
        let snap = orch.snapshot(orch.deadline).await?;
        let input = snap.plan_input_in(GoalFrame::EndLink).map_err(arm_fail)?;
        let pose = input.arm.fk_f32(&snap.measured_positions).ok_or_else(|| {
            fail(
                "OBSERVATION_UNAVAILABLE",
                "Invalid measured joints for mask tracking",
            )
        })?;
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
            if misses < 3 {
                track_ibvs_detection(u, v, area, est.aspect(), &req.label, &frame)
            } else {
                track_ibvs_detection_with_limits(
                    u,
                    v,
                    area,
                    est.aspect(),
                    &req.label,
                    &frame,
                    0.30,
                    0.20,
                    4.5,
                )
            }
        } else {
            acquire(req, &frame)
        };
        let Some(feature) = feature else {
            misses += 1;
            if misses < 3 {
                continue;
            }
            if misses <= 6 {
                let center = estimated.map_or_else(
                    || req.point_norm.unwrap_or_else(|| box_centre(&req.box_norm)),
                    |est| [est.center_u_norm, est.center_v_norm],
                );
                focus.box_norm = focus_box(center[0], center[1], 0.12, 0.12);
                continue;
            }
            if backtrack_attempts >= 3 || total_backtracks >= 6 {
                return Err(target_lost());
            }
            let (back_pose, back_feat) =
                reachable_backtrack_pose(orch, &input, pose, &mut tracked_history).await?;
            tracing::warn!(
                "IBVS target lost, backtracking along the tracked trajectory to re-acquire"
            );
            not_before = move_centring(orch, back_pose).await?;
            progress.backtracked(pose.p[2], back_pose.p[2]);
            previous = Some((back_pose, back_feat));
            focus.box_norm =
                focus_box(back_feat.center_u_norm, back_feat.center_v_norm, 0.12, 0.12);
            misses = 0;
            backtrack_attempts += 1;
            total_backtracks += 1;
            continue;
        };
        misses = 0;
        backtrack_attempts = 0;
        progress.iter += 1;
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
                not_before = move_centring(orch, dest).await?;
                progress.damped_after_backtrack = false;
                let (u, v, _) =
                    predict_ibvs_feature(&pose, &dest, &feature, &orch.cam, s.table_z_m + 0.02);
                let half_w = (0.5 * feature.major_len_px / feature.image_w).max(0.03);
                let half_h = (0.5 * feature.major_len_px / feature.image_h).max(0.03);
                focus.box_norm = focus_box(u, v, half_w, half_h);
            }
            NextMotion::Descend { pivot, bottom } => {
                log_descent(
                    orch.id,
                    s,
                    &orch.envelope,
                    &bottom,
                    &pose,
                    &feature,
                    progress,
                );
                descend(orch, req, policy.as_ref(), max_w, feature, pivot, bottom).await?;
                return orch.close_and_lift().await;
            }
        }
    }
}

async fn descend(
    orch: &Orchestrator,
    req: &GraspRequest,
    policy: Option<&GripperPolicy>,
    max_w: f64,
    feature: IbvsFeature,
    pivot: Pose,
    bottom: Pose,
) -> Result<(), Stop> {
    let s = &orch.setup;
    orch.phase("align", 0.55).await?;
    orch.move_arm_in(
        GoalFrame::EndLink,
        "align",
        goal(pivot),
        s.approach_speed_mps,
    )
    .await?;
    if let Some(policy) = policy {
        let width = ibvs_pre_grasp_opening_m(
            orch.tcp_pose().await.p[2],
            s.table_z_m,
            feature.minor_len_px,
            orch.cam.fx * feature.image_w / orch.cam.size[0],
            orch.cam.fy * feature.image_h / orch.cam.size[1],
            max_w,
            s.pre_open_margin_m,
        );
        gripper_move_phase(orch, policy, width.min(max_w), "preopen", 0.65).await?;
    }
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
        request: req.approach,
        rules: crate::backlash::DescentRules::tcp_at(orch.tcp_offset),
    };
    orch.phase("descend", 0.75).await?;
    let (_, watch) = orch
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
        let snap = orch.snapshot(orch.deadline).await?;
        let mut retreat = snap
            .env
            .config
            .arm_model
            .fk_f32(&snap.measured_positions)
            .ok_or_else(|| {
                fail(
                    "OBSERVATION_UNAVAILABLE",
                    "Invalid measured pose after contact",
                )
            })?;
        retreat.p[2] += 0.006;
        orch.move_arm_in(GoalFrame::EndLink, "micro_lift", goal(retreat), speed)
            .await?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grasp::{parse_detections, parse_grasp, DetectionSource};
    use crate::{ArmSupervisor, SupervisorInner};
    use serde_json::{json, Value};
    use std::sync::{Arc, Mutex};

    fn frame(items: Value) -> DetectionFrame {
        let now = Instant::now();
        DetectionFrame {
            frame_id: 1,
            captured_at: now,
            policy_captured_at: Some(now),
            image_size_px: [100.0; 2],
            detections: parse_detections(&items, [100.0; 2]),
            depth: None,
            model_generation: None,
            instance_id: None,
        }
    }

    fn cam() -> CamModel {
        CamModel {
            rec: k::rpy_to_r(PI, 0.0, 0.0),
            offset: [0.01, 0.0, 0.0],
            fx: 100.0,
            fy: 100.0,
            cx: 50.0,
            cy: 50.0,
            size: [100.0; 2],
        }
    }

    fn feature() -> IbvsFeature {
        IbvsFeature {
            center_u_norm: 0.5,
            center_v_norm: 0.49,
            area_norm: 0.01,
            major_len_px: 10.0,
            minor_len_px: 10.0,
            grasp_angle_rad: 0.0,
            image_w: 100.0,
            image_h: 100.0,
        }
    }
    fn near(x: f64, y: f64) {
        assert!((x - y).abs() < 1e-8, "{x} vs {y}");
    }

    struct MaskSequence {
        sup: Arc<ArmSupervisor>,
        frames: Vec<Value>,
        poses: Mutex<Vec<Pose>>,
        focus: Mutex<Vec<[f64; 4]>>,
    }

    impl DetectionSource for MaskSequence {
        fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
            Box::pin(async { Ok(true) })
        }
        fn set_inference(&self, _: bool) -> BoxFuture<'_, Result<(), String>> {
            unreachable!("continuous provider already enabled")
        }
        fn set_mask_focus(
            &self,
            label: Option<String>,
            roi: [f64; 4],
            ttl: u64,
        ) -> BoxFuture<'_, Result<(), String>> {
            assert!(label.is_none(), "point-click selection is class agnostic");
            if ttl > 0 {
                self.focus.lock().unwrap().push(roi);
            }
            Box::pin(async { Ok(()) })
        }
        fn next_frame(
            &self,
            after: Option<u64>,
            _: u64,
        ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
            Box::pin(async move {
                let inner = self.sup.inner().read().await;
                let pose = inner
                    .config
                    .arm_model
                    .fk_f32(&inner.measured_positions)
                    .unwrap();
                let mut poses = self.poses.lock().unwrap();
                let index = poses.len();
                poses.push(pose);
                let mut f = frame(self.frames.get(index).cloned().unwrap_or_else(|| json!([])));
                f.frame_id = after.unwrap_or(0) + 1;
                Ok(Some(f))
            })
        }
    }

    async fn run_mask_sequence(
        frames: Vec<Value>,
        mut config: ArmConfig,
        q: &[f32],
    ) -> Arc<MaskSequence> {
        use crate::rt_core::requests::actions::ActionSnapshot;
        config.gripper_policy.as_mut().unwrap().jaw_opening = Some(crate::model::JawOpening {
            calibrated: true,
            ..crate::model::JawOpening::sim_default()
        });
        let sup = Arc::new(ArmSupervisor::new(config));
        let stamp = {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.commanded_positions = q.to_vec();
            inner.measured_positions = q.to_vec();
            inner.target_positions = q.to_vec();
            inner.current_admission_stamp()
        };
        let deadline = Instant::now() + Duration::from_secs(15);
        let snap = ActionSnapshot::capture(&sup, stamp, deadline)
            .await
            .unwrap();
        let pending = crate::grasp::prepare_from_snapshot(
            &snap,
            &json!({
                "strategy":"ibvs","point_norm":[0.5,0.5]
            }),
            stamp.estop_epoch,
        )
        .unwrap();
        let planned = crate::grasp::plan(pending).unwrap();
        let id = {
            let mut inner = sup.inner().write().await;
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::begin_macro(admitted, "grasp", &planned.input, None).unwrap()
        };
        let source = Arc::new(MaskSequence {
            sup: sup.clone(),
            frames,
            poses: Mutex::default(),
            focus: Mutex::default(),
        });
        let ticker = async {
            let mut interval = tokio::time::interval(Duration::from_millis(1));
            loop {
                interval.tick().await;
                sup.inner().write().await.tick(0.02);
            }
        };
        tokio::select! {
            () = crate::grasp::run(sup.clone(), source.clone(), id, planned, stamp, deadline) => {}
            () = ticker => unreachable!(),
        }
        source
    }

    #[tokio::test]
    async fn execution_keeps_travel_opening_and_stops_after_seven_missing_masks() {
        let q = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -3.0];
        let source = run_mask_sequence(vec![], ArmConfig::rebot_dm(), &q).await;
        let inner = source.sup.inner().read().await;
        let action = inner.last_action.as_ref().unwrap();
        assert_eq!(
            action.code.as_deref(),
            Some("TARGET_LOST"),
            "{:?}",
            action.message
        );
        assert_eq!(source.poses.lock().unwrap().len(), 7);
        assert_eq!(inner.commanded_positions, q);
    }

    #[tokio::test]
    async fn execution_backtracks_to_the_tracked_pose_and_reacquires_the_mask() {
        let mask = json!([{"box_norm":[0.47,0.46,0.53,0.52]}]);
        let mut frames = vec![mask];
        frames.resize(8, json!([]));
        // Reacquired at P0, but still needs a horizontal correction.
        frames.push(json!([{"box_norm":[0.54,0.46,0.60,0.52]}]));
        let mut config = ArmConfig::rebot_dm();
        config.camera_mount.tilt_deg = -38.0;
        let capture = Pose::new(
            ibvs_grasp_rotation(0.0, 46f64.to_radians(), 0.0),
            [0.30, 0.0, 0.17],
        );
        let seed = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
        let (lo, hi) = motion::ik_search_bounds(&config.limits, 6).unwrap();
        let sol = config
            .arm_model
            .solve_dls(&capture, &seed, &lo, &hi, k::PAR.w);
        assert!(sol.ok);
        let mut q = sol.q.map(|v| v as f32).to_vec();
        q.push(-3.0);
        let source = run_mask_sequence(frames, config, &q).await;
        let inner = source.sup.inner().read().await;
        let action = inner.last_action.as_ref().unwrap();
        assert_eq!(
            action.code.as_deref(),
            Some("TARGET_LOST"),
            "{:?}",
            action.message
        );
        let poses = source.poses.lock().unwrap();
        assert_eq!(poses.len(), 23);
        let (p0, p1) = (&poses[0], &poses[1]);
        assert!(k::angle_between(&p0.r, &p1.r) > 0.02);
        // Seven misses at P1, then the mask reappears at P0 and centring resumes.
        assert!(poses[1..8].iter().all(|pose| pose == p1));
        assert!(poses_within(&poses[8], p0, 0.002, 1f64.to_radians()));
        let corrected = &poses[9];
        assert!(p1.p[2] < p0.p[2] - 0.005);
        assert!((corrected.p[2] - p0.p[2]).abs() < 0.002);
        assert!(!poses_within(corrected, p0, 0.002, 1f64.to_radians()));
        assert!(poses[9..16].iter().all(|pose| pose == corrected));
        // A second loss consumes the re-acquired pose, then exhausts history at P0.
        assert!(poses[16..]
            .iter()
            .all(|pose| poses_within(pose, p0, 0.002, 1f64.to_radians())));
        assert_eq!(inner.commanded_positions[6], q[6]);
        let focus = source.focus.lock().unwrap();
        assert!(focus[3][2] - focus[3][0] < 0.24);
        for roi in &focus[4..8] {
            near(roi[2] - roi[0], 0.24);
            near(roi[3] - roi[1], 0.24);
        }
        assert_eq!(focus[8], focus_box(0.5, 0.49, 0.12, 0.12));
    }

    fn centering_fixture(x: f64, z: f64) -> (PlanInput, GraspSetup, Vec<Vec3>, Pose) {
        let config = ArmConfig::rebot_dm();
        let setup = GraspSetup {
            camera_tilt_deg: -38.0,
            ..Default::default()
        };
        let mut input = PlanInput {
            arm: config.arm_model,
            cam: config.camera_mount,
            limits: config.limits,
            q0: [0.0, -1.167, -1.565, 1.435, 0.0, 0.0],
            j7: 0.0,
            ws: config.workspace,
            tcp_offset: config.tcp_offset,
            goal_frame: GoalFrame::EndLink,
            epoch: 0,
            workspace_revision: 0,
            speed_cap: None,
            power: None,
            static_restricted: false,
        };
        let envelope = crate::grasp::envelope(input.ws.as_ref(), &input.cam, &cam().rec);
        let capture = Pose::new(
            ibvs_grasp_rotation(0.0, 52f64.to_radians(), 0.0),
            [x, 0.0, z],
        );
        input.q0 =
            solve_ik_multiseed(&input, &capture, &input.q0, 0.0).expect("reachable capture pose");
        let pose = input.arm.fk(&input.q0);
        (input, setup, envelope, pose)
    }

    #[test]
    fn distant_centering_recovers_horizontal_reach_by_lowering() {
        // At this height the jaw starts less than 1 mm inside the DM's reach sphere.
        let (input, setup, envelope, pose) = centering_fixture(0.514, 0.30);
        let cam = CamModel::assumed(&input.arm, &setup, &input.cam);
        let target = CenteringTarget::new(&setup);
        let progress = CenteringProgress::default();
        let feat = IbvsFeature {
            center_v_norm: 0.10,
            ..feature()
        };
        let floor = floor_z(&setup, &pose.r, &envelope);
        let CenteringStep::Move(next) =
            ibvs_centering_step(&pose, &feat, &cam, floor, target, progress).unwrap()
        else {
            panic!("expected an outward correction")
        };
        assert!(next.p[0] > pose.p[0] + 0.005);
        near(next.p[2], pose.p[2] - 0.030);

        // Without lowering, even the smallest outward correction exceeds spherical reach.
        let mut level = next;
        level.p[2] = pose.p[2];
        for goal in centering_candidates(&pose, level, progress.effective_close_height(floor))
            .into_iter()
            .take(9)
        {
            assert!(solve_ik_multiseed(&input, &goal, &input.q0, 0.0).is_none());
        }
        let NextMotion::Center(dest) =
            select_motion(&input, pose, feat, &cam, &setup, &envelope, progress).unwrap()
        else {
            panic!("expected a lower centering step")
        };
        assert!(dest.p[2] < pose.p[2]);
        assert!(checked_leg(
            &input,
            dest,
            0.0,
            &setup,
            &envelope,
            setup.approach_speed_mps
        )
        .is_some());
    }

    #[test]
    fn centred_pose_has_a_connected_descent_on_the_six_joint_profile() {
        let (input, setup, envelope, pose) = centering_fixture(0.30, 0.135);
        let progress = CenteringProgress {
            iter: 18,
            ..Default::default()
        };
        let selected =
            select_motion(&input, pose, feature(), &cam(), &setup, &envelope, progress).unwrap();
        let NextMotion::Descend { pivot, bottom } = selected else {
            panic!("expected a descent")
        };
        near(pivot.p[0], bottom.p[0]);
        near(pivot.p[1], bottom.p[1]);
        assert!(bottom.p[2] < pivot.p[2]);
        assert!(table_violation(&pose, &pivot, &envelope, setup.table_z_m).is_none());
        assert!(table_violation(&pivot, &bottom, &envelope, setup.table_z_m).is_none());
    }

    #[test]
    fn blocked_centering_cannot_select_descent_off_center_or_from_height() {
        for (z, error_v) in [(0.126, 0.10), (0.135, 0.10), (0.22, 0.05)] {
            let (mut input, setup, envelope, pose) = centering_fixture(0.30, z);
            // Positive image V moves the jaw toward -Y. Put the workspace wall
            // at its outermost corner so even the smallest correction is blocked.
            let ws = input.ws.as_mut().unwrap();
            let edge = ws
                .check_points_end_m
                .iter()
                .map(|p| pose.transform_point(&p.map(f64::from))[1])
                .fold(pose.p[1], f64::min);
            ws.box_min_m[1] = edge as f32;
            let feat = IbvsFeature {
                center_v_norm: 0.49 + error_v,
                ..feature()
            };
            let progress = CenteringProgress {
                iter: 18,
                ..Default::default()
            };
            assert!(
                matches!(
                    plan_descent(&input, pose, feat, &setup, &envelope),
                    Ok(NextMotion::Descend { .. })
                ),
                "descent must be reachable at z={z}"
            );
            let floor = floor_z(&setup, &pose.r, &envelope);
            let close = progress.effective_close_height(floor);
            let selected = select_motion(&input, pose, feat, &cam(), &setup, &envelope, progress);
            if pose.p[2] > close + 0.005 {
                let Ok(NextMotion::Center(lower)) = selected else {
                    panic!("expected recovery in place at z={z}, ev={error_v}")
                };
                near(lower.p[0], pose.p[0]);
                near(lower.p[1], pose.p[1]);
                near(lower.p[2], (pose.p[2] - 0.035).max(close));
            } else {
                assert!(matches!(selected, Err(Stop::Fail(code, _)) if code == "CENTRING_FAILED"));
            }

            // Make room for a quarter step only. It can center at the current height.
            let target = CenteringTarget::new(&setup);
            let CenteringStep::Move(next) =
                ibvs_centering_step(&pose, &feat, &cam(), floor, target, progress).unwrap()
            else {
                panic!("expected a centering correction")
            };
            input.ws.as_mut().unwrap().box_min_m[1] =
                (edge + 0.35 * (next.p[1] - pose.p[1])) as f32;
            let Ok(NextMotion::Center(small)) =
                select_motion(&input, pose, feat, &cam(), &setup, &envelope, progress)
            else {
                panic!("smaller centering step should fit")
            };
            near(small.p[2], pose.p[2]);
            near(small.p[1] - pose.p[1], 0.25 * (next.p[1] - pose.p[1]));
        }
    }

    #[test]
    fn diamond_has_diagonal_jaw_angle_and_polygon_area() {
        let mut f = frame(json!([{"label":"object","box_norm":[0.3,0.3,0.7,0.7],
            "contour":[[0.5,0.3],[0.7,0.5],[0.5,0.7],[0.3,0.5]]}]));
        let det = &mut f.detections[0];
        assert!(matches!(det.contour_norm, Some(Ok(_))));
        let geom = analyze_detection(det, f.image_size_px).unwrap();
        near(geom.center_u_norm, 0.5);
        near(geom.center_v_norm, 0.5);
        near(geom.area_norm, 0.08);
        near(geom.major_len_px, 20.0 * 2.0f64.sqrt());
        near(geom.major_len_px, geom.minor_len_px);
        near(ibvs_jaw_roll(geom.grasp_angle_rad).abs(), PI / 4.0);

        let hull = convex_hull(&[
            [1.0, 0.0],
            [0.0, 1.0],
            [1.0, 2.0],
            [2.0, 1.0],
            [1.0, 1.0],
            [2.0, 1.0],
        ]);
        assert_eq!(hull.len(), 4);
        near(min_area_axes(&hull).1.abs(), PI / 4.0);

        det.contour_norm = Some(Err("malformed".into()));
        det.angle_deg = Some(30.0);
        det.grasp_width_px = Some(12.0);
        let fallback = analyze_detection(det, [100.0; 2]).unwrap();
        near(fallback.area_norm, 0.16);
        near(fallback.grasp_angle_rad, -PI / 3.0);
        near(fallback.minor_len_px, 12.0);
    }

    #[test]
    fn predict_motion_then_gate_and_score_candidates() {
        let cam = cam();
        let prev = IbvsFeature {
            center_v_norm: 0.5,
            ..feature()
        };
        let a = Pose::new(k::IDENTITY, [0.0, 0.0, 0.20]);
        let b = Pose::new(k::IDENTITY, [0.025, 0.0, 0.10]);
        let (u, v, area) = predict_ibvs_feature(&a, &b, &prev, &cam, 0.0);
        near(u, 0.25);
        near(v, 0.5);
        near(area, 0.025);
        let mut f = frame(json!([
            [0.5, 0.5, 0.16, 0.16, 1, "object"],
            [0.25, 0.5, 0.08, 0.08, 1, "object"],
            [0.25, 0.5, 0.16, 0.16, 1, "cup"]
        ]));
        assert!(track_ibvs_detection(u, v, area, 1.0, "banana", &f).is_none());
        assert!(track_ibvs_detection(u, v, area, 1.0, "object", &f).is_some());
        f.detections.extend(
            frame(json!([
                [0.26, 0.5, 0.16, 0.16, 1, "object"],
                [0.25, 0.5, 0.32, 0.08, 1, "object"]
            ]))
            .detections,
        );
        let m = track_ibvs_detection(u, v, area, 1.0, "banana", &f).unwrap();
        near(m.center_u_norm, 0.26);
        let behind = Pose::new(k::rpy_to_r(PI, 0.0, 0.0), a.p);
        assert_eq!(
            predict_ibvs_feature(&behind, &b, &prev, &cam, 0.0),
            (0.5, 0.5, 0.01)
        );
    }

    #[test]
    fn click_acquisition_uses_mask_containment_before_size_tracking() {
        let req = parse_grasp(&json!({"point_norm":[0.32,0.32]}), &GraspSetup::default()).unwrap();
        let f = frame(json!([
            {"box_norm":[0.3,0.3,0.7,0.7],"contour":[[0.5,0.3],[0.7,0.5],[0.5,0.7],[0.3,0.5]]},
            {"box_norm":[0.0,0.0,0.6,0.6],"contour":[[0,0],[0.6,0],[0.6,0.6],[0,0.6]]}
        ]));
        near(acquire(&req, &f).unwrap().area_norm, 0.36);
    }

    #[test]
    fn acquisition_falls_back_to_the_nearest_matching_centroid() {
        let setup = GraspSetup::default();
        let masks = frame(json!([
            {"label":"cup","box_norm":[0.58,0.49,0.60,0.51]},
            {"label":"bowl","box_norm":[0.51,0.49,0.53,0.51]},
            {"label":"cup","box_norm":[0.49,0.45,0.59,0.55],
             "contour":[[0.54,0.45],[0.59,0.50],[0.54,0.55],[0.49,0.50]]}
        ]));
        // Inside the diamond's bounding box, just outside its lower-left edge.
        let click = parse_grasp(&json!({"label":"cup","point_norm":[0.50,0.53]}), &setup).unwrap();
        near(acquire(&click, &masks).unwrap().center_u_norm, 0.54);

        // No IoU: use the request box centre as the fallback anchor.
        let roi = parse_grasp(
            &json!({"label":"cup","box_norm":[0.46,0.48,0.48,0.52]}),
            &setup,
        )
        .unwrap();
        near(acquire(&roi, &masks).unwrap().center_u_norm, 0.54);
        let far = parse_grasp(&json!({"label":"cup","point_norm":[0.43,0.50]}), &setup).unwrap();
        assert!(acquire(&far, &masks).is_none());
        assert!(acquire(&click, &frame(json!([]))).is_none());
    }

    #[test]
    fn relaxed_tracking_accepts_larger_displacement_and_area_changes() {
        // Isolate displacement, a smaller mask, and a larger mask.
        for (u, width) in [(0.75, 0.10), (0.5, 0.05), (0.5, 0.20)] {
            let f = frame(json!([[u, 0.5, width, width, 1, "cup"]]));
            let track = |dist, min, max| {
                track_ibvs_detection_with_limits(0.5, 0.5, 0.01, 1.0, "cup", &f, dist, min, max)
            };
            assert!(track(0.18, 0.35, 2.8).is_none());
            near(track(0.30, 0.20, 4.5).unwrap().center_u_norm, u);
        }
    }

    #[test]
    fn forward_offset_and_pre_shape_follow_calibrated_dimensions() {
        near(ibvs_forward_offset(0.0, 0.0), 0.005);
        let yaw = 37f64.to_radians();
        near(ibvs_forward_offset(yaw, 0.0), 0.005 + 0.032 * yaw.sin());
        near(
            ibvs_forward_offset(yaw, FRAC_PI_2),
            ibvs_forward_offset(yaw, 0.0) - 0.009,
        );
        near(ibvs_forward_offset(-FRAC_PI_2, 0.0), 0.030);
        let width = |z, px, max| ibvs_pre_grasp_opening_m(z, 0.10, px, 400.0, 600.0, max, 0.005);
        near(width(0.30, 100.0, 0.075), 0.045);
        near(width(0.10, 10.0, 0.075), 0.025);
        near(width(0.80, 1000.0, 0.060), 0.060);
        near(width(0.80, 1000.0, 0.0), 0.085);
    }

    #[test]
    fn descent_offsets_follow_arm_heading_and_roll_direction() {
        let mut setup = GraspSetup {
            ibvs_forward_offset_m: -0.040,
            ibvs_lateral_offset_m: 0.012,
            ibvs_roll_offset_m: -0.020,
            ..Default::default()
        };
        let yaw = FRAC_PI_2; // forward +Y, left -X
        let diagonal = 45f64.to_radians();
        let pitch = 0.75_f64.asin(); // projected tool +Y normalises to (-0.8, ±0.6)
        let forward = -0.040 + 0.032 - 0.009 * diagonal.sin();
        let mag = -0.020 * diagonal.sin();
        for (mode, ccw, cw) in [
            ("off", [0.0, 0.0], [0.0, 0.0]),
            ("ccw_inner", [-0.8, -0.6], [0.0, 0.0]),
            ("cw_inner", [0.0, 0.0], [0.8, -0.6]),
            ("both_inner", [-0.8, -0.6], [0.8, -0.6]),
            ("ccw_left", [-1.0, 0.0], [0.0, 0.0]),
            ("ccw_right", [1.0, 0.0], [0.0, 0.0]),
        ] {
            setup.ibvs_roll_offset_dir = mode.into();
            for (roll, dir) in [(-diagonal, ccw), (diagonal, cw)] {
                let rot = ibvs_grasp_rotation(yaw, pitch, roll);
                for scale in [0.0, 0.5, 1.0] {
                    let [x, y] = ibvs_descent_offset_xy(&rot, yaw, roll, scale, &setup);
                    near(x, scale * (-0.012 + mag * dir[0]));
                    near(y, scale * (forward + mag * dir[1]));
                }
            }
        }
        // A vertical tool +Y has no horizontal jaw direction. Keep both base offsets.
        setup.ibvs_roll_offset_dir = "ccw_inner".into();
        let rot = ibvs_grasp_rotation(0.0, 0.0, -FRAC_PI_2);
        let [x, y] = ibvs_descent_offset_xy(&rot, 0.0, -FRAC_PI_2, 1.0, &setup);
        near(x, -0.049);
        near(y, 0.012);
        near(ibvs_forward_offset_with_base(-0.05, 0.0, FRAC_PI_2), -0.05);
        near(ibvs_forward_offset_with_base(0.05, FRAC_PI_2, 0.0), 0.06);
    }

    #[test]
    fn descent_ladder_preserves_pitch_roll_scale_and_margin_priority() {
        let roll = 0.6;
        let candidates = ibvs_descent_candidates(52f64.to_radians(), roll);
        let mut expected = Vec::new();
        for margin in [0.015, 0.0] {
            for pitch in [90.0f64, 85.0, 75.0, 65.0] {
                for roll in [roll, roll - PI] {
                    expected.push((pitch, roll, 1.0, margin));
                }
            }
        }
        for pitch in [90.0, 85.0, 75.0, 65.0] {
            for roll in [roll * 0.5, 0.0] {
                expected.push((pitch, roll, 1.0, 0.0));
            }
        }
        for pitch in [55.0, 52.0] {
            for roll in [roll, 0.0] {
                for scale in [1.0, 0.5, 0.0] {
                    expected.push((pitch, roll, scale, 0.0));
                }
            }
        }
        assert_eq!(candidates.len(), expected.len());
        for (c, (p, r, s, m)) in candidates.iter().zip(expected) {
            near(c.pitch, p.to_radians());
            near(c.roll, r);
            near(c.offset_scale, s);
            near(c.joint_margin, m);
        }
        let zero = ibvs_descent_candidates(52f64.to_radians(), 0.0);
        assert_eq!(zero.len(), 22);
        near(zero[1].roll, -PI);
    }

    #[test]
    fn descent_log_reports_selected_bottom_and_signed_envelope_offset() {
        let setup = GraspSetup {
            table_z_m: -0.012,
            grasp_height_m: 0.025,
            ..Default::default()
        };
        let rot = ibvs_grasp_rotation(0.8, 60f64.to_radians(), -30f64.to_radians());
        let envelope = [[0.0, 0.04, 0.0]];
        // The planner selected the 1 mm IK fallback above the nominal floor.
        let bottom = Pose::new(rot, [0.30, 0.0, floor_z(&setup, &rot, &envelope) + 0.001]);
        let start = Pose::new(rot, [0.30, 0.0, 0.145]);
        let target = CenteringTarget::new(&setup);
        let feat = IbvsFeature {
            center_u_norm: target.reference[0] - 0.03,
            center_v_norm: target.reference[1] + 0.04,
            ..feature()
        };
        let progress = CenteringProgress {
            iter: 19,
            min_centering_z: Some(0.132),
            ..Default::default()
        };
        let log = tempfile::NamedTempFile::new().unwrap();
        let subscriber = tracing_subscriber::fmt()
            .without_time()
            .with_ansi(false)
            .with_writer(Mutex::new(log.reopen().unwrap()))
            .finish();
        tracing::subscriber::with_default(subscriber, || {
            log_descent(17, &setup, &envelope, &bottom, &start, &feat, progress)
        });
        let output = std::fs::read_to_string(log.path()).unwrap();
        assert_eq!(output.lines().count(), 1);
        assert!(output.contains("INFO") && output.contains("IBVS descent selected"));
        let fields: std::collections::HashMap<_, _> = output
            .split_whitespace()
            .filter_map(|field| field.split_once('='))
            .collect();
        assert_eq!(fields["grasp_id"], "17");
        assert_eq!(fields["iter"], "19");
        for (field, expected) in [
            ("eu", -0.03),
            ("ev", 0.04),
            ("err", 0.05),
            ("start_z_mm", 145.0),
            ("close_z_mm", 132.0),
            ("pitch_deg", 60.0),
            ("roll_deg", -30.0),
            ("table_z_mm", -12.0),
            ("grasp_h_mm", 25.0),
            ("lowest_mm", -10.0),
            ("bottom_z_mm", 24.0),
        ] {
            near(fields[field].parse().unwrap(), expected);
        }
    }

    #[test]
    fn vertical_descent_has_no_gripper_corner_lift_at_any_roll() {
        let setup = GraspSetup::default();
        let corners: Vec<_> = crate::model::WorkspacePolicy::rebot_dm()
            .check_points_end_m
            .iter()
            .map(|p| p.map(f64::from))
            .collect();
        let nominal = setup.table_z_m + setup.grasp_height_m.max(TABLE_CLEARANCE_M);
        for degrees in -180..=180 {
            let roll = f64::from(degrees).to_radians();
            let vertical = ibvs_grasp_rotation(0.0, FRAC_PI_2, roll);
            near(floor_z(&setup, &vertical, &corners), nominal);
            let tilted = ibvs_grasp_rotation(0.0, 85f64.to_radians(), roll);
            assert!(floor_z(&setup, &tilted, &corners) > nominal);
        }
    }

    #[test]
    fn centering_converges_bounds_steps_and_exhausts_budget() {
        let setup = GraspSetup {
            camera_tilt_deg: -38.0,
            ..Default::default()
        };
        let target = CenteringTarget::new(&setup);
        let f = feature();
        near(target.pitch.to_degrees(), 52.0);
        let p = Pose::new(
            ibvs_grasp_rotation(0.0, target.pitch, 0.0),
            [0.3, 0.0, 0.11],
        );
        let step = |p: &Pose, f: &IbvsFeature, iter| {
            ibvs_centering_step(
                p,
                f,
                &cam(),
                0.015,
                target,
                CenteringProgress {
                    iter,
                    ..Default::default()
                },
            )
        };
        assert!(matches!(step(&p, &f, 1), Ok(CenteringStep::Descend)));
        let high = Pose::new(p.r, [0.3, 0.0, 0.30]);
        let CenteringStep::Move(next) = step(&high, &f, 1).unwrap() else {
            panic!("expected descent toward close height")
        };
        near(high.p[2] - next.p[2], 0.035);
        assert!(matches!(step(&high, &f, 18), Ok(CenteringStep::Move(_))));
        // At iteration 18 all three relaxed tolerances must hold.
        for (z, err, pitch_err, descend, near_aligned) in [
            (0.134, 0.054, 7.9_f64, true, true),
            (0.144, 0.054, 7.9, false, true),
            (0.146, 0.054, 7.9, false, false),
            (0.134, 0.056, 7.9, false, false),
            (0.134, 0.054, 8.1, false, false),
        ] {
            let pose = Pose::new(
                ibvs_grasp_rotation(0.0, target.pitch - pitch_err.to_radians(), 0.0),
                [0.3, 0.0, z],
            );
            let feat = IbvsFeature {
                center_u_norm: f.center_u_norm + err,
                ..f
            };
            assert_eq!(
                matches!(step(&pose, &feat, 18).unwrap(), CenteringStep::Descend),
                descend
            );
            assert_eq!(target.near_aligned(&feat, &pose, 0.11), near_aligned);
        }
        let far = IbvsFeature {
            center_u_norm: 0.99,
            center_v_norm: 0.01,
            ..f
        };
        let skew = Pose::new(ibvs_grasp_rotation(-1.0, 0.0, 0.0), high.p);
        let CenteringStep::Move(next) = step(&skew, &far, 1).unwrap() else {
            panic!("expected correction")
        };
        let delta = k::sub(&next.p, &skew.p);
        assert!(delta[0].hypot(delta[1]) <= 0.04500001);
        near(delta[2], -0.030);
        let [_, pitch, yaw] = k::r_to_rpy(&next.r);
        near(pitch.to_degrees(), 12.0);
        near((yaw + 1.0).to_degrees(), 15.0);
        assert!(matches!(step(&skew,&far,22),Err(Stop::Fail(c,_)) if c == "CENTRING_FAILED"));
        let envelope = [[0.0; 3], [0.04, 0.0, 0.0]];
        near(
            floor_z(&setup, &p.r, &envelope),
            setup.table_z_m + setup.grasp_height_m + 0.04 * target.pitch.sin(),
        );
    }

    #[test]
    fn backtracking_keeps_centering_above_the_lost_pose_until_live_alignment() {
        let target = CenteringTarget::new(&GraspSetup {
            camera_tilt_deg: -38.0,
            ..Default::default()
        });
        let p0 = Pose::new(
            ibvs_grasp_rotation(0.0, target.pitch - 7f64.to_radians(), 0.0),
            [0.30, 0.0, 0.145],
        );
        let step = |pose, u_error, progress| {
            let f = IbvsFeature {
                center_u_norm: 0.5 + u_error,
                ..feature()
            };
            ibvs_centering_step(pose, &f, &cam(), 0.015, target, progress).unwrap()
        };
        let mut progress = CenteringProgress::default();
        let CenteringStep::Move(p1) = step(&p0, 0.06, progress) else {
            panic!("expected step down")
        };
        near(p1.p[2], 0.110);
        progress.backtracked(p1.p[2], p0.p[2]);
        let CenteringStep::Move(damped) = step(&p0, 0.06, progress) else {
            panic!("expected recentering")
        };
        near(damped.p[2], p0.p[2]);
        for i in 0..2 {
            near(damped.p[i] - p0.p[i], (p1.p[i] - p0.p[i]) * 0.5);
        }
        near(
            k::r_to_rpy(&damped.r)[1],
            target.pitch - 3.5f64.to_radians(),
        );
        // Reacquiring within the relaxed tolerance also permits an immediate live descent.
        assert!(matches!(step(&p0, 0.044, progress), CenteringStep::Descend));

        progress.damped_after_backtrack = false;
        let CenteringStep::Move(next) = step(&damped, 0.06, progress) else {
            panic!("expected recentering")
        };
        near(next.p[2], p0.p[2]);
        assert!(matches!(
            step(&next, 0.039, progress),
            CenteringStep::Descend
        ));
    }
}
