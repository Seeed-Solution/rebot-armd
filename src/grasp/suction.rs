//! Suction end-effector planning math, dual-zone vs single-zone selection, rigid/compliant
//! envelope stratification, full-rank 3D Pivot TCP calibration solver, and Eye-in-Hand
//! post-lift verification (Stage 3 & Stage 4).
//!
//! All configuration lives under `GraspSetup.suction` (never inside `tool.json`'s `v1:` digest).

use serde::{Deserialize, Serialize};

use crate::chain::WorkspaceEvaluator;
use crate::kinematics::{self, Mat3, Pose, Vec3};
use crate::model::WorkspacePolicy;
use crate::motion::{JointPath, MotionError, PlanInput, MAX_CARTESIAN_SWEEP_EVALS};
use crate::tool_io::{EndEffectorZone, DEFAULT_VENT_MS};

use super::{box_centre, CamModel, Detection};

/// Minimum singular value of the 3N x 6 Pivot calibration design matrix required to reject
/// rank-deficient pose sets (such as rotating J6 alone about the tool `+X` axis).
pub const PIVOT_MIN_SINGULAR_VALUE: f64 = 0.25;
/// Camera mount tilt threshold (deg) separating tilted mounts (`v8_tilt38`: pitch back to
/// `camera_down` to recheck the table spot) from zero-tilt mounts (`v5`: 3 cm lateral shift).
pub const VERIFY_TILT_THRESHOLD_DEG: f64 = 20.0;
/// Lateral XY shift (m) applied on zero-tilt mounts (`|tilt_deg| < 20°`) to create parallax.
pub const VERIFY_V5_LATERAL_SHIFT_M: f64 = 0.03;

/// Post-lift verification mode when no negative-pressure sensor is installed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SuctionVerifyMode {
    /// Prefer hardware `sensor.gripped` when present; otherwise run FOV-gated Eye-in-Hand recheck.
    #[default]
    SensorOrVisual,
    /// Skip visual recheck (open-loop debugging for textureless targets without a pressure sensor).
    OpenLoop,
}

/// Process and geometry parameters for suction grasping/placing (`GraspSetup.suction`).
///
/// Hot-updatable through `/api/v1/grasp/setup` without restarting `armd` or changing `tool.json`'s
/// `v1:` config digest.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SuctionGraspSpec {
    /// Centre-to-centre distance between the two vacuum cups (m).
    pub cup_spacing_m: f64,
    /// Effective sealing lip diameter of a single cup (m).
    pub cup_diameter_m: f64,
    /// Safety margin inside the workpiece edge for reliable seal (m).
    pub seal_margin_m: f64,
    /// Per-zone cup centre offsets relative to the dual-cup midpoint (`tcp_offset`) in `end_link`
    /// coordinates `[Zone 1, Zone 2]` (m).
    pub zone_offset_end_m: [[f64; 3]; 2],
    /// Pre-energize pump lead time before descending into contact (ms).
    pub pre_pick_ms: u32,
    /// Target bellows compression below the measured top surface `z_surface` (m).
    pub compress_m: f64,
    /// Maximum allowed compliant lip overtravel below `table_z_m` and `floor_z_m` (m).
    /// Must remain within the physical safe compression stroke of the bellows.
    pub max_bellows_overtravel_m: f64,
    /// Post-contact dwell time to establish vacuum seal before lifting (ms).
    pub dwell_ms: u32,
    /// Physical vent pulse duration when breaking vacuum on release (ms).
    pub vent_ms: u32,
    /// Fallback J2/J3 `ContactGuard` residual torque stop threshold (N·m) when
    /// `GraspSetup.descend_contact_stop_nm` is `None`.
    pub contact_stop_nm: f64,
    /// Verification strategy when no negative-pressure sensor is present.
    pub verify_mode: SuctionVerifyMode,
    /// Normalized FOV border margin `[margin .. 1 - margin]` required before trusting a
    /// table-spot reprojection as cleared (never false-positive when projected out of frame).
    pub verify_fov_margin_norm: f64,
}

impl Default for SuctionGraspSpec {
    fn default() -> Self {
        Self {
            cup_spacing_m: 0.040,
            cup_diameter_m: 0.018,
            seal_margin_m: 0.004,
            zone_offset_end_m: [[0.0, -0.020, 0.0], [0.0, 0.020, 0.0]],
            pre_pick_ms: 150,
            compress_m: 0.004,
            max_bellows_overtravel_m: 0.005,
            dwell_ms: 250,
            vent_ms: DEFAULT_VENT_MS,
            contact_stop_nm: 1.5,
            verify_mode: SuctionVerifyMode::SensorOrVisual,
            verify_fov_margin_norm: 0.08,
        }
    }
}

impl SuctionGraspSpec {
    /// Minimum workpiece span required to seal both vacuum cups without leaking over edges.
    #[inline]
    pub fn min_dual_span_m(&self) -> f64 {
        self.cup_spacing_m + self.cup_diameter_m + 2.0 * self.seal_margin_m
    }

    /// Minimum workpiece width required to seal a single vacuum cup reliably.
    #[inline]
    pub fn min_single_width_m(&self) -> f64 {
        self.cup_diameter_m + 2.0 * self.seal_margin_m
    }

    pub fn validate(&self) -> Result<(), String> {
        let fin = [
            self.cup_spacing_m,
            self.cup_diameter_m,
            self.seal_margin_m,
            self.compress_m,
            self.max_bellows_overtravel_m,
            self.contact_stop_nm,
            self.verify_fov_margin_norm,
        ];
        if !fin.iter().all(|v| v.is_finite())
            || !self
                .zone_offset_end_m
                .iter()
                .flatten()
                .all(|v| v.is_finite())
        {
            return Err("suction spec values must be finite".into());
        }
        if !(0.0..=0.20).contains(&self.cup_spacing_m) {
            return Err("suction.cup_spacing_m must be in [0, 0.20] m".into());
        }
        if !(0.004..=0.10).contains(&self.cup_diameter_m) {
            return Err("suction.cup_diameter_m must be in [0.004, 0.10] m".into());
        }
        if !(0.0..=0.05).contains(&self.seal_margin_m) {
            return Err("suction.seal_margin_m must be in [0, 0.05] m".into());
        }
        if !(0.0..=0.025).contains(&self.compress_m) {
            return Err("suction.compress_m must be in [0, 0.025] m".into());
        }
        if !(0.0..=0.020).contains(&self.max_bellows_overtravel_m) {
            return Err("suction.max_bellows_overtravel_m must be in [0, 0.020] m".into());
        }
        if self.vent_ms == 0 || self.vent_ms > 10_000 {
            return Err("suction.vent_ms must be in 1..=10000 ms".into());
        }
        if self.pre_pick_ms > 5_000 || self.dwell_ms > 5_000 {
            return Err("suction.pre_pick_ms and dwell_ms must be <= 5000 ms".into());
        }
        if !(0.1..=20.0).contains(&self.contact_stop_nm) {
            return Err("suction.contact_stop_nm must be in [0.1, 20.0] N·m".into());
        }
        if !(0.0..0.45).contains(&self.verify_fov_margin_norm) {
            return Err("suction.verify_fov_margin_norm must be in [0.0, 0.45)".into());
        }
        Ok(())
    }

    /// Dual-cup compliant lip points in `end_link` frame (`tcp_offset` + each cup's offset).
    pub fn compliant_lip_points_end(&self, tcp_offset: &Vec3) -> [Vec3; 3] {
        [
            *tcp_offset,
            kinematics::add(tcp_offset, &self.zone_offset_end_m[0]),
            kinematics::add(tcp_offset, &self.zone_offset_end_m[1]),
        ]
    }
}

fn push_unique_pt(pts: &mut Vec<Vec3>, p: Vec3) {
    if !pts.iter().any(|e| {
        (e[0] - p[0]).abs() <= 1e-6 && (e[1] - p[1]).abs() <= 1e-6 && (e[2] - p[2]).abs() <= 1e-6
    }) {
        pts.push(p);
    }
}

/// Full collision envelope for NON-VERTICAL suction motions (`Approach`, `Shift`, `Transition`,
/// `AlignJ6`, `Lift`, `Retreat`): preserves all rigid hardware + camera corners AND explicitly
/// includes both dual-cup compliant lip points so a 38° `Transition` pitch never sweeps a cup
/// across the table.
pub fn suction_full_envelope(
    base_envelope: &[Vec3],
    tcp_offset: &Vec3,
    spec: &SuctionGraspSpec,
) -> Vec<Vec3> {
    let mut pts = base_envelope.to_vec();
    for p in spec.compliant_lip_points_end(tcp_offset) {
        push_unique_pt(&mut pts, p);
    }
    pts
}

/// Rigid-only collision envelope used STRICTLY during vertical `Descend` (grasp descent and
/// final `place` descent): excludes only the compliant bellows lip points (`tcp_offset` and
/// `tcp_offset + zone_offset_end_m[0/1]`) while keeping all rigid hardware (`end_link` origin,
/// rigid nozzle roots in `extra_check_points_end_m`, camera lens and body box) strictly above
/// `table_z_m + TABLE_CLEARANCE_M` (+5 mm).
pub fn suction_rigid_envelope(
    base_envelope: &[Vec3],
    tcp_offset: &Vec3,
    spec: &SuctionGraspSpec,
) -> Vec<Vec3> {
    let lips = spec.compliant_lip_points_end(tcp_offset);
    let is_lip = |p: &Vec3| {
        // Never strip the end_link origin [0,0,0] even when tcp_offset is still placeholder [0,0,0].
        let is_origin = p[0].abs() <= 1e-6 && p[1].abs() <= 1e-6 && p[2].abs() <= 1e-6;
        if is_origin {
            return false;
        }
        lips.iter().any(|l| {
            (p[0] - l[0]).abs() <= 1e-6 && (p[1] - l[1]).abs() <= 1e-6 && (p[2] - l[2]).abs() <= 1e-6
        })
    };
    base_envelope.iter().copied().filter(|p| !is_lip(p)).collect()
}

/// Compliance allowance strictly for vertical suction descents (`grasp` vertical `Descend` and
/// `place` final vertical `Descend`): permits ONLY the compliant suction lip points (`tcp_offset`
/// and both cup lips) to compress down to `floor_z_m - max_bellows_overtravel_m`, while all rigid
/// hardware (`end_link` origin, rigid housing check points, camera offset, link capsules) keep
/// the unmodified `floor_z_m` and `table_z_m + TABLE_CLEARANCE_M`.
#[derive(Debug, Clone)]
pub struct SuctionCompliantDescent {
    pub max_bellows_overtravel_m: f64,
    pub lip_points_end_m: Vec<Vec3>,
    pub physical_contact_end_m: Option<[f64; 3]>,
}

/// Build the compliant vertical-descent specification for a suction tool.
pub fn suction_compliant_descent(
    tcp_offset: [f64; 3],
    physical_contact_end_m: Option<[f64; 3]>,
    spec: &SuctionGraspSpec,
) -> SuctionCompliantDescent {
    let mut lip_points_end_m = Vec::with_capacity(3);
    for p in spec.compliant_lip_points_end(&tcp_offset) {
        let is_origin = p[0].abs() <= 1e-6 && p[1].abs() <= 1e-6 && p[2].abs() <= 1e-6;
        if !is_origin {
            push_unique_pt(&mut lip_points_end_m, p);
        }
    }
    SuctionCompliantDescent {
        max_bellows_overtravel_m: spec.max_bellows_overtravel_m,
        lip_points_end_m,
        physical_contact_end_m,
    }
}

/// Split `ws` into `(ws_rigid, ws_lip)` for vertical suction descent:
/// - `ws_rigid`: preserves ORIGINAL `floor_z_m`, `box_min/max`, `keepout_boxes`, `link_capsules`,
///   `self_collision`, `max_reach_m`, stripping ONLY the compliant lip check points from
///   `check_points_end_m` (never stripping rigid housing points or `end_link` origin).
/// - `ws_lip`: checks ONLY the compliant lip points against `floor_z_m - max_bellows_overtravel_m`
///   plus the ORIGINAL `box_min/max`, `keepout_boxes`, and `max_reach_m`.
pub fn split_workspace_for_suction_descend(
    ws: &WorkspacePolicy,
    tcp_offset: [f64; 3],
    descent: &SuctionCompliantDescent,
) -> (WorkspacePolicy, WorkspacePolicy) {
    let matches_pt = |a: [f32; 3], b: [f64; 3]| {
        (f64::from(a[0]) - b[0]).abs() <= 1e-5
            && (f64::from(a[1]) - b[1]).abs() <= 1e-5
            && (f64::from(a[2]) - b[2]).abs() <= 1e-5
    };
    let is_compliant_lip = |p: [f32; 3]| {
        let is_origin = p[0].abs() <= 1e-6 && p[1].abs() <= 1e-6 && p[2].abs() <= 1e-6;
        if is_origin {
            return false;
        }
        if tcp_offset != [0.0; 3] && matches_pt(p, tcp_offset) {
            return true;
        }
        if let Some(pc) = descent.physical_contact_end_m {
            if tcp_offset != [0.0; 3]
                && (pc[0] - tcp_offset[0]).abs() <= 1e-5
                && (pc[1] - tcp_offset[1]).abs() <= 1e-5
                && (pc[2] - tcp_offset[2]).abs() <= 1e-5
                && matches_pt(p, pc)
            {
                return true;
            }
        }
        descent.lip_points_end_m.iter().any(|l| matches_pt(p, *l))
    };

    let mut ws_rigid = ws.clone();
    ws_rigid
        .check_points_end_m
        .retain(|&p| !is_compliant_lip(p));

    let mut ws_lip = ws.clone();
    ws_lip.floor_z_m = (f64::from(ws.floor_z_m) - descent.max_bellows_overtravel_m) as f32;
    ws_lip.link_capsules.clear();
    ws_lip.self_collision_enabled = false;
    ws_lip.self_collision_pairs.clear();
    ws_lip.check_points_end_m = descent
        .lip_points_end_m
        .iter()
        .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
        .collect();
    if tcp_offset != [0.0; 3] && !ws_lip.check_points_end_m.iter().any(|&p| matches_pt(p, tcp_offset))
    {
        ws_lip
            .check_points_end_m
            .push([tcp_offset[0] as f32, tcp_offset[1] as f32, tcp_offset[2] as f32]);
    }

    (ws_rigid, ws_lip)
}

/// Sweep a planned `JointPath` against the compliant-lip workspace `ws_lip` (`floor_z_m -
/// max_bellows_overtravel_m` plus original box/keepout/reach).
pub fn check_suction_lip_workspace(
    input: &PlanInput,
    ws_lip: &WorkspacePolicy,
    path: &JointPath,
) -> Result<(), MotionError> {
    if path.q.is_empty() {
        return Ok(());
    }
    let ev = WorkspaceEvaluator::new_with_tcp(&input.arm, ws_lip, &input.cam, input.tcp_offset);
    let map_err = |s: f64, f: crate::chain::WorkspaceFailure| MotionError::WorkspaceViolation {
        s,
        point: f.point,
        limit: f.limit,
        value: f.value,
        bound: f.bound,
        detail: f.detail,
    };
    let mut rem = MAX_CARTESIAN_SWEEP_EVALS;
    let mut c_prev = ev.alloc_buf();
    ev.eval_into(&path.q[0], &mut c_prev, "plan")
        .map_err(|f| map_err(0.0, f))?;
    let start_depths = ev.init_min_depths(&c_prev);
    let mut min_d = start_depths.clone();
    let start_outside = WorkspaceEvaluator::any_outside(start_depths.as_slice());
    let n = path.q.len().saturating_sub(1).max(1);
    for k in 1..path.q.len() {
        match ev.sweep_linear_step_with_start_outside(
            &path.q[k - 1],
            &path.q[k],
            &c_prev,
            &mut min_d,
            &mut rem,
            MAX_CARTESIAN_SWEEP_EVALS,
            "plan",
            "sweep",
            start_outside,
        ) {
            Ok(c_next) => c_prev = c_next,
            Err((t_seg, f)) => return Err(map_err(((k - 1) as f64 + t_seg) / n as f64, f)),
        }
    }
    ev.check_terminal_progress(start_depths.as_slice(), c_prev.as_slice(), "plan")
        .map_err(|f| map_err(1.0, f))?;
    Ok(())
}

/// Compute target TCP Z height (m, base frame) for vertical suction descent onto a workpiece
/// whose top surface sits `object_top_h_m` above `table_z_m`.
///
/// Never uses jaw `height_grasp_fraction` (which would crush tall boxes); targets top surface
/// minus `compress_m`, clamped at `table_z_m - max_bellows_overtravel_m`.
pub fn suction_descend_z_goal(
    table_z_m: f64,
    object_top_h_m: f64,
    spec: &SuctionGraspSpec,
) -> f64 {
    let raw = table_z_m + object_top_h_m.max(0.0) - spec.compress_m;
    let floor = table_z_m - spec.max_bellows_overtravel_m;
    raw.max(floor)
}

/// Zone selection and XY/J6 alignment plan for a dual-zone suction tool.
#[derive(Debug, Clone, PartialEq)]
pub struct SuctionZonePlan {
    pub zone: EndEffectorZone,
    /// Active cup offset relative to the dual-cup midpoint in `end_link` coordinates (`[0,0,0]`
    /// for `All`; `zone_offset_end_m[0]` for `Zone(1)`).
    pub single_zone_offset_end_m: [f64; 3],
    /// When `Some(theta)`, align the dual-cup baseline parallel to `theta` (base XY radians).
    pub align_long_axis_rad: Option<f64>,
    pub reason: &'static str,
}

/// Decide between dual suction (`All`), fail-safe single suction (`Zone(1)` with 20 mm centre
/// compensation), or rejection (`OBJECT_TOO_SMALL_FOR_SUCTION`).
///
/// Guards against the 22 mm empty dead zone between two cups spaced 40 mm apart:
/// - `All` is permitted ONLY when both dimensions >= `min_dual_span_m` (isotropic, angle not
///   needed) OR when `long >= min_dual_span_m && short >= min_single_width_m` AND a reliable
///   long-axis angle `theta_long_rad` is available AND J6 alignment succeeded (`j6_aligned_long`).
/// - All other valid cases (unknown size, missing/unreliable angle, unaligned J6, narrow/small
///   objects >= `min_single_width_m`) safely degrade to `Zone(1)` centred on the object.
pub fn select_suction_plan(
    obj_len_m: Option<f64>,
    obj_wid_m: Option<f64>,
    theta_long_rad: Option<f64>,
    j6_aligned_long: bool,
    spec: &SuctionGraspSpec,
) -> Result<SuctionZonePlan, String> {
    let min_dual = spec.min_dual_span_m();
    let min_single = spec.min_single_width_m();

    let length = obj_len_m.filter(|v| v.is_finite() && *v > 0.0);
    let width = obj_wid_m.filter(|v| v.is_finite() && *v > 0.0);
    let (long_m, short_m) = match (length, width) {
        (Some(a), Some(b)) => (Some(a.max(b)), Some(a.min(b))),
        // Preserve unknown dimensions; any known undersized side still rejects below.
        (Some(a), None) | (None, Some(a)) => (None, Some(a)),
        _ => (None, None),
    };

    if let Some(s) = short_m {
        if s < min_single {
            return Err(format!(
                "OBJECT_TOO_SMALL_FOR_SUCTION: object short side {:.1} mm is smaller than single-cup seal minimum {:.1} mm",
                s * 1000.0,
                min_single * 1000.0
            ));
        }
    }

    match (long_m, short_m) {
        (Some(l), Some(s)) if s >= min_dual && l >= min_dual => Ok(SuctionZonePlan {
            zone: EndEffectorZone::All,
            single_zone_offset_end_m: [0.0; 3],
            align_long_axis_rad: theta_long_rad,
            reason: "dual_isotropic",
        }),
        (Some(l), Some(s))
            if l >= min_dual
                && s >= min_single
                && theta_long_rad.is_some()
                && j6_aligned_long =>
        {
            Ok(SuctionZonePlan {
                zone: EndEffectorZone::All,
                single_zone_offset_end_m: [0.0; 3],
                align_long_axis_rad: theta_long_rad,
                reason: "dual_long_axis_aligned",
            })
        }
        (Some(l), Some(_)) if l >= min_dual => Ok(SuctionZonePlan {
            zone: EndEffectorZone::Zone(1),
            single_zone_offset_end_m: spec.zone_offset_end_m[0],
            align_long_axis_rad: None,
            reason: "single_z1_unaligned_long_object",
        }),
        (Some(_), Some(_)) => Ok(SuctionZonePlan {
            zone: EndEffectorZone::Zone(1),
            single_zone_offset_end_m: spec.zone_offset_end_m[0],
            align_long_axis_rad: None,
            reason: "single_z1_compact_object",
        }),
        _ => Ok(SuctionZonePlan {
            zone: EndEffectorZone::Zone(1),
            single_zone_offset_end_m: spec.zone_offset_end_m[0],
            align_long_axis_rad: None,
            reason: "single_z1_unknown_dimensions",
        }),
    }
}

/// Base-frame XY shift `[dx, dy, 0]` to move the dual-cup midpoint so that the single cup at
/// `zone_offset_end` lands directly over the target centre.
pub fn single_zone_world_shift(r_end: &Mat3, zone_offset_end: &Vec3) -> Vec3 {
    let w = kinematics::mat_vec(r_end, zone_offset_end);
    [-w[0], -w[1], 0.0]
}

/// Minimal J6 roll delta (rad in `[-pi/2, +pi/2]`) to align the dual-cup baseline
/// (`zone_offset_end_m[1] - zone_offset_end_m[0]`) parallel to `theta_long_rad` in base XY.
pub fn dual_long_axis_yaw_delta(
    r_end: &Mat3,
    theta_long_rad: f64,
    spec: &SuctionGraspSpec,
) -> Option<f64> {
    let baseline_end = kinematics::sub(&spec.zone_offset_end_m[1], &spec.zone_offset_end_m[0]);
    let baseline_world = kinematics::mat_vec(r_end, &baseline_end);
    let horiz = baseline_world[0].hypot(baseline_world[1]);
    if horiz < 1e-6 {
        return None;
    }
    let cur = baseline_world[1].atan2(baseline_world[0]);
    let mut delta = theta_long_rad - cur;
    // Two cups are symmetric under 180° flip -> wrap to [-pi/2, +pi/2]
    while delta > std::f64::consts::FRAC_PI_2 {
        delta -= std::f64::consts::PI;
    }
    while delta < -std::f64::consts::FRAC_PI_2 {
        delta += std::f64::consts::PI;
    }
    Some(delta)
}

/// Result of full-rank 3D Pivot TCP calibration (`[R_i  -I_3] [t_tcp; P_ref] = -p_i`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PivotTcpSolution {
    pub tcp_offset_m: [f64; 3],
    pub ref_point_base_m: [f64; 3],
    pub rms_error_m: f64,
    pub max_error_m: f64,
    pub min_singular_value: f64,
}

/// Solve 3D `tcp_offset` from `N >= 4` multi-tilt poses `(p_end_i, R_end_i)` touching a fixed
/// reference point `P_ref`.
///
/// Rejects rank-deficient pose sets (e.g., rotating J6 alone about the tool `+X` axis) when
/// the minimum singular value of the `3N x 6` design matrix is below [`PIVOT_MIN_SINGULAR_VALUE`].
pub fn solve_pivot_tcp_3d(samples: &[(Vec3, Mat3)]) -> Result<PivotTcpSolution, String> {
    if samples.len() < 4 {
        return Err(format!(
            "pivot TCP calibration requires at least 4 tilted poses (got {})",
            samples.len()
        ));
    }

    // Build 6x6 normal matrix M = A^T A and rhs = A^T b where A_i = [R_i, -I_3], b_i = -p_i.
    let mut m = [[0.0f64; 6]; 6];
    let mut rhs = [0.0f64; 6];
    for (p, r) in samples {
        for row in 0..3 {
            let a_row = [
                r[row][0],
                r[row][1],
                r[row][2],
                if row == 0 { -1.0 } else { 0.0 },
                if row == 1 { -1.0 } else { 0.0 },
                if row == 2 { -1.0 } else { 0.0 },
            ];
            let b_val = -p[row];
            for j in 0..6 {
                rhs[j] += a_row[j] * b_val;
                for k in 0..6 {
                    m[j][k] += a_row[j] * a_row[k];
                }
            }
        }
    }

    let (eigvals, eigvecs) = jacobi_eigen_6x6(m);
    let min_eig = eigvals.iter().copied().fold(f64::INFINITY, f64::min);
    let min_sv = min_eig.max(0.0).sqrt();
    if !min_sv.is_finite() || min_sv < PIVOT_MIN_SINGULAR_VALUE {
        return Err(format!(
            "rank-deficient pivot poses (min_singular_value={min_sv:.4} < {PIVOT_MIN_SINGULAR_VALUE:.2}): vary J4/J5 tilt >= 20 deg across poses instead of rotating J6 alone"
        ));
    }

    // Solve x = V diag(1/lambda) V^T rhs
    let mut x = [0.0f64; 6];
    for k in 0..6 {
        let mut vt_rhs = 0.0;
        for i in 0..6 {
            vt_rhs += eigvecs[i][k] * rhs[i];
        }
        let coeff = vt_rhs / eigvals[k];
        for i in 0..6 {
            x[i] += eigvecs[i][k] * coeff;
        }
    }

    let tcp = [x[0], x[1], x[2]];
    let pref = [x[3], x[4], x[5]];

    let mut sum_sq = 0.0;
    let mut max_err = 0.0f64;
    for (p, r) in samples {
        let pred = kinematics::add(p, &kinematics::mat_vec(r, &tcp));
        let err = kinematics::norm(&kinematics::sub(&pred, &pref));
        sum_sq += err * err;
        max_err = max_err.max(err);
    }
    let rms = (sum_sq / samples.len() as f64).sqrt();

    Ok(PivotTcpSolution {
        tcp_offset_m: tcp,
        ref_point_base_m: pref,
        rms_error_m: rms,
        max_error_m: max_err,
        min_singular_value: min_sv,
    })
}

/// Cyclic Jacobi eigendecomposition for a symmetric 6x6 matrix.
/// Returns `(eigenvalues, V)` where column `k` of `V` is the unit eigenvector for `eigenvalues[k]`.
fn jacobi_eigen_6x6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = [[0.0f64; 6]; 6];
    for i in 0..6 {
        v[i][i] = 1.0;
    }
    for _ in 0..80 {
        let mut max_off = 0.0f64;
        let (mut p, mut q) = (0, 1);
        for i in 0..6 {
            for j in (i + 1)..6 {
                let val = a[i][j].abs();
                if val > max_off {
                    max_off = val;
                    p = i;
                    q = j;
                }
            }
        }
        if max_off < 1e-14 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        for k in 0..6 {
            if k != p && k != q {
                let akp = a[k][p];
                let akq = a[k][q];
                a[k][p] = c * akp - s * akq;
                a[p][k] = a[k][p];
                a[k][q] = s * akp + c * akq;
                a[q][k] = a[k][q];
            }
            let vkp = v[k][p];
            let vkq = v[k][q];
            v[k][p] = c * vkp - s * vkq;
            v[k][q] = s * vkp + c * vkq;
        }
    }
    let eigvals = [a[0][0], a[1][1], a[2][2], a[3][3], a[4][4], a[5][5]];
    (eigvals, v)
}

/// Motion required after `Lift` so that the original table spot enters the safe FOV with
/// adequate parallax before running sensorless Eye-in-Hand grasp verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SuctionVerifyAction {
    /// Tilted mount (`|tilt_deg| >= 20°`, e.g. `v8_tilt38`): pitch wrist back to `camera_down`
    /// so the optical axis points straight at `P_obj,table` instead of shooting off-frame.
    CameraDownRecheck,
    /// Zero-tilt mount (`|tilt_deg| < 20°`, e.g. `v5`): shift laterally in base XY by `shift_m`
    /// to separate the table spot from the cup centre.
    LateralShiftRecheck { shift_m: f64 },
}

pub fn suction_verify_action(camera_tilt_deg: f64) -> SuctionVerifyAction {
    if camera_tilt_deg.abs() >= VERIFY_TILT_THRESHOLD_DEG {
        SuctionVerifyAction::CameraDownRecheck
    } else {
        SuctionVerifyAction::LateralShiftRecheck {
            shift_m: VERIFY_V5_LATERAL_SHIFT_M,
        }
    }
}

/// Outcome of FOV-gated Eye-in-Hand post-lift verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SuctionVerifyOutcome {
    /// Table spot is clearly inside the safe FOV `[margin..1-margin]^2` and no matching target
    /// remains on the table.
    Held { table_px: [f64; 2] },
    /// A matching target was still detected at the projected table spot -> dropped / missed.
    Dropped { table_px: [f64; 2], match_dist_px: f64 },
    /// Projected table spot fell outside the safe FOV -> NEVER false-positive `Held`!
    OutOfFov { norm_uv: Option<[f64; 2]> },
}

/// Evaluate sensorless post-lift Eye-in-Hand verification with strict in-FOV gating.
pub fn evaluate_eye_in_hand_recheck(
    cam: &CamModel,
    verify_pose_end: &Pose,
    obj_table_base: &Vec3,
    detections: &[Detection],
    target_label: &str,
    match_radius_px: f64,
    fov_margin_norm: f64,
) -> SuctionVerifyOutcome {
    let Some(table_px) = cam.project(verify_pose_end, obj_table_base) else {
        return SuctionVerifyOutcome::OutOfFov { norm_uv: None };
    };
    let u_norm = table_px[0] / cam.size[0];
    let v_norm = table_px[1] / cam.size[1];
    let lo = fov_margin_norm;
    let hi = 1.0 - fov_margin_norm;
    if !(lo..=hi).contains(&u_norm) || !(lo..=hi).contains(&v_norm) {
        return SuctionVerifyOutcome::OutOfFov {
            norm_uv: Some([u_norm, v_norm]),
        };
    }

    let mut best_dist = f64::INFINITY;
    for det in detections {
        if det.label != target_label {
            continue;
        }
        let px = cam.to_px(box_centre(&det.box_norm));
        let d = (px[0] - table_px[0]).hypot(px[1] - table_px[1]);
        if d < best_dist {
            best_dist = d;
        }
    }

    if best_dist <= match_radius_px {
        SuctionVerifyOutcome::Dropped {
            table_px,
            match_dist_px: best_dist,
        }
    } else {
        SuctionVerifyOutcome::Held { table_px }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grasp::{camera_down, look_down, table_violation, GraspSetup};
    use crate::model::CameraMount;

    // U-01: Non-vertical Transition retains dual lip points (+5mm guard); vertical Descend rigid
    // envelope strips only the compliant lips while keeping rigid nozzle root and camera guarded.
    #[test]
    fn u01_suction_envelope_full_vs_vertical_descend_rigid() {
        let spec = SuctionGraspSpec::default();
        let tcp = [0.095, 0.0, 0.0];
        let rigid_nozzle_root = [0.080, 0.0, 0.0]; // 15 mm behind bellows lip
        let base_env = vec![[0.0, 0.0, 0.0], tcp, rigid_nozzle_root];

        let full = suction_full_envelope(&base_env, &tcp, &spec);
        let lip1 = [0.095, -0.020, 0.0];
        let lip2 = [0.095, 0.020, 0.0];
        assert!(full.iter().any(|p| (p[1] - lip1[1]).abs() < 1e-6 && (p[0] - lip1[0]).abs() < 1e-6));
        assert!(full.iter().any(|p| (p[1] - lip2[1]).abs() < 1e-6 && (p[0] - lip2[0]).abs() < 1e-6));

        let r_down = look_down(&[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        let pose_high = Pose::new(r_down, [0.25, 0.0, 0.25]);
        // 38 deg tilted pose near table (pitch in end_link Z so y_end = +-20 mm lips dip +-12.3 mm):
        // At end_link z = 0.088 m:
        // - center tcp sits at 0.088 - 0.095*cos(38°) = +0.0131 m (> +5 mm, single-point misses it!)
        // - protruding cup lip sits at 0.088 - 0.0749 - 0.0123 = +0.0008 m (< +5 mm, full catches it!)
        let r_tilted = kinematics::mat_mul(&r_down, &kinematics::axis_r(&[0.0, 0.0, 1.0], 38.0_f64.to_radians()));
        let pose_tilted = Pose::new(r_tilted, [0.25, 0.0, 0.088]);
        assert!(
            table_violation(&pose_high, &pose_tilted, &base_env, 0.0).is_none(),
            "single-point tcp envelope alone misses the protruding cup lip"
        );
        assert!(
            table_violation(&pose_high, &pose_tilted, &full, 0.0).is_some(),
            "non-vertical full envelope must catch protruding bellows lip sweeping table"
        );

        // Vertical Descend onto 1.6 mm thin PCB at table_z = 0.0 with compress_m = 4 mm:
        // TCP target z = -0.0024 m -> end_link z = 0.095 - 0.0024 = 0.0926 m.
        // Rigid nozzle root sits at z = 0.0926 - 0.080 = +0.0126 m >= +0.005 m -> ALLOWED!
        let rigid = suction_rigid_envelope(&full, &tcp, &spec);
        assert!(rigid.iter().any(|p| (p[0] - rigid_nozzle_root[0]).abs() < 1e-6));
        assert!(!rigid.iter().any(|p| (p[0] - tcp[0]).abs() < 1e-6));

        let pose_thin_pcb = Pose::new(r_down, [0.25, 0.0, 0.0926]);
        assert!(
            table_violation(&pose_high, &pose_thin_pcb, &rigid, 0.0).is_none(),
            "vertical Descend rigid envelope must allow compliant lip compression on thin PCB"
        );

        // If rigid nozzle root itself drops below +5 mm (end_link z = 0.082 -> root z = 0.002 < 0.005),
        // rigid envelope MUST still reject!
        let pose_rigid_crash = Pose::new(r_down, [0.25, 0.0, 0.082]);
        assert!(
            table_violation(&pose_high, &pose_rigid_crash, &rigid, 0.0).is_some(),
            "rigid nozzle root dipping below table + 5 mm must still be rejected"
        );
    }

    // U-02: Descend Z targets top surface minus compress_m (never half-height) and clamps cleanly
    // at table_z - max_bellows_overtravel_m.
    #[test]
    fn u02_suction_descend_z_targets_top_surface_and_clamps_overtravel() {
        let spec = SuctionGraspSpec::default(); // compress=4mm, max_overtravel=5mm
        // Tall 60 mm box -> top 60 mm - 4 mm = 56 mm (NOT jaw half-height 30 mm)
        let z_tall = suction_descend_z_goal(0.0, 0.060, &spec);
        assert!((z_tall - 0.056).abs() < 1e-9);

        // Thin 1.6 mm PCB on table_z = 0.0 -> -2.4 mm (within -5 mm overtravel)
        let z_pcb = suction_descend_z_goal(0.0, 0.0016, &spec);
        assert!((z_pcb - (-0.0024)).abs() < 1e-9);

        // Excessive compression clamped at -max_bellows_overtravel_m (-5 mm)
        let mut deep_spec = spec.clone();
        deep_spec.compress_m = 0.010;
        let z_clamped = suction_descend_z_goal(0.0, 0.0, &deep_spec);
        assert!((z_clamped - (-0.005)).abs() < 1e-9);
    }

    // U-03: Dual-zone vs fail-safe single-zone Z1 selection guarding the 22 mm center dead zone.
    #[test]
    fn u03_select_suction_plan_avoids_22mm_dead_zone() {
        let spec = SuctionGraspSpec::default(); // min_dual = 66 mm, min_single = 26 mm

        // 1. Isotropic large object (80 x 80 mm) without angle -> dual All
        let p1 = select_suction_plan(Some(0.080), Some(0.080), None, false, &spec).unwrap();
        assert_eq!(p1.zone, EndEffectorZone::All);
        assert_eq!(p1.single_zone_offset_end_m, [0.0, 0.0, 0.0]);

        // 2. Long narrow object (80 x 30 mm) WITH reliable angle & aligned J6 -> dual All
        let p2 = select_suction_plan(Some(0.080), Some(0.030), Some(0.4), true, &spec).unwrap();
        assert_eq!(p2.zone, EndEffectorZone::All);
        assert_eq!(p2.align_long_axis_rad, Some(0.4));

        // 3. Long narrow object (80 x 30 mm) WITHOUT reliable angle -> fail-safe single Zone(1) + 20 mm
        let p3 = select_suction_plan(Some(0.080), Some(0.030), None, false, &spec).unwrap();
        assert_eq!(p3.zone, EndEffectorZone::Zone(1));
        assert_eq!(p3.single_zone_offset_end_m, [0.0, -0.020, 0.0]);

        // 4. Long narrow object WITH angle but J6 NOT aligned -> fail-safe single Zone(1)
        let p3b = select_suction_plan(Some(0.080), Some(0.030), Some(0.4), false, &spec).unwrap();
        assert_eq!(p3b.zone, EndEffectorZone::Zone(1));

        // 5. Unknown dimensions -> fail-safe single Zone(1) (never center over 22 mm air gap!)
        let p4 = select_suction_plan(None, None, None, false, &spec).unwrap();
        assert_eq!(p4.zone, EndEffectorZone::Zone(1));
        assert_eq!(p4.single_zone_offset_end_m, [0.0, -0.020, 0.0]);

        // 6. Compact 45 x 35 mm object -> single Zone(1)
        let p5 = select_suction_plan(Some(0.045), Some(0.035), Some(0.2), true, &spec).unwrap();
        assert_eq!(p5.zone, EndEffectorZone::Zone(1));

        // 7. Too small (15 x 15 mm < 26 mm) -> reject OBJECT_TOO_SMALL_FOR_SUCTION
        let err = select_suction_plan(Some(0.015), Some(0.015), None, false, &spec).unwrap_err();
        assert!(err.contains("OBJECT_TOO_SMALL_FOR_SUCTION"));
    }

    #[test]
    fn incomplete_dimensions_never_authorize_dual_suction() {
        let spec = SuctionGraspSpec::default();
        for (length, width) in [(Some(0.100), None), (None, Some(0.100)), (Some(f64::NAN), Some(0.100))] {
            let plan = select_suction_plan(length, width, Some(0.0), true, &spec).unwrap();
            assert_eq!(plan.zone, EndEffectorZone::Zone(1));
        }
        for (length, width) in [(Some(0.010), None), (None, Some(0.010)), (Some(f64::NAN), Some(0.010))] {
            assert!(select_suction_plan(length, width, None, false, &spec).unwrap_err().contains("OBJECT_TOO_SMALL_FOR_SUCTION"));
        }
    }

    // U-04: Full-rank 3D Pivot solver accurately recovers tcp_offset and rejects pure J6 rotation.
    #[test]
    fn u04_pivot_tcp_solver_full_rank_vs_rank_deficient_j6_only() {
        let true_tcp = [0.095, 0.002, -0.005];
        let true_pref = [0.28, -0.04, 0.012];
        let r_base = look_down(&[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);

        // 5 multi-tilt poses (pitch/roll >= 25 deg + varied J6 yaw)
        let tilts_deg: &[(f64, f64, f64)] = &[
            (0.0, 0.0, 0.0),
            (28.0, 0.0, 45.0),
            (-26.0, 10.0, -60.0),
            (0.0, 30.0, 90.0),
            (12.0, -28.0, 160.0),
        ];
        let mut full_samples = Vec::new();
        for &(rx, ry, rz) in tilts_deg {
            let r_delta = kinematics::rpy_to_r(rx.to_radians(), ry.to_radians(), rz.to_radians());
            let r = kinematics::mat_mul(&r_delta, &r_base);
            let p = kinematics::sub(&true_pref, &kinematics::mat_vec(&r, &true_tcp));
            full_samples.push((p, r));
        }
        let sol = solve_pivot_tcp_3d(&full_samples).unwrap();
        assert!(sol.min_singular_value > PIVOT_MIN_SINGULAR_VALUE);
        assert!(sol.rms_error_m < 1e-6, "rms={}", sol.rms_error_m);
        for i in 0..3 {
            assert!((sol.tcp_offset_m[i] - true_tcp[i]).abs() < 1e-6);
            assert!((sol.ref_point_base_m[i] - true_pref[i]).abs() < 1e-6);
        }

        // Pure J6 rotation about vertical axis (rank-deficient: axial tcp_offset[0] unobservable!)
        let mut j6_only = Vec::new();
        for yaw_deg in [0.0_f64, 45.0, 90.0, 135.0, 180.0] {
            let r = kinematics::mat_mul(&kinematics::axis_r(&[0.0, 0.0, 1.0], yaw_deg.to_radians()), &r_base);
            let p = kinematics::sub(&true_pref, &kinematics::mat_vec(&r, &true_tcp));
            j6_only.push((p, r));
        }
        let err = solve_pivot_tcp_3d(&j6_only).unwrap_err();
        assert!(err.contains("rank-deficient"), "unexpected err: {err}");
    }

    // U-05: v8_tilt38 look_down projects out-of-FOV (must NOT false-positive Held!); pitching back
    // to camera_down brings the table spot into the safe FOV center for accurate Dropped/Held check.
    #[test]
    fn u05_eye_in_hand_verify_fov_guard_and_camera_down_recheck() {
        assert_eq!(suction_verify_action(-38.0), SuctionVerifyAction::CameraDownRecheck);
        assert_eq!(
            suction_verify_action(0.0),
            SuctionVerifyAction::LateralShiftRecheck { shift_m: VERIFY_V5_LATERAL_SHIFT_M }
        );

        let mut setup = GraspSetup::default();
        setup.camera_tilt_deg = -38.0;
        let mount = CameraMount {
            flip: false,
            rot_deg: 0.0,
            tilt_deg: -38.0,
            offset_m: Some([-0.066, 0.0, -0.066]),
            ..Default::default()
        };
        let arm_model = crate::chain::ArmModel::REBOT_DEV_ARM;
        let cam = CamModel::assumed(&arm_model, &setup, &mount);

        let r_look_down = look_down(&[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        let obj_table = [0.25, 0.0, 0.0];
        // At Lift (end_link z = 0.22 m, look_down) with -38° tilt, table spot projects out of FOV!
        let lift_look_down = Pose::new(r_look_down, [0.25, 0.0, 0.22]);
        let res_oof = evaluate_eye_in_hand_recheck(
            &cam,
            &lift_look_down,
            &obj_table,
            &[],
            "pcb",
            45.0,
            0.08,
        );
        assert!(
            matches!(res_oof, SuctionVerifyOutcome::OutOfFov { .. }),
            "out-of-FOV projection must NEVER false-positive Held, got {res_oof:?}"
        );

        // Pitch back to camera_down so optical axis points straight at obj_table:
        let r_cam_down = camera_down(&r_look_down, &cam.rec);
        let lens_off = kinematics::mat_vec(&r_cam_down, &cam.offset);
        // Place lens directly above obj_table at z = 0.25 m
        let verify_cam_down = Pose::new(
            r_cam_down,
            [obj_table[0] - lens_off[0], obj_table[1] - lens_off[1], 0.25 - lens_off[2]],
        );

        // Case A: Table is clear -> Held!
        let res_held = evaluate_eye_in_hand_recheck(
            &cam,
            &verify_cam_down,
            &obj_table,
            &[],
            "pcb",
            45.0,
            0.08,
        );
        assert!(matches!(res_held, SuctionVerifyOutcome::Held { .. }), "expected Held, got {res_held:?}");

        // Case B: Object still sitting at center of table -> Dropped!
        let det_on_table = Detection {
            label: "pcb".into(),
            score: 0.92,
            raw_score_valid: true,
            box_norm: [0.45, 0.45, 0.55, 0.55],
            angle_deg: None,
            angle_conf: None,
            grasp_width_px: None,
            mask_focus: false,
            disp_fg: None,
            disp_bg: None,
            depth_conf: None,
            length_px: None,
            jaw_clear: None,
            depth_angle_deg: None,
            depth_angle_conf: None,
            depth_width_px: None,
            contour_norm: None,
        };
        let res_dropped = evaluate_eye_in_hand_recheck(
            &cam,
            &verify_cam_down,
            &obj_table,
            &[det_on_table],
            "pcb",
            45.0,
            0.08,
        );
        assert!(
            matches!(res_dropped, SuctionVerifyOutcome::Dropped { .. }),
            "expected Dropped when object remains on table, got {res_dropped:?}"
        );
    }

    #[test]
    fn u06_split_workspace_allows_compliant_lip_overtravel_but_blocks_rigid_and_excess_depth() {
        let mut cfg = crate::model::ArmConfig::rebot_dm();
        cfg.tcp_offset = [0.105, 0.0, 0.0];
        cfg.permanent_tool_check_points_end_m = vec![[0.065, 0.0, 0.0]];
        cfg.rebuild_effective_check_points().unwrap();
        let ws = cfg.workspace.as_ref().unwrap();
        let spec = SuctionGraspSpec {
            compress_m: 0.004,
            max_bellows_overtravel_m: 0.005,
            ..Default::default()
        };
        let descent = suction_compliant_descent(cfg.tcp_offset, None, &spec);
        let (ws_rigid, ws_lip) =
            split_workspace_for_suction_descend(ws, cfg.tcp_offset, &descent);

        // ws_rigid keeps original floor_z_m and keeps rigid housing point [0.065,0,0],
        // while removing the compliant lip [0.105,0,0].
        assert!((ws_rigid.floor_z_m - ws.floor_z_m).abs() < 1e-6);
        assert!(ws_rigid
            .check_points_end_m
            .iter()
            .any(|p| (p[0] - 0.065).abs() < 1e-5));
        assert!(!ws_rigid
            .check_points_end_m
            .iter()
            .any(|p| (p[0] - 0.105).abs() < 1e-5));

        // ws_lip lowers floor_z_m strictly by max_bellows_overtravel_m and checks all 3 lip points.
        assert!(
            (f64::from(ws_lip.floor_z_m) - (f64::from(ws.floor_z_m) - 0.005)).abs() < 1e-5
        );
        assert_eq!(ws_lip.check_points_end_m.len(), 3);
    }
}
