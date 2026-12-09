use serde::{Deserialize, Serialize};
use super::*;

/// Mapping between J7 angle (rad) and jaw opening (m).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct JawOpening {
    /// [[j7_rad, opening_m], ...]
    pub points: Vec<[f32; 2]>,
    pub calibrated: bool,
}

impl JawOpening {
    pub const SIM_DEFAULT_POINTS: [[f32; 2]; 2] = [[0.0, 0.0], [-5.7, 0.085]];

    pub fn sim_default() -> Self {
        Self {
            points: Self::SIM_DEFAULT_POINTS.to_vec(),
            calibrated: false,
        }
    }

    /// Validate: piecewise-linear, monotonic, >= 2 points, inside J7 limits, openings in [0, 0.2] m.
    pub fn validate(&self, j7_limit: Option<&JointLimit>) -> Result<(), String> {
        if self.points.len() < 2 {
            return Err("jaw_opening requires at least 2 points".into());
        }
        for (i, p) in self.points.iter().enumerate() {
            let [j7, w] = *p;
            if !j7.is_finite() || !w.is_finite() {
                return Err(format!("jaw_opening point {i} values must be finite"));
            }
            if !(0.0..=0.2).contains(&w) {
                return Err(format!("jaw_opening opening {w} must be in [0, 0.2] m"));
            }
            if let Some(lim) = j7_limit {
                if j7 < lim.min_position - 1e-4 || j7 > lim.max_position + 1e-4 {
                    return Err(format!("jaw_opening j7 {j7} outside J7 limits [{}, {}]", lim.min_position, lim.max_position));
                }
            }
        }
        let d_j7_0 = self.points[1][0] - self.points[0][0];
        let d_w_0 = self.points[1][1] - self.points[0][1];
        if d_j7_0.abs() < 1e-6 || d_w_0.abs() < 1e-6 {
            return Err("jaw_opening points must be strictly monotonic".into());
        }
        for w in self.points.windows(2) {
            let dj = w[1][0] - w[0][0];
            let dw = w[1][1] - w[0][1];
            if dj.abs() < 1e-6 || dw.abs() < 1e-6 {
                return Err("jaw_opening points must be strictly monotonic".into());
            }
            if (dj > 0.0) != (d_j7_0 > 0.0) || (dw > 0.0) != (d_w_0 > 0.0) {
                return Err("jaw_opening points must be strictly monotonic".into());
            }
        }
        Ok(())
    }

    /// Piecewise linear lookup of jaw opening (m) for joint J7 (rad).
    pub fn opening_m(&self, j7_rad: f32) -> f32 {
        if self.points.is_empty() { return 0.0; }
        if self.points.len() == 1 { return self.points[0][1]; }
        let p_first = self.points[0];
        let p_last = self.points[self.points.len() - 1];
        let dir = p_last[0] - p_first[0];
        if dir > 0.0 {
            if j7_rad <= p_first[0] { return p_first[1]; }
            if j7_rad >= p_last[0] { return p_last[1]; }
        } else {
            if j7_rad >= p_first[0] { return p_first[1]; }
            if j7_rad <= p_last[0] { return p_last[1]; }
        }
        for w in self.points.windows(2) {
            let (p0, p1) = (w[0], w[1]);
            let span = p1[0] - p0[0];
            if span.abs() > 1e-6 {
                let t = (j7_rad - p0[0]) / span;
                if (0.0..=1.0).contains(&t) {
                    return p0[1] + t * (p1[1] - p0[1]);
                }
            }
        }
        p_last[1]
    }

    /// Inverse lookup: target J7 (rad) for a given jaw opening (m).
    pub fn j7_for(&self, opening: f32) -> f32 {
        if self.points.is_empty() { return 0.0; }
        if self.points.len() == 1 { return self.points[0][0]; }
        let p_first = self.points[0];
        let p_last = self.points[self.points.len() - 1];
        let dir = p_last[1] - p_first[1];
        if dir > 0.0 {
            if opening <= p_first[1] { return p_first[0]; }
            if opening >= p_last[1] { return p_last[0]; }
        } else {
            if opening >= p_first[1] { return p_first[0]; }
            if opening <= p_last[1] { return p_last[0]; }
        }
        for w in self.points.windows(2) {
            let (p0, p1) = (w[0], w[1]);
            let span = p1[1] - p0[1];
            if span.abs() > 1e-6 {
                let t = (opening - p0[1]) / span;
                if (0.0..=1.0).contains(&t) {
                    return p0[0] + t * (p1[0] - p0[0]);
                }
            }
        }
        p_last[0]
    }
}

pub(super) fn default_true() -> bool {
    true
}

pub(super) fn is_zero_tcp(v: &[f64; 3]) -> bool {
    *v == [0.0; 3]
}

pub(super) fn is_stock_active_tool(t: &crate::tool::ActiveToolInfo) -> bool {
    t.is_stock && t.id == crate::tool::STOCK_TOOL_ID
}

pub(super) fn is_true(b: &bool) -> bool {
    *b
}

fn is_default_holding_mode(m: &HoldingMode) -> bool {
    matches!(m, HoldingMode::TorqueAndGap)
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldingMode {
    #[default]
    TorqueAndGap,
    PositionGap,
    LoadAndGap,
}

pub type HoldingDetection = HoldingMode;

/// Gripper action parameters (`/api/v1/action/gripper`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GripperPolicy {
    /// J7 at 0 % open (rad).
    pub closed_rad: f32,
    /// J7 at 100 % open (rad).
    pub open_rad: f32,
    /// A grasp holds an object when the jaw stopped at least this far from closed (rad) ...
    pub holding_gap_rad: f32,
    /// ... and the median |tau7| over the squeeze window is at least this (N·m).
    pub holding_torque_nm: f32,
    /// Position offset past the contact point that produces the grip force under POS_VEL (rad).
    pub squeeze_rad: f32,
    /// Squeeze window before the holding verdict (ms).
    pub settle_ms: u64,
    /// Angle-to-opening calibration mapping; absent by default (uses built-in sim model).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_opening: Option<JawOpening>,
    #[serde(default = "default_true", skip_serializing_if = "is_true")]
    pub zero_check_supported: bool,
    #[serde(default, skip_serializing_if = "is_default_holding_mode")]
    pub holding_mode: HoldingMode,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holding_load_fraction: Option<f32>,
    /// Absolute gripper torque cap while closing (N·m): |τ| above it on fresh feedback for
    /// [`crate::supervisor::GRIPPER_FORCE_CAP_TICKS`] ticks latches the stall whatever the jaw
    /// speed and holds the measured position. Absent: no cap (drivers without torque feedback).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_close_torque_nm: Option<f32>,
    /// Grasp contact (close with grasp detection): |τ| at or above this (N·m) for 2 ticks while
    /// closing marks the contact point; the jaw then closes slowly to contact + squeeze_rad and
    /// never further. Absent: contact from the following error only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact_torque_nm: Option<f32>,
    /// Bound on how far the gripper command may run ahead of the measured jaw in the closing
    /// direction (rad), torque on and fresh feedback, so a blocked jaw cannot build a large
    /// position error. Absent: no bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_lead_rad: Option<f32>,
    /// Contact regulator of servo streams and live policies (rad/s; needs `contact_torque_nm`
    /// and torque feedback). From the contact (|τ| at or above `contact_torque_nm`, or at or
    /// above the stall threshold with the jaw still, while the stream closes) the J7 command
    /// may run ahead of the last written command by at most this speed while |τ| is below
    /// `contact_torque_nm`; at or above it the lead over the measured jaw is scaled by
    /// `contact_torque_nm / |τ|`, which holds the grip near `contact_torque_nm` whatever the
    /// object stiffness. Ends when the jaw opens 0.05 rad past the contact point, when the jaw
    /// closes on 0.1 rad with |τ| below half of `contact_torque_nm` (the object gave way), or
    /// when the stream ends. Gripper actions (grasp) keep their own contact handling. Absent: off.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stream_contact_speed_rad_s: Option<f32>,
    /// J7 speed (rad/s) of closing gripper steps that armd plans itself: grasp, place and
    /// sequence closes and moves, and every closing stroke of `gripper_calibrate`. Absent:
    /// [`DEFAULT_CLOSE_SPEED_RAD_S`]. A gripper action keeps its own `speed`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub close_speed_rad_s: Option<f32>,
}

/// Default `gripper_policy.close_speed_rad_s` (rad/s): the grasp contact speed
/// (`motion::GRIPPER_CONTACT_SPEED`).
pub const DEFAULT_CLOSE_SPEED_RAD_S: f32 = 0.3;

impl GripperPolicy {
    /// Limit a single closing motion while retaining the profile's force ceiling.
    pub fn apply_close_torque_override(&mut self, close_torque_nm: Option<f32>) {
        let Some(req) = close_torque_nm.filter(|v| v.is_finite() && *v > 0.0) else { return };
        let cap = self.max_close_torque_nm.map_or(req, |profile_cap| req.min(profile_cap)).max(self.holding_torque_nm);
        self.max_close_torque_nm = Some(cap);
        if let Some(contact) = self.contact_torque_nm {
            let contact_cap = if cap > self.holding_torque_nm {
                (cap * 0.75).max(self.holding_torque_nm).min(cap * 0.95)
            } else {
                cap * 0.95
            };
            self.contact_torque_nm = Some(contact.min(contact_cap));
        }
    }

    /// `close_speed_rad_s` or [`DEFAULT_CLOSE_SPEED_RAD_S`] (rad/s).
    pub fn close_speed(&self) -> f64 { f64::from(self.close_speed_rad_s.unwrap_or(DEFAULT_CLOSE_SPEED_RAD_S)) }

    /// Zero-allocation copy of all scalar policy fields with `jaw_opening: None`
    /// (used on the RT thread when constructing [`crate::motion::GripperMotion`], which never
    /// reads `jaw_opening`).
    pub fn clone_without_jaw_opening(&self) -> Self {
        Self {
            closed_rad: self.closed_rad,
            open_rad: self.open_rad,
            holding_gap_rad: self.holding_gap_rad,
            holding_torque_nm: self.holding_torque_nm,
            squeeze_rad: self.squeeze_rad,
            settle_ms: self.settle_ms,
            jaw_opening: None,
            zero_check_supported: self.zero_check_supported,
            holding_mode: self.holding_mode,
            holding_load_fraction: self.holding_load_fraction,
            max_close_torque_nm: self.max_close_torque_nm,
            contact_torque_nm: self.contact_torque_nm,
            max_lead_rad: self.max_lead_rad,
            stream_contact_speed_rad_s: self.stream_contact_speed_rad_s,
            close_speed_rad_s: self.close_speed_rad_s,
        }
    }

    /// Thresholds from the MIT-mode project; holding torque and squeeze need verification in POS_VEL.
    /// holding_torque_nm 0.0667 is the former 0.12 read with TMAX 18, converted to the
    /// J7 motor's real TMAX 10 (0.12 × 10 / 18).
    pub fn rebot_dm() -> Self {
        Self {
            closed_rad: 0.0,
            open_rad: -5.7,
            holding_gap_rad: 0.30,
            holding_torque_nm: 0.0667,
            squeeze_rad: 0.15,
            settle_ms: 300,
            jaw_opening: None,
            zero_check_supported: true,
            holding_mode: HoldingMode::TorqueAndGap,
            holding_load_fraction: None,
            // Office B601-DM 2026-11-20 (rc10, toy banana, black box 5 Hz): free close at
            // ~1 rad/s reads 0.30-0.45 N·m, the first contact sample 0.85 N·m; the torque then
            // rose to 5.0 N·m while the jaw kept moving at ~1 rad/s and a finger broke.
            // Cap 1.0 N·m: 2.2x the free-close peak, a fifth of the torque at the break.
            max_close_torque_nm: Some(1.0),
            // same log: 1.3x the free-close peak, below the first contact sample (0.85)
            contact_torque_nm: Some(0.6),
            // free close at 1 rad/s lags 0.21-0.23 rad behind the command (same log)
            max_lead_rad: Some(0.35),
            // the grasp contact speed (motion::GRIPPER_CONTACT_SPEED): one 20 ms tick adds
            // 0.006 rad of lead, 0.18 N·m on a 30 N·m/rad contact
            stream_contact_speed_rad_s: Some(0.3),
            close_speed_rad_s: None,
        }
    }

    /// Jaw opening model (or the built-in uncalibrated sim default).
    pub fn jaw_opening(&self) -> Cow<'_, JawOpening> {
        match &self.jaw_opening {
            Some(jo) => Cow::Borrowed(jo),
            None => Cow::Owned(JawOpening::sim_default()),
        }
    }

    pub fn opening_m(&self, j7_rad: f32) -> f32 {
        self.jaw_opening().opening_m(j7_rad)
    }

    pub fn j7_for(&self, opening: f32) -> f32 {
        self.jaw_opening().j7_for(opening)
    }

    pub fn is_calibrated(&self) -> bool {
        self.jaw_opening.as_ref().is_some_and(|jo| jo.calibrated)
    }
}

/// Unified post-merge validation for an effective [`GripperPolicy`]: checks policy bounds,
/// `jaw_opening` monotonicity, direction (`open_rad` wider than `closed_rad`), full angular span
/// coverage `[min(closed, open), max(closed, open)]`, and reachable open width `>= max_grasp_width_m`.
pub fn validate_effective_gripper_policy(
    g: &GripperPolicy,
    lim: Option<&JointLimit>,
    max_grasp_width_m: Option<f64>,
) -> Result<(), String> {
    validate_effective_gripper_policy_with_mode(g, lim, max_grasp_width_m, true, true)
}

/// Like [`validate_effective_gripper_policy`], optionally skipping J7 limit checks on
/// `jaw_opening` points (after a calibration zero-offset shift clamped only `open_rad`).
pub fn validate_effective_gripper_policy_ex(
    g: &GripperPolicy,
    lim: Option<&JointLimit>,
    max_grasp_width_m: Option<f64>,
    check_jaw_limits: bool,
) -> Result<(), String> {
    validate_effective_gripper_policy_with_mode(g, lim, max_grasp_width_m, check_jaw_limits, true)
}

/// Like [`validate_effective_gripper_policy_ex`], with explicit `allow_sim_default` gate:
/// when `false` and `max_grasp_width_m > 0`, missing `jaw_opening` is rejected instead of falling
/// back to [`JawOpening::sim_default()`].
pub fn validate_effective_gripper_policy_with_mode(
    g: &GripperPolicy,
    lim: Option<&JointLimit>,
    max_grasp_width_m: Option<f64>,
    check_jaw_limits: bool,
    allow_sim_default: bool,
) -> Result<(), String> {
    let in_lim = |v: f32| lim.is_none_or(|l| v >= l.min_position && v <= l.max_position);
    if ![g.closed_rad, g.open_rad, g.holding_gap_rad, g.holding_torque_nm, g.squeeze_rad]
        .iter()
        .all(|v| v.is_finite())
        || !in_lim(g.closed_rad)
        || !in_lim(g.open_rad)
        || (g.closed_rad - g.open_rad).abs() < 0.1
        || g.holding_gap_rad < 0.0
        || g.holding_torque_nm < 0.0
        || !(0.0..=0.5).contains(&g.squeeze_rad)
        || g.settle_ms == 0
        || g.settle_ms > 5000
    {
        return Err(
            "Invalid gripper policy (open/closed inside the gripper joint limits, 0 <= squeeze_rad <= 0.5)"
                .into(),
        );
    }
    if let Some(frac) = g.holding_load_fraction {
        if !frac.is_finite() || !(0.0..=1.0).contains(&frac) {
            return Err("Invalid gripper policy: holding_load_fraction must be in 0.0..=1.0".into());
        }
    }
    let positive = |v: Option<f32>| v.is_none_or(|v| v.is_finite() && v > 0.0);
    if !positive(g.max_close_torque_nm)
        || !positive(g.contact_torque_nm)
        || !positive(g.max_lead_rad)
        || !positive(g.stream_contact_speed_rad_s)
    {
        return Err("Invalid gripper policy: max_close_torque_nm, contact_torque_nm, max_lead_rad and stream_contact_speed_rad_s must be positive".into());
    }
    if g.close_speed_rad_s.is_some_and(|v| !(v.is_finite() && v > 0.0 && v <= 2.0)) {
        return Err("Invalid gripper policy: close_speed_rad_s must be in (0, 2] rad/s".into());
    }
    if let (Some(cap), Some(contact)) = (g.max_close_torque_nm, g.contact_torque_nm) {
        if contact >= cap {
            return Err(
                "Invalid gripper policy: contact_torque_nm must be below max_close_torque_nm".into(),
            );
        }
    }
    if g.holding_mode == HoldingMode::LoadAndGap && g.holding_load_fraction.unwrap_or(0.0) <= 0.0 {
        return Err(
            "Invalid gripper policy: LoadAndGap holding mode requires holding_load_fraction > 0.0"
                .into(),
        );
    }
    if let Some(jo) = &g.jaw_opening {
        jo.validate(if check_jaw_limits { lim } else { None })
            .map_err(|e| format!("Invalid gripper policy: {e}"))?;
        let w_closed = jo.opening_m(g.closed_rad);
        let w_open = jo.opening_m(g.open_rad);
        if w_open <= w_closed + 1e-6 {
            return Err(format!(
                "Invalid gripper policy: jaw_opening at open_rad ({w_open:.4} m) must be wider than at closed_rad ({w_closed:.4} m)"
            ));
        }
        let first = jo.points.first().expect("validated >= 2 points");
        let last = jo.points.last().expect("validated >= 2 points");
        let slope_dir = (last[1] - first[1]) / (last[0] - first[0]);
        if slope_dir * (g.open_rad - g.closed_rad) <= 0.0 {
            return Err(
                "Invalid gripper policy: jaw_opening direction opposes closed_rad -> open_rad"
                    .into(),
            );
        }
        let jo_min = jo.points.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let jo_max = jo.points.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
        let pol_min = g.closed_rad.min(g.open_rad);
        let pol_max = g.closed_rad.max(g.open_rad);
        if jo_min > pol_min + 1e-4 || jo_max < pol_max - 1e-4 {
            return Err(format!(
                "Invalid gripper policy: jaw_opening span [{jo_min:.4}, {jo_max:.4}] does not cover policy span [{pol_min:.4}, {pol_max:.4}]"
            ));
        }
    }
    if let Some(max_w) = max_grasp_width_m.filter(|w| *w > 0.0) {
        if !allow_sim_default && g.jaw_opening.is_none() {
            return Err(format!(
                "Invalid gripper policy: jaw_opening calibration curve is required on physical/non-stock tools to verify max_grasp_width_m {max_w:.4} m"
            ));
        }
        let w_open = g.opening_m(g.open_rad);
        if f64::from(w_open) + 1e-6 < max_w {
            return Err(format!(
                "Invalid gripper policy: reachable open width {w_open:.4} m is below max_grasp_width_m {max_w:.4} m"
            ));
        }
    }
    Ok(())
}

/// How a grasp setup's `max_grasp_width_m` relates to the gripper's jaw curve. Never an
/// error: persisted setups and gripper calibrations stay valid whatever the result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GraspWidthCheck {
    /// `max_grasp_width_m` is 0 (width check off).
    Off,
    /// The jaw curve opens at least `max_grasp_width_m`.
    Verified { curve_max_m: f64 },
    /// No jaw curve on a physical follower: `max_grasp_width_m` is unverified and used as set.
    Unverified,
    /// The jaw curve opens less than `max_grasp_width_m`: grasps use `curve_max_m`.
    Clamped { curve_max_m: f64 },
}

impl GraspWidthCheck {
    /// Status name for the API (`off`, `verified`, `unverified`, `clamped`).
    pub fn status(&self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Verified { .. } => "verified",
            Self::Unverified => "unverified",
            Self::Clamped { .. } => "clamped",
        }
    }

    /// The max grasp width grasps use for a setup value `max_w`.
    pub fn effective_max_m(&self, max_w: f64) -> f64 {
        match self {
            Self::Clamped { curve_max_m } => max_w.min(*curve_max_m),
            _ => max_w,
        }
    }

    /// The curve's open width (None without a curve or with the check off).
    pub fn curve_max_m(&self) -> Option<f64> {
        match self {
            Self::Verified { curve_max_m } | Self::Clamped { curve_max_m } => Some(*curve_max_m),
            _ => None,
        }
    }
}

/// Compare `max_w` with the open width of `g`'s jaw curve. `require_real_curve` (physical
/// follower): a missing curve gives [`GraspWidthCheck::Unverified`] instead of comparing against
/// `JawOpening::sim_default()`.
pub fn check_grasp_width(g: &GripperPolicy, max_w: f64, require_real_curve: bool) -> GraspWidthCheck {
    if max_w <= 0.0 {
        return GraspWidthCheck::Off;
    }
    if require_real_curve && g.jaw_opening.is_none() {
        return GraspWidthCheck::Unverified;
    }
    let curve_max_m = f64::from(g.opening_m(g.open_rad));
    if curve_max_m + 1e-6 < max_w {
        GraspWidthCheck::Clamped { curve_max_m }
    } else {
        GraspWidthCheck::Verified { curve_max_m }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn close_torque_override_respects_profile_and_holding_thresholds() {
        let profile = GripperPolicy::rebot_dm();
        for req in [None, Some(f32::NAN), Some(f32::INFINITY), Some(0.0), Some(-0.1), Some(1.0), Some(2.0)] {
            let mut policy = profile.clone();
            policy.apply_close_torque_override(req);
            assert_eq!(policy, profile);
        }
        for (req, cap, contact) in [
            (0.4, 0.4, 0.3),
            (0.08, 0.08, profile.holding_torque_nm),
            (0.01, profile.holding_torque_nm, profile.holding_torque_nm * 0.95),
        ] {
            let mut policy = profile.clone();
            policy.apply_close_torque_override(Some(req));
            assert_eq!(policy.max_close_torque_nm, Some(cap));
            assert_eq!(policy.contact_torque_nm, Some(contact));
        }
        let mut uncapped = GripperPolicy { max_close_torque_nm: None, contact_torque_nm: None, ..profile };
        uncapped.apply_close_torque_override(Some(0.4));
        assert_eq!(uncapped.max_close_torque_nm, Some(0.4));
        assert_eq!(uncapped.contact_torque_nm, None);
    }

    #[test]
    fn jaw_opening_interpolation_and_clamping() {
        let jo = JawOpening::sim_default();
        assert!((jo.opening_m(0.0) - 0.0).abs() < 1e-6);
        assert!((jo.opening_m(-5.7) - 0.085).abs() < 1e-6);
        assert!((jo.opening_m(-2.85) - 0.0425).abs() < 1e-6);

        // Clamping outside bounds
        assert!((jo.opening_m(1.0) - 0.0).abs() < 1e-6);
        assert!((jo.opening_m(-10.0) - 0.085).abs() < 1e-6);

        // Inverse lookup
        assert!((jo.j7_for(0.0) - 0.0).abs() < 1e-6);
        assert!((jo.j7_for(0.085) - (-5.7)).abs() < 1e-6);
        let j7_55 = jo.j7_for(0.055);
        let expected_j7_55 = -5.7 * (0.055 / 0.085);
        assert!((j7_55 - expected_j7_55).abs() < 1e-5, "got {j7_55}, expected {expected_j7_55}");

        // Inverse clamping
        assert!((jo.j7_for(-0.1) - 0.0).abs() < 1e-6);
        assert!((jo.j7_for(0.2) - (-5.7)).abs() < 1e-6);

        // Multi-point piecewise linear
        let multi = JawOpening {
            points: vec![[0.0, 0.0], [-2.0, 0.030], [-5.7, 0.085]],
            calibrated: true,
        };
        assert!((multi.opening_m(-1.0) - 0.015).abs() < 1e-5);
        assert!((multi.j7_for(0.015) - (-1.0)).abs() < 1e-5);
        assert!((multi.opening_m(-3.85) - 0.0575).abs() < 1e-5);
    }

    #[test]
    fn jaw_opening_validation() {
        let lim = JointLimit::new("j7", -6.0, 6.0, 5.0, 10.0);

        // Default passes
        assert!(JawOpening::sim_default().validate(Some(&lim)).is_ok());

        // Less than 2 points fails
        let one_point = JawOpening { points: vec![[0.0, 0.0]], calibrated: false };
        assert!(one_point.validate(Some(&lim)).is_err());

        // Non-finite values fail
        let non_fin = JawOpening { points: vec![[0.0, 0.0], [f32::NAN, 0.085]], calibrated: false };
        assert!(non_fin.validate(Some(&lim)).is_err());

        // Opening out of [0, 0.2] fails
        let neg_w = JawOpening { points: vec![[0.0, -0.01], [-5.7, 0.085]], calibrated: false };
        assert!(neg_w.validate(Some(&lim)).is_err());
        let big_w = JawOpening { points: vec![[0.0, 0.0], [-5.7, 0.25]], calibrated: false };
        assert!(big_w.validate(Some(&lim)).is_err());

        // Outside J7 limits fails
        let out_j7 = JawOpening { points: vec![[0.0, 0.0], [-7.0, 0.085]], calibrated: false };
        assert!(out_j7.validate(Some(&lim)).is_err());

        // Non-monotonic fails
        let non_mono_j7 = JawOpening {
            points: vec![[0.0, 0.0], [-3.0, 0.040], [-2.0, 0.085]],
            calibrated: false,
        };
        assert!(non_mono_j7.validate(Some(&lim)).is_err());

        let non_mono_w = JawOpening {
            points: vec![[0.0, 0.0], [-2.0, 0.050], [-5.7, 0.030]],
            calibrated: false,
        };
        assert!(non_mono_w.validate(Some(&lim)).is_err());
    }
}
