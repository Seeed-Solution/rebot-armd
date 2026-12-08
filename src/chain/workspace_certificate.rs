//! Continuous return certificate for workspace recovery (`WorkspaceEvaluator`).
//!
//! Walks up to [`MAX_CELLS_PER_SEGMENT`] (8) chronological cells per segment over the executed
//! linear or power-fitted quintic curve. Uses outward-rounded interval FK and smooth-branch
//! interval directional derivatives (1A) to prove chronological withdrawal, clearance, and
//! no re-entry across every cell without heap allocation on RT.

use core::f64::consts::{FRAC_PI_2, PI, TAU};
use serde::{Deserialize, Serialize};

use super::{
    seg_seg_dist, ArmModel, EvalBufs, FrameRef, KinematicChain, WorkspaceEvaluator,
    WorkspaceFailure, WorkspaceFailureKindRt, WorkspaceFailureRt, MAX_CHAIN_JOINTS,
};
use crate::kinematics as k;
use crate::trajectory::{MultiJointQuinticTrajectory, QuinticPolynomial};

/// Maximum chronological cell evaluations per segment.
pub const MAX_CELLS_PER_SEGMENT: usize = 8;
/// RT inline slot cap for RT tick cap accounting (`8 cells × 256 slots × 8 joints`).
pub const MAX_RT_CERT_SLOTS: usize = k::MAX_STACK_WORKSPACE_SLOTS;
/// Maximum simultaneously intruding slots tracked inline in a `Copy` [`ReturnCertificate`].
/// Keeps `ReturnCertificate` compact (~288 B instead of >1 KB) while supporting arbitrary
/// workspace slot counts (`u16::MAX`) with zero overflow when `<= 32` slots intrude at entry.
pub const MAX_CERT_INTRUDING_SLOTS: usize = 32;
/// RT joint cap (`MAX_CHAIN_JOINTS` = 8).
pub const MAX_RT_CERT_JOINTS: usize = MAX_CHAIN_JOINTS;
/// Default single-segment / non-RT proof work cap: 8 cells × 256 slots × 8 joints.
pub const MAX_RT_CERT_WORK: usize = MAX_CELLS_PER_SEGMENT * MAX_RT_CERT_SLOTS * MAX_RT_CERT_JOINTS;
/// FK-equivalent cost of one RT certificate cell (`1.54 ms / 0.25 ms ≈ 6`).
pub const RT_CERT_CELL_FK_EQUIV: usize = 6;
/// Off-thread whole-plan Cartesian cell cap (400 segments × 8 + 8 bridge cells).
pub const MAX_OFF_THREAD_CARTESIAN_CELLS: usize = 3_208;
/// Fixed segment count for quintic certification (matches 21 uniform knots).
pub const QUINTIC_CERT_SEGMENTS: usize = 20;

/// Kind of refusal witness produced by the continuous return certificate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReturnWitnessKind {
    Violation,
    ReturnUnverified,
}

/// Fixed-size (`Copy`) witness describing the first blocking slot and normalized cell.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ReturnWitness {
    pub kind: ReturnWitnessKind,
    pub slot: u16,
    pub segment: u16,
    pub u_lo: f64,
    pub u_hi: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_lo_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_hi_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub allowance_m: Option<f64>,
}

/// Optional half-displacement advice emitted ONLY for unverified jogs when certified off-thread.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ReturnAdvice {
    Joint {
        delta_rad: Vec<f32>,
        target_positions: Vec<f32>,
        label: String,
    },
    Cartesian {
        delta_m: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_rpy_rad: Option<[f64; 3]>,
        label: String,
    },
}

/// Executed curve interpolation family bound to a [`ReturnCertificate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CertCurveKind {
    Linear,
    Quintic,
}

/// Compact `Copy` certificate (~312 B) attached to prepared motion/Cartesian payloads and checked
/// against the live `measured -> commanded` bridge at commit time (0 heap allocations on RT).
#[derive(Debug, Clone, Copy, PartialEq)]
    pub struct ReturnCertificate {
    pub curve: CertCurveKind,
    pub(crate) end_point_floor_allowance: Option<super::EndPointFloorAllowance>,
    binding: Option<[u64; 2]>,
    pub workspace_revision: u64,
    pub authority_epoch: u64,
    pub stop_generation: u64,
    pub parent_id: u64,
    pub child_seq: u32,
    pub dof: u8,
    pub num_slots: u16,
    pub start_outside: bool,
    pub intruding_overflow: bool,
    pub num_intruding: u8,
    /// Sorted `(slot_index, req_entry_m)` pairs for slots that entered the certified plan
    /// intruding (`entry_d > eps`), with `req_entry_m` rounded UP in `f32`. Every other slot in
    /// `0..num_slots` entered clear (`m_live <= eps` required at install time).
    pub intruding_slots: [(u16, f32); MAX_CERT_INTRUDING_SLOTS],
}

/// Compact (16-byte) off-thread identity & curve binding for a pre-certified second-leg same-side
/// approach quintic. Binds `(workspace_revision, authority_epoch, stop_generation, parent_id,
/// child_seq, dof, start[..dof], target[..dof], duration_s)` via a 128-bit digest (0 RT allocs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApproachCertBinding {
    pub digest: [u64; 2],
}

impl ApproachCertBinding {
    #[inline]
    fn mix(mut a: u64, mut b: u64, v: u64) -> (u64, u64) {
        a ^= v;
        a = a.wrapping_mul(0x0000_0100_0000_01b3);
        b ^= v.wrapping_add(0x9e37_79b9_7f4a_7c15);
        b = (b ^ (b >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        (a, b)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn new(
        workspace_revision: u64,
        authority_epoch: u64,
        stop_generation: u64,
        parent_id: u64,
        child_seq: u32,
        start: &[f32],
        target: &[f32],
        duration_s: f64,
    ) -> Self {
        let dof = start.len().min(target.len()).min(MAX_CHAIN_JOINTS);
        let (mut a, mut b) = (0xcbf2_9ce4_8422_2325u64, 0x243f_6a88_85a3_08d3u64);
        for v in [
            workspace_revision,
            authority_epoch,
            stop_generation,
            parent_id,
            u64::from(child_seq),
            dof as u64,
            duration_s.to_bits(),
        ] {
            (a, b) = Self::mix(a, b, v);
        }
        for i in 0..dof {
            let s_bits = if start[i] == 0.0 { 0u32 } else { start[i].to_bits() };
            let t_bits = if target[i] == 0.0 { 0u32 } else { target[i].to_bits() };
            (a, b) = Self::mix(a, b, (u64::from(s_bits) << 32) | u64::from(t_bits));
        }
        Self { digest: [a, b] }
    }

    #[allow(clippy::too_many_arguments)]
    #[inline]
    pub fn matches(
        self,
        workspace_revision: u64,
        authority_epoch: u64,
        stop_generation: u64,
        parent_id: u64,
        child_seq: u32,
        start: &[f32],
        target: &[f32],
        duration_s: f64,
    ) -> bool {
        self == Self::new(
            workspace_revision,
            authority_epoch,
            stop_generation,
            parent_id,
            child_seq,
            start,
            target,
            duration_s,
        )
    }
}

/// Full install-time identity binding tuple checked on RT before accepting a [`ReturnCertificate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CertIdentity {
    pub curve: CertCurveKind,
    pub workspace_revision: u64,
    pub authority_epoch: u64,
    pub stop_generation: u64,
    pub parent_id: u64,
    pub child_seq: u32,
    pub dof: usize,
}

/// The action installer requires live state within these bounds of the staged quintic.
pub const QUINTIC_START_TOL_RAD: f32 = crate::motion::PLAN_START_TOL_RAD as f32;
pub const QUINTIC_START_VEL_TOL_RAD_S: f32 = 1e-3;

fn curve_digest(values: impl IntoIterator<Item = u64>) -> [u64; 2] {
    let (a, b) = values.into_iter().fold(
        (0xcbf2_9ce4_8422_2325, 0x243f_6a88_85a3_08d3),
        |(a, b), v| ApproachCertBinding::mix(a, b, v),
    );
    [a, b]
}

fn quintic_digest(duration: f64, dof: usize, inputs: impl Iterator<Item = [f64; 6]>) -> [u64; 2] {
    curve_digest([duration.to_bits(), dof as u64].into_iter()
        .chain(inputs.flatten().map(|v| if v == 0.0 { 0 } else { v.to_bits() })))
}

fn cartesian_digest<const N: usize>(samples: &[[f32; N]], params: &[f64], dof: usize, duration: f64) -> [u64; 2] {
    curve_digest([duration.to_bits(), dof as u64, samples.len() as u64, params.len() as u64]
        .into_iter().chain(samples.iter().zip(params).flat_map(|(q, s)| {
            std::iter::once(s.to_bits()).chain(q[..dof].iter().map(|v| u64::from(v.to_bits())))
        })))
}

impl ReturnCertificate {
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn matches_staged_quintic(&self, start: &[f32], v0: &[f32], target: &[f32], duration: f64) -> bool {
        self.curve == CertCurveKind::Quintic && start.len() == v0.len() && start.len() == target.len()
            && self.binding == Some(quintic_digest(duration, start.len(),
                start.iter().zip(v0).zip(target).map(|((&q, &v), &f)| {
                    [f64::from(q), f64::from(v), 0.0, f64::from(f), 0.0, 0.0]
                })))
    }

    pub(crate) fn matches_cartesian<const N: usize>(
        &self, samples: &[[f32; N]], params: &[f64], dof: usize, duration: f64,
    ) -> bool {
        self.curve == CertCurveKind::Linear && dof <= N && samples.len() == params.len()
            && self.binding == Some(cartesian_digest(samples, params, dof, duration))
    }

    pub fn empty(curve: CertCurveKind, workspace_revision: u64, authority_epoch: u64, dof: u8) -> Self {
        Self {
            curve,
            binding: None,
            end_point_floor_allowance: None,
            workspace_revision,
            authority_epoch,
            stop_generation: 0,
            parent_id: 0,
            child_seq: 0,
            dof,
            num_slots: 0,
            start_outside: false,
            intruding_overflow: false,
            num_intruding: 0,
            intruding_slots: [(0, 0.0); MAX_CERT_INTRUDING_SLOTS],
        }
    }

    #[inline]
    pub const fn with_identity(mut self, stop_generation: u64, parent_id: u64, child_seq: u32) -> Self {
        self.stop_generation = stop_generation;
        self.parent_id = parent_id;
        self.child_seq = child_seq;
        self
    }

    /// Builds a compact `Copy` certificate from per-slot entry minimum depths and per-slot required
    /// live entry floor (`req_entry_m[s]` = minimum `m_live` keeping every off-thread cell proof
    /// sound). Returns `Err(overflow_slot)` when `> MAX_CERT_INTRUDING_SLOTS` (32) slots enter
    /// intruding or entry depths are non-finite/oversized so callers fail closed at prepare time.
    pub fn from_entry_depths(
        curve: CertCurveKind,
        workspace_revision: u64,
        authority_epoch: u64,
        dof: u8,
        entry_min_depths: &[f64],
        req_entry_m: &[f64],
        start_outside: bool,
    ) -> Result<Self, usize> {
        let mut cert = Self::empty(curve, workspace_revision, authority_epoch, dof);
        cert.start_outside = start_outside;
        if entry_min_depths.len() > usize::from(u16::MAX) {
            return Err(usize::from(u16::MAX));
        }
        cert.num_slots = entry_min_depths.len() as u16;
        let mut count = 0usize;
        for (i, &entry_d) in entry_min_depths.iter().enumerate() {
            if !entry_d.is_finite() {
                return Err(i);
            }
            if entry_d > k::WORKSPACE_EPS {
                if count >= MAX_CERT_INTRUDING_SLOTS {
                    return Err(i);
                }
                let req = req_entry_m.get(i).copied().unwrap_or(entry_d).max(0.0);
                let v = if req.is_finite() { req as f32 } else { f32::INFINITY };
                let rounded_up = if v.is_finite() && f64::from(v) < req { v.next_up() } else { v };
                cert.intruding_slots[count] = (i as u16, rounded_up);
                count += 1;
            }
        }
        cert.num_intruding = count as u8;
        Ok(cert)
    }
}

/// Shared per-tick RT work budget across all candidates (units: `slots × arm_dof` per cell).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtCertBudget {
    pub remaining_work: usize,
    pub cells_used: usize,
}

impl Default for RtCertBudget {
    fn default() -> Self {
        Self::default_rt()
    }
}

impl RtCertBudget {
    pub const fn new(max_work: usize) -> Self {
        Self { remaining_work: max_work, cells_used: 0 }
    }

    pub const fn default_rt() -> Self {
        Self::new(MAX_RT_CERT_WORK)
    }

    pub const fn for_cells(cells: usize, slots: usize, arm_dof: usize) -> Self {
        let dof = if arm_dof == 0 { 1 } else { arm_dof };
        Self::new(cells.saturating_mul(slots).saturating_mul(dof))
    }

    #[inline]
    pub fn can_charge(&self, slots: usize, arm_dof: usize) -> bool {
        let cost = slots.saturating_mul(arm_dof.max(1));
        cost > 0 && self.remaining_work >= cost
    }

    #[inline]
    pub fn charge_cell(&mut self, slots: usize, arm_dof: usize) -> bool {
        let cost = slots.saturating_mul(arm_dof.max(1));
        if cost == 0 || self.remaining_work < cost {
            return false;
        }
        self.remaining_work -= cost;
        self.cells_used += 1;
        true
    }
}

pub use super::sweep_budget::{RELEASE_SWEEP_FK_CAP, RtReleaseWsBudget, RtWorkspaceCaps};

/// Outward-rounded upper bound on `0.5 * ulp_f32(q)` for any `|q| <= abs_q`.
#[inline]
fn half_ulp_f32(abs_q: f64) -> f64 {
    if !abs_q.is_finite() {
        return f64::INFINITY;
    }
    let mut m = abs_q.abs() as f32;
    if f64::from(m) < abs_q.abs() {
        m = m.next_up();
    }
    if !m.is_finite() {
        return f64::INFINITY;
    }
    let ulp = (f64::from(m.next_up()) - f64::from(m)).abs().next_up();
    (0.5 * ulp).next_up()
}

/// Outward-rounded upper bound on the `f32` linear-interpolation rounding error
/// `|fl_f32(a + fl_f32(u) * fl_f32(b - a)) - (a + u * (b - a))|` for `u in [0, 1]` (J1):
/// counts BOTH the `f32` subtraction rounding `e_sub = 0.5*ulp_f32(|b - a|)` AND the
/// subsequent `f32` multiplication rounding `e_mul = 0.5*ulp_f32(|b - a| + e_sub)`, plus
/// the `u` cast (`0.5*ulp_f32(1) * (|b - a| + e_sub)`) and final addition (`0.5*ulp_f32(qmax)`).
#[inline]
pub(super) fn linear_exec_err_f32(dq_abs: f64, qmax: f64) -> f64 {
    let e_sub = half_ulp_f32(dq_abs);
    let dq_hi = (dq_abs + e_sub).next_up();
    let e_u = (half_ulp_f32(1.0) * dq_hi).next_up();
    let e_mul = half_ulp_f32(dq_hi);
    let e_add = half_ulp_f32(qmax);
    (((e_sub + e_u).next_up() + e_mul).next_up() + e_add).next_up()
}

/// Outcome of install-time live-bridge verification against a [`ReturnCertificate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BridgeVerifyErr {
    PlanStale,
    WorkspaceViolation(WorkspaceFailureRt),
}

// ---- Outward-rounded interval arithmetic (portable IEEE-754 next_down / next_up) ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Iv {
    pub(crate) lo: f64,
    pub(crate) hi: f64,
}

pub(crate) type Iv3 = [Iv; 3];
pub(crate) type IvMat3 = [[Iv; 3]; 3];

/// Interval world capsule `(a_iv, b_iv, va_iv, vb_iv, radius)`.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct IvCap {
    pub(crate) a: Iv3,
    pub(crate) b: Iv3,
    pub(crate) va: Iv3,
    pub(crate) vb: Iv3,
    pub(crate) r: f64,
}

impl Default for Iv {
    fn default() -> Self { Self { lo: 0.0, hi: 0.0 } }
}

impl Iv {
    #[inline]
    pub(crate) const fn zero() -> Self { Self { lo: 0.0, hi: 0.0 } }

    #[inline]
    pub(crate) fn point(x: f64) -> Self { Self { lo: x, hi: x } }

    #[inline]
    pub(crate) fn new(lo: f64, hi: f64) -> Self { Self { lo, hi } }

    #[inline]
    pub(crate) fn is_finite(self) -> bool { self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi }

    #[inline]
    pub(crate) fn hull(self, other: Self) -> Self {
        Self { lo: self.lo.min(other.lo), hi: self.hi.max(other.hi) }
    }

    #[inline]
    pub(crate) fn intersect(self, other: Self) -> Option<Self> {
        let lo = self.lo.max(other.lo);
        let hi = self.hi.min(other.hi);
        (lo <= hi && lo.is_finite() && hi.is_finite()).then_some(Self { lo, hi })
    }

    #[inline]
    pub(crate) fn add(self, o: Self) -> Self {
        Self { lo: (self.lo + o.lo).next_down(), hi: (self.hi + o.hi).next_up() }
    }

    #[inline]
    pub(crate) fn sub(self, o: Self) -> Self {
        Self { lo: (self.lo - o.hi).next_down(), hi: (self.hi - o.lo).next_up() }
    }

    #[inline]
    pub(crate) fn neg(self) -> Self { Self { lo: -self.hi, hi: -self.lo } }

    #[inline]
    pub(crate) fn scale(self, s: f64) -> Self {
        if s >= 0.0 {
            Self { lo: (self.lo * s).next_down(), hi: (self.hi * s).next_up() }
        } else {
            Self { lo: (self.hi * s).next_down(), hi: (self.lo * s).next_up() }
        }
    }

    #[inline]
    pub(crate) fn mul(self, o: Self) -> Self {
        let p1 = self.lo * o.lo;
        let p2 = self.lo * o.hi;
        let p3 = self.hi * o.lo;
        let p4 = self.hi * o.hi;
        let lo = p1.min(p2).min(p3.min(p4));
        let hi = p1.max(p2).max(p3.max(p4));
        Self { lo: lo.next_down(), hi: hi.next_up() }
    }

    #[inline]
    pub(crate) fn sq(self) -> Self {
        if self.lo <= 0.0 && self.hi >= 0.0 {
            let m = self.lo.abs().max(self.hi.abs());
            Self { lo: 0.0, hi: (m * m).next_up() }
        } else {
            let a = self.lo.abs().min(self.hi.abs());
            let b = self.lo.abs().max(self.hi.abs());
            Self { lo: (a * a).next_down().max(0.0), hi: (b * b).next_up() }
        }
    }

    #[inline]
    pub(crate) fn sqrt(self) -> Self {
        if self.hi < 0.0 || !self.is_finite() {
            return Self { lo: f64::NAN, hi: f64::NAN };
        }
        Self { lo: self.lo.max(0.0).sqrt().next_down().max(0.0), hi: self.hi.max(0.0).sqrt().next_up() }
    }

    #[inline]
    pub(crate) fn div_pos(self, den: Self) -> Self {
        if den.lo <= 0.0 || !self.is_finite() || !den.is_finite() {
            return Self { lo: f64::NAN, hi: f64::NAN };
        }
        let p1 = self.lo / den.lo;
        let p2 = self.lo / den.hi;
        let p3 = self.hi / den.lo;
        let p4 = self.hi / den.hi;
        Self { lo: p1.min(p2).min(p3.min(p4)).next_down(), hi: p1.max(p2).max(p3.max(p4)).next_up() }
    }

    #[inline]
    pub(crate) fn min(self, o: Self) -> Self {
        Self { lo: self.lo.min(o.lo), hi: self.hi.min(o.hi) }
    }

    #[inline]
    pub(crate) fn max(self, o: Self) -> Self {
        Self { lo: self.lo.max(o.lo), hi: self.hi.max(o.hi) }
    }

    #[inline]
    pub(crate) fn cos(self) -> Self {
        if !self.is_finite() { return Self { lo: f64::NAN, hi: f64::NAN }; }
        if self.hi - self.lo >= TAU { return Self { lo: -1.0, hi: 1.0 }; }
        let (c0, c1) = (self.lo.cos(), self.hi.cos());
        let (mut lo, mut hi) = (c0.min(c1), c0.max(c1));
        let k0 = (self.lo / PI).ceil() as i64;
        let k1 = (self.hi / PI).floor() as i64;
        for k in k0..=k1.min(k0 + 3) {
            if k.rem_euclid(2) == 0 { hi = 1.0; } else { lo = -1.0; }
        }
        Self {
            lo: lo.next_down().next_down().max(-1.0),
            hi: hi.next_up().next_up().min(1.0),
        }
    }

    #[inline]
    pub(crate) fn sin(self) -> Self {
        if !self.is_finite() { return Self { lo: f64::NAN, hi: f64::NAN }; }
        if self.hi - self.lo >= TAU { return Self { lo: -1.0, hi: 1.0 }; }
        let (s0, s1) = (self.lo.sin(), self.hi.sin());
        let (mut lo, mut hi) = (s0.min(s1), s0.max(s1));
        let k0 = ((self.lo - FRAC_PI_2) / PI).ceil() as i64;
        let k1 = ((self.hi - FRAC_PI_2) / PI).floor() as i64;
        for k in k0..=k1.min(k0 + 3) {
            if k.rem_euclid(2) == 0 { hi = 1.0; } else { lo = -1.0; }
        }
        Self {
            lo: lo.next_down().next_down().max(-1.0),
            hi: hi.next_up().next_up().min(1.0),
        }
    }
}

#[inline]
fn iv3_point(v: &[f64; 3]) -> Iv3 { [Iv::point(v[0]), Iv::point(v[1]), Iv::point(v[2])] }

#[inline]
fn iv3_is_finite(v: &Iv3) -> bool { v[0].is_finite() && v[1].is_finite() && v[2].is_finite() }

#[inline]
fn iv3_add(a: &Iv3, b: &Iv3) -> Iv3 { [a[0].add(b[0]), a[1].add(b[1]), a[2].add(b[2])] }

#[inline]
fn iv3_sub(a: &Iv3, b: &Iv3) -> Iv3 { [a[0].sub(b[0]), a[1].sub(b[1]), a[2].sub(b[2])] }

#[inline]
fn iv3_cross(a: &Iv3, b: &Iv3) -> Iv3 {
    [
        a[1].mul(b[2]).sub(a[2].mul(b[1])),
        a[2].mul(b[0]).sub(a[0].mul(b[2])),
        a[0].mul(b[1]).sub(a[1].mul(b[0])),
    ]
}

#[inline]
fn iv3_dot(a: &Iv3, b: &Iv3) -> Iv {
    a[0].mul(b[0]).add(a[1].mul(b[1])).add(a[2].mul(b[2]))
}

#[inline]
fn iv3_hull(a: &Iv3, b: &Iv3) -> Iv3 { [a[0].hull(b[0]), a[1].hull(b[1]), a[2].hull(b[2])] }

#[inline]
fn iv_mat_vec_const(m: &IvMat3, v: &[f64; 3]) -> Iv3 {
    std::array::from_fn(|i| {
        m[i][0].scale(v[0]).add(m[i][1].scale(v[1])).add(m[i][2].scale(v[2]))
    })
}

#[inline]
fn iv_mat_mul_const(a: &IvMat3, b: &k::Mat3) -> IvMat3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            a[i][0].scale(b[0][j]).add(a[i][1].scale(b[1][j])).add(a[i][2].scale(b[2][j]))
        })
    })
}

#[inline]
fn iv_mat_mul(a: &IvMat3, b: &IvMat3) -> IvMat3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            a[i][0].mul(b[0][j]).add(a[i][1].mul(b[1][j])).add(a[i][2].mul(b[2][j]))
        })
    })
}

fn iv_axis_rot(axis: &[f64; 3], th: Iv) -> IvMat3 {
    let (c, s) = (th.cos(), th.sin());
    let cc = Iv::point(1.0).sub(c);
    let [x, y, z] = *axis;
    [
        [c.add(cc.scale(x * x)), cc.scale(x * y).sub(s.scale(z)), cc.scale(x * z).add(s.scale(y))],
        [cc.scale(y * x).add(s.scale(z)), c.add(cc.scale(y * y)), cc.scale(y * z).sub(s.scale(x))],
        [cc.scale(z * x).sub(s.scale(y)), cc.scale(z * y).add(s.scale(x)), c.add(cc.scale(z * z))],
    ]
}

fn iv_identity() -> IvMat3 {
    let z = Iv::zero();
    let o = Iv::point(1.0);
    [[o, z, z], [z, o, z], [z, z, o]]
}

// ---- Joint curve position & derivative enclosures ----

enum CurveRef<'a> {
    Linear { a: &'a [f32], b: &'a [f32], dof: usize },
    Quintic { traj: &'a MultiJointQuinticTrajectory, t0: f64, t1: f64, dof: usize },
}

impl<'a> CurveRef<'a> {
    fn sample_into(&self, u: f64, out: &mut [f32]) {
        match *self {
            Self::Linear { a, b, dof } => {
                let n = dof.min(out.len());
                let u32 = u as f32;
                for j in 0..n {
                    out[j] = a[j] + u32 * (b[j] - a[j]);
                }
            }
            Self::Quintic { traj, t0, t1, dof, .. } => {
                let n = dof.min(out.len());
                let t = t0 + u * (t1 - t0);
                traj.sample_positions_into(t, &mut out[..n]);
            }
        }
    }

    fn sample_f64_into(&self, u: f64, out: &mut [f64]) {
        match *self {
            Self::Linear { a, b, dof } => {
                let n = dof.min(out.len());
                for j in 0..n {
                    let qa = f64::from(a[j]);
                    out[j] = qa + u * (f64::from(b[j]) - qa);
                }
            }
            Self::Quintic { traj, t0, t1, dof, .. } => {
                let n = dof.min(out.len());
                let t = t0 + u * (t1 - t0);
                for (j, slot) in out.iter_mut().enumerate().take(n) {
                    if let Some(p) = traj.polynomials.get(j) {
                        *slot = ((((p.a5 * t + p.a4) * t + p.a3) * t + p.a2) * t + p.a1) * t + p.a0;
                    }
                }
            }
        }
    }

    /// Outward-rounded joint position `q_iv` and derivative `qd_iv = dq/du` on `u in [u_a, u_b]`.
    fn enclose(
        &self,
        u_a: f64,
        u_b: f64,
        arm_dof: usize,
        q_iv: &mut [Iv; MAX_CHAIN_JOINTS],
        qd_iv: &mut [Iv; MAX_CHAIN_JOINTS],
    ) -> bool {
        match *self {
            Self::Linear { a, b, dof } => {
                if dof < arm_dof { return false; }
                for j in 0..arm_dof {
                    let (qa, qb) = (f64::from(a[j]), f64::from(b[j]));
                    if !qa.is_finite() || !qb.is_finite() { return false; }
                    let dq = qb - qa;
                    let p0 = qa + u_a * dq;
                    let p1 = qa + u_b * dq;
                    // Cover f32 runtime interpolation rounding (`a[j] + (u as f32) * (b[j] - a[j])`)
                    // across the entire cell [u_a, u_b], not only endpoints.
                    let p0_f32 = f64::from(a[j] + (u_a as f32) * (b[j] - a[j]));
                    let p1_f32 = f64::from(a[j] + (u_b as f32) * (b[j] - a[j]));
                    let qmax = p0.abs().max(p1.abs()).max(p0_f32.abs()).max(p1_f32.abs());
                    let dq_abs = dq.abs();
                    let e_lin = linear_exec_err_f32(dq_abs, qmax);
                    let lo = (p0.min(p1).min(p0_f32.min(p1_f32)) - e_lin).next_down();
                    let hi = (p0.max(p1).max(p0_f32.max(p1_f32)) + e_lin).next_up();
                    q_iv[j] = Iv::new(lo, hi);
                    qd_iv[j] = Iv::new(dq.next_down(), dq.next_up());
                }
                true
            }
            Self::Quintic { traj, t0, t1, dof, .. } => {
                if dof < arm_dof || !t0.is_finite() || !t1.is_finite() || t1 < t0 { return false; }
                let seg_dt = t1 - t0;
                let ta = t0 + u_a * seg_dt;
                let tb = t0 + u_b * seg_dt;
                let dt_iv = Iv::new(seg_dt.next_down().max(0.0), seg_dt.next_up());
                for j in 0..arm_dof {
                    let Some(poly) = traj.polynomials.get(j) else { return false; };
                    let Some((pj, dpj)) = enclose_quintic_poly(poly, ta, tb) else { return false; };
                    q_iv[j] = pj;
                    qd_iv[j] = dpj.mul(dt_iv);
                }
                true
            }
        }
    }
}

/// Outward-rounded centered Taylor enclosure of `p(t)` and `p'(t)` on `[ta, tb]`, with exact
/// outward-rounded monotone endpoint tightening cascade (`p''' -> p'' -> p' -> p`) so zero-velocity
/// quintic start/end segments (`t = 0`, `t = T`) do not spuriously straddle zero in `p'(t)`.
fn enclose_quintic_poly(poly: &QuinticPolynomial, ta: f64, tb: f64) -> Option<(Iv, Iv)> {
    let coeffs = [poly.a0, poly.a1, poly.a2, poly.a3, poly.a4, poly.a5];
    if !ta.is_finite() || !tb.is_finite() || !coeffs.iter().all(|c| c.is_finite()) {
        return None;
    }
    let tm = 0.5 * (ta + tb);
    let h = (tb - tm).abs().max((tm - ta).abs()).next_up();
    let tau = Iv::new(-h, h);
    let tm_iv = Iv::point(tm);
    let c: [Iv; 6] = std::array::from_fn(|k| Iv::point(coeffs[k]));
    let mut b = c;
    for k in 0..5 {
        for i in (k..5).rev() {
            b[i] = b[i].add(b[i + 1].mul(tm_iv));
        }
    }
    let d3p_iv = b[3].scale(6.0).add(tau.mul(b[4].scale(24.0).add(tau.mul(b[5].scale(60.0)))));
    let mut d2p_iv = b[2].scale(2.0).add(tau.mul(b[3].scale(6.0).add(tau.mul(b[4].scale(12.0).add(tau.mul(b[5].scale(20.0)))))));
    if d3p_iv.lo >= 0.0 || d3p_iv.hi <= 0.0 {
        let d2a = eval_poly_d2_iv(&c, Iv::point(ta));
        let d2b = eval_poly_d2_iv(&c, Iv::point(tb));
        let mono2 = Iv::new(d2a.lo.min(d2b.lo), d2a.hi.max(d2b.hi));
        d2p_iv = d2p_iv.intersect(mono2).unwrap_or(d2p_iv);
    }
    let mut dp_iv = b[1]
        .add(tau.mul(b[2].scale(2.0).add(tau.mul(b[3].scale(3.0).add(tau.mul(b[4].scale(4.0).add(tau.mul(b[5].scale(5.0)))))))));
    if d2p_iv.lo >= 0.0 || d2p_iv.hi <= 0.0 {
        let d1a = eval_poly_d1_iv(&c, Iv::point(ta));
        let d1b = eval_poly_d1_iv(&c, Iv::point(tb));
        let mono1 = Iv::new(d1a.lo.min(d1b.lo), d1a.hi.max(d1b.hi));
        dp_iv = dp_iv.intersect(mono1).unwrap_or(dp_iv);
    }
    let p_taylor = b[0]
        .add(tau.mul(b[1].add(tau.mul(b[2].add(tau.mul(b[3].add(tau.mul(b[4].add(tau.mul(b[5]))))))))));
    let p_exact = if dp_iv.lo >= 0.0 || dp_iv.hi <= 0.0 {
        let p0a = eval_poly_iv(&c, Iv::point(ta));
        let p0b = eval_poly_iv(&c, Iv::point(tb));
        let mono = Iv::new(p0a.lo.min(p0b.lo), p0a.hi.max(p0b.hi));
        p_taylor.intersect(mono).unwrap_or(p_taylor)
    } else {
        p_taylor
    };
    // Cover runtime `f64 -> f32` cast rounding in `sample_positions_into`.
    let lo32 = (p_exact.lo as f32).next_down();
    let hi32 = (p_exact.hi as f32).next_up();
    let p_iv = Iv::new(
        p_exact.lo.min(f64::from(lo32)).next_down(),
        p_exact.hi.max(f64::from(hi32)).next_up(),
    );
    (p_iv.is_finite() && dp_iv.is_finite()).then_some((p_iv, dp_iv))
}

#[inline]
fn eval_poly_iv(c: &[Iv; 6], t: Iv) -> Iv {
    c[5].mul(t).add(c[4]).mul(t).add(c[3]).mul(t).add(c[2]).mul(t).add(c[1]).mul(t).add(c[0])
}

#[inline]
fn eval_poly_d1_iv(c: &[Iv; 6], t: Iv) -> Iv {
    c[5].scale(5.0).mul(t).add(c[4].scale(4.0)).mul(t).add(c[3].scale(3.0)).mul(t).add(c[2].scale(2.0)).mul(t).add(c[1])
}

#[inline]
fn eval_poly_d2_iv(c: &[Iv; 6], t: Iv) -> Iv {
    c[5].scale(20.0).mul(t).add(c[4].scale(12.0)).mul(t).add(c[3].scale(6.0)).mul(t).add(c[2].scale(2.0))
}

// ---- Outward-rounded Interval FK + Geometric Velocity ----

struct IvFrames {
    n: usize,
    end_r: IvMat3,
    end_p: Iv3,
    axes: [Iv3; MAX_CHAIN_JOINTS],
    origins: [Iv3; MAX_CHAIN_JOINTS],
    seg_r: [IvMat3; MAX_CHAIN_JOINTS],
}

impl IvFrames {
    fn base_z_axis_joint0(&self) -> bool {
        self.n > 0
            && self.axes[0][0].lo == 0.0
            && self.axes[0][0].hi == 0.0
            && self.axes[0][1].lo == 0.0
            && self.axes[0][1].hi == 0.0
            && self.origins[0][0].lo == 0.0
            && self.origins[0][0].hi == 0.0
            && self.origins[0][1].lo == 0.0
            && self.origins[0][1].hi == 0.0
    }

    fn point_vel_from(
        &self,
        p: &Iv3,
        qd: &[Iv; MAX_CHAIN_JOINTS],
        start_j: usize,
        num_joints: usize,
    ) -> Iv3 {
        let mut v = [Iv::zero(); 3];
        for j in start_j..num_joints.min(self.n) {
            let r = iv3_sub(p, &self.origins[j]);
            let w_cross_r = iv3_cross(&self.axes[j], &r);
            for a in 0..3 {
                v[a] = v[a].add(w_cross_r[a].mul(qd[j]));
            }
        }
        v
    }

    fn point_vel(&self, p: &Iv3, qd: &[Iv; MAX_CHAIN_JOINTS], num_joints: usize) -> Iv3 {
        self.point_vel_from(p, qd, 0, num_joints)
    }

    fn transform_frame_point(&self, fr: FrameRef, local: &[f64; 3], qd: &[Iv; MAX_CHAIN_JOINTS]) -> (Iv3, Iv3) {
        match fr {
            FrameRef::BaseRel(rel_r, rel_p) => {
                let p = k::add(&rel_p, &k::mat_vec(&rel_r, local));
                (iv3_point(&p), [Iv::zero(); 3])
            }
            FrameRef::SegRel(s, rel_r, rel_p) => {
                let s = s.min(self.n.saturating_sub(1));
                let l = k::add(&rel_p, &k::mat_vec(&rel_r, local));
                let p = iv3_add(&self.origins[s], &iv_mat_vec_const(&self.seg_r[s], &l));
                let v = self.point_vel(&p, qd, s + 1);
                (p, v)
            }
            FrameRef::End => {
                let p = iv3_add(&self.end_p, &iv_mat_vec_const(&self.end_r, local));
                let v = self.point_vel(&p, qd, self.n);
                (p, v)
            }
        }
    }
}

fn interval_fk(model: &ArmModel, q_iv: &[Iv; MAX_CHAIN_JOINTS]) -> Option<IvFrames> {
    let n = model.arm_dof();
    if n == 0 || n > MAX_CHAIN_JOINTS { return None; }
    let mut r = iv_identity();
    let mut p = [Iv::zero(); 3];
    let mut axes = [[Iv::zero(); 3]; MAX_CHAIN_JOINTS];
    let mut origins = [[Iv::zero(); 3]; MAX_CHAIN_JOINTS];
    let mut seg_r = [iv_identity(); MAX_CHAIN_JOINTS];

    match model {
        ArmModel::RebotDevArm(off, prep) => {
            let links = k::links_of(prep.as_deref());
            for (j, l) in links.iter().enumerate() {
                p = iv3_add(&p, &iv_mat_vec_const(&r, &l.p));
                r = iv_mat_mul_const(&r, &l.r);
                let qm = q_iv[j].add(Iv::point(off[j]));
                let (th, gain) = if l.moves_angle {
                    (qm.scale(l.gain).add(Iv::point(l.offset)).scale(l.s), l.s * l.gain)
                } else {
                    (qm.scale(l.s), l.s)
                };
                axes[j] = [r[0][2].scale(gain), r[1][2].scale(gain), r[2][2].scale(gain)];
                origins[j] = p;
                let (c, sn) = (th.cos(), th.sin());
                if !c.is_finite() || !sn.is_finite() { return None; }
                r = [
                    [r[0][0].mul(c).add(r[0][1].mul(sn)), r[0][1].mul(c).sub(r[0][0].mul(sn)), r[0][2]],
                    [r[1][0].mul(c).add(r[1][1].mul(sn)), r[1][1].mul(c).sub(r[1][0].mul(sn)), r[1][2]],
                    [r[2][0].mul(c).add(r[2][1].mul(sn)), r[2][1].mul(c).sub(r[2][0].mul(sn)), r[2][2]],
                ];
                seg_r[j] = r;
            }
            p = iv3_add(&p, &iv_mat_vec_const(&r, &k::END_TRANS));
            r = iv_mat_mul_const(&r, k::end_rot());
        }
        ArmModel::Chain(c) => {
            interval_fk_chain(c, q_iv, &mut r, &mut p, &mut axes, &mut origins, &mut seg_r)?;
        }
    }
    if !iv3_is_finite(&p) { return None; }
    Some(IvFrames { n, end_r: r, end_p: p, axes, origins, seg_r })
}

fn interval_fk_chain(
    c: &KinematicChain,
    q_iv: &[Iv; MAX_CHAIN_JOINTS],
    r: &mut IvMat3,
    p: &mut Iv3,
    axes: &mut [Iv3; MAX_CHAIN_JOINTS],
    origins: &mut [Iv3; MAX_CHAIN_JOINTS],
    seg_r: &mut [IvMat3; MAX_CHAIN_JOINTS],
) -> Option<()> {
    for j in 0..c.dof() {
        *p = iv3_add(p, &iv_mat_vec_const(r, &c.pre_p[j]));
        *r = iv_mat_mul_const(r, &c.pre_r[j]);
        let a = iv_mat_vec_const(r, &c.axis[j]);
        let s = c.sign[j];
        axes[j] = [a[0].scale(s), a[1].scale(s), a[2].scale(s)];
        origins[j] = *p;
        let th = q_iv[j].scale(s).add(Iv::point(c.offset[j]));
        let rot = iv_axis_rot(&c.axis[j], th);
        *r = iv_mat_mul(r, &rot);
        seg_r[j] = *r;
    }
    *p = iv3_add(p, &iv_mat_vec_const(r, &c.tip.1));
    *r = iv_mat_mul_const(r, &c.tip.0);
    *r = iv_mat_mul_const(r, &c.tip_rot);
    Some(())
}

// ---- Slot clearance & smooth directional derivative bounds (1A) ----

#[derive(Debug, Clone, Copy)]
struct SlotIv {
    clr: Iv,
    dclr: Option<Iv>,
}

/// Point vs keepout box Chebyshev clearance `max_{f=0..6} g_f(p)` (exact match with `eval_into_slice_rt`).
/// Returns smooth derivative ONLY when a single face strictly dominates across the entire cell.
fn point_keepout_iv(p: &Iv3, v: &Iv3, lo: &[f64; 3], hi: &[f64; 3]) -> SlotIv {
    let g = [
        Iv::point(lo[0]).sub(p[0]),
        p[0].sub(Iv::point(hi[0])),
        Iv::point(lo[1]).sub(p[1]),
        p[1].sub(Iv::point(hi[1])),
        Iv::point(lo[2]).sub(p[2]),
        p[2].sub(Iv::point(hi[2])),
    ];
    let dg = [v[0].neg(), v[0], v[1].neg(), v[1], v[2].neg(), v[2]];
    let mut clr = g[0];
    let mut best_i = 0usize;
    for i in 1..6 {
        clr = clr.max(g[i]);
        if g[i].lo > g[best_i].lo {
            best_i = i;
        }
    }
    let unique = (0..6).all(|i| i == best_i || g[best_i].lo > g[i].hi);
    SlotIv { clr, dclr: unique.then_some(dg[best_i]) }
}

/// Capsule `[a, b]` of radius `r` vs half-space `min(x_a, x_b) - r - bound` (floor / box min).
fn cap_min_face_iv(a: Iv, b: Iv, va: Iv, vb: Iv, r: f64, bound: f64) -> SlotIv {
    let clr = a.min(b).sub(Iv::point(r)).sub(Iv::point(bound));
    let dclr = if a.hi < b.lo {
        Some(va)
    } else if b.hi < a.lo {
        Some(vb)
    } else {
        // Both endpoints move strictly away from the plane -> min(a, b) is strictly increasing.
        Some(va.hull(vb))
    };
    SlotIv { clr, dclr }
}

/// Capsule `[a, b]` of radius `r` vs upper half-space `bound - (max(x_a, x_b) + r)`.
fn cap_max_face_iv(a: Iv, b: Iv, va: Iv, vb: Iv, r: f64, bound: f64) -> SlotIv {
    let clr = Iv::point(bound).sub(a.max(b).add(Iv::point(r)));
    let dclr = if a.lo > b.hi {
        Some(va.neg())
    } else if b.lo > a.hi {
        Some(vb.neg())
    } else {
        Some(va.neg().hull(vb.neg()))
    };
    SlotIv { clr, dclr }
}

/// Sound upper bound on Euclidean norm `||v||_2` for an interval 3-vector `v`.
#[inline]
fn iv3_norm_hi(v: &Iv3) -> f64 {
    let mx = v[0].lo.abs().max(v[0].hi.abs());
    let my = v[1].lo.abs().max(v[1].hi.abs());
    let mz = v[2].lo.abs().max(v[2].hi.abs());
    let sq = ((mx * mx).next_up() + (my * my).next_up()).next_up();
    let sq = (sq + (mz * mz).next_up()).next_up();
    sq.sqrt().next_up()
}

/// Capsule `[a, b]` vs keepout AABB `[lo, hi]`: combines midpoint Lipschitz bound, 2-half
/// triangle-inequality tightening (`c_a, c_mid, c_b` with exact arc-length upper bound `arc_half`),
/// and AABB-hull separation; provides smooth derivative ONLY when the entire segment lies strictly
/// in one single-face corridor (unique endpoint & face, no feature switch/corner).
#[allow(clippy::too_many_arguments)]
fn cap_keepout_iv(
    cap: &IvCap,
    mid_a: &[f64; 3],
    mid_b: &[f64; 3],
    travel_rad: f64,
    arc_half: f64,
    qmid_err: f64,
    exec_pad: f64,
    c_a: f64,
    c_b: f64,
    lo: &[f64; 3],
    hi: &[f64; 3],
) -> SlotIv {
    let c_mid = k::capsule_aabb_clearance(mid_a, mid_b, cap.r, lo, hi);
    let slack = ((travel_rad + 1e-12).next_up() + (1e-12 * travel_rad).next_up()).next_up();
    let mut clr = Iv::new((c_mid - slack).next_down(), (c_mid + slack).next_up());
    if c_a.is_finite()
        && c_b.is_finite()
        && c_mid.is_finite()
        && arc_half.is_finite()
        && qmid_err.is_finite()
        && exec_pad.is_finite()
    {
        let pad = exec_pad.max(0.0);
        let cm_pad = qmid_err.max(pad);
        let ca_iv = Iv::new((c_a - pad).next_down(), (c_a + pad).next_up());
        let cb_iv = Iv::new((c_b - pad).next_down(), (c_b + pad).next_up());
        let cm_iv = Iv::new((c_mid - cm_pad).next_down(), (c_mid + cm_pad).next_up());
        let arc_iv = Iv::point(arc_half);
        let lo_l = ca_iv.add(cm_iv).sub(arc_iv).scale(0.5);
        let lo_r = cm_iv.add(cb_iv).sub(arc_iv).scale(0.5);
        let hi_l = ca_iv.add(cm_iv).add(arc_iv).scale(0.5);
        let hi_r = cm_iv.add(cb_iv).add(arc_iv).scale(0.5);
        let bound_2h = Iv::new(
            (lo_l.lo.min(lo_r.lo) - pad).next_down(),
            (hi_l.hi.max(hi_r.hi) + pad).next_up(),
        );
        if let Some(t) = clr.intersect(bound_2h) { clr = t; }
    }

    // Sound AABB-hull lower bound on distance from any point on seg to [lo, hi].
    let seg_box = iv3_hull(&cap.a, &cap.b);
    let mut out_sq = Iv::zero();
    let mut strictly_outside = false;
    for ax in 0..3 {
        let ex_lo = Iv::point(lo[ax]).sub(seg_box[ax]);
        let ex_hi = seg_box[ax].sub(Iv::point(hi[ax]));
        let ex = ex_lo.max(ex_hi).max(Iv::zero());
        if ex.lo > 0.0 { strictly_outside = true; }
        out_sq = out_sq.add(ex.sq());
    }
    if strictly_outside {
        let d_hull = out_sq.sqrt().sub(Iv::point(cap.r));
        if d_hull.lo > clr.lo { clr.lo = d_hull.lo; }
    }
    // Check single-face corridor smooth derivative (entire segment strictly inside 2 other axes,
    // strictly separated endpoint along active face).
    let mut dclr = None;
    for ax in 0..3 {
        let other_inside = (0..3)
            .filter(|&k| k != ax)
            .all(|k| seg_box[k].lo > lo[k] && seg_box[k].hi < hi[k]);
        if !other_inside { continue; }
        let side_hi = seg_box[ax].lo > 0.5 * (lo[ax] + hi[ax]);
        let side_lo = seg_box[ax].hi < 0.5 * (lo[ax] + hi[ax]);
        if side_hi {
            // Clearance = min(a[ax], b[ax]) - hi[ax] - r when nearest face is +ax.
            let min_pen_other = (0..3)
                .filter(|&k| k != ax)
                .map(|k| (seg_box[k].lo - lo[k]).min(hi[k] - seg_box[k].hi))
                .fold(f64::INFINITY, f64::min);
            let max_pen_ax = (hi[ax] - seg_box[ax].lo).max(0.0);
            if max_pen_ax < min_pen_other {
                let s = cap_min_face_iv(cap.a[ax], cap.b[ax], cap.va[ax], cap.vb[ax], cap.r, hi[ax]);
                clr = clr.intersect(s.clr).unwrap_or(clr);
                dclr = s.dclr;
                break;
            }
        } else if side_lo {
            let min_pen_other = (0..3)
                .filter(|&k| k != ax)
                .map(|k| (seg_box[k].lo - lo[k]).min(hi[k] - seg_box[k].hi))
                .fold(f64::INFINITY, f64::min);
            let max_pen_ax = (seg_box[ax].hi - lo[ax]).max(0.0);
            if max_pen_ax < min_pen_other {
                let s = cap_max_face_iv(cap.a[ax], cap.b[ax], cap.va[ax], cap.vb[ax], cap.r, lo[ax]);
                clr = clr.intersect(s.clr).unwrap_or(clr);
                dclr = s.dclr;
                break;
            }
        }
    }
    SlotIv { clr, dclr }
}

/// Reach clearance `max_reach - sqrt((r - s0)^2 + (z - s1)^2)` with exact smooth derivative
/// when `r.lo > 1e-6` and `d.lo > 1e-6`.
fn reach_iv(p: &Iv3, v: &Iv3, shoulder: &[f64; 2], max_reach: f64) -> SlotIv {
    let r = p[0].sq().add(p[1].sq()).sqrt();
    let dr = r.sub(Iv::point(shoulder[0]));
    let dz = p[2].sub(Iv::point(shoulder[1]));
    let d = dr.sq().add(dz.sq()).sqrt();
    let clr = Iv::point(max_reach).sub(d);
    let dclr = if r.lo > 1e-6 && d.lo > 1e-6 {
        let pxy_vxy = p[0].mul(v[0]).add(p[1].mul(v[1]));
        let num = dr.div_pos(r).mul(pxy_vxy).add(dz.mul(v[2])).neg();
        Some(num.div_pos(d))
    } else {
        None
    };
    SlotIv { clr, dclr }
}

/// Self-collision clearance `seg_seg_dist(A, B) - (r_a + r_b + min_clr)`: midpoint Lipschitz +
/// AABB-AABB separation; smooth derivative ONLY for separated unique endpoint-endpoint feature
/// (conservative fail-closed on interior/parallel feature switches).
fn self_collision_iv(
    ca: &IvCap,
    cb: &IvCap,
    mid_a0: &[f64; 3],
    mid_a1: &[f64; 3],
    mid_b0: &[f64; 3],
    mid_b1: &[f64; 3],
    rel_travel_rad: f64,
    min_clr: f64,
) -> SlotIv {
    let pad_lo = ((ca.r + cb.r).next_down() + min_clr).next_down();
    let pad_hi = ((ca.r + cb.r).next_up() + min_clr).next_up();
    let d_mid = seg_seg_dist(mid_a0, mid_a1, mid_b0, mid_b1);
    let slack = ((rel_travel_rad + 1e-12).next_up() + (1e-12 * rel_travel_rad).next_up()).next_up();
    let mut clr = Iv::new(
        ((d_mid - pad_hi).next_down() - slack).next_down(),
        ((d_mid - pad_lo).next_up() + slack).next_up(),
    );

    let ba = iv3_hull(&ca.a, &ca.b);
    let bb = iv3_hull(&cb.a, &cb.b);
    let mut d_sq = Iv::zero();
    for ax in 0..3 {
        let gap_lo = ba[ax].lo.max(bb[ax].lo);
        let gap_hi = ba[ax].hi.min(bb[ax].hi);
        if gap_lo > gap_hi {
            let gap = (gap_lo - gap_hi).next_down().max(0.0);
            let g = Iv::point(gap);
            d_sq = d_sq.add(g.sq());
        }
    }
    if d_sq.lo > 0.0 {
        let d_box = d_sq.sqrt().sub(Iv::point(pad_hi));
        if d_box.lo > clr.lo { clr.lo = d_box.lo; }
    }
    // Check unique endpoint-endpoint smooth branch: if one endpoint pair (p_a, p_b) satisfies
    // (p_a - p_b) · dir_a >= 0 and (p_b - p_a) · dir_b >= 0 strictly over the whole cell, then
    // (p_a, p_b) is the unique global closest pair on A×B and d(dist)/du is exact!
    let da = iv3_sub(&ca.b, &ca.a);
    let db = iv3_sub(&cb.b, &cb.a);
    let ends_a = [(&ca.a, &ca.va, 1.0), (&ca.b, &ca.vb, -1.0)];
    let ends_b = [(&cb.a, &cb.va, 1.0), (&cb.b, &cb.vb, -1.0)];
    let mut dclr = None;
    'outer: for (pa, va, sa) in ends_a {
        for (pb, vb, sb) in ends_b {
            let diff = iv3_sub(pa, pb);
            let dist = iv3_dot(&diff, &diff).sqrt();
            if dist.lo <= 1e-6 { continue; }
            let dot_a = iv3_dot(&diff, &da).scale(sa);
            let dot_b = iv3_dot(&diff, &db).scale(-sb);
            if dot_a.lo > 0.0 && dot_b.lo > 0.0 {
                let dv = iv3_sub(va, vb);
                dclr = Some(iv3_dot(&diff, &dv).div_pos(dist));
                break 'outer;
            }
        }
    }
    SlotIv { clr, dclr }
}

// ---- Cell proof verdict per slot ----

#[derive(Debug, Clone, Copy)]
enum CellSlotVerdict {
    /// Cell proved safe; `req_m_in` is the minimum initial intruding depth `m_live` needed for
    /// this cell's proof to remain valid (0.0 for clear slots).
    Proved { m_out: f64, req_m_in: f64 },
    Unresolved { d_lo: f64, d_hi: f64, allow: f64 },
    Violated { clr: f64, depth: f64, allow: f64 },
}

fn check_slot_on_cell(
    m_in: f64,
    c_a: f64,
    c_b: f64,
    du: f64,
    siv: SlotIv,
    slot_tol: f64,
    exec_pad: f64,
) -> CellSlotVerdict {
    let eps = k::WORKSPACE_EPS;
    // Disabled outer-box / floor slot in `keepout_only` mode (`±inf` policy bound -> `+inf` clearance).
    if m_in <= eps && c_a == f64::INFINITY && c_b == f64::INFINITY && siv.clr.lo == f64::INFINITY {
        return CellSlotVerdict::Proved { m_out: 0.0, req_m_in: 0.0 };
    }
    if !m_in.is_finite()
        || !c_a.is_finite()
        || !c_b.is_finite()
        || !siv.clr.is_finite()
        || !du.is_finite()
        || !exec_pad.is_finite()
    {
        return CellSlotVerdict::Unresolved { d_lo: f64::NAN, d_hi: f64::NAN, allow: eps };
    }
    let pad2 = (2.0 * exec_pad.max(0.0)).next_up();
    let d_a = (-c_a).max(0.0);
    let d_b = (-c_b).max(0.0);
    let allow_in = if m_in <= eps { eps } else { m_in + slot_tol };
    // J2: `Violated` verdicts below (and in Case 3b) are intentionally checked unpadded against
    // the exact `f32` commanded endpoint `c_b`: since J3 removed the non-latching Park workspace
    // hold, `Violated` and `ReturnUnverified` both take the same conservative refusal / fault path
    // and never relax safety into a hold.
    if d_b > allow_in {
        return CellSlotVerdict::Violated { clr: c_b, depth: d_b, allow: allow_in };
    }
    if m_in > eps && d_a <= eps && d_b > eps {
        return CellSlotVerdict::Violated { clr: c_b, depth: d_b, allow: eps };
    }
    // Sound Mean-Value Theorem tightening for commanded `q_f32(u) = q(u) + e(u)` (`|clr(q_f32) - clr(q)| <= exec_pad`):
    // `clr(q_f32(u)) in (c_a ± 2*exec_pad) + [0, du]*dclr` and `(c_b ± 2*exec_pad) - [0, du]*dclr`.
    let mut clr = siv.clr;
    if let Some(dv) = siv.dclr {
        if dv.is_finite() {
            let du_iv = Iv::new(0.0, du.abs().next_up());
            let ca_iv = Iv::new((c_a - pad2).next_down(), (c_a + pad2).next_up());
            let cb_iv = Iv::new((c_b - pad2).next_down(), (c_b + pad2).next_up());
            let mvt_a = ca_iv.add(du_iv.mul(dv));
            let mvt_b = cb_iv.sub(du_iv.mul(dv));
            if let Some(t) = clr.intersect(mvt_a) { clr = t; }
            if let Some(t) = clr.intersect(mvt_b) { clr = t; }
        }
    }
    let d_lo = (-clr.hi).max(0.0);
    let d_hi = (-clr.lo).max(0.0);
    let m_cell_lo = m_in.min(d_lo);

    // Case 1: Enters clear -> must prove stays clear (`d_hi <= eps`).
    if m_in <= eps {
        return if d_hi <= eps {
            CellSlotVerdict::Proved { m_out: 0.0, req_m_in: 0.0 }
        } else if d_lo > eps {
            CellSlotVerdict::Violated { clr: -d_lo, depth: d_lo, allow: eps }
        } else {
            CellSlotVerdict::Unresolved { d_lo, d_hi, allow: eps }
        };
    }

    // Case 2: Enters intruding and cell may cross into clearance (`d_lo <= eps`):
    // require sign-definite positive clearance derivative exceeding execution-rounding pad2 (G1)
    // to prove zero re-entry.
    if d_lo <= eps {
        if let Some(dv) = siv.dclr {
            if dv.is_finite()
                && dv.lo > 0.0
                && (dv.lo * du).next_down() > pad2
                && pad2 <= slot_tol
                && (d_a + pad2).next_up() <= allow_in
            {
                let m_out = m_in.min((d_b - pad2).next_down().max(0.0));
                let req = ((d_a + pad2).next_up() - slot_tol).next_up().max(0.0);
                return CellSlotVerdict::Proved { m_out, req_m_in: req };
            }
        }
        return CellSlotVerdict::Unresolved { d_lo, d_hi, allow: eps };
    }

    // Case 3: Stays strictly intruding (`d_lo > eps`).
    if let Some(dv) = siv.dclr {
        if dv.is_finite() && pad2 <= slot_tol {
            // 3a: Smooth monotone withdrawal (`dclr_du > 0` with derivative margin > pad2).
            if dv.lo > 0.0
                && (dv.lo * du).next_down() > pad2
                && (d_a + pad2).next_up() <= allow_in
            {
                let m_out = m_in.min((d_b - pad2).next_down().max(0.0));
                let req = ((d_a + pad2).next_up() - slot_tol).next_up().max(0.0);
                return CellSlotVerdict::Proved { m_out, req_m_in: req };
            }
            // 3b: Smooth monotone deepening (`dclr_du < 0` with derivative margin > pad2):
            // padded extrema account for ±pad2 execution rounding around c_a and c_b.
            if dv.hi < 0.0 && ((-dv.hi) * du).next_down() > pad2 {
                let m_mono = m_in.min((d_a - pad2).next_down().max(0.0));
                let allow_mono = m_mono + slot_tol;
                if (d_b + pad2).next_up() <= allow_mono {
                    let req = ((d_b + pad2).next_up() - slot_tol).next_up().max(0.0);
                    return CellSlotVerdict::Proved { m_out: m_mono, req_m_in: req };
                } else if d_b > m_in.min(d_a) + slot_tol {
                    return CellSlotVerdict::Violated { clr: c_b, depth: d_b, allow: m_in.min(d_a) + slot_tol };
                }
            }
        }
    }
    // 3c: General interval clearance bound using lower bound `m_cell_lo` on shallowest depth attained.
    let allow_cell = m_cell_lo + slot_tol;
    if d_hi <= allow_cell {
        let req = (d_hi - slot_tol).next_up().max(0.0);
        CellSlotVerdict::Proved { m_out: m_cell_lo, req_m_in: req }
    } else if d_lo > allow_in {
        CellSlotVerdict::Violated { clr: -d_lo, depth: d_lo, allow: allow_in }
    } else {
        CellSlotVerdict::Unresolved { d_lo, d_hi, allow: allow_cell }
    }
}

// ---- Core cell evaluator on WorkspaceEvaluator ----

#[derive(Debug, Clone, Copy)]
enum CellOutcome {
    Proved,
    Unresolved { slot: usize, clr: f64, d_lo: f64, d_hi: f64, allow: f64 },
    Violated { slot: usize, clr: f64, depth: f64, allow: f64 },
}

impl WorkspaceEvaluator<'_> {
    /// Evaluates one chronological cell `[u_a, u_b]` across all slots (0 heap allocations).
    /// Writes trial exit minima into `m_out[..n]` when `Proved`.
    #[allow(clippy::too_many_arguments)]
    fn eval_cell_rt(
        &self,
        curve: &CurveRef<'_>,
        u_a: f64,
        u_b: f64,
        c_a: &[f64],
        c_b: &[f64],
        m_in: &[f64],
        m_out: &mut [f64],
        mut req_out: Option<&mut [f64]>,
    ) -> CellOutcome {
        self.cert_cells.set(self.cert_cells.get().saturating_add(1));
        let n = self.total_slots;
        let arm_dof = self.model.arm_dof();
        let (mut q_iv, mut qd_iv) = ([Iv::zero(); MAX_CHAIN_JOINTS], [Iv::zero(); MAX_CHAIN_JOINTS]);
        if !curve.enclose(u_a, u_b, arm_dof, &mut q_iv, &mut qd_iv) {
            return CellOutcome::Unresolved { slot: 0, clr: f64::NAN, d_lo: f64::NAN, d_hi: f64::NAN, allow: k::WORKSPACE_EPS };
        }
        let Some(ivf) = interval_fk(self.model, &q_iv) else {
            return CellOutcome::Unresolved { slot: 0, clr: f64::NAN, d_lo: f64::NAN, d_hi: f64::NAN, allow: k::WORKSPACE_EPS };
        };
        let mut q_mid = [0.0f32; MAX_CHAIN_JOINTS];
        let mut q_mid_f64 = [0.0f64; MAX_CHAIN_JOINTS];
        let u_mid = 0.5 * (u_a + u_b);
        curve.sample_into(u_mid, &mut q_mid[..arm_dof]);
        curve.sample_f64_into(u_mid, &mut q_mid_f64[..arm_dof]);
        let mid_f = self.model.frames_f32(&q_mid[..arm_dof]);
        let mut dq_rad = [0.0f64; MAX_CHAIN_JOINTS];
        let mut dq_mid_cast = [0.0f64; MAX_CHAIN_JOINTS];
        let mut e_joint = [0.0f64; MAX_CHAIN_JOINTS];
        for j in 0..arm_dof {
            let qm = f64::from(q_mid[j]);
            dq_rad[j] = (q_iv[j].hi - qm).abs().next_up().max((qm - q_iv[j].lo).abs().next_up());
            dq_mid_cast[j] = (q_mid_f64[j] - qm).abs().next_up();
            let qmax_j = q_iv[j].lo.abs().max(q_iv[j].hi.abs());
            e_joint[j] = match *curve {
                CurveRef::Quintic { .. } => half_ulp_f32(qmax_j),
                CurveRef::Linear { a, b, .. } => {
                    let dq_abs = (f64::from(b[j]) - f64::from(a[j])).abs();
                    linear_exec_err_f32(dq_abs, qmax_j)
                }
            };
        }

        let mut end_travel_rad = 0.0f64;
        let mut qmid_end_err = 1e-12f64;
        let mut exec_end_pad = 1e-12f64;
        for j in 0..arm_dof {
            end_travel_rad = (end_travel_rad + (self.end_reach[j] * dq_rad[j]).next_up()).next_up();
            qmid_end_err = (qmid_end_err + (self.end_reach[j] * dq_mid_cast[j]).next_up()).next_up();
            exec_end_pad = (exec_end_pad + (self.end_reach[j] * e_joint[j]).next_up()).next_up();
        }
        let end_ball_pad = ((end_travel_rad + 1e-12).next_up() + (1e-12 * end_travel_rad).next_up()).next_up();
        let mut first_unresolved: Option<(usize, f64, f64, f64, f64)> = None;
        let any_cell_intruding = Self::any_outside(&m_in[..n]);

        let du = (u_b - u_a).abs();
        let mut apply = |slot: usize, siv: SlotIv, exec_pad: f64| -> Option<CellOutcome> {
            match check_slot_on_cell(m_in[slot], c_a[slot], c_b[slot], du, siv, self.slot_escape_tol(slot), exec_pad) {
                CellSlotVerdict::Proved { m_out: mo, req_m_in } => {
                    m_out[slot] = mo;
                    if let Some(req) = req_out.as_deref_mut() {
                        if req_m_in > req[slot] {
                            req[slot] = req_m_in;
                        }
                    }
                    None
                }
                CellSlotVerdict::Violated { clr, depth, allow } => {
                    Some(CellOutcome::Violated { slot, clr, depth, allow })
                }
                CellSlotVerdict::Unresolved { d_lo, d_hi, allow } => {
                    if first_unresolved.is_none() {
                        first_unresolved = Some((slot, siv.clr.lo, d_lo, d_hi, allow));
                    }
                    None
                }
            }
        };

        // 1. End-link points (end_origin, check_points_end_m, camera_mount).
        // Lazily compute midpoint Jacobian Lipschitz bounds `dJ_bound[j]` + `v_iv` ONLY when a
        // geometry is intruding OR a clear geometry's raw interval box is unresolved near a wall
        // (keeps 3-5x speedup on large clear workspaces AND full MVT tightening near boundaries).
        let mut dj_ready = false;
        let mut g_axis = [0.0f64; MAX_CHAIN_JOINTS];
        let mut dj_bound = [0.0f64; MAX_CHAIN_JOINTS];
        let mut qd_mid = [0.0f64; MAX_CHAIN_JOINTS];
        let mut qd_max = [0.0f64; MAX_CHAIN_JOINTS];
        let mut dqd_half = [0.0f64; MAX_CHAIN_JOINTS];
        for (gi, local) in self.end_locals.iter().enumerate() {
            let base = gi * self.slots_per_geom;
            let geom_intr = any_cell_intruding
                && m_in[base..base + self.slots_per_geom].iter().any(|&d| d > k::WORKSPACE_EPS);
            let mut p_iv = iv3_add(&ivf.end_p, &iv_mat_vec_const(&ivf.end_r, local));
            if let Some(ref mf) = mid_f {
                let pm = mf.end.transform_point(local);
                for ax in 0..3 {
                    let ball = Iv::new((pm[ax] - end_ball_pad).next_down(), (pm[ax] + end_ball_pad).next_up());
                    if let Some(tight) = p_iv[ax].intersect(ball) { p_iv[ax] = tight; }
                }
            }
            let mut needs_vel = geom_intr;
            if !geom_intr {
                let mut fast_bad: Option<CellOutcome> = None;
                let mut probe = |slot: usize, clr: Iv| -> bool {
                    match check_slot_on_cell(m_in[slot], c_a[slot], c_b[slot], du, SlotIv { clr, dclr: None }, self.slot_escape_tol(slot), exec_end_pad) {
                        CellSlotVerdict::Proved { .. } => true,
                        CellSlotVerdict::Violated { clr, depth, allow } => { fast_bad = Some(CellOutcome::Violated { slot, clr, depth, allow }); false }
                        CellSlotVerdict::Unresolved { .. } => { needs_vel = true; false }
                    }
                };
                let floor = self.floor_for_geom(gi);
                let mut ok = !floor.is_finite() || probe(base, p_iv[2].sub(Iv::point(floor)));
                if ok {
                    for ax in 0..3 {
                        if self.box_lo[ax].is_finite() && !probe(base + 1 + ax, p_iv[ax].sub(Iv::point(self.box_lo[ax]))) { ok = false; break; }
                        if self.box_hi[ax].is_finite() && !probe(base + 4 + ax, Iv::point(self.box_hi[ax]).sub(p_iv[ax])) { ok = false; break; }
                    }
                }
                if ok {
                    for (bi, (kb_lo, kb_hi)) in self.keepouts.iter().enumerate() {
                        let siv = point_keepout_iv(&p_iv, &[Iv::zero(); 3], kb_lo, kb_hi);
                        if !probe(base + 7 + bi, siv.clr) { ok = false; break; }
                    }
                }
                if let Some(v) = fast_bad { return v; }
                if ok {
                    for s in base..base + self.slots_per_geom {
                        let clr = if c_a[s].is_finite() && c_b[s].is_finite() { 1.0 } else { f64::INFINITY };
                        let _ = apply(s, SlotIv { clr: Iv::point(clr), dclr: None }, exec_end_pad);
                    }
                    continue;
                }
            }
            if !needs_vel { continue; }
            if !dj_ready {
                dj_ready = true;
                if let Some(ref mf) = mid_f {
                    for j in 0..arm_dof {
                        g_axis[j] = k::norm(&mf.axes[j]).next_up();
                        qd_mid[j] = 0.5 * (qd_iv[j].lo + qd_iv[j].hi);
                        qd_max[j] = qd_iv[j].lo.abs().max(qd_iv[j].hi.abs()).next_up();
                        dqd_half[j] = (qd_iv[j].hi - qd_mid[j]).abs().next_up().max((qd_mid[j] - qd_iv[j].lo).abs().next_up());
                    }
                    for j in 0..arm_dof {
                        let mut sum_le = 0.0f64;
                        for k_idx in 0..=j {
                            sum_le = (sum_le + (g_axis[k_idx] * dq_rad[k_idx]).next_up()).next_up();
                        }
                        let mut sum_gt = 0.0f64;
                        for k_idx in (j + 1)..arm_dof {
                            sum_gt = (sum_gt + (self.end_reach[k_idx] * dq_rad[k_idx]).next_up()).next_up();
                        }
                        dj_bound[j] = ((self.end_reach[j] * sum_le).next_up() + (g_axis[j] * sum_gt).next_up()).next_up();
                    }
                }
            }
            let (_, mut v_iv) = ivf.transform_frame_point(FrameRef::End, local, &qd_iv);
            if let Some(ref mf) = mid_f {
                let pm = mf.end.transform_point(local);
                let mut vm_iv = [Iv::zero(); 3];
                let mut verr = [1e-12f64; 3];
                for j in 0..arm_dof {
                    let r_m = k::sub(&pm, &mf.origins[j]);
                    let jj = k::cross(&mf.axes[j], &r_m);
                    let dj_term = (dj_bound[j] * qd_max[j]).next_up();
                    for ax in 0..3 {
                        vm_iv[ax] = vm_iv[ax].add(Iv::point(jj[ax]).mul(Iv::point(qd_mid[j])));
                        let j_err = (dj_term + (jj[ax].abs() * dqd_half[j]).next_up()).next_up();
                        verr[ax] = (verr[ax] + j_err).next_up();
                    }
                }
                let half_du = (u_b - u_mid).abs().max((u_mid - u_a).abs()).next_up();
                let hdu_iv = Iv::new(-half_du, half_du);
                for ax in 0..3 {
                    let vpad = (verr[ax] + (1e-12 * verr[ax]).next_up()).next_up();
                    let vball = Iv::new((vm_iv[ax].lo - vpad).next_down(), (vm_iv[ax].hi + vpad).next_up());
                    if let Some(tight) = v_iv[ax].intersect(vball) { v_iv[ax] = tight; }
                    // Sound MVT tightening directly on each coordinate p[ax](q_f32(u)) around u_mid,
                    // padded by both midpoint cast error and execution rounding `exec_end_pad` (G1).
                    let pm_pad = (qmid_end_err + exec_end_pad).next_up();
                    let pm_iv = Iv::new((pm[ax] - pm_pad).next_down(), (pm[ax] + pm_pad).next_up());
                    let mvt_p = pm_iv.add(hdu_iv.mul(v_iv[ax]));
                    if let Some(tight) = p_iv[ax].intersect(mvt_p) { p_iv[ax] = tight; }
                }
            }
            let inf_siv = SlotIv { clr: Iv::point(f64::INFINITY), dclr: None };
            let floor = self.floor_for_geom(gi);
            let floor_siv = if floor.is_finite() { SlotIv { clr: p_iv[2].sub(Iv::point(floor)), dclr: Some(v_iv[2]) } } else { inf_siv };
            if let Some(v) = apply(base, floor_siv, exec_end_pad) { return v; }
            for ax in 0..3 {
                let lo_siv = if self.box_lo[ax].is_finite() { SlotIv { clr: p_iv[ax].sub(Iv::point(self.box_lo[ax])), dclr: Some(v_iv[ax]) } } else { inf_siv };
                if let Some(v) = apply(base + 1 + ax, lo_siv, exec_end_pad) { return v; }
                let hi_siv = if self.box_hi[ax].is_finite() { SlotIv { clr: Iv::point(self.box_hi[ax]).sub(p_iv[ax]), dclr: Some(v_iv[ax].neg()) } } else { inf_siv };
                if let Some(v) = apply(base + 4 + ax, hi_siv, exec_end_pad) { return v; }
            }
            for (bi, (kb_lo, kb_hi)) in self.keepouts.iter().enumerate() {
                if let Some(v) = apply(base + 7 + bi, point_keepout_iv(&p_iv, &v_iv, kb_lo, kb_hi), exec_end_pad) { return v; }
            }
        }

        // 2. Link capsules.
        let n_caps = self.capsules.len();
        let mut stack_ic = [IvCap::default(); crate::model::MAX_LINK_CAPSULES];
        let mut stack_mc = [([0.0f64; 3], [0.0f64; 3], 0.0f64); crate::model::MAX_LINK_CAPSULES];
        if n_caps > stack_ic.len() {
            return CellOutcome::Unresolved { slot: 0, clr: f64::NAN, d_lo: f64::NAN, d_hi: f64::NAN, allow: k::WORKSPACE_EPS };
        }
        let (icaps, mcaps) = (&mut stack_ic[..n_caps], &mut stack_mc[..n_caps]);
        for (ci, (fr_opt, a_loc, b_loc, radius)) in self.capsules.iter().enumerate() {
            let Some(fr) = *fr_opt else {
                return CellOutcome::Unresolved { slot: (self.num_end_pts + ci) * self.slots_per_geom, clr: f64::NAN, d_lo: f64::NAN, d_hi: f64::NAN, allow: k::WORKSPACE_EPS };
            };
            let (mut a_iv, va_iv) = ivf.transform_frame_point(fr, a_loc, &qd_iv);
            let (mut b_iv, vb_iv) = ivf.transform_frame_point(fr, b_loc, &qd_iv);
            let mut tr_rad = 0.0f64;
            let mut qmid_cap_err = 1e-12f64;
            let mut exec_cap_pad = 1e-12f64;
            for j in 0..arm_dof {
                tr_rad = (tr_rad + (self.cap_reaches[ci][j] * dq_rad[j]).next_up()).next_up();
                qmid_cap_err = (qmid_cap_err + (self.cap_reaches[ci][j] * dq_mid_cast[j]).next_up()).next_up();
                exec_cap_pad = (exec_cap_pad + (self.cap_reaches[ci][j] * e_joint[j]).next_up()).next_up();
            }
            if let Some(ref mf) = mid_f {
                let mp = fr.pose(mf);
                let (ma, mb) = (mp.transform_point(a_loc), mp.transform_point(b_loc));
                mcaps[ci] = (ma, mb, *radius);
                let pad = ((tr_rad + 1e-12).next_up() + (1e-12 * tr_rad).next_up()).next_up();
                for ax in 0..3 {
                    let ba = Iv::new((ma[ax] - pad).next_down(), (ma[ax] + pad).next_up());
                    let bb = Iv::new((mb[ax] - pad).next_down(), (mb[ax] + pad).next_up());
                    if let Some(t) = a_iv[ax].intersect(ba) { a_iv[ax] = t; }
                    if let Some(t) = b_iv[ax].intersect(bb) { b_iv[ax] = t; }
                }
            } else {
                mcaps[ci] = ([f64::NAN; 3], [f64::NAN; 3], *radius);
            }
            let is_base = matches!(fr, FrameRef::BaseRel(_, _));
            icaps[ci] = IvCap { a: a_iv, b: b_iv, va: va_iv, vb: vb_iv, r: *radius };
            let base = (self.num_end_pts + ci) * self.slots_per_geom;
            if is_base {
                for s in base..base + self.slots_per_geom {
                    if let Some(v) = apply(s, SlotIv { clr: Iv::point(0.0), dclr: None }, 0.0) { return v; }
                }
            } else {
                let inf_siv = SlotIv { clr: Iv::point(f64::INFINITY), dclr: None };
                let f_siv = if self.floor.is_finite() { cap_min_face_iv(a_iv[2], b_iv[2], va_iv[2], vb_iv[2], *radius, self.floor) } else { inf_siv };
                if let Some(v) = apply(base, f_siv, exec_cap_pad) { return v; }
                for ax in 0..3 {
                    let lo_siv = if self.box_lo[ax].is_finite() { cap_min_face_iv(a_iv[ax], b_iv[ax], va_iv[ax], vb_iv[ax], *radius, self.box_lo[ax]) } else { inf_siv };
                    if let Some(v) = apply(base + 1 + ax, lo_siv, exec_cap_pad) { return v; }
                    let hi_siv = if self.box_hi[ax].is_finite() { cap_max_face_iv(a_iv[ax], b_iv[ax], va_iv[ax], vb_iv[ax], *radius, self.box_hi[ax]) } else { inf_siv };
                    if let Some(v) = apply(base + 4 + ax, hi_siv, exec_cap_pad) { return v; }
                }
                let mut arc_reach = 0.0f64;
                for j in 0..arm_dof {
                    let qdm = qd_iv[j].lo.abs().max(qd_iv[j].hi.abs()).next_up();
                    arc_reach = (arc_reach + (self.cap_reaches[ci][j] * qdm).next_up()).next_up();
                }
                let half_du = (u_b - u_mid).abs().max((u_mid - u_a).abs()).next_up();
                let arc_half_reach = (half_du * arc_reach).next_up();
                let arc_half_vel = (half_du * iv3_norm_hi(&va_iv).max(iv3_norm_hi(&vb_iv))).next_up();
                let arc_half = (arc_half_reach.min(arc_half_vel) + 1e-12).next_up();
                for (bi, (kb_lo, kb_hi)) in self.keepouts.iter().enumerate() {
                    let slot = base + 7 + bi;
                    let siv = cap_keepout_iv(
                        &icaps[ci], &mcaps[ci].0, &mcaps[ci].1, tr_rad, arc_half, qmid_cap_err,
                        exec_cap_pad, c_a[slot], c_b[slot], kb_lo, kb_hi,
                    );
                    if let Some(v) = apply(slot, siv, exec_cap_pad) { return v; }
                }
            }
        }

        // 3. Max reach slots (factor out pure base Z-axis J1 rotation when present: r and z are J1-invariant).
        if let Some(max_r) = self.max_reach {
            let rbase = self.num_geoms * self.slots_per_geom;
            let base_z0 = ivf.base_z_axis_joint0();
            let mut reach_travel_rad = 0.0f64;
            let mut exec_reach_pad = 1e-12f64;
            for j in usize::from(base_z0)..arm_dof {
                reach_travel_rad = (reach_travel_rad + (self.end_reach[j] * dq_rad[j]).next_up()).next_up();
                exec_reach_pad = (exec_reach_pad + (self.end_reach[j] * e_joint[j]).next_up()).next_up();
            }
            let reach_ball_pad = ((reach_travel_rad + 1e-12).next_up() + (1e-12 * reach_travel_rad).next_up()).next_up();
            let eval_reach_pt = |local: &[f64; 3], mid_p: Option<[f64; 3]>| -> SlotIv {
                let (mut pt, _) = ivf.transform_frame_point(FrameRef::End, local, &qd_iv);
                if let Some(mp) = mid_p {
                    for ax in 0..3 {
                        let ball = Iv::new((mp[ax] - end_ball_pad).next_down(), (mp[ax] + end_ball_pad).next_up());
                        if let Some(t) = pt[ax].intersect(ball) { pt[ax] = t; }
                    }
                }
                let vt = ivf.point_vel_from(&pt, &qd_iv, usize::from(base_z0), ivf.n);
                let mut siv = reach_iv(&pt, &vt, &self.shoulder, max_r);
                if let Some(mp) = mid_p {
                    let c_mid = max_r - k::shoulder_reach_from(&mp, &self.shoulder);
                    let ball = Iv::new((c_mid - reach_ball_pad).next_down(), (c_mid + reach_ball_pad).next_up());
                    if let Some(t) = siv.clr.intersect(ball) { siv.clr = t; }
                }
                siv
            };
            let siv0 = eval_reach_pt(&[0.0; 3], mid_f.as_ref().map(|mf| mf.end.p));
            if let Some(v) = apply(rbase, siv0, exec_reach_pad) { return v; }
            if self.has_tcp_reach {
                let siv_t = eval_reach_pt(&self.tcp_offset, mid_f.as_ref().map(|mf| mf.end.transform_point(&self.tcp_offset)));
                if let Some(v) = apply(rbase + 1, siv_t, exec_reach_pad) { return v; }
            }
        }

        // 4. Self-collision pairs.
        for (pi, pair) in self.self_pairs.iter().enumerate() {
            let slot = self.self_collision_slot_start + pi;
            let Some(&(ia, ib, ref rel_r)) = pair.as_ref() else {
                return CellOutcome::Unresolved { slot, clr: f64::NAN, d_lo: f64::NAN, d_hi: f64::NAN, allow: k::WORKSPACE_EPS };
            };
            let mut rel_rad = 0.0f64;
            let mut exec_self_pad = 1e-12f64;
            for j in 0..arm_dof {
                rel_rad = (rel_rad + (rel_r[j] * dq_rad[j]).next_up()).next_up();
                exec_self_pad = (exec_self_pad + (rel_r[j] * e_joint[j]).next_up()).next_up();
            }
            let siv = self_collision_iv(
                &icaps[ia], &icaps[ib],
                &mcaps[ia].0, &mcaps[ia].1, &mcaps[ib].0, &mcaps[ib].1,
                rel_rad, self.self_collision_min_clearance,
            );
            if let Some(v) = apply(slot, siv, exec_self_pad) { return v; }
        }
        let _ = n;
        match first_unresolved {
            None => CellOutcome::Proved,
            Some((slot, clr, d_lo, d_hi, allow)) => CellOutcome::Unresolved { slot, clr, d_lo, d_hi, allow },
        }
    }

    /// Walks up to `MAX_CELLS_PER_SEGMENT` (8) chronological cells over `curve` (`0..=1`), zero heap allocs.
    /// Operates in-place on `bufs.scratch_cand_min_d[..n]` (with `c_a` in `scratch_c0`, `c_b` in `scratch_c1`).
    fn certify_segment_bufs_rt(
        &self,
        curve: &CurveRef<'_>,
        segment: u16,
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
        precharged_first: bool,
    ) -> Result<(), WorkspaceFailureRt> {
        let n = self.total_slots.min(bufs.scratch_cand_min_d.len());
        let start_outside = Self::any_outside(&bufs.scratch_cand_min_d[..n]);
        self.certify_segment_bufs_with_req_rt(curve, segment, start_outside, budget, phase, bufs, None, precharged_first)
    }

    #[allow(clippy::too_many_arguments)]
    fn certify_segment_bufs_with_req_rt(
        &self,
        curve: &CurveRef<'_>,
        segment: u16,
        start_outside: bool,
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
        mut req_entry: Option<&mut [f64]>,
        precharged_first: bool,
    ) -> Result<(), WorkspaceFailureRt> {
        let n = self.total_slots;
        let arm_dof = self.model.arm_dof();
        if n == 0 { return Ok(()); }
        if bufs.scratch_c0.len() < n
            || bufs.scratch_c1.len() < n
            || bufs.scratch_cm.len() < n
            || bufs.scratch_cand_min_d.len() < n
            || bufs.sweep_slab.len() < (MAX_CELLS_PER_SEGMENT + 2) * n
        {
            return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("certificate RT scratch undersized"), phase });
        }
        let mut pending_u = [(0.0f64, 0.0f64); MAX_CELLS_PER_SEGMENT];
        let mut sp = 0usize;
        let (mut cur_a, mut cur_b) = (0.0f64, 1.0f64);
        let mut seg_cells = 0usize;
        let mut last_unres: Option<(usize, f64, f64, f64, f64)> = None;
        let mut q_mid = [0.0f32; MAX_CHAIN_JOINTS];
        let dof = match *curve { CurveRef::Linear { dof, .. } | CurveRef::Quintic { dof, .. } => dof };
        let m_out_off = MAX_CELLS_PER_SEGMENT * n;

        loop {
            let need_charge = !(precharged_first && seg_cells == 0);
            if seg_cells >= MAX_CELLS_PER_SEGMENT || (need_charge && !budget.charge_cell(n, arm_dof)) {
                let (slot, clr, d_lo, d_hi, allow) = last_unres.unwrap_or((0, 0.0, f64::NAN, f64::NAN, f64::NAN));
                return Err(WorkspaceFailureRt {
                    kind: WorkspaceFailureKindRt::ReturnCertificate {
                        witness: ReturnWitness {
                            kind: ReturnWitnessKind::ReturnUnverified,
                            slot: slot.min(u16::MAX as usize) as u16,
                            segment,
                            u_lo: cur_a,
                            u_hi: cur_b,
                            depth_lo_m: d_lo.is_finite().then_some(d_lo),
                            depth_hi_m: d_hi.is_finite().then_some(d_hi),
                            allowance_m: allow.is_finite().then_some(allow),
                        },
                        clr,
                        start_outside,
                    },
                    phase,
                });
            }
            seg_cells += 1;
            let outcome = self.eval_cell_rt(
                curve,
                cur_a,
                cur_b,
                &bufs.scratch_c0[..n],
                &bufs.scratch_c1[..n],
                &bufs.scratch_cand_min_d[..n],
                &mut bufs.sweep_slab[m_out_off..m_out_off + n],
                req_entry.as_deref_mut(),
            );
            match outcome {
                CellOutcome::Proved => {
                    bufs.scratch_cand_min_d[..n].copy_from_slice(&bufs.sweep_slab[m_out_off..m_out_off + n]);
                    if sp == 0 {
                        break;
                    }
                    bufs.scratch_c0[..n].copy_from_slice(&bufs.scratch_c1[..n]);
                    sp -= 1;
                    let (na, nb) = pending_u[sp];
                    cur_a = na;
                    cur_b = nb;
                    let off = sp * n;
                    bufs.scratch_c1[..n].copy_from_slice(&bufs.sweep_slab[off..off + n]);
                }
                CellOutcome::Violated { slot, clr, depth, allow } => {
                    return Err(WorkspaceFailureRt {
                        kind: WorkspaceFailureKindRt::ReturnCertificate {
                            witness: ReturnWitness {
                                kind: ReturnWitnessKind::Violation,
                                slot: slot.min(u16::MAX as usize) as u16,
                                segment,
                                u_lo: cur_a,
                                u_hi: cur_b,
                                depth_lo_m: Some(depth),
                                depth_hi_m: Some(depth),
                                allowance_m: Some(allow),
                            },
                            clr,
                            start_outside,
                        },
                        phase,
                    });
                }
                CellOutcome::Unresolved { slot, clr, d_lo, d_hi, allow } => {
                    last_unres = Some((slot, clr, d_lo, d_hi, allow));
                    let cell_cost = n.saturating_mul(arm_dof.max(1));
                    let can_split = cur_b - cur_a > 1e-9
                        && seg_cells < MAX_CELLS_PER_SEGMENT
                        && sp < MAX_CELLS_PER_SEGMENT
                        && budget.remaining_work >= cell_cost;
                    if !can_split {
                        return Err(WorkspaceFailureRt {
                            kind: WorkspaceFailureKindRt::ReturnCertificate {
                                witness: ReturnWitness {
                                    kind: ReturnWitnessKind::ReturnUnverified,
                                    slot: slot.min(u16::MAX as usize) as u16,
                                    segment,
                                    u_lo: cur_a,
                                    u_hi: cur_b,
                                    depth_lo_m: d_lo.is_finite().then_some(d_lo),
                                    depth_hi_m: d_hi.is_finite().then_some(d_hi),
                                    allowance_m: allow.is_finite().then_some(allow),
                                },
                                clr,
                                start_outside,
                            },
                            phase,
                        });
                    }
                    let um = 0.5 * (cur_a + cur_b);
                    curve.sample_into(um, &mut q_mid[..dof]);
                    self.eval_into_slice_rt(&q_mid[..dof], &mut bufs.scratch_cm, &mut bufs.world_caps, phase)?;
                    if let Some((vslot, vdepth, _vmin, vallow)) = k::first_workspace_rejection_with_slot_tol(
                        &bufs.scratch_cm[..n], &bufs.scratch_cand_min_d[..n], |s| self.slot_escape_tol(s),
                    ) {
                        return Err(WorkspaceFailureRt {
                            kind: WorkspaceFailureKindRt::ReturnCertificate {
                                witness: ReturnWitness {
                                    kind: ReturnWitnessKind::Violation,
                                    slot: vslot.min(u16::MAX as usize) as u16,
                                    segment,
                                    u_lo: um,
                                    u_hi: um,
                                    depth_lo_m: vdepth.is_finite().then_some(vdepth),
                                    depth_hi_m: vdepth.is_finite().then_some(vdepth),
                                    allowance_m: vallow.is_finite().then_some(vallow),
                                },
                                clr: bufs.scratch_cm[vslot],
                                start_outside,
                            },
                            phase,
                        });
                    }
                    let off = sp * n;
                    bufs.sweep_slab[off..off + n].copy_from_slice(&bufs.scratch_c1[..n]);
                    pending_u[sp] = (um, cur_b);
                    sp += 1;
                    cur_b = um;
                    bufs.scratch_c1[..n].copy_from_slice(&bufs.scratch_cm[..n]);
                }
            }
        }
        Ok(())
    }

    /// Zero-allocation RT certification of a single linear joint step `a -> b` operating directly
    /// on `bufs.scratch_c0` (input clearances at `a`) and `bufs.scratch_cand_min_d` (in/out minima).
    /// On `Ok`, `bufs.scratch_c1[..n]` holds clearances at `b` and `bufs.scratch_cand_min_d[..n]` is advanced.
    #[allow(clippy::too_many_arguments)]
    pub fn certify_linear_step_bufs_rt(
        &self,
        a: &[f32],
        b: &[f32],
        segment: u16,
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), WorkspaceFailureRt> {
        let n = self.total_slots;
        let arm_dof = self.model.arm_dof();
        let dof = a.len().min(b.len()).min(MAX_CHAIN_JOINTS);
        if dof < arm_dof
            || bufs.scratch_c0.len() < n
            || bufs.scratch_c1.len() < n
            || bufs.scratch_cand_min_d.len() < n
        {
            return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("certificate input slice short"), phase });
        }
        let start_outside = Self::any_outside(&bufs.scratch_cand_min_d[..n]);
        // F7: Charge cell 0 against the tick budget BEFORE evaluating endpoint `b` so exhausted
        // budgets fail closed immediately with zero uncharged endpoint FK work.
        if n > 0 && !budget.charge_cell(n, arm_dof) {
            return Err(WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::ReturnCertificate {
                    witness: ReturnWitness {
                        kind: ReturnWitnessKind::ReturnUnverified,
                        slot: 0,
                        segment,
                        u_lo: 0.0,
                        u_hi: 1.0,
                        depth_lo_m: None,
                        depth_hi_m: None,
                        allowance_m: None,
                    },
                    clr: 0.0,
                    start_outside,
                },
                phase,
            });
        }
        self.eval_into_slice_rt(b, &mut bufs.scratch_c1, &mut bufs.world_caps, phase)?;
        if let Some((slot, depth, _min_d, allow)) = k::first_workspace_rejection_with_slot_tol(
            &bufs.scratch_c1[..n], &bufs.scratch_cand_min_d[..n], |s| self.slot_escape_tol(s),
        ) {
            return Err(WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::ReturnCertificate {
                    witness: ReturnWitness {
                        kind: ReturnWitnessKind::Violation,
                        slot: slot.min(u16::MAX as usize) as u16,
                        segment,
                        u_lo: 1.0,
                        u_hi: 1.0,
                        depth_lo_m: depth.is_finite().then_some(depth),
                        depth_hi_m: depth.is_finite().then_some(depth),
                        allowance_m: allow.is_finite().then_some(allow),
                    },
                    clr: bufs.scratch_c1[slot],
                    start_outside,
                },
                phase,
            });
        }
        let curve = CurveRef::Linear { a, b, dof };
        self.certify_segment_bufs_rt(&curve, segment, budget, phase, bufs, n > 0)
    }

    /// Zero-allocation RT certification of a single linear joint step `a -> b`.
    /// On `Ok`, `bufs.scratch_c1[..n]` holds clearances at `b` and `min_depths[..n]` is advanced.
    #[allow(clippy::too_many_arguments)]
    pub fn certify_linear_step_rt(
        &self,
        a: &[f32],
        b: &[f32],
        segment: u16,
        c_a: &[f64],
        min_depths: &mut [f64],
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), WorkspaceFailureRt> {
        let n = self.total_slots;
        if c_a.len() < n || min_depths.len() < n || bufs.scratch_c0.len() < n || bufs.scratch_cand_min_d.len() < n {
            return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("certificate input slice short"), phase });
        }
        bufs.scratch_c0[..n].copy_from_slice(&c_a[..n]);
        bufs.scratch_cand_min_d[..n].copy_from_slice(&min_depths[..n]);
        self.certify_linear_step_bufs_rt(a, b, segment, budget, phase, bufs)?;
        min_depths[..n].copy_from_slice(&bufs.scratch_cand_min_d[..n]);
        Ok(())
    }

    /// Off-thread continuous certification of a power-fitted quintic trajectory from `measured`.
    /// Enforces chronological cell proof across the bridge + 20 quintic segments + 1.6.1 terminal rule.
    pub fn certify_quintic_from_measured(
        &self,
        measured: Option<&[f32]>,
        traj: &MultiJointQuinticTrajectory,
        workspace_revision: u64,
        authority_epoch: u64,
        phase: &'static str,
    ) -> Result<ReturnCertificate, WorkspaceFailure> {
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(self.model, self.ws, self.cam, self.tcp_offset);
        let n = self.total_slots;
        let dof = traj.polynomials.len();
        if dof == 0 || dof > MAX_CHAIN_JOINTS {
            return Err(WorkspaceFailure::invalid(phase, "dof exceeds certificate capacity"));
        }
        let mut q0 = [0.0f32; MAX_CHAIN_JOINTS];
        traj.sample_positions_into(0.0, &mut q0[..dof]);
        let mut budget = RtCertBudget::new(usize::MAX / 4);
        let mut start_depths = vec![0.0f64; n];
        let mut min_depths = vec![0.0f64; n];
        if let Some(m) = Self::valid_distinct_measured(measured, &q0[..dof]) {
            self.eval_into_slice_rt(m, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
                .map_err(|f| self.materialize_failure_rt(&f))?;
            self.init_min_depths_slice(&bufs.scratch_c0, &mut start_depths);
            min_depths.copy_from_slice(&start_depths);
            let c_m = bufs.scratch_c0[..n].to_vec();
            self.certify_linear_step_rt(m, &q0[..dof], 0, &c_m, &mut min_depths, &mut budget, phase, &mut bufs)
                .map_err(|f| self.materialize_failure_rt(&f))?;
            bufs.scratch_c0[..n].copy_from_slice(&bufs.scratch_c1[..n]);
        } else {
            self.eval_into_slice_rt(&q0[..dof], &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
                .map_err(|f| self.materialize_failure_rt(&f))?;
            self.init_min_depths_slice(&bufs.scratch_c0, &mut start_depths);
            min_depths.copy_from_slice(&start_depths);
        }
        let start_outside = Self::any_outside(&start_depths);
        let entry_min_depths = min_depths.clone();
        let mut req_entry_m = vec![0.0f64; n];
        let mut q_next = [0.0f32; MAX_CHAIN_JOINTS];
        let mut t_prev = 0.0f64;
        for seg in 0..QUINTIC_CERT_SEGMENTS {
            let t_next = traj.duration * (seg + 1) as f64 / QUINTIC_CERT_SEGMENTS as f64;
            traj.sample_positions_into(t_next, &mut q_next[..dof]);
            self.eval_into_slice_rt(&q_next[..dof], &mut bufs.scratch_c1, &mut bufs.world_caps, phase)
                .map_err(|f| self.materialize_failure_rt(&f))?;
            let curve = CurveRef::Quintic { traj, t0: t_prev, t1: t_next, dof };
            bufs.scratch_cand_min_d[..n].copy_from_slice(&min_depths[..n]);
            if let Err(f) = self.certify_segment_bufs_with_req_rt(&curve, seg as u16, start_outside, &mut budget, phase, &mut bufs, Some(&mut req_entry_m), false) {
                if matches!(f.kind, WorkspaceFailureKindRt::ReturnCertificate { witness: ReturnWitness { kind: ReturnWitnessKind::ReturnUnverified, .. }, .. }) {
                    // Prefer a proved knot violation on any remaining knot over an earlier unverified cell.
                    for rem in (seg + 1)..QUINTIC_CERT_SEGMENTS {
                        let tr = traj.duration * (rem + 1) as f64 / QUINTIC_CERT_SEGMENTS as f64;
                        traj.sample_positions_into(tr, &mut q_next[..dof]);
                        if self.eval_into_slice_rt(&q_next[..dof], &mut bufs.scratch_cm, &mut bufs.world_caps, phase).is_ok() {
                            if let Some((vslot, vdepth, _vmin, vallow)) = k::first_workspace_rejection_with_slot_tol(
                                &bufs.scratch_cm[..n], &start_depths[..n], |s| self.slot_escape_tol(s),
                            ) {
                                let vf = WorkspaceFailureRt {
                                    kind: WorkspaceFailureKindRt::ReturnCertificate {
                                        witness: ReturnWitness {
                                            kind: ReturnWitnessKind::Violation,
                                            slot: vslot.min(u16::MAX as usize) as u16,
                                            segment: rem as u16,
                                            u_lo: 1.0,
                                            u_hi: 1.0,
                                            depth_lo_m: vdepth.is_finite().then_some(vdepth),
                                            depth_hi_m: vdepth.is_finite().then_some(vdepth),
                                            allowance_m: vallow.is_finite().then_some(vallow),
                                        },
                                        clr: bufs.scratch_cm[vslot],
                                        start_outside,
                                    },
                                    phase,
                                };
                                return Err(self.materialize_failure_rt(&vf));
                            }
                        }
                    }
                }
                return Err(self.materialize_failure_rt(&f));
            }
            min_depths[..n].copy_from_slice(&bufs.scratch_cand_min_d[..n]);
            bufs.scratch_c0[..n].copy_from_slice(&bufs.scratch_c1[..n]);
            t_prev = t_next;
        }
        self.check_terminal_progress(&start_depths, &bufs.scratch_c0[..n], phase)
            .map_err(|mut f| {
                if start_outside && f.return_witness.is_none() {
                    f.return_witness = Some(ReturnWitness {
                        kind: ReturnWitnessKind::Violation,
                        slot: f.point.min(u16::MAX as usize) as u16,
                        segment: (QUINTIC_CERT_SEGMENTS - 1) as u16,
                        u_lo: 1.0,
                        u_hi: 1.0,
                        depth_lo_m: Some((f.value - f.bound).abs()),
                        depth_hi_m: Some((f.value - f.bound).abs()),
                        allowance_m: Some(k::WORKSPACE_EPS),
                    });
                }
                f
            })?;
        ReturnCertificate::from_entry_depths(
            CertCurveKind::Quintic,
            workspace_revision,
            authority_epoch,
            dof as u8,
            &entry_min_depths,
            &req_entry_m,
            start_outside,
        )
        .map_err(|ovf_slot| {
            let slot = ovf_slot.min(n.saturating_sub(1));
            let d = entry_min_depths.get(slot).copied().unwrap_or(f64::NAN);
            let vf = WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::ReturnCertificate {
                    witness: ReturnWitness {
                        kind: ReturnWitnessKind::ReturnUnverified,
                        slot: slot.min(u16::MAX as usize) as u16,
                        segment: 0,
                        u_lo: 0.0,
                        u_hi: 0.0,
                        depth_lo_m: d.is_finite().then_some(d),
                        depth_hi_m: d.is_finite().then_some(d),
                        allowance_m: None,
                    },
                    clr: if d.is_finite() { -d } else { f64::NAN },
                    start_outside,
                },
                phase,
            };
            self.materialize_failure_rt(&vf)
        })
        .map(|mut cert| {
            let arm_dof = self.model.arm_dof().min(dof);
            cert.binding = Some(quintic_digest(traj.duration, arm_dof,
                traj.polynomials[..arm_dof].iter().map(|p| [p.p0, p.v0, p.a_start, p.p1, p.v1, p.a_end])));
            cert
        })
    }

    /// Certifies the Cartesian samples and binds the timing actually installed by RT.
    pub fn certify_timed_cartesian_path_from_measured(
        &self, measured: Option<&[f32]>, path: &crate::motion::JointPath,
        workspace_revision: u64, authority_epoch: u64, phase: &'static str,
    ) -> Result<ReturnCertificate, (f64, WorkspaceFailure)> {
        if path.q.len() != path.s.len() {
            return Err((0.0, WorkspaceFailure::invalid(phase, "invalid cartesian path timing")));
        }
        let mut cert = self.certify_cartesian_path_from_measured(measured, &path.q, path.dof, workspace_revision, authority_epoch, phase)?;
        let arm_dof = self.model.arm_dof().min(path.dof);
        cert.binding = Some(cartesian_digest(&path.q, &path.s, arm_dof, path.duration));
        cert.end_point_floor_allowance = self.end_point_floor_allowance;
        Ok(cert)
    }

    /// Off-thread continuous certification of a Cartesian straight-line IK segment sequence
    /// (capped at [`MAX_OFF_THREAD_CARTESIAN_CELLS`] = 3,208 cells including the bridge).
    pub fn certify_cartesian_path_from_measured(
        &self,
        measured: Option<&[f32]>,
        samples: &[[f32; 7]],
        dof: usize,
        workspace_revision: u64,
        authority_epoch: u64,
        phase: &'static str,
    ) -> Result<ReturnCertificate, (f64, WorkspaceFailure)> {
        if samples.len() < 2 || dof == 0 || dof > 7 {
            return Err((0.0, WorkspaceFailure::invalid(phase, "invalid cartesian path samples")));
        }
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(self.model, self.ws, self.cam, self.tcp_offset);
        let n = self.total_slots;
        let arm_dof = self.model.arm_dof().max(1);
        let mut budget = RtCertBudget::new(MAX_OFF_THREAD_CARTESIAN_CELLS.saturating_mul(n.saturating_mul(arm_dof).max(1)));
        let mut start_depths = vec![0.0f64; n];
        let mut min_depths = vec![0.0f64; n];
        let first = &samples[0][..dof];
        if let Some(m) = Self::valid_distinct_measured(measured, first) {
            self.eval_into_slice_rt(m, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
                .map_err(|f| (0.0, self.materialize_failure_rt(&f)))?;
            self.init_min_depths_slice(&bufs.scratch_c0, &mut start_depths);
            min_depths.copy_from_slice(&start_depths);
            let c_m = bufs.scratch_c0[..n].to_vec();
            self.certify_linear_step_rt(m, first, 0, &c_m, &mut min_depths, &mut budget, phase, &mut bufs)
                .map_err(|f| (0.0, self.materialize_failure_rt(&f)))?;
            bufs.scratch_c0[..n].copy_from_slice(&bufs.scratch_c1[..n]);
        } else {
            self.eval_into_slice_rt(first, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
                .map_err(|f| (0.0, self.materialize_failure_rt(&f)))?;
            self.init_min_depths_slice(&bufs.scratch_c0, &mut start_depths);
            min_depths.copy_from_slice(&start_depths);
        }
        let start_outside = Self::any_outside(&start_depths);
        let entry_min_depths = min_depths.clone();
        let mut req_entry_m = vec![0.0f64; n];
        let segs = samples.len() - 1;
        bufs.scratch_cand_min_d[..n].copy_from_slice(&min_depths[..n]);
        for seg in 0..segs {
            let a = &samples[seg][..dof];
            let b = &samples[seg + 1][..dof];
            let s_frac = (seg as f64 + 1.0) / segs as f64;
            self.eval_into_slice_rt(b, &mut bufs.scratch_c1, &mut bufs.world_caps, phase)
                .map_err(|f| (s_frac, self.materialize_failure_rt(&f)))?;
            if let Some((slot, depth, _min_d, allow)) = k::first_workspace_rejection_with_slot_tol(
                &bufs.scratch_c1[..n], &bufs.scratch_cand_min_d[..n], |s| self.slot_escape_tol(s),
            ) {
                let vf = WorkspaceFailureRt {
                    kind: WorkspaceFailureKindRt::ReturnCertificate {
                        witness: ReturnWitness {
                            kind: ReturnWitnessKind::Violation,
                            slot: slot.min(u16::MAX as usize) as u16,
                            segment: seg as u16,
                            u_lo: 1.0,
                            u_hi: 1.0,
                            depth_lo_m: depth.is_finite().then_some(depth),
                            depth_hi_m: depth.is_finite().then_some(depth),
                            allowance_m: allow.is_finite().then_some(allow),
                        },
                        clr: bufs.scratch_c1[slot],
                        start_outside,
                    },
                    phase,
                };
                return Err((s_frac, self.materialize_failure_rt(&vf)));
            }
            let curve = CurveRef::Linear { a, b, dof };
            if let Err(f) = self.certify_segment_bufs_with_req_rt(&curve, seg as u16, start_outside, &mut budget, phase, &mut bufs, Some(&mut req_entry_m), false) {
                return Err((s_frac, self.materialize_failure_rt(&f)));
            }
            bufs.scratch_c0[..n].copy_from_slice(&bufs.scratch_c1[..n]);
        }
        self.check_terminal_progress(&start_depths, &bufs.scratch_c0[..n], phase)
            .map_err(|f| (1.0, f))?;
        ReturnCertificate::from_entry_depths(
            CertCurveKind::Linear,
            workspace_revision,
            authority_epoch,
            dof as u8,
            &entry_min_depths,
            &req_entry_m,
            start_outside,
        )
        .map_err(|ovf_slot| {
            let slot = ovf_slot.min(n.saturating_sub(1));
            let d = entry_min_depths.get(slot).copied().unwrap_or(f64::NAN);
            let vf = WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::ReturnCertificate {
                    witness: ReturnWitness {
                        kind: ReturnWitnessKind::ReturnUnverified,
                        slot: slot.min(u16::MAX as usize) as u16,
                        segment: 0,
                        u_lo: 0.0,
                        u_hi: 0.0,
                        depth_lo_m: d.is_finite().then_some(d),
                        depth_hi_m: d.is_finite().then_some(d),
                        allowance_m: None,
                    },
                    clr: if d.is_finite() { -d } else { f64::NAN },
                    start_outside,
                },
                phase,
            };
            (0.0, self.materialize_failure_rt(&vf))
        })
    }

    /// Evaluates one pose into `bufs.scratch_c0` with zero heap allocations.
    pub fn eval_into_bufs_rt(
        &self,
        q: &[f32],
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), WorkspaceFailureRt> {
        self.eval_into_slice_rt(q, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
    }

    /// Runs the legacy inside-start adaptive linear sweep using preallocated scratch in `bufs`
    /// with zero heap allocations.
    #[allow(clippy::too_many_arguments)]
    pub fn sweep_linear_step_bufs_rt(
        &self,
        a: &[f32],
        b: &[f32],
        c_a: &[f64],
        min_depths: &mut [f64],
        remaining_budget: &mut usize,
        max_budget: usize,
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), WorkspaceFailureRt> {
        self.sweep_linear_step_rt(
            a,
            b,
            c_a,
            min_depths,
            remaining_budget,
            max_budget,
            phase,
            phase,
            &mut bufs.scratch_c1,
            &mut bufs.scratch_cm,
            &mut bufs.sweep_slab,
            &mut bufs.sweep_stack,
            &mut bufs.sweep_free,
            &mut bufs.geom_bounds,
            &mut bufs.world_caps,
        )
    }

    /// Zero-allocation install-time verification of the live `live_measured -> cmd_start` bridge
    /// against `cert`'s binding tuple (`curve`, `workspace_revision`, `authority_epoch`, `dof`)
    /// and entry slot history, followed by exact terminal progress check against `live_measured`
    /// vs `endpoint` (bounded by the live bridge cap in [`RtWorkspaceCaps`]).
    #[allow(clippy::too_many_arguments)]
    pub fn verify_live_bridge_for_certificate_rt(
        &self,
        cert: &ReturnCertificate,
        expected_curve: CertCurveKind,
        live_measured: &[f32],
        cmd_start: &[f32],
        endpoint: &[f32],
        workspace_revision: u64,
        authority_epoch: u64,
        expected_dof: usize,
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), BridgeVerifyErr> {
        self.verify_live_bridge_with_identity_rt(
            cert,
            CertIdentity {
                curve: expected_curve,
                workspace_revision,
                authority_epoch,
                stop_generation: cert.stop_generation,
                parent_id: cert.parent_id,
                child_seq: cert.child_seq,
                dof: expected_dof,
            },
            live_measured,
            cmd_start,
            endpoint,
            budget,
            phase,
            bufs,
        )
    }

    /// Full V1 install-time verification checking the complete identity tuple (`curve`,
    /// `workspace_revision`, `authority_epoch`, `stop_generation`, `parent_id`, `child_seq`, `dof`)
    /// and enforcing the live bridge cell cap from [`RtWorkspaceCaps`].
    #[allow(clippy::too_many_arguments)]
    pub fn verify_live_bridge_with_identity_rt(
        &self,
        cert: &ReturnCertificate,
        id: CertIdentity,
        live_measured: &[f32],
        cmd_start: &[f32],
        endpoint: &[f32],
        budget: &mut RtCertBudget,
        phase: &'static str,
        bufs: &mut EvalBufs,
    ) -> Result<(), BridgeVerifyErr> {
        let n = self.total_slots;
        let arm_dof = self.model.arm_dof().max(1);
        if cert.workspace_revision != id.workspace_revision
            || cert.authority_epoch != id.authority_epoch
            || cert.stop_generation != id.stop_generation
            || cert.parent_id != id.parent_id
            || cert.child_seq != id.child_seq
            || cert.curve != id.curve
            || usize::from(cert.dof) != id.dof
            || usize::from(cert.num_slots) != n
            || cert.intruding_overflow
        {
            return Err(BridgeVerifyErr::PlanStale);
        }
        if bufs.scratch_c0.len() < n || bufs.scratch_c1.len() < n
            || bufs.scratch_min_d.len() < n || bufs.scratch_cand_min_d.len() < n
        {
            return Err(BridgeVerifyErr::WorkspaceViolation(WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::Invalid("bridge RT scratch undersized"),
                phase,
            }));
        }
        // A same-pose bridge costs zero cells. Charge the first distinct bridge cell before FK.
        let distinct_bridge = Self::valid_distinct_measured(Some(live_measured), cmd_start).is_some();
        let max_bridge_cells = RtWorkspaceCaps::bridge_cells_for_slots(n);
        let cell_cost = n.saturating_mul(arm_dof);
        let mut bridge_bud = RtCertBudget::new(
            budget.remaining_work.min(max_bridge_cells.saturating_mul(cell_cost)),
        );
        if distinct_bridge && n > 0 && !bridge_bud.charge_cell(n, arm_dof) {
            return Err(BridgeVerifyErr::PlanStale);
        }
        // 1. Evaluate live_measured -> start_depths in scratch_min_d.
        let res = (|| {
            self.eval_into_slice_rt(live_measured, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)
                .map_err(BridgeVerifyErr::WorkspaceViolation)?;
            self.init_min_depths_slice(&bufs.scratch_c0, &mut bufs.scratch_min_d);
            bufs.scratch_cand_min_d[..n].copy_from_slice(&bufs.scratch_min_d[..n]);

            // 2. Recheck exact 1.6.1 terminal progress against live measured start FIRST so an endpoint
            //    that now violates or makes no progress from live_measured always fails with WORKSPACE_VIOLATION
            //    and its exact witness (not PLAN_STALE).
            self.eval_into_slice_rt(endpoint, &mut bufs.scratch_c1, &mut bufs.world_caps, phase)
                .map_err(BridgeVerifyErr::WorkspaceViolation)?;
            self.check_terminal_progress_rt(&bufs.scratch_min_d, &bufs.scratch_c1, phase)
                .map_err(BridgeVerifyErr::WorkspaceViolation)?;

            // 3. If live_measured differs from cmd_start, certify the live bridge within max_bridge_cells.
            if distinct_bridge {
                let dof = live_measured.len().min(cmd_start.len()).min(MAX_CHAIN_JOINTS);
                self.eval_into_slice_rt(cmd_start, &mut bufs.scratch_c1, &mut bufs.world_caps, phase)
                    .map_err(BridgeVerifyErr::WorkspaceViolation)?;
                if k::first_workspace_rejection_with_slot_tol(
                    &bufs.scratch_c1[..n], &bufs.scratch_cand_min_d[..n], |s| self.slot_escape_tol(s),
                ).is_some() {
                    return Err(BridgeVerifyErr::PlanStale);
                }
                let curve = CurveRef::Linear { a: live_measured, b: cmd_start, dof };
                if self.certify_segment_bufs_rt(&curve, 0, &mut bridge_bud, phase, bufs, n > 0).is_err() {
                    return Err(BridgeVerifyErr::PlanStale);
                }
            }

            // 4. Require resulting slot history `m_live` to satisfy `cert`'s sparse entry assumptions.
            let n_intr = usize::from(cert.num_intruding);
            if n_intr > MAX_CERT_INTRUDING_SLOTS {
                return Err(BridgeVerifyErr::PlanStale);
            }
            let intr = &cert.intruding_slots[..n_intr];
            let mut cursor = 0usize;
            for s in 0..n {
                let m_live = bufs.scratch_cand_min_d[s];
                if !m_live.is_finite() {
                    return Err(BridgeVerifyErr::PlanStale);
                }
                if cursor < n_intr && usize::from(intr[cursor].0) == s {
                    let req = f64::from(intr[cursor].1);
                    cursor += 1;
                    if !req.is_finite() || m_live <= k::WORKSPACE_EPS || m_live < req {
                        return Err(BridgeVerifyErr::PlanStale);
                    }
                } else if m_live > k::WORKSPACE_EPS {
                    return Err(BridgeVerifyErr::PlanStale);
                }
            }
            if cursor != n_intr {
                return Err(BridgeVerifyErr::PlanStale);
            }
            Ok(())
        })();
        if bridge_bud.cells_used > 0 {
            budget.remaining_work = budget.remaining_work.saturating_sub(bridge_bud.cells_used.saturating_mul(cell_cost));
            budget.cells_used = budget.cells_used.saturating_add(bridge_bud.cells_used);
        }
        res
    }

    /// Hydrates a [`WorkspaceFailureRt`] (including `ReturnCertificate`) into an owned
    /// [`WorkspaceFailure`] off the RT thread, preserving structured [`ReturnWitness`].
    pub fn materialize_failure_rt(&self, f: &WorkspaceFailureRt) -> WorkspaceFailure {
        match f.kind {
            WorkspaceFailureKindRt::ReturnCertificate { witness, clr, start_outside } => {
                let slot = usize::from(witness.slot).min(self.total_slots.saturating_sub(1));
                let depth = witness.depth_hi_m.unwrap_or((-clr).max(0.0));
                if witness.kind == ReturnWitnessKind::Violation {
                    let prev_d = witness.allowance_m
                        .map(|a| (a - self.slot_escape_tol(slot)).max(0.0))
                        .unwrap_or(0.0);
                    let mut wf = self.describe_failure_inner(slot, clr, depth, prev_d, f.phase, start_outside, false);
                    let between_knots = witness.u_lo > 0.0 && witness.u_hi < 1.0;
                    if start_outside || between_knots {
                        wf.return_witness = Some(witness);
                    }
                    return wf;
                }
                let (point, cid, limit, gid, _, value, bound) = self.slot_meta_bounded(slot, clr, depth);
                let reason = format_return_witness_reason(cid.as_str(), gid.as_str(), &witness, start_outside);
                WorkspaceFailure {
                    point,
                    limit: limit.as_str().to_string(),
                    value,
                    bound,
                    detail: Box::new(k::WorkspaceViolationDetail {
                        constraint_id: Some(cid.as_str().to_string()),
                        geometry_id: Some(gid.as_str().to_string()),
                        violation_phase: Some(f.phase.to_string()),
                        reason: Some(reason),
                    }),
                    return_witness: Some(witness),
                }
            }
            WorkspaceFailureKindRt::Constraint { slot, clr, depth, min_d, start_outside, conservative_bound } => {
                let mut wf = self.describe_failure_inner(slot, clr, depth, min_d, f.phase, start_outside, conservative_bound);
                if start_outside || conservative_bound {
                    wf.return_witness = Some(ReturnWitness {
                        kind: if conservative_bound { ReturnWitnessKind::ReturnUnverified } else { ReturnWitnessKind::Violation },
                        slot: slot.min(u16::MAX as usize) as u16,
                        segment: 0,
                        u_lo: 0.0,
                        u_hi: 1.0,
                        depth_lo_m: Some(depth),
                        depth_hi_m: Some(depth),
                        allowance_m: Some(if min_d <= k::WORKSPACE_EPS { k::WORKSPACE_EPS } else { min_d + self.slot_escape_tol(slot) }),
                    });
                }
                wf
            }
            WorkspaceFailureKindRt::TerminalNoProgress { slot, clr, depth, start_depth } => {
                let mut wf = self.describe_failure_inner(slot, clr, depth, start_depth, f.phase, true, false);
                wf.return_witness = Some(ReturnWitness {
                    kind: ReturnWitnessKind::Violation,
                    slot: slot.min(u16::MAX as usize) as u16,
                    segment: 0,
                    u_lo: 1.0,
                    u_hi: 1.0,
                    depth_lo_m: Some(depth),
                    depth_hi_m: Some(depth),
                    allowance_m: Some(start_depth),
                });
                wf
            }
            WorkspaceFailureKindRt::BudgetExceeded { max_budget, slot, start_outside } => {
                let mut wf = self.budget_failure(max_budget, f.phase, slot, start_outside);
                wf.return_witness = Some(ReturnWitness {
                    kind: ReturnWitnessKind::ReturnUnverified,
                    slot: slot.unwrap_or(0).min(u16::MAX as usize) as u16,
                    segment: 0,
                    u_lo: 0.0,
                    u_hi: 1.0,
                    depth_lo_m: None,
                    depth_hi_m: None,
                    allowance_m: None,
                });
                wf
            }
            WorkspaceFailureKindRt::Invalid(msg) => WorkspaceFailure::invalid(f.phase, msg),
            WorkspaceFailureKindRt::UnknownCapsule(ci) => {
                let (id, fr) = self.ws.link_capsules.get(ci).map_or(("?", "?"), |c| (c.id.as_str(), c.frame.as_str()));
                WorkspaceFailure::invalid(f.phase, format!("unknown frame '{fr}' for capsule '{id}'"))
            }
            WorkspaceFailureKindRt::InvalidSelfPair(pi) => {
                let msg = self.ws.self_collision_pairs.get(pi).map_or_else(
                    || "invalid self-collision pair".to_string(),
                    |[a, b]| format!("unknown or invalid self_collision pair ['{a}', '{b}']"),
                );
                WorkspaceFailure::invalid(f.phase, msg)
            }
        }
    }
    /// Writes the canonical refusal text for `failure` into `w` with zero heap allocations.
    pub fn write_failure_rt(&self, w: &mut impl core::fmt::Write, failure: &WorkspaceFailureRt) {
        match failure.kind {
            WorkspaceFailureKindRt::Invalid(msg) => {
                WorkspaceFailure::write_witness(w, super::WorkspaceWitness::Invalid { reason: msg });
            }
            WorkspaceFailureKindRt::UnknownCapsule(ci) => {
                let (id, fr) = self.ws.link_capsules.get(ci).map_or(("?", "?"), |c| (c.id.as_str(), c.frame.as_str()));
                let _ = write!(w, "unknown frame '{fr}' for capsule '{id}'");
            }
            WorkspaceFailureKindRt::InvalidSelfPair(pi) => {
                if let Some([a, b]) = self.ws.self_collision_pairs.get(pi) {
                    let _ = write!(w, "unknown or invalid self_collision pair ['{a}', '{b}']");
                } else {
                    let _ = w.write_str("invalid self-collision pair");
                }
            }
            WorkspaceFailureKindRt::BudgetExceeded { max_budget, slot, start_outside } => {
                let meta = slot.map(|s| self.slot_meta_bounded(s, 0.0, 0.0));
                let (cid, gid, ko) = (meta.as_ref().map(|m| m.1.as_str()), meta.as_ref().map(|m| m.3.as_str()), meta.as_ref().and_then(|m| m.4));
                WorkspaceFailure::write_witness(w, super::WorkspaceWitness::SweepBudget { max_budget, blocking_cid: cid, blocking_gid: gid, keepout_name: ko, start_outside });
            }
            WorkspaceFailureKindRt::Constraint { slot, clr, depth, min_d, start_outside, conservative_bound } => {
                let (_, cid, limit, gid, _, value, bound) = self.slot_meta_bounded(slot, clr, depth);
                WorkspaceFailure::write_witness(w, super::WorkspaceWitness::Constraint {
                    cid: cid.as_str(), gid: gid.as_str(), limit: limit.as_str(), value, bound, prev_depth: min_d, depth, start_outside, conservative_bound,
                });
            }
            WorkspaceFailureKindRt::TerminalNoProgress { slot, clr, depth, start_depth } => {
                let (_, cid, limit, gid, _, value, bound) = self.slot_meta_bounded(slot, clr, depth);
                if crate::workspace_msg::write_self_collision_recovery(w, cid.as_str(), true) {
                    return;
                }
                let _ = write!(
                    w, "{} ({}) remains {:.3} m beyond {} ({} {:.3} m, limit {:.3} m; start depth {:.3} m, end depth {:.3} m; move makes no net return toward the workspace)",
                    super::workspace_geometry_part(gid.as_str()), gid.as_str(), depth, limit.as_str(), cid.as_str(), value, bound, start_depth, depth,
                );
            }
            WorkspaceFailureKindRt::ReturnCertificate { witness, clr, start_outside } => {
                let slot = usize::from(witness.slot).min(self.total_slots.saturating_sub(1));
                let depth = witness.depth_hi_m.unwrap_or((-clr).max(0.0));
                let (_, cid, limit, gid, _, value, bound) = self.slot_meta_bounded(slot, clr, depth);
                if witness.kind == ReturnWitnessKind::Violation {
                    let prev_d = witness.allowance_m.map(|a| (a - self.slot_escape_tol(slot)).max(0.0)).unwrap_or(0.0);
                    WorkspaceFailure::write_witness(w, super::WorkspaceWitness::Constraint {
                        cid: cid.as_str(), gid: gid.as_str(), limit: limit.as_str(), value, bound,
                        prev_depth: prev_d, depth, start_outside, conservative_bound: false,
                    });
                } else {
                    write_return_witness_reason_rt(w, cid.as_str(), gid.as_str(), &witness);
                }
            }
        }
    }

    /// Formats a [`WorkspaceFailureRt`] into preallocated [`k::WorkspaceViolationDetail`] string
    /// buffers without heap allocation.
    pub fn write_failure_detail_rt(&self, failure: &WorkspaceFailureRt, dst: &mut k::WorkspaceViolationDetail) {
        use core::fmt::Write as _;
        super::write_opt_str_rt(&mut dst.violation_phase, |w| { let _ = w.write_str(failure.phase); });
        match failure.kind {
            WorkspaceFailureKindRt::Invalid(_) | WorkspaceFailureKindRt::InvalidSelfPair(_) => {
                super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str("invalid"); });
                super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = w.write_str("end_origin"); });
            }
            WorkspaceFailureKindRt::UnknownCapsule(ci) => {
                let id = self.ws.link_capsules.get(ci).map_or("?", |c| c.id.as_str());
                super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str("invalid"); });
                super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = write!(w, "capsule:{id}"); });
            }
            WorkspaceFailureKindRt::BudgetExceeded { slot, .. } => {
                let meta = slot.map(|s| self.slot_meta_bounded(s, 0.0, 0.0));
                let gid = meta.as_ref().map_or("end_origin", |m| m.3.as_str());
                super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str("sweep_budget"); });
                super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = w.write_str(gid); });
            }
            WorkspaceFailureKindRt::Constraint { slot, clr, depth, .. }
            | WorkspaceFailureKindRt::TerminalNoProgress { slot, clr, depth, .. } => {
                let (_, cid, _, gid, _, _, _) = self.slot_meta_bounded(slot, clr, depth);
                super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str(cid.as_str()); });
                super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = w.write_str(gid.as_str()); });
            }
            WorkspaceFailureKindRt::ReturnCertificate { witness, clr, .. } => {
                let slot = usize::from(witness.slot).min(self.total_slots.saturating_sub(1));
                let depth = witness.depth_hi_m.unwrap_or((-clr).max(0.0));
                let (_, cid, _, gid, _, _, _) = self.slot_meta_bounded(slot, clr, depth);
                super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str(cid.as_str()); });
                super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = w.write_str(gid.as_str()); });
            }
        }
        super::write_opt_str_rt(&mut dst.reason, |w| self.write_failure_rt(w, failure));
    }

    /// Zero-allocation RT detail fallback when `EvalBufs` cannot construct an evaluator on RT.
    pub fn write_failure_detail_without_eval_rt(failure: &WorkspaceFailureRt, dst: &mut k::WorkspaceViolationDetail) {
        use core::fmt::Write as _;
        let msg = match failure.kind {
            WorkspaceFailureKindRt::Invalid(s) => s,
            _ => "workspace scratch undersized",
        };
        super::write_opt_str_rt(&mut dst.violation_phase, |w| { let _ = w.write_str(failure.phase); });
        super::write_opt_str_rt(&mut dst.constraint_id, |w| { let _ = w.write_str("invalid"); });
        super::write_opt_str_rt(&mut dst.geometry_id, |w| { let _ = w.write_str("end_origin"); });
        super::write_opt_str_rt(&mut dst.reason, |w| { let _ = w.write_str(msg); });
    }
}

pub(crate) fn format_return_witness_reason(
    cid: &str,
    gid: &str,
    w: &ReturnWitness,
    _start_outside: bool,
) -> String {
    let mut out = String::new();
    write_return_witness_reason_rt(&mut out, cid, gid, w);
    out
}

pub(crate) fn write_return_witness_reason_rt(
    w: &mut impl core::fmt::Write,
    cid: &str,
    gid: &str,
    rw: &ReturnWitness,
) {
    // An elevated allowance means this pair was already intruding. An unresolved
    // cell at the start can also block a return before overlap can be verified.
    let at_start = rw.segment == 0 && rw.u_lo == 0.0;
    let intruding = rw.allowance_m.is_some_and(|allow| allow > k::WORKSPACE_EPS);
    if (intruding || (at_start && rw.kind == ReturnWitnessKind::ReturnUnverified))
        && cid.starts_with("self_collision:")
    {
        if rw.kind == ReturnWitnessKind::ReturnUnverified {
            // The Cartesian planner recognizes this prefix when hydrating witnesses.
            let _ = w.write_str("return path unverified. ");
        }
        crate::workspace_msg::write_self_collision_recovery(w, cid, intruding);
        return;
    }
    match rw.kind {
        ReturnWitnessKind::ReturnUnverified => {
            let _ = write!(w, "return path unverified near ");
            if let Some(name) = cid.strip_prefix("keepout:") {
                let _ = write!(w, "keepout '{name}'");
            } else {
                let _ = write!(w, "{cid}");
            }
            let _ = write!(w, " on {gid} (seg {} u=[{:.3},{:.3}])", rw.segment, rw.u_lo, rw.u_hi);
        }
        ReturnWitnessKind::Violation => {
            let depth = rw.depth_hi_m.unwrap_or(0.0);
            let allow = rw.allowance_m.unwrap_or(k::WORKSPACE_EPS);
            let _ = write!(w, "{gid} violates ");
            if let Some(name) = cid.strip_prefix("keepout:") {
                let _ = write!(w, "keepout '{name}'");
            } else {
                let _ = write!(w, "{cid}");
            }
            let _ = write!(
                w,
                " (depth {depth:.4} m exceeds allowance {allow:.4} m at seg {} u=[{:.3},{:.3}])",
                rw.segment, rw.u_lo, rw.u_hi
            );
        }
    }
}

/// Constructs an [`ArmError::Detailed`] (HTTP 422, code `WORKSPACE_VIOLATION`) carrying hydrated
/// constraint/geometry IDs, structured `witness`, `return_unverified`, and optional `advice`.
#[cfg(not(target_arch = "wasm32"))]
pub fn workspace_failure_to_detailed_arm_error(
    f: &WorkspaceFailure,
    advice: Option<&ReturnAdvice>,
) -> crate::ArmError {
    workspace_failure_to_detailed_arm_error_with_s(f, None, advice)
}

/// Like [`workspace_failure_to_detailed_arm_error`], optionally formatting the top-level `message`
/// with a Cartesian path progress `s` (`Path leaves the safe workspace at s=...: {reason}`).
#[cfg(not(target_arch = "wasm32"))]
pub fn workspace_failure_to_detailed_arm_error_with_s(
    f: &WorkspaceFailure,
    path_s: Option<f64>,
    advice: Option<&ReturnAdvice>,
) -> crate::ArmError {
    let mut map = serde_json::Map::new();
    if let Some(c) = &f.detail.constraint_id {
        map.insert("constraint_id".into(), serde_json::json!(c));
    }
    if let Some(g) = &f.detail.geometry_id {
        map.insert("geometry_id".into(), serde_json::json!(g));
    }
    if let Some(p) = &f.detail.violation_phase {
        map.insert("violation_phase".into(), serde_json::json!(p));
    }
    let reason = f.detail.reason.clone().unwrap_or_else(|| {
        WorkspaceFailure::format_error_message(None, f.point, &f.limit, f.value, f.bound, &f.detail)
    });
    map.insert("reason".into(), serde_json::json!(&reason));
    let is_unverified = f.return_witness.is_some_and(|w| w.kind == ReturnWitnessKind::ReturnUnverified);
    let message = match path_s {
        Some(s) if !is_unverified => {
            WorkspaceFailure::format_error_message(Some(s), f.point, &f.limit, f.value, f.bound, &f.detail)
        }
        _ => reason,
    };
    if let Some(w) = f.return_witness {
        if w.kind == ReturnWitnessKind::ReturnUnverified {
            map.insert("return_unverified".into(), serde_json::json!(true));
        }
        map.insert("witness".into(), serde_json::json!(w));
    }
    if let Some(adv) = advice {
        map.insert("advice".into(), serde_json::json!(adv));
    }
    crate::ArmError::Detailed {
        status: 422,
        code: "WORKSPACE_VIOLATION".into(),
        message,
        details: Box::new(serde_json::Value::Object(map)),
    }
}
