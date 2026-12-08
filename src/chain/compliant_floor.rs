//! Per-point floor allowance for a certified vertical suction child. The evaluator keeps
//! the original geometry/slot order; rigid points, camera, capsules and other constraints
//! retain their original bounds. This is never a global workspace-policy relaxation.

use super::WorkspaceEvaluator;

#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndPointFloorAllowance {
    points: [[f64; 3]; 3],
    overtravel_m: f64,
}

impl EndPointFloorAllowance {
    #[doc(hidden)]
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub fn new(points: [[f64; 3]; 3], overtravel_m: f64) -> Option<Self> {
        (overtravel_m.is_finite()
            && (0.0..=0.020).contains(&overtravel_m)
            && points.iter().flatten().all(|v| v.is_finite()))
        .then_some(Self {
            points,
            overtravel_m,
        })
    }
}

impl WorkspaceEvaluator<'_> {
    #[doc(hidden)]
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub fn with_end_point_floor_allowance(
        mut self,
        allowance: Option<EndPointFloorAllowance>,
    ) -> Self {
        self.end_point_floor_allowance = allowance;
        self
    }

    pub(super) fn floor_for_geom(&self, gi: usize) -> f64 {
        // Only explicit end-link check points may be compliant. Never the origin,
        // implicit camera point or any capsule, even if their coordinates coincide.
        if gi > 0 && gi <= self.ws.check_points_end_m.len() {
            if let Some(a) = self.end_point_floor_allowance {
                let p = self.end_locals[gi];
                if p.iter().any(|v| v.abs() > 1e-6)
                    && a.points
                        .iter()
                        .any(|q| p.iter().zip(q).all(|(v, w)| (v - w).abs() <= 1e-5))
                {
                    return self.floor - a.overtravel_m;
                }
            }
        }
        self.floor
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chain::{ArmModel, EvalBufs};
    use crate::model::{CameraMount, WorkspacePolicy};

    #[test]
    fn allowance_preserves_slots_and_all_rigid_bounds() {
        let lip = [0.105, 0.0, 0.0];
        let mut ws = WorkspacePolicy::rebot_dm();
        ws.check_points_end_m = vec![[0.105, 0.0, 0.0], [0.065, 0.0, 0.0]];
        // The implicit camera at the same coordinates remains rigid.
        let cam = CameraMount {
            offset_m: Some([0.105, 0.0, 0.0]),
            ..Default::default()
        };
        let allowance = EndPointFloorAllowance::new([lip; 3], 0.005).unwrap();
        let strict = WorkspaceEvaluator::new_with_tcp(&ArmModel::REBOT_DEV_ARM, &ws, &cam, lip);
        let compliant = WorkspaceEvaluator::new_with_tcp(&ArmModel::REBOT_DEV_ARM, &ws, &cam, lip)
            .with_end_point_floor_allowance(Some(allowance));
        assert_eq!(strict.total_slots, compliant.total_slots);
        let q = [0.0f32; 7];
        let mut a = strict.alloc_buf();
        let mut b = compliant.alloc_buf();
        strict.eval_into(&q, &mut a, "test").unwrap();
        compliant.eval_into(&q, &mut b, "test").unwrap();
        for (i, (&v, &w)) in a.as_slice().iter().zip(b.as_slice()).enumerate() {
            let delta = if i == strict.slots_per_geom {
                0.005
            } else {
                0.0
            };
            if v.is_finite() {
                assert!((w - v - delta).abs() < 1e-8, "slot {i}");
            } else {
                assert_eq!(v, w);
            }
        }
        // The bounded RT evaluator must apply precisely the same per-point bounds.
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&ArmModel::REBOT_DEV_ARM, &ws, &cam, lip);
        let mut rt = vec![0.0; compliant.total_slots];
        compliant
            .eval_into_slice_rt(&q, &mut rt, &mut bufs.world_caps, "test")
            .unwrap();
        assert_eq!(rt, b.as_slice());
    }
}
