use serde::{Deserialize, Serialize};

use super::ActionStatus;

/// `ActionStatus::policy_stats`: inferences done (`steps`), steps whose inference + commit
/// took longer than the period (`overruns`), periods without a committed target because the
/// previous inference had not finished (`skipped`), inference time over the last 256 steps,
/// and the run's period.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PolicyStats {
    pub steps: u64,
    pub overruns: u64,
    pub skipped: u64,
    pub infer_us: PolicyInferUs,
    pub period_us: u64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub residual_enabled: bool,
}

/// Inference time percentiles in microseconds.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PolicyInferUs {
    pub p50: u64,
    pub p99: u64,
    pub max: u64,
}

/// `ActionStatus::label_flip`: grasp tracking frames whose detection of the target carried
/// another label than the request's (`count`), and the last such label (`label`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct LabelFlip {
    pub count: u32,
    pub label: String,
}

/// Execution diagnostics for one sub-motion in a macro action (grasp, place).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MacroMotionDiag {
    pub phase: String,
    pub ms: u32,
    pub track_mm: f32,
    pub track_deg: f32,
    pub goal_mm: f32,
    pub goal_deg: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact: Option<bool>,
}

/// For a standalone joint move, store the planner's approach result in the owner and publish it
/// without allocating. The observation and terminal readers expand it into the wire fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(clippy::large_enum_variant)]
pub enum InlinePoseApproach {
    #[cfg(not(target_arch = "wasm32"))]
    SameSide { signs: [i8; crate::rt_core::mailbox::MAX_DOF], len: u8 },
    #[cfg(not(target_arch = "wasm32"))]
    Direct { reason: Option<crate::safety::BoundedText<256>> },
}

#[cfg(not(target_arch = "wasm32"))]
impl InlinePoseApproach {
    pub(crate) fn from_outcome(outcome: &crate::backlash::Outcome) -> Option<Self> {
        match outcome.approach.as_deref()? {
            "direct" => Some(Self::Direct {
                reason: outcome.reason.as_deref().map(crate::safety::BoundedText::new),
            }),
            "same_side" => {
                let source = outcome.signs.as_deref().unwrap_or_default();
                let mut signs = [0; crate::rt_core::mailbox::MAX_DOF];
                let len = source.len().min(signs.len());
                signs[..len].copy_from_slice(&source[..len]);
                Some(Self::SameSide { signs, len: len as u8 })
            }
            _ => None,
        }
    }

    pub(crate) fn attach(action: &mut super::ActionStatus) {
        if let Some(approach) = action.rt_pose_approach.take() {
            match approach {
                Self::SameSide { signs, len } => {
                    action.approach = Some("same_side".into());
                    action.approach_signs = Some(signs[..usize::from(len).min(signs.len())].to_vec());
                }
                Self::Direct { reason } => {
                    action.approach = Some("direct".into());
                    action.approach_reason = reason.map(|text| text.to_string());
                }
            }
        }
    }
}

/// Macro request fields copied on the executor and expanded only on the observation consumer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[doc(hidden)]
pub struct InlineMacroMetadata {
    pub(crate) task: Option<crate::model::HolderLabel>,
    pub(crate) orientation_levelled: bool,
}

#[cfg(not(target_arch = "wasm32"))]
impl InlineMacroMetadata {
    pub(crate) fn attach(action: &mut super::ActionStatus) {
        let metadata = std::mem::take(&mut action.rt_macro_metadata);
        if let Some(task) = metadata.task {
            action.task.get_or_insert_with(|| task.as_str().to_owned());
        }
        if metadata.orientation_levelled {
            action.orientation.get_or_insert_with(|| "levelled".into());
        }
    }
}

crate::fieldwise_clone!(ActionStatus {
    id, kind, tag, state, code, message, progress, started_at, finished_at, holding,
    gripper_gap_rad, settled, task, phase, iteration, error_px, final_offset_px, acquire_height_m, label_flip, width_source,
    power_scale, episode, t_s, sequence_id, step_index, step_type, repeat_index, repeats,
    failed_step, episodes, align, align_turn_rad, tool_tilt_deg, angle_spread_deg, orientation,
    grasp_width_m, height_source, height_reason, object_height_m, height_estimates, yaw_estimates,
    width_estimates, close_height_m, probe_dz_m, depth_anchor, object_depth_m, object_length_m,
    jaw_clear, border, border_shift_px, probe_mode, lateral_baseline_m, lateral_baseline_err_mm,
    recentre, recentre_iterations, descend_peak_residual_nm, descend_peak_tracking_rad,
    descend_contact, descend_contact_height_m, post_lift, pre_open, pre_open_m, held_width_m,
    stop_rad, offset_rad, pass, approach, approach_reason, approach_signs, approach_flipped,
    rt_pose_approach, rt_macro_metadata, phase_ms, motions, constraint_id, geometry_id,
    violation_phase, reason, durability_confirmed, durability_warning, policy_stats, measurement,
    evidence_from, multiview_fallback_reason,
});

impl ActionStatus {
    /// Zero-allocation empty shell used to place a preallocated string spare into
    /// `ActionStatus::message` before `clone_from` on `armd-control`.
    pub(crate) fn blank() -> Self {
        Self {
            id: 0, kind: crate::model::HolderLabel::new(""), tag: None,
            state: crate::model::HolderLabel::new(""), code: None, message: None, progress: 0.0,
            started_at: 0.0, finished_at: None, holding: None, gripper_gap_rad: None, settled: None,
            task: None, phase: None, iteration: None, error_px: None, final_offset_px: None, acquire_height_m: None, label_flip: None, width_source: None,
            episode: None, t_s: None, power_scale: None,
            sequence_id: None, step_index: None, step_type: None, repeat_index: None, repeats: None, failed_step: None, episodes: Vec::new(),
            align: None, align_turn_rad: None, tool_tilt_deg: None, angle_spread_deg: None, orientation: None, grasp_width_m: None, height_source: None, height_reason: None, object_height_m: None, close_height_m: None, probe_dz_m: None, depth_anchor: None, object_depth_m: None, object_length_m: None, jaw_clear: None, border: None, border_shift_px: None, probe_mode: None, lateral_baseline_m: None, lateral_baseline_err_mm: None, height_estimates: Vec::new(), yaw_estimates: Vec::new(), width_estimates: Vec::new(),
            recentre: None, recentre_iterations: None, descend_peak_residual_nm: None, descend_peak_tracking_rad: None,
            descend_contact: None, descend_contact_height_m: None, post_lift: None,
            pre_open: None, pre_open_m: None, held_width_m: None,
            stop_rad: None, offset_rad: None, pass: None,
            approach: None, approach_reason: None, approach_signs: None, approach_flipped: None, rt_pose_approach: None,
            rt_macro_metadata: InlineMacroMetadata::default(),
            phase_ms: std::collections::BTreeMap::new(), motions: Vec::new(),
            constraint_id: None, geometry_id: None, violation_phase: None, reason: None,
            durability_confirmed: None, durability_warning: None, policy_stats: None, measurement: None,
            evidence_from: None, multiview_fallback_reason: None,
        }
    }
}
