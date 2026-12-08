//! Immutable policy package snapshot, release digest, strict manifest parsing,
//! and ONNX external-tensor-data rejection.


use std::path::PathBuf;

use super::mlp;
use super::PolicyError;

mod onnx;
mod parse;
mod residual;
mod snapshot;

pub use onnx::{
    onnx_resource_budget, reject_external_onnx_data, OnnxBudget, MAX_ONNX_ACTIVATION_ELEMENTS,
    MAX_ONNX_NODES, MAX_ONNX_PARAM_ELEMENTS,
};
pub use parse::{validate_chunking_horizon, validate_chunking_spec};
pub use residual::{
    is_rmlp_path, validate_residual_contract, ResidualActionNorm, ResidualPolicySpec,
};
pub use snapshot::{compute_release_digest, compute_residual_release_digest};

pub const POLICY_FORMAT_V1: &str = "rebot-onnx-policy/v1";
pub const MAX_POLICY_JSON_BYTES: usize = 4 * 1024 * 1024;
/// Largest model file in a policy package. The largest RMLP the MLP backend accepts
/// (MAX_PARAMS = 2M f32 = 8.0 MB) fits; loading needs about twice the file in memory (file
/// bytes + weights), well inside the ~130 MB the SG2002 has free next to armd and
/// rebot-vision. ONNX models share the limit and the node / parameter budget in
/// `onnx_resource_budget`.
pub const MAX_MODEL_BYTES: usize = 8 * 1024 * 1024 + 4096;
pub const MAX_VISION_STALENESS_MS: u64 = 500;
pub const MAX_VIDEO_WINDOW_SPAN_MS: u64 = 2000;
pub const MAX_POLICY_INPUT_WIDTH: usize = 1024;
pub const MAX_CHUNK_SIZE: usize = 128;
/// Maximum accepted value of `chunking.temporal_ensemble_k` (`0.0..=100.0`, finite as `f32`).
pub const MAX_TEMPORAL_ENSEMBLE_K: f32 = 100.0;
/// Maximum open-loop action-chunk horizon `replan_every * (1000 / fps)` in milliseconds.
pub const MAX_OPEN_LOOP_HORIZON_MS: f64 = 1000.0;
pub const DEFAULT_VISION_MIN_SCORE: f32 = 0.3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VisionSourceKind {
    Detector,
    VideoEmbedding,
}

impl VisionSourceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Detector => "detector",
            Self::VideoEmbedding => "video_embedding",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VisionLayout {
    Top1BoxNormV1,
    EmbeddingV1,
}

impl VisionLayout {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Top1BoxNormV1 => "top1_box_norm_v1",
            Self::EmbeddingV1 => "embedding_v1",
        }
    }

    pub fn feature_dim(self) -> usize {
        match self {
            Self::Top1BoxNormV1 => 6,
            Self::EmbeddingV1 => 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VisionTargetLostPolicy {
    ZeroFeatures,
    Hold,
    Stop,
}

impl VisionTargetLostPolicy {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ZeroFeatures => "zero_features",
            Self::Hold => "hold",
            Self::Stop => "stop",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VisionStalePolicy {
    Hold,
    Stop,
}

impl VisionStalePolicy {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Hold => "hold",
            Self::Stop => "stop",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct VisionFeatureSpec {
    pub source: VisionSourceKind,
    pub layout: VisionLayout,
    pub target_label: Option<String>,
    pub min_score: f32,
    pub max_staleness_ms: u64,
    pub max_sync_skew_ms: u64,
    pub on_target_lost: VisionTargetLostPolicy,
    pub on_stale: VisionStalePolicy,
    pub require_model_generation: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EmbeddingNorm {
    pub mean: Vec<f32>,
    pub std: Vec<f32>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VideoEmbeddingSpec {
    pub embedding_dim: usize,
    pub history_len: usize,
    pub max_staleness_ms: u64,
    pub max_window_span_ms: u64,
    pub fps_staleness_budget_ms: Option<u64>,
    pub encoder_artifact_sha256: String,
    pub preprocess_config_sha256: String,
    pub embedding_norm: Option<EmbeddingNorm>,
    pub on_stale: VisionStalePolicy,
}

impl VideoEmbeddingSpec {
    pub fn feature_dim(&self) -> usize {
        self.embedding_dim.saturating_mul(self.history_len)
    }

    pub fn effective_staleness_ms(&self) -> u64 {
        match self.fps_staleness_budget_ms {
            Some(budget) => self.max_staleness_ms.min(budget).min(MAX_VISION_STALENESS_MS),
            None => self.max_staleness_ms.min(MAX_VISION_STALENESS_MS),
        }
    }

    /// Effective newest-frame freshness limit bounded by `fps_staleness_budget_ms` or
    /// the runner's control-loop period budget (`2000.0 / runner_fps`, clamped to `50..=500 ms`),
    /// capped at `MAX_VISION_STALENESS_MS` (500 ms).
    pub fn effective_staleness_ms_for_fps(&self, runner_fps: f64) -> u64 {
        let budget = match self.fps_staleness_budget_ms {
            Some(b) => b,
            None => {
                if runner_fps.is_finite() && runner_fps > 0.0 {
                    ((2000.0 / runner_fps).round() as u64).clamp(50, MAX_VISION_STALENESS_MS)
                } else {
                    MAX_VISION_STALENESS_MS
                }
            }
        };
        self.max_staleness_ms.min(budget).min(MAX_VISION_STALENESS_MS)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnitMode {
    Rad,
    So101Norm,
}

impl UnitMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Rad => "rad",
            Self::So101Norm => "so101_norm",
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct NormalizationStats {
    pub state_mean: Option<Vec<f32>>,
    pub state_std: Option<Vec<f32>>,
    pub action_mean: Option<Vec<f32>>,
    pub action_std: Option<Vec<f32>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChunkingSpec {
    pub chunk_size: usize,
    pub replan_every: usize,
    pub temporal_ensemble_k: Option<f32>,
}

impl Default for ChunkingSpec {
    fn default() -> Self {
        Self {
            chunk_size: 1,
            replan_every: 1,
            temporal_ensemble_k: None,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct StrictPolicyContract {
    pub format: String,
    pub name: String,
    pub robot: Option<String>,
    pub model_file: String,
    pub unit_mode: UnitMode,
    pub action_dim: usize,
    pub action_space: String,
    pub joint_names: Vec<String>,
    pub normalization: NormalizationStats,
    pub fps: Option<f64>,
    pub max_step_rad: Option<f32>,
    pub max_first_step_rad: Option<f32>,
    pub vision: Option<VisionFeatureSpec>,
    pub video_embedding: Option<VideoEmbeddingSpec>,
    pub chunking: ChunkingSpec,
    pub residual: Option<ResidualPolicySpec>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResidualModelSnapshot {
    pub model_rel_posix: String,
    pub model_bytes: Vec<u8>,
}

#[derive(Debug, Clone)]
pub struct PolicySnapshot {
    pub dir_path: PathBuf,
    pub policy_json_bytes: Vec<u8>,
    pub model_rel_posix: String,
    pub model_bytes: Vec<u8>,
    pub residual_model: Option<ResidualModelSnapshot>,
    pub release_digest: String,
}

#[cfg(test)]
#[path = "manifest_tests.rs"]
mod tests;
