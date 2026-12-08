use std::collections::HashSet;
use std::path::{Component, Path};

use serde_json::Value;

use super::residual::parse_residual_section;
use super::snapshot::parse_model_file;
use super::{
    ChunkingSpec, EmbeddingNorm, NormalizationStats, PolicyError, StrictPolicyContract, UnitMode,
    VideoEmbeddingSpec, VisionFeatureSpec, VisionLayout, VisionSourceKind, VisionStalePolicy,
    VisionTargetLostPolicy, DEFAULT_VISION_MIN_SCORE, MAX_CHUNK_SIZE, MAX_OPEN_LOOP_HORIZON_MS,
    MAX_POLICY_INPUT_WIDTH, MAX_TEMPORAL_ENSEMBLE_K, MAX_VIDEO_WINDOW_SPAN_MS,
    MAX_VISION_STALENESS_MS, POLICY_FORMAT_V1,
};

impl StrictPolicyContract {
    pub fn vision_feature_dim(&self) -> usize {
        if let Some(ref emb) = self.video_embedding {
            emb.feature_dim()
        } else {
            self.vision.as_ref().map_or(0, |v| v.layout.feature_dim())
        }
    }

    pub fn expected_input_dim(&self) -> usize {
        self.action_dim + self.vision_feature_dim()
    }

    /// Expected residual model input width when `residual` is configured.
    pub fn residual_expected_input_dim(&self) -> Option<usize> {
        self.residual
            .as_ref()
            .and_then(|r| r.expected_input_dim(self.expected_input_dim(), self.action_dim))
    }

    /// Parse and strictly validate `policy.json` from raw JSON bytes without permissive defaults.
    pub fn parse(policy_json_bytes: &[u8]) -> Result<Self, PolicyError> {
        if policy_json_bytes.is_empty() {
            return Err(PolicyError::InvalidManifest("policy.json is empty".into()));
        }
        let root: Value = serde_json::from_slice(policy_json_bytes)
            .map_err(|e| PolicyError::InvalidManifest(format!("invalid JSON in policy.json: {e}")))?;
        let obj = root
            .as_object()
            .ok_or_else(|| PolicyError::InvalidManifest("policy.json must be a JSON object".into()))?;

        let format = require_non_empty_str(obj.get("format"), "format")?;
        if format != POLICY_FORMAT_V1 {
            return Err(PolicyError::InvalidManifest(format!(
                "unsupported policy format {format:?}; expected {POLICY_FORMAT_V1:?}"
            )));
        }

        let name = match obj.get("name") {
            None => String::new(),
            Some(v) => v
                .as_str()
                .ok_or_else(|| PolicyError::InvalidManifest("name must be a string".into()))?
                .to_string(),
        };

        let robot = match obj.get("robot") {
            None | Some(Value::Null) => None,
            Some(v) => Some(require_non_empty_str(Some(v), "robot")?),
        };

        let model_file = parse_model_file(obj)?;
        // Validate model_file lexical path rules even without a filesystem directory.
        validate_lexical_relative_path(&model_file)?;

        let unit_mode_raw = require_non_empty_str(obj.get("unit_mode"), "unit_mode")?;
        let unit_mode = match unit_mode_raw.as_str() {
            "rad" => UnitMode::Rad,
            "so101_norm" => UnitMode::So101Norm,
            other => {
                return Err(PolicyError::InvalidManifest(format!(
                    "unsupported unit_mode {other:?}; must be 'rad' or 'so101_norm'"
                )));
            }
        };

        let action_dim_val = obj
            .get("action_dim")
            .ok_or_else(|| PolicyError::InvalidManifest("missing required field 'action_dim'".into()))?;
        let action_dim_u64 = action_dim_val
            .as_u64()
            .ok_or_else(|| PolicyError::InvalidManifest("action_dim must be integer 6 or 7".into()))?;
        let action_dim = match action_dim_u64 {
            6 => 6usize,
            7 => 7usize,
            other => {
                return Err(PolicyError::InvalidManifest(format!(
                    "action_dim must be 6 or 7, got {other}"
                )));
            }
        };

        let action_space = parse_strict_action_space(obj)?;
        if action_space != "joint_positions" {
            return Err(PolicyError::InvalidManifest(format!(
                "unsupported action_space {action_space:?}; must be 'joint_positions'"
            )));
        }

        let chunking = parse_chunking_section(obj.get("chunking"), action_dim)?;

        if let Some(inputs) = obj.get("inputs") {
            validate_inputs_shape(inputs, action_dim)?;
        }
        if let Some(outputs) = obj.get("outputs") {
            validate_outputs_shape(outputs, action_dim, chunking.chunk_size)?;
        }

        let joint_names = parse_strict_joint_names(obj, action_dim)?;
        let normalization = parse_normalization(obj.get("normalization"), action_dim)?;

        let fps = parse_optional_positive_f64(obj.get("fps"), "fps")?;
        if let Some(f) = fps {
            validate_chunking_horizon(chunking, f)?;
        }
        let max_step_rad = parse_optional_positive_f32(obj.get("max_step_rad"), "max_step_rad")?;
        let max_first_step_rad =
            parse_optional_positive_f32(obj.get("max_first_step_rad"), "max_first_step_rad")?;
        let (vision, video_embedding) = parse_vision_section(obj.get("vision"), action_dim)?;
        let vision_dim = if let Some(ref emb) = video_embedding {
            emb.feature_dim()
        } else {
            vision.as_ref().map_or(0, |v| v.layout.feature_dim())
        };
        let residual = parse_residual_section(
            obj.get("residual"),
            &model_file,
            action_dim,
            &action_space,
            chunking,
            action_dim + vision_dim,
        )?;

        Ok(Self {
            format,
            name,
            robot,
            model_file,
            unit_mode,
            action_dim,
            action_space,
            joint_names,
            normalization,
            fps,
            max_step_rad,
            max_first_step_rad,
            vision,
            video_embedding,
            chunking,
            residual,
        })
    }

    /// Total flattened output dimension expected from the inference backend (`action_dim * chunk_size`).
    pub fn expected_output_dim(&self) -> usize {
        self.action_dim * self.chunking.chunk_size
    }
}

/// Validate structural bounds of a [`ChunkingSpec`] against `action_dim` (reused at manifest
/// parse and at `PreparedPolicy::from_backend` so direct Rust callers cannot bypass validation).
pub fn validate_chunking_spec(chunking: ChunkingSpec, action_dim: usize) -> Result<(), PolicyError> {
    if chunking.chunk_size < 1 || chunking.chunk_size > MAX_CHUNK_SIZE {
        return Err(PolicyError::InvalidManifest(format!(
            "chunking.chunk_size must be in 1..={MAX_CHUNK_SIZE}, got {}",
            chunking.chunk_size
        )));
    }
    let total_out = chunking
        .chunk_size
        .checked_mul(action_dim)
        .ok_or_else(|| PolicyError::InvalidManifest("chunk_size * action_dim overflow".into()))?;
    if total_out > super::mlp::MAX_DIM {
        return Err(PolicyError::InvalidManifest(format!(
            "chunking output width ({} * {action_dim} = {total_out}) exceeds budget ({})",
            chunking.chunk_size,
            super::mlp::MAX_DIM
        )));
    }
    if chunking.replan_every < 1 || chunking.replan_every > chunking.chunk_size {
        return Err(PolicyError::InvalidManifest(format!(
            "chunking.replan_every must be in 1..={}, got {}",
            chunking.chunk_size, chunking.replan_every
        )));
    }
    if let Some(k) = chunking.temporal_ensemble_k {
        if !k.is_finite() || !(0.0..=MAX_TEMPORAL_ENSEMBLE_K).contains(&k) {
            return Err(PolicyError::InvalidManifest(format!(
                "chunking.temporal_ensemble_k must be a finite f32 in 0..={MAX_TEMPORAL_ENSEMBLE_K}, got {k}"
            )));
        }
    }
    Ok(())
}

/// Validate that the open-loop chunk horizon `replan_every * (1000 / fps)` does not exceed
/// [`MAX_OPEN_LOOP_HORIZON_MS`] (1000 ms).
pub fn validate_chunking_horizon(chunking: ChunkingSpec, fps: f64) -> Result<(), PolicyError> {
    if chunking.chunk_size <= 1 {
        return Ok(());
    }
    if !fps.is_finite() || fps <= 0.0 {
        return Err(PolicyError::InvalidManifest(
            "chunking.replan_every horizon requires positive finite fps".into(),
        ));
    }
    if (chunking.replan_every as f64) * 1000.0 > MAX_OPEN_LOOP_HORIZON_MS * fps {
        let horizon_ms = (chunking.replan_every as f64) * (1000.0 / fps);
        return Err(PolicyError::InvalidManifest(format!(
            "chunking.replan_every ({}) at fps ({fps}) yields open-loop horizon {horizon_ms:.1} ms exceeding maximum {MAX_OPEN_LOOP_HORIZON_MS:.0} ms",
            chunking.replan_every
        )));
    }
    Ok(())
}

fn parse_chunking_section(val: Option<&Value>, action_dim: usize) -> Result<ChunkingSpec, PolicyError> {
    let Some(raw) = val else {
        return Ok(ChunkingSpec::default());
    };
    if raw.is_null() {
        return Ok(ChunkingSpec::default());
    }
    let obj = raw
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("chunking must be a JSON object".into()))?;

    let chunk_size = match obj.get("chunk_size") {
        None | Some(Value::Null) => 1usize,
        Some(v) => v
            .as_u64()
            .and_then(|n| usize::try_from(n).ok())
            .ok_or_else(|| {
                PolicyError::InvalidManifest(format!(
                    "chunking.chunk_size must be an integer in 1..={MAX_CHUNK_SIZE}, got {v}"
                ))
            })?,
    };

    let replan_every = match obj.get("replan_every") {
        None | Some(Value::Null) => chunk_size,
        Some(v) => v
            .as_u64()
            .and_then(|n| usize::try_from(n).ok())
            .ok_or_else(|| {
                PolicyError::InvalidManifest(format!(
                    "chunking.replan_every must be an integer in 1..={chunk_size}, got {v}"
                ))
            })?,
    };

    let temporal_ensemble_k = match obj.get("temporal_ensemble_k") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let k64 = v.as_f64().ok_or_else(|| {
                PolicyError::InvalidManifest(format!(
                    "chunking.temporal_ensemble_k must be a finite number in 0..={MAX_TEMPORAL_ENSEMBLE_K}, got {v}"
                ))
            })?;
            // Reject out-of-range f64 values before narrowing to f32 so values that would
            // round into range as f32 are still refused.
            if !k64.is_finite() || !(0.0..=MAX_TEMPORAL_ENSEMBLE_K as f64).contains(&k64) {
                return Err(PolicyError::InvalidManifest(format!(
                    "chunking.temporal_ensemble_k must be a finite f32 in 0..={MAX_TEMPORAL_ENSEMBLE_K}, got {v}"
                )));
            }
            Some(k64 as f32)
        }
    };

    let spec = ChunkingSpec {
        chunk_size,
        replan_every,
        temporal_ensemble_k,
    };
    validate_chunking_spec(spec, action_dim)?;
    Ok(spec)
}

fn parse_vision_section(
    val: Option<&Value>,
    state_dim: usize,
) -> Result<(Option<VisionFeatureSpec>, Option<VideoEmbeddingSpec>), PolicyError> {
    let Some(raw) = val else {
        return Ok((None, None));
    };
    if raw.is_null() {
        return Ok((None, None));
    }
    let obj = raw
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("vision must be a JSON object".into()))?;

    let source_raw = require_non_empty_str(obj.get("source"), "vision.source")?;
    match source_raw.as_str() {
        "detector" => {
            let spec = parse_detector_vision_spec(obj)?;
            let total = state_dim + spec.layout.feature_dim();
            if total > MAX_POLICY_INPUT_WIDTH {
                return Err(PolicyError::InvalidManifest(format!(
                    "unified policy input width ({total}) exceeds budget ({MAX_POLICY_INPUT_WIDTH})"
                )));
            }
            Ok((Some(spec), None))
        }
        "video_embedding" => {
            let emb = parse_video_embedding_spec(obj, state_dim)?;
            let feat = VisionFeatureSpec {
                source: VisionSourceKind::VideoEmbedding,
                layout: VisionLayout::EmbeddingV1,
                target_label: None,
                min_score: DEFAULT_VISION_MIN_SCORE,
                max_staleness_ms: emb.max_staleness_ms,
                max_sync_skew_ms: emb.max_staleness_ms,
                on_target_lost: VisionTargetLostPolicy::Hold,
                on_stale: emb.on_stale,
                require_model_generation: false,
            };
            Ok((Some(feat), Some(emb)))
        }
        other => Err(PolicyError::InvalidManifest(format!(
            "unsupported vision.source {other:?}; must be 'detector' or 'video_embedding'"
        ))),
    }
}

fn parse_detector_vision_spec(
    obj: &serde_json::Map<String, Value>,
) -> Result<VisionFeatureSpec, PolicyError> {
    let source = VisionSourceKind::Detector;

    let layout_raw = require_non_empty_str(obj.get("layout"), "vision.layout")?;
    let layout = match layout_raw.as_str() {
        "top1_box_norm_v1" => VisionLayout::Top1BoxNormV1,
        other => {
            return Err(PolicyError::InvalidManifest(format!(
                "unsupported vision.layout {other:?}; must be 'top1_box_norm_v1'"
            )));
        }
    };

    let target_label = match obj.get("target_label") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let s = v.as_str().ok_or_else(|| {
                PolicyError::InvalidManifest("vision.target_label must be a non-empty string".into())
            })?;
            if s.trim().is_empty() {
                return Err(PolicyError::InvalidManifest(
                    "vision.target_label must be a non-empty string".into(),
                ));
            }
            Some(s.to_string())
        }
    };

    let min_score = match obj.get("min_score") {
        None | Some(Value::Null) => DEFAULT_VISION_MIN_SCORE,
        Some(v) => {
            let f64_val = v.as_f64().ok_or_else(|| {
                PolicyError::InvalidManifest(
                    "vision.min_score must be a finite number in [0.0, 1.0]".into(),
                )
            })?;
            let f32_val = f64_val as f32;
            if !f64_val.is_finite() || !f32_val.is_finite() {
                return Err(PolicyError::NonFinite(
                    "vision.min_score is non-finite".into(),
                ));
            }
            if !(0.0..=1.0).contains(&f64_val) || !(0.0..=1.0).contains(&f32_val) {
                return Err(PolicyError::InvalidManifest(format!(
                    "vision.min_score must be in [0.0, 1.0], got {f64_val}"
                )));
            }
            f32_val
        }
    };

    let max_staleness_raw = obj.get("max_staleness_ms").ok_or_else(|| {
        PolicyError::InvalidManifest("missing required field 'vision.max_staleness_ms'".into())
    })?;
    let max_staleness_ms = max_staleness_raw.as_u64().ok_or_else(|| {
        PolicyError::InvalidManifest(format!(
            "vision.max_staleness_ms must be an integer in 1..={MAX_VISION_STALENESS_MS}"
        ))
    })?;
    if !(1..=MAX_VISION_STALENESS_MS).contains(&max_staleness_ms) {
        return Err(PolicyError::InvalidManifest(format!(
            "vision.max_staleness_ms must be in 1..={MAX_VISION_STALENESS_MS}, got {max_staleness_ms}"
        )));
    }

    let max_sync_skew_ms = match obj.get("max_sync_skew_ms") {
        None | Some(Value::Null) => max_staleness_ms,
        Some(v) => {
            let skew = v.as_u64().ok_or_else(|| {
                PolicyError::InvalidManifest(format!(
                    "vision.max_sync_skew_ms must be an integer in 1..={MAX_VISION_STALENESS_MS}"
                ))
            })?;
            if !(1..=MAX_VISION_STALENESS_MS).contains(&skew) {
                return Err(PolicyError::InvalidManifest(format!(
                    "vision.max_sync_skew_ms must be in 1..={MAX_VISION_STALENESS_MS}, got {skew}"
                )));
            }
            skew
        }
    };

    let on_target_lost = match obj.get("on_target_lost") {
        None | Some(Value::Null) => VisionTargetLostPolicy::Hold,
        Some(v) => match require_non_empty_str(Some(v), "vision.on_target_lost")?.as_str() {
            "zero_features" => VisionTargetLostPolicy::ZeroFeatures,
            "hold" => VisionTargetLostPolicy::Hold,
            "stop" => VisionTargetLostPolicy::Stop,
            other => {
                return Err(PolicyError::InvalidManifest(format!(
                    "unsupported vision.on_target_lost {other:?}; must be 'zero_features', 'hold', or 'stop'"
                )));
            }
        },
    };

    let on_stale = match obj.get("on_stale") {
        None | Some(Value::Null) => VisionStalePolicy::Stop,
        Some(v) => match require_non_empty_str(Some(v), "vision.on_stale")?.as_str() {
            "hold" => VisionStalePolicy::Hold,
            "stop" => VisionStalePolicy::Stop,
            other => {
                return Err(PolicyError::InvalidManifest(format!(
                    "unsupported vision.on_stale {other:?}; must be 'hold' or 'stop'"
                )));
            }
        },
    };

    let require_model_generation = match obj.get("require_model_generation") {
        None | Some(Value::Null) => true,
        Some(v) => v.as_bool().ok_or_else(|| {
            PolicyError::InvalidManifest(
                "vision.require_model_generation must be a boolean".into(),
            )
        })?,
    };

    Ok(VisionFeatureSpec {
        source,
        layout,
        target_label,
        min_score,
        max_staleness_ms,
        max_sync_skew_ms,
        on_target_lost,
        on_stale,
        require_model_generation,
    })
}

fn parse_positive_usize(
    obj: &serde_json::Map<String, Value>,
    field: &str,
) -> Result<usize, PolicyError> {
    let raw = obj
        .get(field)
        .and_then(Value::as_u64)
        .filter(|&v| v >= 1)
        .ok_or_else(|| {
            PolicyError::InvalidManifest(format!("vision.{field} must be an integer >= 1"))
        })?;
    usize::try_from(raw)
        .map_err(|_| PolicyError::InvalidManifest(format!("vision.{field} exceeds platform usize")))
}

fn parse_bounded_u64(
    obj: &serde_json::Map<String, Value>,
    field: &str,
    max: u64,
) -> Result<u64, PolicyError> {
    let val = obj
        .get(field)
        .and_then(Value::as_u64)
        .ok_or_else(|| {
            PolicyError::InvalidManifest(format!(
                "vision.{field} must be an integer in 1..={max}"
            ))
        })?;
    if !(1..=max).contains(&val) {
        return Err(PolicyError::InvalidManifest(format!(
            "vision.{field} must be in 1..={max}, got {val}"
        )));
    }
    Ok(val)
}

fn parse_video_embedding_spec(
    obj: &serde_json::Map<String, Value>,
    state_dim: usize,
) -> Result<VideoEmbeddingSpec, PolicyError> {
    let layout_raw = require_non_empty_str(obj.get("layout"), "vision.layout")?;
    if layout_raw != "embedding_v1" {
        return Err(PolicyError::InvalidManifest(format!(
            "unsupported vision.layout {layout_raw:?} for video_embedding; must be 'embedding_v1'"
        )));
    }

    let embedding_dim = parse_positive_usize(obj, "embedding_dim")?;
    let history_len = parse_positive_usize(obj, "history_len")?;

    let vision_width = embedding_dim.checked_mul(history_len).ok_or_else(|| {
        PolicyError::InvalidManifest(format!(
            "vision.embedding_dim ({embedding_dim}) * vision.history_len ({history_len}) overflows"
        ))
    })?;
    let total_width = state_dim.checked_add(vision_width).ok_or_else(|| {
        PolicyError::InvalidManifest("unified policy input width overflows".into())
    })?;
    if total_width > MAX_POLICY_INPUT_WIDTH {
        return Err(PolicyError::InvalidManifest(format!(
            "unified input width state_dim ({state_dim}) + embedding_dim ({embedding_dim}) * history_len ({history_len}) = {total_width} exceeds budget ({MAX_POLICY_INPUT_WIDTH})"
        )));
    }

    let max_staleness_ms = parse_bounded_u64(obj, "max_staleness_ms", MAX_VISION_STALENESS_MS)?;
    let max_window_span_ms = parse_bounded_u64(obj, "max_window_span_ms", MAX_VIDEO_WINDOW_SPAN_MS)?;
    if history_len > 1 && max_window_span_ms < max_staleness_ms {
        return Err(PolicyError::InvalidManifest(format!(
            "vision.max_window_span_ms ({max_window_span_ms}) must be >= vision.max_staleness_ms ({max_staleness_ms}) when history_len ({history_len}) > 1"
        )));
    }

    let fps_staleness_budget_ms = match obj.get("fps_staleness_budget_ms") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let b = v.as_u64().ok_or_else(|| {
                PolicyError::InvalidManifest(
                    "vision.fps_staleness_budget_ms must be an integer >= 1".into(),
                )
            })?;
            if b == 0 {
                return Err(PolicyError::InvalidManifest(
                    "vision.fps_staleness_budget_ms must be >= 1".into(),
                ));
            }
            Some(b)
        }
    };

    let encoder_artifact_sha256 =
        require_sha256_hex_manifest(obj.get("encoder_artifact_sha256"), "vision.encoder_artifact_sha256")?;
    let preprocess_config_sha256 =
        require_sha256_hex_manifest(obj.get("preprocess_config_sha256"), "vision.preprocess_config_sha256")?;

    let embedding_norm = match obj.get("embedding_norm") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let norm_obj = v.as_object().ok_or_else(|| {
                PolicyError::InvalidManifest("vision.embedding_norm must be an object".into())
            })?;
            let mean_val = norm_obj.get("mean").ok_or_else(|| {
                PolicyError::InvalidManifest("vision.embedding_norm.mean is required".into())
            })?;
            let std_val = norm_obj.get("std").ok_or_else(|| {
                PolicyError::InvalidManifest("vision.embedding_norm.std is required".into())
            })?;
            let mean = parse_f32_vec(mean_val, "vision.embedding_norm.mean", embedding_dim, false)?;
            let std = parse_f32_vec(std_val, "vision.embedding_norm.std", embedding_dim, true)?;
            Some(EmbeddingNorm { mean, std })
        }
    };

    let on_stale = match obj.get("on_stale") {
        None | Some(Value::Null) => VisionStalePolicy::Stop,
        Some(v) => match require_non_empty_str(Some(v), "vision.on_stale")?.as_str() {
            "hold" => VisionStalePolicy::Hold,
            "stop" => VisionStalePolicy::Stop,
            other => {
                return Err(PolicyError::InvalidManifest(format!(
                    "unsupported vision.on_stale {other:?}; must be 'hold' or 'stop'"
                )));
            }
        },
    };

    Ok(VideoEmbeddingSpec {
        embedding_dim,
        history_len,
        max_staleness_ms,
        max_window_span_ms,
        fps_staleness_budget_ms,
        encoder_artifact_sha256,
        preprocess_config_sha256,
        embedding_norm,
        on_stale,
    })
}

fn require_sha256_hex_manifest(val: Option<&Value>, label: &str) -> Result<String, PolicyError> {
    let s = require_non_empty_str(val, label)?;
    if s.len() != 64 || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(PolicyError::InvalidManifest(format!(
            "{label} must be a 64-character hex SHA-256 digest"
        )));
    }
    Ok(s.to_ascii_lowercase())
}

pub(super) fn validate_lexical_relative_path(rel: &str) -> Result<(), PolicyError> {
    if rel.contains('\0') || rel.starts_with('/') || rel.starts_with('\\') {
        return Err(PolicyError::InvalidPath(format!(
            "model_file must be a safe relative path, got {rel:?}"
        )));
    }
    let bytes = rel.as_bytes();
    if bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':' {
        return Err(PolicyError::InvalidPath(format!(
            "model_file must not contain a drive prefix, got {rel:?}"
        )));
    }
    let rel_path = Path::new(rel);
    if rel_path.is_absolute() {
        return Err(PolicyError::InvalidPath(format!(
            "model_file must be relative, got {rel:?}"
        )));
    }
    for comp in rel_path.components() {
        match comp {
            Component::Normal(_) | Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(PolicyError::InvalidPath(format!(
                    "model_file contains forbidden path component: {rel:?}"
                )));
            }
        }
    }
    Ok(())
}

fn require_non_empty_str(val: Option<&Value>, label: &str) -> Result<String, PolicyError> {
    let raw = val.ok_or_else(|| PolicyError::InvalidManifest(format!("missing required field '{label}'")))?;
    let s = raw
        .as_str()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be a non-empty string")))?;
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(PolicyError::InvalidManifest(format!(
            "{label} must be a non-empty string"
        )));
    }
    Ok(trimmed.to_string())
}

fn parse_strict_action_space(obj: &serde_json::Map<String, Value>) -> Result<String, PolicyError> {
    let top_space = match obj.get("action_space") {
        None => None,
        Some(Value::Null) => {
            return Err(PolicyError::InvalidManifest(
                "action_space cannot be null".into(),
            ));
        }
        Some(v) => Some(require_non_empty_str(Some(v), "action_space")?),
    };

    let output_space = match obj
        .get("outputs")
        .and_then(|o| o.as_object())
        .and_then(|o| o.get("action"))
        .and_then(|a| a.as_object())
        .and_then(|a| a.get("space"))
    {
        None => None,
        Some(Value::Null) => {
            return Err(PolicyError::InvalidManifest(
                "outputs.action.space cannot be null".into(),
            ));
        }
        Some(v) => Some(require_non_empty_str(Some(v), "outputs.action.space")?),
    };

    match (top_space, output_space) {
        (Some(top), Some(out)) => {
            if top != out {
                return Err(PolicyError::InvalidManifest(format!(
                    "conflicting action_space ({top:?}) and outputs.action.space ({out:?})"
                )));
            }
            Ok(top)
        }
        (Some(top), None) => Ok(top),
        (None, Some(out)) => Ok(out),
        (None, None) => Err(PolicyError::InvalidManifest(
            "missing explicit action_space (expected top-level 'action_space' or 'outputs.action.space' == 'joint_positions')".into(),
        )),
    }
}

/// A declared tensor shape must be `[D]` or `[1, D]` (one observation, batch 1) with
/// `D == action_dim`; empty shapes, zero / non-integer axes, history or batch axes other
/// than 1 and higher ranks are refused, since the runner feeds exactly one vector.
fn validate_vector_shape(shape: &Value, action_dim: usize, label: &str) -> Result<(), PolicyError> {
    let arr = shape
        .as_array()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be an array")))?;
    let dims = arr
        .iter()
        .map(|v| v.as_u64().filter(|&d| d > 0).map(|d| d as usize))
        .collect::<Option<Vec<usize>>>()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} elements must be positive integers, got {shape}")))?;
    let d = match dims.as_slice() {
        [d] | [1, d] => *d,
        [] => return Err(PolicyError::InvalidManifest(format!("{label} must not be empty"))),
        _ => {
            return Err(PolicyError::InvalidManifest(format!(
                "{label} {shape} is not supported; expected [{action_dim}] or [1, {action_dim}]"
            )))
        }
    };
    if d != action_dim {
        return Err(PolicyError::DimensionMismatch { expected: action_dim, actual: d });
    }
    Ok(())
}

fn validate_inputs_shape(inputs: &Value, action_dim: usize) -> Result<(), PolicyError> {
    let inputs_obj = inputs
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("inputs must be an object".into()))?;
    if let Some(state) = inputs_obj.get("state") {
        let state_obj = state
            .as_object()
            .ok_or_else(|| PolicyError::InvalidManifest("inputs.state must be an object".into()))?;
        if let Some(shape) = state_obj.get("shape") {
            validate_vector_shape(shape, action_dim, "inputs.state.shape")?;
        }
    }
    Ok(())
}

fn validate_outputs_shape(outputs: &Value, action_dim: usize, chunk_size: usize) -> Result<(), PolicyError> {
    let outputs_obj = outputs
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("outputs must be an object".into()))?;
    if let Some(action) = outputs_obj.get("action") {
        let action_obj = action
            .as_object()
            .ok_or_else(|| PolicyError::InvalidManifest("outputs.action must be an object".into()))?;
        if let Some(shape) = action_obj.get("shape") {
            let expected_flat = action_dim * chunk_size;
            let arr = shape
                .as_array()
                .ok_or_else(|| PolicyError::InvalidManifest("outputs.action.shape must be an array".into()))?;
            let dims = arr
                .iter()
                .map(|v| v.as_u64().filter(|&d| d > 0).map(|d| d as usize))
                .collect::<Option<Vec<usize>>>()
                .ok_or_else(|| {
                    PolicyError::InvalidManifest(format!(
                        "outputs.action.shape elements must be positive integers, got {shape}"
                    ))
                })?;
            match dims.as_slice() {
                [d] | [1, d] if *d == expected_flat => {}
                [1, k, d] | [k, d] if chunk_size > 1 && *k == chunk_size && *d == action_dim => {
                    return Err(PolicyError::InvalidManifest(format!(
                        "outputs.action.shape {shape} is not supported; export flattened [1, {expected_flat}] (chunk_size * action_dim)"
                    )));
                }
                [d] | [1, d] => {
                    return Err(PolicyError::DimensionMismatch {
                        expected: expected_flat,
                        actual: *d,
                    });
                }
                _ => {
                    return Err(PolicyError::InvalidManifest(format!(
                        "outputs.action.shape {shape} is not supported; export flattened [1, {expected_flat}] (or [{expected_flat}])"
                    )));
                }
            }
        }
    }
    Ok(())
}

fn parse_strict_joint_names(
    obj: &serde_json::Map<String, Value>,
    action_dim: usize,
) -> Result<Vec<String>, PolicyError> {
    let top_jn = match obj.get("joint_names") {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_joint_name_array(v, "joint_names")?),
    };
    let state_jn = match obj
        .get("inputs")
        .and_then(|i| i.as_object())
        .and_then(|i| i.get("state"))
        .and_then(|s| s.as_object())
        .and_then(|s| s.get("joint_names"))
    {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_joint_name_array(v, "inputs.state.joint_names")?),
    };

    let names = match (top_jn, state_jn) {
        (Some(top), Some(state)) => {
            if top != state {
                return Err(PolicyError::InvalidManifest(
                    "conflicting joint_names between top-level and inputs.state.joint_names".into(),
                ));
            }
            top
        }
        (Some(top), None) => top,
        (None, Some(state)) => state,
        (None, None) => {
            return Err(PolicyError::InvalidManifest(
                "missing required 'joint_names' list".into(),
            ));
        }
    };

    if names.len() != action_dim {
        return Err(PolicyError::DimensionMismatch {
            expected: action_dim,
            actual: names.len(),
        });
    }
    Ok(names)
}

fn parse_joint_name_array(val: &Value, label: &str) -> Result<Vec<String>, PolicyError> {
    let arr = val
        .as_array()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be a non-empty array")))?;
    if arr.is_empty() {
        return Err(PolicyError::InvalidManifest(format!(
            "{label} must not be empty"
        )));
    }
    let mut out = Vec::with_capacity(arr.len());
    let mut seen = HashSet::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let s = item.as_str().ok_or_else(|| {
            PolicyError::InvalidManifest(format!("{label}[{idx}] must be a non-empty string"))
        })?;
        if s.trim().is_empty() {
            return Err(PolicyError::InvalidManifest(format!(
                "{label}[{idx}] must be a non-empty string"
            )));
        }
        if !seen.insert(s.to_string()) {
            return Err(PolicyError::InvalidManifest(format!(
                "{label} contains duplicate joint name {s:?}"
            )));
        }
        out.push(s.to_string());
    }
    Ok(out)
}

fn parse_normalization(
    val: Option<&Value>,
    action_dim: usize,
) -> Result<NormalizationStats, PolicyError> {
    let Some(raw) = val else {
        return Ok(NormalizationStats::default());
    };
    if raw.is_null() {
        return Ok(NormalizationStats::default());
    }
    let obj = raw
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("normalization must be a JSON object".into()))?;

    let (state_mean, state_std) = parse_stat_pair(
        obj,
        "state_mean",
        "state_std",
        "state",
        action_dim,
    )?;
    let (action_mean, action_std) = parse_stat_pair(
        obj,
        "action_mean",
        "action_std",
        "action",
        action_dim,
    )?;

    Ok(NormalizationStats {
        state_mean,
        state_std,
        action_mean,
        action_std,
    })
}

fn parse_stat_pair(
    obj: &serde_json::Map<String, Value>,
    flat_mean_key: &str,
    flat_std_key: &str,
    nested_key: &str,
    expected_len: usize,
) -> Result<(Option<Vec<f32>>, Option<Vec<f32>>), PolicyError> {
    let flat_mean = match obj.get(flat_mean_key) {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_f32_vec(v, flat_mean_key, expected_len, false)?),
    };
    let flat_std = match obj.get(flat_std_key) {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_f32_vec(v, flat_std_key, expected_len, true)?),
    };
    if flat_mean.is_some() != flat_std.is_some() {
        return Err(PolicyError::InvalidManifest(format!(
            "both {flat_mean_key} and {flat_std_key} must be provided together"
        )));
    }

    let (nested_mean, nested_std) = match obj.get(nested_key) {
        None | Some(Value::Null) => (None, None),
        Some(v) => {
            let sub = v.as_object().ok_or_else(|| {
                PolicyError::InvalidManifest(format!("normalization.{nested_key} must be an object"))
            })?;
            let m = match sub.get("mean") {
                None | Some(Value::Null) => None,
                Some(mv) => Some(parse_f32_vec(
                    mv,
                    &format!("normalization.{nested_key}.mean"),
                    expected_len,
                    false,
                )?),
            };
            let s = match sub.get("std") {
                None | Some(Value::Null) => None,
                Some(sv) => Some(parse_f32_vec(
                    sv,
                    &format!("normalization.{nested_key}.std"),
                    expected_len,
                    true,
                )?),
            };
            if m.is_some() != s.is_some() {
                return Err(PolicyError::InvalidManifest(format!(
                    "both normalization.{nested_key}.mean and normalization.{nested_key}.std must be provided together"
                )));
            }
            (m, s)
        }
    };

    match ((flat_mean, flat_std), (nested_mean, nested_std)) {
        ((Some(fm), Some(fs)), (Some(nm), Some(ns))) => {
            if fm != nm || fs != ns {
                return Err(PolicyError::InvalidManifest(format!(
                    "conflicting flat and nested normalization stats for {nested_key}"
                )));
            }
            Ok((Some(fm), Some(fs)))
        }
        ((Some(fm), Some(fs)), (None, None)) => Ok((Some(fm), Some(fs))),
        ((None, None), (Some(nm), Some(ns))) => Ok((Some(nm), Some(ns))),
        ((None, None), (None, None)) => Ok((None, None)),
        _ => unreachable!(),
    }
}

pub(super) fn parse_f32_vec(
    val: &Value,
    label: &str,
    expected_len: usize,
    require_positive: bool,
) -> Result<Vec<f32>, PolicyError> {
    let arr = val
        .as_array()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be an array")))?;
    if arr.len() != expected_len {
        return Err(PolicyError::DimensionMismatch {
            expected: expected_len,
            actual: arr.len(),
        });
    }
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let f64_val = item.as_f64().ok_or_else(|| {
            PolicyError::InvalidManifest(format!("{label}[{idx}] must be a finite number"))
        })?;
        let f32_val = f64_val as f32;
        if !f64_val.is_finite() || !f32_val.is_finite() {
            return Err(PolicyError::NonFinite(format!("{label}[{idx}] is non-finite")));
        }
        if require_positive && f32_val <= 0.0 {
            return Err(PolicyError::InvalidManifest(format!(
                "{label}[{idx}] must be strictly > 0.0, got {f32_val}"
            )));
        }
        out.push(f32_val);
    }
    Ok(out)
}

fn parse_optional_positive_f32(val: Option<&Value>, label: &str) -> Result<Option<f32>, PolicyError> {
    let Some(raw) = val else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let f64_val = raw
        .as_f64()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be a finite number")))?;
    let f32_val = f64_val as f32;
    if !f64_val.is_finite() || !f32_val.is_finite() {
        return Err(PolicyError::NonFinite(format!("{label} is non-finite")));
    }
    if f32_val <= 0.0 {
        return Err(PolicyError::InvalidManifest(format!(
            "{label} must be strictly > 0.0, got {f32_val}"
        )));
    }
    Ok(Some(f32_val))
}

fn parse_optional_positive_f64(val: Option<&Value>, label: &str) -> Result<Option<f64>, PolicyError> {
    let Some(raw) = val else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let f64_val = raw
        .as_f64()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be a finite number")))?;
    if !f64_val.is_finite() {
        return Err(PolicyError::NonFinite(format!("{label} is non-finite")));
    }
    if f64_val <= 0.0 {
        return Err(PolicyError::InvalidManifest(format!(
            "{label} must be strictly > 0.0, got {f64_val}"
        )));
    }
    Ok(Some(f64_val))
}
