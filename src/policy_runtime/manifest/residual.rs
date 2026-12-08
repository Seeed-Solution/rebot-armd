//! Strict parsing and structural validation for the manifest `residual` section
//! (Phase A: on-board joint-space Residual RL with two `.rmlp` models).

use std::path::{Component, Path};

use serde_json::{Map, Value};

use super::parse::{parse_f32_vec, validate_lexical_relative_path};
use super::{ChunkingSpec, PolicyError, StrictPolicyContract, MAX_POLICY_INPUT_WIDTH};

const ALLOWED_RESIDUAL_KEYS: &[&str] = &[
    "model_file",
    "scale",
    "max_residual",
    "input_includes_base_action",
    "normalization",
];

const ALLOWED_RESIDUAL_NORM_KEYS: &[&str] = &["action_mean", "action_std"];

/// Output-only denormalization statistics for a residual policy branch.
#[derive(Debug, Clone, PartialEq)]
pub struct ResidualActionNorm {
    pub action_mean: Vec<f32>,
    pub action_std: Vec<f32>,
}

/// Validated manifest specification for a joint-space residual RL bundle.
#[derive(Debug, Clone, PartialEq)]
pub struct ResidualPolicySpec {
    pub model_file: String,
    pub scale: Vec<f32>,
    pub max_residual: Vec<f32>,
    pub input_includes_base_action: bool,
    pub normalization: Option<ResidualActionNorm>,
}

impl ResidualPolicySpec {
    /// Expected residual model input width given the base policy's input width and `action_dim`.
    pub fn expected_input_dim(&self, base_expected_input_dim: usize, action_dim: usize) -> Option<usize> {
        if self.input_includes_base_action {
            base_expected_input_dim.checked_add(action_dim)
        } else {
            Some(base_expected_input_dim)
        }
    }
}

/// Returns `true` when `path` has a `.rmlp` extension (ASCII case-insensitive).
pub fn is_rmlp_path(path: &str) -> bool {
    path.to_ascii_lowercase().ends_with(".rmlp")
}

/// Normalize a lexically validated relative path by stripping `.` segments for alias detection.
pub(super) fn normalize_lexical_rel_path(rel: &str) -> String {
    Path::new(rel)
        .components()
        .filter_map(|c| match c {
            Component::Normal(s) => Some(s.to_string_lossy().into_owned()),
            Component::CurDir => None,
            other => Some(other.as_os_str().to_string_lossy().into_owned()),
        })
        .collect::<Vec<_>>()
        .join("/")
}

/// Extract and lexically validate `residual.model_file` from a JSON `residual` object.
pub(super) fn parse_residual_model_file(obj: &Map<String, Value>) -> Result<String, PolicyError> {
    let raw = obj.get("model_file").ok_or_else(|| {
        PolicyError::InvalidManifest("missing required field 'residual.model_file'".into())
    })?;
    let s = raw.as_str().ok_or_else(|| {
        PolicyError::InvalidManifest("residual.model_file must be a non-empty string".into())
    })?;
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(PolicyError::InvalidManifest(
            "residual.model_file must not be empty".into(),
        ));
    }
    if trimmed != s {
        return Err(PolicyError::InvalidPath(format!(
            "residual.model_file must not have leading/trailing whitespace: {s:?}"
        )));
    }
    validate_lexical_relative_path(trimmed)?;
    Ok(trimmed.to_string())
}

/// Parse and strictly validate the optional top-level `residual` manifest section.
pub(super) fn parse_residual_section(
    val: Option<&Value>,
    base_model_file: &str,
    action_dim: usize,
    action_space: &str,
    chunking: ChunkingSpec,
    base_expected_input_dim: usize,
) -> Result<Option<ResidualPolicySpec>, PolicyError> {
    let Some(raw) = val else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let obj = raw
        .as_object()
        .ok_or_else(|| PolicyError::InvalidManifest("residual must be a JSON object".into()))?;

    for key in obj.keys() {
        if !ALLOWED_RESIDUAL_KEYS.contains(&key.as_str()) {
            return Err(PolicyError::InvalidManifest(format!(
                "unknown field 'residual.{key}'; allowed keys: {}",
                ALLOWED_RESIDUAL_KEYS.join(", ")
            )));
        }
    }

    let model_file = parse_residual_model_file(obj)?;
    let res_norm = normalize_lexical_rel_path(&model_file);
    let base_norm = normalize_lexical_rel_path(base_model_file);
    if res_norm.is_empty() || res_norm == base_norm {
        return Err(PolicyError::InvalidPath(format!(
            "residual.model_file {model_file:?} must not alias base model_file {base_model_file:?}"
        )));
    }
    if res_norm == "policy.json" {
        return Err(PolicyError::InvalidPath(
            "residual.model_file must not alias policy.json".into(),
        ));
    }

    let scale = parse_scalar_or_vec(
        obj.get("scale"),
        "residual.scale",
        action_dim,
        false,
    )?;
    let max_residual = parse_scalar_or_vec(
        obj.get("max_residual"),
        "residual.max_residual",
        action_dim,
        true,
    )?;

    let input_includes_base_action = obj
        .get("input_includes_base_action")
        .ok_or_else(|| {
            PolicyError::InvalidManifest(
                "missing required field 'residual.input_includes_base_action'".into(),
            )
        })?
        .as_bool()
        .ok_or_else(|| {
            PolicyError::InvalidManifest(
                "residual.input_includes_base_action must be a boolean".into(),
            )
        })?;

    let normalization = parse_residual_normalization(obj.get("normalization"), action_dim)?;

    if action_space != "joint_positions" {
        return Err(PolicyError::InvalidManifest(format!(
            "residual policies require action_space 'joint_positions', got {action_space:?}"
        )));
    }
    if chunking.chunk_size != 1 {
        return Err(PolicyError::InvalidManifest(format!(
            "residual policies require chunking.chunk_size == 1, got {}",
            chunking.chunk_size
        )));
    }

    let spec = ResidualPolicySpec {
        model_file,
        scale,
        max_residual,
        input_includes_base_action,
        normalization,
    };

    let res_in_dim = spec
        .expected_input_dim(base_expected_input_dim, action_dim)
        .ok_or_else(|| PolicyError::InvalidManifest("residual input width overflow".into()))?;
    if res_in_dim > MAX_POLICY_INPUT_WIDTH || res_in_dim > super::mlp::MAX_DIM {
        return Err(PolicyError::InvalidManifest(format!(
            "residual input width ({res_in_dim}) exceeds budget ({MAX_POLICY_INPUT_WIDTH})"
        )));
    }

    if !is_rmlp_path(base_model_file) {
        return Err(PolicyError::UnsupportedBackend(format!(
            "residual policies require .rmlp base model, got {base_model_file:?}"
        )));
    }
    if !is_rmlp_path(&spec.model_file) {
        return Err(PolicyError::UnsupportedBackend(format!(
            "residual policies require .rmlp residual model, got {:?}",
            spec.model_file
        )));
    }

    Ok(Some(spec))
}

/// Validate a [`StrictPolicyContract`]'s residual invariants even when constructed in Rust directly.
pub fn validate_residual_contract(contract: &StrictPolicyContract) -> Result<(), PolicyError> {
    let Some(ref res) = contract.residual else {
        return Ok(());
    };
    if contract.action_space != "joint_positions" {
        return Err(PolicyError::InvalidManifest(format!(
            "residual policies require action_space 'joint_positions', got {:?}",
            contract.action_space
        )));
    }
    if contract.chunking.chunk_size != 1 {
        return Err(PolicyError::InvalidManifest(format!(
            "residual policies require chunking.chunk_size == 1, got {}",
            contract.chunking.chunk_size
        )));
    }
    validate_lexical_relative_path(&res.model_file)?;
    let dim = contract.action_dim;
    if res.scale.len() != dim {
        return Err(PolicyError::DimensionMismatch {
            expected: dim,
            actual: res.scale.len(),
        });
    }
    if res.max_residual.len() != dim {
        return Err(PolicyError::DimensionMismatch {
            expected: dim,
            actual: res.max_residual.len(),
        });
    }
    for (idx, &v) in res.scale.iter().enumerate() {
        if !v.is_finite() {
            return Err(PolicyError::NonFinite(format!(
                "residual.scale[{idx}] is non-finite: {v}"
            )));
        }
        if v < 0.0 {
            return Err(PolicyError::InvalidManifest(format!(
                "residual.scale[{idx}] must be >= 0.0, got {v}"
            )));
        }
    }
    for (idx, &v) in res.max_residual.iter().enumerate() {
        if !v.is_finite() {
            return Err(PolicyError::NonFinite(format!(
                "residual.max_residual[{idx}] is non-finite: {v}"
            )));
        }
        if v <= 0.0 {
            return Err(PolicyError::InvalidManifest(format!(
                "residual.max_residual[{idx}] must be > 0.0, got {v}"
            )));
        }
    }
    if let Some(ref norm) = res.normalization {
        if norm.action_mean.len() != dim {
            return Err(PolicyError::DimensionMismatch {
                expected: dim,
                actual: norm.action_mean.len(),
            });
        }
        if norm.action_std.len() != dim {
            return Err(PolicyError::DimensionMismatch {
                expected: dim,
                actual: norm.action_std.len(),
            });
        }
        for (idx, &m) in norm.action_mean.iter().enumerate() {
            if !m.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "residual.normalization.action_mean[{idx}] is non-finite: {m}"
                )));
            }
        }
        for (idx, &s) in norm.action_std.iter().enumerate() {
            if !s.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "residual.normalization.action_std[{idx}] is non-finite: {s}"
                )));
            }
            if s <= 0.0 {
                return Err(PolicyError::InvalidManifest(format!(
                    "residual.normalization.action_std[{idx}] must be > 0.0, got {s}"
                )));
            }
        }
    }
    let res_in = res
        .expected_input_dim(contract.expected_input_dim(), dim)
        .ok_or_else(|| PolicyError::InvalidManifest("residual input width overflow".into()))?;
    if res_in > MAX_POLICY_INPUT_WIDTH || res_in > super::mlp::MAX_DIM {
        return Err(PolicyError::InvalidManifest(format!(
            "residual input width ({res_in}) exceeds budget ({MAX_POLICY_INPUT_WIDTH})"
        )));
    }
    Ok(())
}

fn parse_scalar_or_vec(
    val: Option<&Value>,
    label: &str,
    action_dim: usize,
    strictly_positive: bool,
) -> Result<Vec<f32>, PolicyError> {
    let raw = val.ok_or_else(|| {
        PolicyError::InvalidManifest(format!("missing required field '{label}'"))
    })?;
    if let Some(arr) = raw.as_array() {
        if arr.len() != action_dim {
            return Err(PolicyError::DimensionMismatch {
                expected: action_dim,
                actual: arr.len(),
            });
        }
        let mut out = Vec::with_capacity(action_dim);
        for (idx, item) in arr.iter().enumerate() {
            out.push(parse_bounded_f32(
                item,
                &format!("{label}[{idx}]"),
                strictly_positive,
            )?);
        }
        return Ok(out);
    }
    if raw.is_number() {
        let v = parse_bounded_f32(raw, label, strictly_positive)?;
        return Ok(vec![v; action_dim]);
    }
    Err(PolicyError::InvalidManifest(format!(
        "{label} must be a finite number or an array of {action_dim} finite numbers"
    )))
}

fn parse_bounded_f32(
    raw: &Value,
    label: &str,
    strictly_positive: bool,
) -> Result<f32, PolicyError> {
    let f64_val = raw
        .as_f64()
        .ok_or_else(|| PolicyError::InvalidManifest(format!("{label} must be a finite number")))?;
    let f32_val = f64_val as f32;
    if !f64_val.is_finite() || !f32_val.is_finite() {
        return Err(PolicyError::NonFinite(format!("{label} is non-finite")));
    }
    if strictly_positive {
        if f64_val <= 0.0 || f32_val <= 0.0 {
            return Err(PolicyError::InvalidManifest(format!(
                "{label} must be strictly > 0.0, got {f64_val}"
            )));
        }
        Ok(f32_val)
    } else {
        if f64_val < 0.0 || f32_val < 0.0 {
            return Err(PolicyError::InvalidManifest(format!(
                "{label} must be >= 0.0, got {f64_val}"
            )));
        }
        Ok(if f32_val == 0.0 { 0.0 } else { f32_val })
    }
}

fn parse_residual_normalization(
    val: Option<&Value>,
    action_dim: usize,
) -> Result<Option<ResidualActionNorm>, PolicyError> {
    let Some(raw) = val else {
        return Ok(None);
    };
    if raw.is_null() {
        return Ok(None);
    }
    let obj = raw.as_object().ok_or_else(|| {
        PolicyError::InvalidManifest("residual.normalization must be a JSON object".into())
    })?;
    for key in obj.keys() {
        if !ALLOWED_RESIDUAL_NORM_KEYS.contains(&key.as_str()) {
            return Err(PolicyError::InvalidManifest(format!(
                "unknown field 'residual.normalization.{key}'; residual normalization is output-only (action_mean, action_std)"
            )));
        }
    }
    let mean_val = obj.get("action_mean").filter(|v| !v.is_null()).ok_or_else(|| {
        PolicyError::InvalidManifest(
            "residual.normalization requires paired 'action_mean' and 'action_std'".into(),
        )
    })?;
    let std_val = obj.get("action_std").filter(|v| !v.is_null()).ok_or_else(|| {
        PolicyError::InvalidManifest(
            "residual.normalization requires paired 'action_mean' and 'action_std'".into(),
        )
    })?;
    let action_mean = parse_f32_vec(mean_val, "residual.normalization.action_mean", action_dim, false)?;
    let action_std = parse_f32_vec(std_val, "residual.normalization.action_std", action_dim, true)?;
    Ok(Some(ResidualActionNorm {
        action_mean,
        action_std,
    }))
}
