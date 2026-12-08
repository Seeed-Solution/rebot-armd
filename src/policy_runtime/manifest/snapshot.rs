use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};

use serde_json::Value;

use crate::gravity::Sha256;

use super::mlp::RMLP_MAGIC;
use super::onnx::reject_external_onnx_data;
use super::residual::parse_residual_model_file;
use super::{
    PolicyError, PolicySnapshot, ResidualModelSnapshot, MAX_MODEL_BYTES, MAX_POLICY_JSON_BYTES,
};

impl PolicySnapshot {
    /// Load `policy.json` and the referenced `model_file` once into memory.
    ///
    /// Enforces safe relative paths (rejecting absolute paths, `..`, and symlink escapes),
    /// rejects empty files and files exceeding size caps, rejects ONNX external tensor data,
    /// and computes the deterministic release digest from the exact in-memory bytes.
    pub fn load_from_dir(dir: &Path) -> Result<Self, PolicyError> {
        let dir_canon = fs::canonicalize(dir).map_err(|e| {
            PolicyError::Io(format!("cannot resolve policy directory '{}': {e}", dir.display()))
        })?;
        if !dir_canon.is_dir() {
            return Err(PolicyError::InvalidPath(format!(
                "policy path is not a directory: {}",
                dir_canon.display()
            )));
        }

        let policy_json_path = dir_canon.join("policy.json");
        let policy_json_canon = fs::canonicalize(&policy_json_path).map_err(|e| {
            PolicyError::Io(format!(
                "cannot resolve policy manifest '{}': {e}",
                policy_json_path.display()
            ))
        })?;
        if !policy_json_canon.starts_with(&dir_canon) || !policy_json_canon.is_file() {
            return Err(PolicyError::InvalidPath(format!(
                "policy.json '{}' escapes directory or is not a file",
                policy_json_canon.display()
            )));
        }

        let policy_json_bytes = read_bounded_file(&policy_json_canon, MAX_POLICY_JSON_BYTES, "policy.json")?;
        let raw_manifest: Value = serde_json::from_slice(&policy_json_bytes)
            .map_err(|e| PolicyError::InvalidManifest(format!("invalid JSON in policy.json: {e}")))?;
        let obj = raw_manifest
            .as_object()
            .ok_or_else(|| PolicyError::InvalidManifest("policy.json must be a JSON object".into()))?;

        let model_file = parse_model_file(obj)?;
        let (model_canon, model_rel_posix) =
            resolve_safe_relative_file(&dir_canon, &model_file, "model_file")?;
        let model_bytes = read_bounded_file(&model_canon, MAX_MODEL_BYTES, &model_rel_posix)?;

        let (residual_model, release_digest) = match obj.get("residual") {
            None | Some(Value::Null) => {
                if is_onnx_artifact(&model_rel_posix, &model_bytes) {
                    reject_external_onnx_data(&model_bytes)?;
                }
                let digest =
                    compute_release_digest(&policy_json_bytes, &model_bytes, &model_rel_posix);
                (None, digest)
            }
            Some(res_val) => {
                let res_obj = res_val.as_object().ok_or_else(|| {
                    PolicyError::InvalidManifest("residual must be a JSON object".into())
                })?;
                let res_model_file = parse_residual_model_file(res_obj)?;
                let (res_canon, res_rel_posix) =
                    resolve_safe_relative_file(&dir_canon, &res_model_file, "residual.model_file")?;
                if res_canon == model_canon
                    || res_rel_posix == model_rel_posix
                    || same_file_identity(&model_canon, &res_canon)
                {
                    return Err(PolicyError::InvalidPath(format!(
                        "residual.model_file {res_model_file:?} must not alias base model_file {model_file:?}"
                    )));
                }
                if res_canon == policy_json_canon
                    || same_file_identity(&policy_json_canon, &res_canon)
                {
                    return Err(PolicyError::InvalidPath(
                        "residual.model_file must not alias policy.json".into(),
                    ));
                }
                let res_bytes = read_bounded_file(&res_canon, MAX_MODEL_BYTES, &res_rel_posix)?;
                let digest = compute_residual_release_digest(
                    &policy_json_bytes,
                    &model_bytes,
                    &model_rel_posix,
                    &res_bytes,
                    &res_rel_posix,
                );
                (
                    Some(ResidualModelSnapshot {
                        model_rel_posix: res_rel_posix,
                        model_bytes: res_bytes,
                    }),
                    digest,
                )
            }
        };

        Ok(Self {
            dir_path: dir_canon,
            policy_json_bytes,
            model_rel_posix,
            model_bytes,
            residual_model,
            release_digest,
        })
    }
}

fn is_onnx_artifact(model_rel_posix: &str, model_bytes: &[u8]) -> bool {
    let lower = model_rel_posix.to_ascii_lowercase();
    if model_bytes.starts_with(RMLP_MAGIC) || lower.ends_with(".rmlp") || lower.ends_with(".mlp.json") {
        return false;
    }
    lower.ends_with(".onnx")
}

fn read_bounded_file(path: &Path, max_bytes: usize, label: &str) -> Result<Vec<u8>, PolicyError> {
    let file = File::open(path)
        .map_err(|e| PolicyError::Io(format!("failed to open {label} ('{}'): {e}", path.display())))?;
    let meta = file
        .metadata()
        .map_err(|e| PolicyError::Io(format!("failed to stat {label} ('{}'): {e}", path.display())))?;
    if !meta.is_file() {
        return Err(PolicyError::InvalidPath(format!("{label} is not a regular file")));
    }
    if meta.len() == 0 {
        return Err(PolicyError::InvalidArtifact(format!("{label} is empty")));
    }
    if meta.len() > max_bytes as u64 {
        return Err(PolicyError::ResourceBudget(format!(
            "{label} size ({} bytes) exceeds maximum allowed ({max_bytes} bytes)",
            meta.len()
        )));
    }

    let mut buf = Vec::with_capacity((meta.len() as usize).min(max_bytes));
    let mut limited = file.take((max_bytes as u64) + 1);
    limited
        .read_to_end(&mut buf)
        .map_err(|e| PolicyError::Io(format!("failed to read {label}: {e}")))?;

    if buf.is_empty() {
        return Err(PolicyError::InvalidArtifact(format!("{label} is empty")));
    }
    if buf.len() > max_bytes {
        return Err(PolicyError::ResourceBudget(format!(
            "{label} exceeds maximum allowed size ({max_bytes} bytes)"
        )));
    }
    Ok(buf)
}

pub(super) fn parse_model_file(obj: &serde_json::Map<String, Value>) -> Result<String, PolicyError> {
    match obj.get("model_file") {
        None => Ok("model.onnx".to_string()),
        Some(v) => {
            let s = v.as_str().ok_or_else(|| {
                PolicyError::InvalidManifest("model_file must be a non-empty string".into())
            })?;
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err(PolicyError::InvalidManifest("model_file must not be empty".into()));
            }
            if trimmed != s {
                return Err(PolicyError::InvalidPath(format!(
                    "model_file must not have leading/trailing whitespace: {s:?}"
                )));
            }
            Ok(trimmed.to_string())
        }
    }
}

fn same_file_identity(a: &Path, b: &Path) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        match (fs::metadata(a), fs::metadata(b)) {
            (Ok(ma), Ok(mb)) => ma.dev() == mb.dev() && ma.ino() == mb.ino(),
            _ => false,
        }
    }
    #[cfg(not(unix))]
    {
        let _ = (a, b);
        false
    }
}

fn resolve_safe_relative_file(
    dir_canon: &Path,
    rel: &str,
    label: &str,
) -> Result<(PathBuf, String), PolicyError> {
    if rel.contains('\0') || rel.starts_with('/') || rel.starts_with('\\') {
        return Err(PolicyError::InvalidPath(format!(
            "{label} must be a safe relative path, got {rel:?}"
        )));
    }
    // Reject Windows-style drive prefixes on all platforms for consistent cross-platform safety.
    let bytes = rel.as_bytes();
    if bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':' {
        return Err(PolicyError::InvalidPath(format!(
            "{label} must not contain a drive prefix, got {rel:?}"
        )));
    }

    let rel_path = Path::new(rel);
    if rel_path.is_absolute() {
        return Err(PolicyError::InvalidPath(format!(
            "{label} must be relative, got {rel:?}"
        )));
    }
    for comp in rel_path.components() {
        match comp {
            Component::Normal(_) | Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(PolicyError::InvalidPath(format!(
                    "{label} contains forbidden path component: {rel:?}"
                )));
            }
        }
    }

    let joined = dir_canon.join(rel_path);
    let model_canon = fs::canonicalize(&joined).map_err(|e| {
        PolicyError::Io(format!(
            "{label} '{}' not found or cannot be resolved: {e}",
            joined.display()
        ))
    })?;
    let stripped = model_canon.strip_prefix(dir_canon).map_err(|_| {
        PolicyError::InvalidPath(format!(
            "{label} {rel:?} escapes policy directory '{}'",
            dir_canon.display()
        ))
    })?;
    if stripped.as_os_str().is_empty() || !model_canon.is_file() {
        return Err(PolicyError::InvalidPath(format!(
            "{label} {rel:?} is not a file inside policy directory"
        )));
    }

    let posix_parts: Vec<String> = stripped
        .components()
        .map(|c| match c {
            Component::Normal(os) => os.to_string_lossy().into_owned(),
            other => other.as_os_str().to_string_lossy().into_owned(),
        })
        .collect();
    Ok((model_canon, posix_parts.join("/")))
}

/// Deterministic SHA-256 digest matching `rebot_companion/release_gate.py` lines 273-293 byte-for-byte.
pub fn compute_release_digest(
    policy_json_bytes: &[u8],
    model_bytes: &[u8],
    model_rel_posix: &str,
) -> String {
    let mut hasher = Sha256::new();
    for (rel_name, content) in [("policy.json", policy_json_bytes), (model_rel_posix, model_bytes)] {
        hasher.update(rel_name.as_bytes());
        hasher.update(b"\x00");
        let len_str = content.len().to_string();
        hasher.update(len_str.as_bytes());
        hasher.update(b"\x00");
        hasher.update(content);
    }
    hasher.finalize_hex()
}

/// Deterministic 3-entry SHA-256 digest for residual bundles in order `policy.json`, base, residual.
pub fn compute_residual_release_digest(
    policy_json_bytes: &[u8],
    model_bytes: &[u8],
    model_rel_posix: &str,
    residual_bytes: &[u8],
    residual_rel_posix: &str,
) -> String {
    let mut hasher = Sha256::new();
    for (rel_name, content) in [
        ("policy.json", policy_json_bytes),
        (model_rel_posix, model_bytes),
        (residual_rel_posix, residual_bytes),
    ] {
        hasher.update(rel_name.as_bytes());
        hasher.update(b"\x00");
        let len_str = content.len().to_string();
        hasher.update(len_str.as_bytes());
        hasher.update(b"\x00");
        hasher.update(content);
    }
    hasher.finalize_hex()
}
