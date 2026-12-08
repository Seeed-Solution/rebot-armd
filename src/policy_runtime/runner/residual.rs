//! Preallocated joint-space residual RL execution stage shared by warmup and both runner paths.

use super::super::manifest::{NormalizationStats, ResidualPolicySpec};
use super::super::units::denormalize_action_into;
use super::super::{PolicyBackend, PolicyError};

/// Residual inference backend and preallocated scratch buffers (zero heap allocation per step).
pub(super) struct ResidualRuntime {
    backend: Box<dyn PolicyBackend>,
    spec: ResidualPolicySpec,
    infer_in: Vec<f32>,
    raw_out: Vec<f32>,
    denorm_out: Vec<f32>,
}

impl ResidualRuntime {
    pub(super) fn new(
        spec: ResidualPolicySpec,
        backend: Box<dyn PolicyBackend>,
        base_input_dim: usize,
        action_dim: usize,
    ) -> Result<Self, PolicyError> {
        let expected_in = spec
            .expected_input_dim(base_input_dim, action_dim)
            .ok_or_else(|| PolicyError::InvalidManifest("residual input width overflow".into()))?;
        if backend.input_dim() != expected_in {
            return Err(PolicyError::DimensionMismatch {
                expected: expected_in,
                actual: backend.input_dim(),
            });
        }
        if backend.output_dim() != action_dim {
            return Err(PolicyError::DimensionMismatch {
                expected: action_dim,
                actual: backend.output_dim(),
            });
        }
        Ok(Self {
            backend,
            spec,
            infer_in: vec![0.0; expected_in],
            raw_out: vec![0.0; action_dim],
            denorm_out: vec![0.0; action_dim],
        })
    }

    pub(super) fn clear_scratch(&mut self) {
        self.infer_in.fill(0.0);
        self.raw_out.fill(0.0);
        self.denorm_out.fill(0.0);
    }

    /// Execute base + residual inference, independent denormalization, finiteness checks,
    /// scaling (checked before clamp), signed per-axis clamping, and summation in `f32`
    /// into `out_policy_units`.
    ///
    /// Runs and validates residual inference even when `scale` is `0.0`.
    pub(super) fn infer_and_combine(
        &mut self,
        base_backend: &mut dyn PolicyBackend,
        obs_in: &[f32],
        base_raw: &mut [f32],
        base_norm: &NormalizationStats,
        out_policy_units: &mut [f32],
    ) -> Result<(), PolicyError> {
        let dim = self.raw_out.len();
        if base_raw.len() != dim {
            return Err(PolicyError::DimensionMismatch {
                expected: dim,
                actual: base_raw.len(),
            });
        }
        if out_policy_units.len() != dim {
            return Err(PolicyError::DimensionMismatch {
                expected: dim,
                actual: out_policy_units.len(),
            });
        }

        // 1. Infer base and check raw output finiteness.
        base_backend.infer(obs_in, base_raw)?;
        for (idx, &v) in base_raw.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "base model output[{idx}] is non-finite: {v}"
                )));
            }
        }

        // 2. Assemble residual input: `obs_in` or `[obs_in, base_raw]`.
        let obs_len = obs_in.len();
        self.infer_in[..obs_len].copy_from_slice(obs_in);
        if self.spec.input_includes_base_action {
            self.infer_in[obs_len..obs_len + dim].copy_from_slice(base_raw);
        }

        // 3. Always run and validate residual inference, even when `scale == 0.0`.
        self.backend.infer(&self.infer_in, &mut self.raw_out)?;
        for (idx, &v) in self.raw_out.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "residual model output[{idx}] is non-finite: {v}"
                )));
            }
        }

        // 4. Independently denormalize base and residual into base policy's declared units.
        if let (Some(mean), Some(std)) = (&base_norm.action_mean, &base_norm.action_std) {
            denormalize_action_into(base_raw, mean, std, out_policy_units)?;
        } else {
            out_policy_units.copy_from_slice(base_raw);
        }
        for (idx, &v) in out_policy_units.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "denormalized base output[{idx}] is non-finite: {v}"
                )));
            }
        }

        if let Some(ref norm) = self.spec.normalization {
            denormalize_action_into(
                &self.raw_out,
                &norm.action_mean,
                &norm.action_std,
                &mut self.denorm_out,
            )?;
        } else {
            self.denorm_out.copy_from_slice(&self.raw_out);
        }
        for (idx, &v) in self.denorm_out.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "denormalized residual output[{idx}] is non-finite: {v}"
                )));
            }
        }

        // 5. Scale (check finiteness BEFORE clamp), signed per-axis clamp, and add in `f32`.
        for i in 0..dim {
            let base_u = out_policy_units[i];
            let res_u = self.denorm_out[i];
            let scaled = self.spec.scale[i] * res_u;
            if !scaled.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "scaled residual[{i}] is non-finite: {scaled}"
                )));
            }
            let max_r = self.spec.max_residual[i];
            let clamped = scaled.clamp(-max_r, max_r);
            let combined = base_u + clamped;
            if !combined.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "combined residual action[{i}] is non-finite: {combined}"
                )));
            }
            out_policy_units[i] = combined;
        }

        Ok(())
    }
}
