use std::path::Path;
use std::time::{Duration, Instant};

use crate::model::{ArmConfig, JointLimit};

use super::super::manifest::{
    validate_chunking_spec, validate_residual_contract, PolicySnapshot, StrictPolicyContract,
};
use super::super::units::{
    denormalize_action_into, normalize_state_into, policy_units_to_rad, rad_to_policy_units,
    JointPermutation,
};
use super::super::vision::monotonic_ms_at;
use super::super::{load_backend, load_residual_backends, PolicyBackend, PolicyError};
use super::chunk_ring::{
    ChunkFreshnessLimits, ChunkRing, ChunkRunContext, ChunkSource, CommitGateDecision,
    CommitGateParams,
};
use super::commit_gate::TicketVerificationContext;
use super::residual::ResidualRuntime;
use super::types::{WarmupInferUs, WARMUP_INFERENCES};

/// Fully validated, preallocated policy inference pipeline ready to step against an arm config.
pub struct PreparedPolicy {
    snapshot: PolicySnapshot,
    contract: StrictPolicyContract,
    backend: Box<dyn PolicyBackend>,
    residual: Option<ResidualRuntime>,
    perm: JointPermutation,
    reordered_limits: Vec<JointLimit>,
    policy_gripper_idx: Option<usize>,
    gripper_bounds: Option<(f32, f32)>,
    policy_state_rad: Vec<f32>,
    infer_in: Vec<f32>,
    infer_out: Vec<f32>,
    step_out_norm: Vec<f32>,
    policy_act_units: Vec<f32>,
    arm_target_rad: Vec<f32>,
    periods_since_replan: usize,
    last_replan_period: Option<u64>,
    staged_period: Option<u64>,
    staged_infer_seq: Option<u64>,
    staged_ready: bool,
    single_step_source: Option<ChunkSource>,
    single_step_seq: u64,
    pub(super) chunk_ring: ChunkRing,
    last_step_sources: Vec<ChunkSource>,
    last_run_ctx: Option<ChunkRunContext>,
    last_commit_slot_expires_at: Option<Instant>,
    last_commit_period_end: Option<Instant>,
    last_commit_handshake_expires_at: Option<Instant>,
}

impl PreparedPolicy {
    /// Construct a validated single-model inference pipeline from an explicit backend and arm config.
    pub fn from_backend(
        snapshot: PolicySnapshot,
        contract: StrictPolicyContract,
        backend: Box<dyn PolicyBackend>,
        config: &ArmConfig,
    ) -> Result<Self, PolicyError> {
        if contract.residual.is_some() || snapshot.residual_model.is_some() {
            return Err(PolicyError::InvalidManifest(
                "residual policy requires both base and residual backends; use prepare_policy or PreparedPolicy::from_backends".into(),
            ));
        }
        Self::from_backends(snapshot, contract, backend, None, config)
    }

    /// Construct a validated single-model or base+residual inference pipeline from explicit backends.
    pub fn from_backends(
        snapshot: PolicySnapshot,
        contract: StrictPolicyContract,
        backend: Box<dyn PolicyBackend>,
        residual_backend: Option<Box<dyn PolicyBackend>>,
        config: &ArmConfig,
    ) -> Result<Self, PolicyError> {
        validate_chunking_spec(contract.chunking, contract.action_dim)?;
        validate_residual_contract(&contract)?;
        if config.dof != contract.action_dim {
            return Err(PolicyError::DimensionMismatch {
                expected: config.dof,
                actual: contract.action_dim,
            });
        }
        if config.limits.len() != contract.action_dim {
            return Err(PolicyError::DimensionMismatch {
                expected: contract.action_dim,
                actual: config.limits.len(),
            });
        }
        let expected_in = contract.expected_input_dim();
        if backend.input_dim() != expected_in {
            return Err(PolicyError::DimensionMismatch {
                expected: expected_in,
                actual: backend.input_dim(),
            });
        }
        let expected_out = contract.expected_output_dim();
        if backend.output_dim() != expected_out {
            return Err(PolicyError::DimensionMismatch {
                expected: expected_out,
                actual: backend.output_dim(),
            });
        }

        let dim = contract.action_dim;
        let residual = match (contract.residual.as_ref(), residual_backend) {
            (Some(spec), Some(res_backend)) => {
                Some(ResidualRuntime::new(spec.clone(), res_backend, expected_in, dim)?)
            }
            (None, None) => {
                if snapshot.residual_model.is_some() {
                    return Err(PolicyError::InvalidManifest(
                        "policy snapshot contains residual model bytes without manifest 'residual' section; use prepare_policy".into(),
                    ));
                }
                None
            }
            (Some(_), None) => {
                return Err(PolicyError::InvalidManifest(
                    "residual policy requires a residual backend; use prepare_policy or PreparedPolicy::from_backends".into(),
                ));
            }
            (None, Some(_)) => {
                return Err(PolicyError::InvalidManifest(
                    "residual backend provided without manifest 'residual' section".into(),
                ));
            }
        };

        let perm = JointPermutation::from_arm_config(&contract, config)?;
        let reordered_limits = perm.reordered_limits(&config.limits)?;
        let policy_gripper_idx = config
            .gripper_index()
            .and_then(|arm_idx| perm.policy_index_for_arm_joint(arm_idx));
        let gripper_bounds = config
            .gripper_policy
            .as_ref()
            .map(|p| (p.closed_rad, p.open_rad));

        let chunk_ring = ChunkRing::new(
            contract.chunking.chunk_size,
            dim,
            contract.chunking.temporal_ensemble_k.is_some(),
        );
        let last_step_sources = Vec::with_capacity(chunk_ring.max_preds);
        Ok(Self {
            snapshot,
            contract,
            backend,
            residual,
            perm,
            reordered_limits,
            policy_gripper_idx,
            gripper_bounds,
            policy_state_rad: vec![0.0; dim],
            infer_in: vec![0.0; expected_in],
            infer_out: vec![0.0; expected_out],
            step_out_norm: vec![0.0; dim],
            policy_act_units: vec![0.0; dim],
            arm_target_rad: vec![0.0; dim],
            periods_since_replan: 0,
            last_replan_period: None,
            staged_period: None,
            staged_infer_seq: None,
            staged_ready: false,
            single_step_source: None,
            single_step_seq: 1,
            chunk_ring,
            last_step_sources,
            last_run_ctx: None,
            last_commit_slot_expires_at: None,
            last_commit_period_end: None,
            last_commit_handshake_expires_at: None,
        })
    }

    pub fn artifact_digest(&self) -> &str {
        &self.snapshot.release_digest
    }

    pub fn backend_name(&self) -> &'static str {
        self.backend.backend_name()
    }

    pub fn contract(&self) -> &StrictPolicyContract {
        &self.contract
    }

    pub fn residual_enabled(&self) -> bool {
        self.residual.is_some()
    }

    /// Drop all cached action-chunk predictions and source metadata, forcing a fresh
    /// inference on the next step.
    pub fn clear_chunk_buffer(&mut self) {
        self.chunk_ring.clear();
        self.periods_since_replan = 0;
        self.last_replan_period = None;
        self.staged_period = None;
        self.staged_infer_seq = None;
        self.staged_ready = false;
        self.single_step_source = None;
        self.last_step_sources.clear();
        self.last_commit_slot_expires_at = None;
        self.last_commit_period_end = None;
        self.last_commit_handshake_expires_at = None;
    }

    /// Strictest contributing source expiry (inclusive: `now > exp`) from the most recent
    /// `commit_gate` `Submit` (`None` for single-step policies or after `Skip` / clear).
    pub fn last_commit_slot_expires_at(&self) -> Option<Instant> {
        self.last_commit_slot_expires_at
    }

    /// Exclusive end instant of the selected control period (`now >= end` is past the slot)
    /// from the most recent chunked `commit_gate` `Submit`.
    pub fn last_commit_period_end(&self) -> Option<Instant> {
        self.last_commit_period_end
    }

    /// Strictest embedding clock-handshake expiry across all contributing chunk sources from
    /// the most recent `commit_gate` `Submit` (`None` when no embedding ticket contributed).
    pub fn last_commit_handshake_expires_at(&self) -> Option<Instant> {
        self.last_commit_handshake_expires_at
    }

    /// Number of future control periods currently buffered in the chunk ring.
    pub fn chunk_buffer_len(&self) -> usize {
        self.chunk_ring.len()
    }

    /// Provenance records of the chunk(s) that contributed to the most recently emitted action.
    pub fn last_step_sources(&self) -> &[ChunkSource] {
        &self.last_step_sources
    }

    /// Clear the whole chunk ring on stop/E-stop, fault, lease change or revocation,
    /// epoch change, or shadow↔live mode switch. Returns `true` if cleared.
    pub fn sync_run_context(&mut self, ctx: ChunkRunContext) -> bool {
        let must_clear = !ctx.active_ok
            || ctx.lease_generation.is_none()
            || self.last_run_ctx.is_some_and(|prev| {
                prev.mode != ctx.mode
                    || prev.epoch_id != ctx.epoch_id
                    || prev.lease_generation != ctx.lease_generation
            });
        self.last_run_ctx = Some(ctx);
        if must_clear {
            self.clear_chunk_buffer();
            return true;
        }
        false
    }

    /// Prune expired or invalidated cached chunks against `limits`. Returns `true` if any
    /// cached prediction or the whole ring was dropped.
    pub fn prune_chunk_buffer(&mut self, limits: &ChunkFreshnessLimits) -> bool {
        let dropped = self.chunk_ring.prune_invalid_or_stale(limits);
        if self.chunk_ring.is_empty() {
            self.periods_since_replan = 0;
            self.last_replan_period = None;
            self.staged_period = None;
            self.staged_infer_seq = None;
            self.staged_ready = false;
        }
        dropped
    }

    /// Test hook: every inference sleeps `delay` first (see
    /// `SandboxState::set_policy_infer_delay_ms`).
    #[doc(hidden)]
    pub fn with_infer_delay(mut self, delay: Duration) -> Self {
        struct Delayed(Box<dyn PolicyBackend>, Duration);
        impl PolicyBackend for Delayed {
            fn backend_name(&self) -> &'static str { self.0.backend_name() }
            fn input_dim(&self) -> usize { self.0.input_dim() }
            fn output_dim(&self) -> usize { self.0.output_dim() }
            fn infer(&mut self, input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
                std::thread::sleep(self.1);
                self.0.infer(input, output)
            }
        }
        let inner = self.backend;
        self.backend = Box::new(Delayed(inner, delay));
        self
    }

    /// Run `n` inferences on the model's input shape and measure them; the first one is
    /// discarded when more than one ran. Stops early once `max_total` has elapsed.
    pub fn warmup(&mut self, n: usize, max_total: Duration) -> Result<WarmupInferUs, PolicyError> {
        let n = n.clamp(1, WARMUP_INFERENCES);
        let mut samples = [0u64; WARMUP_INFERENCES];
        let mut taken = 0usize;
        let started = Instant::now();
        for _ in 0..n {
            let t0 = Instant::now();
            if let Some(ref mut res) = self.residual {
                res.infer_and_combine(
                    self.backend.as_mut(),
                    &self.infer_in,
                    &mut self.infer_out,
                    &self.contract.normalization,
                    &mut self.policy_act_units,
                )?;
            } else {
                self.backend.infer(&self.infer_in, &mut self.infer_out)?;
            }
            samples[taken] = t0.elapsed().as_micros().min(u64::MAX as u128) as u64;
            taken += 1;
            if started.elapsed() >= max_total {
                break;
            }
        }
        self.infer_out.fill(0.0);
        self.policy_act_units.fill(0.0);
        if let Some(ref mut res) = self.residual {
            res.clear_scratch();
        }
        let kept = if taken > 1 { &mut samples[1..taken] } else { &mut samples[..taken] };
        kept.sort_unstable();
        Ok(WarmupInferUs {
            p50: kept[(kept.len() - 1) / 2],
            max: kept[kept.len() - 1],
            n: kept.len() as u64,
        })
    }

    /// Run one full state -> units -> normalize -> infer -> denormalize -> radians -> reorder step.
    pub fn step_infer(&mut self, measured_arm_rad: &[f32]) -> Result<Vec<f32>, PolicyError> {
        self.step_infer_with_vision_periods(measured_arm_rad, None, 1)
    }

    /// Run one inference step advancing the action-chunk timeline by `periods_elapsed` control
    /// periods (clamped to at least 1).
    pub fn step_infer_periods(
        &mut self,
        measured_arm_rad: &[f32],
        periods_elapsed: u32,
    ) -> Result<Vec<f32>, PolicyError> {
        self.step_infer_with_vision_periods(measured_arm_rad, None, periods_elapsed)
    }

    /// Run one full inference step, optionally appending pre-extracted vision features after the
    /// normalized proprioception vector.
    pub fn step_infer_with_vision(
        &mut self,
        measured_arm_rad: &[f32],
        vision_features: Option<&[f32]>,
    ) -> Result<Vec<f32>, PolicyError> {
        self.step_infer_with_vision_periods(measured_arm_rad, vision_features, 1)
    }

    /// Run one full inference step, advancing the action-chunk timeline by `periods_elapsed`
    /// control periods since the previous step (clamped to at least 1).
    pub fn step_infer_with_vision_periods(
        &mut self,
        measured_arm_rad: &[f32],
        vision_features: Option<&[f32]>,
        periods_elapsed: u32,
    ) -> Result<Vec<f32>, PolicyError> {
        let source = ChunkSource::from_joint(Instant::now(), None);
        self.step_infer_with_source(measured_arm_rad, vision_features, periods_elapsed, source, None)
    }

    fn prepare_infer_input(
        &mut self,
        measured_arm_rad: &[f32],
        vision_features: Option<&[f32]>,
    ) -> Result<(), PolicyError> {
        let dim = self.contract.action_dim;
        let vision_dim = self.contract.vision_feature_dim();
        if measured_arm_rad.len() != dim {
            return Err(PolicyError::DimensionMismatch {
                expected: dim,
                actual: measured_arm_rad.len(),
            });
        }
        for (idx, &v) in measured_arm_rad.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "measured_positions[{idx}] is non-finite: {v}"
                )));
            }
        }
        match (vision_dim, vision_features) {
            (0, None) => {}
            (0, Some(vf)) => {
                if !vf.is_empty() {
                    return Err(PolicyError::DimensionMismatch {
                        expected: 0,
                        actual: vf.len(),
                    });
                }
            }
            (expected_v, None) => {
                return Err(PolicyError::DimensionMismatch {
                    expected: expected_v,
                    actual: 0,
                });
            }
            (expected_v, Some(vf)) => {
                if vf.len() != expected_v {
                    return Err(PolicyError::DimensionMismatch {
                        expected: expected_v,
                        actual: vf.len(),
                    });
                }
                for (idx, &v) in vf.iter().enumerate() {
                    if !v.is_finite() {
                        return Err(PolicyError::NonFinite(format!(
                            "vision_features[{idx}] is non-finite: {v}"
                        )));
                    }
                }
            }
        }

        self.perm
            .reorder_arm_to_policy(measured_arm_rad, &mut self.policy_state_rad)?;

        let state_units = rad_to_policy_units(
            &self.policy_state_rad,
            self.contract.unit_mode,
            &self.reordered_limits,
            self.policy_gripper_idx,
            self.gripper_bounds,
        )?;

        if let (Some(mean), Some(std)) = (
            &self.contract.normalization.state_mean,
            &self.contract.normalization.state_std,
        ) {
            normalize_state_into(&state_units, mean, std, &mut self.infer_in[..dim])?;
        } else {
            self.infer_in[..dim].copy_from_slice(&state_units);
        }
        if let Some(vf) = vision_features.filter(|_| vision_dim > 0) {
            self.infer_in[dim..dim + vision_dim].copy_from_slice(vf);
        }
        Ok(())
    }

    /// Run one full inference step with explicit source provenance and optional cached-chunk
    /// freshness/invalidation bounds.
    pub fn step_infer_with_source(
        &mut self,
        measured_arm_rad: &[f32],
        vision_features: Option<&[f32]>,
        periods_elapsed: u32,
        source: ChunkSource,
        freshness: Option<&ChunkFreshnessLimits>,
    ) -> Result<Vec<f32>, PolicyError> {
        let dim = self.contract.action_dim;
        self.prepare_infer_input(measured_arm_rad, vision_features)?;

        let chunking = self.contract.chunking;
        if chunking.chunk_size <= 1 {
            self.last_step_sources.clear();
            if let Some(ref mut res) = self.residual {
                res.infer_and_combine(
                    self.backend.as_mut(),
                    &self.infer_in,
                    &mut self.infer_out,
                    &self.contract.normalization,
                    &mut self.policy_act_units,
                )?;
                return self.finalize_policy_units_target();
            }
            self.backend.infer(&self.infer_in, &mut self.infer_out)?;
            for (idx, &v) in self.infer_out.iter().enumerate() {
                if !v.is_finite() {
                    return Err(PolicyError::NonFinite(format!(
                        "model output[{idx}] is non-finite: {v}"
                    )));
                }
            }
            self.step_out_norm.copy_from_slice(&self.infer_out[..dim]);
        } else {
            if let Some(limits) = freshness {
                self.prune_chunk_buffer(limits);
            }
            let elapsed = periods_elapsed.max(1) as usize;
            let skipped = if self.chunk_ring.is_empty() {
                0
            } else {
                elapsed - 1
            };
            let remaining_after_skip = self.chunk_ring.len().saturating_sub(skipped);
            let next_periods_since_replan = self.periods_since_replan.saturating_add(elapsed);
            let need_replan =
                remaining_after_skip == 0 || next_periods_since_replan >= chunking.replan_every;

            if need_replan {
                self.backend.infer(&self.infer_in, &mut self.infer_out)?;
                for (idx, &v) in self.infer_out.iter().enumerate() {
                    if !v.is_finite() {
                        return Err(PolicyError::NonFinite(format!(
                            "model output[{idx}] is non-finite: {v}"
                        )));
                    }
                }
            }

            // Discard entries for skipped control periods before taking or ensembling the current step.
            self.chunk_ring.discard_front(skipped);

            if need_replan {
                self.chunk_ring.push_chunk(
                    &self.infer_out,
                    None,
                    source,
                    chunking.temporal_ensemble_k.is_none(),
                );
                self.periods_since_replan = 0;
            } else {
                self.periods_since_replan = next_periods_since_replan;
            }

            self.chunk_ring.pop_front_into(
                chunking.temporal_ensemble_k,
                &mut self.step_out_norm,
                &mut self.last_step_sources,
            )?;
        }

        self.finalize_step_target()
    }

    /// Off-lock planning stage for both single-step (`chunk_size == 1`) and chunked
    /// (`chunk_size > 1`) policies: prepares inputs, prunes stale chunk entries, runs backend
    /// inference when due for `sample_period`, and stages the converted candidate target
    /// without consuming the ring slot. Final slot selection, freshness, and provenance checks
    /// run in [`Self::commit_gate`].
    pub fn plan_chunk_step(
        &mut self,
        measured_arm_rad: &[f32],
        vision_features: Option<&[f32]>,
        sample_period: u64,
        mut source: ChunkSource,
        freshness: Option<&ChunkFreshnessLimits>,
    ) -> Result<Option<u64>, PolicyError> {
        let dim = self.contract.action_dim;
        let chunking = self.contract.chunking;
        self.prepare_infer_input(measured_arm_rad, vision_features)?;

        if chunking.chunk_size <= 1 {
            self.staged_ready = false;
            self.staged_period = None;
            self.staged_infer_seq = None;
            self.single_step_source = None;
            if let Some(ref mut res) = self.residual {
                res.infer_and_combine(
                    self.backend.as_mut(),
                    &self.infer_in,
                    &mut self.infer_out,
                    &self.contract.normalization,
                    &mut self.policy_act_units,
                )?;
                let _ = self.finalize_policy_units_target()?;
            } else {
                self.backend.infer(&self.infer_in, &mut self.infer_out)?;
                for (idx, &v) in self.infer_out.iter().enumerate() {
                    if !v.is_finite() {
                        return Err(PolicyError::NonFinite(format!(
                            "model output[{idx}] is non-finite: {v}"
                        )));
                    }
                }
                self.step_out_norm.copy_from_slice(&self.infer_out[..dim]);
                let _ = self.finalize_step_target()?;
            }
            let seq = self.single_step_seq;
            self.single_step_seq = self.single_step_seq.wrapping_add(1).max(1);
            source.infer_seq = seq;
            self.single_step_source = Some(source);
            self.staged_period = Some(sample_period);
            self.staged_infer_seq = Some(seq);
            self.staged_ready = true;
            return Ok(Some(seq));
        }

        if let Some(limits) = freshness {
            self.prune_chunk_buffer(limits);
        }
        self.chunk_ring.advance_to_period(sample_period);

        let need_replan = self.chunk_ring.is_empty()
            || self.chunk_ring.front_period() != Some(sample_period)
            || self.last_replan_period.is_none_or(|rp| {
                sample_period.saturating_sub(rp) >= chunking.replan_every as u64
            });

        let fresh_seq = if need_replan {
            self.backend.infer(&self.infer_in, &mut self.infer_out)?;
            for (idx, &v) in self.infer_out.iter().enumerate() {
                if !v.is_finite() {
                    return Err(PolicyError::NonFinite(format!(
                        "model output[{idx}] is non-finite: {v}"
                    )));
                }
            }
            let seq = self.chunk_ring.push_chunk(
                &self.infer_out,
                Some(sample_period),
                source,
                chunking.temporal_ensemble_k.is_none(),
            );
            self.last_replan_period = Some(sample_period);
            self.periods_since_replan = 0;
            Some(seq)
        } else {
            None
        };

        self.chunk_ring.peek_front_into(
            chunking.temporal_ensemble_k,
            &mut self.step_out_norm,
            &mut self.last_step_sources,
        )?;
        let _ = self.finalize_step_target()?;
        self.staged_period = Some(sample_period);
        self.staged_infer_seq = fresh_seq;
        self.staged_ready = true;
        Ok(fresh_seq)
    }

    fn finalize_step_target(&mut self) -> Result<Vec<f32>, PolicyError> {
        if let (Some(mean), Some(std)) = (
            &self.contract.normalization.action_mean,
            &self.contract.normalization.action_std,
        ) {
            denormalize_action_into(&self.step_out_norm, mean, std, &mut self.policy_act_units)?;
        } else {
            self.policy_act_units.copy_from_slice(&self.step_out_norm);
        }
        self.finalize_policy_units_target()
    }

    fn finalize_policy_units_target(&mut self) -> Result<Vec<f32>, PolicyError> {
        let act_rad = policy_units_to_rad(
            &self.policy_act_units,
            self.contract.unit_mode,
            &self.reordered_limits,
            self.policy_gripper_idx,
            self.gripper_bounds,
        )?;

        self.perm
            .reorder_policy_to_arm(&act_rad, &mut self.arm_target_rad)?;

        for (idx, &v) in self.arm_target_rad.iter().enumerate() {
            if !v.is_finite() {
                return Err(PolicyError::NonFinite(format!(
                    "arm target[{idx}] is non-finite: {v}"
                )));
            }
        }

        Ok(self.arm_target_rad.clone())
    }

    /// Single final commit gate right before servo submission: reads the monotonic clock itself
    /// and runs [`Self::commit_gate`] with that single reading.
    pub fn commit_gate_now(
        &mut self,
        interval_origin: Instant,
        period_ns: u128,
        last_committed_period: Option<u64>,
        params: &CommitGateParams,
    ) -> Result<(CommitGateDecision, Instant), PolicyError> {
        let now = Instant::now();
        let decision = self.commit_gate(now, interval_origin, period_ns, last_committed_period, params)?;
        Ok((decision, now))
    }

    /// Single final commit gate for both single-step (`chunk_size == 1`) and chunked
    /// (`chunk_size > 1`) policies, executed immediately before submitting to
    /// `policy_step_with_vision`:
    ///
    /// (a) Computes `commit_period` from `now`. For `chunk_size > 1`, selects that period's
    ///     slot (discarding passed slots) and skips if already committed/passed or missing;
    ///     for `chunk_size == 1`, consumes the single freshly inferred staged target.
    /// (b) Checks every contributing source age against `now` (`max_fresh_*` for a fresh
    ///     inference from this tick, `max_cached_*` for cached chunk entries). For chunked
    ///     policies, expiry drops the whole chunk and skips submission without failing the run;
    ///     for single-step policies, joint freshness continues to be enforced by the supervisor's
    ///     `STALE_INPUT` fence (keeping single-step live/shadow behaviour unchanged).
    /// (c) Checks provenance (detector model generation, detector target identity, embedding
    ///     ticket identity/invalidation/deadlines) and clears the ring on mismatch.
    pub fn commit_gate(
        &mut self,
        now: Instant,
        interval_origin: Instant,
        period_ns: u128,
        last_committed_period: Option<u64>,
        params: &CommitGateParams,
    ) -> Result<CommitGateDecision, PolicyError> {
        self.last_commit_slot_expires_at = None;
        self.last_commit_period_end = None;
        self.last_commit_handshake_expires_at = None;
        let commit_period = (now
            .saturating_duration_since(interval_origin)
            .as_nanos()
            / period_ns.max(1))
        .min(u64::MAX as u128) as u64;

        let eval_ticket_ctx = params.live_ticket_ctx.as_ref().map(|ctx| {
            let now_armd_ms = params
                .embedding_clock_override_ms
                .unwrap_or_else(|| monotonic_ms_at(now));
            TicketVerificationContext {
                now_armd_ms,
                ..ctx.clone()
            }
        });

        if self.contract.chunking.chunk_size <= 1 {
            let Some(src) = self.single_step_source.filter(|_| self.staged_ready) else {
                self.staged_ready = false;
                return Ok(CommitGateDecision::Skip { commit_period });
            };
            if params.vision_generation.is_some()
                && src.vision_generation != params.vision_generation
            {
                self.clear_chunk_buffer();
                return Ok(CommitGateDecision::Skip { commit_period });
            }
            if let Some(ref cur_target) = params.vision_target {
                if !src.vision_target.is_some_and(|s| s.matches(cur_target)) {
                    self.clear_chunk_buffer();
                    return Ok(CommitGateDecision::Skip { commit_period });
                }
            }
            if let Some(max_v) = params.max_fresh_vision_age_ms {
                if src.vision_captured_at.is_some()
                    && src.vision_deadline(max_v).is_none_or(|dl| now > dl)
                {
                    self.clear_chunk_buffer();
                    return Ok(CommitGateDecision::Skip { commit_period });
                }
            }
            if let (Some(ticket), Some(live_ctx)) =
                (src.embedding_ticket, eval_ticket_ctx.as_ref())
            {
                if ticket.verify_identity_and_horizon(live_ctx, 0).is_err() {
                    self.clear_chunk_buffer();
                    return Ok(CommitGateDecision::Skip { commit_period });
                }
                let hs_rem_ms = ticket
                    .clock_handshake_expires_at_ms()
                    .saturating_sub(live_ctx.now_armd_ms);
                self.last_commit_handshake_expires_at =
                    now.checked_add(Duration::from_millis(hs_rem_ms));
            }
            self.staged_ready = false;
            self.staged_period = None;
            self.staged_infer_seq = None;
            self.single_step_source = None;
            return Ok(CommitGateDecision::Submit {
                target: self.arm_target_rad.clone(),
                commit_period,
            });
        }

        // (a) Select the slot for `commit_period`.
        if last_committed_period.is_some_and(|p| commit_period <= p) {
            self.staged_ready = false;
            return Ok(CommitGateDecision::Skip { commit_period });
        }
        let Some(front_p) = self.chunk_ring.front_period() else {
            self.staged_ready = false;
            return Ok(CommitGateDecision::Skip { commit_period });
        };
        if commit_period < front_p {
            self.staged_ready = false;
            return Ok(CommitGateDecision::Skip { commit_period });
        }
        let offset = (commit_period - front_p) as usize;
        if offset >= self.chunk_ring.len() {
            self.clear_chunk_buffer();
            return Ok(CommitGateDecision::Skip { commit_period });
        }
        if offset > 0 {
            self.chunk_ring.discard_front(offset);
            self.staged_ready = false;
        }

        // (b) & (c) Inspect every contributing source of the selected slot against `now`.
        let te_k = self.contract.chunking.temporal_ensemble_k;
        self.chunk_ring
            .collect_front_sources(te_k, &mut self.last_step_sources);
        if self.last_step_sources.is_empty() {
            self.clear_chunk_buffer();
            return Ok(CommitGateDecision::Skip { commit_period });
        }
        let fresh_seq = self.staged_infer_seq;
        let mut slot_exp: Option<Instant> = None;
        let mut hs_exp: Option<Instant> = None;
        let tighten = |dst: &mut Option<Instant>, cand: Option<Instant>| {
            if let Some(c) = cand {
                *dst = Some(dst.map_or(c, |cur| cur.min(c)));
            }
        };
        for &src in &self.last_step_sources {
            if params.vision_generation.is_some()
                && src.vision_generation != params.vision_generation
            {
                self.clear_chunk_buffer();
                return Ok(CommitGateDecision::Skip { commit_period });
            }
            if let Some(ref cur_target) = params.vision_target {
                if !src.vision_target.is_some_and(|s| s.matches(cur_target)) {
                    self.clear_chunk_buffer();
                    return Ok(CommitGateDecision::Skip { commit_period });
                }
            }
            let is_fresh = fresh_seq.is_some_and(|seq| src.infer_seq == seq);
            let joint_limit = if is_fresh {
                params.max_fresh_joint_age_ms
            } else {
                params.max_cached_joint_age_ms
            };
            let Some(joint_dl) = src.joint_deadline(joint_limit) else {
                self.clear_chunk_buffer();
                return Ok(CommitGateDecision::Skip { commit_period });
            };
            if now > joint_dl {
                self.clear_chunk_buffer();
                return Ok(CommitGateDecision::Skip { commit_period });
            }
            tighten(&mut slot_exp, Some(joint_dl));
            let vision_limit = if is_fresh {
                params.max_fresh_vision_age_ms
            } else {
                params.max_cached_vision_age_ms
            };
            if let Some(max_v) = vision_limit {
                if src.vision_captured_at.is_some() {
                    let Some(vision_dl) = src.vision_deadline(max_v) else {
                        self.clear_chunk_buffer();
                        return Ok(CommitGateDecision::Skip { commit_period });
                    };
                    if now > vision_dl {
                        self.clear_chunk_buffer();
                        return Ok(CommitGateDecision::Skip { commit_period });
                    }
                    tighten(&mut slot_exp, Some(vision_dl));
                }
            }
            if let (Some(ticket), Some(live_ctx)) =
                (src.embedding_ticket, eval_ticket_ctx.as_ref())
            {
                let ticket_horizon = if is_fresh { 0 } else { params.horizon_ms };
                if ticket
                    .verify_identity_and_horizon(live_ctx, ticket_horizon)
                    .is_err()
                {
                    self.clear_chunk_buffer();
                    return Ok(CommitGateDecision::Skip { commit_period });
                }
                let win_dl = ticket
                    .window_oldest_deadline_ms()
                    .min(ticket.window_newest_deadline_ms())
                    .saturating_add(ticket_horizon);
                let win_rem_ms = win_dl.saturating_sub(live_ctx.now_armd_ms);
                tighten(
                    &mut slot_exp,
                    now.checked_add(Duration::from_millis(win_rem_ms)),
                );
                let hs_rem_ms = ticket
                    .clock_handshake_expires_at_ms()
                    .saturating_sub(live_ctx.now_armd_ms);
                tighten(
                    &mut hs_exp,
                    now.checked_add(Duration::from_millis(hs_rem_ms)),
                );
            }
        }
        let period_end_ns = (commit_period as u128)
            .saturating_add(1)
            .saturating_mul(period_ns.max(1));
        let period_end = u64::try_from(period_end_ns)
            .ok()
            .and_then(|ns_u64| interval_origin.checked_add(Duration::from_nanos(ns_u64)));

        let target = if self.staged_ready && self.staged_period == Some(commit_period) {
            self.chunk_ring.consume_front();
            self.arm_target_rad.clone()
        } else {
            self.chunk_ring.pop_front_into(
                te_k,
                &mut self.step_out_norm,
                &mut self.last_step_sources,
            )?;
            self.finalize_step_target()?
        };
        self.staged_ready = false;
        self.staged_period = None;
        self.staged_infer_seq = None;
        self.last_commit_slot_expires_at = slot_exp;
        self.last_commit_period_end = period_end;
        self.last_commit_handshake_expires_at = hs_exp;
        Ok(CommitGateDecision::Submit {
            target,
            commit_period,
        })
    }
}

/// Decode and validate a policy pipeline from already-captured [`PolicySnapshot`] and
/// [`StrictPolicyContract`] bytes without re-reading files from disk.
pub fn prepare_policy_from_snapshot(
    snapshot: PolicySnapshot,
    contract: StrictPolicyContract,
    config: &ArmConfig,
) -> Result<PreparedPolicy, PolicyError> {
    if config.dof != contract.action_dim {
        return Err(PolicyError::DimensionMismatch {
            expected: config.dof,
            actual: contract.action_dim,
        });
    }
    if config.limits.len() != contract.action_dim {
        return Err(PolicyError::DimensionMismatch {
            expected: contract.action_dim,
            actual: config.limits.len(),
        });
    }

    if contract.residual.is_some() {
        let (base_backend, res_backend) = load_residual_backends(&snapshot, &contract)?;
        PreparedPolicy::from_backends(snapshot, contract, base_backend, Some(res_backend), config)
    } else if snapshot.residual_model.is_some() {
        Err(PolicyError::InvalidManifest(
            "policy snapshot carries residual artifact without manifest 'residual' section; use prepare_policy".into(),
        ))
    } else {
        let backend = load_backend(&snapshot, &contract)?;
        PreparedPolicy::from_backend(snapshot, contract, backend, config)
    }
}

/// Load and validate a policy pack from `dir` against `config` without holding any supervisor lock.
pub fn prepare_policy(dir: &Path, config: &ArmConfig) -> Result<PreparedPolicy, PolicyError> {
    let snapshot = PolicySnapshot::load_from_dir(dir)?;
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes)?;
    prepare_policy_from_snapshot(snapshot, contract, config)
}
