use std::time::{Duration, Instant};

use crate::supervisor::SupervisorInner;

use super::super::manifest::{VideoEmbeddingSpec, VisionStalePolicy, VisionTargetLostPolicy};
use super::super::release_gate::VerifiedReleaseGate;
use super::super::vision::{
    extract_top1_target, monotonic_ms_at, DetectorTargetIdentity, HubCommitGuard,
    VisionFeatureCollector,
};
use super::super::PolicyError;
use super::chunk_ring::{CommitGateDecision, CommitGateParams};
use super::prepared::PreparedPolicy;

/// Immutable per-step inference ticket captured before inference and re-verified
/// synchronously inside the target-commit critical section before emitting any target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InferenceTicket {
    policy_instance_id: u64,
    lease_generation: u64,
    producer_epoch: u64,
    model_generation: Option<u64>,
    invalidation_generation: u64,
    clock_handshake_generation: u64,
    clock_handshake_expires_at_ms: u64,
    window_newest_deadline_ms: u64,
    window_oldest_deadline_ms: u64,
}

impl InferenceTicket {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        policy_instance_id: u64,
        lease_generation: u64,
        producer_epoch: u64,
        model_generation: Option<u64>,
        invalidation_generation: u64,
        clock_handshake_generation: u64,
        clock_handshake_expires_at_ms: u64,
        window_newest_deadline_ms: u64,
        window_oldest_deadline_ms: u64,
    ) -> Self {
        Self {
            policy_instance_id,
            lease_generation,
            producer_epoch,
            model_generation,
            invalidation_generation,
            clock_handshake_generation,
            clock_handshake_expires_at_ms,
            window_newest_deadline_ms,
            window_oldest_deadline_ms,
        }
    }

    pub fn policy_instance_id(&self) -> u64 {
        self.policy_instance_id
    }

    pub fn lease_generation(&self) -> u64 {
        self.lease_generation
    }

    pub fn producer_epoch(&self) -> u64 {
        self.producer_epoch
    }

    pub fn model_generation(&self) -> Option<u64> {
        self.model_generation
    }

    pub fn invalidation_generation(&self) -> u64 {
        self.invalidation_generation
    }

    pub fn clock_handshake_generation(&self) -> u64 {
        self.clock_handshake_generation
    }

    pub fn clock_handshake_expires_at_ms(&self) -> u64 {
        self.clock_handshake_expires_at_ms
    }

    pub fn window_newest_deadline_ms(&self) -> u64 {
        self.window_newest_deadline_ms
    }

    pub fn window_oldest_deadline_ms(&self) -> u64 {
        self.window_oldest_deadline_ms
    }

    pub fn verify(&self, live: &TicketVerificationContext) -> Result<(), TicketViolation> {
        self.verify_identity_and_horizon(live, 0)
    }

    /// Verify all identity, lease, epoch, generation, invalidation, and clock-handshake fields
    /// strictly, allowing the observation window deadlines to cover up to `horizon_ms` of
    /// open-loop chunk playback.
    pub fn verify_identity_and_horizon(
        &self,
        live: &TicketVerificationContext,
        horizon_ms: u64,
    ) -> Result<(), TicketViolation> {
        if live.policy_instance_id != Some(self.policy_instance_id) {
            return Err(TicketViolation::PolicyInstanceMismatch {
                expected: self.policy_instance_id,
                actual: live.policy_instance_id,
            });
        }
        if live.lease_generation != Some(self.lease_generation) {
            return Err(TicketViolation::LeaseGenerationMismatch {
                expected: self.lease_generation,
                actual: live.lease_generation,
            });
        }
        if live.producer_epoch != Some(self.producer_epoch) {
            return Err(TicketViolation::ProducerEpochMismatch {
                expected: self.producer_epoch,
                actual: live.producer_epoch,
            });
        }
        if live.model_generation != self.model_generation {
            return Err(TicketViolation::ModelGenerationMismatch {
                expected: self.model_generation,
                actual: live.model_generation,
            });
        }
        if live.invalidation_generation != self.invalidation_generation {
            return Err(TicketViolation::InvalidationGenerationMismatch {
                expected: self.invalidation_generation,
                actual: live.invalidation_generation,
            });
        }
        if live.clock_handshake_generation != self.clock_handshake_generation {
            return Err(TicketViolation::ClockHandshakeGenerationMismatch {
                expected: self.clock_handshake_generation,
                actual: live.clock_handshake_generation,
            });
        }
        if live.now_armd_ms > self.clock_handshake_expires_at_ms {
            return Err(TicketViolation::ClockHandshakeExpired {
                now_ms: live.now_armd_ms,
                expires_at_ms: self.clock_handshake_expires_at_ms,
            });
        }
        let newest_limit = self.window_newest_deadline_ms.saturating_add(horizon_ms);
        if live.now_armd_ms > newest_limit {
            return Err(TicketViolation::WindowNewestExpired {
                now_ms: live.now_armd_ms,
                deadline_ms: newest_limit,
            });
        }
        let oldest_limit = self.window_oldest_deadline_ms.saturating_add(horizon_ms);
        if live.now_armd_ms > oldest_limit {
            return Err(TicketViolation::WindowOldestExpired {
                now_ms: live.now_armd_ms,
                deadline_ms: oldest_limit,
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TicketVerificationContext {
    pub policy_instance_id: Option<u64>,
    pub lease_generation: Option<u64>,
    pub producer_epoch: Option<u64>,
    pub model_generation: Option<u64>,
    pub invalidation_generation: u64,
    pub clock_handshake_generation: u64,
    pub now_armd_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TicketViolation {
    PolicyInstanceMismatch { expected: u64, actual: Option<u64> },
    LeaseGenerationMismatch { expected: u64, actual: Option<u64> },
    ProducerEpochMismatch { expected: u64, actual: Option<u64> },
    ModelGenerationMismatch { expected: Option<u64>, actual: Option<u64> },
    InvalidationGenerationMismatch { expected: u64, actual: u64 },
    ClockHandshakeGenerationMismatch { expected: u64, actual: u64 },
    ClockHandshakeExpired { now_ms: u64, expires_at_ms: u64 },
    WindowNewestExpired { now_ms: u64, deadline_ms: u64 },
    WindowOldestExpired { now_ms: u64, deadline_ms: u64 },
}

impl TicketViolation {
    pub fn code(&self) -> &'static str {
        match self {
            Self::PolicyInstanceMismatch { .. } => "POLICY_INSTANCE_CHANGED",
            Self::LeaseGenerationMismatch { .. } => "LEASE_LOST",
            Self::ProducerEpochMismatch { .. } => "PRODUCER_EPOCH_CHANGED",
            Self::ModelGenerationMismatch { .. } => "VISION_GENERATION_CHANGED",
            Self::InvalidationGenerationMismatch { .. } => "WINDOW_INVALIDATED",
            Self::ClockHandshakeGenerationMismatch { .. } => "HANDSHAKE_MISMATCH",
            Self::ClockHandshakeExpired { .. } => "HANDSHAKE_EXPIRED",
            Self::WindowNewestExpired { .. } | Self::WindowOldestExpired { .. } => "VISION_STALE",
        }
    }

    pub fn message(&self) -> String {
        match self {
            Self::PolicyInstanceMismatch { expected, actual } => format!(
                "InferenceTicket policy_instance_id changed mid-inference (expected {expected}, got {actual:?})"
            ),
            Self::LeaseGenerationMismatch { expected, actual } => format!(
                "InferenceTicket lease_generation changed mid-inference (expected {expected}, got {actual:?})"
            ),
            Self::ProducerEpochMismatch { expected, actual } => format!(
                "InferenceTicket producer_epoch changed mid-inference (expected {expected}, got {actual:?})"
            ),
            Self::ModelGenerationMismatch { expected, actual } => format!(
                "InferenceTicket model_generation changed mid-inference (expected {expected:?}, got {actual:?})"
            ),
            Self::InvalidationGenerationMismatch { expected, actual } => format!(
                "InferenceTicket invalidation_generation changed mid-inference (expected {expected}, got {actual})"
            ),
            Self::ClockHandshakeGenerationMismatch { expected, actual } => format!(
                "InferenceTicket clock_handshake_generation changed mid-inference (expected {expected}, got {actual})"
            ),
            Self::ClockHandshakeExpired { now_ms, expires_at_ms } => format!(
                "InferenceTicket clock handshake expired before commit ({now_ms} ms > {expires_at_ms} ms)"
            ),
            Self::WindowNewestExpired { now_ms, deadline_ms } => format!(
                "InferenceTicket window_newest_deadline_ms expired before commit ({now_ms} ms > {deadline_ms} ms)"
            ),
            Self::WindowOldestExpired { now_ms, deadline_ms } => format!(
                "InferenceTicket window_oldest_deadline_ms expired before commit ({now_ms} ms > {deadline_ms} ms)"
            ),
        }
    }
}

pub(super) fn active_run_lease_generation(inner: &SupervisorInner, action_id: u64) -> Option<u64> {
    let run = inner.policy_run.as_ref().filter(|r| r.action_id == action_id)?;
    let lease_gen = inner.active_lease.as_ref().map(|l| l.generation)?;
    (run.lease_generation == lease_gen).then_some(lease_gen)
}

pub(super) enum FinalCommitGateOutcome {
    Submit {
        target: Vec<f32>,
        commit_period: u64,
        gate_now: Instant,
        eval_now_ms: u64,
        input_age_ms: Option<u64>,
        post_vision_age_ms: Option<u64>,
    },
    Skip,
    Hold,
    Finish(&'static str),
    Fail {
        reason: &'static str,
        message: String,
    },
}

/// Single synchronous final commit gate shared by BOTH legacy (`spawn_policy_runner`) and
/// RT-executor (`executor_commit_gate`) owners.
///
/// Acquires the latest detector snapshot (`collector.latest()`) BEFORE reading `gate_now` ONCE,
/// then enforces deadline, coherent latest-frame detector timestamp / staleness / generation /
/// target-lost disposition (`Hold` / `Stop` / `ZeroFeatures`), pre-inference detector staleness,
/// current-tick embedding `InferenceTicket` (with `is_unbroken_active_renewal_at(..., eval_now_ms)`),
/// and `prepared.commit_gate(gate_now, ...)` with zero intervening clock reads or extra snapshots.
#[allow(clippy::too_many_arguments)]
pub(super) fn evaluate_final_commit_gate(
    prepared: &mut PreparedPolicy,
    deadline: Option<Instant>,
    interval_origin_std: Instant,
    period_ns: u128,
    last_committed_period: Option<u64>,
    max_fresh_joint_age_ms: u64,
    max_source_joint_age_ms: u64,
    max_fresh_vision_age_ms: Option<u64>,
    max_source_vision_age_ms: Option<u64>,
    horizon_ms: u64,
    video_embedding_spec: Option<&VideoEmbeddingSpec>,
    vision_spec: Option<&super::manifest::VisionFeatureSpec>,
    hub_guard: Option<&HubCommitGuard<'_>>,
    live_lease: Option<u64>,
    collector: Option<&VisionFeatureCollector>,
    locked_generation: Option<u64>,
    base_input_age_ms: Option<u64>,
    captured_at: Instant,
    vision_captured_at: Option<Instant>,
    vision_target: Option<DetectorTargetIdentity>,
    emb_ticket: Option<&InferenceTicket>,
    emb_mapped_and_unc_ms: Option<(u64, u64)>,
) -> FinalCommitGateOutcome {
    // Acquire the detector frame snapshot BEFORE sampling `gate_now` so lock acquisition and
    // frame cloning cannot move the sampled instant behind a period boundary.
    let latest_detector_frame = if video_embedding_spec.is_none() {
        collector.and_then(VisionFeatureCollector::latest)
    } else {
        None
    };

    let gate_now = Instant::now();
    if deadline.is_some_and(|dl| gate_now >= dl) {
        prepared.clear_chunk_buffer();
        return FinalCommitGateOutcome::Finish("MAX_SECONDS");
    }

    // 1. Single coherent detector snapshot check: timestamp presence, latest-frame and
    //    pre-inference staleness (exact Instant deadlines), model_generation, and target-lost disposition.
    let commit_vision_target = if video_embedding_spec.is_none() {
        if let (Some(spec), Some(vis_cap)) = (vision_spec, vision_captured_at) {
            if vis_cap
                .checked_add(Duration::from_millis(spec.max_staleness_ms))
                .is_none_or(|dl| gate_now > dl)
            {
                let age_ms = gate_now
                    .saturating_duration_since(vis_cap)
                    .as_millis()
                    .min(u64::MAX as u128) as u64;
                prepared.clear_chunk_buffer();
                return match spec.on_stale {
                    VisionStalePolicy::Stop => FinalCommitGateOutcome::Fail {
                        reason: "VISION_STALE",
                        message: format!(
                            "Vision frame became stale before step commit ({age_ms} ms > {} ms)",
                            spec.max_staleness_ms
                        ),
                    },
                    VisionStalePolicy::Hold => FinalCommitGateOutcome::Hold,
                };
            }
        }
        if let (Some(spec), Some(ref frame)) = (vision_spec, &latest_detector_frame) {
            let Some(frame_cap) = frame.captured_at else {
                prepared.clear_chunk_buffer();
                return match spec.on_stale {
                    VisionStalePolicy::Stop => FinalCommitGateOutcome::Fail {
                        reason: "VISION_TIMESTAMP_MISSING",
                        message: format!(
                            "Vision frame {} has no capture timestamp before step commit",
                            frame.frame_id
                        ),
                    },
                    VisionStalePolicy::Hold => FinalCommitGateOutcome::Hold,
                };
            };
            if frame_cap
                .checked_add(Duration::from_millis(spec.max_staleness_ms))
                .is_none_or(|dl| gate_now > dl)
            {
                let latest_age_ms = gate_now
                    .saturating_duration_since(frame_cap)
                    .as_millis()
                    .min(u64::MAX as u128) as u64;
                prepared.clear_chunk_buffer();
                return match spec.on_stale {
                    VisionStalePolicy::Stop => FinalCommitGateOutcome::Fail {
                        reason: "VISION_STALE",
                        message: format!(
                            "Latest vision frame {} is stale before step commit ({latest_age_ms} ms > {} ms)",
                            frame.frame_id, spec.max_staleness_ms
                        ),
                    },
                    VisionStalePolicy::Hold => FinalCommitGateOutcome::Hold,
                };
            }
            if spec.require_model_generation && frame.model_generation != locked_generation {
                prepared.clear_chunk_buffer();
                let (reason, message) = match frame.model_generation {
                    None => (
                        "VISION_GENERATION_MISSING",
                        format!(
                            "Vision frame {} missing required model_generation before step commit",
                            frame.frame_id
                        ),
                    ),
                    Some(new_gen) => (
                        "VISION_GENERATION_CHANGED",
                        format!(
                            "Vision model generation changed from {} to {new_gen} before step commit",
                            locked_generation
                                .map_or_else(|| "none".to_string(), |g| g.to_string())
                        ),
                    ),
                };
                return FinalCommitGateOutcome::Fail { reason, message };
            }
            match extract_top1_target(frame, spec) {
                Some((_, id)) => Some(id),
                None => match spec.on_target_lost {
                    VisionTargetLostPolicy::ZeroFeatures => Some(DetectorTargetIdentity::Absent),
                    VisionTargetLostPolicy::Hold => {
                        prepared.clear_chunk_buffer();
                        return FinalCommitGateOutcome::Hold;
                    }
                    VisionTargetLostPolicy::Stop => {
                        prepared.clear_chunk_buffer();
                        return FinalCommitGateOutcome::Fail {
                            reason: "TARGET_LOST",
                            message: match spec.target_label {
                                Some(ref label) => format!(
                                    "Target '{label}' lost in vision frame {} before step commit",
                                    frame.frame_id
                                ),
                                None => format!(
                                    "No valid detection above min_score {} in frame {} before step commit",
                                    spec.min_score, frame.frame_id
                                ),
                            },
                        };
                    }
                },
            }
        } else {
            vision_target
        }
    } else {
        vision_target
    };

    // 2. Current-tick embedding `InferenceTicket` verification at `gate_now` (preserving
    //    `is_unbroken_active_renewal_at`, `on_stale=hold`, `ClockHandshakeExpired`, and `Stop`).
    let embedding_clock_override_ms = hub_guard.and_then(HubCommitGuard::test_now_ms);
    let eval_now_ms = embedding_clock_override_ms.unwrap_or_else(|| monotonic_ms_at(gate_now));
    let commit_ticket_ctx = hub_guard.map(|guard| {
        let live_hub = guard.live_ticket_state_at(eval_now_ms);
        TicketVerificationContext {
            policy_instance_id: live_hub.policy_instance_id,
            lease_generation: live_lease,
            producer_epoch: live_hub.producer_epoch,
            model_generation: live_hub.model_generation,
            invalidation_generation: live_hub.invalidation_generation,
            clock_handshake_generation: live_hub.clock_handshake_generation,
            now_armd_ms: eval_now_ms,
        }
    });
    let hold_on_stale =
        video_embedding_spec.is_some_and(|s| s.on_stale == VisionStalePolicy::Hold);
    if let (Some(ticket), Some(guard), Some(ref ctx)) =
        (emb_ticket, hub_guard, &commit_ticket_ctx)
    {
        match ticket.verify(ctx) {
            Ok(()) => {}
            Err(TicketViolation::ClockHandshakeGenerationMismatch { expected, actual }) => {
                prepared.clear_chunk_buffer();
                if actual != 0 && guard.is_unbroken_active_renewal_at(expected, eval_now_ms) {
                    return FinalCommitGateOutcome::Hold;
                }
                if eval_now_ms > ticket.clock_handshake_expires_at_ms() {
                    let exp = TicketViolation::ClockHandshakeExpired {
                        now_ms: eval_now_ms,
                        expires_at_ms: ticket.clock_handshake_expires_at_ms(),
                    };
                    return FinalCommitGateOutcome::Fail {
                        reason: exp.code(),
                        message: exp.message(),
                    };
                }
                let v = TicketViolation::ClockHandshakeGenerationMismatch { expected, actual };
                return FinalCommitGateOutcome::Fail {
                    reason: v.code(),
                    message: v.message(),
                };
            }
            Err(
                TicketViolation::WindowNewestExpired { .. }
                | TicketViolation::WindowOldestExpired { .. },
            ) if hold_on_stale => {
                prepared.clear_chunk_buffer();
                return FinalCommitGateOutcome::Hold;
            }
            Err(violation) => {
                prepared.clear_chunk_buffer();
                return FinalCommitGateOutcome::Fail {
                    reason: violation.code(),
                    message: violation.message(),
                };
            }
        }
    }

    // 3. Final `commit_gate(gate_now, ...)` slot selection, provenance, and source-age bounds.
    let gate_params = CommitGateParams {
        max_fresh_joint_age_ms,
        max_cached_joint_age_ms: max_source_joint_age_ms,
        max_fresh_vision_age_ms,
        max_cached_vision_age_ms: max_source_vision_age_ms,
        horizon_ms,
        vision_generation: locked_generation,
        vision_target: commit_vision_target,
        live_ticket_ctx: commit_ticket_ctx,
        embedding_clock_override_ms,
    };
    match prepared.commit_gate(
        gate_now,
        interval_origin_std,
        period_ns,
        last_committed_period,
        &gate_params,
    ) {
        Ok(CommitGateDecision::Submit {
            target,
            commit_period,
        }) => {
            let input_age_ms = base_input_age_ms.map(|base| {
                base.saturating_add(
                    gate_now
                        .saturating_duration_since(captured_at)
                        .as_millis()
                        .min(u64::MAX as u128) as u64,
                )
            });
            let post_vision_age_ms = if let Some((mapped_ms, unc_ms)) = emb_mapped_and_unc_ms {
                Some(eval_now_ms.saturating_sub(mapped_ms).saturating_add(unc_ms))
            } else {
                vision_captured_at.map(|cap| {
                    gate_now
                        .saturating_duration_since(cap)
                        .as_millis()
                        .min(u64::MAX as u128) as u64
                })
            };
            FinalCommitGateOutcome::Submit {
                target,
                commit_period,
                gate_now,
                eval_now_ms,
                input_age_ms,
                post_vision_age_ms,
            }
        }
        Ok(CommitGateDecision::Skip { .. }) => FinalCommitGateOutcome::Skip,
        Err(e) => {
            prepared.clear_chunk_buffer();
            let reason = match e {
                PolicyError::NonFinite(_) => "NON_FINITE",
                _ => "INFERENCE_ERROR",
            };
            FinalCommitGateOutcome::Fail {
                reason,
                message: e.to_string(),
            }
        }
    }
}

pub(crate) fn verify_embedding_release_gate(
    gate: &VerifiedReleaseGate,
    emb: &VideoEmbeddingSpec,
) -> Result<(), String> {
    if gate.encoder_artifact_sha256() != Some(emb.encoder_artifact_sha256.as_str()) {
        return Err(format!(
            "release gate encoder_artifact_sha256 ({:?}) does not match active policy ({})",
            gate.encoder_artifact_sha256(),
            emb.encoder_artifact_sha256
        ));
    }
    if gate.preprocess_config_sha256() != Some(emb.preprocess_config_sha256.as_str()) {
        return Err(format!(
            "release gate preprocess_config_sha256 ({:?}) does not match active policy ({})",
            gate.preprocess_config_sha256(),
            emb.preprocess_config_sha256
        ));
    }
    Ok(())
}
