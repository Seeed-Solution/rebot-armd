use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::supervisor::ArmSupervisor;

use super::super::manifest::VideoEmbeddingSpec;
use super::super::release_gate::VerifiedReleaseGate;
use super::super::vision::{
    DetectorTargetIdentity, PolicyVisionSource, VideoEmbeddingHub, VisionFeatureCollector,
};
use super::commit_gate::{
    evaluate_final_commit_gate, verify_embedding_release_gate, FinalCommitGateOutcome,
    InferenceTicket,
};
use super::prepared::PreparedPolicy;
use super::types::{PolicyAuthorization, PolicyMode, PolicyStepStats};

/// Parameters for the RT-executor off-thread policy runner (`OWNER_EXECUTOR`).
#[cfg(not(target_arch = "wasm32"))]
pub struct ExecutorPolicyRunParams {
    pub supervisor: Arc<ArmSupervisor>,
    pub handle: crate::rt_core::executor::RtExecutorHandle,
    pub client: crate::rt_core::broker::ClientId,
    pub action_id: u64,
    pub lease_generation: u64,
    pub epoch_id: u64,
    pub mode: PolicyMode,
    pub prepared: PreparedPolicy,
    pub fps: f64,
    pub deadline: Option<Instant>,
    pub vision_source: Option<Arc<dyn PolicyVisionSource>>,
    pub sandbox: Option<Arc<crate::api::sandbox::SandboxState>>,
    pub verified_release_gate: Option<VerifiedReleaseGate>,
    pub policy_live_allowed: bool,
    pub has_driver: bool,
    pub token_guard: crate::rt_core::requests::policy::PolicyTokenGuard,
    pub pending_qual_guard: Option<crate::rt_core::requests::policy::PendingQualGuard>,
    pub policy_run_use_guard: Option<crate::api::sandbox::PolicyRunUseGuard>,
}

#[cfg(not(target_arch = "wasm32"))]
pub(super) enum ExecutorCommitOutcome {
    Submitted { commit_period: u64 },
    Skip,
    Hold,
    RtEnded,
    Finish(&'static str),
    Fail { reason: &'static str, message: String },
}

#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments)]
pub(super) async fn send_executor_end_policy(
    handle: &crate::rt_core::executor::RtExecutorHandle,
    supervisor: &ArmSupervisor,
    client: crate::rt_core::broker::ClientId,
    client_seq: &mut u64,
    lease_generation: u64,
    epoch_id: u64,
    token_guard: &crate::rt_core::requests::policy::PolicyTokenGuard,
    spec: crate::rt_core::requests::policy::EndPolicySpec,
) -> bool {
    use crate::rt_core::broker::{AdmitError, Authority, Reply};
    use crate::rt_core::executor::BrokerDispatchError;
    use crate::rt_core::requests::policy::PolicyCommand;

    for attempt in 0..12u32 {
        *client_seq = client_seq.wrapping_add(1);
        let authority = Authority {
            lease_generation,
            epoch: epoch_id,
            stop_generation: supervisor.current_stop_gen(),
            config_revision: 0,
            parent_generation: 0,
        };
        let deadline = Instant::now() + Duration::from_secs(2);
        match handle
            .submit_policy_command_async(
                client,
                *client_seq,
                authority,
                deadline,
                PolicyCommand::EndPolicy(spec),
                |req_id| token_guard.record_admitted_req(req_id.0),
            )
            .await
        {
            Ok(Reply::Ack { .. }) => return true,
            Ok(Reply::Refused {
                code: "POLICY_NOT_ACTIVE" | "LEASE_LOST" | "EPOCH_MISMATCH" | "STOPPED",
                ..
            }) => return true,
            Ok(Reply::Refused { .. } | Reply::Lease { .. } | Reply::Terminal { .. }) => {
                return false;
            }
            Err(BrokerDispatchError::Admit(
                AdmitError::CommandsFull | AdmitError::RepliesFull,
            )) if attempt + 1 < 12 => {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            Err(
                BrokerDispatchError::Admit(AdmitError::Disconnected)
                | BrokerDispatchError::Stopped,
            ) => return true,
            Err(_) => return false,
        }
    }
    false
}

/// Single post-inference commit gate for the RT-executor policy runner: checks deadline,
/// detector staleness & generation, deployment/release-gate binding, `InferenceTicket` under
/// `HubCommitGuard`, runs the single final `commit_gate_now` (slot selection, source-age
/// bounds, target/ticket provenance), and then either updates off-RT Shadow diagnostics
/// (0 mailbox submissions) or submits one live frame synchronously via
/// `TargetPort::submit_policy_with_validity`.
#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments)]
pub(super) async fn executor_commit_gate(
    supervisor: &ArmSupervisor,
    handle: &crate::rt_core::executor::RtExecutorHandle,
    prepared: &mut PreparedPolicy,
    action_id: u64,
    lease_generation: u64,
    mode: PolicyMode,
    deadline: Option<Instant>,
    max_input_age: Duration,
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
    embedding_hub: Option<&Arc<VideoEmbeddingHub>>,
    collector: Option<&VisionFeatureCollector>,
    locked_generation: Option<u64>,
    verified_release_gate: Option<&VerifiedReleaseGate>,
    sandbox: Option<&Arc<crate::api::sandbox::SandboxState>>,
    snap_authority: crate::rt_core::broker::Authority,
    authorization: &PolicyAuthorization,
    snap_auth_gen: u64,
    last_seen_refusal_gen: &mut u64,
    oldest_input_at: Instant,
    base_input_age_ms: Option<u64>,
    captured_at: Instant,
    vision_captured_at: Option<Instant>,
    vision_frame_id: Option<u64>,
    vision_target: Option<DetectorTargetIdentity>,
    emb_ticket: Option<&InferenceTicket>,
    emb_mapped_and_unc_ms: Option<(u64, u64)>,
    infer_us: u64,
    step_us: u64,
    shadow_steps: &mut u64,
    step_stats: &mut PolicyStepStats,
) -> ExecutorCommitOutcome {
    use crate::rt_core::mailbox::Submitted;
    use crate::rt_core::publish::PolicyDiagUpdate;
    use crate::supervisor::targets::{PolicyStamp, PolicyTarget};

    if let Some(dl) = deadline {
        if Instant::now() >= dl {
            prepared.clear_chunk_buffer();
            return ExecutorCommitOutcome::Finish("MAX_SECONDS");
        }
    }

    if let Some(gate) = verified_release_gate {
        if let Some(emb) = video_embedding_spec {
            if let Err(msg) = verify_embedding_release_gate(gate, emb) {
                prepared.clear_chunk_buffer();
                return ExecutorCommitOutcome::Fail {
                    reason: "RELEASE_GATE_INVALID",
                    message: msg,
                };
            }
        }
        let (scene_id, tool_id) = match sandbox {
            Some(s) => s.active_scene_and_tool().await,
            None => (gate.scene_id().to_string(), gate.tool_id().to_string()),
        };
        let calibration_digest = supervisor
            .published_config_hub()
            .latest()
            .map(|c| c.active_calibration_digest())
            .unwrap_or_default();
        let cur_ctx = super::release_gate::ActiveDeploymentContext {
            scene_id,
            tool_id,
            calibration_digest,
        };
        if let Err(e) = gate.verify_deployment(&cur_ctx) {
            prepared.clear_chunk_buffer();
            return ExecutorCommitOutcome::Fail {
                reason: "DEPLOYMENT_CHANGED",
                message: e.to_string(),
            };
        }
    }

    // Synchronous critical section: hold `HubCommitGuard` across `evaluate_final_commit_gate`
    // and immediate publication (for Live mode, inside `handle.submit_policy_gated` so no
    // dispatcher mutex stall can happen between `gate_now` slot selection and triple-buffer
    // publish; NO `.await` while held!).
    let hub_guard = embedding_hub.map(|hub| hub.lock_for_commit());

    if mode == PolicyMode::Shadow {
        let mirror_lease = supervisor.lease_generation();
        let fenced_lease = supervisor.atomic_fenced_lease_gen();
        let hub_active = supervisor.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.active && p.action_id == action_id)
        });
        let live_lease = (hub_active
            && mirror_lease == lease_generation
            && fenced_lease < lease_generation)
            .then_some(lease_generation);
        let outcome = evaluate_final_commit_gate(
            prepared,
            deadline,
            interval_origin_std,
            period_ns,
            last_committed_period,
            max_fresh_joint_age_ms,
            max_source_joint_age_ms,
            max_fresh_vision_age_ms,
            max_source_vision_age_ms,
            horizon_ms,
            video_embedding_spec,
            vision_spec,
            hub_guard.as_ref(),
            live_lease,
            collector,
            locked_generation,
            base_input_age_ms,
            captured_at,
            vision_captured_at,
            vision_target,
            emb_ticket,
            emb_mapped_and_unc_ms,
        );
        drop(hub_guard);
        return match outcome {
            FinalCommitGateOutcome::Submit {
                target,
                commit_period,
                input_age_ms,
                post_vision_age_ms,
                ..
            } => {
                if !hub_active || handle.is_policy_closed(action_id) {
                    prepared.clear_chunk_buffer();
                    return ExecutorCommitOutcome::RtEnded;
                }
                *shadow_steps = shadow_steps.saturating_add(1);
                step_stats.record(infer_us, step_us);
                supervisor.hub().update_policy_diag(PolicyDiagUpdate {
                    action_id,
                    is_shadow: true,
                    steps: *shadow_steps,
                    stats: step_stats.report(),
                    last_input_age_ms: input_age_ms,
                    last_vision_age_ms: post_vision_age_ms,
                    vision_frame_id,
                    last_shadow_target: Some(target),
                });
                ExecutorCommitOutcome::Submitted { commit_period }
            }
            FinalCommitGateOutcome::Skip => {
                step_stats.record(infer_us, step_us);
                ExecutorCommitOutcome::Skip
            }
            FinalCommitGateOutcome::Hold => ExecutorCommitOutcome::Hold,
            FinalCommitGateOutcome::Finish(reason) => ExecutorCommitOutcome::Finish(reason),
            FinalCommitGateOutcome::Fail { reason, message } => {
                ExecutorCommitOutcome::Fail { reason, message }
            }
        };
    }

    // Live mode: run `evaluate_final_commit_gate` and `submit` atomically under BOTH `hub_guard`
    // and the target-dispatcher mutex (`submit_policy_gated`).
    let outcome = handle.submit_policy_gated(action_id, |is_closed, has_pending_refusal, submit| {
        let mirror_lease = supervisor.lease_generation();
        let fenced_lease = supervisor.atomic_fenced_lease_gen();
        let hub_active = supervisor.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.active && p.action_id == action_id)
        });
        let live_lease = (hub_active
            && mirror_lease == lease_generation
            && fenced_lease < lease_generation)
            .then_some(lease_generation);
        if is_closed || live_lease.is_none() {
            prepared.clear_chunk_buffer();
            return ExecutorCommitOutcome::RtEnded;
        }
        let cur_refusal_gen = handle.policy_refusal_gen();
        if has_pending_refusal
            || cur_refusal_gen != *last_seen_refusal_gen
            || authorization.current() != snap_auth_gen
        {
            *last_seen_refusal_gen = cur_refusal_gen;
            prepared.clear_chunk_buffer();
            step_stats.record(infer_us, step_us);
            return ExecutorCommitOutcome::Skip;
        }
        match evaluate_final_commit_gate(
            prepared,
            deadline,
            interval_origin_std,
            period_ns,
            last_committed_period,
            max_fresh_joint_age_ms,
            max_source_joint_age_ms,
            max_fresh_vision_age_ms,
            max_source_vision_age_ms,
            horizon_ms,
            video_embedding_spec,
            vision_spec,
            hub_guard.as_ref(),
            live_lease,
            collector,
            locked_generation,
            base_input_age_ms,
            captured_at,
            vision_captured_at,
            vision_target,
            emb_ticket,
            emb_mapped_and_unc_ms,
        ) {
            FinalCommitGateOutcome::Submit {
                target,
                commit_period,
                gate_now,
                eval_now_ms,
                post_vision_age_ms,
                ..
            } => {
                // Re-check lock-free RT refusal/revocation counters right before swapping into
                // the triple buffer; if RT refused a prior slot while `evaluate_final_commit_gate`
                // ran, clear the chunk ring now and do not publish.
                let post_refusal_gen = handle.policy_refusal_gen();
                if post_refusal_gen != cur_refusal_gen || authorization.current() != snap_auth_gen {
                    *last_seen_refusal_gen = post_refusal_gen;
                    prepared.clear_chunk_buffer();
                    step_stats.record(infer_us, step_us);
                    return ExecutorCommitOutcome::Skip;
                }
                let vision_at = if let Some(age_ms) =
                    post_vision_age_ms.filter(|_| video_embedding_spec.is_some())
                {
                    gate_now.checked_sub(Duration::from_millis(age_ms))
                } else {
                    vision_captured_at
                };
                let (vision_window_expires_at, mut handshake_expires_at) =
                    if let (Some(ticket), Some(_)) = (emb_ticket, &hub_guard) {
                        let win_dl_ms = ticket
                            .window_oldest_deadline_ms()
                            .min(ticket.window_newest_deadline_ms());
                        let win_rem = win_dl_ms.saturating_sub(eval_now_ms);
                        let hs_rem = ticket
                            .clock_handshake_expires_at_ms()
                            .saturating_sub(eval_now_ms);
                        (
                            gate_now.checked_add(Duration::from_millis(win_rem)),
                            gate_now.checked_add(Duration::from_millis(hs_rem)),
                        )
                    } else {
                        (None, None)
                    };
                if let Some(src_hs_exp) = prepared.last_commit_handshake_expires_at() {
                    handshake_expires_at = Some(
                        handshake_expires_at.map_or(src_hs_exp, |cur| cur.min(src_hs_exp)),
                    );
                }
                let validity = crate::rt_core::mailbox::PolicyValidityBounds {
                    vision_window_expires_at,
                    handshake_expires_at,
                    chunk_slot_expires_at: prepared.last_commit_slot_expires_at(),
                    chunk_period_end: prepared.last_commit_period_end(),
                    expected_refusal_gen: (prepared.contract().chunking.chunk_size > 1)
                        .then_some(cur_refusal_gen),
                };
                let policy_target = PolicyTarget {
                    action_id,
                    stamp: PolicyStamp {
                        authority: snap_authority,
                        authorization: snap_auth_gen,
                        max_input_age,
                    },
                    targets: &target,
                    input_at: oldest_input_at,
                    vision_at,
                    vision_frame_id,
                };
                let sub = submit(&policy_target, validity);
                match sub {
                    Submitted::Accepted | Submitted::Coalesced { .. } => {
                        step_stats.record(infer_us, step_us);
                        supervisor.hub().update_policy_diag(PolicyDiagUpdate {
                            action_id,
                            is_shadow: false,
                            steps: 0,
                            stats: step_stats.report(),
                            last_input_age_ms: None,
                            last_vision_age_ms: None,
                            vision_frame_id: None,
                            last_shadow_target: None,
                        });
                        ExecutorCommitOutcome::Submitted { commit_period }
                    }
                    Submitted::Busy => {
                        prepared.clear_chunk_buffer();
                        step_stats.record_skipped();
                        supervisor.hub().update_policy_diag(PolicyDiagUpdate {
                            action_id,
                            is_shadow: false,
                            steps: 0,
                            stats: step_stats.report(),
                            last_input_age_ms: None,
                            last_vision_age_ms: None,
                            vision_frame_id: None,
                            last_shadow_target: None,
                        });
                        ExecutorCommitOutcome::Skip
                    }
                    Submitted::OutOfOrder => {
                        prepared.clear_chunk_buffer();
                        if is_closed {
                            ExecutorCommitOutcome::RtEnded
                        } else {
                            ExecutorCommitOutcome::Fail {
                                reason: "POLICY_FAILED",
                                message: "Policy target stream closed or out of order".into(),
                            }
                        }
                    }
                    Submitted::StreamsFull => {
                        prepared.clear_chunk_buffer();
                        ExecutorCommitOutcome::Fail {
                            reason: "STREAMS_FULL",
                            message: "Target mailbox has too many open streams".into(),
                        }
                    }
                }
            }
            FinalCommitGateOutcome::Skip => {
                step_stats.record(infer_us, step_us);
                ExecutorCommitOutcome::Skip
            }
            FinalCommitGateOutcome::Hold => ExecutorCommitOutcome::Hold,
            FinalCommitGateOutcome::Finish(reason) => ExecutorCommitOutcome::Finish(reason),
            FinalCommitGateOutcome::Fail { reason, message } => {
                ExecutorCommitOutcome::Fail { reason, message }
            }
        }
    });
    drop(hub_guard);
    outcome
}
