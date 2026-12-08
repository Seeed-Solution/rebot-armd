use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::safety::SafetyState;

use super::super::manifest::validate_chunking_horizon;
use super::super::vision::{
    embedding_hub_for_supervisor, evaluate_vision_frame, EmbeddingSampleDecision,
    VideoEmbeddingHub, VisionFeatureCollector, VisionStepDecision,
};
use super::super::PolicyError;
use super::chunk_ring::{ChunkFreshnessLimits, ChunkRunContext, ChunkSource};
use super::commit_gate::{
    verify_embedding_release_gate, InferenceTicket, TicketVerificationContext,
};
use super::executor_gate::{
    executor_commit_gate, send_executor_end_policy, ExecutorCommitOutcome, ExecutorPolicyRunParams,
};
use super::types::{
    max_cached_chunk_source_age_ms, max_policy_input_age_ms, period_us_for_fps, PolicyMode,
    PolicyStepStats, DEFAULT_POLICY_FPS, MAX_POLICY_FPS, MIN_POLICY_FPS,
};

/// Spawn the off-thread policy runner for `OWNER_EXECUTOR`: zero `SupervisorLock` reads,
/// off-thread inference, `StateHub` input capture, synchronous `TargetPort::submit_policy`
/// under `HubCommitGuard` for Live runs, off-RT `StateHub` diagnostics for Shadow runs (0
/// mailbox submissions), and drop-safe `PolicyTokenGuard` ownership.
#[cfg(not(target_arch = "wasm32"))]
pub fn spawn_executor_policy_runner(params: ExecutorPolicyRunParams) -> tokio::task::JoinHandle<()> {
    use crate::model::HolderLabel;
    use crate::rt_core::requests::policy::EndPolicySpec;

    let ExecutorPolicyRunParams {
        supervisor,
        handle,
        client,
        action_id,
        lease_generation,
        epoch_id,
        mode,
        mut prepared,
        fps,
        deadline,
        vision_source,
        sandbox,
        verified_release_gate,
        policy_live_allowed,
        has_driver,
        mut token_guard,
        mut pending_qual_guard,
        policy_run_use_guard,
    } = params;

    let clamped_fps = if fps.is_finite() && fps > 0.0 {
        fps.clamp(MIN_POLICY_FPS, MAX_POLICY_FPS)
    } else {
        DEFAULT_POLICY_FPS
    };
    let period = Duration::from_secs_f64(1.0 / clamped_fps);
    let is_chunked = prepared.contract().chunking.chunk_size > 1;
    let replan_every = prepared.contract().chunking.replan_every;
    let horizon_ms = ((replan_every as f64) * (1000.0 / clamped_fps))
        .round()
        .max(0.0) as u64;
    let max_fresh_joint_age_ms = max_policy_input_age_ms(clamped_fps);
    let max_source_joint_age_ms = max_cached_chunk_source_age_ms(clamped_fps, replan_every);
    let max_input_age = Duration::from_millis(max_fresh_joint_age_ms);
    let tokio_dl = deadline.map(tokio::time::Instant::from_std);
    let load_token = token_guard.token();

    tokio::spawn(async move {
        struct ClosePolicyGuard {
            handle: crate::rt_core::executor::RtExecutorHandle,
            action_id: u64,
        }
        impl Drop for ClosePolicyGuard {
            fn drop(&mut self) {
                self.handle.close_policy(self.action_id);
            }
        }
        struct UnbindGuard {
            hub: Arc<VideoEmbeddingHub>,
            action_id: u64,
        }
        impl Drop for UnbindGuard {
            fn drop(&mut self) {
                self.hub.unbind_policy(self.action_id);
            }
        }

        let _policy_run_use_guard = policy_run_use_guard;
        let _close_guard = ClosePolicyGuard {
            handle: handle.clone(),
            action_id,
        };
        let mut client_seq: u64 = 1u64 << 60;
        let mut step_stats = PolicyStepStats::default();
        step_stats.set_period_us(period_us_for_fps(clamped_fps));
        step_stats.set_residual_enabled(prepared.residual_enabled());
        let mut shadow_steps: u64 = 0;

        let video_embedding_spec = prepared.contract().video_embedding.clone();
        let vision_spec = prepared.contract().vision.clone();
        let max_fresh_vision_age_ms = vision_spec.as_ref().map(|s| s.max_staleness_ms);
        let max_source_vision_age_ms = vision_spec
            .as_ref()
            .map(|s| s.max_staleness_ms.saturating_add(horizon_ms));
        let authorization = supervisor.rt_policy_authorization();

        if let Err(err) = validate_chunking_horizon(prepared.contract().chunking, clamped_fps) {
            if send_executor_end_policy(
                &handle,
                &supervisor,
                client,
                &mut client_seq,
                lease_generation,
                epoch_id,
                &token_guard,
                EndPolicySpec::Fail {
                    action_id,
                    load_token,
                    lease_generation,
                    reason: HolderLabel::new("INVALID_POLICY"),
                    message: HolderLabel::new(&err.to_string()),
                    final_steps: shadow_steps,
                    final_stats: step_stats.report(),
                },
            )
            .await
            {
                token_guard.disarm();
            }
            return;
        }

        if video_embedding_spec.is_none() && vision_spec.is_some() && vision_source.is_none() {
            if send_executor_end_policy(
                &handle,
                &supervisor,
                client,
                &mut client_seq,
                lease_generation,
                epoch_id,
                &token_guard,
                EndPolicySpec::Fail {
                    action_id,
                    load_token,
                    lease_generation,
                    reason: HolderLabel::new("VISION_UNAVAILABLE"),
                    message: HolderLabel::new(
                        "Policy requires vision input, but no vision source is available",
                    ),
                    final_steps: shadow_steps,
                    final_stats: step_stats.report(),
                },
            )
            .await
            {
                token_guard.disarm();
            }
            return;
        }

        if let (Some(ref emb), Some(ref gate)) = (&video_embedding_spec, &verified_release_gate) {
            if let Err(msg) = verify_embedding_release_gate(gate, emb) {
                if send_executor_end_policy(
                    &handle,
                    &supervisor,
                    client,
                    &mut client_seq,
                    lease_generation,
                    epoch_id,
                    &token_guard,
                    EndPolicySpec::Fail {
                        action_id,
                        load_token,
                        lease_generation,
                        reason: HolderLabel::new("RELEASE_GATE_INVALID"),
                        message: HolderLabel::new(&msg),
                        final_steps: shadow_steps,
                        final_stats: step_stats.report(),
                    },
                )
                .await
                {
                    token_guard.disarm();
                }
                return;
            }
        }

        let embedding_hub = video_embedding_spec
            .as_ref()
            .map(|_| embedding_hub_for_supervisor(&supervisor));
        let mut _unbind_guard: Option<UnbindGuard> = None;
        if let (Some(hub), Some(spec)) = (embedding_hub.as_ref(), video_embedding_spec.as_ref()) {
            // Fence hub binding by monotonic action_id and live stream status so a delayed old
            // runner A can never overwrite or unbind a newer active runner B.
            if handle.is_policy_closed(action_id)
                || !hub.bind_policy_fenced(
                    action_id,
                    spec.clone(),
                    clamped_fps,
                    Some(authorization.clone()),
                )
            {
                token_guard.disarm();
                return;
            }
            _unbind_guard = Some(UnbindGuard {
                hub: hub.clone(),
                action_id,
            });
        }
        let emb_run_started_ms = embedding_hub.as_ref().map_or(0, |h| h.now_armd_ms());

        let collector = if video_embedding_spec.is_none() {
            vision_spec.as_ref().zip(vision_source).map(|(spec, src)| {
                let wait_ms = (spec.max_staleness_ms / 4).clamp(10, 50);
                VisionFeatureCollector::start(src, wait_ms)
            })
        } else {
            None
        };
        let run_started_at = Instant::now();
        let mut locked_generation: Option<u64> = None;
        let mut locked_continuity_epoch: Option<u64> = embedding_hub
            .as_ref()
            .and_then(|h| h.active_continuity_epoch());

        let interval_origin = tokio::time::Instant::now();
        let interval_origin_std = interval_origin.into_std();
        let mut interval = tokio::time::interval_at(interval_origin, period);
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let period_ns = period.as_nanos().max(1);
        let mut last_committed_period: Option<u64> = None;
        let mut last_auth_gen: Option<u64> = None;
        let mut last_seen_refusal_gen = handle.policy_refusal_gen();
        let stop_requests = handle.stop_requests().clone();
        let initial_stop_gen = supervisor.current_stop_gen();

        loop {
            if let Some(dl) = tokio_dl {
                tokio::select! {
                    biased;
                    _ = tokio::time::sleep_until(dl) => {
                        prepared.clear_chunk_buffer();
                        if send_executor_end_policy(
                            &handle, &supervisor, client, &mut client_seq,
                            lease_generation, epoch_id, &token_guard,
                            EndPolicySpec::Finish {
                                action_id,
                                load_token,
                                lease_generation,
                                reason: HolderLabel::new("MAX_SECONDS"),
                                final_steps: shadow_steps,
                                final_stats: step_stats.report(),
                            },
                        ).await {
                            token_guard.disarm();
                        }
                        break;
                    }
                    _ = interval.tick() => {}
                }
            } else {
                interval.tick().await;
            }
            let step_started_at = Instant::now();
            let cur_period = (step_started_at
                .saturating_duration_since(interval_origin_std)
                .as_nanos()
                / period_ns)
                .min(u64::MAX as u128) as u64;
            if is_chunked && last_committed_period.is_some_and(|p| cur_period <= p) {
                continue;
            }
            if let Some(dl) = deadline {
                if Instant::now() >= dl {
                    prepared.clear_chunk_buffer();
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Finish {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new("MAX_SECONDS"),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                }
            }

            let outcomes = handle.drain_policy_outcomes(action_id);
            let cur_refusal_gen = handle.policy_refusal_gen();
            if outcomes.iter().any(|o| o.result.is_err()) || cur_refusal_gen != last_seen_refusal_gen {
                last_seen_refusal_gen = cur_refusal_gen;
                prepared.clear_chunk_buffer();
            }
            if handle.is_policy_closed(action_id) {
                prepared.clear_chunk_buffer();
                token_guard.disarm();
                break;
            }
            let Some(snap) = supervisor.hub().latest() else {
                continue;
            };
            let active_matches = snap
                .obs
                .policy
                .as_ref()
                .is_some_and(|p| p.active && p.action_id == action_id);
            if !active_matches {
                prepared.clear_chunk_buffer();
                token_guard.disarm();
                break;
            }

            let captured_at = Instant::now();
            let measured = snap.rt.positions.clone();
            let snap_authority = snap.rt.owner.authority;
            let snap_auth_gen = authorization.current();
            let dof = prepared.contract().action_dim;

            let (oldest_input_at, prop_age_range_ms) = if has_driver {
                let all_present = snap.rt.feedback_instants.len() == dof
                    && snap.rt.feedback_instants.iter().all(Option::is_some);
                if all_present {
                    let mut oldest = captured_at;
                    let mut newest: Option<Instant> = None;
                    for t in snap.rt.feedback_instants.iter().flatten().copied() {
                        if t < oldest {
                            oldest = t;
                        }
                        newest = Some(match newest {
                            Some(n) if n >= t => n,
                            _ => t,
                        });
                    }
                    let min_ms = newest.map_or(0, |n| {
                        captured_at
                            .saturating_duration_since(n)
                            .as_millis()
                            .min(u64::MAX as u128) as u64
                    });
                    let max_ms = captured_at
                        .saturating_duration_since(oldest)
                        .as_millis()
                        .min(u64::MAX as u128) as u64;
                    (oldest, Some((min_ms, max_ms)))
                } else if mode == PolicyMode::Live && !policy_live_allowed {
                    prepared.clear_chunk_buffer();
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Fail {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new("STALE_INPUT"),
                            message: HolderLabel::new(
                                "Real-arm joint feedback timestamp unavailable",
                            ),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                } else {
                    (captured_at, None)
                }
            } else {
                (captured_at, Some((0, 0)))
            };
            let base_input_age_ms = prop_age_range_ms.map(|(_, hi)| hi);
            let snap_lease_gen = (snap_authority.lease_generation == lease_generation
                && supervisor.lease_generation() == lease_generation
                && supervisor.atomic_fenced_lease_gen() < lease_generation)
                .then_some(lease_generation);
            let snap_mode = snap.obs.policy.as_ref().map_or(mode, |p| {
                if p.mode == "live" {
                    PolicyMode::Live
                } else {
                    PolicyMode::Shadow
                }
            });
            let cur_epoch = snap.obs.epoch_id.max(supervisor.estop_epoch());
            let active_ok = active_matches
                && !stop_requests.pending()
                && supervisor.current_stop_gen() == initial_stop_gen
                && !matches!(
                    snap.obs.safety_state,
                    SafetyState::EStop | SafetyState::Fault(_)
                )
                && cur_epoch == epoch_id
                && snap_authority.epoch == epoch_id;
            let run_ctx = ChunkRunContext {
                mode: snap_mode,
                epoch_id: cur_epoch,
                lease_generation: snap_lease_gen,
                active_ok,
            };
            prepared.sync_run_context(run_ctx);
            if last_auth_gen.is_some_and(|prev| prev != snap_auth_gen) {
                prepared.clear_chunk_buffer();
            }
            last_auth_gen = Some(snap_auth_gen);

            let (
                vision_features,
                vision_captured_at,
                vision_frame_id,
                vision_target,
                emb_ticket,
                emb_mapped_and_unc_ms,
            ) = if let (Some(emb_spec), Some(hub)) = (&video_embedding_spec, &embedding_hub) {
                let Some(lease_gen) = snap_lease_gen else {
                    prepared.clear_chunk_buffer();
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Fail {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new("LEASE_LOST"),
                            message: HolderLabel::new(
                                "Control lease lost or expired before embedding step",
                            ),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                };
                match hub.sample_window_with_continuity(
                    emb_spec,
                    emb_run_started_ms,
                    locked_continuity_epoch,
                ) {
                    EmbeddingSampleDecision::Ready(win) => {
                        locked_continuity_epoch.get_or_insert(win.handshake_continuity_epoch);
                        let ticket = InferenceTicket::new(
                            action_id,
                            lease_gen,
                            win.producer_epoch,
                            win.model_generation,
                            win.invalidation_generation,
                            win.clock_handshake_generation,
                            win.clock_handshake_expires_at_ms,
                            win.window_newest_deadline_ms,
                            win.window_oldest_deadline_ms,
                        );
                        (
                            Some(win.features),
                            None,
                            Some(win.newest_frame_id),
                            None,
                            Some(ticket),
                            Some((win.newest_oldest_mapped_at_ms, win.effective_uncertainty_ms)),
                        )
                    }
                    EmbeddingSampleDecision::Hold => {
                        prepared.clear_chunk_buffer();
                        let _ = authorization.revoke_for_action(action_id);
                        let _ = send_executor_end_policy(
                            &handle,
                            &supervisor,
                            client,
                            &mut client_seq,
                            lease_generation,
                            epoch_id,
                            &token_guard,
                            EndPolicySpec::Hold {
                                action_id,
                                load_token,
                                lease_generation,
                            },
                        )
                        .await;
                        continue;
                    }
                    EmbeddingSampleDecision::Stop { reason, message } => {
                        prepared.clear_chunk_buffer();
                        if send_executor_end_policy(
                            &handle,
                            &supervisor,
                            client,
                            &mut client_seq,
                            lease_generation,
                            epoch_id,
                            &token_guard,
                            EndPolicySpec::Fail {
                                action_id,
                                load_token,
                                lease_generation,
                                reason: HolderLabel::new(reason),
                                message: HolderLabel::new(&message),
                                final_steps: shadow_steps,
                                final_stats: step_stats.report(),
                            },
                        )
                        .await
                        {
                            token_guard.disarm();
                        }
                        break;
                    }
                }
            } else if let (Some(spec), Some(col)) = (&vision_spec, &collector) {
                let frame = col.latest();
                let now = Instant::now();
                let prop_elapsed_ms = now
                    .saturating_duration_since(captured_at)
                    .as_millis()
                    .min(u64::MAX as u128) as u64;
                let synced_prop_age_range_ms = prop_age_range_ms.map(|(lo, hi)| {
                    (
                        lo.saturating_add(prop_elapsed_ms),
                        hi.saturating_add(prop_elapsed_ms),
                    )
                });
                match evaluate_vision_frame(
                    frame.as_ref(),
                    spec,
                    run_started_at,
                    now,
                    synced_prop_age_range_ms,
                    &mut locked_generation,
                ) {
                    VisionStepDecision::Ready {
                        features,
                        vision_age_ms: _,
                        frame_id,
                        target_identity,
                    } => (
                        Some(features.to_vec()),
                        frame.as_ref().and_then(|f| f.captured_at),
                        Some(frame_id),
                        Some(target_identity),
                        None,
                        None,
                    ),
                    VisionStepDecision::Hold => {
                        prepared.clear_chunk_buffer();
                        let _ = authorization.revoke_for_action(action_id);
                        let _ = send_executor_end_policy(
                            &handle,
                            &supervisor,
                            client,
                            &mut client_seq,
                            lease_generation,
                            epoch_id,
                            &token_guard,
                            EndPolicySpec::Hold {
                                action_id,
                                load_token,
                                lease_generation,
                            },
                        )
                        .await;
                        continue;
                    }
                    VisionStepDecision::Stop { reason, message } => {
                        prepared.clear_chunk_buffer();
                        if send_executor_end_policy(
                            &handle,
                            &supervisor,
                            client,
                            &mut client_seq,
                            lease_generation,
                            epoch_id,
                            &token_guard,
                            EndPolicySpec::Fail {
                                action_id,
                                load_token,
                                lease_generation,
                                reason: HolderLabel::new(reason),
                                message: HolderLabel::new(&message),
                                final_steps: shadow_steps,
                                final_stats: step_stats.report(),
                            },
                        )
                        .await
                        {
                            token_guard.disarm();
                        }
                        break;
                    }
                }
            } else {
                (None, None, None, None, None, None)
            };

            let live_ticket_ctx = embedding_hub.as_ref().map(|hub| {
                let guard = hub.lock_for_commit();
                let live_hub = guard.live_ticket_state();
                TicketVerificationContext {
                    policy_instance_id: live_hub.policy_instance_id,
                    lease_generation: snap_lease_gen,
                    producer_epoch: live_hub.producer_epoch,
                    model_generation: live_hub.model_generation,
                    invalidation_generation: live_hub.invalidation_generation,
                    clock_handshake_generation: live_hub.clock_handshake_generation,
                    now_armd_ms: live_hub.now_armd_ms,
                }
            });
            let chunk_source = ChunkSource {
                joint_captured_at: oldest_input_at,
                joint_base_age_ms: None,
                vision_captured_at,
                vision_generation: locked_generation,
                vision_target,
                embedding_ticket: emb_ticket,
                infer_seq: 0,
            };
            let freshness_limits = ChunkFreshnessLimits {
                now: Instant::now(),
                max_source_joint_age_ms,
                max_source_vision_age_ms,
                horizon_ms,
                vision_generation: locked_generation,
                vision_target,
                live_ticket_ctx,
            };

            let infer_permit = {
                let perm_fut = supervisor.policy_backend_permits().clone().acquire_owned();
                if let Some(dl) = tokio_dl {
                    tokio::select! {
                        biased;
                        _ = tokio::time::sleep_until(dl) => {
                            prepared.clear_chunk_buffer();
                            if send_executor_end_policy(
                                &handle, &supervisor, client, &mut client_seq,
                                lease_generation, epoch_id, &token_guard,
                                EndPolicySpec::Finish {
                                    action_id,
                                    load_token,
                                    lease_generation,
                                    reason: HolderLabel::new("MAX_SECONDS"),
                                    final_steps: shadow_steps,
                                    final_stats: step_stats.report(),
                                },
                            ).await {
                                token_guard.disarm();
                            }
                            break;
                        }
                        res = perm_fut => match res {
                            Ok(p) => p,
                            Err(_) => break,
                        },
                    }
                } else {
                    match perm_fut.await {
                        Ok(p) => p,
                        Err(_) => break,
                    }
                }
            };
            let infer_handle = tokio::task::spawn_blocking(move || {
                let _infer_permit = infer_permit;
                let t0 = Instant::now();
                let res = prepared.plan_chunk_step(
                    &measured,
                    vision_features.as_deref(),
                    cur_period,
                    chunk_source,
                    Some(&freshness_limits),
                );
                let infer_us = t0.elapsed().as_micros().min(u64::MAX as u128) as u64;
                (prepared, res.map(|_| infer_us))
            });
            let infer_result = if let Some(dl) = tokio_dl {
                tokio::select! {
                    biased;
                    _ = tokio::time::sleep_until(dl) => {
                        if send_executor_end_policy(
                            &handle, &supervisor, client, &mut client_seq,
                            lease_generation, epoch_id, &token_guard,
                            EndPolicySpec::Finish {
                                action_id,
                                load_token,
                                lease_generation,
                                reason: HolderLabel::new("MAX_SECONDS"),
                                final_steps: shadow_steps,
                                final_stats: step_stats.report(),
                            },
                        ).await {
                            token_guard.disarm();
                        }
                        break;
                    }
                    res = infer_handle => res,
                }
            } else {
                infer_handle.await
            };

            let infer_us = match infer_result {
                Err(e) => {
                    tracing::warn!("Policy inference task failed for action {action_id}: {e}");
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Fail {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new("INFERENCE_ERROR"),
                            message: HolderLabel::new(&format!("inference task failed: {e}")),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                }
                Ok((p, res)) => {
                    prepared = p;
                    match res {
                        Ok(t) => t,
                        Err(e) => {
                            prepared.clear_chunk_buffer();
                            tracing::warn!("Policy inference failed for action {action_id}: {e}");
                            let reason = match e {
                                PolicyError::NonFinite(_) => "NON_FINITE",
                                _ => "INFERENCE_ERROR",
                            };
                            if send_executor_end_policy(
                                &handle,
                                &supervisor,
                                client,
                                &mut client_seq,
                                lease_generation,
                                epoch_id,
                                &token_guard,
                                EndPolicySpec::Fail {
                                    action_id,
                                    load_token,
                                    lease_generation,
                                    reason: HolderLabel::new(reason),
                                    message: HolderLabel::new(&e.to_string()),
                                    final_steps: shadow_steps,
                                    final_stats: step_stats.report(),
                                },
                            )
                            .await
                            {
                                token_guard.disarm();
                            }
                            break;
                        }
                    }
                }
            };

            let step_us = step_started_at
                .elapsed()
                .as_micros()
                .min(u64::MAX as u128) as u64;
            match executor_commit_gate(
                &supervisor,
                &handle,
                &mut prepared,
                action_id,
                lease_generation,
                mode,
                deadline,
                max_input_age,
                interval_origin_std,
                period_ns,
                last_committed_period,
                max_fresh_joint_age_ms,
                max_source_joint_age_ms,
                max_fresh_vision_age_ms,
                max_source_vision_age_ms,
                horizon_ms,
                video_embedding_spec.as_ref(),
                vision_spec.as_ref(),
                embedding_hub.as_ref(),
                collector.as_ref(),
                locked_generation,
                verified_release_gate.as_ref(),
                sandbox.as_ref(),
                snap_authority,
                &authorization,
                snap_auth_gen,
                &mut last_seen_refusal_gen,
                oldest_input_at,
                base_input_age_ms,
                captured_at,
                vision_captured_at,
                vision_frame_id,
                vision_target,
                emb_ticket.as_ref(),
                emb_mapped_and_unc_ms,
                infer_us,
                step_us,
                &mut shadow_steps,
                &mut step_stats,
            )
            .await
            {
                ExecutorCommitOutcome::Submitted { commit_period } => {
                    if is_chunked {
                        last_committed_period = Some(commit_period);
                    }
                }
                ExecutorCommitOutcome::Skip => {}
                ExecutorCommitOutcome::Hold => {
                    prepared.clear_chunk_buffer();
                    let _ = authorization.revoke_for_action(action_id);
                    let _ = send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Hold {
                            action_id,
                            load_token,
                            lease_generation,
                        },
                    )
                    .await;
                }
                ExecutorCommitOutcome::RtEnded => {
                    prepared.clear_chunk_buffer();
                    token_guard.disarm();
                    break;
                }
                ExecutorCommitOutcome::Finish(reason) => {
                    prepared.clear_chunk_buffer();
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Finish {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new(reason),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                }
                ExecutorCommitOutcome::Fail { reason, message } => {
                    prepared.clear_chunk_buffer();
                    if send_executor_end_policy(
                        &handle,
                        &supervisor,
                        client,
                        &mut client_seq,
                        lease_generation,
                        epoch_id,
                        &token_guard,
                        EndPolicySpec::Fail {
                            action_id,
                            load_token,
                            lease_generation,
                            reason: HolderLabel::new(reason),
                            message: HolderLabel::new(&message),
                            final_steps: shadow_steps,
                            final_stats: step_stats.report(),
                        },
                    )
                    .await
                    {
                        token_guard.disarm();
                    }
                    break;
                }
            }
        }

        // Off-thread device qualification ledger append for supervised first runs on real arms.
        // Uses ONLY the immutable action-keyed owner terminal outcome (`PolicyTerminalOutcome`):
        // never falls back to optimistic runner intent (`MAX_SECONDS/done`) when the owner's
        // terminal record is missing or displaced. Releases `pending_qual_guard` atomically under
        // `ledger_io` ONLY AFTER fsync completes so concurrent `production_release` starts cannot
        // approve using stale ledger state.
        if mode == PolicyMode::Live && !policy_live_allowed {
            if let Some(ref gate) = verified_release_gate {
                if gate.authorization_tier() == super::release_gate::AuthorizationTier::SupervisedFirstRun
                {
                    let qual_coord = supervisor.policy_qualification().clone();
                    let mut owner_outcome = qual_coord.take_terminal_outcome(action_id);
                    if owner_outcome.is_none() {
                        let poll_until = Instant::now() + Duration::from_millis(200);
                        while Instant::now() < poll_until {
                            tokio::time::sleep(Duration::from_millis(2)).await;
                            owner_outcome = qual_coord.take_terminal_outcome(action_id);
                            if owner_outcome.is_some() {
                                break;
                            }
                        }
                    }
                    if let Some(ledger_path) = supervisor
                        .published_config_hub()
                        .latest()
                        .and_then(|c| c.policy_ledger_path.clone())
                    {
                        let (final_steps, final_reason, passed) = match owner_outcome {
                            Some(out) => {
                                let reason = out.stop_reason.as_str().to_string();
                                let ok = reason == "MAX_SECONDS"
                                    && out.action_state.as_str() == "done";
                                (out.steps, reason, ok)
                            }
                            None => (
                                step_stats.report().steps,
                                "INTERRUPTED".to_string(),
                                false,
                            ),
                        };
                        let record = super::qualification::QualificationRecord::for_run(
                            gate,
                            action_id,
                            final_steps,
                            &final_reason,
                            passed,
                        )
                        .with_policy_stats(step_stats.report());
                        let guard_owned = pending_qual_guard.take();
                        let _ = tokio::task::spawn_blocking(move || {
                            let mut guard_owned = guard_owned;
                            if let Err(e) = qual_coord.append_and_release_pending(
                                &ledger_path,
                                &record,
                                guard_owned.as_mut(),
                            ) {
                                tracing::warn!(
                                    "Failed to append policy qualification record to {}: {e}",
                                    ledger_path.display()
                                );
                            }
                        })
                        .await;
                    } else if let Some(mut g) = pending_qual_guard.take() {
                        g.release_now();
                    }
                }
            }
        }
        drop(pending_qual_guard);
    })
}
