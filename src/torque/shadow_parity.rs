//! PR3 parity checks for `write_motion`, `write_hold`, `serial_timeout`, `causal_sample`,
//! `handshake_result`, and unmatched-write formatting (keeps `shadow.rs` under size growth limits).

use crate::model::ArmConfig;

use super::pr3_model::{envelope_blocks_rest_gate, partial_disable_covers_channels};
use super::reducer::is_rest_gate_participant;
use super::shadow::{CoverageGapKind, DivergenceCategory, ShadowDivergenceEntry, ShadowOwner, ShadowRecord};
use super::shadow_metrics::ShadowEventKind;
use super::types::*;

/// Margin (µs) added on top of the worst-case arm joint braking time (`vmax / amax`) for stop settle (50 ms).
pub const STOP_SETTLE_MARGIN_US: u64 = 50 * US_PER_MS;

/// Floor (µs) for the per-shadow stop-settle bound (100 ms).
pub const STOP_SETTLE_MIN_US: u64 = 100 * US_PER_MS;

/// Fallback (µs) for the per-shadow stop-settle bound when arm joint limits are missing or have
/// non-finite/non-positive acceleration or invalid velocity (1000 ms).
pub const STOP_SETTLE_FALLBACK_US: u64 = 1000 * US_PER_MS;

/// Compute the per-shadow stop-settle bound (µs) ONCE at shadow consumer construction:
/// `max_i(max_velocity_i / max_acceleration_i)` over arm joints from `cfg.limits` (the same
/// joint limits used by supervisor bounded braking in `supervisor/tick/reference.rs`), converted
/// to microseconds, plus `STOP_SETTLE_MARGIN_US` (50 ms), floored at `STOP_SETTLE_MIN_US` (100 ms).
/// Falls back to `STOP_SETTLE_FALLBACK_US` (1000 ms) and logs once if arm joints/limits are
/// missing or any arm joint has non-finite/negative velocity or non-finite/non-positive accel.
pub fn compute_stop_settle_max_us(cfg: &ArmConfig) -> u64 {
    let arm_joints = cfg.arm_joints();
    if arm_joints.is_empty() {
        tracing::warn!(
            stop_settle_max_us = STOP_SETTLE_FALLBACK_US,
            "torque shadow stop-settle bound falling back to {} ms: no arm joints configured",
            STOP_SETTLE_FALLBACK_US / US_PER_MS
        );
        return STOP_SETTLE_FALLBACK_US;
    }
    let mut max_brake_s = 0.0_f64;
    for &idx in arm_joints.iter() {
        let Some(lim) = cfg.limits.get(idx) else {
            tracing::warn!(
                joint = idx,
                stop_settle_max_us = STOP_SETTLE_FALLBACK_US,
                "torque shadow stop-settle bound falling back to {} ms: missing joint limit for arm joint {}",
                STOP_SETTLE_FALLBACK_US / US_PER_MS,
                idx
            );
            return STOP_SETTLE_FALLBACK_US;
        };
        let vmax = f64::from(lim.max_velocity);
        let amax = f64::from(lim.max_acceleration);
        if !vmax.is_finite() || vmax < 0.0 || !amax.is_finite() || amax <= 0.0 {
            tracing::warn!(
                joint = idx,
                max_velocity = lim.max_velocity,
                max_acceleration = lim.max_acceleration,
                stop_settle_max_us = STOP_SETTLE_FALLBACK_US,
                "torque shadow stop-settle bound falling back to {} ms: invalid braking limit (vmax={}, amax={}) on arm joint {}",
                STOP_SETTLE_FALLBACK_US / US_PER_MS,
                lim.max_velocity,
                lim.max_acceleration,
                idx
            );
            return STOP_SETTLE_FALLBACK_US;
        }
        let brake_s = vmax / amax;
        if !brake_s.is_finite() {
            tracing::warn!(
                joint = idx,
                max_velocity = lim.max_velocity,
                max_acceleration = lim.max_acceleration,
                stop_settle_max_us = STOP_SETTLE_FALLBACK_US,
                "torque shadow stop-settle bound falling back to {} ms: non-finite braking time on arm joint {}",
                STOP_SETTLE_FALLBACK_US / US_PER_MS,
                idx
            );
            return STOP_SETTLE_FALLBACK_US;
        }
        if brake_s > max_brake_s {
            max_brake_s = brake_s;
        }
    }
    let brake_us_f = (max_brake_s * 1_000_000.0).round();
    if !brake_us_f.is_finite() {
        tracing::warn!(
            stop_settle_max_us = STOP_SETTLE_FALLBACK_US,
            "torque shadow stop-settle bound falling back to {} ms: non-finite braking time in us",
            STOP_SETTLE_FALLBACK_US / US_PER_MS
        );
        return STOP_SETTLE_FALLBACK_US;
    }
    let bound_us = (brake_us_f as u64)
        .saturating_add(STOP_SETTLE_MARGIN_US)
        .max(STOP_SETTLE_MIN_US);
    tracing::debug!(
        stop_settle_max_us = bound_us,
        "torque shadow stop-settle bound computed from arm joint limits"
    );
    bound_us
}

/// Deferred stop-settle obligation tracked off-thread by `TorqueShadowConsumer`:
/// keeps the oldest pending Stop/LeaseLoss whose intent matches while live is still `Moving`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingStopSettle {
    pub seq: u64,
    pub release_id: u64,
    pub stop_now_us: u64,
    pub owner: ShadowOwner,
    pub ev_kind: ShadowEventKind,
    pub stop_kind: StopKind,
    pub pred_drive_state: DriveState,
    pub pred_intent: TorqueIntent,
    pub ticks_observed: u32,
}

/// Expire a pending Stop/LeaseLoss settle obligation if `now_us >= stop_now_us + stop_settle_max_us`.
/// Consumes `slot` on expiry so at most ONE `OutcomeRefusalMismatch` is emitted for the original stop.
pub(crate) fn expire_pending_stop_settle_at(
    slot: &mut Option<PendingStopSettle>,
    now_us: u64,
    stop_settle_max_us: u64,
) -> Option<(PendingStopSettle, String)> {
    let pending = (*slot)?;
    let deadline_us = pending.stop_now_us.saturating_add(stop_settle_max_us);
    if now_us >= deadline_us {
        *slot = None;
        let elapsed_us = now_us.saturating_sub(pending.stop_now_us);
        let detail = format!(
            "stop parity mismatch ({:?}): live remained Moving after {} us, bound {} us ({} moving releases); pred=(state={:?}, stopped=true, intent={:?})",
            pending.stop_kind,
            elapsed_us,
            stop_settle_max_us,
            pending.ticks_observed,
            pending.pred_drive_state,
            pending.pred_intent
        );
        return Some((pending, detail));
    }
    None
}

/// Evaluate Stop / LeaseLoss settle progression on EVERY ordered record:
/// 1. FIRST expire if `rec.now_us >= stop_now_us + stop_settle_max_us` (even on a stopped release or recalibration).
/// 2. ELSE on `Event::Release`: stopped clears; moving increments `ticks_observed` (for detail text only).
pub(crate) fn step_pending_stop_settle_on_record(
    slot: &mut Option<PendingStopSettle>,
    rec: &ShadowRecord,
    stop_settle_max_us: u64,
) -> Option<(PendingStopSettle, String)> {
    if let Some(expired) = expire_pending_stop_settle_at(slot, rec.now_us, stop_settle_max_us) {
        return Some(expired);
    }
    if !matches!(rec.event, Some(Event::Release { .. })) {
        return None;
    }
    let mut pending = (*slot)?;
    if rec.live.live_stopped {
        *slot = None;
        return None;
    }
    pending.ticks_observed = pending.ticks_observed.saturating_add(1);
    *slot = Some(pending);
    None
}

/// Build the single `OutcomeRefusalMismatch` entry attributed to an expired pending stop.
pub(crate) fn stop_settle_divergence_entry(
    pending: PendingStopSettle,
    now_us: u64,
    detail: String,
) -> ShadowDivergenceEntry {
    ShadowDivergenceEntry {
        seq: pending.seq,
        release_id: pending.release_id,
        now_us,
        owner: pending.owner,
        event_kind: Some(pending.ev_kind),
        category: DivergenceCategory::OutcomeRefusalMismatch,
        detail,
        violation: None,
        coverage_gap: None,
        reviewed_pr2: None,
    }
}

/// Check if an `Event::Stop` mismatch is solely live still being in `SafetyState::Moving`
/// (with matching `torque_intent`) and should be deferred via `PendingStopSettle` instead of
/// immediately flagging a divergence. Keeps the oldest pending Stop/LeaseLoss in `slot`.
pub(crate) fn try_defer_stop_settle(
    slot: &mut Option<PendingStopSettle>,
    rec: &ShadowRecord,
    ev_kind: ShadowEventKind,
) -> bool {
    let Some(Event::Stop { kind, .. }) = rec.event else {
        return false;
    };
    if !matches!(kind, StopKind::Stop | StopKind::LeaseLoss) {
        return false;
    }
    let pred_stopped = !matches!(
        rec.post_drive_state,
        DriveState::OperationEnabled | DriveState::ReadyToSwitchOn
    );
    if rec.post_intent == rec.live.live_intent && pred_stopped && !rec.live.live_stopped {
        if slot.is_none() {
            *slot = Some(PendingStopSettle {
                seq: rec.seq,
                release_id: rec.release_id,
                stop_now_us: rec.now_us,
                owner: rec.owner,
                ev_kind,
                stop_kind: kind,
                pred_drive_state: rec.post_drive_state,
                pred_intent: rec.post_intent,
                ticks_observed: 0,
            });
        }
        return true;
    }
    false
}

/// Structured parity mismatch returned by PR3 parity checks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ParityMismatch {
    pub category: DivergenceCategory,
    pub detail: String,
    pub coverage_gap: Option<CoverageGapKind>,
}

/// Format an unmatched live hardware write divergence detail using the actual `WriteKind`
/// (instead of printing `kind=None` for `WriteKind::Enable`).
pub(crate) fn format_unmatched_write_detail(rec: &ShadowRecord) -> String {
    let kind_str = match rec.event {
        Some(Event::WriteResult(wr)) => format!("{:?}", wr.kind),
        _ => format!("{:?}", rec.live.live_disable_kind),
    };
    let mask = if !rec.live.live_disable_recipients.is_empty() {
        rec.live.live_disable_recipients.raw()
    } else {
        rec.join.recipient_mask.raw()
    };
    format!("unmatched live hardware write: kind={kind_str} recipients={mask:#x}")
}

/// Evaluate PR3 parity checks for `WriteKind::Motion`, `WriteKind::Hold`, `Event::SerialTimeout`,
/// `Event::CausalSample`, and `Event::HandshakeResult`.
pub(crate) fn check_pr3_event_parity(
    rec: &ShadowRecord,
    post_state: Option<&TorqueState>,
    prev_state: Option<&TorqueState>,
    enable_deadline_unverified: bool,
) -> Option<ParityMismatch> {
    let st = post_state?;
    match rec.event? {
        Event::WriteResult(wr) => match wr.kind {
            WriteKind::Motion => check_write_motion_parity(rec, wr, st),
            WriteKind::Hold => check_write_hold_parity(rec, wr, st),
            _ => None,
        },
        Event::SerialTimeout { device, now_us } => check_serial_timeout_parity(rec, device, now_us, st),
        Event::CausalSample(sample) => check_causal_sample_parity(rec, sample, st, prev_state),
        Event::HandshakeResult {
            group,
            outcome: HandshakeOutcome::Confirmed,
            ..
        } => check_handshake_confirmed_parity(rec, group, st, enable_deadline_unverified),
        _ => None,
    }
}

fn sent_or_ambiguous_mask(wr: WriteResult) -> ChannelMask {
    let mut mask = ChannelMask::EMPTY;
    for c in wr.target_mask.iter() {
        if matches!(
            wr.outcomes[c as usize],
            MotorWriteOutcome::Sent | MotorWriteOutcome::Ambiguous
        ) {
            mask.insert(c);
        }
    }
    mask
}

fn check_write_motion_parity(
    rec: &ShadowRecord,
    wr: WriteResult,
    st: &TorqueState,
) -> Option<ParityMismatch> {
    if wr.group >= st.config.group_count {
        return None;
    }
    let sent = sent_or_ambiguous_mask(wr);
    if sent.is_empty() {
        return None;
    }
    let grp = &st.groups[wr.group as usize];

    // 1. Authorization parity: live motion write must never execute while disarmed,
    //    disabling, faulted, failed-hold, protective, or safe-hold.
    //    Exceptions matching live semantics:
    //    - Non-faulted `QuickStopActive` with `intent == On` is allowed because live `authorized_stop`
    //      cancels motion while leaving the arm `Armed` for subsequent jog/motion commands.
    //    - Non-load-bearing gripper (`LegacyJ7` / `IndependentGripper`) channels may receive motion
    //      writes while a non-protective requested disable is still in `AwaitRestGate` (uncommitted),
    //      because gripper motion does not participate in the arm rest gate.
    let any_load_bearing_sent = sent.iter().any(|c| {
        c < st.config.channel_count && is_rest_gate_participant(st.config.channels[c as usize].role)
    });
    let disable_blocks_motion = match grp.disable_tx {
        Some(tx) => tx.origin.is_protective() || tx.committed_off || any_load_bearing_sent,
        None => grp.pending_disable_dispatch.is_some(),
    };
    let motion_forbidden = grp.torque_intent != TorqueIntent::On
        || disable_blocks_motion
        || !grp.faults.is_empty()
        || matches!(
            grp.drive_state,
            DriveState::SwitchOnDisabled
                | DriveState::Fault
                | DriveState::FaultReactionActive
                | DriveState::FailedHold
                | DriveState::ProtectiveDamping
                | DriveState::ProtectiveDisabling
                | DriveState::ProtectiveDisabled
                | DriveState::SafeHold
        );
    if motion_forbidden {
        return Some(ParityMismatch {
            category: DivergenceCategory::AuthorityRecipientMismatch,
            detail: format!(
                "live motion write sent ({:#x}) while reducer forbids motion (state={:?}, intent={:?}, disable_tx={}, faults={:?})",
                sent.raw(),
                grp.drive_state,
                grp.torque_intent,
                grp.disable_tx.is_some() || grp.pending_disable_dispatch.is_some(),
                grp.faults,
            ),
            coverage_gap: None,
        });
    }

    // 2. Causality parity: every sent/ambiguous channel must record last_motion_write_us >= boundary
    //    and reset any load-bearing rest window.
    let boundary = wr.write_done_us.min(rec.now_us);
    for c in sent.iter() {
        if c >= st.config.channel_count {
            continue;
        }
        let ch_cfg = &st.config.channels[c as usize];
        if matches!(ch_cfg.role, JointRole::PassiveSensor) {
            return Some(ParityMismatch {
                category: DivergenceCategory::AuthorityRecipientMismatch,
                detail: format!("live motion write targeted passive sensor channel {c}"),
                coverage_gap: None,
            });
        }
        let rt = &st.joints[c as usize];
        if rt.last_motion_write_us.is_none_or(|mw| mw < boundary) {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "write_motion boundary not recorded on ch {c}: expected >= {boundary}, got {:?}",
                    rt.last_motion_write_us
                ),
                coverage_gap: None,
            });
        }
        if is_rest_gate_participant(ch_cfg.role)
            && ch_cfg.recipient < st.config.recipient_count
            && st.rest_windows[ch_cfg.recipient as usize].count != 0
        {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "write_motion did not reset rest window for recipient {} (count={})",
                    ch_cfg.recipient, st.rest_windows[ch_cfg.recipient as usize].count
                ),
                coverage_gap: None,
            });
        }
    }
    None
}

fn check_write_hold_parity(
    _rec: &ShadowRecord,
    wr: WriteResult,
    st: &TorqueState,
) -> Option<ParityMismatch> {
    if wr.group >= st.config.group_count {
        return None;
    }
    let sent = sent_or_ambiguous_mask(wr);
    if sent.is_empty() {
        return None;
    }
    for c in sent.iter() {
        if c < st.config.channel_count
            && matches!(st.config.channels[c as usize].role, JointRole::PassiveSensor)
        {
            return Some(ParityMismatch {
                category: DivergenceCategory::AuthorityRecipientMismatch,
                detail: format!("live hold write targeted passive sensor channel {c}"),
                coverage_gap: None,
            });
        }
    }
    let grp = &st.groups[wr.group as usize];
    let hold_allowed = grp.torque_intent == TorqueIntent::On
        || partial_disable_covers_channels(st, wr.group, sent);
    if !hold_allowed {
        return Some(ParityMismatch {
            category: DivergenceCategory::AuthorityRecipientMismatch,
            detail: format!(
                "live hold write sent ({:#x}) while reducer intent is Off with no remaining partial disable (state={:?})",
                sent.raw(),
                grp.drive_state
            ),
            coverage_gap: None,
        });
    }
    if wr.device < st.config.device_count
        && super::reducer::group_requires_holds(grp)
        && st.devices[wr.device as usize].consecutive_contention_skips != 0
    {
        return Some(ParityMismatch {
            category: DivergenceCategory::CausalTimingOrder,
            detail: format!(
                "write_hold sent on device {} did not clear contention streak ({})",
                wr.device, st.devices[wr.device as usize].consecutive_contention_skips
            ),
            coverage_gap: None,
        });
    }
    None
}

fn check_serial_timeout_parity(
    rec: &ShadowRecord,
    device: u8,
    now_us: u64,
    st: &TorqueState,
) -> Option<ParityMismatch> {
    if device >= st.config.device_count {
        return None;
    }
    let d = device as usize;
    let silence = st.config.devices[d].poison_silence_us;
    if let Some(live_q) = rec.live.live_quarantine_us {
        if live_q < silence {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "serial_timeout device {device} live quarantine duration ({live_q} us) < reducer poison_silence_us ({silence} us)"
                ),
                coverage_gap: None,
            });
        }
    }
    if silence > 0 {
        let min_until = now_us.saturating_add(silence);
        if st.devices[d].poisoned_until_us < min_until {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "serial_timeout device {device} poisoned_until_us={} < expected {}",
                    st.devices[d].poisoned_until_us, min_until
                ),
                coverage_gap: None,
            });
        }
    }
    for r in 0..st.config.recipient_count {
        let rcfg = &st.config.recipients[r as usize];
        if rcfg.device == device {
            if st.rest_windows[r as usize].count != 0 {
                return Some(ParityMismatch {
                    category: DivergenceCategory::CausalTimingOrder,
                    detail: format!(
                        "serial_timeout device {device} did not clear rest window on recipient {r}"
                    ),
                    coverage_gap: None,
                });
            }
            let gi = rcfg.group as usize;
            if gi < st.config.group_count as usize {
                if let Some(tx) = st.groups[gi].disable_tx {
                    if !tx.origin.is_protective()
                        && !tx.committed_off
                        && matches!(tx.phase, DisablePhase::AuthorizedForRelease { .. })
                    {
                        return Some(ParityMismatch {
                            category: DivergenceCategory::CausalTimingOrder,
                            detail: format!(
                                "serial_timeout device {device} left unconsumed AuthorizedForRelease on group {}",
                                rcfg.group
                            ),
                            coverage_gap: None,
                        });
                    }
                }
            }
        }
    }
    None
}

fn check_causal_sample_parity(
    rec: &ShadowRecord,
    sample: CausalSample,
    st: &TorqueState,
    prev_state: Option<&TorqueState>,
) -> Option<ParityMismatch> {
    if sample.channel >= st.config.channel_count || sample.is_handshake_ack_only {
        return None;
    }
    let ci = sample.channel as usize;
    let ch_cfg = &st.config.channels[ci];
    if matches!(ch_cfg.role, JointRole::PassiveSensor) {
        return None;
    }
    let dev_rt = &st.devices[ch_cfg.device as usize];
    let prev_poison = prev_state.map_or(dev_rt.poisoned_until_us, |p| {
        p.devices[ch_cfg.device as usize].poisoned_until_us
    });
    let invalid = sample.rx_timestamp_us > sample.now_us
        || sample.rx_timestamp_us > rec.now_us
        || sample.clock_offset_drift_us > CLOCK_OFFSET_MAX_DRIFT_US
        || !sample.position_rad.is_finite()
        || sample.velocity_rad_s.is_some_and(|v| !v.is_finite())
        || sample.rx_timestamp_us < prev_poison
        || sample
            .poll_issued_us
            .is_some_and(|p| p < prev_poison || sample.rx_timestamp_us < p)
        || sample
            .correlated_after_write_done_us
            .is_some_and(|wd| sample.rx_timestamp_us < wd);

    let rec_idx = ch_cfg.recipient as usize;
    if invalid {
        if rec.live.live_sample_accepted == Some(true) {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "live accepted invalid causal_sample on ch {} rejected by reducer (rx={} now={} drift={})",
                    sample.channel,
                    sample.rx_timestamp_us,
                    sample.now_us,
                    sample.clock_offset_drift_us
                ),
                coverage_gap: None,
            });
        }
        if rec_idx < st.config.recipient_count as usize && st.rest_windows[rec_idx].count != 0 {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "invalid causal_sample on ch {} failed to reset rest window (count={})",
                    sample.channel, st.rest_windows[rec_idx].count
                ),
                coverage_gap: None,
            });
        }
        return None;
    }

    // Valid sample: if monotonic relative to prev_state, post-state must record sample timestamp
    // and finite measured position.
    let prev_ts = prev_state.and_then(|p| p.joints[ci].last_sample_us);
    let monotonic = prev_ts.is_none_or(|p| sample.rx_timestamp_us >= p);
    if monotonic {
        let rt = &st.joints[ci];
        if rt.last_sample_us.is_none_or(|ts| ts < sample.rx_timestamp_us)
            || !rt.last_measured_pos_rad.is_some_and(f32::is_finite)
        {
            return Some(ParityMismatch {
                category: DivergenceCategory::CausalTimingOrder,
                detail: format!(
                    "valid causal_sample on ch {} not ingested: last_sample_us={:?} expected>={} pos={:?}",
                    sample.channel, rt.last_sample_us, sample.rx_timestamp_us, rt.last_measured_pos_rad
                ),
                coverage_gap: None,
            });
        }
    }

    // If shared RestPoseEnvelope blocked rest on this group, rest window must never authorize.
    if envelope_blocks_rest_gate(st, ch_cfg.group) && rec.rt_actions.disable_kind == Some(DisableKind::Requested) {
        return Some(ParityMismatch {
            category: DivergenceCategory::AuthorityRecipientMismatch,
            detail: format!(
                "reducer authorized requested disable on group {} despite shared RestPoseEnvelope blocking rest",
                ch_cfg.group
            ),
            coverage_gap: None,
        });
    }
    None
}

fn check_handshake_confirmed_parity(
    rec: &ShadowRecord,
    group: u8,
    st: &TorqueState,
    enable_deadline_unverified: bool,
) -> Option<ParityMismatch> {
    if group >= st.config.group_count {
        return None;
    }
    let grp = &st.groups[group as usize];
    if rec.live.live_is_torqued
        && rec.live.live_refusal.is_none()
        && matches!(grp.drive_state, DriveState::FailedHold | DriveState::SwitchOnDisabled)
    {
        if enable_deadline_unverified && grp.drive_state == DriveState::FailedHold {
            return Some(ParityMismatch {
                category: DivergenceCategory::CoverageGap,
                detail: "handshake confirmed on live while reducer default enable deadline expired (enable deadline unobserved)".into(),
                coverage_gap: Some(CoverageGapKind::EnableDeadlineUnobserved),
            });
        }
        return Some(ParityMismatch {
            category: DivergenceCategory::OutcomeRefusalMismatch,
            detail: format!(
                "handshake confirmed on live (is_torqued=true) while reducer state is {:?}",
                grp.drive_state
            ),
            coverage_gap: None,
        });
    }
    None
}

/// Pending reducer `TorqueOffWouldDrop` refusal emitted on a load-bearing `CausalSample` whose
/// live refusal is surfaced asynchronously when actuation/poll settles (`DisableRefusal`).
#[derive(Debug, Clone, Copy)]
pub(super) struct PendingCausalRefusal {
    pub seq: u64,
    pub release_id: u64,
    pub generation: u64,
    pub deadline_us: u64,
    pub owner: ShadowOwner,
    pub channel: u8,
    pub refusal: RefusalCode,
}

fn causal_refusal_divergence_entry(
    pending: PendingCausalRefusal,
    now_us: u64,
    detail: String,
) -> ShadowDivergenceEntry {
    ShadowDivergenceEntry {
        seq: pending.seq,
        release_id: pending.release_id,
        now_us,
        owner: pending.owner,
        event_kind: Some(ShadowEventKind::CausalSample),
        category: DivergenceCategory::OutcomeRefusalMismatch,
        detail,
        violation: None,
        coverage_gap: None,
        reviewed_pr2: None,
    }
}

/// Reconcile or expire an armed [`PendingCausalRefusal`] against subsequent ordered shadow records.
/// - Matching typed `DisableRefusal { live_refusal: TorqueOffWouldDrop }` on the same stop
///   generation reconciles cleanly (`None`).
/// - Any non-matching refusal kind (`DisableRequestExpired`, `LeaseFenced`, `EStopActive`, `Other`)
///   or wrong generation emits `OutcomeRefusalMismatch` immediately.
/// - Budget exhaustion or lock contention defers cleanly up to the attempt's `deadline_us` (1 s
///   request lifetime); missing live refusal past `deadline_us` or upon a new `DisableRequest`
///   emits `OutcomeRefusalMismatch`.
/// - Live `Sent`/`Ambiguous` clears the pending refusal so `unmatched_live_write` (`MissingAction`)
///   remains the single primary divergence.
pub(super) fn step_pending_causal_refusal_on_record(
    slot: &mut Option<PendingCausalRefusal>,
    rec: &ShadowRecord,
) -> Option<ShadowDivergenceEntry> {
    let pending = (*slot)?;
    match rec.event {
        Some(Event::WriteResult(wr)) if wr.kind == WriteKind::DisableRequested => {
            if !rec.live.live_disable_recipients.is_empty() {
                *slot = None;
                return None;
            }
            if let Some(live_ref) = rec.live.live_refusal {
                *slot = None;
                if rec.join.generation == pending.generation
                    && live_ref == super::shadow::LiveRefusalKind::TorqueOffWouldDrop
                {
                    return None;
                }
                return Some(causal_refusal_divergence_entry(
                    pending,
                    rec.now_us,
                    format!(
                        "reducer refused ({:?}, gen={}) on causal_sample ch={} at release {}, but live surfaced {:?} (gen={}) at release {}",
                        pending.refusal, pending.generation, pending.channel, pending.release_id,
                        live_ref, rec.join.generation, rec.release_id
                    ),
                ));
            }
            let all_deferred = wr.target_mask.iter().all(|c| {
                matches!(
                    wr.outcomes[c as usize],
                    MotorWriteOutcome::Deferred
                        | MotorWriteOutcome::LockContended
                        | MotorWriteOutcome::NotTargeted
                )
            });
            if all_deferred {
                return None;
            }
            *slot = None;
            Some(causal_refusal_divergence_entry(
                pending,
                rec.now_us,
                format!(
                    "reducer refused ({:?}, gen={}) on causal_sample ch={} at release {}, but live reported untyped disable write error at release {}",
                    pending.refusal, pending.generation, pending.channel, pending.release_id, rec.release_id
                ),
            ))
        }
        Some(Event::Stop { .. }) => {
            *slot = None;
            None
        }
        Some(Event::DisableRequest { .. }) => {
            *slot = None;
            Some(causal_refusal_divergence_entry(
                pending,
                rec.now_us,
                format!(
                    "reducer refused ({:?}, gen={}) on causal_sample ch={} at release {}, but live started a new disable without surfacing TorqueOffWouldDrop",
                    pending.refusal, pending.generation, pending.channel, pending.release_id
                ),
            ))
        }
        Some(Event::Release { .. } | Event::TransitionWake { .. })
            if rec.now_us >= pending.deadline_us =>
        {
            *slot = None;
            Some(causal_refusal_divergence_entry(
                pending,
                rec.now_us,
                format!(
                    "reducer refused ({:?}, gen={}) on causal_sample ch={} at release {}, but live never surfaced TorqueOffWouldDrop before deadline {}",
                    pending.refusal, pending.generation, pending.channel, pending.release_id, pending.deadline_us
                ),
            ))
        }
        _ => None,
    }
}

/// Returns `(true, prev_div)` when a reducer refusal on a non-request event (`Stop` preemption or
/// load-bearing `CausalSample` rest-gate veto) is legitimately surfaced asynchronously on live;
/// for load-bearing `CausalSample`, arms `slot` with the attempt's generation and `deadline_us`
/// so a missing or mismatched live refusal still produces `OutcomeRefusalMismatch`.
/// Explicit gripper/tool payload vetoes are never deferred.
pub(super) fn try_defer_async_reducer_refusal(
    slot: &mut Option<PendingCausalRefusal>,
    state: Option<&TorqueState>,
    prev_state: Option<&TorqueState>,
    rec: &ShadowRecord,
    pr: RefusalCode,
) -> (bool, Option<ShadowDivergenceEntry>) {
    if matches!(rec.event, Some(Event::Stop { .. }))
        && matches!(pr, RefusalCode::PreemptedByStop | RefusalCode::EnableFailed)
    {
        return (true, None);
    }
    if let Some(Event::CausalSample(sample)) = rec.event {
        let is_load_bearing = state.is_some_and(|st| {
            st.config
                .channels
                .get(sample.channel as usize)
                .is_some_and(|ch| matches!(ch.role, JointRole::LoadBearing))
        });
        if pr == RefusalCode::TorqueOffWouldDrop && is_load_bearing {
            let deadline_us = prev_state
                .and_then(|st| st.groups[0].disable_tx.map(|tx| tx.deadline_us))
                .unwrap_or_else(|| rec.now_us.saturating_add(1_000_000));
            let expired = slot.replace(PendingCausalRefusal {
                seq: rec.seq,
                release_id: rec.release_id,
                generation: rec.join.generation,
                deadline_us,
                owner: rec.owner,
                channel: sample.channel,
                refusal: pr,
            });
            let div = expired.map(|prev| {
                causal_refusal_divergence_entry(
                    prev,
                    rec.now_us,
                    format!(
                        "reducer refused ({:?}, gen={}) on causal_sample ch={} at release {}, superseded at release {} without live refusal",
                        prev.refusal, prev.generation, prev.channel, prev.release_id, rec.release_id
                    ),
                )
            });
            return (true, div);
        }
    }
    (false, None)
}

/// Returns true when an undispatched `PendingDisableExpectation` (`remaining == expected`) has
/// been cleanly retired by the reducer via a zero-sent deferred/rejected write result or a
/// `CausalSample`/`RestEnvelopeUpdate` `TorqueOffWouldDrop` revocation.
pub(super) fn should_retire_undispatched_pending_disable(
    rec: &ShadowRecord,
    state: Option<&TorqueState>,
    dispatch_id: u64,
    undispatched: bool,
) -> bool {
    if !undispatched {
        return false;
    }
    let reducer_retired = state.is_some_and(|st| {
        st.groups[0]
            .pending_disable_dispatch
            .is_none_or(|p| p.dispatch_id != dispatch_id)
            && st.groups[0].torque_intent == TorqueIntent::On
    });
    if !reducer_retired {
        return false;
    }
    match rec.event {
        Some(Event::WriteResult(wr))
            if matches!(wr.kind, WriteKind::DisableRequested | WriteKind::DisableProtective)
                && rec.live.live_disable_recipients.is_empty()
                && (wr.dispatch_id == dispatch_id || wr.dispatch_id == 0) =>
        {
            wr.target_mask.iter().all(|c| {
                matches!(
                    wr.outcomes[c as usize],
                    MotorWriteOutcome::Deferred
                        | MotorWriteOutcome::LockContended
                        | MotorWriteOutcome::NotTargeted
                        | MotorWriteOutcome::RejectedStale
                )
            })
        }
        Some(Event::CausalSample(_) | Event::RestEnvelopeUpdate { .. }) => {
            rec.rt_actions.refusal == Some(RefusalCode::TorqueOffWouldDrop)
        }
        _ => false,
    }
}
