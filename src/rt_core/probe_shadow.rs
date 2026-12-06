//! PR4a-2 step 1 shadow-capture, overflow baseline, and standalone SAFE-HOLD probe recorders.

use std::cell::Cell;

use super::imp::{with_active_rec, ACTIVE_ON, RELEASE_SHADOW_OV_START, SLOT_CPU_START_NS};
use super::*;

/// Pure delta calculation conserving lost records across tap/driver-staging commits into
/// owner staging (`staging_dropped + tap_dropped + driver_staging_dropped + ring_dropped`).
#[inline]
pub(crate) fn apply_shadow_overflow_snapshot(
    rec: &mut ProbeRecord,
    before: crate::torque::shadow_tap::ShadowProbeOverflowSnapshot,
    after: crate::torque::shadow_tap::ShadowProbeOverflowSnapshot,
) {
    let total_lost = |s: crate::torque::shadow_tap::ShadowProbeOverflowSnapshot| -> u64 {
        s.staging_dropped_records
            .saturating_add(s.tap_dropped)
            .saturating_add(s.driver_staging_dropped)
            .saturating_add(s.ring_dropped_records)
    };
    let records_delta = total_lost(after).saturating_sub(total_lost(before));
    let staging_ev_delta = after
        .staging_overflow_events
        .saturating_sub(before.staging_overflow_events);
    let ring_ev_delta = after
        .ring_overflow_events
        .saturating_sub(before.ring_overflow_events);
    let tap_new_ev = u64::from(after.tap_dropped > before.tap_dropped);
    let drv_new_ev = u64::from(after.driver_staging_dropped > before.driver_staging_dropped);
    let committed_transfers = u64::from(after.tap_dropped < before.tap_dropped)
        + u64::from(after.driver_staging_dropped < before.driver_staging_dropped);
    let net_staging_ev = staging_ev_delta.saturating_sub(committed_transfers);
    let mut events_delta = net_staging_ev
        .saturating_add(ring_ev_delta)
        .saturating_add(tap_new_ev)
        .saturating_add(drv_new_ev);
    if records_delta > 0 && events_delta == 0 {
        events_delta = 1;
    }
    rec.shadow_fifo_depth = after.fifo_len;
    rec.shadow_tap_depth = after.tap_len;
    rec.shadow_tap_dropped_total = after.tap_dropped;
    rec.shadow_staging_overflow_events_total = after.staging_overflow_events;
    rec.shadow_staging_dropped_total = after.staging_dropped_records;
    rec.shadow_driver_staging_dropped_total = after.driver_staging_dropped;
    rec.shadow_ring_overflow_events_total = after.ring_overflow_events;
    rec.shadow_interval_unverifiable = after.interval_unverifiable;
    rec.shadow_loss_records_delta = records_delta;
    rec.shadow_loss_events_delta = events_delta;
}

/// Captures the pre-release shadow overflow/loss baseline so `mark_slot_done` / SAFE-HOLD
/// slot completion can attribute exact per-release loss deltas without double counting.
#[inline]
pub fn mark_shadow_release_start(shadow: &crate::torque::shadow::ShadowRuntime) {
    if !ACTIVE_ON.with(Cell::get) {
        return;
    }
    let snap = shadow.probe_overflow_snapshot();
    RELEASE_SHADOW_OV_START.with(|c| c.set(Some(snap)));
}

#[inline]
pub fn mark_slot_done(core: &crate::supervisor::SupervisorInner, shadow_ran: bool) {
    if !ACTIVE_ON.with(Cell::get) {
        return;
    }
    let now = mono_ns();
    let cpu_ns = if shadow_ran {
        thread_cpu_ns().saturating_sub(SLOT_CPU_START_NS.with(Cell::get))
    } else {
        0
    };
    let q_after = core.torque_shadow.pending_len().min(u32::MAX as usize) as u32;
    let ov_after = core.torque_shadow.probe_overflow_snapshot();
    let ov_before = RELEASE_SHADOW_OV_START.with(Cell::get).unwrap_or(ov_after);
    with_active_rec(|rec| {
        rec.t_slot_done_ns = now;
        rec.shadow_ran = shadow_ran;
        rec.shadow_queue_depth_after = q_after;
        rec.shadow_total_cpu_ns = cpu_ns;
        apply_shadow_overflow_snapshot(rec, ov_before, ov_after);
    });
}

/// Records SAFE-HOLD release classification (`SafeHold`, `SafeHoldHold`, `SafeHoldPostExit`).
#[inline]
pub fn set_release_class_for_safe_hold(class: ProbeEventClass, repeated_hold: bool) {
    with_active_rec(|rec| {
        rec.event_class = class;
        rec.repeated_hold = repeated_hold;
    });
}

/// Stamps `t_slot_enter_ns`, `shadow_queue_depth_before`, and skip bits for a SAFE-HOLD tick.
#[inline]
pub fn mark_safe_hold_slot_enter(
    shadow: Option<&crate::torque::shadow::ShadowRuntime>,
    skip_bits: u32,
) {
    if !ACTIVE_ON.with(Cell::get) {
        return;
    }
    let now = mono_ns();
    let cpu_now = thread_cpu_ns();
    SLOT_CPU_START_NS.with(|c| c.set(cpu_now));
    let q_before = shadow.map_or(0, |s| s.pending_len().min(u32::MAX as usize) as u32);
    let mut bits = skip_bits;
    if shadow.is_none_or(|s| !s.is_enabled()) {
        bits |= SKIP_SHADOW_DISABLED;
    }
    with_active_rec(|rec| {
        rec.t_slot_enter_ns = now;
        rec.skip_reason_bits |= bits;
        rec.shadow_queue_depth_before = q_before;
    });
}

/// Stamps `t_slot_done_ns`, `shadow_queue_depth_after`, CPU time, and overflow snapshot for a SAFE-HOLD tick.
#[inline]
pub fn mark_safe_hold_slot_done(
    shadow: Option<&crate::torque::shadow::ShadowRuntime>,
    shadow_ran: bool,
) {
    if !ACTIVE_ON.with(Cell::get) {
        return;
    }
    let now = mono_ns();
    let cpu_ns = if shadow_ran {
        thread_cpu_ns().saturating_sub(SLOT_CPU_START_NS.with(Cell::get))
    } else {
        0
    };
    let q_after = shadow.map_or(0, |s| s.pending_len().min(u32::MAX as usize) as u32);
    let ov_after = shadow.map(crate::torque::shadow::ShadowRuntime::probe_overflow_snapshot);
    let ov_before = RELEASE_SHADOW_OV_START.with(Cell::get);
    with_active_rec(|rec| {
        rec.t_slot_done_ns = now;
        rec.shadow_ran = shadow_ran;
        rec.shadow_queue_depth_after = q_after;
        rec.shadow_total_cpu_ns = cpu_ns;
        if let Some(after) = ov_after {
            apply_shadow_overflow_snapshot(rec, ov_before.unwrap_or(after), after);
        }
    });
}

/// Records one `"shadow_capture"` phase invocation (tap capture incl. history copies).
#[inline]
pub fn mark_shadow_capture(start_ns: u64, items: usize) {
    if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
        return;
    }
    let elapsed = mono_ns().saturating_sub(start_ns);
    let n = items.min(u32::MAX as usize) as u32;
    with_active_rec(|rec| {
        rec.shadow_capture_ns = rec.shadow_capture_ns.saturating_add(elapsed);
        rec.shadow_capture_calls = rec.shadow_capture_calls.saturating_add(1);
        rec.shadow_capture_items = rec.shadow_capture_items.saturating_add(n);
    });
}
