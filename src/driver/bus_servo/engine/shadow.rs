use std::time::Instant;

use super::FeetechArmDriver;
use crate::driver::{PendingDisableShadowBatch, ShadowExt};
use crate::transport::Transport;

impl<T: Transport> ShadowExt for FeetechArmDriver<T> {
    fn shadow_vendor_kind(&self) -> crate::torque::VendorKind {
        crate::torque::VendorKind::Feetech
    }

    fn set_shadow_enabled(&mut self, enabled: bool) {
        self.shadow_staging.set_enabled(enabled);
    }

    fn attach_shadow_overflow(
        &mut self,
        overflow: Option<std::sync::Arc<crate::torque::shadow::ShadowOverflowAtomics>>,
    ) {
        self.shadow_staging.attach_overflow(overflow);
    }

    fn drain_shadow_observations(
        &mut self,
        out: &mut [Option<crate::torque::shadow::ShadowDriverObs>],
    ) -> crate::torque::shadow::ShadowStagingDrain {
        if self.pending_disable_shadow.is_some() {
            let now = self.clock_now();
            self.seal_pending_shadow_disable_batch(now);
        }
        self.shadow_staging.drain_into(out)
    }

    fn seal_pending_shadow_disable_batch(&mut self, captured_at: Instant) {
        PendingDisableShadowBatch::flush_into(
            &mut self.pending_disable_shadow,
            &mut self.shadow_staging,
            captured_at,
        );
    }

    fn discard_shadow_observations(&mut self) -> (u64, u64) {
        let pending = u64::from(self.pending_disable_shadow.take().is_some());
        let (undrained, dropped) = self.shadow_staging.discard();
        (undrained.saturating_add(pending), dropped)
    }

    fn staged_shadow_len(&self) -> usize {
        self.shadow_staging.len() + usize::from(self.pending_disable_shadow.is_some())
    }

    fn has_staged_shadow_work(&self) -> bool {
        self.shadow_staging.has_pending_or_dropped() || self.pending_disable_shadow.is_some()
    }

    fn uses_post_call_executor_tap(&self) -> bool {
        true
    }

    fn stages_own_write_results(&self) -> bool {
        !self.rt.active
    }

    fn copy_line_quarantines_since(
        &self,
        seen_seq: u64,
        out: &mut [(Option<Instant>, u64)],
    ) -> (usize, u64, u64) {
        self.line.copy_quarantines_since(seen_seq, out)
    }

    fn copy_axis_rx_meta(&self, out: &mut [crate::driver::ShadowAxisRxMeta]) -> usize {
        let count = self.servo_ids.len().min(out.len());
        let settle = crate::driver::TORQUE_CAUSAL_SETTLE_WINDOW;
        for (axis, slot) in out.iter_mut().take(count).enumerate() {
            let poll_issued = self.last_feedback_instant.get(axis).copied().flatten();
            let last_mw = self.last_motion_write_at.get(axis).copied().flatten();
            let live_post_settle = match (poll_issued, last_mw) {
                (Some(p), Some(w)) => p > w + settle,
                (Some(_), None) => true,
                _ => false,
            };
            *slot = crate::driver::ShadowAxisRxMeta {
                poll_issued,
                last_motion_write_at: last_mw,
                reported_enabled: self
                    .reported_enable
                    .get(axis)
                    .copied()
                    .flatten()
                    .map(|v| v == 1),
                live_post_settle,
            };
        }
        count
    }

    fn copy_disable_dispatches_since(
        &self,
        seen_seq: u64,
        out: &mut [Option<crate::driver::ShadowDisableDispatch>],
    ) -> (usize, u64, u64) {
        let latest = self.rt.disable_dispatch_seq;
        if latest <= seen_seq {
            return (0, seen_seq, 0);
        }
        let cap = self.rt.disable_dispatch_history.len() as u64;
        let oldest_kept = latest.saturating_sub(cap);
        let dropped = oldest_kept.saturating_sub(seen_seq);
        let start_seq = seen_seq.max(oldest_kept).saturating_add(1);
        let mut copied = 0usize;
        let mut cur_seen = seen_seq.max(oldest_kept);
        for seq in start_seq..=latest {
            if copied >= out.len() {
                break;
            }
            let slot = (seq.wrapping_sub(1) as usize) & (self.rt.disable_dispatch_history.len() - 1);
            if let Some(item) = self.rt.disable_dispatch_history[slot] {
                if item.seq == seq {
                    out[copied] = Some(item);
                    copied += 1;
                    cur_seen = seq;
                }
            }
        }
        (copied, cur_seen, dropped)
    }

    fn enable_attempt_id(&self) -> u64 {
        if self.rt.active {
            self.rt.shadow_enable_attempt_id
        } else {
            0
        }
    }

    fn enable_dispatched_mask(&self) -> u64 {
        if self.rt.active && self.rt.shadow_enable_proven {
            self.axis_mask()
        } else {
            0
        }
    }

    fn enable_unproven_mask(&self) -> u64 {
        if self.rt.active && self.rt.shadow_enable_unproven {
            self.axis_mask()
        } else {
            0
        }
    }

    fn enable_dispatch_attribution(&self) -> crate::torque::shadow_dispatch::DispatchAttribution {
        crate::torque::shadow_dispatch::DispatchAttribution::Batch
    }

    fn active_enable_expires(&self) -> Option<Instant> {
        FeetechArmDriver::active_enable_expires(self)
    }
}

#[cfg(any(test, feature = "testing"))]
impl<T: Transport> FeetechArmDriver<T> {
    /// Test helper: trigger one RT line quarantine at `clock_now()` via the live `Line` state.
    #[doc(hidden)]
    pub fn testing_enter_line_quarantine(&mut self) {
        let now = self.clock_now();
        self.line
            .quarantine(now, crate::protocol::feetech::testing_line::QuarantineReason::ExchangeFailed);
    }

    #[doc(hidden)]
    pub fn testing_mark_startup_probe_complete(&mut self) {
        self.feetech_startup_probe_complete = true;
    }
}
