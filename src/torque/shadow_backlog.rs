//! Resumable torque-shadow backlog storage, incremental ordered insertion, O(1) cap discard,
//! and merge-before-reduce scheduling (PR4a-2 step 2).
//!
//! Guarantees:
//! - **Zero RT heap allocations, locks, or frees**: all 1,024-slot lanes (`pending_inputs`,
//!   `tap_buf`, driver staging) are preallocated before RT.
//! - **Bounded tap slot ceiling**: compile-time `const` assertion enforces
//!   `size_of::<Option<OrderedTapRecord>>() <= 192` per target (<= 192 KiB for 1,024 slots).
//! - **Incremental ordered insertion with persisted cursors**: ordered appends use the O(1) tail
//!   fast path (1 unit); out-of-order inserts charge 1 unit per setup/comparison/displaced slot
//!   and persist `(pos, carry_seq, phase)` across slots without blocking or corrupting the ring.
//! - **N2 lifecycle completion**: [`ShadowRuntime::finish_pending_insertion`] restores the pending
//!   ring and carried sequence before any unbounded flush, startup mount/flush, handback, or Drop.
//! - **N3 pending-queue ordering**: records with keys earlier than an already-reduced prefix are
//!   inserted in key order among pending records with a sequence strictly after the reduced prefix
//!   (no spurious loss boundary).
//! - **N4 merge-before-reduce**: reduction runs strictly when driver staging and tap lanes are
//!   both empty and no insertion is in progress.
//! - **N1 O(1) cap discard**: at 128 releases of backlog age or 1,024 outstanding records across
//!   lanes, abandons the backlog as one unverifiable interval without walking slots, publishes the
//!   existing loss cutoff & `interval_unverifiable` (surviving remount), resets active bindings,
//!   freezes all four `seen_*_seq` history cursors, and disables further shadow capture/reduction
//!   for the rest of the session.

use std::sync::atomic::Ordering;
use std::time::Instant;

use crate::driver::ArmDriver;
use crate::torque::shadow::{
    driver_obs_edge_instant, DisableBinding, EnableBinding, ParkBinding, ShadowDriverObs,
    ShadowInput, ShadowInputKind, ShadowRuntime, ShadowStagingDrain,
};
use crate::torque::shadow_dispatch::DispatchAttribution;
use crate::torque::shadow_staging::LossBoundary;
use crate::torque::shadow_tap::{OrderedTapRecord, ORDER_RANK_NORMAL};
use crate::torque::WriteKind;

/// Compile-time ceiling on one stored tap slot (`<= 192 B` per target => `<= 192 KiB` for 1,024 slots).
pub const MAX_TAP_SLOT_BYTES: usize = 192;

const _: () = assert!(
    std::mem::size_of::<Option<OrderedTapRecord>>() <= MAX_TAP_SLOT_BYTES,
    "Option<OrderedTapRecord> exceeds 192-byte per-target slot ceiling"
);

/// Maximum backlog age in releases before O(1) session cap discard triggers (N1).
pub const SHADOW_BACKLOG_MAX_AGE_RELEASES: u64 = 128;

/// Maximum outstanding records across `(pending_inputs + tap_buf + driver_staging)` before O(1)
/// session cap discard triggers (N1).
pub const SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS: usize = 1024;

/// Summary of work performed during one budgeted resumable backlog slot.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BacklogSlotProgress {
    pub units_used: usize,
    pub driver_records_admitted: usize,
    pub tap_records_admitted: usize,
    pub insertions_completed: usize,
    pub records_reduced: usize,
    pub cap_discarded: bool,
    pub stopped_by_deadline: bool,
    pub stopped_by_budget: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InsertionPhase {
    /// Compare `pending_inputs[head + pos - 1]` against `new_key` (or place if `pos == 0`).
    Compare,
    /// Displace `pending_inputs[head + pos - 1]` into `pending_inputs[head + pos]` and advance `pos`.
    Shift,
}

/// Persisted cursor state for an interrupted ordered insertion into `pending_inputs`.
///
/// Invariant while `Some(ins)` is active:
/// - `pending_len` already includes the slot reserved for this record.
/// - Logical offsets `[0 .. pos)` hold the sorted unshifted prefix with their original `seq`s.
/// - Logical offsets `(pos .. pending_len)` hold the sorted already-shifted suffix with `seq`s
///   shifted right by one (`pending_inputs[head + pos + 1].seq > carry_seq`).
/// - Logical offset `pos` is the active hole awaiting either the displaced `pos - 1` or `ins`.
#[derive(Debug, Clone, Copy)]
struct PendingInsertion {
    pos: usize,
    carry_seq: u64,
    phase: InsertionPhase,
    edge_instant: Instant,
    order_rank: u8,
    order_seq: u64,
    kind: ShadowInputKind,
    attribution: DispatchAttribution,
    captured_release: u64,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct UnresolvedLoss {
    pub(super) dropped: u64,
    pub(super) boundary: LossBoundary,
    pub(super) scan_offset: usize,
    pub(super) fallback_seq: Option<u64>,
}

/// Fixed-capacity zero-allocation queue of unresolved lane loss boundaries waiting for both
/// driver staging and tap lanes to finish merging before budgeted cutoff resolution (M2).
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct UnresolvedLossQueue {
    slots: [Option<UnresolvedLoss>; 4],
    len: usize,
}

#[inline]
fn merge_loss_boundaries(a: LossBoundary, b: LossBoundary) -> LossBoundary {
    match (a, b) {
        (LossBoundary::ConservativeEarliestPending, _)
        | (_, LossBoundary::ConservativeEarliestPending) => {
            LossBoundary::ConservativeEarliestPending
        }
        (LossBoundary::AtOrAfterInstant(t1), LossBoundary::AtOrAfterInstant(t2)) => {
            LossBoundary::AtOrAfterInstant(t1.min(t2))
        }
        (LossBoundary::AtOrAfterKey(k1), LossBoundary::AtOrAfterKey(k2)) => {
            LossBoundary::AtOrAfterKey(k1.min(k2))
        }
        (LossBoundary::AfterKey(k1), LossBoundary::AfterKey(k2)) => {
            LossBoundary::AfterKey(k1.min(k2))
        }
        (LossBoundary::AtFallbackSeq, other) | (other, LossBoundary::AtFallbackSeq) => other,
        _ => LossBoundary::ConservativeEarliestPending,
    }
}

impl UnresolvedLossQueue {
    #[inline]
    pub(super) fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub(super) fn clear(&mut self) {
        self.slots = [None; 4];
        self.len = 0;
    }

    #[inline]
    pub(super) fn push(&mut self, dropped: u64, boundary: LossBoundary) {
        if dropped == 0 {
            return;
        }
        if self.len < self.slots.len() {
            self.slots[self.len] = Some(UnresolvedLoss {
                dropped,
                boundary,
                scan_offset: 0,
                fallback_seq: None,
            });
            self.len += 1;
        } else if let Some(last) = self.slots[self.len - 1].as_mut() {
            last.dropped = last.dropped.saturating_add(dropped);
            last.boundary = merge_loss_boundaries(last.boundary, boundary);
            last.scan_offset = 0;
        }
    }

    #[inline]
    pub(super) fn reset_scan_cursor(&mut self) {
        if let Some(head) = self.slots[0].as_mut() {
            head.scan_offset = 0;
        }
    }

    #[inline]
    fn front_mut(&mut self) -> Option<&mut UnresolvedLoss> {
        if self.len == 0 {
            None
        } else {
            self.slots[0].as_mut()
        }
    }

    #[inline]
    fn pop_front(&mut self) -> Option<UnresolvedLoss> {
        if self.len == 0 {
            return None;
        }
        let item = self.slots[0].take();
        for i in 1..self.len {
            self.slots[i - 1] = self.slots[i].take();
        }
        self.len -= 1;
        item
    }

    #[inline]
    pub(super) fn total_dropped(&self) -> u64 {
        let mut sum = 0u64;
        for slot in self.slots.iter().take(self.len).flatten() {
            sum = sum.saturating_add(slot.dropped);
        }
        sum
    }

    #[inline]
    pub(super) fn earliest_fallback_seq(&self) -> Option<u64> {
        let mut min_seq: Option<u64> = None;
        for slot in self.slots.iter().take(self.len).flatten() {
            if let Some(s) = slot.fallback_seq {
                min_seq = Some(min_seq.map_or(s, |p| p.min(s)));
            }
        }
        min_seq
    }
}

/// Fixed-size O(1) oldest-remaining-record epoch tracker (zero heap allocation, bounded ring).
///
/// Tracks per-release live record counts across a 256-release window (`> 128`-release N1 cap),
/// advancing `oldest` strictly when all records from `oldest` have been popped/reduced so steady
/// 1-in/1-out flows never accumulate spurious age while a stalled record ages accurately.
#[derive(Debug, Clone, Copy)]
pub(super) struct EpochAgeTracker {
    counts: [u16; 256],
    oldest: Option<u64>,
    total: usize,
}

impl Default for EpochAgeTracker {
    fn default() -> Self {
        Self {
            counts: [0; 256],
            oldest: None,
            total: 0,
        }
    }
}

impl EpochAgeTracker {
    #[inline]
    pub(super) fn clear(&mut self) {
        if self.total > 0 || self.oldest.is_some() {
            self.counts = [0; 256];
            self.oldest = None;
            self.total = 0;
        }
    }

    #[inline]
    fn bucket_for(&self, epoch: u64) -> usize {
        if let Some(o) = self.oldest {
            if epoch.saturating_sub(o) >= 255 {
                return (o.wrapping_add(255) as usize) & 255;
            }
        }
        (epoch as usize) & 255
    }

    #[inline]
    pub(super) fn push_n(&mut self, epoch: u64, n: usize) {
        if n == 0 {
            return;
        }
        let add = n.min(u16::MAX as usize) as u16;
        let idx = self.bucket_for(epoch);
        self.counts[idx] = self.counts[idx].saturating_add(add);
        self.total = self.total.saturating_add(n);
        self.oldest = Some(self.oldest.map_or(epoch, |o| o.min(epoch)));
    }

    #[inline]
    pub(super) fn remove_at(&mut self, epoch: u64, current_epoch: u64) {
        if self.total == 0 {
            self.oldest = None;
            return;
        }
        let idx = self.bucket_for(epoch);
        self.counts[idx] = self.counts[idx].saturating_sub(1);
        self.total -= 1;
        if self.total == 0 {
            self.counts[idx] = 0;
            self.oldest = None;
            return;
        }
        if let Some(o) = self.oldest {
            if self.counts[(o as usize) & 255] == 0 {
                let limit = current_epoch.min(o.saturating_add(255));
                let mut cur = o.saturating_add(1);
                while cur <= limit {
                    if self.counts[(cur as usize) & 255] > 0 {
                        self.oldest = Some(cur);
                        return;
                    }
                    cur = cur.saturating_add(1);
                }
                self.oldest = Some(current_epoch);
            }
        }
    }

    #[inline]
    pub(super) fn pop_oldest(&mut self, current_epoch: u64) -> Option<u64> {
        let o = self.oldest?;
        self.remove_at(o, current_epoch);
        Some(o)
    }

    #[inline]
    pub(super) fn sync_fifo_len(&mut self, actual_len: usize, current_epoch: u64) {
        if actual_len == 0 {
            self.clear();
        } else if actual_len > self.total {
            self.push_n(current_epoch, actual_len - self.total);
        } else if actual_len < self.total {
            let drop_n = self.total - actual_len;
            for _ in 0..drop_n {
                if self.pop_oldest(current_epoch).is_none() {
                    break;
                }
            }
        }
    }

    #[inline]
    pub(super) fn oldest(&self) -> Option<u64> {
        self.oldest
    }
}

/// Per-lane oldest-remaining-record epoch trackers stored inside `Box<ShadowRuntimeInner>` so
/// disabled runtimes allocate zero bytes.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct BacklogAgeTrackers {
    pub(super) pending: EpochAgeTracker,
    pub(super) tap: EpochAgeTracker,
    pub(super) driver: EpochAgeTracker,
}

impl BacklogAgeTrackers {
    #[inline]
    pub(super) fn clear(&mut self) {
        self.pending.clear();
        self.tap.clear();
        self.driver.clear();
    }

    #[inline]
    pub(super) fn oldest_across_lanes(&self) -> Option<u64> {
        [self.pending.oldest(), self.tap.oldest(), self.driver.oldest()]
            .into_iter()
            .flatten()
            .min()
    }
}

/// Inline resumable-backlog state carried by [`ShadowRuntime`] (fixed-size, zero heap alloc).
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct ShadowBacklogState {
    pending_insertion: Option<PendingInsertion>,
    pub(super) unresolved_losses: UnresolvedLossQueue,
    staging_max_kept_key: Option<(Instant, u8, u64)>,
    tap_max_kept_key: Option<(Instant, u8, u64)>,
    pub(super) current_release_epoch: u64,
    pub(super) session_discarded: bool,
}

impl ShadowBacklogState {
    #[inline]
    pub(super) fn from_retired(unresolved_losses: UnresolvedLossQueue) -> Self {
        Self {
            unresolved_losses,
            ..Default::default()
        }
    }

    #[inline]
    pub(super) fn has_pending_insertion(&self) -> bool {
        self.pending_insertion.is_some()
    }

    #[inline]
    pub(super) fn has_unresolved_loss(&self) -> bool {
        !self.unresolved_losses.is_empty()
    }

    /// Reset transient backlog cursors on driver remount while preserving `session_discarded`.
    #[inline]
    pub(super) fn reset_for_remount(&mut self) {
        self.pending_insertion = None;
        self.unresolved_losses.clear();
        self.staging_max_kept_key = None;
        self.tap_max_kept_key = None;
    }

    #[inline]
    fn clear_active_metadata(&mut self) {
        self.pending_insertion = None;
        self.unresolved_losses.clear();
        self.staging_max_kept_key = None;
        self.tap_max_kept_key = None;
    }
}

impl ShadowRuntime {
    /// True while an incremental ordered insertion into `pending_inputs` is paused mid-shift.
    #[inline]
    pub fn has_pending_insertion(&self) -> bool {
        self.backlog.has_pending_insertion()
    }

    /// True once N1 session cap discard has permanently ended shadow verification until process restart.
    #[inline]
    pub fn is_session_discarded(&self) -> bool {
        self.backlog.session_discarded
    }

    /// Advance the release counter used to track oldest-remaining-record age for the 128-release N1 cap.
    #[inline]
    pub fn note_release_boundary(&mut self, driver_staged_len: usize) {
        if !self.is_enabled() {
            return;
        }
        self.backlog.current_release_epoch = self.backlog.current_release_epoch.saturating_add(1);
        let cur = self.backlog.current_release_epoch;
        if let Some(ref mut inner) = self.inner {
            let tap_len = inner.tap_buf.len();
            inner.backlog_ages.tap.sync_fifo_len(tap_len, cur);
            inner.backlog_ages.driver.sync_fifo_len(driver_staged_len, cur);
        }
    }

    /// Current release age of the oldest remaining record across all lanes (`0` when empty).
    #[inline]
    pub fn backlog_age_releases(&self) -> u64 {
        let oldest = self
            .inner
            .as_ref()
            .and_then(|i| i.backlog_ages.oldest_across_lanes());
        oldest.map_or(0, |start| self.backlog.current_release_epoch.saturating_sub(start))
    }

    /// Total outstanding records across `(pending_inputs + tap_buf + driver_staged_len)` in O(1).
    #[inline]
    pub fn outstanding_backlog_len(&self, driver_staged_len: usize) -> usize {
        self.pending_len
            .saturating_add(self.inner.as_ref().map_or(0, |i| i.tap_buf.len()))
            .saturating_add(driver_staged_len)
    }

    /// True while one or more lane loss boundaries are waiting to be resolved against `pending_inputs`.
    #[inline]
    pub fn has_unresolved_loss(&self) -> bool {
        self.backlog.has_unresolved_loss()
    }

    /// N4 + M2 predicate: reduction may start or continue strictly when driver staging and tap lanes
    /// are both empty, no insertion is in progress, and no unresolved loss boundary remains.
    #[inline]
    pub fn can_reduce_pending(&self, drv: Option<&(dyn ArmDriver + '_)>) -> bool {
        self.is_enabled()
            && !self.backlog.has_pending_insertion()
            && !self.backlog.has_unresolved_loss()
            && self
                .inner
                .as_ref()
                .is_some_and(|i| !i.tap_buf.has_pending_or_dropped())
            && drv.is_none_or(|d| !d.shadow().has_staged_shadow_work())
    }

    /// N2: Complete any paused incremental insertion immediately (zero alloc, zero lock, zero free),
    /// restoring the sorted `pending_inputs` ring and monotonic carried `seq` before any unbounded
    /// flush, startup mount/flush, handback, or `ShadowRuntime::drop`.
    pub fn finish_pending_insertion(&mut self) {
        let Some(ins) = self.backlog.pending_insertion.take() else {
            return;
        };
        if let Some(ref mut inner) = self.inner {
            let cap = inner.pending_inputs.len();
            if cap > 0 && self.pending_len > 0 {
                let new_key = (ins.edge_instant, ins.order_rank, ins.order_seq);
                let mut pos = ins.pos;
                let mut carry_seq = ins.carry_seq;
                if ins.phase == InsertionPhase::Shift && pos > 0 {
                    let prev_idx = (self.pending_head + pos - 1) % cap;
                    let prev = inner.pending_inputs[prev_idx].expect("populated pending slot");
                    let cur_idx = (self.pending_head + pos) % cap;
                    let prev_seq = prev.seq;
                    inner.pending_inputs[cur_idx] = Some(ShadowInput {
                        seq: carry_seq,
                        ..prev
                    });
                    carry_seq = prev_seq;
                    pos -= 1;
                }
                while pos > 0 {
                    let prev_idx = (self.pending_head + pos - 1) % cap;
                    let prev = inner.pending_inputs[prev_idx].expect("populated pending slot");
                    if (prev.edge_instant, prev.order_rank, prev.order_seq) <= new_key {
                        break;
                    }
                    let cur_idx = (self.pending_head + pos) % cap;
                    let prev_seq = prev.seq;
                    inner.pending_inputs[cur_idx] = Some(ShadowInput {
                        seq: carry_seq,
                        ..prev
                    });
                    carry_seq = prev_seq;
                    pos -= 1;
                }
                let ins_idx = (self.pending_head + pos) % cap;
                inner.pending_inputs[ins_idx] = Some(ShadowInput {
                    seq: carry_seq,
                    edge_instant: ins.edge_instant,
                    order_rank: ins.order_rank,
                    order_seq: ins.order_seq,
                    kind: ins.kind,
                    attribution: ins.attribution,
                    captured_release: ins.captured_release,
                });
            }
        }
        self.queue_tap_loss_if_empty();
    }

    #[inline]
    fn queue_tap_loss_if_empty(&mut self) {
        let loss = self
            .inner
            .as_mut()
            .and_then(|inner| inner.tap_buf.take_loss_if_empty());
        if let Some((dropped, prefix_dropped, first_suffix_drop_key)) = loss {
            let max_kept_key = self.backlog.tap_max_kept_key.take();
            let boundary = if prefix_dropped {
                LossBoundary::ConservativeEarliestPending
            } else if let Some(k) = first_suffix_drop_key {
                LossBoundary::AtOrAfterKey(k)
            } else {
                max_kept_key.map_or(
                    LossBoundary::ConservativeEarliestPending,
                    LossBoundary::AfterKey,
                )
            };
            self.backlog.unresolved_losses.push(dropped, boundary);
        } else if self.inner.as_ref().is_some_and(|i| i.tap_buf.is_empty()) {
            self.backlog.tap_max_kept_key = None;
        }
    }

    /// Resolve one unit of the head [`UnresolvedLoss`] against `pending_inputs` (1 slot per unit,
    /// clock-checked by caller before every unit; never scans the whole ring in one unit).
    /// Returns `true` when the head loss entry was resolved and published.
    fn step_unresolved_loss_unit(&mut self) -> bool {
        if !self.is_enabled() {
            self.backlog.unresolved_losses.clear();
            return true;
        }
        let Some(head) = self.backlog.unresolved_losses.front_mut() else {
            return true;
        };
        let dropped = head.dropped;
        let boundary = head.boundary;
        let scan_offset = head.scan_offset;
        let fallback_opt = head.fallback_seq;

        let fallback = match fallback_opt {
            Some(s) => s,
            None => {
                let first_lost = self.alloc_seq();
                self.next_input_seq = self
                    .next_input_seq
                    .saturating_add(dropped.saturating_sub(1));
                self.overflow
                    .last_allocated_seq
                    .fetch_max(self.next_input_seq.saturating_sub(1), Ordering::Release);
                if let Some(h) = self.backlog.unresolved_losses.front_mut() {
                    h.fallback_seq = Some(first_lost);
                }
                first_lost
            }
        };

        let pending_len = self.pending_len;
        if pending_len == 0 {
            self.overflow.record_staging_loss(fallback, dropped);
            let _ = self.backlog.unresolved_losses.pop_front();
            return true;
        }
        match boundary {
            LossBoundary::AtFallbackSeq => {
                self.overflow.record_staging_loss(fallback, dropped);
                let _ = self.backlog.unresolved_losses.pop_front();
                true
            }
            LossBoundary::ConservativeEarliestPending => {
                let cutoff = self
                    .inner
                    .as_ref()
                    .and_then(|i| i.pending_inputs[self.pending_head])
                    .map_or(fallback, |item| item.seq.min(fallback));
                self.overflow.record_staging_loss(cutoff, dropped);
                let _ = self.backlog.unresolved_losses.pop_front();
                true
            }
            LossBoundary::AtOrAfterInstant(_)
            | LossBoundary::AtOrAfterKey(_)
            | LossBoundary::AfterKey(_) => {
                if scan_offset >= pending_len {
                    self.overflow.record_staging_loss(fallback, dropped);
                    let _ = self.backlog.unresolved_losses.pop_front();
                    return true;
                }
                let matched_seq = self.inner.as_ref().and_then(|inner| {
                    let cap = inner.pending_inputs.len();
                    let idx = (self.pending_head + scan_offset) % cap;
                    inner.pending_inputs[idx].and_then(|item| {
                        let hit = match boundary {
                            LossBoundary::AtOrAfterInstant(ts) => item.edge_instant >= ts,
                            LossBoundary::AtOrAfterKey(k) => {
                                (item.edge_instant, item.order_rank, item.order_seq) >= k
                            }
                            LossBoundary::AfterKey(k) => {
                                (item.edge_instant, item.order_rank, item.order_seq) > k
                            }
                            _ => false,
                        };
                        hit.then_some(item.seq.min(fallback))
                    })
                });
                if let Some(cutoff) = matched_seq {
                    self.overflow.record_staging_loss(cutoff, dropped);
                    let _ = self.backlog.unresolved_losses.pop_front();
                    true
                } else {
                    let next_off = scan_offset + 1;
                    if next_off >= pending_len {
                        self.overflow.record_staging_loss(fallback, dropped);
                        let _ = self.backlog.unresolved_losses.pop_front();
                        true
                    } else {
                        if let Some(h) = self.backlog.unresolved_losses.front_mut() {
                            h.scan_offset = next_off;
                        }
                        false
                    }
                }
            }
        }
    }

    /// Resolve all queued [`UnresolvedLoss`] entries synchronously (used by unbounded lifecycle
    /// flushes strictly AFTER `finish_pending_insertion` and `commit_release_tap_buffer`).
    pub(super) fn resolve_all_unresolved_losses(&mut self) {
        if !self.is_enabled() {
            return;
        }
        self.finish_pending_insertion();
        while !self.backlog.unresolved_losses.is_empty() {
            let _ = self.step_unresolved_loss_unit();
        }
    }

    /// Admit one record into `pending_inputs` using 1 budget unit.
    ///
    /// - Ordered append (empty ring or `tail_key <= new_key`): writes in place in O(1) and returns
    ///   `true` (completed in 1 unit).
    /// - Full ring (`pending_len >= cap`): records staging loss and returns `true` (completed).
    /// - Out-of-order (`tail_key > new_key`): persists [`PendingInsertion`] at `InsertionPhase::Shift`
    ///   and returns `false` (caller resumes via [`Self::step_pending_insertion`] or completes via
    ///   [`Self::finish_pending_insertion`]).
    #[inline]
    pub fn admit_ordered_input_incremental(
        &mut self,
        edge_instant: Instant,
        order_rank: u8,
        order_seq: u64,
        kind: ShadowInputKind,
        attribution: DispatchAttribution,
    ) -> bool {
        let cur = self.backlog.current_release_epoch;
        self.admit_ordered_input_incremental_at_release(
            edge_instant,
            order_rank,
            order_seq,
            kind,
            attribution,
            cur,
        )
    }

    #[inline]
    fn admit_ordered_input_incremental_at_release(
        &mut self,
        edge_instant: Instant,
        order_rank: u8,
        order_seq: u64,
        kind: ShadowInputKind,
        attribution: DispatchAttribution,
        captured_release: u64,
    ) -> bool {
        debug_assert!(
            !self.backlog.has_pending_insertion(),
            "caller must finish or step active PendingInsertion before admitting another record"
        );
        self.backlog.unresolved_losses.reset_scan_cursor();
        let seq = self.alloc_seq();
        let Some(ref mut inner) = self.inner else {
            return true;
        };
        let cap = inner.pending_inputs.len();
        if self.pending_len >= cap {
            self.overflow.record_staging_loss(seq, 1);
            return true;
        }
        inner.backlog_ages.pending.push_n(captured_release, 1);
        let new_key = (edge_instant, order_rank, order_seq);
        if self.pending_len == 0 {
            let idx = self.pending_head % cap;
            inner.pending_inputs[idx] = Some(ShadowInput {
                seq,
                edge_instant,
                order_rank,
                order_seq,
                kind,
                attribution,
                captured_release,
            });
            self.pending_len = 1;
            return true;
        }
        let tail_idx = (self.pending_head + self.pending_len - 1) % cap;
        let tail = inner.pending_inputs[tail_idx].expect("populated pending tail");
        if (tail.edge_instant, tail.order_rank, tail.order_seq) <= new_key {
            let idx = (self.pending_head + self.pending_len) % cap;
            inner.pending_inputs[idx] = Some(ShadowInput {
                seq,
                edge_instant,
                order_rank,
                order_seq,
                kind,
                attribution,
                captured_release,
            });
            self.pending_len += 1;
            return true;
        }
        let pos = self.pending_len;
        self.pending_len += 1;
        self.backlog.pending_insertion = Some(PendingInsertion {
            pos,
            carry_seq: seq,
            phase: InsertionPhase::Shift,
            edge_instant,
            order_rank,
            order_seq,
            kind,
            attribution,
            captured_release,
        });
        false
    }

    /// Advance an active [`PendingInsertion`] by exactly 1 unit (one comparison or one displaced slot).
    /// Returns `true` if the insertion completed on this step (or none was active).
    #[inline]
    fn step_pending_insertion(&mut self) -> bool {
        let Some(mut ins) = self.backlog.pending_insertion.take() else {
            return true;
        };
        let Some(ref mut inner) = self.inner else {
            return true;
        };
        let cap = inner.pending_inputs.len();
        match ins.phase {
            InsertionPhase::Shift => {
                debug_assert!(ins.pos > 0, "Shift phase requires pos > 0");
                let prev_idx = (self.pending_head + ins.pos - 1) % cap;
                let prev = inner.pending_inputs[prev_idx].expect("populated pending slot");
                let cur_idx = (self.pending_head + ins.pos) % cap;
                let prev_seq = prev.seq;
                inner.pending_inputs[cur_idx] = Some(ShadowInput {
                    seq: ins.carry_seq,
                    ..prev
                });
                ins.carry_seq = prev_seq;
                ins.pos -= 1;
                ins.phase = InsertionPhase::Compare;
                self.backlog.pending_insertion = Some(ins);
                false
            }
            InsertionPhase::Compare => {
                let new_key = (ins.edge_instant, ins.order_rank, ins.order_seq);
                if ins.pos > 0 {
                    let prev_idx = (self.pending_head + ins.pos - 1) % cap;
                    let prev = inner.pending_inputs[prev_idx].expect("populated pending slot");
                    if (prev.edge_instant, prev.order_rank, prev.order_seq) > new_key {
                        ins.phase = InsertionPhase::Shift;
                        self.backlog.pending_insertion = Some(ins);
                        return false;
                    }
                }
                let ins_idx = (self.pending_head + ins.pos) % cap;
                inner.pending_inputs[ins_idx] = Some(ShadowInput {
                    seq: ins.carry_seq,
                    edge_instant: ins.edge_instant,
                    order_rank: ins.order_rank,
                    order_seq: ins.order_seq,
                    kind: ins.kind,
                    attribution: ins.attribution,
                    captured_release: ins.captured_release,
                });
                self.queue_tap_loss_if_empty();
                true
            }
        }
    }

    /// Synchronous ordered insert into `pending_inputs` preserving unified
    /// `(edge_instant, order_rank, order_seq)` order and strictly monotonic `ShadowInput.seq`.
    #[inline]
    pub(super) fn insert_ordered_input(
        &mut self,
        edge_instant: Instant,
        order_rank: u8,
        order_seq: u64,
        kind: ShadowInputKind,
    ) {
        self.insert_ordered_input_attributed(
            edge_instant,
            order_rank,
            order_seq,
            kind,
            DispatchAttribution::PerAxis,
        );
    }

    #[inline]
    pub(super) fn insert_ordered_input_attributed(
        &mut self,
        edge_instant: Instant,
        order_rank: u8,
        order_seq: u64,
        kind: ShadowInputKind,
        attribution: DispatchAttribution,
    ) {
        if self.backlog.has_pending_insertion() {
            self.finish_pending_insertion();
        }
        if !self.admit_ordered_input_incremental(
            edge_instant,
            order_rank,
            order_seq,
            kind,
            attribution,
        ) {
            self.finish_pending_insertion();
        }
    }

    /// Synchronously drain the tap lane into `pending_inputs` in exact unified
    /// `(timestamp, order_rank, order_seq)` order without any stack staging array, forwarding any
    /// overflow to the existing loss cutoff.
    pub fn commit_release_tap_buffer(&mut self) {
        if !self.is_enabled() {
            return;
        }
        self.finish_pending_insertion();
        let has_any = self
            .inner
            .as_ref()
            .is_some_and(|i| i.tap_buf.has_pending_or_dropped());
        if !has_any {
            return;
        }
        let _probe_tap_t0 = crate::rt_core::probe::phase_start!();
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.sort_in_place();
        }
        let mut _count = 0usize;
        let cur = self.backlog.current_release_epoch;
        while let Some(rec) = self
            .inner
            .as_mut()
            .and_then(|inner| inner.tap_buf.pop_front())
        {
            if let Some(ref mut inner) = self.inner {
                let _ = inner.backlog_ages.tap.pop_oldest(cur);
            }
            let key = (rec.timestamp, rec.order_rank, rec.source_seq);
            self.backlog.tap_max_kept_key = Some(
                self.backlog
                    .tap_max_kept_key
                    .map_or(key, |prev| prev.max(key)),
            );
            self.insert_ordered_input_attributed(
                rec.timestamp,
                rec.order_rank,
                rec.source_seq,
                rec.kind,
                rec.attribution,
            );
            _count += 1;
        }
        self.queue_tap_loss_if_empty();
        self.resolve_all_unresolved_losses();
        crate::rt_core::probe::mark!(tap_commit, _probe_tap_t0, _count);
    }

    /// Copy staged observations out of a driver into `pending_inputs` in arrival order.
    #[inline]
    pub fn drain_driver_staging_into_fifo(
        &mut self,
        drain_fn: impl FnOnce(&mut [Option<ShadowDriverObs>]) -> ShadowStagingDrain,
    ) {
        if !self.is_enabled() {
            return;
        }
        let mut writes = 0usize;
        self.drain_driver_staging_into_fifo_inner(
            drain_fn,
            DispatchAttribution::PerAxis,
            true,
            &mut writes,
        );
    }

    #[inline]
    pub fn drain_from_driver(&mut self, drv: &mut dyn ArmDriver) {
        let _ = self.drain_from_driver_counting_writes(drv);
    }

    #[inline]
    pub(super) fn drain_from_driver_counting_writes(&mut self, drv: &mut dyn ArmDriver) -> usize {
        if !self.is_enabled() {
            return 0;
        }
        let attr = drv.shadow().enable_dispatch_attribution();
        let stages_own = drv.shadow().stages_own_write_results();
        let mut writes = 0usize;
        self.drain_driver_staging_into_fifo_inner(
            |buf| drv.shadow_mut().drain_shadow_observations(buf),
            attr,
            stages_own,
            &mut writes,
        );
        writes
    }

    #[inline]
    pub(super) fn record_external_staging_loss_at(&mut self, dropped: u64, boundary: LossBoundary) {
        if !self.is_enabled() || dropped == 0 {
            return;
        }
        if self.has_pending_insertion() {
            self.finish_pending_insertion();
        }
        let first_lost = self.alloc_seq();
        self.next_input_seq = self
            .next_input_seq
            .saturating_add(dropped.saturating_sub(1));
        self.overflow
            .last_allocated_seq
            .fetch_max(self.next_input_seq.saturating_sub(1), Ordering::Release);
        let cutoff = self.inner.as_ref().map_or(first_lost, |inner| {
            crate::torque::shadow_staging::loss_cutoff_seq(
                &inner.pending_inputs,
                self.pending_head,
                self.pending_len,
                boundary,
                first_lost,
            )
        });
        self.overflow.record_staging_loss(cutoff, dropped);
    }

    #[inline]
    fn drain_driver_staging_into_fifo_inner(
        &mut self,
        drain_fn: impl FnOnce(&mut [Option<ShadowDriverObs>]) -> ShadowStagingDrain,
        write_attr: DispatchAttribution,
        stages_own_writes: bool,
        write_count: &mut usize,
    ) {
        self.finish_pending_insertion();
        let Some(ref mut inner) = self.inner else {
            return;
        };
        let _probe_drain_t0 = crate::rt_core::probe::phase_start!();
        self.overflow.reset_drain_loss_boundary();
        let drain = drain_fn(&mut inner.driver_scratch);
        let count = drain.copied;
        let driver_dropped = drain.dropped;
        let mut max_kept_key: Option<(Instant, u8, u64)> = None;
        for i in 0..count {
            let obs = self
                .inner
                .as_mut()
                .and_then(|inner| inner.driver_scratch[i].take());
            if let Some(obs) = obs {
                debug_assert!(
                    stages_own_writes
                        || !matches!(
                            obs,
                            ShadowDriverObs::WriteResult {
                                kind: WriteKind::Enable,
                                ..
                            }
                        ),
                    "non-staging driver must not stage WriteKind::Enable"
                );
                let is_write = matches!(obs, ShadowDriverObs::WriteResult { .. });
                if is_write {
                    *write_count += 1;
                }
                let edge_ts = driver_obs_edge_instant(&obs);
                let order_seq = self.alloc_order_seq();
                let key = (edge_ts, ORDER_RANK_NORMAL, order_seq);
                max_kept_key = Some(max_kept_key.map_or(key, |prev| prev.max(key)));
                let attr = if is_write {
                    write_attr
                } else {
                    DispatchAttribution::PerAxis
                };
                self.insert_ordered_input_attributed(
                    edge_ts,
                    ORDER_RANK_NORMAL,
                    order_seq,
                    ShadowInputKind::DriverObs(obs),
                    attr,
                );
            }
        }
        let ov_boundary = self.overflow.take_drain_loss_boundary();
        crate::rt_core::probe::mark!(staging_drain, _probe_drain_t0, count);
        if drain.remaining == 0 && driver_dropped > 0 {
            let boundary = ov_boundary.unwrap_or_else(|| {
                max_kept_key.map_or(LossBoundary::AtFallbackSeq, LossBoundary::AfterKey)
            });
            self.record_external_staging_loss_at(driver_dropped, boundary);
        }
    }

    #[inline]
    pub fn pending_len(&self) -> usize {
        self.pending_len + self.inner.as_ref().map_or(0, |i| i.tap_buf.len())
    }

    #[inline]
    pub fn has_pending_steps(&self) -> bool {
        self.is_enabled()
            && (self.pending_len > 0
                || self.has_pending_insertion()
                || self.has_unresolved_loss()
                || self
                    .inner
                    .as_ref()
                    .is_some_and(|i| i.tap_buf.has_pending_or_dropped()))
    }

    pub fn flush_deferred_steps_bounded(
        &mut self,
        max_inputs: usize,
        stop_at: Option<Instant>,
        mut now_fn: impl FnMut() -> Instant,
    ) -> usize {
        if !self.is_enabled()
            || max_inputs == 0
            || self.inner.is_none()
            || self.has_pending_insertion()
        {
            return 0;
        }
        let has_tap = self
            .inner
            .as_ref()
            .is_some_and(|i| i.tap_buf.has_pending_or_dropped());
        if has_tap {
            if stop_at.is_some_and(|dl| now_fn() > dl) {
                return 0;
            }
            self.commit_release_tap_buffer();
        }
        if self.pending_len == 0 || !self.can_reduce_pending(None) {
            return 0;
        }
        let mut processed = 0usize;
        crate::rt_core::probe::mark!(reducer_begin);
        while processed < max_inputs && self.pending_len > 0 {
            if stop_at.is_some_and(|dl| now_fn() > dl) {
                break;
            }
            let cur = self.backlog.current_release_epoch;
            let input = self.inner.as_mut().and_then(|inner| {
                let cap = inner.pending_inputs.len();
                let item = inner.pending_inputs[self.pending_head].take();
                self.pending_head = (self.pending_head + 1) % cap;
                self.pending_len -= 1;
                if let Some(ref it) = item {
                    inner.backlog_ages.pending.remove_at(it.captured_release, cur);
                }
                item
            });
            if let Some(input) = input {
                let _probe_item_t0 = crate::rt_core::probe::phase_start!();
                self.process_one_input(input);
                crate::rt_core::probe::mark!(reducer_item_done, _probe_item_t0);
                processed += 1;
            }
        }
        crate::rt_core::probe::mark!(reducer_end, processed);
        processed
    }

    /// N1: O(1) session cap discard — abandons pending queue, partial insertion, tap lane, and
    /// driver staging as one unverifiable loss interval without walking any slots.
    ///
    /// - Publishes `first_staging_loss_seq` and `interval_unverifiable` (survives driver remount).
    /// - Resets `enable_binding`, `disable_binding`, and `park_binding` to inactive defaults.
    /// - Leaves all four `seen_*_seq` driver history cursors frozen at their current values.
    /// - Disables further shadow capture and reduction for the session until process restart.
    /// - Safe to call on a zero-unit release (strictly O(1), 0 allocs, 0 locks, 0 frees).
    pub fn discard_backlog_cap(&mut self, drv: Option<&mut (dyn ArmDriver + '_)>) -> bool {
        if !self.is_enabled() {
            return false;
        }
        let earliest_pending_seq = if self.pending_len > 0 {
            if let Some(ins) = self.backlog.pending_insertion {
                if ins.pos == 0 {
                    Some(ins.carry_seq)
                } else {
                    self.inner
                        .as_ref()
                        .and_then(|i| i.pending_inputs[self.pending_head].map(|x| x.seq))
                }
            } else {
                self.inner
                    .as_ref()
                    .and_then(|i| i.pending_inputs[self.pending_head].map(|x| x.seq))
            }
        } else {
            None
        };
        let earliest_unresolved_seq = self.backlog.unresolved_losses.earliest_fallback_seq();
        let unresolved_dropped = self.backlog.unresolved_losses.total_dropped();
        let cutoff_seq = match (earliest_pending_seq, earliest_unresolved_seq) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => self.alloc_seq(),
        };

        let pending_discarded = self.pending_len as u64;
        self.pending_head = 0;
        self.pending_len = 0;
        self.backlog.clear_active_metadata();

        let (tap_discarded, tap_already_dropped) = self.inner.as_mut().map_or((0, 0), |i| {
            i.backlog_ages.clear();
            i.tap_buf.discard_pending_keep_cursors()
        });

        let (drv_discarded, drv_already_dropped) = if let Some(d) = drv {
            let counts = d.shadow_mut().discard_shadow_observations();
            d.shadow_mut().set_shadow_enabled(false);
            counts
        } else {
            (0, 0)
        };

        self.enable_binding = EnableBinding::default();
        self.disable_binding = DisableBinding::default();
        self.park_binding = ParkBinding::default();

        let total_dropped = pending_discarded
            .saturating_add(tap_discarded)
            .saturating_add(tap_already_dropped)
            .saturating_add(drv_discarded)
            .saturating_add(drv_already_dropped)
            .saturating_add(unresolved_dropped)
            .max(1);
        self.overflow.record_staging_loss(cutoff_seq, total_dropped);
        self.backlog.session_discarded = true;
        true
    }

    /// Check the N1 backlog cap (`age >= 128 releases` or `outstanding >= 1,024 records`) and run
    /// [`Self::discard_backlog_cap`] in O(1) if exceeded. Safe on zero-unit releases.
    pub fn check_and_discard_backlog_cap(&mut self, drv: Option<&mut (dyn ArmDriver + '_)>) -> bool {
        if !self.is_enabled() {
            return false;
        }
        let driver_staged = drv
            .as_deref()
            .map_or(0, |d| d.shadow().staged_shadow_len());
        let cur = self.backlog.current_release_epoch;
        if let Some(ref mut inner) = self.inner {
            let tap_len = inner.tap_buf.len();
            inner.backlog_ages.tap.sync_fifo_len(tap_len, cur);
            inner.backlog_ages.driver.sync_fifo_len(driver_staged, cur);
        }
        let outstanding = self.outstanding_backlog_len(driver_staged);
        if outstanding == 0 && !self.backlog.has_pending_insertion() {
            return false;
        }
        let age = self.backlog_age_releases();
        if outstanding >= SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS
            || age >= SHADOW_BACKLOG_MAX_AGE_RELEASES
        {
            return self.discard_backlog_cap(drv);
        }
        false
    }

    /// Execute one budgeted, clock-gated, resumable backlog slot across all three lanes:
    /// 1. Check N1 cap (even when `max_units == 0`).
    /// 2. Resume any paused `PendingInsertion` (1 unit per comparison or displaced slot).
    /// 3. Admit 1 record at a time from driver staging (`drain_shadow_observations(&mut [None; 1])`)
    ///    and incrementally insert it into `pending_inputs` (tail fast path = 1 unit).
    /// 4. Admit 1 record at a time from `tap_buf` and incrementally insert it into `pending_inputs`.
    /// 5. Reduce `pending_inputs` strictly once both lanes are empty and no insertion is active (N4).
    ///
    /// Performs zero heap allocations, locks, or frees.
    pub fn service_backlog_slot(
        &mut self,
        mut drv: Option<&mut (dyn ArmDriver + '_)>,
        max_units: usize,
        stop_at: Option<Instant>,
        mut now_fn: impl FnMut() -> Instant,
    ) -> BacklogSlotProgress {
        let mut progress = BacklogSlotProgress::default();
        if !self.is_enabled() || self.inner.is_none() {
            return progress;
        }
        if self.check_and_discard_backlog_cap(drv.as_deref_mut()) {
            progress.cap_discarded = true;
            return progress;
        }
        if max_units == 0 {
            return progress;
        }

        while progress.units_used < max_units {
            if stop_at.is_some_and(|dl| now_fn() > dl) {
                progress.stopped_by_deadline = true;
                break;
            }

            // Priority 1: Resume paused incremental insertion before admitting or reducing anything.
            if self.backlog.has_pending_insertion() {
                let done = self.step_pending_insertion();
                progress.units_used += 1;
                if done {
                    progress.insertions_completed += 1;
                }
                continue;
            }

            // Priority 2: One-record admission from driver staging lane.
            let drv_has_work = drv
                .as_deref()
                .is_some_and(|d| d.shadow().has_staged_shadow_work());
            if drv_has_work {
                let d = drv.as_deref_mut().expect("checked Some");
                let write_attr = d.shadow().enable_dispatch_attribution();
                let stages_own = d.shadow().stages_own_write_results();
                self.overflow.reset_drain_loss_boundary();
                let mut one = [None; 1];
                let drain = d.shadow_mut().drain_shadow_observations(&mut one);
                if drain.copied == 1 {
                    if let Some(obs) = one[0].take() {
                        debug_assert!(
                            stages_own
                                || !matches!(
                                    obs,
                                    ShadowDriverObs::WriteResult {
                                        kind: WriteKind::Enable,
                                        ..
                                    }
                                ),
                            "non-staging driver must not stage WriteKind::Enable"
                        );
                        let is_write = matches!(obs, ShadowDriverObs::WriteResult { .. });
                        let edge_ts = driver_obs_edge_instant(&obs);
                        let order_seq = self.alloc_order_seq();
                        let key = (edge_ts, ORDER_RANK_NORMAL, order_seq);
                        self.backlog.staging_max_kept_key = Some(
                            self.backlog
                                .staging_max_kept_key
                                .map_or(key, |prev| prev.max(key)),
                        );
                        let attr = if is_write {
                            write_attr
                        } else {
                            DispatchAttribution::PerAxis
                        };
                        let cur = self.backlog.current_release_epoch;
                        let cap_rel = self
                            .inner
                            .as_mut()
                            .and_then(|i| i.backlog_ages.driver.pop_oldest(cur))
                            .unwrap_or(cur);
                        let completed = self.admit_ordered_input_incremental_at_release(
                            edge_ts,
                            ORDER_RANK_NORMAL,
                            order_seq,
                            ShadowInputKind::DriverObs(obs),
                            attr,
                            cap_rel,
                        );
                        progress.driver_records_admitted += 1;
                        if completed {
                            progress.insertions_completed += 1;
                        }
                    }
                }
                if drain.remaining == 0 {
                    let ov_boundary = self.overflow.take_drain_loss_boundary();
                    let max_kept_key = self.backlog.staging_max_kept_key.take();
                    if drain.dropped > 0 {
                        let boundary = ov_boundary.unwrap_or_else(|| {
                            max_kept_key.map_or(LossBoundary::AtFallbackSeq, LossBoundary::AfterKey)
                        });
                        // M2: keep loss unresolved until both driver staging and tap lanes merge.
                        self.backlog.unresolved_losses.push(drain.dropped, boundary);
                    }
                }
                progress.units_used += 1;
                continue;
            }

            // Priority 3: One-record admission from tap lane.
            let tap_has_work = self
                .inner
                .as_ref()
                .is_some_and(|i| i.tap_buf.has_pending_or_dropped());
            if tap_has_work {
                let popped = self
                    .inner
                    .as_mut()
                    .and_then(|inner| inner.tap_buf.pop_front());
                if let Some(rec) = popped {
                    let cur = self.backlog.current_release_epoch;
                    let cap_rel = self
                        .inner
                        .as_mut()
                        .and_then(|i| i.backlog_ages.tap.pop_oldest(cur))
                        .unwrap_or(cur);
                    let key = (rec.timestamp, rec.order_rank, rec.source_seq);
                    self.backlog.tap_max_kept_key = Some(
                        self.backlog
                            .tap_max_kept_key
                            .map_or(key, |prev| prev.max(key)),
                    );
                    let completed = self.admit_ordered_input_incremental_at_release(
                        rec.timestamp,
                        rec.order_rank,
                        rec.source_seq,
                        rec.kind,
                        rec.attribution,
                        cap_rel,
                    );
                    progress.tap_records_admitted += 1;
                    if completed {
                        progress.insertions_completed += 1;
                        self.queue_tap_loss_if_empty();
                    }
                } else {
                    self.queue_tap_loss_if_empty();
                }
                progress.units_used += 1;
                continue;
            }

            // Priority 4 (M2): Both lanes are empty and no insertion is active — resolve queued
            // loss boundaries 1 pending slot per unit (clock-checked before every unit).
            if self.backlog.has_unresolved_loss() {
                let _ = self.step_unresolved_loss_unit();
                progress.units_used += 1;
                continue;
            }

            // Priority 5: Reduce strictly once both lanes are empty, no insertion is active, and
            // all queued loss boundaries have been resolved (N4 + M2).
            if !self.can_reduce_pending(drv.as_deref()) || self.pending_len == 0 {
                break;
            }
            let cur = self.backlog.current_release_epoch;
            let input = self.inner.as_mut().and_then(|inner| {
                let cap = inner.pending_inputs.len();
                let item = inner.pending_inputs[self.pending_head].take();
                self.pending_head = (self.pending_head + 1) % cap;
                self.pending_len -= 1;
                if let Some(ref it) = item {
                    inner.backlog_ages.pending.remove_at(it.captured_release, cur);
                }
                item
            });
            if let Some(input) = input {
                self.process_one_input(input);
                progress.records_reduced += 1;
            }
            progress.units_used += 1;
        }

        if progress.units_used >= max_units && !progress.stopped_by_deadline {
            let still_has_work = self.pending_len > 0
                || self.backlog.has_pending_insertion()
                || self.backlog.has_unresolved_loss()
                || self
                    .inner
                    .as_ref()
                    .is_some_and(|i| i.tap_buf.has_pending_or_dropped())
                || drv
                    .as_deref()
                    .is_some_and(|d| d.shadow().has_staged_shadow_work());
            progress.stopped_by_budget = still_has_work;
        }

        progress
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_seen_history_seqs(&self) -> (u64, u64, u64, u64) {
        self.inner
            .as_ref()
            .map_or((0, 0, 0, 0), |i| i.tap_buf.seen_history_seqs())
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_set_seen_history_seqs(&mut self, q: u64, m: u64, d: u64, r: u64) {
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.set_seen_history_seqs(q, m, d, r);
        }
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_has_active_bindings(&self) -> (bool, bool, bool) {
        (
            self.enable_binding.active,
            self.disable_binding.active,
            self.park_binding.active,
        )
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_seed_active_bindings(&mut self) {
        self.enable_binding.active = true;
        self.enable_binding.live_op_id = 11;
        self.disable_binding.active = true;
        self.disable_binding.live_op_id = 22;
        self.park_binding.active = true;
        self.park_binding.park_id = Some(33);
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_tap_allocated_capacity(&self) -> usize {
        self.inner
            .as_ref()
            .map_or(0, |i| i.tap_buf.allocated_capacity())
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_push_tap_record(
        &mut self,
        ts: Instant,
        rank: u8,
        seq: u64,
        kind: ShadowInputKind,
        attribution: DispatchAttribution,
    ) {
        if !self.is_enabled() {
            return;
        }
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.push_attributed(ts, rank, seq, kind, attribution);
        }
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_peek_pending_with_attribution(
        &mut self,
    ) -> Vec<(u64, Instant, u8, u64, ShadowInputKind, DispatchAttribution)> {
        self.finish_pending_insertion();
        let Some(ref inner) = self.inner else {
            return Vec::new();
        };
        let cap = inner.pending_inputs.len();
        let mut out = Vec::with_capacity(self.pending_len);
        for i in 0..self.pending_len {
            let idx = (self.pending_head + i) % cap;
            if let Some(item) = inner.pending_inputs[idx] {
                out.push((
                    item.seq,
                    item.edge_instant,
                    item.order_rank,
                    item.order_seq,
                    item.kind,
                    item.attribution,
                ));
            }
        }
        out
    }
}
