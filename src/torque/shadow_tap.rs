//! Post-call executor shadow tap and fixed-size per-release ordered record buffer.
//!
//! Rules (TQ-PR2 redesign):
//! 1. Non-Damiao drivers (Feetech / FashionStar / RobStride) do NOT stage shadow data inside
//!    their I/O or live decision paths. The executor records each driver's already-returned live
//!    result and pure getters AFTER the call returns into a fixed-size per-release buffer.
//! 2. Every record carries `(timestamp, order_rank, source_seq)`; the buffer sorts by
//!    `(timestamp, order_rank, source_seq)` before feeding the reducer so a quarantine/timeout at
//!    the same timestamp as a reply always sorts AFTER the reply.

use std::time::Instant;

#[cfg(all(not(target_arch = "wasm32"), any(test, feature = "testing")))]
pub mod shadow_work_counters {
    use std::cell::Cell;

    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub struct ShadowWorkCounts {
        pub evidence_checks: u64,
        pub history_writes: u64,
        pub tap_copies: u64,
        pub lock_attempts: u64,
        pub release_end_atomic_loads: u64,
        pub direct_now_reads: u64,
    }

    thread_local! {
        static COUNTS: Cell<ShadowWorkCounts> = const { Cell::new(ShadowWorkCounts {
            evidence_checks: 0,
            history_writes: 0,
            tap_copies: 0,
            lock_attempts: 0,
            release_end_atomic_loads: 0,
            direct_now_reads: 0,
        }) };
    }

    #[inline]
    pub fn inc_evidence_check() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.evidence_checks += 1;
            c.set(v);
        });
    }
    #[inline]
    pub fn inc_history_write() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.history_writes += 1;
            c.set(v);
        });
    }
    #[inline]
    pub fn inc_tap_copy() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.tap_copies += 1;
            c.set(v);
        });
    }
    #[inline]
    pub fn inc_lock_attempt() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.lock_attempts += 1;
            c.set(v);
        });
    }
    #[inline]
    pub fn inc_release_end_atomic_load() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.release_end_atomic_loads += 1;
            c.set(v);
        });
    }
    #[inline]
    pub fn inc_direct_now_read() {
        COUNTS.with(|c| {
            let mut v = c.get();
            v.direct_now_reads += 1;
            c.set(v);
        });
    }
    pub fn snapshot() -> ShadowWorkCounts {
        COUNTS.with(Cell::get)
    }
    pub fn diff(before: ShadowWorkCounts, after: ShadowWorkCounts) -> ShadowWorkCounts {
        ShadowWorkCounts {
            evidence_checks: after.evidence_checks.saturating_sub(before.evidence_checks),
            history_writes: after.history_writes.saturating_sub(before.history_writes),
            tap_copies: after.tap_copies.saturating_sub(before.tap_copies),
            lock_attempts: after.lock_attempts.saturating_sub(before.lock_attempts),
            release_end_atomic_loads: after
                .release_end_atomic_loads
                .saturating_sub(before.release_end_atomic_loads),
            direct_now_reads: after.direct_now_reads.saturating_sub(before.direct_now_reads),
        }
    }
}

use crate::driver::{ArmDriver, ArmDriverError, TorqueProgress};
use crate::model::JointState;
use crate::torque::shadow::{
    EvidenceProvenance, RxStampKind, ShadowDriverObs, ShadowInputKind,
};
use crate::torque::shadow_dispatch::{
    plan_enable_progress_tap, plan_staged_driver_early_error, DispatchAttribution, ProgressTapPhase,
};
use crate::torque::{ChannelMask, MotorWriteOutcome, WriteKind, MAX_CHANNELS};
use crate::transport::TransportError;

#[inline]
fn bump_order_seq(counter: &mut u64) -> u64 {
    let s = *counter;
    *counter = s.wrapping_add(1).max(1);
    s
}

/// Fixed-size preallocated tap lane capacity (zero RT heap allocation; 1,024 slots <= 192 KiB).
pub const RELEASE_TAP_BUF_CAP: usize = 1024;

/// Ordering tie-break rank at equal timestamps: replies / writes / normal events sort first.
pub const ORDER_RANK_NORMAL: u8 = 0;

/// Ordering tie-break rank at equal timestamps: quarantines / serial timeouts sort AFTER replies.
pub const ORDER_RANK_TIMEOUT_OR_QUARANTINE: u8 = 1;

/// One timestamped, sequence-ordered record staged AFTER a driver call returns.
#[derive(Debug, Clone, Copy)]
pub struct OrderedTapRecord {
    pub timestamp: Instant,
    pub order_rank: u8,
    pub source_seq: u64,
    pub kind: ShadowInputKind,
    pub attribution: DispatchAttribution,
}

/// Preallocated 1,024-slot tap ring owned by `ShadowRuntimeInner` (allocated once at shadow
/// enable; zero RT heap allocations, locks, or frees).
pub struct ReleaseTapBuffer {
    buf: Box<[Option<OrderedTapRecord>]>,
    head: usize,
    len: usize,
    dropped: u64,
    /// True when any circular driver-history getter (`quarantines`, `missing_rx`, `rx_rejects`,
    /// `disable_dispatches`) dropped a lost prefix of older entries before `seen_seq`.
    prefix_dropped: bool,
    /// Earliest `(timestamp, order_rank, source_seq)` key dropped on `ReleaseTapBuffer` overflow.
    first_suffix_drop_key: Option<(Instant, u8, u64)>,
    next_source_seq: u64,
    last_axis_feedback_at: [Option<Instant>; MAX_CHANNELS],
    feedback_scratch: Vec<Option<Instant>>,
    seen_quarantine_seq: u64,
    seen_missing_rx_seq: u64,
    seen_disable_dispatch_seq: u64,
    seen_rx_reject_seq: u64,
    enable_tap_state: super::shadow_dispatch::EnableTapState,
    last_inhibit_mask: u64,
    last_isolated_mask: u64,
}

impl ReleaseTapBuffer {
    pub fn new() -> Self {
        Self {
            buf: vec![None; RELEASE_TAP_BUF_CAP].into_boxed_slice(),
            head: 0,
            len: 0,
            dropped: 0,
            prefix_dropped: false,
            first_suffix_drop_key: None,
            next_source_seq: 1,
            last_axis_feedback_at: [None; MAX_CHANNELS],
            feedback_scratch: Vec::with_capacity(MAX_CHANNELS),
            seen_quarantine_seq: 0,
            seen_missing_rx_seq: 0,
            seen_disable_dispatch_seq: 0,
            seen_rx_reject_seq: 0,
            enable_tap_state: super::shadow_dispatch::EnableTapState::default(),
            last_inhibit_mask: 0,
            last_isolated_mask: 0,
        }
    }

    #[inline]
    pub fn allocated_capacity(&self) -> usize {
        self.buf.len()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn has_pending_or_dropped(&self) -> bool {
        self.len > 0 || self.dropped > 0
    }

    /// Pop one staged tap record from the ring head in FIFO arrival order (O(1), zero alloc).
    #[inline]
    pub(super) fn pop_front(&mut self) -> Option<OrderedTapRecord> {
        if self.len == 0 {
            return None;
        }
        let cap = self.buf.len();
        let rec = self.buf[self.head].take();
        self.len -= 1;
        self.head = if self.len == 0 {
            0
        } else {
            (self.head + 1) % cap
        };
        rec
    }

    /// Consume accumulated tap overflow/prefix loss metadata strictly when no records remain.
    #[inline]
    pub(super) fn take_loss_if_empty(&mut self) -> Option<(u64, bool, Option<(Instant, u8, u64)>)> {
        if self.len > 0 || self.dropped == 0 {
            return None;
        }
        let dropped = std::mem::replace(&mut self.dropped, 0);
        let prefix_dropped = std::mem::replace(&mut self.prefix_dropped, false);
        let first_suffix_drop_key = self.first_suffix_drop_key.take();
        Some((dropped, prefix_dropped, first_suffix_drop_key))
    }

    /// N1 O(1) cap discard: reset ring cursors and drop counters without walking slots, while
    /// leaving all four `seen_*_seq` history cursors frozen at their current values.
    #[inline]
    pub(super) fn discard_pending_keep_cursors(&mut self) -> (u64, u64) {
        let pending = self.len as u64;
        let dropped = self.dropped;
        self.head = 0;
        self.len = 0;
        self.dropped = 0;
        self.prefix_dropped = false;
        self.first_suffix_drop_key = None;
        (pending, dropped)
    }

    #[cfg(any(test, feature = "testing"))]
    #[inline]
    pub(super) fn seen_history_seqs(&self) -> (u64, u64, u64, u64) {
        (
            self.seen_quarantine_seq,
            self.seen_missing_rx_seq,
            self.seen_disable_dispatch_seq,
            self.seen_rx_reject_seq,
        )
    }

    #[cfg(any(test, feature = "testing"))]
    #[inline]
    pub(super) fn set_seen_history_seqs(&mut self, q: u64, m: u64, d: u64, r: u64) {
        self.seen_quarantine_seq = q;
        self.seen_missing_rx_seq = m;
        self.seen_disable_dispatch_seq = d;
        self.seen_rx_reject_seq = r;
    }

    #[inline]
    pub fn reset_driver_cursors(&mut self) {
        self.last_axis_feedback_at = [None; MAX_CHANNELS];
        self.seen_quarantine_seq = 0;
        self.seen_missing_rx_seq = 0;
        self.seen_disable_dispatch_seq = 0;
        self.seen_rx_reject_seq = 0;
        self.enable_tap_state = super::shadow_dispatch::EnableTapState::default();
        self.last_inhibit_mask = 0;
        self.last_isolated_mask = 0;
        self.head = 0;
        self.len = 0;
        self.dropped = 0;
        self.prefix_dropped = false;
        self.first_suffix_drop_key = None;
        self.buf.fill(None);
    }

    #[inline]
    pub fn next_seq(&mut self) -> u64 {
        let s = self.next_source_seq;
        self.next_source_seq = s.wrapping_add(1).max(1);
        s
    }

    #[inline]
    pub fn reset_enable_dispatch_tracking(&mut self) {
        self.enable_tap_state.seen_mask = 0;
        self.enable_tap_state.active_attempt_id = 0;
    }

    #[inline]
    pub fn seen_enable_dispatched_mask(&self) -> u64 {
        self.enable_tap_state.seen_mask
    }

    #[inline]
    pub fn has_active_enable_attempt(&self) -> bool {
        self.enable_tap_state.active_attempt_id != 0 || self.enable_tap_state.seen_mask != 0
    }

    #[inline]
    pub fn note_enable_dispatched(&mut self, mask: u64) {
        self.enable_tap_state.seen_mask |= mask;
    }

    #[inline]
    pub fn push(
        &mut self,
        timestamp: Instant,
        order_rank: u8,
        source_seq: u64,
        kind: ShadowInputKind,
    ) {
        self.push_attributed(timestamp, order_rank, source_seq, kind, DispatchAttribution::PerAxis);
    }

    #[inline]
    pub fn push_attributed(
        &mut self,
        timestamp: Instant,
        order_rank: u8,
        source_seq: u64,
        kind: ShadowInputKind,
        attribution: DispatchAttribution,
    ) {
        let cap = self.buf.len();
        if self.len < cap {
            let idx = (self.head + self.len) % cap;
            self.buf[idx] = Some(OrderedTapRecord {
                timestamp,
                order_rank,
                source_seq,
                kind,
                attribution,
            });
            self.len += 1;
        } else {
            let key = (timestamp, order_rank, source_seq);
            self.first_suffix_drop_key =
                Some(self.first_suffix_drop_key.map_or(key, |prev| prev.min(key)));
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    #[inline]
    pub fn record_dropped(&mut self, count: u64) {
        self.dropped = self.dropped.saturating_add(count);
    }

    /// Record a lost prefix from a circular driver history ring whose oldest entries were
    /// overwritten before being observed.
    #[inline]
    pub fn record_prefix_dropped(&mut self, count: u64) {
        if count > 0 {
            self.prefix_dropped = true;
            self.dropped = self.dropped.saturating_add(count);
        }
    }

    /// Sort staged records in-place by `(timestamp, order_rank, source_seq)` (zero alloc) and
    /// drain them in order. Returns any overflow drop count to feed the existing loss cutoff.
    pub fn sort_and_drain(
        &mut self,
        mut emit: impl FnMut(Instant, ShadowInputKind),
    ) -> u64 {
        self.sort_and_drain_records(|rec| emit(rec.timestamp, rec.kind))
    }

    /// Sort staged records in-place by `(timestamp, order_rank, source_seq)` (zero alloc) and
    /// drain complete `OrderedTapRecord` entries in order.
    pub fn sort_and_drain_records(
        &mut self,
        emit: impl FnMut(OrderedTapRecord),
    ) -> u64 {
        self.sort_and_drain_records_with_loss(emit).0
    }

    /// Sort staged records in-place over ring offsets by `(timestamp, order_rank, source_seq)`
    /// (O(n) when already ordered, zero heap allocation, zero stack staging buffer, stable).
    pub(super) fn sort_in_place(&mut self) {
        let n = self.len;
        let cap = self.buf.len();
        let head = self.head;
        for i in 1..n {
            let key = self.buf[(head + i) % cap].expect("populated tap slot");
            let key_ord = (key.timestamp, key.order_rank, key.source_seq);
            let mut j = i;
            while j > 0 {
                let prev = self.buf[(head + j - 1) % cap].expect("populated tap slot");
                if (prev.timestamp, prev.order_rank, prev.source_seq) <= key_ord {
                    break;
                }
                self.buf[(head + j) % cap] = Some(prev);
                j -= 1;
            }
            self.buf[(head + j) % cap] = Some(key);
        }
    }

    /// Sort staged records in-place and drain them, returning
    /// `(dropped_count, prefix_dropped, first_suffix_drop_key)`.
    pub(super) fn sort_and_drain_records_with_loss(
        &mut self,
        mut emit: impl FnMut(OrderedTapRecord),
    ) -> (u64, bool, Option<(Instant, u8, u64)>) {
        self.sort_in_place();
        let n = self.len;
        let cap = self.buf.len();
        let head = self.head;
        for i in 0..n {
            if let Some(rec) = self.buf[(head + i) % cap].take() {
                emit(rec);
            }
        }
        self.head = 0;
        self.len = 0;
        let dropped = std::mem::replace(&mut self.dropped, 0);
        let prefix_dropped = std::mem::replace(&mut self.prefix_dropped, false);
        let first_suffix_drop_key = self.first_suffix_drop_key.take();
        (dropped, prefix_dropped, first_suffix_drop_key)
    }

    /// Pull any newly recorded serial line quarantines from pure read-only driver getter.
    pub fn pull_driver_quarantines(&mut self, drv: &dyn ArmDriver) {
        let mut local_seq = self.next_source_seq;
        self.pull_driver_quarantines_with_seq(drv, &mut local_seq);
        self.next_source_seq = local_seq;
    }

    fn pull_driver_quarantines_with_seq(&mut self, drv: &dyn ArmDriver, order_seq: &mut u64) {
        let mut q_buf = [(None, 0u64); 32];
        let (copied, new_seen, dropped) = drv
            .shadow()
            .copy_line_quarantines_since(self.seen_quarantine_seq, &mut q_buf);
        self.seen_quarantine_seq = new_seen;
        if dropped > 0 {
            self.record_prefix_dropped(dropped);
        }
        for &(at_opt, _q_seq) in q_buf.iter().take(copied) {
            if let Some(at) = at_opt {
                let seq = bump_order_seq(order_seq);
                self.push(
                    at,
                    ORDER_RANK_TIMEOUT_OR_QUARANTINE,
                    seq,
                    ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                        device: 0,
                        now: at,
                    }),
                );
            }
        }
    }

    /// Pull any newly recorded missing-timestamp feedback rejections from pure read-only driver
    /// getter (e.g. RobStride CAN feedback with `rx_time == None`), emitting stillness-reset events.
    fn pull_driver_missing_rx_stamps_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        states: &[JointState],
        order_seq: &mut u64,
    ) {
        let mut m_buf = [(0u8, None, 0u64); 32];
        let (copied, new_seen, dropped) = drv
            .shadow()
            .copy_missing_rx_stamps_since(self.seen_missing_rx_seq, &mut m_buf);
        self.seen_missing_rx_seq = new_seen;
        if dropped > 0 {
            self.record_prefix_dropped(dropped);
        }
        for &(axis, at_opt, _m_seq) in m_buf.iter().take(copied) {
            if let Some(decode_now) = at_opt {
                let axis_idx = usize::from(axis);
                if axis_idx >= MAX_CHANNELS {
                    continue;
                }
                self.last_axis_feedback_at[axis_idx] = None;
                let pos = states
                    .get(axis_idx)
                    .map(|s| s.position)
                    .filter(|p| p.is_finite())
                    .unwrap_or(0.0);
                let seq = bump_order_seq(order_seq);
                self.push(
                    decode_now,
                    ORDER_RANK_NORMAL,
                    seq,
                    ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                        channel: axis,
                        sample_id: seq,
                        stamp: RxStampKind::Missing { reset_window: true },
                        decode_now,
                        position_rad: pos,
                        velocity_rad_s: None,
                        temperature_c: None,
                        reported_enabled: None,
                        correlated_after_write_done: None,
                        poll_issued: None,
                        provenance: EvidenceProvenance::HardwareCausal,
                    }),
                );
            }
        }
    }

    /// Post-call tap for driver feedback reads: inspects already-returned `states` + pure
    /// `feedback_instants_into`, `copy_missing_rx_stamps_since`, and `copy_line_quarantines_since`.
    pub fn tap_read_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        states: &[JointState],
        dof: usize,
    ) {
        let mut local_seq = self.next_source_seq;
        self.tap_read_post_call_with_seq(drv, states, dof, &mut local_seq);
        self.next_source_seq = local_seq;
    }

    fn pull_driver_rx_rejects_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        states: &[JointState],
        order_seq: &mut u64,
    ) {
        let mut r_buf = [None; 32];
        let (copied, new_seen, dropped) = drv
            .shadow()
            .copy_rx_rejects_since(self.seen_rx_reject_seq, &mut r_buf);
        self.seen_rx_reject_seq = new_seen;
        if dropped > 0 {
            self.record_prefix_dropped(dropped);
        }
        for item in r_buf.iter().take(copied).flatten() {
            let axis_idx = usize::from(item.axis);
            if axis_idx >= MAX_CHANNELS {
                continue;
            }
            self.last_axis_feedback_at[axis_idx] = None;
            let pos = states
                .get(axis_idx)
                .map(|s| s.position)
                .filter(|p| p.is_finite())
                .unwrap_or(0.0);
            let stamp = match item.kind {
                crate::driver::ShadowRxRejectKind::Missing => {
                    RxStampKind::Missing { reset_window: true }
                }
                crate::driver::ShadowRxRejectKind::Future => RxStampKind::Future,
                crate::driver::ShadowRxRejectKind::Unmappable => RxStampKind::Unmappable,
                crate::driver::ShadowRxRejectKind::OffsetDrifted => {
                    RxStampKind::OffsetDrifted { rebased_settle: true }
                }
            };
            let seq = bump_order_seq(order_seq);
            self.push(
                item.at,
                ORDER_RANK_NORMAL,
                seq,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: item.axis,
                    sample_id: seq,
                    stamp,
                    decode_now: item.at,
                    position_rad: pos,
                    velocity_rad_s: None,
                    temperature_c: None,
                    reported_enabled: None,
                    correlated_after_write_done: None,
                    poll_issued: None,
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
    }

    fn pull_driver_axis_fences_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        at: Instant,
        order_seq: &mut u64,
    ) {
        let Some(rt) = drv.rt_ext() else {
            return;
        };
        let inhibit = rt.position_inhibit_mask();
        let isolated = rt.isolated_axis_mask();
        if inhibit == self.last_inhibit_mask && isolated == self.last_isolated_mask {
            return;
        }
        self.last_inhibit_mask = inhibit;
        self.last_isolated_mask = isolated;
        let seq = bump_order_seq(order_seq);
        self.push(
            at,
            ORDER_RANK_NORMAL,
            seq,
            ShadowInputKind::AxisFenceUpdate {
                device: 0,
                inhibit_mask: ChannelMask::from_raw(inhibit as u32),
                isolated_mask: ChannelMask::from_raw(isolated as u32),
            },
        );
    }

    /// Pull any newly recorded wire disable dispatches from pure read-only driver getter
    /// (captures Feetech post-output and scheduled-shutdown torque-off writes).
    /// Returns the bitmask of newly dispatched axes emitted.
    #[allow(clippy::too_many_arguments)]
    fn pull_driver_disable_dispatches_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        dof: usize,
        order_seq: &mut u64,
        emit_pre_wake: bool,
        live_intent: crate::torque::TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    ) -> u64 {
        let mut d_buf = [None; 8];
        #[cfg(any(test, feature = "testing"))]
        shadow_work_counters::inc_tap_copy();
        let (copied, new_seen, dropped) = drv
            .shadow()
            .copy_disable_dispatches_since(self.seen_disable_dispatch_seq, &mut d_buf);
        self.seen_disable_dispatch_seq = new_seen;
        if dropped > 0 {
            self.record_prefix_dropped(dropped);
        }
        let count = dof.min(MAX_CHANNELS);
        #[cfg(any(test, feature = "testing"))]
        shadow_work_counters::inc_tap_copy();
        let full_mask = if count >= 64 { u64::MAX } else { (1u64 << count) - 1 };
        let mut emitted = 0u64;
        for item in d_buf.iter().take(copied).flatten() {
            let mask = item.mask & full_mask;
            if mask == 0 {
                continue;
            }
            if emit_pre_wake && item.kind == WriteKind::DisableRequested {
                let wake_seq = bump_order_seq(order_seq);
                self.push(
                    item.at,
                    ORDER_RANK_NORMAL,
                    wake_seq,
                    ShadowInputKind::TransitionWake {
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                    },
                );
            }
            let (sent_mask, unsent_outcome) = if item.proven {
                (mask, MotorWriteOutcome::NotTargeted)
            } else {
                // `Tx::Unproven` (partial transfer or closed-line write): never report as `Sent`;
                // map to `MotorWriteOutcome::Ambiguous` so reducer tracks `ambiguous_mask` rather
                // than `physically_sent_off_mask`.
                (0, MotorWriteOutcome::Ambiguous)
            };
            self.tap_write_post_call_with_seq(
                drv,
                item.kind,
                mask,
                sent_mask,
                unsent_outcome,
                item.at,
                order_seq,
            );
            emitted |= mask;
        }
        emitted
    }

    fn tap_read_post_call_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        states: &[JointState],
        dof: usize,
        order_seq: &mut u64,
    ) {
        drv.feedback_instants_into(&mut self.feedback_scratch);
        #[cfg(any(test, feature = "testing"))]
        shadow_work_counters::inc_tap_copy();
        let mut meta_buf = [crate::driver::ShadowAxisRxMeta::default(); MAX_CHANNELS];
        let meta_count = drv.shadow().copy_axis_rx_meta(&mut meta_buf);
        let vendor = drv.shadow().shadow_vendor_kind();
        let count = dof
            .min(MAX_CHANNELS)
            .min(states.len())
            .min(self.feedback_scratch.len());
        let mut latest_at: Option<Instant> = None;
        for axis in 0..count {
            let Some(rx_at) = self.feedback_scratch[axis] else {
                self.last_axis_feedback_at[axis] = None;
                continue;
            };
            latest_at = Some(latest_at.map_or(rx_at, |p| p.max(rx_at)));
            if self.last_axis_feedback_at[axis] == Some(rx_at) {
                continue;
            }
            self.last_axis_feedback_at[axis] = Some(rx_at);
            let s = &states[axis];
            if !s.position.is_finite() {
                continue;
            }
            let meta = if axis < meta_count {
                meta_buf[axis]
            } else {
                crate::driver::ShadowAxisRxMeta::default()
            };
            let (poll_issued, correlated_after_write_done) =
                if matches!(vendor, crate::torque::VendorKind::Feetech) {
                    let poll = meta.poll_issued.or(Some(rx_at)).map(|p| p.min(rx_at));
                    let corr = meta.last_motion_write_at.or(poll);
                    (poll, corr)
                } else {
                    (meta.poll_issued, meta.last_motion_write_at)
                };
            let seq = bump_order_seq(order_seq);
            self.push(
                rx_at,
                ORDER_RANK_NORMAL,
                seq,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: axis as u8,
                    sample_id: seq,
                    stamp: RxStampKind::Valid {
                        rx_at,
                        drift_ns: 0,
                        live_post_settle: meta.live_post_settle,
                    },
                    decode_now: rx_at,
                    position_rad: s.position,
                    velocity_rad_s: s.velocity.is_finite().then_some(s.velocity),
                    temperature_c: s.temperature.is_finite().then_some(s.temperature),
                    reported_enabled: meta.reported_enabled,
                    correlated_after_write_done,
                    poll_issued,
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
        self.pull_driver_missing_rx_stamps_with_seq(drv, states, order_seq);
        self.pull_driver_rx_rejects_with_seq(drv, states, order_seq);
        if let Some(at) = latest_at {
            self.pull_driver_axis_fences_with_seq(drv, at, order_seq);
        }
        self.pull_driver_quarantines_with_seq(drv, order_seq);
    }

    /// Post-call tap for bounded motion / hold writes using the already-returned outcome and masks.
    pub fn tap_write_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        now: Instant,
    ) {
        let mut local_seq = self.next_source_seq;
        self.tap_write_post_call_with_seq(
            drv,
            kind,
            target_mask_u64,
            sent_mask_u64,
            unsent_outcome,
            now,
            &mut local_seq,
        );
        self.next_source_seq = local_seq;
    }

    #[allow(clippy::too_many_arguments)]
    fn tap_write_post_call_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        now: Instant,
        order_seq: &mut u64,
    ) {
        self.tap_write_post_call_with_seq_attributed(
            drv,
            kind,
            target_mask_u64,
            sent_mask_u64,
            unsent_outcome,
            DispatchAttribution::PerAxis,
            now,
            order_seq,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn tap_write_post_call_with_seq_attributed(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        attribution: DispatchAttribution,
        now: Instant,
        order_seq: &mut u64,
    ) {
        self.tap_write_post_call_with_seq_attributed_refusal(
            drv,
            kind,
            target_mask_u64,
            sent_mask_u64,
            unsent_outcome,
            attribution,
            None,
            now,
            order_seq,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn tap_write_post_call_with_seq_attributed_refusal(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        attribution: DispatchAttribution,
        live_refusal: Option<super::shadow::LiveRefusalKind>,
        now: Instant,
        order_seq: &mut u64,
    ) {
        let mut target_mask = ChannelMask::EMPTY;
        let mut outcomes = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
        for axis in 0..MAX_CHANNELS {
            let bit = 1u64 << axis;
            if (target_mask_u64 & bit) == 0 && (sent_mask_u64 & bit) == 0 {
                continue;
            }
            target_mask.insert(axis as u8);
            outcomes[axis] = if (sent_mask_u64 & bit) != 0 {
                MotorWriteOutcome::Sent
            } else {
                unsent_outcome
            };
        }
        if !target_mask.is_empty() {
            let seq = bump_order_seq(order_seq);
            let obs = ShadowDriverObs::WriteResult {
                device: 0,
                kind,
                write_done: now,
                now,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            };
            let input_kind = match live_refusal {
                Some(lr) => ShadowInputKind::DriverObsWithRefusal(obs, lr),
                None => ShadowInputKind::DriverObs(obs),
            };
            self.push_attributed(now, ORDER_RANK_NORMAL, seq, input_kind, attribution);
        }
        self.pull_driver_quarantines_with_seq(drv, order_seq);
    }

    /// Post-call tap for enable / disable start and poll calls (`begin_torque_budgeted`,
    /// `poll_torque_budgeted`, `begin_disable_torque_budgeted`, `begin_client_park_disable_with_kind`).
    pub fn tap_torque_progress_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
        now: Instant,
    ) {
        let phase = if self.has_active_enable_attempt() {
            ProgressTapPhase::Poll
        } else {
            ProgressTapPhase::Start
        };
        self.tap_torque_progress_post_call_in_phase(
            drv,
            kind,
            prev_dispatched_mask,
            res,
            dof,
            now,
            phase,
        );
    }

    /// Post-call tap with explicit [`ProgressTapPhase`] (`Start` vs `Poll`) so rejected enable
    /// starts cannot reuse a still-pending attempt's stamp or masks.
    #[allow(clippy::too_many_arguments)]
    pub fn tap_torque_progress_post_call_in_phase(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
        now: Instant,
        phase: ProgressTapPhase,
    ) {
        let mut local_seq = self.next_source_seq;
        self.tap_torque_progress_post_call_with_seq(
            drv,
            kind,
            prev_dispatched_mask,
            res,
            dof,
            now,
            phase,
            &mut local_seq,
        );
        self.next_source_seq = local_seq;
    }

    #[allow(clippy::too_many_arguments)]
    fn tap_torque_progress_post_call_with_seq(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
        now: Instant,
        phase: ProgressTapPhase,
        order_seq: &mut u64,
    ) {
        let count = dof.min(MAX_CHANNELS);
        #[cfg(any(test, feature = "testing"))]
        shadow_work_counters::inc_tap_copy();
        let full_mask = if count >= 64 { u64::MAX } else { (1u64 << count) - 1 };
        match kind {
            WriteKind::Enable => {
                let sh = drv.shadow();
                let plan = plan_enable_progress_tap(
                    &mut self.enable_tap_state,
                    phase,
                    sh.enable_attempt_id(),
                    sh.enable_dispatched_mask(),
                    sh.enable_unproven_mask(),
                    full_mask,
                    sh.enable_dispatch_attribution(),
                    sh.stages_own_write_results(),
                    res,
                );
                let mut emitted_any = false;
                for w in plan.iter() {
                    emitted_any = true;
                    self.tap_write_post_call_with_seq_attributed(
                        drv,
                        kind,
                        w.target_mask,
                        w.sent_mask,
                        w.unsent_outcome,
                        w.attribution,
                        now,
                        order_seq,
                    );
                }
                if !emitted_any {
                    self.pull_driver_quarantines_with_seq(drv, order_seq);
                }
            }
            WriteKind::DisableRequested | WriteKind::DisableProtective => {
                // First pull any wire disable dispatches recorded via pure cursor getter so we
                // never double-emit with post-output taps.
                let cursor_emitted = self.pull_driver_disable_dispatches_with_seq(
                    drv,
                    dof,
                    order_seq,
                    false,
                    crate::torque::TorqueIntent::On,
                    true,
                    false,
                );
                // Report `Sent` strictly for axes whose disable frame was actually written during
                // this call. Cached terminal completion (e.g. Feetech `BeginKeyDecision::Terminal`)
                // or verify-only completion with `new_sent == 0` MUST NOT emit `Sent`.
                let new_sent =
                    ((drv.disable_dispatched_mask() & !prev_dispatched_mask) & full_mask)
                        & !cursor_emitted;
                match res {
                    Ok(TorqueProgress::Done(_)) => {
                        if new_sent != 0 {
                            self.tap_write_post_call_with_seq(
                                drv,
                                kind,
                                new_sent,
                                new_sent,
                                MotorWriteOutcome::NotTargeted,
                                now,
                                order_seq,
                            );
                        } else {
                            self.pull_driver_quarantines_with_seq(drv, order_seq);
                        }
                    }
                    Ok(TorqueProgress::Pending { .. }) => {
                        let remaining_targets = full_mask & !prev_dispatched_mask;
                        if remaining_targets != 0 {
                            self.tap_write_post_call_with_seq(
                                drv,
                                kind,
                                remaining_targets,
                                new_sent,
                                MotorWriteOutcome::Deferred,
                                now,
                                order_seq,
                            );
                        } else {
                            self.pull_driver_quarantines_with_seq(drv, order_seq);
                        }
                    }
                    Err(err) => {
                        let target_mask = {
                            let rem = full_mask & !prev_dispatched_mask;
                            if rem != 0 { rem } else { full_mask }
                        };
                        let live_refusal = (kind == WriteKind::DisableRequested && new_sent == 0)
                            .then(|| map_driver_err_to_live_refusal(err));
                        self.tap_write_post_call_with_seq_attributed_refusal(
                            drv,
                            kind,
                            target_mask,
                            new_sent,
                            map_driver_err_to_outcome(err),
                            DispatchAttribution::PerAxis,
                            live_refusal,
                            now,
                            order_seq,
                        );
                    }
                }
            }
            _ => {
                self.tap_write_post_call_with_seq(
                    drv,
                    kind,
                    full_mask,
                    0,
                    MotorWriteOutcome::Deferred,
                    now,
                    order_seq,
                );
            }
        }
    }
}

impl Default for ReleaseTapBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Map a live `ArmDriverError` returned by a disable call to a typed shadow `LiveRefusalKind`.
#[inline]
pub fn map_driver_err_to_live_refusal(err: &ArmDriverError) -> super::shadow::LiveRefusalKind {
    match err {
        ArmDriverError::TorqueOffWouldDrop => super::shadow::LiveRefusalKind::TorqueOffWouldDrop,
        ArmDriverError::EstopInhibited => super::shadow::LiveRefusalKind::EStopActive,
        _ => super::shadow::LiveRefusalKind::Other,
    }
}

/// Map a live `ArmDriverError` returned by a driver call to a shadow `MotorWriteOutcome`.
#[inline]
pub fn map_driver_err_to_outcome(err: &ArmDriverError) -> MotorWriteOutcome {
    match err {
        ArmDriverError::EstopInhibited
        | ArmDriverError::LeaseFenced
        | ArmDriverError::DisableRequestExpired
        | ArmDriverError::TorqueOffWouldDrop => MotorWriteOutcome::RejectedStale,
        ArmDriverError::TxDeferred { .. }
        | ArmDriverError::Transport(TransportError::WouldBlock | TransportError::NoBufferSpace) => {
            MotorWriteOutcome::Deferred
        }
        _ => MotorWriteOutcome::Failed,
    }
}

/// Zero-allocation snapshot of torque-shadow backlog and overflow/loss watermarks sampled on the
/// RT thread for PR4a-2 step-1 baseline measurement (`feature = "rt-probe"`).
#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ShadowProbeOverflowSnapshot {
    pub fifo_len: u32,
    pub tap_len: u32,
    pub tap_dropped: u64,
    pub staging_overflow_events: u64,
    pub staging_dropped_records: u64,
    pub driver_staging_dropped: u64,
    pub ring_overflow_events: u64,
    pub ring_dropped_records: u64,
    pub interval_unverifiable: bool,
}

impl crate::torque::shadow::ShadowRuntime {
    /// Read-only, zero-allocation snapshot of owner FIFO, tap buffer, driver staging, and ring
    /// backlog / overflow counters for `rt-probe` baseline attribution.
    #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
    #[inline]
    pub fn probe_overflow_snapshot(&self) -> ShadowProbeOverflowSnapshot {
        use std::sync::atomic::Ordering;
        let (tap_len, tap_dropped) = self
            .inner
            .as_ref()
            .map_or((0, 0), |i| (i.tap_buf.len().min(u32::MAX as usize) as u32, i.tap_buf.dropped));
        ShadowProbeOverflowSnapshot {
            fifo_len: self.pending_len.min(u32::MAX as usize) as u32,
            tap_len,
            tap_dropped,
            staging_overflow_events: self.overflow.staging_overflow_events.load(Ordering::Relaxed),
            staging_dropped_records: self.overflow.staging_dropped_records.load(Ordering::Relaxed),
            driver_staging_dropped: self.overflow.staging_live_dropped.load(Ordering::Relaxed),
            ring_overflow_events: self.overflow.ring_overflow_events.load(Ordering::Relaxed),
            ring_dropped_records: self.overflow.ring_dropped_records.load(Ordering::Relaxed),
            interval_unverifiable: self.overflow.interval_unverifiable_mirror.load(Ordering::Relaxed),
        }
    }

    /// Monotonic capture order sequence counter (used by `rt-probe` to count items captured).
    #[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
    #[inline]
    pub fn probe_capture_order_seq(&self) -> u64 {
        self.next_order_seq
    }

    /// Allocate the next shared monotonic capture order sequence across immediate FIFO inputs
    /// (`Stop`, `LeaseLoss`, `Grasp`, `Release`, ...) and post-call driver tap records.
    #[inline]
    pub(super) fn alloc_order_seq(&mut self) -> u64 {
        bump_order_seq(&mut self.next_order_seq)
    }

    /// Post-call executor tap after a driver feedback read (`read_joint_states_budgeted`).
    /// For Damiao (which keeps PR1 RX correlator staging), delegates to `drain_from_driver`; for
    /// Feetech/FashionStar/RobStride, records the already-returned states and pure getters.
    #[inline]
    pub fn tap_driver_read_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        states: &[JointState],
        dof: usize,
    ) {
        if !self.is_enabled() {
            return;
        }
        let _probe_cap_t0 = crate::rt_core::probe::phase_start!();
        let _probe_seq0 = self.next_order_seq;
        if !drv.shadow().uses_post_call_executor_tap() {
            self.drain_from_driver(drv);
            crate::rt_core::probe::mark!(
                shadow_capture,
                _probe_cap_t0,
                self.next_order_seq.wrapping_sub(_probe_seq0) as usize
            );
            return;
        }
        let order_seq = &mut self.next_order_seq;
        if let Some(ref mut inner) = self.inner {
            inner
                .tap_buf
                .tap_read_post_call_with_seq(drv, states, dof, order_seq);
        }
        crate::rt_core::probe::mark!(
            shadow_capture,
            _probe_cap_t0,
            self.next_order_seq.wrapping_sub(_probe_seq0) as usize
        );
    }

    /// Post-call executor tap after a bounded motion/hold write returns.
    #[inline]
    pub fn tap_driver_write_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        now: Instant,
    ) {
        if !self.is_enabled() {
            return;
        }
        let _probe_cap_t0 = crate::rt_core::probe::phase_start!();
        let _probe_seq0 = self.next_order_seq;
        if !drv.shadow().uses_post_call_write_tap() {
            self.drain_from_driver(drv);
            crate::rt_core::probe::mark!(
                shadow_capture,
                _probe_cap_t0,
                self.next_order_seq.wrapping_sub(_probe_seq0) as usize
            );
            return;
        }
        let order_seq = &mut self.next_order_seq;
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.tap_write_post_call_with_seq(
                drv,
                kind,
                target_mask_u64,
                sent_mask_u64,
                unsent_outcome,
                now,
                order_seq,
            );
        }
        crate::rt_core::probe::mark!(
            shadow_capture,
            _probe_cap_t0,
            self.next_order_seq.wrapping_sub(_probe_seq0) as usize
        );
    }

    /// Post-call executor tap after an enable/disable start or poll call returns (uses caller's
    /// already-captured `now` — zero incremental clock reads).
    #[inline]
    pub fn tap_driver_torque_progress_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
        now: Instant,
    ) {
        let phase = if self
            .inner
            .as_ref()
            .is_some_and(|i| i.tap_buf.has_active_enable_attempt())
        {
            ProgressTapPhase::Poll
        } else {
            ProgressTapPhase::Start
        };
        self.tap_driver_torque_progress_post_call_in_phase(
            drv,
            kind,
            prev_dispatched_mask,
            res,
            dof,
            now,
            phase,
        );
    }

    /// Post-call executor tap with explicit [`ProgressTapPhase`] (`Start` vs `Poll`).
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn tap_driver_torque_progress_post_call_in_phase(
        &mut self,
        drv: &mut dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
        now: Instant,
        phase: ProgressTapPhase,
    ) {
        if !self.is_enabled() {
            return;
        }
        let _probe_cap_t0 = crate::rt_core::probe::phase_start!();
        let _probe_seq0 = self.next_order_seq;
        if !drv.shadow().uses_post_call_write_tap() {
            let drained_writes = self.drain_from_driver_counting_writes(drv);
            if drv.shadow().stages_own_write_results() {
                debug_assert_eq!(
                    drv.shadow().enable_dispatched_mask()
                        | drv.shadow().enable_unproven_mask()
                        | drv.shadow().enable_attempt_id(),
                    0,
                    "driver with stages_own_write_results()==true must not also expose post-call enable masks or attempt id"
                );
                let count = dof.min(MAX_CHANNELS);
                let full_mask = if count >= 64 { u64::MAX } else { (1u64 << count) - 1 };
                let prev_seen = if phase == ProgressTapPhase::Start {
                    0
                } else {
                    self.inner
                        .as_ref()
                        .map_or(0, |i| i.tap_buf.seen_enable_dispatched_mask())
                };
                if kind == WriteKind::Enable {
                    if let Some(ref mut inner) = self.inner {
                        if matches!(res, Ok(TorqueProgress::Pending { .. })) {
                            if drained_writes > 0 {
                                inner.tap_buf.note_enable_dispatched(full_mask);
                            }
                        } else {
                            inner.tap_buf.reset_enable_dispatch_tracking();
                        }
                    }
                }
                let already_dispatched = match kind {
                    WriteKind::Enable => (prev_seen & full_mask) != 0,
                    WriteKind::DisableRequested | WriteKind::DisableProtective => {
                        drv.disable_frames_dispatched()
                            || ((drv.disable_dispatched_mask() & !prev_dispatched_mask) & full_mask) != 0
                    }
                    _ => false,
                };
                if let Some(w) =
                    plan_staged_driver_early_error(drained_writes, already_dispatched, full_mask, res)
                {
                    let order_seq = &mut self.next_order_seq;
                    if let Some(ref mut inner) = self.inner {
                        let live_refusal = (kind == WriteKind::DisableRequested && w.sent_mask == 0)
                            .then(|| res.as_ref().err().map(map_driver_err_to_live_refusal))
                            .flatten();
                        inner.tap_buf.tap_write_post_call_with_seq_attributed_refusal(
                            drv,
                            kind,
                            w.target_mask,
                            w.sent_mask,
                            w.unsent_outcome,
                            w.attribution,
                            live_refusal,
                            now,
                            order_seq,
                        );
                    }
                }
            }
            crate::rt_core::probe::mark!(
                shadow_capture,
                _probe_cap_t0,
                self.next_order_seq.wrapping_sub(_probe_seq0) as usize
            );
            return;
        }
        let order_seq = &mut self.next_order_seq;
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.tap_torque_progress_post_call_with_seq(
                drv,
                kind,
                prev_dispatched_mask,
                res,
                dof,
                now,
                phase,
                order_seq,
            );
        }
        crate::rt_core::probe::mark!(
            shadow_capture,
            _probe_cap_t0,
            self.next_order_seq.wrapping_sub(_probe_seq0) as usize
        );
    }

    /// Post-call executor tap for pure read-only serial quarantines (e.g. after `end_release`).
    #[inline]
    pub fn tap_driver_quarantines_post_call(&mut self, drv: &dyn ArmDriver) {
        if !self.is_enabled() || !drv.shadow().uses_post_call_executor_tap() {
            return;
        }
        let _probe_cap_t0 = crate::rt_core::probe::phase_start!();
        let _probe_seq0 = self.next_order_seq;
        let order_seq = &mut self.next_order_seq;
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.pull_driver_quarantines_with_seq(drv, order_seq);
        }
        crate::rt_core::probe::mark!(
            shadow_capture,
            _probe_cap_t0,
            self.next_order_seq.wrapping_sub(_probe_seq0) as usize
        );
    }

    /// Post-call executor tap after `service_post_output` / `service_scheduled_shutdown`:
    /// captures any fresh cached RX replies, wire disable dispatches (with pre-wake rest-gate
    /// recheck), quarantines, and axis fence updates using pure read-only getters (zero alloc).
    #[allow(clippy::too_many_arguments)]
    #[inline]
    pub fn tap_driver_post_output_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        scratch_states: &mut Vec<JointState>,
        dof: usize,
        live_intent: crate::torque::TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    ) {
        if !self.is_enabled() || !drv.shadow().uses_post_call_executor_tap() {
            return;
        }
        let _probe_cap_t0 = crate::rt_core::probe::phase_start!();
        let _probe_seq0 = self.next_order_seq;
        let order_seq = &mut self.next_order_seq;
        let Some(ref mut inner) = self.inner else {
            return;
        };
        if scratch_states.capacity() >= dof
            && drv.read_cached_joint_states_into(scratch_states).is_some()
        {
            inner
                .tap_buf
                .tap_read_post_call_with_seq(drv, scratch_states, dof, order_seq);
        }
        inner.tap_buf.pull_driver_disable_dispatches_with_seq(
            drv,
            dof,
            order_seq,
            true,
            live_intent,
            live_is_torqued,
            live_stopped,
        );
        inner.tap_buf.pull_driver_quarantines_with_seq(drv, order_seq);
        crate::rt_core::probe::mark!(
            shadow_capture,
            _probe_cap_t0,
            self.next_order_seq.wrapping_sub(_probe_seq0) as usize
        );
    }

    /// Test-only helper: commits the tap buffer and returns a snapshot of the merged `pending_inputs`
    /// FIFO in exact processing order (`(seq, edge_instant, order_rank, order_seq, kind)`).
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_commit_and_peek_pending(&mut self) -> Vec<(u64, Instant, u8, u64, ShadowInputKind)> {
        self.commit_release_tap_buffer();
        let Some(ref inner) = self.inner else {
            return Vec::new();
        };
        let cap = inner.pending_inputs.len();
        let mut out = Vec::with_capacity(self.pending_len);
        for i in 0..self.pending_len {
            let idx = (self.pending_head + i) % cap;
            if let Some(item) = inner.pending_inputs[idx] {
                out.push((item.seq, item.edge_instant, item.order_rank, item.order_seq, item.kind));
            }
        }
        out
    }
}
