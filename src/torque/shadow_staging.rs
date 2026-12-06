//! Bounded preallocated driver shadow staging ring and lock-free RT retirement (Gap 6 + Item 3).
//!
//! Zero heap allocations, zero frees, and zero locks on `armd-control`:
//! - On RT teardown (`ShadowDriverStaging::drop`), records undrained length and already-dropped
//!   count into the uniquely-owned `Box<DriverStagingBuf>` before atomic Treiber-stack retirement.
//! - Live owner-specific `(undrained, dropped)` mirrors in `ShadowOverflowAtomics` let
//!   `ShadowRuntime::drop` carry owner-specific loss metadata into `RetiredTailMeta` before
//!   publication, so off-thread reclaim can never miss a staging loss regardless of drop/reclaim
//!   interleaving.

use std::sync::atomic::{AtomicBool, AtomicI64, AtomicPtr, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use super::shadow::{ShadowDriverObs, ShadowInput, DRIVER_SHADOW_STAGING_CAP};
use super::{ChannelMask, MotorWriteOutcome, WriteKind};

// =========================================================================
// Lock-Free Overflow & Blackbox Summary Atomics
// =========================================================================

/// Lock-free atomic loss watermarks & live summary counters shared between producer (`ShadowRuntime`),
/// off-thread comparator (`TorqueShadowHub`), and `BlackBox` piggyback summary.
pub struct ShadowOverflowAtomics {
    /// Monotonic highest input sequence allocated by `ShadowRuntime` (for lock-free contention cutoffs).
    pub last_allocated_seq: AtomicU64,
    /// Monotonic first input sequence lost to driver/owner staging overflow (`u64::MAX` = none).
    pub first_staging_loss_seq: AtomicU64,
    /// Monotonic first record sequence dropped on full outgoing SPSC ring (`u64::MAX` = none).
    pub first_ring_loss_seq: AtomicU64,
    pub staging_dropped_records: AtomicU64,
    pub staging_overflow_events: AtomicU64,
    pub ring_dropped_records: AtomicU64,
    pub ring_overflow_events: AtomicU64,
    /// Live undrained/dropped mirrors updated by bound `ShadowDriverStaging` for Gap 6 retirement.
    pub(super) staging_live_undrained: AtomicU64,
    pub(super) staging_live_dropped: AtomicU64,
    /// Off-thread counter of driver-staging records left undrained at exit/retire (Gap 6).
    pub driver_staging_undrained_at_exit: AtomicU64,
    /// Records discarded as a short-drain suffix when the drain buffer was smaller than staged len.
    pub short_staging_drain_dropped: AtomicU64,
    /// Number of short staging drain events that discarded a suffix.
    pub short_staging_drain_events: AtomicU64,
    /// Latched when driver-staging exit loss renders the retired tail interval unverifiable.
    pub tail_unverifiable: AtomicBool,
    /// Fixed monotonic anchor for lock-free nanosecond loss-boundary handoff from staging drain.
    epoch_anchor: Instant,
    /// Earliest dropped observation timestamp relative to `epoch_anchor` (`i64::MAX` = none).
    pending_loss_min_ns: AtomicI64,
    /// True when a staging drain discarded observations whose order relative to pending inputs is unknown.
    pending_loss_unknown_order: AtomicBool,
    /// Lock-free mirror of unexplained divergences total (written by comparator, read by `bb.jsonl`).
    pub unexplained_divergences_mirror: AtomicU64,
    /// Lock-free mirror of invariant violations total (written by comparator, read by `bb.jsonl`).
    pub invariant_violations_mirror: AtomicU64,
    /// Lock-free mirror of latched unverifiable status (written by producer on loss & comparator).
    pub interval_unverifiable_mirror: AtomicBool,
}

impl Default for ShadowOverflowAtomics {
    fn default() -> Self {
        Self::new()
    }
}

impl ShadowOverflowAtomics {
    pub fn new() -> Self {
        Self {
            last_allocated_seq: AtomicU64::new(0),
            first_staging_loss_seq: AtomicU64::new(u64::MAX),
            first_ring_loss_seq: AtomicU64::new(u64::MAX),
            staging_dropped_records: AtomicU64::new(0),
            staging_overflow_events: AtomicU64::new(0),
            ring_dropped_records: AtomicU64::new(0),
            ring_overflow_events: AtomicU64::new(0),
            staging_live_undrained: AtomicU64::new(0),
            staging_live_dropped: AtomicU64::new(0),
            driver_staging_undrained_at_exit: AtomicU64::new(0),
            short_staging_drain_dropped: AtomicU64::new(0),
            short_staging_drain_events: AtomicU64::new(0),
            tail_unverifiable: AtomicBool::new(false),
            epoch_anchor: Instant::now(),
            pending_loss_min_ns: AtomicI64::new(i64::MAX),
            pending_loss_unknown_order: AtomicBool::new(false),
            unexplained_divergences_mirror: AtomicU64::new(0),
            invariant_violations_mirror: AtomicU64::new(0),
            interval_unverifiable_mirror: AtomicBool::new(false),
        }
    }

    #[inline]
    pub fn record_staging_loss(&self, first_lost_seq: u64, dropped_count: u64) {
        self.first_staging_loss_seq
            .fetch_min(first_lost_seq, Ordering::Release);
        self.staging_dropped_records
            .fetch_add(dropped_count, Ordering::Relaxed);
        self.staging_overflow_events.fetch_add(1, Ordering::Relaxed);
        self.interval_unverifiable_mirror
            .store(true, Ordering::Release);
    }

    #[inline]
    pub fn record_ring_loss(&self, seq: u64) {
        self.first_ring_loss_seq.fetch_min(seq, Ordering::Release);
        self.ring_dropped_records.fetch_add(1, Ordering::Relaxed);
        self.ring_overflow_events.fetch_add(1, Ordering::Relaxed);
        self.interval_unverifiable_mirror
            .store(true, Ordering::Release);
    }

    /// Count records discarded by a short staging drain suffix and latch unverifiable immediately.
    #[inline]
    pub fn record_short_staging_drain(&self, suffix_dropped: u64) {
        if suffix_dropped == 0 {
            return;
        }
        self.short_staging_drain_dropped
            .fetch_add(suffix_dropped, Ordering::Relaxed);
        self.short_staging_drain_events
            .fetch_add(1, Ordering::Relaxed);
        self.interval_unverifiable_mirror
            .store(true, Ordering::Release);
    }

    /// Record off-thread driver-staging loss at exit/retirement (Gap 6) and mark the tail interval
    /// unverifiable without replaying the lost driver staging records.
    #[inline]
    pub(super) fn record_driver_staging_exit_loss(
        &self,
        cutoff_seq: Option<u64>,
        undrained: u64,
        already_dropped: u64,
    ) {
        let total = undrained.saturating_add(already_dropped);
        if total == 0 {
            return;
        }
        if undrained > 0 {
            self.driver_staging_undrained_at_exit
                .fetch_add(undrained, Ordering::Relaxed);
        }
        let seq = cutoff_seq.unwrap_or_else(|| {
            self.last_allocated_seq
                .load(Ordering::Acquire)
                .saturating_add(1)
        });
        self.first_staging_loss_seq.fetch_min(seq, Ordering::Release);
        self.staging_dropped_records
            .fetch_add(total, Ordering::Relaxed);
        self.staging_overflow_events.fetch_add(1, Ordering::Relaxed);
        self.tail_unverifiable.store(true, Ordering::Release);
        self.interval_unverifiable_mirror
            .store(true, Ordering::Release);
    }

    #[inline]
    pub(super) fn reset_drain_loss_boundary(&self) {
        self.pending_loss_min_ns.store(i64::MAX, Ordering::Release);
        self.pending_loss_unknown_order.store(false, Ordering::Release);
    }

    #[inline]
    pub(super) fn note_drain_loss_instant(&self, ts: Instant) {
        let delta = instant_delta_ns(self.epoch_anchor, ts);
        self.pending_loss_min_ns.fetch_min(delta, Ordering::AcqRel);
    }

    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_note_drain_loss_instant(&self, ts: Instant) {
        self.note_drain_loss_instant(ts);
    }

    #[inline]
    pub(super) fn note_drain_loss_unknown_order(&self) {
        self.pending_loss_unknown_order.store(true, Ordering::Release);
    }

    #[inline]
    pub(super) fn take_drain_loss_boundary(&self) -> Option<LossBoundary> {
        let unknown = self.pending_loss_unknown_order.swap(false, Ordering::AcqRel);
        let delta = self.pending_loss_min_ns.swap(i64::MAX, Ordering::AcqRel);
        if unknown {
            Some(LossBoundary::ConservativeEarliestPending)
        } else if delta != i64::MAX {
            match instant_from_delta_ns(self.epoch_anchor, delta) {
                Some(ts) => Some(LossBoundary::AtOrAfterInstant(ts)),
                None => Some(LossBoundary::ConservativeEarliestPending),
            }
        } else {
            None
        }
    }

    /// Compact summary piggybacked onto existing `bb.jsonl` lines ONLY when non-zero
    /// (`None` when clean, keeping clean `bb.jsonl` lines byte-identical).
    #[inline]
    pub fn blackbox_compact(&self) -> Option<ShadowBbCompact> {
        let d = self.unexplained_divergences_mirror.load(Ordering::Acquire);
        let inv = self.invariant_violations_mirror.load(Ordering::Acquire);
        let u = self.interval_unverifiable_mirror.load(Ordering::Acquire);
        let drop = self
            .ring_dropped_records
            .load(Ordering::Relaxed)
            .saturating_add(self.staging_dropped_records.load(Ordering::Relaxed));
        if d == 0 && inv == 0 && !u && drop == 0 {
            None
        } else {
            Some(ShadowBbCompact { d, inv, u, drop })
        }
    }
}

/// Compact shadow summary (~40 B) piggybacked onto `bb.jsonl` lines when non-clean.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShadowBbCompact {
    /// Unexplained divergences total.
    pub d: u64,
    /// Invariant violations total.
    #[serde(skip_serializing_if = "is_zero_u64")]
    pub inv: u64,
    /// Interval unverifiable (ring or staging overflow latched).
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub u: bool,
    /// Total dropped records (ring + staging).
    #[serde(skip_serializing_if = "is_zero_u64")]
    pub drop: u64,
}

fn is_zero_u64(v: &u64) -> bool {
    *v == 0
}

#[inline]
fn instant_delta_ns(anchor: Instant, ts: Instant) -> i64 {
    if ts >= anchor {
        ts.saturating_duration_since(anchor)
            .as_nanos()
            .min((i64::MAX - 1) as u128) as i64
    } else {
        -(anchor
            .saturating_duration_since(ts)
            .as_nanos()
            .min(i64::MAX as u128) as i64)
    }
}

#[inline]
fn instant_from_delta_ns(anchor: Instant, delta: i64) -> Option<Instant> {
    if delta == i64::MAX {
        return None;
    }
    if delta >= 0 {
        anchor.checked_add(Duration::from_nanos(delta as u64))
    } else {
        anchor.checked_sub(Duration::from_nanos(delta.unsigned_abs()))
    }
}

#[inline]
fn obs_edge_instant(obs: &ShadowDriverObs) -> Instant {
    match obs {
        ShadowDriverObs::CausalSample { decode_now, .. } => *decode_now,
        ShadowDriverObs::WriteResult { now, .. }
        | ShadowDriverObs::ModeVerified { now, .. }
        | ShadowDriverObs::TimeoutReadback { now, .. }
        | ShadowDriverObs::SerialTimeout { now, .. } => *now,
    }
}

/// Describes the causal position of lost observations relative to currently queued `pending_inputs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum LossBoundary {
    /// Exact earliest timestamp of discarded observations (e.g. short staging drain including
    /// `scratch[..0]`, or staging push overflow).
    AtOrAfterInstant(Instant),
    /// Exact earliest `(timestamp, order_rank, source_seq)` key of discarded tap records.
    AtOrAfterKey((Instant, u8, u64)),
    /// Discarded suffix strictly after the highest retained key.
    AfterKey((Instant, u8, u64)),
    /// Lost prefix (e.g. circular quarantine/dispatch/reject history overwrite of oldest entries)
    /// or unknown order: conservatively cut off at the earliest pending input.
    ConservativeEarliestPending,
    /// Terminal loss after already-queued backlog when no staging timestamp is available.
    AtFallbackSeq,
}

/// Compute the verifiable cutoff sequence for a loss event given `boundary` and `fallback_seq`.
#[inline]
pub(super) fn loss_cutoff_seq(
    pending: &[Option<ShadowInput>],
    head: usize,
    len: usize,
    boundary: LossBoundary,
    fallback_seq: u64,
) -> u64 {
    let cap = pending.len();
    if cap == 0 || len == 0 {
        return fallback_seq;
    }
    match boundary {
        LossBoundary::AtFallbackSeq => fallback_seq,
        LossBoundary::ConservativeEarliestPending => pending[head]
            .map_or(fallback_seq, |item| item.seq.min(fallback_seq)),
        LossBoundary::AtOrAfterInstant(ts) => {
            for i in 0..len {
                let idx = (head + i) % cap;
                if let Some(item) = pending[idx] {
                    if item.edge_instant >= ts {
                        return item.seq.min(fallback_seq);
                    }
                }
            }
            fallback_seq
        }
        LossBoundary::AtOrAfterKey(k) => {
            for i in 0..len {
                let idx = (head + i) % cap;
                if let Some(item) = pending[idx] {
                    let item_key = (item.edge_instant, item.order_rank, item.order_seq);
                    if item_key >= k {
                        return item.seq.min(fallback_seq);
                    }
                }
            }
            fallback_seq
        }
        LossBoundary::AfterKey(k) => {
            for i in 0..len {
                let idx = (head + i) % cap;
                if let Some(item) = pending[idx] {
                    let item_key = (item.edge_instant, item.order_rank, item.order_seq);
                    if item_key > k {
                        return item.seq.min(fallback_seq);
                    }
                }
            }
            fallback_seq
        }
    }
}

/// Atomically subtract up to `max` from `atom`, returning the exact amount claimed (lock-free).
#[inline]
pub(super) fn claim_up_to(atom: &AtomicU64, max: u64) -> u64 {
    if max == 0 {
        return 0;
    }
    let mut cur = atom.load(Ordering::Acquire);
    loop {
        let take = cur.min(max);
        if take == 0 {
            return 0;
        }
        match atom.compare_exchange_weak(cur, cur - take, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => return take,
            Err(next) => cur = next,
        }
    }
}

/// Heap-backed driver staging buffer with intrusive Treiber stack link so if an `ArmDriver` is
/// dropped on `armd-control` (executor exit/unwind), its staging allocation is retired lock-free
/// and freed off-thread (0 allocs, 0 frees, 0 locks on RT teardown), carrying owner-specific
/// undrained/dropped loss metadata.
struct DriverStagingBuf {
    buf: Box<[Option<ShadowDriverObs>]>,
    undrained_at_exit: u64,
    dropped_at_exit: u64,
    owner_overflow: Option<Arc<ShadowOverflowAtomics>>,
    next_retired: *mut DriverStagingBuf,
}

// SAFETY: uniquely owned inside `ShadowDriverStaging` until retired via atomic Treiber stack.
unsafe impl Send for DriverStagingBuf {}
unsafe impl Sync for DriverStagingBuf {}

static RETIRED_DRIVER_STAGING_HEAD: AtomicPtr<DriverStagingBuf> =
    AtomicPtr::new(std::ptr::null_mut());

#[inline]
fn retire_driver_staging_buf(boxed: Box<DriverStagingBuf>) {
    let raw = Box::into_raw(boxed);
    loop {
        let head = RETIRED_DRIVER_STAGING_HEAD.load(Ordering::Acquire);
        // SAFETY: `raw` is uniquely owned before atomic publication.
        unsafe {
            (*raw).next_retired = head;
        }
        if RETIRED_DRIVER_STAGING_HEAD
            .compare_exchange_weak(head, raw, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            break;
        }
    }
}

#[cfg(any(test, feature = "testing"))]
static TEST_FOREIGN_RECLAIM_HOOK_TARGET: AtomicU64 = AtomicU64::new(0);

#[cfg(any(test, feature = "testing"))]
static TEST_FOREIGN_RECLAIM_HOOK: std::sync::Mutex<Option<Box<dyn Fn() + Send + Sync>>> =
    std::sync::Mutex::new(None);

/// Test-only hook invoked inside `reclaim_retired_driver_staging` right AFTER subtracting
/// `staging_live_undrained`/`staging_live_dropped` and BEFORE publishing the cutoff/loss counts,
/// scoped strictly to the specified `ShadowOverflowAtomics` address (`target_ptr`).
#[cfg(any(test, feature = "testing"))]
#[doc(hidden)]
pub fn set_test_foreign_reclaim_after_claim_hook(
    target_ptr: usize,
    hook: Option<Box<dyn Fn() + Send + Sync>>,
) {
    let target = if hook.is_some() { target_ptr as u64 } else { 0 };
    *TEST_FOREIGN_RECLAIM_HOOK
        .lock()
        .unwrap_or_else(|e| e.into_inner()) = hook;
    TEST_FOREIGN_RECLAIM_HOOK_TARGET.store(target, Ordering::Release);
}

#[cfg(any(test, feature = "testing"))]
#[inline]
fn run_test_foreign_reclaim_after_claim_hook(ov: &Arc<ShadowOverflowAtomics>) {
    let target = TEST_FOREIGN_RECLAIM_HOOK_TARGET.load(Ordering::Acquire);
    if target == 0 || target != (Arc::as_ptr(ov) as usize as u64) {
        return;
    }
    let hook = TEST_FOREIGN_RECLAIM_HOOK
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .take();
    TEST_FOREIGN_RECLAIM_HOOK_TARGET.store(0, Ordering::Release);
    if let Some(f) = hook {
        f();
    }
}

/// Reclaim retired `DriverStagingBuf` boxes off-thread, attributing any unclaimed undrained or
/// already-dropped records to their owning `ShadowOverflowAtomics` without replaying them.
pub(super) fn reclaim_retired_driver_staging() {
    let mut cur = RETIRED_DRIVER_STAGING_HEAD.swap(std::ptr::null_mut(), Ordering::AcqRel);
    while !cur.is_null() {
        // SAFETY: exclusively reclaimed from the Treiber stack; created by `Box::into_raw`.
        let node = unsafe { Box::from_raw(cur) };
        cur = node.next_retired;
        if node.undrained_at_exit > 0 || node.dropped_at_exit > 0 {
            if let Some(ref ov) = node.owner_overflow {
                // Publish owner loss BEFORE making live counts unavailable to retirement so an
                // owner retiring during a post-claim pause never credits its pending tail.
                ov.tail_unverifiable.store(true, Ordering::Release);
                ov.interval_unverifiable_mirror
                    .store(true, Ordering::Release);
                let claimed_u = claim_up_to(&ov.staging_live_undrained, node.undrained_at_exit);
                let claimed_d = claim_up_to(&ov.staging_live_dropped, node.dropped_at_exit);
                #[cfg(any(test, feature = "testing"))]
                run_test_foreign_reclaim_after_claim_hook(ov);
                if claimed_u > 0 || claimed_d > 0 {
                    ov.record_driver_staging_exit_loss(None, claimed_u, claimed_d);
                }
            }
        }
        drop(node);
    }
}

/// Result of a non-destructive partial or full drain of driver shadow staging (`drain_shadow_observations`).
///
/// Consumes only the prefix that fits in `out`. Unconsumed suffix records and accumulated push-overflow
/// loss metadata remain intact in the driver's ring; `dropped` (and its loss boundary) is reported
/// strictly once no staged records remain (`remaining == 0`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ShadowStagingDrain {
    pub copied: usize,
    pub remaining: usize,
    pub dropped: u64,
}

impl ShadowStagingDrain {
    #[inline]
    pub const fn has_remaining(&self) -> bool {
        self.remaining > 0
    }
}

/// Bounded preallocated staging ring embedded in each driver struct (0 RT allocs, 0 locks, 0 RT frees).
pub struct ShadowDriverStaging {
    enabled: bool,
    head: usize,
    len: usize,
    dropped: u64,
    sample_seq: u64,
    /// Deduplicates identical pre-transport refusal spins within a single driver guard call.
    last_refusal: Option<(WriteKind, ChannelMask, MotorWriteOutcome)>,
    /// Earliest timestamp of any observation dropped on push overflow since the last drain.
    first_dropped_instant: Option<Instant>,
    /// Preallocated fixed-capacity heap slice when enabled (`None` when disabled -> 0 bytes allocated).
    buf: Option<Box<DriverStagingBuf>>,
}

impl Drop for ShadowDriverStaging {
    fn drop(&mut self) {
        let undrained = self.len as u64;
        let dropped = self.dropped;
        if let Some(mut boxed) = self.buf.take() {
            // Pure field writes on uniquely owned box before atomic publication (0 alloc, 0 lock).
            boxed.undrained_at_exit = undrained;
            boxed.dropped_at_exit = dropped;
            if crate::rt_core::executor::on_rt_control_thread() || undrained > 0 || dropped > 0 {
                retire_driver_staging_buf(boxed);
            }
        }
    }
}

impl Default for ShadowDriverStaging {
    fn default() -> Self {
        Self::new(true)
    }
}

impl ShadowDriverStaging {
    pub fn new(enabled: bool) -> Self {
        let buf = if enabled {
            Some(Box::new(DriverStagingBuf {
                buf: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
                undrained_at_exit: 0,
                dropped_at_exit: 0,
                owner_overflow: None,
                next_retired: std::ptr::null_mut(),
            }))
        } else {
            None
        };
        Self {
            enabled,
            head: 0,
            len: 0,
            dropped: 0,
            sample_seq: 0,
            last_refusal: None,
            first_dropped_instant: None,
            buf,
        }
    }

    /// Allocated staging slot count (`0` when disabled).
    #[inline]
    pub fn allocated_capacity(&self) -> usize {
        self.buf.as_ref().map_or(0, |b| b.buf.len())
    }

    /// Attach or detach the owning `ShadowOverflowAtomics` off-RT so retirement and live mirrors
    /// attribute staging loss to the exact owner hub.
    pub fn attach_overflow(&mut self, overflow: Option<Arc<ShadowOverflowAtomics>>) {
        let Some(ref mut inner) = self.buf else {
            return;
        };
        if let Some(ref prev) = inner.owner_overflow {
            let _ = claim_up_to(&prev.staging_live_undrained, self.len as u64);
            let _ = claim_up_to(&prev.staging_live_dropped, self.dropped);
        }
        if let Some(ref next) = overflow {
            if self.len > 0 {
                next.staging_live_undrained
                    .fetch_add(self.len as u64, Ordering::Release);
            }
            if self.dropped > 0 {
                next.staging_live_dropped
                    .fetch_add(self.dropped, Ordering::Release);
            }
        }
        inner.owner_overflow = overflow;
    }

    /// Enable or disable staging (called off-RT at driver install). Preallocates fixed buffer once.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        self.last_refusal = None;
        if enabled {
            if self
                .buf
                .as_ref()
                .is_none_or(|b| b.buf.len() != DRIVER_SHADOW_STAGING_CAP)
            {
                self.buf = Some(Box::new(DriverStagingBuf {
                    buf: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
                    undrained_at_exit: 0,
                    dropped_at_exit: 0,
                    owner_overflow: None,
                    next_retired: std::ptr::null_mut(),
                }));
            }
        } else {
            if let Some(ref inner) = self.buf {
                if let Some(ref ov) = inner.owner_overflow {
                    let _ = claim_up_to(&ov.staging_live_undrained, self.len as u64);
                    let _ = claim_up_to(&ov.staging_live_dropped, self.dropped);
                }
            }
            self.head = 0;
            self.len = 0;
            self.dropped = 0;
            self.first_dropped_instant = None;
        }
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    #[inline]
    pub fn next_sample_id(&mut self) -> u64 {
        self.sample_seq = self.sample_seq.wrapping_add(1).max(1);
        self.sample_seq
    }

    #[inline]
    pub fn push(&mut self, obs: ShadowDriverObs) {
        if !self.enabled {
            return;
        }
        if matches!(obs, ShadowDriverObs::WriteResult { .. }) {
            self.last_refusal = None;
        }
        let Some(ref mut inner) = self.buf else {
            let ts = obs_edge_instant(&obs);
            self.first_dropped_instant = Some(self.first_dropped_instant.map_or(ts, |p| p.min(ts)));
            self.dropped = self.dropped.saturating_add(1);
            return;
        };
        let cap = inner.buf.len();
        if self.len < cap {
            let idx = (self.head + self.len) % cap;
            inner.buf[idx] = Some(obs);
            self.len += 1;
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_undrained.fetch_add(1, Ordering::Release);
            }
        } else {
            let ts = obs_edge_instant(&obs);
            self.first_dropped_instant = Some(self.first_dropped_instant.map_or(ts, |p| p.min(ts)));
            self.dropped = self.dropped.saturating_add(1);
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_dropped.fetch_add(1, Ordering::Release);
            }
        }
    }

    /// Push a pre-transport write refusal, deduplicating repeated identical refusals within one
    /// driver guard call (e.g. tight blocking retry/poll loops) while always recording the first
    /// occurrence and any change in `(kind, mask, outcome)`.
    #[inline]
    pub fn push_dedup_refusal(
        &mut self,
        kind: WriteKind,
        mask: ChannelMask,
        outcome: MotorWriteOutcome,
        obs: ShadowDriverObs,
    ) {
        if !self.enabled {
            return;
        }
        let key = (kind, mask, outcome);
        if self.last_refusal == Some(key) {
            return;
        }
        self.last_refusal = Some(key);
        let Some(ref mut inner) = self.buf else {
            let ts = obs_edge_instant(&obs);
            self.first_dropped_instant = Some(self.first_dropped_instant.map_or(ts, |p| p.min(ts)));
            self.dropped = self.dropped.saturating_add(1);
            return;
        };
        let cap = inner.buf.len();
        if self.len < cap {
            let idx = (self.head + self.len) % cap;
            inner.buf[idx] = Some(obs);
            self.len += 1;
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_undrained.fetch_add(1, Ordering::Release);
            }
        } else {
            let ts = obs_edge_instant(&obs);
            self.first_dropped_instant = Some(self.first_dropped_instant.map_or(ts, |p| p.min(ts)));
            self.dropped = self.dropped.saturating_add(1);
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_dropped.fetch_add(1, Ordering::Release);
            }
        }
    }

    /// Copy up to `out.len()` staged observations from the ring head without treating a short
    /// output slice as loss (PR4a-2 step 2 partial-drain contract).
    ///
    /// - Claims `staging_live_undrained` strictly by `copied`.
    /// - Retains the unconsumed suffix and accumulated push-overflow loss metadata while
    ///   `remaining > 0`.
    /// - Reports `dropped` and its loss boundary strictly once `remaining == 0`.
    #[inline]
    pub fn drain_into(&mut self, out: &mut [Option<ShadowDriverObs>]) -> ShadowStagingDrain {
        let Some(ref mut inner) = self.buf else {
            let dropped = self.dropped;
            self.head = 0;
            self.len = 0;
            self.dropped = 0;
            self.last_refusal = None;
            self.first_dropped_instant = None;
            return ShadowStagingDrain {
                copied: 0,
                remaining: 0,
                dropped,
            };
        };
        let cap = inner.buf.len();
        let prev_len = self.len;
        let count = prev_len.min(out.len()).min(cap);
        for (i, dst) in out.iter_mut().take(count).enumerate() {
            let idx = (self.head + i) % cap;
            *dst = inner.buf[idx].take();
        }
        self.len = prev_len - count;
        self.head = if self.len == 0 {
            0
        } else {
            (self.head + count) % cap
        };
        if count > 0 {
            if let Some(ref ov) = inner.owner_overflow {
                let _ = claim_up_to(&ov.staging_live_undrained, count as u64);
            }
        }
        let dropped = if self.len == 0 {
            let prev_dropped = std::mem::replace(&mut self.dropped, 0);
            let first_lost_ts = self.first_dropped_instant.take();
            self.last_refusal = None;
            if prev_dropped > 0 {
                if let Some(ref ov) = inner.owner_overflow {
                    let _ = claim_up_to(&ov.staging_live_dropped, prev_dropped);
                    if let Some(ts) = first_lost_ts {
                        ov.note_drain_loss_instant(ts);
                    } else {
                        ov.note_drain_loss_unknown_order();
                    }
                }
            }
            prev_dropped
        } else {
            0
        };
        ShadowStagingDrain {
            copied: count,
            remaining: self.len,
            dropped,
        }
    }

    /// Discard all staged observations and accumulated loss metadata in O(1) without walking slots
    /// (N1 cap discard). Returns `(discarded_staged, discarded_already_dropped)`.
    #[inline]
    pub fn discard(&mut self) -> (u64, u64) {
        let undrained = self.len as u64;
        let dropped = self.dropped;
        if let Some(ref inner) = self.buf {
            if let Some(ref ov) = inner.owner_overflow {
                let _ = claim_up_to(&ov.staging_live_undrained, undrained);
                let _ = claim_up_to(&ov.staging_live_dropped, dropped);
            }
        }
        self.head = 0;
        self.len = 0;
        self.dropped = 0;
        self.last_refusal = None;
        self.first_dropped_instant = None;
        (undrained, dropped)
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    #[inline]
    pub fn has_pending_or_dropped(&self) -> bool {
        self.len > 0 || self.dropped > 0
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}
