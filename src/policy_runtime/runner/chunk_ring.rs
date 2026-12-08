use std::time::{Duration, Instant};

use super::super::vision::DetectorTargetIdentity;
use super::super::PolicyError;
use super::commit_gate::{InferenceTicket, TicketVerificationContext, TicketViolation};
use super::types::PolicyMode;

/// Fixed-size provenance metadata for the observation that produced an inferred action chunk.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChunkSource {
    /// Monotonic instant when the joint observation was sampled.
    pub joint_captured_at: Instant,
    /// Driver-reported joint feedback age (ms) at `joint_captured_at`, when available.
    pub joint_base_age_ms: Option<u64>,
    /// Monotonic instant when the detector vision frame was captured, if any.
    pub vision_captured_at: Option<Instant>,
    /// Detector vision model generation locked at inference time, if any.
    pub vision_generation: Option<u64>,
    /// Fixed-size identity of the detector target this chunk was computed for, if any.
    pub vision_target: Option<DetectorTargetIdentity>,
    /// Video-embedding inference ticket captured for this chunk, if any.
    pub embedding_ticket: Option<InferenceTicket>,
    /// Monotonic sequence id assigned when this chunk was pushed into `ChunkRing`.
    pub infer_seq: u64,
}

impl ChunkSource {
    pub fn from_joint(joint_captured_at: Instant, joint_base_age_ms: Option<u64>) -> Self {
        Self {
            joint_captured_at,
            joint_base_age_ms,
            vision_captured_at: None,
            vision_generation: None,
            vision_target: None,
            embedding_ticket: None,
            infer_seq: 0,
        }
    }

    pub fn joint_age_ms(&self, now: Instant) -> u64 {
        let elapsed = now
            .saturating_duration_since(self.joint_captured_at)
            .as_millis()
            .min(u64::MAX as u128) as u64;
        self.joint_base_age_ms.unwrap_or(0).saturating_add(elapsed)
    }

    /// Exact monotonic deadline at which this source's joint observation exceeds `limit_ms`
    /// (`now > deadline` is stale). Preserves sub-millisecond precision without floor loss.
    pub fn joint_deadline(&self, limit_ms: u64) -> Option<Instant> {
        let base = self.joint_base_age_ms.unwrap_or(0);
        if base > limit_ms {
            return None;
        }
        self.joint_captured_at
            .checked_add(Duration::from_millis(limit_ms - base))
    }

    pub fn vision_age_ms(&self, now: Instant) -> Option<u64> {
        self.vision_captured_at.map(|t| {
            now.saturating_duration_since(t)
                .as_millis()
                .min(u64::MAX as u128) as u64
        })
    }

    /// Exact monotonic deadline at which this source's detector frame exceeds `limit_ms`
    /// (`now > deadline` is stale). Preserves sub-millisecond precision without floor loss.
    pub fn vision_deadline(&self, limit_ms: u64) -> Option<Instant> {
        self.vision_captured_at
            .and_then(|t| t.checked_add(Duration::from_millis(limit_ms)))
    }
}

/// Execution-state snapshot used to clear the action-chunk ring on stop/E-stop,
/// fault, lease change/revocation, epoch change, or shadow↔live mode switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChunkRunContext {
    pub mode: PolicyMode,
    pub epoch_id: u64,
    pub lease_generation: Option<u64>,
    pub active_ok: bool,
}

/// Freshness and ticket-validity bounds enforced against cached chunk provenance before
/// executing a cached action.
#[derive(Debug, Clone)]
pub struct ChunkFreshnessLimits {
    pub now: Instant,
    pub max_source_joint_age_ms: u64,
    pub max_source_vision_age_ms: Option<u64>,
    pub horizon_ms: u64,
    pub vision_generation: Option<u64>,
    pub vision_target: Option<DetectorTargetIdentity>,
    pub live_ticket_ctx: Option<TicketVerificationContext>,
}

/// Parameters for the single [`PreparedPolicy::commit_gate`] check immediately before servo submission.
#[derive(Debug, Clone)]
pub struct CommitGateParams {
    pub max_fresh_joint_age_ms: u64,
    pub max_cached_joint_age_ms: u64,
    pub max_fresh_vision_age_ms: Option<u64>,
    pub max_cached_vision_age_ms: Option<u64>,
    pub horizon_ms: u64,
    pub vision_generation: Option<u64>,
    pub vision_target: Option<DetectorTargetIdentity>,
    pub live_ticket_ctx: Option<TicketVerificationContext>,
    /// Optional synthetic `armd_ms` clock override for tests (`None` evaluates embedding
    /// deadlines directly against `monotonic_ms_at(now)` from the gate's own clock read).
    pub embedding_clock_override_ms: Option<u64>,
}

/// Decision returned by [`PreparedPolicy::commit_gate`].
#[derive(Debug, Clone, PartialEq)]
pub enum CommitGateDecision {
    Submit {
        target: Vec<f32>,
        commit_period: u64,
    },
    Skip {
        commit_period: u64,
    },
}

/// Preallocated circular buffer of future action-chunk slots and fixed-storage provenance.
///
/// Allocates `chunk_size` slots × up to `chunk_size` overlapping predictions × `action_dim`
/// floats (plus fixed-size provenance tables) once in [`ChunkRing::new`]
/// (`PreparedPolicy::from_backend`). No heap allocations occur while pushing chunks,
/// pruning stale/invalidated provenance, discarding skipped periods, or popping actions.
pub(super) struct ChunkRing {
    chunk_size: usize,
    pub(super) max_preds: usize,
    action_dim: usize,
    head: usize,
    len: usize,
    /// Control period index corresponding to logical offset 0 when `len > 0`.
    front_period: Option<u64>,
    /// Monotonic sequence number assigned to each pushed chunk.
    next_infer_seq: u64,
    /// Number of valid predictions stored in each physical slot (`len == chunk_size`, or 0 when `chunk_size <= 1`).
    counts: Vec<usize>,
    /// Flat storage laid out as `[physical_slot][pred_idx][dim]`.
    data: Vec<f32>,
    /// Fixed-capacity ring of source metadata for at most `max_preds` concurrently active chunks.
    sources: Vec<Option<ChunkSource>>,
    next_source_slot: usize,
    /// Parallel index into `sources` laid out as `[physical_slot][pred_idx]`.
    source_ids: Vec<usize>,
}

impl ChunkRing {
    pub(super) fn new(chunk_size: usize, action_dim: usize, temporal_ensemble: bool) -> Self {
        if chunk_size <= 1 {
            return Self {
                chunk_size,
                max_preds: 0,
                action_dim,
                head: 0,
                len: 0,
                front_period: None,
                next_infer_seq: 1,
                counts: Vec::new(),
                data: Vec::new(),
                sources: Vec::new(),
                next_source_slot: 0,
                source_ids: Vec::new(),
            };
        }
        let max_preds = if temporal_ensemble { chunk_size } else { 1 };
        Self {
            chunk_size,
            max_preds,
            action_dim,
            head: 0,
            len: 0,
            front_period: None,
            next_infer_seq: 1,
            counts: vec![0; chunk_size],
            data: vec![0.0; chunk_size * max_preds * action_dim],
            sources: vec![None; max_preds],
            next_source_slot: 0,
            source_ids: vec![0; chunk_size * max_preds],
        }
    }

    #[inline]
    pub(super) fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub(super) fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub(super) fn front_period(&self) -> Option<u64> {
        (self.len > 0).then_some(self.front_period).flatten()
    }

    #[inline]
    fn phys_slot(&self, logical_offset: usize) -> usize {
        debug_assert!(logical_offset < self.chunk_size);
        (self.head + logical_offset) % self.chunk_size
    }

    #[inline]
    fn pred_slot(&self, phys: usize, pred_idx: usize) -> usize {
        phys * self.max_preds + pred_idx
    }

    #[inline]
    fn pred_offset(&self, phys: usize, pred_idx: usize) -> usize {
        self.pred_slot(phys, pred_idx) * self.action_dim
    }

    pub(super) fn clear(&mut self) {
        for offset in 0..self.len {
            let phys = self.phys_slot(offset);
            self.counts[phys] = 0;
        }
        self.sources.fill(None);
        self.head = 0;
        self.len = 0;
        self.front_period = None;
        self.next_source_slot = 0;
    }

    pub(super) fn discard_front(&mut self, count: usize) {
        let drop_n = count.min(self.len);
        for _ in 0..drop_n {
            self.counts[self.head] = 0;
            self.head = (self.head + 1) % self.chunk_size;
            self.len -= 1;
        }
        if self.len == 0 {
            self.front_period = None;
        } else if let Some(fp) = self.front_period {
            self.front_period = Some(fp.saturating_add(drop_n as u64));
        }
    }

    pub(super) fn advance_to_period(&mut self, target_period: u64) {
        if let Some(fp) = self.front_period() {
            if target_period > fp {
                let drop_n = (target_period - fp).min(usize::MAX as u64) as usize;
                self.discard_front(drop_n);
            }
        }
    }

    /// Enforce source provenance invalidation and freshness limits across cached predictions.
    ///
    /// - Any hard invalidation (revoked/mismatched embedding ticket identity or invalidation
    ///   generation, detector model-generation mismatch, or detector target lost/replaced)
    ///   clears the entire ring immediately.
    /// - Any prediction whose source observation exceeded `max_source_joint_age_ms`,
    ///   `max_source_vision_age_ms`, or its embedding window horizon is dropped in place;
    ///   if the front slot loses all predictions, the whole ring is cleared to force a replan.
    pub(super) fn prune_invalid_or_stale(&mut self, limits: &ChunkFreshnessLimits) -> bool {
        if self.len == 0 {
            return false;
        }
        // Pass 1: hard invalidation clears the entire ring.
        for offset in 0..self.len {
            let phys = self.phys_slot(offset);
            let count = self.counts[phys];
            for pred_idx in 0..count {
                let src_id = self.source_ids[self.pred_slot(phys, pred_idx)];
                let Some(src) = self.sources[src_id] else {
                    self.clear();
                    return true;
                };
                if limits.vision_generation.is_some()
                    && src.vision_generation != limits.vision_generation
                {
                    self.clear();
                    return true;
                }
                if let Some(ref cur_target) = limits.vision_target {
                    if !src.vision_target.is_some_and(|s| s.matches(cur_target)) {
                        self.clear();
                        return true;
                    }
                }
                if let (Some(ticket), Some(live_ctx)) =
                    (src.embedding_ticket, limits.live_ticket_ctx.as_ref())
                {
                    if let Err(v) = ticket.verify_identity_and_horizon(live_ctx, limits.horizon_ms)
                    {
                        if !matches!(
                            v,
                            TicketViolation::WindowNewestExpired { .. }
                                | TicketViolation::WindowOldestExpired { .. }
                        ) {
                            self.clear();
                            return true;
                        }
                    }
                }
            }
        }

        // Pass 2: drop predictions whose source observation age exceeded the freshness limit.
        let dim = self.action_dim;
        let mut dropped_any = false;
        for offset in 0..self.len {
            let phys = self.phys_slot(offset);
            let count = self.counts[phys];
            let mut write_idx = 0usize;
            for read_idx in 0..count {
                let src_id = self.source_ids[self.pred_slot(phys, read_idx)];
                let fresh = self.sources[src_id].is_some_and(|src| {
                    if src
                        .joint_deadline(limits.max_source_joint_age_ms)
                        .is_none_or(|dl| limits.now > dl)
                    {
                        return false;
                    }
                    if let Some(max_v) = limits.max_source_vision_age_ms {
                        if src.vision_captured_at.is_some()
                            && src
                                .vision_deadline(max_v)
                                .is_none_or(|dl| limits.now > dl)
                        {
                            return false;
                        }
                    }
                    if let (Some(ticket), Some(live_ctx)) =
                        (src.embedding_ticket, limits.live_ticket_ctx.as_ref())
                    {
                        if ticket
                            .verify_identity_and_horizon(live_ctx, limits.horizon_ms)
                            .is_err()
                        {
                            return false;
                        }
                    }
                    true
                });
                if fresh {
                    if write_idx != read_idx {
                        let src_off = self.pred_offset(phys, read_idx);
                        let dst_off = self.pred_offset(phys, write_idx);
                        self.data.copy_within(src_off..src_off + dim, dst_off);
                        let dst_slot = self.pred_slot(phys, write_idx);
                        self.source_ids[dst_slot] = src_id;
                    }
                    write_idx += 1;
                } else {
                    dropped_any = true;
                }
            }
            self.counts[phys] = write_idx;
        }

        if self.counts[self.head] == 0 {
            self.clear();
            return true;
        }
        while self.len > 0 && self.counts[self.phys_slot(self.len - 1)] == 0 {
            self.len -= 1;
        }
        dropped_any
    }

    pub(super) fn push_chunk(
        &mut self,
        flat_chunk: &[f32],
        chunk_start_period: Option<u64>,
        mut source: ChunkSource,
        clear_existing: bool,
    ) -> u64 {
        debug_assert_eq!(flat_chunk.len(), self.chunk_size * self.action_dim);
        let seq = self.next_infer_seq;
        self.next_infer_seq = self.next_infer_seq.wrapping_add(1).max(1);
        source.infer_seq = seq;
        if clear_existing || self.len == 0 {
            self.clear();
            self.front_period = chunk_start_period;
        } else if let Some(target_p) = chunk_start_period {
            self.advance_to_period(target_p);
            if self.len > 0 && self.front_period != Some(target_p) {
                self.clear();
            }
            if self.len == 0 {
                self.front_period = Some(target_p);
            }
        }
        let src_slot = self.next_source_slot;
        self.sources[src_slot] = Some(source);
        self.next_source_slot = (self.next_source_slot + 1) % self.max_preds;
        for offset in 0..self.chunk_size {
            let phys = self.phys_slot(offset);
            if offset >= self.len {
                self.counts[phys] = 0;
            }
            let pred_idx = self.counts[phys];
            debug_assert!(pred_idx < self.max_preds);
            if pred_idx < self.max_preds {
                let dst_off = self.pred_offset(phys, pred_idx);
                let src_off = offset * self.action_dim;
                self.data[dst_off..dst_off + self.action_dim]
                    .copy_from_slice(&flat_chunk[src_off..src_off + self.action_dim]);
                let p_slot = self.pred_slot(phys, pred_idx);
                self.source_ids[p_slot] = src_slot;
                self.counts[phys] = pred_idx + 1;
            }
        }
        self.len = self.chunk_size;
        seq
    }

    pub(super) fn collect_front_sources(&self, temporal_ensemble_k: Option<f32>, out: &mut Vec<ChunkSource>) {
        out.clear();
        if self.len == 0 {
            return;
        }
        let phys = self.head;
        let count = self.counts[phys];
        if count == 0 {
            return;
        }
        if temporal_ensemble_k.is_some() && count > 1 {
            for age_idx in 0..count {
                let src_id = self.source_ids[self.pred_slot(phys, age_idx)];
                if let Some(src) = self.sources[src_id] {
                    out.push(src);
                }
            }
        } else {
            let src_id = self.source_ids[self.pred_slot(phys, count - 1)];
            if let Some(src) = self.sources[src_id] {
                out.push(src);
            }
        }
    }

    pub(super) fn peek_front_into(
        &self,
        temporal_ensemble_k: Option<f32>,
        out: &mut [f32],
        used_sources: &mut Vec<ChunkSource>,
    ) -> Result<(), PolicyError> {
        used_sources.clear();
        if self.len == 0 {
            return Err(PolicyError::InferenceFailed(
                "action chunk buffer unexpectedly empty".into(),
            ));
        }
        let phys = self.head;
        let count = self.counts[phys];
        if count == 0 {
            return Err(PolicyError::InferenceFailed(
                "action chunk slot unexpectedly empty".into(),
            ));
        }
        let dim = self.action_dim;
        debug_assert_eq!(out.len(), dim);
        if let Some(k) = temporal_ensemble_k.filter(|_| count > 1) {
            out.fill(0.0);
            let mut w_sum = 0.0f32;
            for age_idx in 0..count {
                let w = (-k * (age_idx as f32)).exp();
                w_sum += w;
                let off = self.pred_offset(phys, age_idx);
                let pred = &self.data[off..off + dim];
                for (dst, &src) in out.iter_mut().zip(pred.iter()) {
                    *dst += w * src;
                }
                let src_id = self.source_ids[self.pred_slot(phys, age_idx)];
                if let Some(src) = self.sources[src_id] {
                    used_sources.push(src);
                }
            }
            if w_sum > 0.0 {
                for v in out.iter_mut() {
                    *v /= w_sum;
                }
            }
        } else {
            let last_idx = count - 1;
            let off = self.pred_offset(phys, last_idx);
            out.copy_from_slice(&self.data[off..off + dim]);
            let src_id = self.source_ids[self.pred_slot(phys, last_idx)];
            if let Some(src) = self.sources[src_id] {
                used_sources.push(src);
            }
        }
        Ok(())
    }

    pub(super) fn consume_front(&mut self) {
        self.discard_front(1);
    }

    pub(super) fn pop_front_into(
        &mut self,
        temporal_ensemble_k: Option<f32>,
        out: &mut [f32],
        used_sources: &mut Vec<ChunkSource>,
    ) -> Result<(), PolicyError> {
        self.peek_front_into(temporal_ensemble_k, out, used_sources)?;
        self.consume_front();
        Ok(())
    }

    #[cfg(test)]
    pub(super) fn storage_snapshot(&self) -> (usize, usize, usize, usize, usize, usize, usize, usize) {
        (
            self.counts.capacity(),
            self.counts.as_ptr() as usize,
            self.data.capacity(),
            self.data.as_ptr() as usize,
            self.sources.capacity(),
            self.sources.as_ptr() as usize,
            self.source_ids.capacity(),
            self.source_ids.as_ptr() as usize,
        )
    }
}
