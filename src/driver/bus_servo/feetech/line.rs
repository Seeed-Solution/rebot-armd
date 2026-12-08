//! Single owner of bounded Feetech transactions on a half-duplex line.

use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::driver::rt_contract::{ReleaseIo, ReleaseIoUsed};
use crate::transport::{BoundedIoError, DriverClock, Transport, TransportError};

use super::line_shapes::{
    validate_tx_packet, ClosureOutcome, EchoMode, ExchangeClosure, LineTxOutcome, QuarantineReason,
    TxRequest, ValidatedExchange, WriteClosure, SHAPE_REUSE_GUARD,
};
use super::line_types::{ExchangeSpec, FenceSources, Tx, TxClass, TxFence, TxRefusal};

const TX_LIMIT: u16 = 3;
const RX_LIMIT: u16 = 64;
const HOLD_RESERVE: Duration = Duration::from_millis(2);
const REPLY_WINDOW: Duration = Duration::from_millis(30);
const TX_WINDOW: Duration = Duration::from_millis(3);
pub(super) const MAX_PACKET: usize = 64;
pub(super) const RX_CAPACITY: usize = 256;
pub(in crate::driver::bus_servo) const LINE_QUARANTINE_HISTORY_CAP: usize = 32;
const _: () = assert!(LINE_QUARANTINE_HISTORY_CAP.is_power_of_two());

pub struct Line<T: Transport> {
    pub(super) transport: T,
    clock: Option<Arc<dyn DriverClock>>,
    pub(super) release: Option<ReleaseIo>,
    pub(super) used: ReleaseIoUsed,
    ordinary_attempts: u16,
    protective_attempted: bool,
    pub(super) staged_cutoff: Option<Instant>,
    hold_owed: bool,
    pub(super) echo_mode: EchoMode,
    strict_byte_gate: bool,
    pending_write_close: bool,
    pub(super) close_deadline: Option<Instant>,
    // A drain before observation expiry cannot establish a missing reply.
    pub(super) empty_probe_started_at: Option<Instant>,
    pub(super) exchange: Option<ExchangeSpec>,
    exchange_seq: u64,
    pub(super) last_retired: Option<ExchangeClosure>,
    pub(super) quarantine_attempt_since: Option<Instant>,
    pub(super) quarantine_quiet_since: Option<Instant>,
    pub(super) quarantine_reason: Option<QuarantineReason>,
    quarantine_history: [(Option<Instant>, u64); LINE_QUARANTINE_HISTORY_CAP],
    quarantine_seq: u64,
    pub(super) last_tx_started_at: Option<Instant>,
    last_len_start: [Option<Instant>; 11],
    last_full_reply_start: [Option<Instant>; super::table::BROADCAST_ID as usize],
    spacing_skips: u64,
    pub(super) wire_end_hi: Instant,
    pub(super) last_rx_at: Instant,
    pub(super) echo: [u8; MAX_PACKET],
    pub(super) echo_len: usize,
    pub(super) echo_matched: usize,
    pub(super) input: [u8; RX_CAPACITY],
    pub(super) input_len: usize,
    pub(super) read_bytes: usize,
    pub(super) read_attempts: u8,
    pub(super) parse_steps: u16,
}

impl<T: Transport> Line<T> {
    pub fn new(transport: T) -> Self {
        let clock = transport.clock();
        let now = clock
            .as_ref()
            .map_or_else(Instant::now, |clock| clock.now());
        Self {
            transport,
            clock,
            release: None,
            used: ReleaseIoUsed {
                rx: 0,
                tx: 0,
                rx_drained: false,
            },
            ordinary_attempts: 0,
            protective_attempted: false,
            staged_cutoff: None,
            hold_owed: false,
            echo_mode: EchoMode::Optional,
            strict_byte_gate: false,
            pending_write_close: false,
            close_deadline: None,
            empty_probe_started_at: None,
            exchange: None,
            exchange_seq: 0,
            last_retired: None,
            quarantine_attempt_since: None,
            quarantine_quiet_since: None,
            quarantine_reason: None,
            quarantine_history: [(None, 0); LINE_QUARANTINE_HISTORY_CAP],
            quarantine_seq: 0,
            last_tx_started_at: None,
            last_len_start: [None; 11],
            last_full_reply_start: [None; super::table::BROADCAST_ID as usize],
            spacing_skips: 0,
            wire_end_hi: now,
            last_rx_at: now,
            echo: [0; MAX_PACKET],
            echo_len: 0,
            echo_matched: 0,
            input: [0; RX_CAPACITY],
            input_len: 0,
            read_bytes: 0,
            read_attempts: 0,
            parse_steps: 0,
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        debug_assert!(self.release.is_none());
        &mut self.transport
    }

    /// True when an executor-managed release is currently active on this line.
    #[inline]
    pub fn is_in_release(&self) -> bool {
        self.release.is_some()
    }

    /// Legacy sending is available outside executor-managed releases.
    pub fn legacy_write_all(&mut self, bytes: &[u8]) -> Result<(), TransportError> {
        if self.release.is_some() {
            return Err(TransportError::WouldBlock);
        }
        self.transport.write_all(bytes)
    }

    pub(super) fn clock_handle(&self) -> Option<Arc<dyn DriverClock>> {
        self.clock.clone()
    }

    pub fn clock_now(&self) -> Instant {
        self.clock
            .as_ref()
            .map_or_else(Instant::now, |clock| clock.now())
    }

    pub fn begin_release(&mut self, mut io: ReleaseIo) {
        io.rx_remaining = io.rx_remaining.min(RX_LIMIT);
        io.tx_remaining = io.tx_remaining.min(TX_LIMIT);
        self.release = Some(io);
        self.staged_cutoff = None;
        self.used = ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: false,
        };
        self.ordinary_attempts = 0;
        self.protective_attempted = false;
        self.read_bytes = 0;
        self.read_attempts = 0;
        self.parse_steps = 0;
    }

    pub fn end_release(&mut self) -> ReleaseIoUsed {
        self.release = None;
        self.staged_cutoff = None;
        self.used
    }

    pub fn usage(&self) -> (u16, u16) {
        (self.used.rx, self.used.tx)
    }

    pub fn tighten(&mut self, rx: u16, tx: u16) {
        if let Some(io) = &mut self.release {
            io.rx_remaining = io.rx_remaining.min(self.used.rx.saturating_add(rx));
            io.tx_remaining = io
                .tx_remaining
                .min(self.ordinary_attempts.saturating_add(tx));
        }
    }

    pub fn tighten_rx(&mut self, rx: u16) {
        self.tighten(rx, u16::MAX);
    }

    pub fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
        self.staged_cutoff = deadline;
    }

    pub fn set_hold_owed(&mut self, owed: bool) {
        self.hold_owed = owed;
    }

    pub fn has_exchange(&self) -> bool {
        self.exchange.is_some()
    }

    pub(super) fn quiet_for(&self, duration: Duration) -> bool {
        self.clock_now().saturating_duration_since(self.wire_end_hi.max(self.last_rx_at))
            >= duration
    }

    pub fn is_quarantined(&self) -> bool {
        self.quarantine_quiet_since.is_some()
    }

    pub fn finish_exchange(&mut self, completed_ok: bool) {
        if let Some(ex) = self.exchange.take() {
            if !completed_ok {
                let now = self.clock_now();
                if ex.explicit_close || self.strict_byte_gate {
                    self.record_retired(&ex, now, QuarantineReason::ExchangeFailed);
                    self.enter_quarantine(ex.started_at, now, QuarantineReason::ExchangeFailed);
                } else {
                    self.quarantine_baseline(now);
                }
            }
        }
    }

    pub(super) fn quarantine_baseline(&mut self, now: Instant) {
        self.exchange = None;
        self.note_baseline_activity(now);
    }

    pub(super) fn note_baseline_activity(&mut self, now: Instant) {
        self.quarantine_quiet_since = Some(now.max(self.wire_end_hi));
    }

    pub(in crate::driver::bus_servo) fn quarantine(&mut self, at: Instant, reason: QuarantineReason) {
        let start = self.exchange.as_ref().map(|e| e.started_at).or(self.last_tx_started_at).unwrap_or(at);
        self.enter_quarantine(start, at, reason);
    }

    pub(super) fn enter_quarantine(&mut self, attempt_start: Instant, at: Instant, reason: QuarantineReason) {
        if let Some(ex) = self.exchange.take() { self.record_retired(&ex, at, reason); }
        self.pending_write_close = false;
        self.close_deadline = None;
        self.empty_probe_started_at = None;
        self.echo_len = 0;
        self.echo_matched = 0;
        self.used.rx_drained = false;
        self.quarantine_attempt_since = Some(self.quarantine_attempt_since.map_or(attempt_start, |p| p.max(attempt_start)));
        let quiet = at.max(self.wire_end_hi);
        self.quarantine_quiet_since = Some(self.quarantine_quiet_since.map_or(quiet, |p| p.max(quiet)));
        if self.quarantine_reason.is_none() || reason == QuarantineReason::Reopened {
            self.quarantine_reason = Some(reason);
        }
        // O(1) fixed-slot circular ring write (power-of-two mask, zero shift/alloc).
        self.quarantine_seq = self.quarantine_seq.saturating_add(1);
        let slot = (self.quarantine_seq.wrapping_sub(1) as usize) & (LINE_QUARANTINE_HISTORY_CAP - 1);
        self.quarantine_history[slot] = (Some(at), self.quarantine_seq);
    }

    /// Pure read-only getter returning `(copied, new_seen_seq, dropped)` for quarantine entries
    /// with monotonic sequence `> seen_seq`, in ascending sequence order.
    pub(in crate::driver::bus_servo) fn copy_quarantines_since(
        &self,
        seen_seq: u64,
        out: &mut [(Option<Instant>, u64)],
    ) -> (usize, u64, u64) {
        let latest = self.quarantine_seq;
        if latest <= seen_seq {
            return (0, seen_seq, 0);
        }
        let oldest_kept = latest.saturating_sub(LINE_QUARANTINE_HISTORY_CAP as u64);
        let dropped = oldest_kept.saturating_sub(seen_seq);
        let start_seq = seen_seq.max(oldest_kept).saturating_add(1);
        let mut copied = 0usize;
        let mut cur_seen = seen_seq.max(oldest_kept);
        for seq in start_seq..=latest {
            if copied >= out.len() {
                break;
            }
            let slot = (seq.wrapping_sub(1) as usize) & (LINE_QUARANTINE_HISTORY_CAP - 1);
            if let (Some(at), stored_seq) = self.quarantine_history[slot] {
                if stored_seq == seq {
                    out[copied] = (Some(at), seq);
                    copied += 1;
                    cur_seen = seq;
                }
            }
        }
        (copied, cur_seen, dropped)
    }

    pub(super) fn note_foreign_activity(&mut self, at: Instant) {
        let anchor = at.max(self.wire_end_hi);
        if self.quarantine_attempt_since.is_none() {
            self.quarantine_attempt_since = Some(at);
            self.quarantine_reason = Some(QuarantineReason::ForeignActivity);
        }
        self.quarantine_quiet_since = Some(self.quarantine_quiet_since.map_or(anchor, |p| p.max(anchor)));
    }

    pub(super) fn active_release_cutoff(&self) -> Option<Instant> {
        self.release.map(|io| self.cutoff(io))
    }

    pub(super) fn cutoff(&self, io: ReleaseIo) -> Instant {
        self.staged_cutoff
            .map_or(io.tx_cutoff, |staged| staged.min(io.tx_cutoff))
    }

    pub fn set_echo_mode(&mut self, mode: EchoMode) { self.echo_mode = mode; }

    /// Sends at most one packet and never reads RX. The next intake owns echo and replies.
    #[allow(clippy::too_many_arguments)]
    pub fn tx_rt(
        &mut self,
        class: TxClass,
        packet: &[u8],
        fence: &TxFence,
        sources: &FenceSources<'_>,
        caller_deadline: Option<Instant>,
        expect_reply: bool,
    ) -> Tx {
        let now = self.clock_now();
        let strict = self.strict_byte_gate;
        let explicit_write_close = strict && !expect_reply && class != TxClass::TorqueOffProtective;
        let close_deadline = self.release.filter(|_| explicit_write_close)
            .map(|io| self.cutoff(io).min(caller_deadline.unwrap_or(io.tx_cutoff)));
        let mut tx_deadline = caller_deadline.map_or(now + TX_WINDOW, |dl| dl.min(now + TX_WINDOW));
        if explicit_write_close && class == TxClass::Motion {
            if let Some(io) = self.release {
                let cutoff = self.cutoff(io);
                if cutoff.saturating_duration_since(now) <= HOLD_RESERVE {
                    return Tx::NotSent(TxRefusal::NoBudget);
                }
                tx_deadline = tx_deadline.min(cutoff - HOLD_RESERVE);
            }
        }
        let req = TxRequest {
            class, expect_reply,
            tx_deadline,
            close_deadline, positive_window: None,
            reply_window: expect_reply.then_some(REPLY_WINDOW),
            min_close_reserve: Duration::ZERO,
        };
        self.submit_tx(req, packet, fence, sources, strict, explicit_write_close, false).tx
    }

    #[allow(clippy::too_many_arguments)]
    fn submit_tx(
        &mut self, req: TxRequest, packet: &[u8], fence: &TxFence, sources: &FenceSources<'_>,
        strict_byte_gate: bool, explicit_close: bool, qualification: bool,
    ) -> LineTxOutcome {
        let protective = req.class == TxClass::TorqueOffProtective;
        let now = self.clock_now();
        let validation = if qualification {
            super::line_shapes::validate_qualification_read(req, packet)
        } else {
            validate_tx_packet(req.class, packet, req.expect_reply, strict_byte_gate)
        };
        let validated = match validation {
            Ok(v) => v,
            Err(refusal) => return not_sent(refusal, now, 0),
        };
        let total = validated.total_wire_bytes;
        self.retire_overdue(now);
        let deadline = match self.admit_tx(req, now, validated.exchange.as_ref(), strict_byte_gate) {
            Ok(deadline) => deadline,
            Err(refusal) => {
                if refusal == TxRefusal::ShapeReuseGuard { self.spacing_skips = self.spacing_skips.saturating_add(1); }
                return not_sent(refusal, now, total);
            }
        };
        if !sources.check(req.class, fence, now, true) { return not_sent(TxRefusal::Fence, now, total); }
        let wire_budget = self.transport.tx_wire_budget(packet.len());
        if deadline.saturating_duration_since(now) < wire_budget
            || req.close_deadline.is_some_and(|cd| cd.saturating_duration_since(now) < wire_budget + req.min_close_reserve)
        {
            return not_sent(TxRefusal::WouldNotFit, now, total);
        }
        self.used.tx += 1;
        if protective { self.protective_attempted = true; } else { self.ordinary_attempts += 1; }
        let started_at = self.clock_now();
        let clock = &self.clock;
        let mut check_fence = || {
            let now = clock.as_ref().map_or_else(Instant::now, |c| c.now());
            sources.check(req.class, fence, now, true)
        };
        let mark_started = |line: &mut Self, ex: Option<&ValidatedExchange>| {
            line.last_tx_started_at = Some(started_at);
            if let Some(ex) = ex {
                if ex.params_len == 8 {
                    for &id in &ex.ids[..usize::from(ex.count)] {
                        line.last_full_reply_start[usize::from(id)] = Some(started_at);
                    }
                } else if let Some(slot) = line.last_len_start.get_mut(usize::from(ex.params_len)) {
                    *slot = Some(started_at);
                }
            }
        };
        match self.transport.write_bounded_fenced(packet, deadline, &mut check_fence) {
            Ok(()) => {
                crate::rt_core::probe::mark!(transport_tx_ok);
                mark_started(self, validated.exchange.as_ref());
                self.record_accepted(req, packet, wire_budget, started_at, deadline, total, validated.exchange, protective, explicit_close, strict_byte_gate)
            }
            Err(BoundedIoError::ShortWrite { .. }) => {
                mark_started(self, validated.exchange.as_ref());
                let at = self.clock_now();
                self.wire_end_hi = at + wire_budget;
                if strict_byte_gate {
                    self.enter_quarantine(started_at, at, QuarantineReason::ShortWrite);
                } else {
                    self.used.rx_drained = false;
                    self.echo_len = 0;
                    self.quarantine_baseline(at);
                }
                LineTxOutcome { tx: Tx::Unproven { at }, started_at, overran_deadline: at > deadline, overran_closure: req.close_deadline.is_some_and(|cd| at > cd), total_wire_bytes: total, exchange_id: 0 }
            }
            Err(BoundedIoError::BudgetExhausted) => not_sent(TxRefusal::WouldNotFit, started_at, total),
            Err(BoundedIoError::Fenced) => not_sent(TxRefusal::Fence, started_at, total),
            Err(error) => not_sent(TxRefusal::Io(error), started_at, total),
        }
    }

    fn admit_tx(&self, req: TxRequest, now: Instant, exchange: Option<&ValidatedExchange>, strict: bool) -> Result<Instant, TxRefusal> {
        let io = self.release.ok_or(TxRefusal::NoBudget)?;
        if !self.transport.supports_bounded_io() { return Err(TxRefusal::Io(BoundedIoError::Unsupported)); }
        let mut deadline = req.tx_deadline;
        if req.class == TxClass::TorqueOffProtective {
            if self.protective_attempted { return Err(TxRefusal::NoBudget); }
        } else {
            if self.ordinary_attempts >= io.tx_remaining { return Err(TxRefusal::NoBudget); }
            // A scheduled Hold needs the authority and pose reads before it can spend its
            // reserved write slot.
            if self.hold_owed
                && matches!(req.class, TxClass::Read | TxClass::Motion | TxClass::AncillaryRead)
            {
                return Err(TxRefusal::HoldOwed);
            }
            if self.is_quarantined() && (strict || req.class != TxClass::TorqueRead) { return Err(TxRefusal::Quarantine); }
            if self.has_exchange() { return Err(TxRefusal::ExchangeOpen); }
            if self.echo_len != 0 { return Err(TxRefusal::EchoPending); }
            if self.input_len != 0 || !self.used.rx_drained
                || (strict && (now < self.wire_end_hi || self.transport.tx_outq_bytes() != Some(0))) {
                return Err(TxRefusal::QueueNotEmpty);
            }
            if self.pending_write_close { return Err(TxRefusal::ExchangeOpen); }
            if let Some(ex) = exchange.filter(|ex| strict && ex.class != TxClass::TorqueRead) {
                let recent = |at: Option<Instant>| {
                    at.is_some_and(|at| now.saturating_duration_since(at) < SHAPE_REUSE_GUARD)
                };
                // A full reply carries the servo ID and payload length. A
                // delayed frame from a disjoint group cannot match this exchange.
                let reuse = if ex.params_len == 8 {
                    ex.ids[..usize::from(ex.count)].iter()
                        .any(|&id| recent(self.last_full_reply_start[usize::from(id)]))
                } else {
                    recent(self.last_len_start.get(usize::from(ex.params_len)).copied().flatten())
                };
                if reuse {
                    return Err(TxRefusal::ShapeReuseGuard);
                }
            }
            let mut cutoff = self.cutoff(io);
            if matches!(req.class, TxClass::Read | TxClass::Motion | TxClass::TorqueRead | TxClass::AuthorityRead | TxClass::PoseRead | TxClass::AncillaryRead) && req.close_deadline.is_none() {
                if cutoff.saturating_duration_since(now) <= HOLD_RESERVE { return Err(TxRefusal::NoBudget); }
                cutoff -= HOLD_RESERVE;
            }
            deadline = deadline.min(cutoff);
        }
        if let Some(cd) = req.close_deadline { deadline = deadline.min(cd); }
        if now >= deadline { return Err(TxRefusal::NoBudget); }
        Ok(deadline)
    }

    #[allow(clippy::too_many_arguments)]
    fn record_accepted(
        &mut self, req: TxRequest, packet: &[u8], wire_budget: Duration, started_at: Instant,
        tx_deadline: Instant, total_wire_bytes: usize, exchange: Option<ValidatedExchange>, protective: bool, explicit_close: bool, strict: bool,
    ) -> LineTxOutcome {
        let at = self.clock_now();
        let closed = self.is_quarantined() || self.has_exchange()
            || (strict && (self.echo_len != 0 || self.pending_write_close)) || self.input_len != 0;
        let (overran_deadline, overran_closure) = (at > tx_deadline, req.close_deadline.is_some_and(|cd| at > cd));
        if !protective { self.last_retired = None; }
        self.pending_write_close = explicit_close && exchange.is_none();
        self.close_deadline = req.close_deadline;
        self.empty_probe_started_at = None;
        self.used.rx_drained = false;
        self.wire_end_hi = at + wire_budget;
        if protective && closed {
            if !strict {
                self.echo[..packet.len()].copy_from_slice(packet);
                self.echo_len = packet.len();
                if !self.is_quarantined() { self.quarantine_baseline(at); }
                return LineTxOutcome { tx: Tx::Unproven { at }, started_at, overran_deadline, overran_closure, total_wire_bytes, exchange_id: 0 };
            }
            self.pending_write_close = false;
            self.close_deadline = None;
            self.echo_len = 0;
            self.echo_matched = 0;
            if !self.is_quarantined() { self.enter_quarantine(started_at, at, QuarantineReason::ForeignActivity); }
            else { self.note_foreign_activity(at); }
            return LineTxOutcome { tx: Tx::Unproven { at }, started_at, overran_deadline, overran_closure, total_wire_bytes, exchange_id: 0 };
        }
        self.echo_matched = 0;
        if !strict || self.echo_mode != EchoMode::Absent {
            self.echo[..packet.len()].copy_from_slice(packet);
            self.echo_len = packet.len();
        } else {
            self.echo_len = 0;
        }
        if req.class == TxClass::Hold { self.set_hold_owed(false); }
        if overran_closure {
            self.enter_quarantine(started_at, at, QuarantineReason::ClosureDeadlineExceeded);
            return LineTxOutcome { tx: Tx::Proven { at }, started_at, overran_deadline: true, overran_closure: true, total_wire_bytes, exchange_id: 0 };
        }
        let exchange_id = exchange.as_ref().map_or(0, |_| {
            self.exchange_seq = self.exchange_seq.saturating_add(1).max(1);
            self.exchange_seq
        });
        self.exchange = exchange.map(|ex| {
            let origin = if strict { started_at } else { at };
            let expires = origin + req.reply_window.unwrap_or(REPLY_WINDOW);
            ExchangeSpec::from_validated(ex, exchange_id, at, origin, req.positive_window.map(|w| origin + w), expires, explicit_close)
        });
        LineTxOutcome { tx: Tx::Proven { at }, started_at, overran_deadline, overran_closure: false, total_wire_bytes, exchange_id }
    }

    pub(super) fn retire_overdue(&mut self, now: Instant) -> bool {
        if self.close_deadline.is_some_and(|deadline| now > deadline) {
            self.quarantine(now, QuarantineReason::ClosureDeadlineExceeded);
            return true;
        }
        false
    }

    pub(super) fn strict_rx(&self) -> bool {
        self.strict_byte_gate || self.pending_write_close || self.quarantine_attempt_since.is_some()
            || self.exchange.as_ref().is_some_and(|ex| ex.explicit_close)
    }

    fn record_retired(&mut self, ex: &ExchangeSpec, at: Instant, reason: QuarantineReason) {
        if ex.explicit_close { self.last_retired = Some(self.closure_from(ex, at, ClosureOutcome::Quarantined(reason))); }
    }

    fn closure_from(&self, ex: &ExchangeSpec, closed_at: Instant, outcome: ClosureOutcome) -> ExchangeClosure {
        ExchangeClosure { outcome, class: Some(ex.class), kind: Some(ex.kind), started_at: Some(ex.started_at), closed_at, targets_mask: ex.targets, timely_mask: ex.timely_replied, late_mask: ex.late_replied, missing_mask: ex.remaining }
    }
}

/// Dormant A1 rate-independent Line API pending A2a/A2b activation.
#[allow(dead_code)]
impl<T: Transport> Line<T> {
    pub fn set_strict_byte_gate(&mut self, strict: bool) { self.strict_byte_gate = strict; }
    pub fn has_pending_echo(&self) -> bool { self.echo_len != 0 }
    #[cfg(any(test, feature = "testing"))]
    pub fn pending_echo_remaining(&self) -> usize { self.echo_len.saturating_sub(self.echo_matched) }
    pub fn spacing_skips(&self) -> u64 { self.spacing_skips }
    pub fn quarantine_reason(&self) -> Option<QuarantineReason> { self.quarantine_reason }
    #[cfg(any(test, feature = "testing"))]
    pub fn mark_reopened(&mut self) { let now = self.clock_now(); self.enter_quarantine(now, now, QuarantineReason::Reopened); }

    pub fn tx_exchange(&mut self, mut req: TxRequest, packet: &[u8], fence: &TxFence, sources: &FenceSources<'_>) -> LineTxOutcome {
        if let Some(io) = self.release.filter(|_| req.class != TxClass::TorqueOffProtective) {
            let stop = self.cutoff(io);
            req.close_deadline = Some(req.close_deadline.map_or(stop, |deadline| deadline.min(stop)));
        }
        self.submit_tx(req, packet, fence, sources, true, true, false)
    }

    /// Qualification reserves the line until explicit closure, while each pump
    /// and the TX syscall still obey their own release cutoffs.
    pub(super) fn tx_qualification_read(
        &mut self,
        req: TxRequest,
        packet: &[u8],
        fence: &TxFence,
        sources: &FenceSources<'_>,
    ) -> LineTxOutcome {
        let tx = self.submit_tx(req, packet, fence, sources, true, true, true);
        if matches!(tx.tx, Tx::Proven { .. }) && !tx.overran_closure {
            if let Some(exchange) = &mut self.exchange {
                exchange.expires_at = self.wire_end_hi + req.reply_window.expect("qualification window");
            }
        }
        tx
    }

    pub(super) fn reply_expires_at(&self) -> Option<Instant> {
        self.exchange.as_ref().map(|exchange| exchange.expires_at)
    }

    fn clean_close_failure(&self, now: Instant, close_deadline: Option<Instant>) -> Option<QuarantineReason> {
        if self.is_quarantined() { Some(self.quarantine_reason.unwrap_or(QuarantineReason::ForeignActivity)) }
        else if close_deadline.is_some_and(|dl| now > dl) { Some(QuarantineReason::ClosureDeadlineExceeded) }
        else if self.echo_len != 0 { Some(QuarantineReason::PartialOrMissingEcho) }
        else if self.input_len != 0 { Some(QuarantineReason::ParserNotAtBoundary) }
        else if !self.used.rx_drained { Some(QuarantineReason::UnprovenDrain) }
        else if self.transport.tx_outq_bytes() != Some(0) { Some(QuarantineReason::TxQueueNotEmpty) }
        else if now < self.wire_end_hi { Some(QuarantineReason::WireNotSettled) }
        else { None }
    }

    pub(super) fn drain_discard_rx_until(&mut self, until: Instant, pause: &mut dyn FnMut(Duration)) {
        let mut scratch = [0u8; 64];
        loop {
            while let Ok(n) = self.transport.try_read_nonblocking(&mut scratch) {
                if n == 0 {
                    break;
                }
                self.last_rx_at = self.clock_now();
            }
            self.input_len = 0;
            self.echo_len = 0;
            self.echo_matched = 0;
            let now = self.clock_now();
            let Some(rem) = until.checked_duration_since(now).filter(|d| !d.is_zero()) else {
                break;
            };
            pause(rem.min(Duration::from_millis(2)));
        }
    }

    pub fn close_exchange(&mut self, close_deadline: Option<Instant>) -> ExchangeClosure {
        let now = self.clock_now();
        if let Some(retired) = self.last_retired.take() { return retired; }
        let Some(ex) = self.exchange.take() else {
            return ExchangeClosure { outcome: ClosureOutcome::NoActiveExchange, class: None, kind: None, started_at: None, closed_at: now, targets_mask: 0, timely_mask: 0, late_mask: 0, missing_mask: 0 };
        };
        let deadline = self.take_close_deadline(close_deadline);
        let truncated = ex.remaining != 0
            && self.empty_probe_started_at.is_none_or(|probe| probe < ex.expires_at);
        let reason = if truncated && deadline.is_some_and(|stop| stop <= ex.expires_at && now <= stop) {
            Some(QuarantineReason::TruncatedWindow)
        } else {
            self.clean_close_failure(now, deadline)
                .or_else(|| truncated.then_some(QuarantineReason::TruncatedWindow))
        };
        let closed_at = self.clock_now();
        let reason = reason.or_else(|| deadline.filter(|&stop| closed_at > stop)
            .map(|_| QuarantineReason::ClosureDeadlineExceeded));
        if let Some(reason) = reason {
            self.enter_quarantine(ex.started_at, closed_at, reason);
            return self.closure_from(&ex, closed_at, ClosureOutcome::Quarantined(reason));
        }
        let outcome = if ex.remaining == 0 {
            if ex.late_replied == 0 { ClosureOutcome::CleanComplete } else { ClosureOutcome::CleanCompleteLate }
        } else if ex.timely_replied != 0 || ex.late_replied != 0 { ClosureOutcome::CleanSubset } else { ClosureOutcome::CleanAllMissing };
        self.closure_from(&ex, closed_at, outcome)
    }

    fn take_close_deadline(&mut self, caller: Option<Instant>) -> Option<Instant> {
        self.close_deadline.take().into_iter().chain(caller).min()
    }

    pub fn close_write(&mut self, close_deadline: Option<Instant>) -> WriteClosure {
        let now = self.clock_now();
        if self.has_exchange() {
            self.quarantine(now, QuarantineReason::ExchangeFailed);
            return WriteClosure::Quarantined(QuarantineReason::ExchangeFailed);
        }
        let deadline = self.take_close_deadline(close_deadline);
        let reason = self.clean_close_failure(now, deadline);
        let closed_at = self.clock_now();
        let reason = reason.or_else(|| deadline.filter(|&stop| closed_at > stop)
            .map(|_| QuarantineReason::ClosureDeadlineExceeded));
        self.pending_write_close = false;
        if let Some(reason) = reason {
            self.enter_quarantine(self.last_tx_started_at.unwrap_or(now), closed_at, reason);
            return WriteClosure::Quarantined(reason);
        }
        WriteClosure::Clean { closed_at }
    }
}

fn not_sent(refusal: TxRefusal, started_at: Instant, total_wire_bytes: usize) -> LineTxOutcome {
    LineTxOutcome { tx: Tx::NotSent(refusal), started_at, overran_deadline: false, overran_closure: false, total_wire_bytes, exchange_id: 0 }
}
