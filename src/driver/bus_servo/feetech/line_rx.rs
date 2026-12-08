//! RX-only intake for the Feetech line, including echo removal and reply attribution.

use std::time::{Duration, Instant};

use crate::transport::{BoundedIoError, Transport};

use super::codec::{parse_response_ref, FeetechRefParseError};
use super::line::{Line, RX_CAPACITY};
use super::line_shapes::{
    EchoMode, ExchangeKind, PumpBudget, QuarantineReason, QUARANTINE_ATTEMPT_GUARD,
    QUARANTINE_QUIET_WINDOW,
};
use super::line_types::{PumpOutcome, RxFrame, RxSinkBuf};
use super::table::BROADCAST_ID;

impl<T: Transport> Line<T> {
    pub fn pump_rt(&mut self, out: &mut RxSinkBuf) -> Result<PumpOutcome, BoundedIoError> {
        self.pump_adapter(out, &mut || true, false)
    }

    /// Stop processing at the first authorization failure in a fenced post-output phase.
    pub fn pump_after_output(
        &mut self,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        self.pump_adapter(out, allow, true)
    }

    fn pump_adapter(
        &mut self,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
        bounded_wait: bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        if let Some(io) = self.release.filter(|_| self.strict_rx()) {
            return self.pump_bounded(
                PumpBudget { max_probes: 8, deadline: self.cutoff(io), allow_bounded_wait: bounded_wait },
                out,
                allow,
            );
        }
        self.pump(out, allow, bounded_wait)
    }

    fn pump(
        &mut self,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
        bounded_wait: bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        let mut result = PumpOutcome::default();
        let Some(io) = self.release else {
            return Ok(result);
        };
        self.used.rx_drained = false;
        let cutoff = self.cutoff(io);
        let wait_cap = (self.clock_now() + Duration::from_micros(3500)).min(cutoff);
        let mut timed_read_expired = false;
        while self.used.rx < io.rx_remaining
            && self.parse_steps < RX_CAPACITY as u16
            && !out.is_full()
        {
            if self.clock_now() >= cutoff || !allow() {
                break;
            }
            let now = self.clock_now();
            if now >= cutoff {
                break;
            }
            if self
                .exchange
                .as_ref()
                .is_some_and(|exchange| !exchange.explicit_close && now >= exchange.expires_at)
            {
                self.finish_exchange(false);
            }
            self.parse_steps += 1;
            if self.consume_rx(now, out, &mut result, false) {
                self.used.rx += 1;
                continue;
            }
            if self.read_attempts >= 8
                || self.read_bytes == RX_CAPACITY
                || self.input_len == RX_CAPACITY
            {
                break;
            }

            let start = self.input_len;
            let end = (start + RX_CAPACITY - self.read_bytes).min(RX_CAPACITY);
            if !allow() || self.clock_now() >= cutoff {
                break;
            }
            self.read_attempts += 1;
            result.probes_used += 1;
            let mut read = self
                .transport
                .try_read_nonblocking(&mut self.input[start..end])
                .inspect_err(|_| self.used.rx += 1)?;
            if read == 0 {
                let wait_until = self
                    .exchange
                    .as_ref()
                    .map_or(self.wire_end_hi, |exchange| exchange.expires_at)
                    .min(wait_cap);
                if !allow() || self.clock_now() >= cutoff {
                    break;
                }
                if bounded_wait
                    && !timed_read_expired
                    && self.read_attempts < 8
                    && self.clock_now() < wait_until
                {
                    self.read_attempts += 1;
                    result.probes_used += 1;
                    match self.transport.read_bounded_fenced(
                        &mut self.input[start..end],
                        wait_until,
                        allow,
                    ) {
                        Ok(0) | Err(BoundedIoError::Unsupported) => {
                            // Only a separate nonblocking probe can establish emptiness.
                            timed_read_expired = true;
                            continue;
                        }
                        Ok(count) => read = count,
                        Err(BoundedIoError::Fenced) => {
                            self.used.rx += 1;
                            result.fenced = true;
                            break;
                        }
                        Err(error) => {
                            self.used.rx += 1;
                            return Err(error);
                        }
                    }
                } else {
                    result.saw_empty = self.observe_baseline_empty();
                    self.used.rx_drained = result.saw_empty;
                    break;
                }
            }
            if read > end - start {
                self.used.rx += 1;
                return Err(BoundedIoError::TransportFault("FEETECH_INVALID_RX_LENGTH"));
            }
            timed_read_expired = false;
            self.last_rx_at = self.clock_now();
            self.input_len += read;
            self.read_bytes += read;
        }
        Ok(result)
    }

    /// Rate-independent bounded RX pump metering every empty, bounded, and final transport probe
    /// against `budget.max_probes` and outer release RX limits without renewal.
    #[allow(dead_code)] // Dormant A1 Line API pending A2a/A2b activation.
    pub fn pump_bounded(&mut self, budget: PumpBudget, out: &mut RxSinkBuf, allow: &mut dyn FnMut() -> bool) -> Result<PumpOutcome, BoundedIoError> {
        self.pump_bounded_inner(budget, out, allow, None, None)
    }

    pub(super) fn pump_bounded_sliced(
        &mut self,
        budget: PumpBudget,
        max_wait_slice: Duration,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        self.pump_bounded_inner(budget, out, allow, None, Some(max_wait_slice))
    }

    pub(super) fn pump_qualification(
        &mut self,
        budget: PumpBudget,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        self.pump_bounded_inner(budget, out, allow, self.reply_expires_at(), None)
    }

    fn pump_bounded_inner(
        &mut self,
        budget: PumpBudget,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
        observation_end: Option<Instant>,
        wait_slice: Option<Duration>,
    ) -> Result<PumpOutcome, BoundedIoError> {
        let mut result = PumpOutcome::default();
        let Some(io) = self.release else { return Ok(result); };
        self.used.rx_drained = false;
        self.empty_probe_started_at = None;
        let release_stop = self.cutoff(io);
        let hard_cutoff = self.close_deadline.map_or(release_stop, |stop| stop.min(release_stop));
        let mut timed_read_expired = false;
        let cutoff = budget.deadline.min(hard_cutoff);
        // Qualification reserves time for the final nonblocking probe in a
        // release whose cutoff clips the observation window.
        let wait_cutoff = if observation_end.is_some() {
            cutoff.checked_sub(Duration::from_micros(200)).unwrap_or(cutoff)
        } else {
            cutoff
        };
        while self.parse_steps < RX_CAPACITY as u16 && !out.is_full() {
            if !allow() { result.fenced = true; break; }
            let now = self.clock_now();
            if self.retire_overdue(now) || now > cutoff { break; }
            if self.exchange.as_ref().is_some_and(|ex| !ex.explicit_close && now >= ex.expires_at) {
                self.finish_exchange(false);
            }
            if self.input_len != 0 {
                // Bytes first seen after qualification expiry cannot prove
                // timing. Leave them for quarantine/drain without attribution.
                if observation_end.is_some_and(|end| now >= end) { break; }
                self.parse_steps += 1;
                if self.consume_rx(now, out, &mut result, true) { continue; }
            }
            let probe_at = self.clock_now();
            let observation_ended = self.exchange.as_ref().is_some_and(|ex| probe_at >= ex.expires_at);
            if probe_at >= hard_cutoff || probe_at > cutoff
                || (probe_at == cutoff && !timed_read_expired && !observation_ended)
            {
                break;
            }
            if result.probes_used >= budget.max_probes || self.used.rx >= io.rx_remaining || self.read_bytes >= RX_CAPACITY || self.input_len >= RX_CAPACITY {
                result.budget_exhausted = true;
                break;
            }
            let (start, end) = (self.input_len, (self.input_len + RX_CAPACITY - self.read_bytes).min(RX_CAPACITY));
            result.probes_used += 1;
            self.used.rx += 1;
            let mut read = match self.transport.try_read_nonblocking(&mut self.input[start..end]) {
                Ok(count) => count,
                Err(error) => return self.fail_bounded_rx(error),
            };
            if read == 0 {
                let now_after = self.clock_now();
                let needs_wait = self.echo_len != 0 || self.exchange.as_ref().is_some_and(|e| e.remaining != 0) || self.input_len != 0 || now_after < self.wire_end_hi;
                let wait_until = match &self.exchange {
                    Some(e) if e.remaining != 0 => e.expires_at.min(wait_cutoff),
                    _ if self.echo_len != 0 => wait_cutoff,
                    _ => self.wire_end_hi.min(wait_cutoff),
                };
                let slice_clamped = wait_slice.is_some_and(|slice| now_after + slice < wait_until);
                let wait_until = wait_slice.map_or(wait_until, |slice| wait_until.min(now_after + slice));
                if !allow() { result.fenced = true; break; }
                if self.clock_now() > cutoff {
                    self.quarantine(self.clock_now(), QuarantineReason::ClosureDeadlineExceeded);
                    break;
                }
                if budget.allow_bounded_wait && needs_wait && !timed_read_expired && self.clock_now() < wait_until {
                    if result.probes_used >= budget.max_probes || self.used.rx >= io.rx_remaining {
                        result.budget_exhausted = true;
                        break;
                    }
                    result.probes_used += 1;
                    self.used.rx += 1;
                    match self.transport.read_bounded_fenced(&mut self.input[start..end], wait_until, allow) {
                        Ok(0) => {
                            let now = self.clock_now();
                            if now > cutoff {
                                self.quarantine(now, QuarantineReason::ClosureDeadlineExceeded);
                                break;
                            }
                            if slice_clamped {
                                break;
                            }
                            timed_read_expired = true;
                            continue;
                        }
                        Err(BoundedIoError::Unsupported) => {
                            let now = self.clock_now();
                            if now > cutoff {
                                self.quarantine(now, QuarantineReason::ClosureDeadlineExceeded);
                                break;
                            }
                            timed_read_expired = true;
                            continue;
                        }
                        Ok(count) => read = count,
                        Err(BoundedIoError::Fenced) => { result.fenced = true; break; }
                        Err(error) => return self.fail_bounded_rx(error),
                    }
                } else {
                    result.saw_empty = self.observe_empty(cutoff);
                    self.used.rx_drained = result.saw_empty;
                    if result.saw_empty { self.empty_probe_started_at = Some(probe_at); }
                    break;
                }
            }
            if read > end - start {
                return self.fail_bounded_rx(BoundedIoError::TransportFault("FEETECH_INVALID_RX_LENGTH"));
            }
            timed_read_expired = false;
            let rx_now = self.clock_now();
            self.last_rx_at = rx_now;
            self.input_len += read;
            self.read_bytes += read;
            if observation_end.is_some_and(|end| rx_now >= end) { break; }
            if rx_now > cutoff {
                // Preserve negative evidence from bytes already returned within the
                // attribution window. Every frame recovered here is late.
                if let Some(ex) = self.exchange.as_mut().filter(|ex| observation_end.is_none() && rx_now < ex.expires_at) {
                    ex.positive_cutoff = Some(ex.positive_cutoff.map_or(cutoff, |at| at.min(cutoff)));
                    while self.exchange.is_some() && self.input_len != 0
                        && self.parse_steps < RX_CAPACITY as u16 && !out.is_full()
                    {
                        self.parse_steps += 1;
                        if !self.consume_rx(rx_now, out, &mut result, true) { break; }
                    }
                }
                self.quarantine(rx_now, QuarantineReason::ClosureDeadlineExceeded);
                break;
            }
            if self.is_quarantined() && self.exchange.is_none() { self.note_foreign_activity(rx_now); }
        }
        Ok(result)
    }

    fn fail_bounded_rx(&mut self, error: BoundedIoError) -> Result<PumpOutcome, BoundedIoError> {
        self.quarantine(self.clock_now(), QuarantineReason::RxFault);
        Err(error)
    }

    fn observe_baseline_empty(&mut self) -> bool {
        let now = self.clock_now();
        if self.input_len != 0 && self.exchange.is_none() && now >= self.wire_end_hi {
            self.quarantine_baseline(now);
        }
        if self.input_len != 0 || now < self.wire_end_hi {
            return false;
        }
        self.echo_len = 0;
        if self.quarantine_quiet_since.is_some_and(|since| {
            now.saturating_duration_since(since) >= QUARANTINE_QUIET_WINDOW
        }) && self.transport.tx_outq_bytes() == Some(0)
        {
            self.quarantine_quiet_since = None;
            self.quarantine_reason = None;
        }
        true
    }

    fn observe_empty(&mut self, cutoff: Instant) -> bool {
        let now = self.clock_now();
        if self.input_len != 0 && self.exchange.is_none() && now >= self.wire_end_hi {
            self.quarantine(now, QuarantineReason::ParserNotAtBoundary);
        }
        if self.input_len != 0 || now < self.wire_end_hi { return false; }
        if self.echo_len != 0 {
            if self.echo_mode == EchoMode::Required || self.echo_matched != 0 { return false; }
            self.echo_len = 0; self.echo_matched = 0;
        }
        let outq = self.transport.tx_outq_bytes();
        let now = self.clock_now();
        if now > cutoff {
            self.quarantine(now, QuarantineReason::ClosureDeadlineExceeded);
            return false;
        }
        if outq != Some(0) { return false; }
        if let Some(q) = self.quarantine_quiet_since {
            if self.quarantine_attempt_since.is_none_or(|a| now.saturating_duration_since(a) >= QUARANTINE_ATTEMPT_GUARD)
                && now.saturating_duration_since(q) >= QUARANTINE_QUIET_WINDOW {
                self.quarantine_attempt_since = None; self.quarantine_quiet_since = None; self.quarantine_reason = None;
            }
        }
        true
    }

    fn consume_rx(&mut self, now: Instant, out: &mut RxSinkBuf, result: &mut PumpOutcome, strict_mode: bool) -> bool {
        if self.input_len == 0 {
            return false;
        }
        if self.echo_len != 0 && !strict_mode {
            let len = self.echo_len.min(self.input_len);
            if self.input[..len] == self.echo[..len] {
                if len < self.echo_len && (!self.is_quarantined() || now < self.wire_end_hi) {
                    return false;
                }
                self.echo_len = 0;
                self.consume_prefix(len);
                return true;
            }
            self.echo_len = 0;
        } else if self.echo_len != 0 {
            let cmp = (self.echo_len - self.echo_matched).min(self.input_len);
            if self.input[..cmp] == self.echo[self.echo_matched..self.echo_matched + cmp] {
                self.consume_prefix(cmp);
                self.echo_matched += cmp;
                if self.echo_matched == self.echo_len {
                    self.echo_len = 0;
                    self.echo_matched = 0;
                    result.echo_complete = true;
                }
                return true;
            }
            if self.echo_mode == EchoMode::Optional && self.echo_matched == 0 {
                self.echo_len = 0;
                self.echo_matched = 0;
            } else {
                self.consume_prefix(1);
                self.quarantine(now, QuarantineReason::EchoMismatch);
                result.saw_surplus = true;
                return true;
            }
        }

        let input = &self.input[..self.input_len];
        if input[0] != 0xff || input.get(1).is_some_and(|byte| *byte != 0xff) {
            self.consume_prefix(1);
            self.quarantine_rx(now, QuarantineReason::ForeignActivity, strict_mode);
            result.saw_surplus = true;
            return true;
        }
        let (packet, consumed) = match parse_response_ref(input) {
            Ok(parsed) => parsed,
            Err(FeetechRefParseError::Incomplete) if !self.is_quarantined() || now < self.wire_end_hi => return false,
            Err(_) => {
                self.consume_prefix(1);
                self.quarantine_rx(now, QuarantineReason::ForeignActivity, strict_mode);
                result.saw_surplus = true;
                return true;
            }
        };
        let mut frame = RxFrame::empty(now);
        frame.id = packet.id;
        frame.error = packet.error;
        frame.params_len = packet.params.len() as u8;
        let len = packet.params.len().min(frame.params.len());
        frame.params[..len].copy_from_slice(&packet.params[..len]);
        self.consume_prefix(consumed);
        if !strict_mode && self.is_stale_torque_reply(&frame) {
            // Valid frames of another shape cannot satisfy the sequence. Record
            // foreign activity for position attribution while leaving this read open.
            self.note_baseline_activity(now);
            return true;
        }
        if !self.attribute(&mut frame, now, result) {
            frame.surplus = true;
            self.quarantine_rx(now, QuarantineReason::SurplusOrUnexpectedFrame, strict_mode);
            result.saw_surplus = true;
        }
        let _ = out.push(frame);
        true
    }

    fn quarantine_rx(&mut self, now: Instant, reason: QuarantineReason, strict: bool) {
        if strict {
            self.quarantine(now, reason);
        } else {
            self.quarantine_baseline(now);
        }
    }

    fn is_stale_torque_reply(&self, frame: &RxFrame) -> bool {
        self.exchange.as_ref().is_some_and(|exchange| {
            exchange.kind == ExchangeKind::TorqueRead
                && frame.id < BROADCAST_ID
                && (3..=10).contains(&frame.params_len)
                && (frame.params_len != exchange.params_len
                    || !exchange
                        .ids
                        .iter()
                        .take(usize::from(exchange.count))
                        .enumerate()
                        .any(|(index, &id)| frame.id == id && exchange.targets & (1 << index) != 0))
        })
    }

    fn attribute(&mut self, frame: &mut RxFrame, now: Instant, result: &mut PumpOutcome) -> bool {
        let Some(exchange) = self.exchange.as_mut() else {
            return false;
        };
        if (exchange.explicit_close
            && (now < exchange.tx_complete_at
                || now.saturating_duration_since(exchange.started_at)
                    > super::qualification::REPLY_LIFETIME))
            || now >= exchange.expires_at
            || frame.params_len != exchange.params_len
        {
            return false;
        }
        let Some(index) = exchange
            .ids
            .iter()
            .take(usize::from(exchange.count))
            .enumerate()
            .position(|(index, &id)| id == frame.id && exchange.remaining & (1 << index) != 0)
        else {
            return false;
        };
        let bit = 1u8 << index;
        exchange.remaining &= !bit;
        let late = exchange.positive_cutoff.is_some_and(|cut| now >= cut);
        if late { exchange.late_replied |= bit; } else { exchange.timely_replied |= bit; }
        frame.attributed = true;
        frame.late = late;
        frame.tx_class = Some(exchange.class);
        frame.exchange_kind = Some(exchange.kind);
        frame.request_params_len = exchange.params_len;
        frame.target_index = Some(index as u8);
        frame.req_started_at = Some(exchange.started_at);
        frame.exchange_id = exchange.exchange_id;
        frame.request_register = exchange.register;
        if exchange.remaining == 0 {
            result.exchange_complete = true;
            if !exchange.explicit_close {
                self.exchange = None;
            }
        }
        true
    }

    fn consume_prefix(&mut self, len: usize) {
        self.input.copy_within(len..self.input_len, 0);
        self.input_len -= len;
    }
}
