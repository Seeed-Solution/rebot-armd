//! Shared types for the Feetech half-duplex line.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use crate::rt_core::urgent::{EstopGate, EstopState};
use crate::transport::BoundedIoError;

use super::line_shapes::{ExchangeKind, ValidatedExchange};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TxClass {
    /// Read / status / ping query (`SYNC_READ`, `READ`, `PING`).
    Read = 1,
    /// Normal trajectory motion target (`SYNC_WRITE` goal positions).
    Motion = 2,
    /// Safety measured-position hold (`SYNC_WRITE` goal positions).
    Hold = 3,
    /// Explicit torque enable or the goal write that implicitly enables torque.
    TorqueOn = 4,
    /// User / operational / fault-clear torque disable (`DisableRequested`).
    TorqueOffRequested = 5,
    /// Protective torque disable (`Thermal` / `ProcessExit` / panic).
    TorqueOffProtective = 6,
    /// Length-sequenced torque-register confirmation (SYNC_READ 0x28).
    TorqueRead = 7,
    /// Ordinary single-byte torque authority check (`SYNC_READ 0x28/1`).
    AuthorityRead = 8,
    /// Ordinary two-byte position/status read (`SYNC_READ 0x38/2`).
    PoseRead = 9,
    /// Ancillary 8-byte telemetry / grouped pose read (`SYNC_READ 0x38/8`).
    AncillaryRead = 10,
    /// Process-exit torque disable with rest, normal release metering and live stop fencing.
    TorqueOffShutdownRest = 11,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxRefusal {
    Quarantine,
    ExchangeOpen,
    EchoPending,
    QueueNotEmpty,
    ShapeReuseGuard,
    ByteCeilingExceeded { bytes: usize, ceiling: usize },
    InvalidShape(&'static str),
    NoBudget,
    Fence,
    HoldOwed,
    WouldNotFit,
    Io(BoundedIoError),
}

/// Result of a single gated transmission attempt through [`super::line::Line::tx_rt`].
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// The complete packet was accepted by the host. No servo state is implied.
    Proven { at: Instant },
    /// A partial transfer or a protective write on a closed line. Servo state remains unconfirmed.
    Unproven { at: Instant },
    /// No bytes were accepted for this packet.
    NotSent(TxRefusal),
}

/// Per-call safety/authority fence evaluated inside [`super::line::Line::tx_rt`] right before the write syscall.
#[derive(Debug, Clone, Copy, Default)]
pub struct TxFence {
    pub expected_stop_stamp: Option<(u64, u64)>,
    pub check_estop_pending: bool,
    pub check_aborted: bool,
    pub expected_lease_gen: Option<u64>,
    pub authority_deadline: Option<Instant>,
}

impl TxFence {
    pub const NONE: Self = Self {
        expected_stop_stamp: None,
        check_estop_pending: false,
        check_aborted: false,
        expected_lease_gen: None,
        authority_deadline: None,
    };

    pub fn motion_or_enable(
        stop_stamp: Option<(u64, u64)>,
        expected_lease_gen: Option<u64>,
        authority_deadline: Option<Instant>,
    ) -> Self {
        Self {
            expected_stop_stamp: stop_stamp,
            check_estop_pending: true,
            check_aborted: true,
            expected_lease_gen,
            authority_deadline,
        }
    }
}

/// Live atomic fence sources sampled immediately before the write syscall (zero allocation).
#[derive(Clone, Copy, Default)]
pub struct FenceSources<'a> {
    pub abort_flag: Option<&'a AtomicBool>,
    pub estop_state: Option<&'a EstopState>,
    pub estop_gate: Option<&'a EstopGate>,
    /// Fallback live lease generation when `estop_gate` is not attached (unit tests).
    pub current_lease_gen: Option<u64>,
    /// Optional single-side generation pins used by `client_park` when only one of
    /// `(initial_estop_gen, expected_stop_gen)` is present.
    pub client_park_gens: Option<(Option<u64>, Option<u64>)>,
}

impl FenceSources<'_> {
    #[inline]
    pub fn is_aborted(&self) -> bool {
        self.estop_state.is_some_and(|s| s.is_latched())
            || self.abort_flag.is_some_and(|f| f.load(Ordering::SeqCst))
    }

    #[inline]
    pub(super) fn check(
        &self,
        class: TxClass,
        fence: &TxFence,
        now: Instant,
        enforce_class_motion_fence: bool,
    ) -> bool {
        if matches!(class, TxClass::TorqueOffProtective) {
            return true;
        }
        if class == TxClass::TorqueOffShutdownRest
            && (!self.estop_state.is_some_and(EstopState::is_latched)
                || fence.expected_stop_stamp.is_none()
                || !fence.check_estop_pending
                || fence.authority_deadline.is_none())
        {
            return false;
        }
        let enforce_motion_fence =
            enforce_class_motion_fence && matches!(class, TxClass::Motion | TxClass::TorqueOn);
        if (enforce_motion_fence || fence.check_aborted) && self.is_aborted() {
            return false;
        }
        if self.estop_gate.is_none()
            && (fence.expected_stop_stamp.is_some() || self.client_park_gens.is_some())
        {
            return false;
        }
        if let Some(gate) = self.estop_gate {
            if (enforce_motion_fence || fence.check_estop_pending) && gate.pending() {
                return false;
            }
            let (eg, sg) = gate.generations();
            if let Some((exp_eg, exp_sg)) = fence.expected_stop_stamp {
                if eg != exp_eg || sg != exp_sg {
                    return false;
                }
            }
            if let Some((opt_eg, opt_sg)) = self.client_park_gens {
                if opt_eg.is_some_and(|e| eg != e) || opt_sg.is_some_and(|s| sg != s) {
                    return false;
                }
            }
        }
        if let Some(exp_lease) = fence.expected_lease_gen {
            if self
                .estop_gate
                .is_some_and(|g| g.is_lease_fenced(exp_lease))
            {
                return false;
            }
            if self.current_lease_gen.is_some_and(|cur| cur != exp_lease) {
                return false;
            }
            if self.estop_gate.is_none() && self.current_lease_gen.is_none() {
                return false;
            }
        }
        if fence.authority_deadline.is_some_and(|dl| now >= dl) {
            return false;
        }
        true
    }
}

/// Zero-allocation parsed status frame emitted by [`super::line::Line::pump_rt`] to the driver’s RX sink.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFrame {
    pub id: u8,
    pub error: u8,
    pub params: [u8; 10],
    pub params_len: u8,
    pub rx_at: Instant,
    /// TX class of the matching open exchange, if attributed.
    pub tx_class: Option<TxClass>,
    /// Exact wire exchange kind of the matching open exchange, if attributed.
    pub exchange_kind: Option<ExchangeKind>,
    /// Register targeted by the matching request, if any.
    pub request_register: Option<u8>,
    /// Expected payload length of the matching request, if attributed.
    pub request_params_len: u8,
    /// 0-based index of `id` in the open exchange's requested ID list when `attributed == true`.
    pub target_index: Option<u8>,
    /// Open-exchange start instant (pre-syscall request start) when `attributed == true`.
    pub req_started_at: Option<Instant>,
    /// Monotonic line exchange ID of the matching open exchange (0 if unattributed).
    pub exchange_id: u64,
    /// True iff `attributed == true` and `rx_at >= positive_cutoff` (diagnostic/negative only).
    pub late: bool,
    /// True iff this frame matched the open exchange's single expected reply.
    pub attributed: bool,
    /// True iff `Line` classified this frame as a `SurplusFrame` (closing the line & restarting quiet).
    pub surplus: bool,
}

impl RxFrame {
    #[inline]
    pub const fn empty(now: Instant) -> Self {
        Self {
            id: 0,
            error: 0,
            params: [0u8; 10],
            params_len: 0,
            rx_at: now,
            tx_class: None,
            exchange_kind: None,
            request_register: None,
            request_params_len: 0,
            target_index: None,
            req_started_at: None,
            exchange_id: 0,
            late: false,
            attributed: false,
            surplus: false,
        }
    }
}

/// Fixed-capacity stack sink buffer carrying parsed frames from [`super::line::Line::pump_rt`]
/// into the single driver frame sink without heap allocation or split-borrow conflicts (R6).
#[derive(Debug, Clone, Copy)]
pub struct RxSinkBuf {
    frames: [RxFrame; 16],
    len: usize,
}

impl RxSinkBuf {
    #[inline]
    pub fn new(now: Instant) -> Self {
        Self {
            frames: [RxFrame::empty(now); 16],
            len: 0,
        }
    }

    #[inline]
    pub fn is_full(&self) -> bool {
        self.len >= self.frames.len()
    }

    #[inline]
    pub fn push(&mut self, frame: RxFrame) -> bool {
        if self.len < self.frames.len() {
            self.frames[self.len] = frame;
            self.len += 1;
            true
        } else {
            false
        }
    }

    #[inline]
    pub fn as_slice(&self) -> &[RxFrame] {
        &self.frames[..self.len]
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PumpOutcome {
    pub saw_empty: bool, pub saw_surplus: bool, pub probes_used: u16,
    pub budget_exhausted: bool, pub fenced: bool, pub echo_complete: bool, pub exchange_complete: bool,
}

#[derive(Clone, Copy)]
pub(super) struct ExchangeSpec {
    pub exchange_id: u64, pub tx_complete_at: Instant,
    pub class: TxClass, pub kind: ExchangeKind, pub ids: [u8; 8], pub count: u8,
    pub targets: u8, pub remaining: u8, pub timely_replied: u8, pub late_replied: u8,
    pub register: Option<u8>, pub params_len: u8, pub started_at: Instant,
    pub positive_cutoff: Option<Instant>, pub expires_at: Instant, pub explicit_close: bool,
}

impl ExchangeSpec {
    #[allow(clippy::too_many_arguments)]
    pub fn from_validated(
        v: ValidatedExchange, exchange_id: u64, tx_complete_at: Instant,
        started_at: Instant, positive_cutoff: Option<Instant>, expires_at: Instant, explicit_close: bool,
    ) -> Self {
        Self {
            exchange_id, tx_complete_at,
            class: v.class, kind: v.kind, ids: v.ids, count: v.count, targets: v.targets, remaining: v.targets,
            timely_replied: 0, late_replied: 0, register: v.register, params_len: v.params_len,
            started_at, positive_cutoff, expires_at, explicit_close,
        }
    }
}
