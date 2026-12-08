//! Exact Feetech wire shapes, pre-TX byte-ceiling gate, and rate-independent closure types.
#![allow(dead_code)] // Dormant A1 Line types pending A2a/A2b activation.

use std::time::{Duration, Instant};

use super::codec::{build_set_torque_array, calculate_checksum};
use super::line::MAX_PACKET;
use super::line_types::{Tx, TxClass, TxRefusal};
use super::table::{
    BROADCAST_ID, INST_PING, INST_READ, INST_SYNC_READ, INST_SYNC_WRITE, INST_WRITE,
    REG_GOAL_POSITION, REG_LOCK, REG_PRESENT_POSITION, REG_TORQUE_ENABLE,
};
use super::torque_sequence::LENGTHS;

pub const DEFAULT_BYTE_CEILING: usize = 56;
pub const ABSOLUTE_BYTE_CEILING: usize = 62;
pub const SHAPE_REUSE_GUARD: Duration = Duration::from_millis(15);
pub const QUARANTINE_ATTEMPT_GUARD: Duration = Duration::from_millis(50);
pub const QUARANTINE_QUIET_WINDOW: Duration = Duration::from_millis(20);
pub const MAX_TRANSITION_GROUP_IDS: usize = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum EchoMode { Required = 1, Absent = 2, Optional = 3 }
impl EchoMode {
    pub const fn from_option(v: Option<bool>) -> Self {
        match v { Some(true) => Self::Required, Some(false) => Self::Absent, None => Self::Optional }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ExchangeKind { AuthorityRead = 1, PoseRead = 2, AncillaryRead = 3, TorqueRead = 4, LockRead = 5, LockWrite = 6, Ping = 7, OtherRead = 8, BaselinePositionRead = 9 }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuarantineReason {
    EchoMismatch, PartialOrMissingEcho, ForeignActivity, SurplusOrUnexpectedFrame, ParserNotAtBoundary,
    UnprovenDrain, TxQueueNotEmpty, WireNotSettled, TruncatedWindow, ClosureDeadlineExceeded,
    ShortWrite, Reopened, ExchangeFailed, RxFault,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClosureOutcome { CleanComplete, CleanCompleteLate, CleanSubset, CleanAllMissing, Quarantined(QuarantineReason), NoActiveExchange }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExchangeClosure {
    pub outcome: ClosureOutcome, pub class: Option<TxClass>, pub kind: Option<ExchangeKind>,
    pub started_at: Option<Instant>, pub closed_at: Instant,
    pub targets_mask: u8, pub timely_mask: u8, pub late_mask: u8, pub missing_mask: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteClosure { Clean { closed_at: Instant }, Quarantined(QuarantineReason) }

#[derive(Debug, Clone, Copy)]
pub struct TxRequest {
    pub class: TxClass, pub expect_reply: bool, pub tx_deadline: Instant, pub close_deadline: Option<Instant>,
    pub positive_window: Option<Duration>, pub reply_window: Option<Duration>, pub min_close_reserve: Duration,
}

#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineTxOutcome { pub tx: Tx, pub started_at: Instant, pub overran_deadline: bool, pub overran_closure: bool, pub total_wire_bytes: usize, pub exchange_id: u64 }

#[derive(Debug, Clone, Copy)]
pub struct PumpBudget { pub max_probes: u16, pub deadline: Instant, pub allow_bounded_wait: bool }

pub(super) struct ValidatedExchange {
    pub class: TxClass, pub kind: ExchangeKind, pub ids: [u8; 8], pub count: u8,
    pub targets: u8, pub register: Option<u8>, pub params_len: u8,
}

pub(super) struct ValidatedPacket { pub total_wire_bytes: usize, pub exchange: Option<ValidatedExchange> }

pub(super) fn validate_tx_packet(class: TxClass, packet: &[u8], expect_reply: bool, strict_byte_gate: bool) -> Result<ValidatedPacket, TxRefusal> {
    if !valid_packet(packet) { return Err(TxRefusal::InvalidShape("FEETECH_INVALID_TX_PACKET")); }
    let (id, op, params) = (packet[2], packet[4], &packet[5..packet.len() - 1]);
    if matches!(op, INST_READ | INST_SYNC_READ) {
        if !expect_reply { return Err(TxRefusal::InvalidShape("FEETECH_READ_REQUIRES_REPLY")); }
        let (reg, len) = match (op, id, params) {
            (INST_READ, id, [reg, len]) if id < BROADCAST_ID => (*reg, *len),
            (INST_SYNC_READ, BROADCAST_ID, [reg, len, _, ..]) => (*reg, *len),
            _ => return Err(TxRefusal::InvalidShape("FEETECH_INVALID_TX_PACKET")),
        };
        if len == 24 { return Err(TxRefusal::InvalidShape("FEETECH_FUSED_LEN_24_REJECTED")); }
        if reg == REG_TORQUE_ENABLE && len == 2 { return Err(TxRefusal::InvalidShape("FEETECH_RETIRED_SHAPE_0X28_2")); }
    } else if op == INST_WRITE && id < BROADCAST_ID && !expect_reply {
        return Err(TxRefusal::InvalidShape("FEETECH_UNICAST_WRITE_REQUIRES_ACK"));
    } else if (op == INST_SYNC_WRITE || (op == INST_WRITE && id == BROADCAST_ID)) && expect_reply {
        return Err(TxRefusal::InvalidShape("FEETECH_BROADCAST_WRITE_NO_REPLY"));
    }
    match class {
        TxClass::AuthorityRead => validate_sync_read(class, ExchangeKind::AuthorityRead, id, op, params, REG_TORQUE_ENABLE, |l| l == 1, DEFAULT_BYTE_CEILING, true, None),
        TxClass::PoseRead => validate_sync_read(class, ExchangeKind::PoseRead, id, op, params, REG_PRESENT_POSITION, |l| l == 2, ABSOLUTE_BYTE_CEILING, true, None),
        TxClass::AncillaryRead if !strict_byte_gate => validate_sync_read(class, ExchangeKind::BaselinePositionRead, id, op, params, REG_PRESENT_POSITION, |l| l == 8, DEFAULT_BYTE_CEILING, false, None),
        TxClass::AncillaryRead => validate_sync_read(class, ExchangeKind::AncillaryRead, id, op, params, REG_PRESENT_POSITION, |l| l == 8, DEFAULT_BYTE_CEILING, true, None),
        TxClass::TorqueRead => validate_sync_read(class, ExchangeKind::TorqueRead, id, op, params, REG_TORQUE_ENABLE, |l| LENGTHS.contains(&l), DEFAULT_BYTE_CEILING, strict_byte_gate, strict_byte_gate.then_some(MAX_TRANSITION_GROUP_IDS)),
        TxClass::Read => validate_generic_read(id, op, params, expect_reply),
        TxClass::Motion | TxClass::Hold | TxClass::TorqueOn => {
            if expect_reply || !is_goal_sync_write(packet) { return Err(TxRefusal::InvalidShape("FEETECH_CLASS_SHAPE_MISMATCH")); }
            check_ceiling(packet.len(), DEFAULT_BYTE_CEILING)?;
            Ok(ValidatedPacket { total_wire_bytes: packet.len(), exchange: None })
        }
        TxClass::TorqueOffRequested | TxClass::TorqueOffProtective | TxClass::TorqueOffShutdownRest => {
            if expect_reply || !is_protective_disable(packet) { return Err(TxRefusal::InvalidShape("FEETECH_INVALID_TX_PACKET")); }
            check_ceiling(packet.len(), DEFAULT_BYTE_CEILING)?;
            Ok(ValidatedPacket { total_wire_bytes: packet.len(), exchange: None })
        }
    }
}

pub(super) const ENABLE_READBACK_AXES: usize = 4;

pub(super) fn validate_qualification_read(req: TxRequest, packet: &[u8]) -> Result<ValidatedPacket, TxRefusal> {
    use super::qualification::{SETTINGS_LEN, SETTINGS_START};
    if req.class == TxClass::Read && req.expect_reply && valid_packet(packet) {
        if let [_, _, id, _, INST_SYNC_READ, reg, len, ..] = packet {
            let max_ids = match (*reg, *len) {
                (REG_GOAL_POSITION, 2) => ENABLE_READBACK_AXES,
                (super::table::REG_MIN_ANGLE_LIMIT_L, 4) | (SETTINGS_START, SETTINGS_LEN) => 2,
                _ => 0,
            };
            if max_ids != 0 {
                return validate_sync_read(req.class, ExchangeKind::OtherRead, *id, INST_SYNC_READ,
                    &packet[5..packet.len() - 1], *reg, |width| width == *len,
                    DEFAULT_BYTE_CEILING, true, Some(max_ids));
            }
        }
    }
    validate_tx_packet(req.class, packet, req.expect_reply, true)
}

#[allow(clippy::too_many_arguments)]
fn validate_sync_read(
    class: TxClass, kind: ExchangeKind, id: u8, op: u8, params: &[u8], expected_reg: u8,
    valid_len: impl FnOnce(u8) -> bool, ceiling: usize, enforce_ceiling: bool, max_ids: Option<usize>,
) -> Result<ValidatedPacket, TxRefusal> {
    let (BROADCAST_ID, INST_SYNC_READ, [reg, len, ids @ ..]) = (id, op, params) else { return Err(TxRefusal::InvalidShape("FEETECH_CLASS_SHAPE_MISMATCH")); };
    if *reg != expected_reg || !valid_len(*len) { return Err(TxRefusal::InvalidShape("FEETECH_CLASS_SHAPE_MISMATCH")); }
    if ids.is_empty() || ids.iter().enumerate().any(|(i, &s)| s >= BROADCAST_ID || ids[..i].contains(&s)) { return Err(TxRefusal::InvalidShape("FEETECH_INVALID_EXCHANGE")); }
    let total = 8 + ids.len() * (7 + usize::from(*len));
    if enforce_ceiling { check_ceiling(total, ceiling)?; }
    if max_ids.is_some_and(|cap| ids.len() > cap) { return Err(TxRefusal::InvalidShape("FEETECH_TRANSITION_GROUP_TOO_LARGE")); }
    if ids.len() > 8 || *len > 10 { return Err(TxRefusal::InvalidShape("FEETECH_INVALID_EXCHANGE")); }
    let mut expected = [0u8; 8];
    expected[..ids.len()].copy_from_slice(ids);
    Ok(ValidatedPacket { total_wire_bytes: total, exchange: Some(ValidatedExchange { class, kind, ids: expected, count: ids.len() as u8, targets: ((1u16 << ids.len()) - 1) as u8, register: Some(*reg), params_len: *len }) })
}

fn validate_generic_read(id: u8, op: u8, params: &[u8], expect_reply: bool) -> Result<ValidatedPacket, TxRefusal> {
    if !expect_reply { return Err(TxRefusal::InvalidShape("FEETECH_READ_REQUIRES_REPLY")); }
    if let (INST_SYNC_READ, [reg, len, ..]) | (INST_READ, [reg, len]) = (op, params) {
        if *reg == REG_TORQUE_ENABLE && *len == 1 { return Err(TxRefusal::InvalidShape("FEETECH_RESERVED_AUTHORITY_SHAPE")); }
        if *reg == REG_TORQUE_ENABLE && LENGTHS.contains(len) { return Err(TxRefusal::InvalidShape("FEETECH_RESERVED_TORQUE_READ_SHAPE")); }
        if *reg == REG_PRESENT_POSITION && matches!(*len, 2 | 8) { return Err(TxRefusal::InvalidShape("FEETECH_RESERVED_POSE_SHAPE")); }
    }
    if id >= BROADCAST_ID { return Err(TxRefusal::InvalidShape("FEETECH_CLASS_SHAPE_MISMATCH")); }
    let (kind, register, params_len, total) = match (op, params) {
        (INST_PING, []) => (ExchangeKind::Ping, None, 0, 12),
        (INST_READ, [REG_LOCK, 1]) => (ExchangeKind::LockRead, Some(REG_LOCK), 1, 15),
        (INST_WRITE, [REG_LOCK, 1]) => (ExchangeKind::LockWrite, Some(REG_LOCK), 0, 14),
        (INST_READ, [reg, len]) if *reg != REG_TORQUE_ENABLE && *len <= 10 => (ExchangeKind::OtherRead, Some(*reg), *len, 14 + usize::from(*len)),
        _ => return Err(TxRefusal::InvalidShape("FEETECH_CLASS_SHAPE_MISMATCH")),
    };
    check_ceiling(total, DEFAULT_BYTE_CEILING)?;
    let mut ids = [0u8; 8];
    ids[0] = id;
    Ok(ValidatedPacket { total_wire_bytes: total, exchange: Some(ValidatedExchange { class: TxClass::Read, kind, ids, count: 1, targets: 1, register, params_len }) })
}

fn check_ceiling(bytes: usize, ceiling: usize) -> Result<(), TxRefusal> {
    if bytes > ceiling || bytes > ABSOLUTE_BYTE_CEILING { Err(TxRefusal::ByteCeilingExceeded { bytes, ceiling }) } else { Ok(()) }
}

pub(super) fn valid_packet(packet: &[u8]) -> bool {
    (6..=MAX_PACKET).contains(&packet.len()) && packet.starts_with(&[0xff, 0xff]) && usize::from(packet[3]) + 4 == packet.len()
        && calculate_checksum(packet[2], packet[3], packet[4], &packet[5..packet.len() - 1]) == packet[packet.len() - 1]
}

fn is_goal_sync_write(packet: &[u8]) -> bool {
    let [0xff, 0xff, BROADCAST_ID, _, INST_SYNC_WRITE, REG_GOAL_POSITION, 2, e @ .., _] = packet else { return false };
    !e.is_empty() && e.len().is_multiple_of(3) && e.chunks_exact(3).enumerate().all(|(i, x)| x[0] < BROADCAST_ID && !e[..i * 3].chunks_exact(3).any(|p| p[0] == x[0]))
}

pub(super) fn is_protective_disable(packet: &[u8]) -> bool {
    if packet == build_set_torque_array(BROADCAST_ID, false) { return true; }
    let [0xff, 0xff, BROADCAST_ID, _, INST_SYNC_WRITE, REG_TORQUE_ENABLE, 1, e @ .., _] = packet else { return false };
    !e.is_empty() && e.len().is_multiple_of(2) && e.chunks_exact(2).enumerate().all(|(i, x)| x[0] < BROADCAST_ID && x[1] == 0 && !e[..i * 2].chunks_exact(2).any(|p| p[0] == x[0]))
}
