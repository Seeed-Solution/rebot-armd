//! Zero-allocation per-request RT enable refusal and failure witnesses.

use std::collections::VecDeque;

use crate::driver::{
    CtrlModeReadbackMismatchInfo, FeetechEnableSurveyExpiredInfo, FeetechGoalMismatchInfo,
    MotorTimeoutUnsetInfo, FEETECH_GOAL_MISMATCH,
};
use crate::model::{FeetechLimitRefusal, FEETECH_POSITION_OUTSIDE_LIMITS};

use super::broker::RequestId;

/// Fixed-size zero-allocation RT `MOTOR_TIMEOUT_UNSET` witness bound to a single [`RequestId`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeoutUnsetRtWitness(pub MotorTimeoutUnsetInfo);

/// Fixed-size, `Copy`, zero-allocation per-request witness for enable/disable refusals/failures.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EnableWitness {
    TimeoutUnset(MotorTimeoutUnsetInfo),
    MotorNoReply(u32),
    FeetechLimits(FeetechLimitRefusal),
    FeetechSurveyExpired(FeetechEnableSurveyExpiredInfo),
    FeetechGoalMismatch(FeetechGoalMismatchInfo),
    CtrlModeReadbackMismatch(CtrlModeReadbackMismatchInfo),
    TorqueOffWouldDrop(crate::supervisor::StoppedTorqueOffRefusal),
}

impl EnableWitness {
    #[inline]
    pub const fn into_timeout_unset(self) -> Option<TimeoutUnsetRtWitness> {
        match self {
            Self::TimeoutUnset(info) => Some(TimeoutUnsetRtWitness(info)),
            _ => None,
        }
    }

    #[inline]
    pub const fn into_ctrl_mode_mismatch(self) -> Option<CtrlModeReadbackMismatchInfo> {
        match self {
            Self::CtrlModeReadbackMismatch(info) => Some(info),
            _ => None,
        }
    }

    #[inline]
    pub const fn into_torque_off_would_drop(
        self,
    ) -> Option<crate::supervisor::StoppedTorqueOffRefusal> {
        match self {
            Self::TorqueOffWouldDrop(refusal) => Some(refusal),
            _ => None,
        }
    }

    #[inline]
    pub fn matches_rt_code(&self, code: &str) -> bool {
        match self {
            Self::MotorNoReply(_) => code == "MOTOR_NO_REPLY",
            Self::FeetechGoalMismatch(_) => code == FEETECH_GOAL_MISMATCH,
            Self::FeetechLimits(_) | Self::FeetechSurveyExpired(_) => {
                code == FEETECH_POSITION_OUTSIDE_LIMITS
            }
            Self::TimeoutUnset(_) => code == "MOTOR_TIMEOUT_UNSET",
            Self::CtrlModeReadbackMismatch(_) => code == "ENABLE_FAILED",
            Self::TorqueOffWouldDrop(_) => code == "TORQUE_OFF_WOULD_DROP",
        }
    }
}

/// Takes a pending enable witness from the core only when `code` carries one and the witness
/// variant matches `code`.
#[inline]
pub(crate) fn take_for_code(
    code: &str,
    take: impl FnOnce() -> Option<EnableWitness>,
) -> Option<EnableWitness> {
    if matches!(
        code,
        "MOTOR_TIMEOUT_UNSET"
            | "MOTOR_NO_REPLY"
            | "ENABLE_FAILED"
            | "TORQUE_OFF_WOULD_DROP"
            | FEETECH_POSITION_OUTSIDE_LIMITS
            | FEETECH_GOAL_MISMATCH
    ) {
        take().filter(|w| w.matches_rt_code(code))
    } else {
        None
    }
}

/// RT-side zero-allocation producer for request-bound [`EnableWitness`] entries.
pub(crate) struct EnableWitnessTx {
    tx: rtrb::Producer<(RequestId, EnableWitness)>,
}

impl EnableWitnessTx {
    #[inline]
    pub(crate) fn push(&mut self, request: RequestId, w: EnableWitness) {
        let _ = self.tx.push((request, w));
    }
}

/// Broker-side bounded consumer and per-request lookup queue for [`EnableWitness`] entries.
pub(crate) struct EnableWitnessRx {
    rx: rtrb::Consumer<(RequestId, EnableWitness)>,
    by_req: VecDeque<(RequestId, EnableWitness)>,
    cap: usize,
}

impl EnableWitnessRx {
    pub(crate) fn drain(&mut self) {
        while let Ok(entry) = self.rx.pop() {
            if self.by_req.len() >= self.cap {
                self.by_req.pop_front();
            }
            self.by_req.push_back(entry);
        }
    }

    pub(crate) fn clear(&mut self) {
        while self.rx.pop().is_ok() {}
        self.by_req.clear();
    }

    pub(crate) fn drop_for(&mut self, request: RequestId) {
        if let Some(pos) = self.by_req.iter().position(|(r, _)| *r == request) {
            self.by_req.remove(pos);
        }
    }

    pub(crate) fn take(&mut self, request: RequestId) -> Option<EnableWitness> {
        self.drain();
        let pos = self.by_req.iter().position(|(r, _)| *r == request)?;
        self.by_req.remove(pos).map(|(_, w)| w)
    }

    pub(crate) fn take_timeout_unset(&mut self, request: RequestId) -> Option<TimeoutUnsetRtWitness> {
        self.drain();
        let pos = self.by_req.iter().position(|(r, w)| {
            *r == request && matches!(w, EnableWitness::TimeoutUnset(_))
        })?;
        self.by_req
            .remove(pos)
            .and_then(|(_, w)| w.into_timeout_unset())
    }
}

pub(crate) fn channel(ring_cap: usize) -> (EnableWitnessTx, EnableWitnessRx) {
    let cap = ring_cap.max(1);
    let (tx, rx) = rtrb::RingBuffer::new(cap);
    (
        EnableWitnessTx { tx },
        EnableWitnessRx {
            rx,
            by_req: VecDeque::with_capacity(cap * 2),
            cap: cap * 2,
        },
    )
}
