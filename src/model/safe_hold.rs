use super::EnableState;
use serde::{Deserialize, Serialize};

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafeHoldReason {
    #[default]
    None = 0,
    ControlPanic = 1,
    TeardownWhileEnergized = 2,
    StartupTimeoutLoser = 3,
    HandbackStalled = 4,
    SessionUncertainState = 5,
    StartupEnergized = 6,
    #[serde(rename = "FEETECH_GOAL_MISMATCH")]
    FeetechGoalMismatch = 7,
}

impl SafeHoldReason {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::ControlPanic,
            2 => Self::TeardownWhileEnergized,
            3 => Self::StartupTimeoutLoser,
            4 => Self::HandbackStalled,
            5 => Self::SessionUncertainState,
            6 => Self::StartupEnergized,
            7 => Self::FeetechGoalMismatch,
            _ => Self::None,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SafeHoldObservation {
    pub reason: SafeHoldReason,
    pub writer_sequence: u64,
    pub sample_age_ms: Option<u64>,
    pub sample_valid: bool,
    pub feedback_sequences: Vec<u64>,
    pub held_axis_mask: u64,
    pub unheld_axis_mask: u64,
    pub torque_evidence: Vec<SafeHoldTorqueEvidence>,
    pub thermal_tripped: bool,
    pub thermal_disable_confirmed: bool,
    pub bus_loss: bool,
    pub stop_requested: u64,
    pub stop_applied: u64,
    pub estop_requested: u64,
    pub estop_applied: u64,
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub inhibited_axis_mask: u64,
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub isolated_axis_mask: u64,
    #[serde(default, skip_serializing_if = "is_false")]
    pub holding_unconfirmed: bool,
    #[serde(default, skip_serializing_if = "is_false")]
    pub torque_unproven: bool,
}

fn is_zero_u64(v: &u64) -> bool { *v == 0 }
fn is_false(v: &bool) -> bool { !*v }

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SafeHoldTorqueEvidence {
    pub state: EnableState,
    pub age_ms: Option<u64>,
    pub request_sequence: u64,
    pub last_torque_tx_sequence: u64,
    pub reads: u8,
}
