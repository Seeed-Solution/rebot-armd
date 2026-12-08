use serde::{Deserialize, Serialize};
use crate::safety::SafetyState;

use super::{
    ControlMode, DriverCapabilities, DriverRangeCheck, EffectiveOwner, EnableState,
    GoalWriteOverrunMetrics, GravityCompObservation, GripperObs, GripperZeroObservation, HolderLabel, IsolatedAxisRecord, MotionLimit,
    MotorError, MotorSettingsObservation, OwnerReason, PolicyObservation, PositionInhibitsObservation, SafeHoldObservation,
    SafetyTextSpare, TcpState, WorkspaceViolationSpare,
};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub struct CanObservation {
    pub state: Option<CanLinkState>,
    pub tx_error_counter: Option<u16>,
    pub suspected_tx_stall: bool,
}

/// Cause of the most recent `jog_gen` advance (published alongside `jog_gen` in every observation).
///
/// Known `code` values include:
/// - Initial state: `INIT`
/// - `JogKey` transitions (in precedence order): `STOPPED`, `EPOCH_CHANGE`, `LEASE_CHANGE`,
///   `OWNER_CHANGE`, `TORQUE_OFF` (confirmed torque-off falling edge: park, disable, watchdog
///   park, thermal, fault)
/// - Off-RT abort classes: `BACKLOG_FULL`, `INGRESS_REFUSED`, `SUBMIT_REFUSED`
/// - RT release / refusal causes: `MOTION_TIMEOUT`, `MODEL_STALE`, `SUPERSEDED`, `DIRTY_JUMP`,
///   `BLOCKED_HOLD`, `KEEPOUT_HOLD`, `STATIC_LOAD_HOLD`, `RELEASED`, `INVALID_JOG`,
///   `CALIBRATION_BUSY`, and any RT target-consumption refusal code
/// - Exhaustion sentinel: `JOG_GEN_EXHAUSTED`
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub struct JogCause {
    pub gen: u64,
    pub code: HolderLabel,
}

impl Default for JogCause {
    fn default() -> Self {
        Self {
            gen: 1,
            code: HolderLabel::new("INIT"),
        }
    }
}

/// Echo of the last complete jog submission, carrying the exact joint-space goals submitted to
/// the bus (arm joint order, radians, before device encoding).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JogEcho {
    pub lease_generation: u64,
    pub armed: u64,
    pub driven_seq: u32,
    dof: u8,
    positions: [f32; crate::model::MAX_MOTION_DOF],
}

impl JogEcho {
    pub fn new(lease_generation: u64, armed: u64, driven_seq: u32, src: &[f32]) -> Self {
        let mut positions = [0.0f32; crate::model::MAX_MOTION_DOF];
        let dof = src.len().min(crate::model::MAX_MOTION_DOF);
        positions[..dof].copy_from_slice(&src[..dof]);
        Self {
            lease_generation,
            armed,
            driven_seq,
            dof: dof as u8,
            positions,
        }
    }

    pub fn dof(&self) -> usize {
        usize::from(self.dof).min(crate::model::MAX_MOTION_DOF)
    }

    pub fn positions(&self) -> &[f32] {
        &self.positions[..self.dof()]
    }
}

impl Serialize for JogEcho {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeStruct;
        let mut state = serializer.serialize_struct("JogEcho", 4)?;
        state.serialize_field("lease_generation", &self.lease_generation)?;
        state.serialize_field("armed", &self.armed)?;
        state.serialize_field("driven_seq", &self.driven_seq)?;
        state.serialize_field("positions", self.positions())?;
        state.end()
    }
}

impl<'de> Deserialize<'de> for JogEcho {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        struct Wire {
            lease_generation: u64,
            armed: u64,
            driven_seq: u32,
            positions: Vec<f32>,
        }
        let wire = Wire::deserialize(deserializer)?;
        if wire.positions.len() > crate::model::MAX_MOTION_DOF {
            return Err(serde::de::Error::custom(
                "jog_echo.positions exceeds MAX_MOTION_DOF",
            ));
        }
        Ok(Self::new(
            wire.lease_generation,
            wire.armed,
            wire.driven_seq,
            &wire.positions,
        ))
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "SCREAMING-KEBAB-CASE")]
pub enum CanLinkState { ErrorActive, ErrorWarning, ErrorPassive, BusOff, Stopped, Sleeping }

#[cfg(any(target_os = "linux", test))]
impl CanLinkState {
    pub(crate) fn parse(state: &str) -> Option<Self> {
        serde_json::from_value(serde_json::Value::String(state.into())).ok()
    }
}

type FeetechLimitSnapshot = [Option<super::FeetechServoLimits>; crate::rt_core::ids::MAX_DOF];

/// Storage kept in the observation slot while the EEPROM survey is unavailable.
#[derive(Debug, Default)]
struct FeetechLimitSpare(Option<Box<FeetechLimitSnapshot>>);

impl PartialEq for FeetechLimitSpare {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl Clone for FeetechLimitSpare {
    fn clone(&self) -> Self {
        Self(None)
    }

    fn clone_from(&mut self, _source: &Self) {}
}

/// Full arm telemetry / observation
#[derive(Debug, Serialize, Deserialize, PartialEq)]
pub struct ArmObservation {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub safe_hold: Option<SafeHoldObservation>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub can: Option<CanObservation>,
    #[serde(default)]
    pub feetech_qualification: bool,
    /// EEPROM settings in profile joint order, with unused axis slots empty.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feetech_servo_limits: Option<Box<FeetechLimitSnapshot>>,
    #[serde(skip)]
    feetech_limit_spare: FeetechLimitSpare,
    /// Revision of the kinematic model served at `GET /api/v1/kinematics/model`
    /// (`"<boot_id>-<generation>-<sha256[0..8]>"`); null before the first model.
    #[serde(default)]
    pub model_rev: Option<HolderLabel>,
    pub timestamp: f64,
    pub positions: Vec<f32>,
    pub velocities: Vec<f32>,
    pub torques: Vec<f32>,
    pub temperatures: Vec<f32>,
    pub is_torqued: bool,
    pub safety_state: SafetyState,
    pub epoch_id: u64,
    #[serde(default)]
    pub gravity_compensated: bool,
    #[serde(default)]
    pub gravity_torques: Vec<f32>,
    #[serde(default)]
    pub driver_capabilities: DriverCapabilities,
    #[serde(default)]
    pub enable_state: EnableState,
    #[serde(default)]
    pub feedback_age_ms: Vec<Option<u64>>,
    #[serde(default)]
    pub disable_pending: bool,
    #[serde(default)]
    pub feedback_valid: bool,
    /// Reference positions sent to the motors this tick (rad).
    #[serde(default)]
    pub commanded_positions: Vec<f32>,
    /// Applied stop generation sampled in the same tick as `commanded_positions`.
    #[serde(default)]
    pub stop_generation: u64,
    /// Monotonic `jog_gen` fence sampled in the same tick as `commanded_positions`.
    #[serde(default)]
    pub jog_gen: u64,
    /// Cause of the most recent `jog_gen` advance (always present).
    #[serde(default)]
    pub jog_cause: JogCause,
    /// Echo of the latest stepped jog target; omitted until a jog-tagged target has been stepped.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jog_echo: Option<JogEcho>,
    /// Most recent action (move_to, move_relative, gripper, joint_move, home, park).
    #[serde(default)]
    pub action: Option<crate::motion::ActionStatus>,
    /// The action a newer one replaced, published for 2 s after the replacement.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub previous_action: Option<crate::motion::ActionStatus>,
    /// `position` (POS_VEL hold / motion) or `gravity_comp` (hand-guiding, any phase).
    #[serde(default)]
    pub control_mode: ControlMode,
    #[serde(default)]
    pub gravity_comp: GravityCompObservation,
    /// Startup check of the motors' mapping ranges (Damiao); null when the driver has
    /// no such check or it has not run.
    #[serde(default)]
    pub driver_range_check: Option<DriverRangeCheck>,
    /// `client_id` label of the client holding the control lease (empty when it sent
    /// none); null when no lease is held. Stored inline ([`HolderLabel`]): the tick sets and
    /// clears it without touching the allocator.
    #[serde(default)]
    pub lease_holder: Option<HolderLabel>,
    /// Limit that is shaping servo motion right now (speed / lead cap, joint limit,
    /// workspace, blocked hold); null when none applies. See docs/control_safety_contract.md.
    #[serde(default)]
    pub motion_limit: Option<MotionLimit>,
    /// Structured workspace violation details when `motion_limit.reason == Workspace`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workspace_violation: Option<crate::kinematics::WorkspaceViolationDetail>,
    /// Per joint: the motor's reported fault code, or null. Empty when the driver
    /// reports no motor state (Damiao state codes 8-14).
    #[serde(default)]
    pub motor_errors: Vec<Option<MotorError>>,
    /// Structured cause while the safety state is Fault or EStop; null otherwise.
    #[serde(default)]
    pub fault: Option<crate::safety::FaultInfo>,
    /// All currently latched fault codes, primary (`fault.code`) first; empty when healthy.
    #[serde(default)]
    pub faults: crate::safety::FaultCodeList,
    /// Measured torque minus model gravity torque for J1..J6 (N·m); null without a
    /// gravity model or valid torque feedback. Observation only, no fault is raised from it.
    #[serde(default)]
    pub residual_torques: Option<[f32; 6]>,
    /// Collision guard state; null while the guard is disabled or unavailable.
    #[serde(default)]
    pub collision: Option<crate::collision::CollisionObservation>,
    /// Estimated supply current and the power governor state (`src/power.rs`); null when the
    /// profile has no enabled `power_budget`. An estimate from motor feedback, not a measurement.
    #[serde(default)]
    pub power: Option<crate::power::PowerObservation>,
    /// Gripper zero check state (`src/gripper_calib.rs`); null without a gripper policy or < 7 DOF.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_zero: Option<GripperZeroObservation>,
    /// Cartesian TCP pose and orientation of the end link in the base frame; null when kinematics is unavailable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tcp: Option<TcpState>,
    /// Gripper joint state; null without a gripper joint and policy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper: Option<GripperObs>,
    /// Normalized servo load fraction per joint when `driver_capabilities.load_feedback` is true; omitted otherwise.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loads: Option<Vec<f32>>,
    /// Active or most recent policy-runtime run; omitted when none has run or feature disabled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub policy: Option<PolicyObservation>,
    /// External non-joint end-effector I/O state (e.g. Electronic-Sucker); omitted when unattached.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_io: Option<ToolIoObservation>,
    /// Reason the lease watchdog held position instead of starting a park (for example
    /// `"configuration reconciliation active"` or `"configuration hold active"`),
    /// cleared on fault clear or subsequent park; omitted when null.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub watchdog_park_blocked_reason: Option<HolderLabel>,
    /// Monotonic count of deferred safety log events dropped on overflow (never reset); omitted while zero.
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub safety_log_dropped: u64,
    /// Effective control-loop owner currently driving the arm (`"legacy"` or `"executor"`).
    #[serde(default)]
    pub effective_owner: EffectiveOwner,
    /// Why the daemon is running under `effective_owner` (explicit override, auto-qualified, or fallback).
    #[serde(default)]
    pub owner_reason: OwnerReason,
    /// Live motor-settings recovery observation (Damiao TIMEOUT / J7 CTRL_MODE); omitted when
    /// unsupported or produced by an older server.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_settings: Option<MotorSettingsObservation>,
    /// Feetech position-goal latches (per-joint inhibit records); omitted when none is active.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position_inhibits: Option<PositionInhibitsObservation>,
    /// Axes isolated from position goals; omitted when none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub isolated_axes: Option<Vec<IsolatedAxisRecord>>,
    /// RT goal-write admission overrun metrics; omitted when unavailable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rt_admission_metrics: Option<GoalWriteOverrunMetrics>,
    /// Preallocated string buffer moved into/out of `safety_state` (`FaultReason::Other` /
    /// `JointLimitExceeded`) so RT `fill_observation` transitions perform 0 heap allocations or drops.
    #[serde(skip)]
    pub(crate) safety_text_spare: SafetyTextSpare,
    /// Preallocated [`crate::kinematics::WorkspaceViolationDetail`] moved into/out of
    /// `workspace_violation` so RT `fill_observation` transitions perform 0 heap ops.
    #[serde(skip)]
    pub(crate) workspace_violation_spare: WorkspaceViolationSpare,
}

/// Observable state of an external non-joint end-effector (e.g. Electronic-Sucker).
///
/// `vacuum` and `vacuum_engaged` align directly with `ToolManifest.io` channel semantics.
/// Always populated off-RT (never allocated or mutated inside `armd-control`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct ToolIoObservation {
    pub kind: String,
    /// Link/authority state: `"disconnected" | "connecting" | "ready" | "control_busy" | "preempted"`.
    pub link: String,
    /// Open-loop commanded vacuum actuation (`actuating_mask != 0`).
    pub vacuum: bool,
    /// Sensor-verified vacuum grasp state (`None` when no negative-pressure sensor is installed).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vacuum_engaged: Option<bool>,
    /// Bitmask of zones actively engaging (bit 0 = Zone 1, bit 1 = Zone 2).
    #[serde(default)]
    pub actuating_mask: u32,
    /// Bitmask of zones actively venting/releasing.
    #[serde(default)]
    pub venting_mask: u32,
    /// Bitmask of sensor-verified engaged zones (0 when open-loop).
    #[serde(default)]
    pub engaged_mask: u32,
    /// True while safety interlock is holding vacuum under `BoundedRetention` (E-stop or park).
    #[serde(default)]
    pub retention_active: bool,
    /// Remaining seconds in bounded E-stop retention window (omitted when not in E-stop retention).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retention_remaining_s: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
    #[serde(default, skip_serializing_if = "serde_json::Value::is_null")]
    pub vendor_diag: serde_json::Value,
}

fn is_zero_u64(v: &u64) -> bool { *v == 0 }

impl ArmObservation {
    /// An observation with every field empty (filled by `SupervisorInner::fill_observation`).
    pub fn blank() -> Self {
        Self {
            safe_hold: None,
            can: None,
            feetech_qualification: false,
            feetech_servo_limits: None,
            feetech_limit_spare: FeetechLimitSpare::default(),
            model_rev: None,
            timestamp: 0.0, positions: Vec::new(), velocities: Vec::new(), torques: Vec::new(), temperatures: Vec::new(),
            is_torqued: false, safety_state: SafetyState::Idle, epoch_id: 0, gravity_compensated: false,
            gravity_torques: Vec::new(), driver_capabilities: DriverCapabilities::default(), enable_state: EnableState::default(),
            feedback_age_ms: Vec::new(), disable_pending: false, feedback_valid: false, commanded_positions: Vec::new(),
            stop_generation: 0, jog_gen: 1, jog_cause: JogCause::default(), jog_echo: None,
            action: None, previous_action: None, control_mode: ControlMode::default(), gravity_comp: GravityCompObservation::default(),
            driver_range_check: None, lease_holder: None, motion_limit: None, workspace_violation: None, motor_errors: Vec::new(),
            fault: None, faults: crate::safety::FaultCodeList::empty(), residual_torques: None, collision: None, power: None, gripper_zero: None, tcp: None, gripper: None,
            loads: None, policy: None, tool_io: None, watchdog_park_blocked_reason: None, safety_log_dropped: 0,
            effective_owner: EffectiveOwner::Legacy,
            owner_reason: OwnerReason::Default,
            motor_settings: None,
            position_inhibits: None, isolated_axes: None, rt_admission_metrics: None,
            safety_text_spare: SafetyTextSpare(String::new()),
            workspace_violation_spare: WorkspaceViolationSpare(None),
        }
    }

    /// Blank observation for an RT triple-buffer slot with preallocated `safety_state` text capacity.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn blank_rt() -> Self {
        let mut obs = Self::blank();
        obs.ensure_rt_safety_text_spare();
        obs
    }

    /// Ensures `safety_text_spare` (or the owned `String` already inside `safety_state`) holds at
    /// least `SAFETY_LOG_TEXT_CAPACITY` bytes so RT `set_safety_state` transitions never allocate
    /// or drop a spare buffer (needed after cloning an `ArmObservation`, because
    /// `SafetyTextSpare::clone` intentionally returns an empty `String`).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn ensure_rt_safety_text_spare(&mut self) {
        if self.feetech_qualification && self.feetech_servo_limits.is_none() {
            self.feetech_limit_spare
                .0
                .get_or_insert_with(|| Box::new([None; crate::rt_core::ids::MAX_DOF]));
        }
        let needed = crate::safety::SAFETY_LOG_TEXT_CAPACITY;
        match &mut self.safety_state {
            SafetyState::Fault(crate::safety::FaultReason::Other(s))
            | SafetyState::Fault(crate::safety::FaultReason::JointLimitExceeded { joint_name: s, .. }) => {
                if s.capacity() < needed {
                    s.reserve(needed - s.len());
                }
            }
            _ => {
                if self.safety_text_spare.0.capacity() < needed {
                    self.safety_text_spare.0.reserve(needed - self.safety_text_spare.0.len());
                }
            }
        }
        if self.gravity_comp.tau_ff.capacity() < 6 {
            self.gravity_comp.tau_ff.reserve(6 - self.gravity_comp.tau_ff.len());
        }
        if self.gravity_comp.damping_kd.capacity() < 6 {
            self.gravity_comp.damping_kd.reserve(6 - self.gravity_comp.damping_kd.len());
        }
        if self.workspace_violation.is_none() && self.workspace_violation_spare.0.is_none() {
            self.workspace_violation_spare.0 =
                Some(crate::kinematics::WorkspaceViolationDetail::preallocated_rt());
        }
    }

    pub(crate) fn set_feetech_servo_limits(&mut self, limits: &FeetechLimitSnapshot) {
        if limits.iter().any(Option::is_some) {
            let storage = self.feetech_servo_limits.get_or_insert_with(|| {
                self.feetech_limit_spare
                    .0
                    .take()
                    .unwrap_or_else(|| Box::new(*limits))
            });
            **storage = *limits;
        } else if let Some(storage) = self.feetech_servo_limits.take() {
            self.feetech_limit_spare.0 = Some(storage);
        }
    }

    /// Updates `self.workspace_violation` reusing preallocated buffers between
    /// `self.workspace_violation` and `self.workspace_violation_spare` (0 alloc / 0 free on RT).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn set_workspace_violation_rt(
        &mut self,
        src: Option<&crate::kinematics::WorkspaceViolationDetail>,
    ) {
        if self.workspace_violation.as_ref() == src {
            return;
        }
        match src {
            Some(s) => {
                if let Some(dst) = self.workspace_violation.as_mut() {
                    dst.copy_from_rt(s);
                } else if let Some(mut spare) = self.workspace_violation_spare.0.take() {
                    spare.copy_from_rt(s);
                    self.workspace_violation = Some(spare);
                } else {
                    self.workspace_violation = Some(s.clone());
                }
            }
            None => {
                if let Some(old) = self.workspace_violation.take() {
                    if self.workspace_violation_spare.0.is_none() {
                        self.workspace_violation_spare.0 = Some(old);
                    }
                }
            }
        }
    }

    /// Updates `self.safety_state` to match `next`, recycling any owned `String` buffer between
    /// `self.safety_state` and `self.safety_text_spare` so transitions perform 0 heap ops on RT slots.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn set_safety_state(&mut self, next: &SafetyState) {
        use crate::safety::FaultReason;
        if self.safety_state == *next {
            return;
        }
        let prev = std::mem::replace(&mut self.safety_state, SafetyState::Idle);
        let existing_buf = match prev {
            SafetyState::Fault(FaultReason::Other(s)) => Some(s),
            SafetyState::Fault(FaultReason::JointLimitExceeded { joint_name, .. }) => Some(joint_name),
            _ => None,
        };
        match next {
            SafetyState::Fault(FaultReason::Other(src)) => {
                let mut buf = existing_buf.unwrap_or_else(|| std::mem::take(&mut self.safety_text_spare.0));
                buf.clear();
                buf.push_str(src);
                self.safety_state = SafetyState::Fault(FaultReason::Other(buf));
            }
            SafetyState::Fault(FaultReason::JointLimitExceeded { joint_idx, joint_name, value, min, max }) => {
                let mut buf = existing_buf.unwrap_or_else(|| std::mem::take(&mut self.safety_text_spare.0));
                buf.clear();
                buf.push_str(joint_name);
                self.safety_state = SafetyState::Fault(FaultReason::JointLimitExceeded {
                    joint_idx: *joint_idx,
                    joint_name: buf,
                    value: *value,
                    min: *min,
                    max: *max,
                });
            }
            other => {
                if let Some(mut buf) = existing_buf {
                    buf.clear();
                    if self.safety_text_spare.0.capacity() == 0 {
                        self.safety_text_spare.0 = buf;
                    }
                }
                self.safety_state = match other {
                    SafetyState::Booting => SafetyState::Booting,
                    SafetyState::Idle => SafetyState::Idle,
                    SafetyState::Armed => SafetyState::Armed,
                    SafetyState::Moving => SafetyState::Moving,
                    SafetyState::EStop => SafetyState::EStop,
                    SafetyState::Fault(FaultReason::BusLoss) => SafetyState::Fault(FaultReason::BusLoss),
                    SafetyState::Fault(FaultReason::WatchdogTimeout) => SafetyState::Fault(FaultReason::WatchdogTimeout),
                    SafetyState::Fault(FaultReason::CanTxStalled) => SafetyState::Fault(FaultReason::CanTxStalled),
                    SafetyState::Fault(FaultReason::J7FeedbackStale) => SafetyState::Fault(FaultReason::J7FeedbackStale),
                    SafetyState::Fault(FaultReason::ThermalTrip { joint_idx, temperature, limit }) => {
                        SafetyState::Fault(FaultReason::ThermalTrip {
                            joint_idx: *joint_idx,
                            temperature: *temperature,
                            limit: *limit,
                        })
                    }
                    SafetyState::Fault(FaultReason::Other(_) | FaultReason::JointLimitExceeded { .. }) => unreachable!(),
                };
            }
        }
    }
}

crate::fieldwise_clone!(ArmObservation { safe_hold, can, feetech_qualification, feetech_servo_limits, feetech_limit_spare, model_rev, timestamp, positions, velocities, torques, temperatures, is_torqued, safety_state, epoch_id, gravity_compensated, gravity_torques, driver_capabilities, enable_state, feedback_age_ms, disable_pending, feedback_valid, commanded_positions, stop_generation, jog_gen, jog_cause, jog_echo, action, previous_action, control_mode, gravity_comp, driver_range_check, lease_holder, motion_limit, workspace_violation, motor_errors, fault, faults, residual_torques, collision, power, gripper_zero, tcp, gripper, loads, policy, tool_io, watchdog_park_blocked_reason, safety_log_dropped, effective_owner, owner_reason, motor_settings, position_inhibits, isolated_axes, rt_admission_metrics, safety_text_spare, workspace_violation_spare });
