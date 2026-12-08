use std::borrow::Cow;
use serde::{Deserialize, Serialize};

mod motion_limit;
mod rsfs_config;
mod servo_limits;
mod vendor;
pub use motion_limit::{MotionLimit, MotionLimitReason};

pub(crate) mod motor_settings;
pub use motor_settings::{
    is_match_row_fresh, MotorSettingsObservation, MotorSettingsRegister,
    MotorSettingsRestEvidence, MotorSettingsRestFailure, MotorSettingsRestPlacement, MotorSettingsRestoreGate,
    MotorSettingsRestoreTarget, MotorSettingsRestoreWatermark, MotorSettingsRow,
    MotorSettingsRowStatus, MotorSettingsRows, MotorSettingsState,
    MotorSettingsTorqueEvidence, MotorSettingsWatermark, MOTOR_SETTINGS_MATCH_AGE_MS,
    MOTOR_SETTINGS_MAX_ROWS, MOTOR_SETTINGS_RESTORE_WATERMARK_KEY,
    MOTOR_SETTINGS_SWEEP_DEADLINE_MS, MOTOR_SETTINGS_SWEEP_PERIOD_MS,
};

mod observation;
pub mod arm_ui;
pub use observation::{ArmObservation, CanLinkState, CanObservation, JogCause, JogEcho, ToolIoObservation};

mod safe_hold;
pub use safe_hold::{SafeHoldObservation, SafeHoldReason, SafeHoldTorqueEvidence};
mod feetech_limits; pub use feetech_limits::{FeetechLimitJoint, FeetechLimitRefusal, FeetechServoLimits, FeetechSetting, FeetechSettingMismatch, FEETECH_POSITION_OUTSIDE_LIMITS};
mod position_inhibit; pub use position_inhibit::{BlockingLiveJointDetail, GoalWriteOverrunMetrics, IsolatedAxisRecord, PositionInhibitReason, PositionInhibitRecord, PositionInhibitRefusalDetails, PositionInhibitRefusalKind, PositionInhibitsObservation, RecoveryNotReadyReason, RecoveryPrerequisites, TorqueSampleSource, FEETECH_POSITION_INHIBITED_CODE};

/// Hardware enable state confirmed by fresh telemetry, not by a successful write.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum EnableState {
    Enabled,
    Disabled,
    #[default]
    Unknown,
}

/// Telemetry and command features implemented by a driver in its active mode.
/// A false feedback flag means the numeric placeholder is not a measurement.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DriverCapabilities {
    pub velocity_feedback: bool,
    pub torque_feedback: bool,
    pub temperature_feedback: bool,
    pub torque_feedforward: bool,
    pub enable_feedback: bool,
    #[serde(default)]
    pub load_feedback: bool,
}

/// Outcome of a mapping-range check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RangeCheckStatus {
    /// Every motor answered and its ranges equal the configured ones.
    Passed,
    /// At least one motor reports a different range: arming is refused.
    Mismatch,
    /// At least one motor did not answer: the configured ranges are used unverified.
    Unverified,
}

/// Registers read from one motor by the range check.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointRangeReading {
    /// 1-based joint number.
    pub joint: usize,
    pub motor_id: u16,
    pub status: RangeCheckStatus,
    /// CTRL_MODE register (1 = MIT, 2 = POS_VEL); None without a reply.
    pub ctrl_mode: Option<u32>,
    /// PMAX / VMAX / TMAX read from the motor; None without a reply.
    pub reported: Option<[f32; 3]>,
    /// PMAX / VMAX / TMAX the driver decodes and encodes this joint with.
    pub configured: [f32; 3],
}

/// Startup check of the motors' mapping ranges (published as `driver_range_check`).
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub struct DriverRangeCheck {
    pub status: RangeCheckStatus,
    pub message: String,
    pub joints: Vec<JointRangeReading>,
    /// Time the check took (ms).
    pub duration_ms: u64,
}

crate::fieldwise_clone!(DriverRangeCheck { status, message, joints, duration_ms });



/// `Clone` whose `clone_from` copies field by field, so `String` / `Vec` / `Option` fields
/// reuse their memory: the control tick fills its published observation in place without
/// allocating while the shape does not change (armd 1.6 RT core). Every field must be
/// listed (a missing one does not compile).
#[macro_export]
macro_rules! fieldwise_clone {
    ($t:ident { $($f:ident),* $(,)? }) => {
        impl Clone for $t {
            fn clone(&self) -> Self { Self { $($f: self.$f.clone()),* } }
            fn clone_from(&mut self, src: &Self) { $(self.$f.clone_from(&src.$f);)* }
        }
    };
}

mod joints;
pub use joints::{
    ArmJoints, FollowingErrorPolicy, JointLimit, JointState, MAX_MOTION_DOF, PlanningScope,
    RestingPosePolicy,
};

mod workspace;
pub use workspace::{
    CAMERA_BODY_DEFAULT_M, CameraMount, GravityModel, KeepoutBox, KinematicsModel, LinkCapsule,
    MAX_KEEPOUT_BOXES, MAX_LINK_CAPSULES, MAX_SELF_COLLISION_PAIRS, Q_UNIT_TOL, WorkspacePolicy,
    unit_quaternion,
};

mod gripper;
pub use gripper::{
    DEFAULT_CLOSE_SPEED_RAD_S, GraspWidthCheck, GripperPolicy, HoldingDetection, HoldingMode,
    JawOpening, check_grasp_width, validate_effective_gripper_policy,
    validate_effective_gripper_policy_ex, validate_effective_gripper_policy_with_mode,
};

mod actuator;
pub use actuator::{
    DamiaoGripperDrive, DamiaoGripperMode, DamiaoRange, GRAVITY_DIRECTION_MIN_NM,
    GravityCompPolicy,
};

mod arm_config;
pub use arm_config::{
    ARM_PROFILE_VERSION, ArmConfig, DEFAULT_REST_POSE_TOLERANCE_RAD,
    DEFAULT_SERVO_MAX_LEAD_RAD, HardwareInfo, POSVEL_LAG_GAIN, SpeedCap,
};
pub use crate::motor_mode::{
    ControlMode as MotorControlMode, ImpedanceLimits, JointControlModeConfig, ModeLimits,
    PositionForceLimits, PositionLimits, PositionVelocityLimits, ResolvedJointMode, VendorBinding,
    VendorCapability, VENDOR_CAPABILITIES,
};
pub use crate::tracking::{JointTrackingConfig, JointTrackingJoint, TrackingStrategy};

mod obs_types;
pub use obs_types::{
    ControlMode, EffectiveOwner, GravityCompExit, GravityCompObservation, GripperBaselineObs,
    GripperObs, GripperZeroObservation, HolderLabel, ModeReason, MotorError, OwnerReason,
    PolicyObservation, SchemaField, TcpState,
};
pub(crate) use obs_types::{SafetyTextSpare, WorkspaceViolationSpare};

mod capabilities;
mod servo_id;
pub use servo_id::ServoIdentificationProfile;
pub use capabilities::{Capabilities, GraspBackendCapability, PolicyRuntimeCapabilities, TeachCapabilities, VisionCapabilities, CAPABILITIES_VERSION, TEACH_VERSION, VISION_MODE_ENDPOINT};

mod calibration_tools;
pub use calibration_tools::{
    CalibrationToolInfo, CalibrationToolSpec, CalibrationTools, GripperCalibrationTool,
    MOTOR_ZERO_MAX_OFFSET_DEG, MOTOR_ZERO_VERIFY_MRAD, MotorZeroSupport, MotorZeroTool,
    ObservationSchema, ZeroPoseDoc, ZeroReference, valid_tool_id,
};

#[cfg(test)]
mod in_memory_model_tests;
