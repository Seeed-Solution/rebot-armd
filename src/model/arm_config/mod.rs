use serde::{Deserialize, Serialize};
use super::*;
use super::gripper::{default_true, is_stock_active_tool, is_true, is_zero_tcp};

mod accessors;
mod builtin;
mod validate;

/// Estimated Damiao POS_VEL lag gain: tracking error ~= v / POSVEL_LAG_GAIN rad at
/// v rad/s. Estimate from the 2026-11 tracking-fault analysis; needs verification
/// on hardware (record |commanded - measured| during presets to fit it).
pub const POSVEL_LAG_GAIN: f32 = 1.5; // measured 2026-11-09: J3 trailed 0.458 rad at a 0.7 rad/s jog

/// Version of the arm profile contract (the `ArmConfig` JSON read by `--config`).
/// A profile without `profile_version` is version 1; armd refuses newer versions.
pub const ARM_PROFILE_VERSION: u32 = 1;

fn default_profile_version() -> u32 {
    1
}

/// Default for [`ArmConfig::servo_max_lead_rad`].
pub const DEFAULT_SERVO_MAX_LEAD_RAD: f32 = 0.2;

fn default_servo_max_lead_rad() -> f32 {
    DEFAULT_SERVO_MAX_LEAD_RAD
}

/// Default for [`ArmConfig::rest_pose_tolerance_rad`]: maximum per-joint deviation from
/// the profile's rest pose that permits torque disable while stopped (E-stop or Fault).
pub const DEFAULT_REST_POSE_TOLERANCE_RAD: f32 = 0.05;

fn default_rest_pose_tolerance_rad() -> f32 {
    DEFAULT_REST_POSE_TOLERANCE_RAD
}

/// Upper bound on planned motion speed (`speed_cap` in the profile). Each entry is
/// applied as min() with the request and with `planned_max_velocity`; absent entries
/// do not cap. Not changeable at runtime.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct SpeedCap {
    /// Cartesian actions: linear speed (m/s).
    pub linear_mps: Option<f32>,
    /// Cartesian actions: angular speed (rad/s).
    pub angular_rps: Option<f32>,
    /// Factor (0, 1] on the planned joint speed cap of every joint except the 7-DOF gripper.
    pub joint_velocity_scale: Option<f32>,
}

impl SpeedCap {
    fn validate(&self) -> Result<(), String> {
        let positive = |v: Option<f32>| v.is_none_or(|x| x.is_finite() && x > 0.0);
        if !positive(self.linear_mps) || !positive(self.angular_rps) || !positive(self.joint_velocity_scale)
            || self.joint_velocity_scale.is_some_and(|x| x > 1.0) {
            return Err("speed_cap: linear_mps and angular_rps positive finite, joint_velocity_scale in (0, 1]".into());
        }
        Ok(())
    }
}

/// Robotic arm hardware/control configuration
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ArmConfig {
    /// Optional profile identifier (e.g. "rebot_b601dm", "rebot_b601rs", "so_arm101").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_id: Option<String>,
    /// Explicit motor vendor binding (`"damiao"`, `"feetech"`, `"robstride"`, `"fashionstar"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vendor: Option<VendorBinding>,
    /// Arm profile contract version; missing in older profiles, which are version 1.
    #[serde(default = "default_profile_version")]
    pub profile_version: u32,
    pub dof: usize,
    pub joint_names: Vec<String>,
    pub limits: Vec<JointLimit>,
    /// Home / park target (joint angles, rad). Derived from `zero_reference` when the profile
    /// has one (then it may be omitted; a conflicting value is rejected).
    #[serde(default)]
    pub home_positions: Vec<f32>,
    pub lease_timeout_ms: u64,
    pub max_temperature: f32,
    pub control_frequency_hz: u32,
    /// None forbids automatic hardware torque release without a calibrated profile.
    #[serde(default)]
    pub resting_pose: Option<RestingPosePolicy>,
    /// Per-joint tolerance (rad) from the profile's rest pose for allowing torque disable while
    /// stopped (E-stop or Fault). Checked on arm joints (excluding the gripper) against fresh
    /// feedback (<= 100 ms). Default: 0.05 rad.
    #[serde(default = "default_rest_pose_tolerance_rad")]
    pub rest_pose_tolerance_rad: f32,
    #[serde(default)]
    pub following_error: FollowingErrorPolicy,
    /// Soft jerk preference; braking/position constraints take precedence.
    #[serde(default)]
    pub max_jerk: Option<f32>,
    #[serde(default)]
    pub gravity_model: Option<GravityModel>,
    /// Joint speed cap (rad/s) for planned motion (jog, home, presets, park).
    /// Applies to every joint except the 7-DOF gripper (index 6).
    /// Keeps POS_VEL lag below the following-error bound. None = no extra cap.
    #[serde(default)]
    pub planned_max_velocity: Option<f32>,
    /// Per-joint speed cap (rad/s) for servo streaming, one entry per joint (`null` =
    /// no cap); the servo step uses min(entry, joint limit). The 7-DOF gripper is
    /// always exempt. None keeps the joint limits.
    #[serde(default)]
    pub servo_max_velocity: Option<Vec<Option<f32>>>,
    /// Servo streaming: the commanded position of every joint except the 7-DOF gripper
    /// stays within this distance of the measured position in the direction of travel
    /// (torque on, fresh feedback). Must be below `following_error.max_error_rad`.
    #[serde(default = "default_servo_max_lead_rad")]
    pub servo_max_lead_rad: f32,
    /// Kinematic model; None disables the workspace check and Cartesian actions.
    #[serde(default)]
    pub kinematics: Option<KinematicsModel>,
    /// Cartesian safety box; None disables the workspace check.
    #[serde(default)]
    pub workspace: Option<WorkspacePolicy>,
    #[serde(default)]
    pub camera_mount: CameraMount,
    /// Gripper action parameters; None disables `/api/v1/action/gripper`.
    #[serde(default)]
    pub gripper_policy: Option<GripperPolicy>,
    /// Tap-to-grasp setup; None disables `/api/v1/action/grasp`.
    #[serde(default)]
    #[cfg(not(target_arch = "wasm32"))]
    pub grasp: Option<crate::grasp::GraspSetup>,
    /// Default detector models of the detection kinds (`POST /api/v1/vision/detector`); None =
    /// the built-in rebot-vision names ([`crate::vision_detector::DetectorDefaults::default`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg(not(target_arch = "wasm32"))]
    pub vision_detectors: Option<crate::vision_detector::DetectorDefaults>,
    /// Gravity compensation (hand-guiding); None means unsupported.
    #[serde(default)]
    pub gravity_comp: Option<GravityCompPolicy>,
    /// Joint tracking compensation (`src/tracking.rs`); None = legacy output path.
    /// A block that is not enabled never rejects the profile (`deserialize_profile_block`).
    #[serde(default, skip_serializing_if = "Option::is_none", deserialize_with = "crate::tracking::deserialize_profile_block")]
    pub joint_tracking: Option<JointTrackingConfig>,
    /// Damiao mapping range per joint (one per DOF). None keeps the single default
    /// range ±12.5 rad, ±30 rad/s, ±18 N·m for every motor.
    #[serde(default)]
    pub damiao_ranges: Option<Vec<DamiaoRange>>,
    /// Damiao gripper drive (ignored without a gripper joint); None: the gripper uses the arm's
    /// POS_VEL base mode without being reported (profiles from before this field).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damiao_gripper: Option<DamiaoGripperDrive>,
    /// Expected Damiao `RID_TIMEOUT` register value per axis in raw counts. Required for
    /// rebot-dm startup, including an explicit 0 for an axis that expects TIMEOUT disabled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_timeout_counts: Option<Vec<Option<u32>>>,
    /// Optional per-joint control-mode declarations with typed limits (length `dof`, each entry
    /// `null` to translate from existing follower/profile settings). Omitting this field keeps
    /// existing behaviour identically.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_mode: Option<Vec<Option<JointControlModeConfig>>>,
    /// Per-tick Damiao CAN TX start-cutoff budget (ms); None uses `DAMIAO_TX_MAX_DURATION` (10 ms).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx_budget_ms: Option<u64>,
    /// Maximum consecutive control ticks with a pending CAN TX deferral before latching
    /// `CAN_TX_STALLED`. Defaults to `ceil(frame_max_age / period) + 1` (4 ticks at 50 Hz with 45 ms).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx_stall_ticks: Option<u32>,
    /// Maximum age of a queued Damiao CAN TX frame in milliseconds (45..=500, default 45).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx_frame_max_age_ms: Option<u64>,
    /// Speed cap for every planned motion (actions, jog, home, park); None = no cap.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_cap: Option<SpeedCap>,
    /// Upper scale factor `(0, 1]` on the WASM Cartesian jog capability caps
    /// (`min(default, speed_cap) * jog_speed_scale_max`); None defaults to 0.3 on Feetech arms, 1.0 otherwise.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jog_speed_scale_max: Option<f64>,
    /// Optional per-joint servo lag model for the WASM jog speed cap; None uses actuator-family defaults.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jog_lag: Option<Box<crate::jog::JogLagPolicy>>,
    /// Optional jog tuning block (`jog.view.wmax` default 0.8 rad/s, `jog.cart.wmax` default 1.5 rad/s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jog: Option<crate::jog::JogProfileConfig>,
    /// Qualified servo identification envelope; required on real followers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub servo_identification: Option<Box<ServoIdentificationProfile>>,
    /// Same-side (backlash-free) final approach (`src/backlash.rs`); None = direct motions.
    #[serde(default, skip_serializing_if = "Option::is_none")] pub backlash_approach: Option<crate::backlash::BacklashApproach>,
    /// Collision guard (`src/collision.rs`); None = defaults, guard off.
    #[serde(default, skip_serializing_if = "Option::is_none")] pub collision: Option<crate::collision::CollisionPolicy>,
    /// Torque-saturation guard (`src/torque_guard.rs`); None = off. Needs `damiao_ranges`
    /// (the per-joint TMAX) when enabled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque_guard: Option<crate::torque_guard::TorqueGuardPolicy>,
    /// Supply power budget (`src/power.rs`): supply-current estimate from motor feedback;
    /// None = off.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_budget: Option<crate::power::PowerBudget>,
    /// Facts about the installed hardware published by `/api/v1/safety/describe`;
    /// None = no wired emergency stop and the default notes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardware: Option<HardwareInfo>,
    /// URDF file for `kinematics` / `gravity_model` = `Urdf`, relative to the profile file's
    /// directory (or absolute). Read once at startup by [`ArmConfig::load_arm_model`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub urdf: Option<String>,
    /// Expected sha256 (hex) of the `urdf` file; startup fails on a mismatch.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub urdf_sha256: Option<String>,
    /// Arm chain inside `urdf` and its joint mapping (src/chain.rs).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chain: Option<crate::chain::ChainSpec>,
    /// Built-in model only: motor -> model (URDF) offset per arm joint J1..J6, model angle =
    /// motor angle + offset (rad). Absent = [`crate::kinematics::B601DM_MODEL_OFFSETS_RAD`].
    /// URDF chains set `chain.joints[].offset_rad` instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_offsets_rad: Option<Vec<f64>>,
    /// Gripper joint index. Absent: the joint after the arm joints when `dof` has one more
    /// joint than the arm model (index 6 for the B601-DM), otherwise none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_joint: Option<usize>,
    /// Feetech STS3215 bus and joint calibration settings.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg(not(target_arch = "wasm32"))]
    pub feetech: Option<crate::protocol::feetech::FeetechConfig>,
    /// RobStride CAN actuator configuration (host_id, per-axis motor_id/model/limits, watchdog).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg(not(target_arch = "wasm32"))]
    pub robstride: Option<crate::protocol::robstride::RobStrideDriverConfig>,
    /// FashionStar UART/RS-485 bus servo configuration (port, baud_rate, joints, half_duplex).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg(not(target_arch = "wasm32"))]
    pub fashionstar: Option<crate::protocol::fashionstar::FashionStarDriverConfig>,
    /// Documentation of the zero pose (every motor at 0) for the motor zero tool; None = no
    /// description (the 3D view still renders the pose).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero_pose: Option<ZeroPoseDoc>,
    /// The physical reference pose of the joint zero (the folded rest pose) in URDF angles;
    /// `home_positions` (and so the park target) follow from it, and the zero tools set the
    /// joint zero so that the arm reads it in this pose (src/joint_zero.rs).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero_reference: Option<ZeroReference>,
    /// The tool the fingertip calibration measures (calibration wizard, src/calibration.rs):
    /// its id and the height of the sticker edge above the tool's lowest point; None = no
    /// known tool (the acceptance then reports sticker-edge heights and sets no table height).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration_tool: Option<CalibrationToolSpec>,
    /// Active tool/gripper identity (stock `"default"` when no `--tool` overlay is applied).
    #[serde(default, skip_deserializing, skip_serializing_if = "is_stock_active_tool")]
    pub active_tool: crate::tool::ActiveToolInfo,
    /// Tool TCP offset in the `end_link` frame (m).
    #[serde(default, skip_serializing_if = "is_zero_tcp")]
    pub tcp_offset: [f64; 3],
    /// Layer 1 of the collision envelope: robot/rail check points in `end_link` frame (m).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub base_check_points_end_m: Vec<[f32; 3]>,
    /// Layer 3 of the collision envelope: permanent tool check points in `end_link` frame (m).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub permanent_tool_check_points_end_m: Vec<[f32; 3]>,
    /// Layer 4 of the collision envelope: transient payload check points in `end_link` frame (m).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub transient_payload_check_points_end_m: Vec<[f32; 3]>,
    /// Physical resting contact point in `end_link` frame (m) for table datum derivation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physical_contact_end_m: Option<[f64; 3]>,
    /// Jaw contact opening gap when closed (m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact_opening_m: Option<f32>,
    /// Whether active tool dynamics are qualified for gravity compensation / feedforward.
    #[serde(default = "default_true", skip_deserializing, skip_serializing_if = "is_true")]
    pub dynamics_qualified: bool,
    /// Enable observation-only `TorqueController` shadow mode on both control owners
    /// (`ARMD_TORQUE_SHADOW=0|false|off|no` overrides to off at startup). Default: `true`.
    #[serde(default = "default_true", skip_serializing_if = "is_true")]
    pub torque_shadow_enabled: bool,
    /// Optional multi-arm cell topology file (`rebot-cell/v1` JSON); None = single-arm mode.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell: Option<String>,
    /// Optional local host ID override within `cell` (`hosts` key); None = auto-identify.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell_host: Option<String>,
    /// Optional cockpit `ui` declaration, validated by [`arm_ui::ArmUi::resolve`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ui: Option<serde_json::Value>,
    /// Arm model built from the fields above (not part of the profile JSON).
    #[serde(skip)]
    pub arm_model: crate::chain::ArmModel,
    /// Native startup digest of non-RT-sized immutable jog inputs, when needed.
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[serde(skip)]
    pub jog_bulk_digest: Option<u64>,
}

/// Profile field `hardware`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct HardwareInfo {
    /// A wired emergency stop that removes motor power is installed.
    #[serde(default)]
    pub physical_estop: bool,
    /// Replaces the default notes when set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notes: Option<Vec<String>>,
}

impl Default for ArmConfig {
    #[allow(clippy::approx_constant)] // joint limits use the rounded values from the motor profile
    fn default() -> Self {
        let dof = 6;
        let joint_names = vec![
            "joint_1".to_string(),
            "joint_2".to_string(),
            "joint_3".to_string(),
            "joint_4".to_string(),
            "joint_5".to_string(),
            "joint_6".to_string(),
        ];

        let limits = vec![
            JointLimit::new("joint_1", -3.14159, 3.14159, 2.0, 5.0),
            JointLimit::new("joint_2", -2.0944, 2.0944, 2.0, 5.0),
            JointLimit::new("joint_3", -2.61799, 2.61799, 2.0, 5.0),
            JointLimit::new("joint_4", -3.14159, 3.14159, 3.0, 8.0),
            JointLimit::new("joint_5", -2.0944, 2.0944, 3.0, 8.0),
            JointLimit::new("joint_6", -6.28318, 6.28318, 4.0, 10.0),
        ];

        let home_positions = vec![0.0; dof];

        Self {
            profile_id: None,
            vendor: None,
            profile_version: ARM_PROFILE_VERSION,
            dof,
            joint_names,
            limits,
            home_positions,
            lease_timeout_ms: 2500,
            max_temperature: 70.0,
            control_frequency_hz: 50,
            resting_pose: None,
            rest_pose_tolerance_rad: DEFAULT_REST_POSE_TOLERANCE_RAD,
            following_error: FollowingErrorPolicy::default(),
            max_jerk: None,
            gravity_model: None,
            planned_max_velocity: None,
            servo_max_velocity: None,
            servo_max_lead_rad: DEFAULT_SERVO_MAX_LEAD_RAD,
            kinematics: None,
            workspace: None,
            camera_mount: CameraMount::default(),
            gripper_policy: None,
            #[cfg(not(target_arch = "wasm32"))] grasp: None,
            #[cfg(not(target_arch = "wasm32"))] vision_detectors: None,
            gravity_comp: None,
            joint_tracking: None,
            damiao_ranges: None,
            damiao_gripper: None,
            expected_timeout_counts: None,
            control_mode: None,
            tx_budget_ms: None,
            tx_stall_ticks: None,
            tx_frame_max_age_ms: None,
            speed_cap: None,
            jog_speed_scale_max: None,
            jog_lag: None,
            jog: None,
            servo_identification: None,
            backlash_approach: None,
            collision: None,
            torque_guard: None,
            power_budget: None,
            hardware: None,
            urdf: None,
            urdf_sha256: None,
            chain: None,
            model_offsets_rad: None,
            gripper_joint: None,
            #[cfg(not(target_arch = "wasm32"))] feetech: None,
            #[cfg(not(target_arch = "wasm32"))] robstride: None,
            #[cfg(not(target_arch = "wasm32"))] fashionstar: None,
            zero_pose: None,
            zero_reference: None,
            calibration_tool: None,
            active_tool: crate::tool::ActiveToolInfo::default(),
            tcp_offset: [0.0; 3],
            base_check_points_end_m: Vec::new(),
            permanent_tool_check_points_end_m: Vec::new(),
            transient_payload_check_points_end_m: Vec::new(),
            physical_contact_end_m: None,
            contact_opening_m: None,
            dynamics_qualified: true,
            torque_shadow_enabled: true,
            cell: None,
            cell_host: None,
            ui: None,
            arm_model: crate::chain::ArmModel::REBOT_DEV_ARM,
            #[cfg(not(target_arch = "wasm32"))]
            jog_bulk_digest: None,
        }
    }
}
