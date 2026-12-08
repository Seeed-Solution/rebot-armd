#[cfg(not(target_arch = "wasm32"))] pub mod api;
#[cfg(not(target_arch = "wasm32"))] pub mod auth;
#[cfg(not(target_arch = "wasm32"))] pub mod calibration;
#[cfg(not(target_arch = "wasm32"))] pub mod calib_hover;
#[cfg(not(target_arch = "wasm32"))] pub mod calibration_sessions;
pub mod backlash;
pub mod cell;
pub mod chain;
pub mod collision;
#[cfg(not(target_arch = "wasm32"))] pub mod depth_measure;
#[cfg(not(target_arch = "wasm32"))] pub mod diagnostics;
#[cfg(not(target_arch = "wasm32"))] pub mod driver;
pub mod dynamics;
#[cfg(not(target_arch = "wasm32"))] pub mod estimate;
#[cfg(not(target_arch = "wasm32"))] pub mod grasp;
#[cfg(not(target_arch = "wasm32"))] pub mod grasp_select;
pub mod gravity;
#[cfg(not(target_arch = "wasm32"))] pub mod gravity_comp;
pub mod gripper_baseline;
pub mod jog;
#[cfg(not(target_arch = "wasm32"))] pub mod gripper_calib;
#[cfg(not(target_arch = "wasm32"))] pub mod keepout;
#[cfg(not(target_arch = "wasm32"))] pub mod joint_zero;
pub mod kinematics;
#[cfg(not(target_arch = "wasm32"))] pub mod macro_action;
#[cfg(not(target_arch = "wasm32"))] pub mod measure_multiview;
#[cfg(not(target_arch = "wasm32"))] pub mod mit;
#[cfg(not(target_arch = "wasm32"))] pub mod motor_zero;
#[cfg(not(target_arch = "wasm32"))] pub mod panic_coord;
#[cfg(not(target_arch = "wasm32"))] pub use ::mview_stereo;
pub mod mjcf_compose;
pub mod model;
mod action_tag;
pub use action_tag::ActionTag;
pub mod motion;
pub mod motor_mode;
#[cfg(not(target_arch = "wasm32"))] pub mod persist;
#[cfg(not(target_arch = "wasm32"))] pub mod place;
#[cfg(all(feature = "policy-runtime", not(target_arch = "wasm32")))] pub mod policy_runtime;
#[cfg(not(target_arch = "wasm32"))] pub mod poses;
pub mod power;
pub mod power_plan;
#[cfg(not(target_arch = "wasm32"))] pub mod protocol;
#[cfg(not(target_arch = "wasm32"))] pub mod recording;
#[cfg(not(target_arch = "wasm32"))] pub mod replay;
pub mod rt_core;
pub mod safety;
#[cfg(not(target_arch = "wasm32"))] pub mod safety_describe;
#[cfg(not(target_arch = "wasm32"))] pub mod sequences;
#[cfg(not(target_arch = "wasm32"))] pub mod servo_identification;
#[cfg(not(target_arch = "wasm32"))] pub mod sim_driver;
#[cfg(not(target_arch = "wasm32"))] pub mod supervisor;
#[cfg(not(target_arch = "wasm32"))] pub mod supervisor_lock;
#[cfg(not(target_arch = "wasm32"))] pub mod teach;
pub mod torque;
pub mod torque_guard;
pub mod tracking;
pub mod tool;
#[cfg(not(target_arch = "wasm32"))] pub mod tool_io;
pub mod trajectory;
pub mod urdf;
#[cfg(not(target_arch = "wasm32"))] pub mod transport;
#[cfg(not(target_arch = "wasm32"))] pub mod vision_detector;
pub mod wasm_api;
pub mod workspace_msg;

#[cfg(not(target_arch = "wasm32"))] pub use api::{create_router, create_router_with_auth};
#[cfg(not(target_arch = "wasm32"))] pub use auth::OperatorAuth;
#[cfg(not(target_arch = "wasm32"))] pub use driver::{
    ArmDriver, ArmDriverError, DamiaoArmDriver, FashionStarArmDriver, FeetechArmDriver,
    HoldPassReport, JointHoldStatus, JointMode, JointTarget, RobStrideArmDriver,
};
pub use cell::{CellCapabilities, CellConfig, CellContext, CellStatusResponse};
pub use gravity::{compute_gravity_torques, GravityError};
#[cfg(not(target_arch = "wasm32"))]
pub use gravity::verify_urdf_sha256;
pub use model::{
    ArmConfig, ArmObservation, BlockingLiveJointDetail, EffectiveOwner, GoalWriteOverrunMetrics,
    IsolatedAxisRecord, JointLimit, JointState, ObservationSchema, OwnerReason,
    PositionInhibitReason, PositionInhibitRecord, PositionInhibitRefusalDetails,
    PositionInhibitRefusalKind, PositionInhibitsObservation, RecoveryPrerequisites,
    TorqueSampleSource, ARM_PROFILE_VERSION, FEETECH_POSITION_INHIBITED_CODE,
};
pub use motor_mode::{
    ControlMode, ImpedanceLimits, JointControlModeConfig, ModeLimits, PositionForceLimits,
    PositionLimits, PositionVelocityLimits, ResolvedJointMode, VendorBinding, VendorCapability,
    VENDOR_CAPABILITIES,
};
#[cfg(not(target_arch = "wasm32"))]
pub use motor_mode::{
    AxisTarget, ModeProgress, ModeSwitch, ModeSwitchEvent, ModeSwitchEventKind, ModeSwitchFailure,
    ModeSwitchIntent, ModeSwitchPlan, ModeSwitchRecovery, ModeSwitchSnapshot, ReleaseBudget,
};
#[cfg(not(target_arch = "wasm32"))] pub use recording::{
    lerobot_arrow_schema, read_frames_from_parquet, write_frames_to_parquet, EpisodeRecorder,
    EpisodeState, RecordFrame,
};
pub use safety::{FaultCode, FaultCodeList, FaultInfo, FaultKind, FaultReason, SafetyError, SafetyManager, SafetyState, StopPolicy};
#[cfg(not(target_arch = "wasm32"))] pub use supervisor::{
    AdmissionStamp, Admitted, ArmError, ArmSupervisor, MotionStartKind, MotionStartOp,
    PreemptError, SupervisorInner, TorqueIntent, STOPPED_HOLD_CONTENTION_ESCALATE_SKIPS,
};
pub use trajectory::{
    MultiJointQuinticTrajectory, QuinticPolynomial, TrajectoryError, TrajectoryPlanner,
    TrajectoryPoint,
};
#[cfg(not(target_arch = "wasm32"))] pub use transport::{
    AsyncTransport, CanFrame, CanRxTime, CanTransport, DriverClock, MockCanTransport, MockClock,
    MockTransport, SerialTransport, SerialTransportConfig, SlcanCodec, SlcanTransport, Transport,
    TransportError,
};

#[cfg(all(not(target_arch = "wasm32"), target_os = "linux"))]
pub use transport::SocketCanTransport;

#[cfg(feature = "testing")]
#[doc(hidden)]
#[path = "api/cockpit/assembler/assemble.rs"]
pub mod cockpit_assembler;
