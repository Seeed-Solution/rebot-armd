/// Stack-only, `Copy` hold target passed into `ModeSwitch` watchdog holds (zero heap alloc).
/// Preserves exact MIT `(position, velocity, kp, kd, torque)` parameters for axes verified in
/// `Impedance` mode while axes verified in `PositionVelocity` use `position`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeSwitchHoldTarget {
    pub position: f32,
    pub velocity: f32,
    pub kp: f32,
    pub kd: f32,
    pub torque: f32,
    pub is_mit: bool,
}

impl ModeSwitchHoldTarget {
    #[inline]
    pub const fn position(position: f32) -> Self {
        Self {
            position,
            velocity: 0.0,
            kp: 0.0,
            kd: 0.0,
            torque: 0.0,
            is_mit: false,
        }
    }

    #[inline]
    pub const fn mit(position: f32, velocity: f32, kp: f32, kd: f32, torque: f32) -> Self {
        Self {
            position,
            velocity,
            kp,
            kd,
            torque,
            is_mit: true,
        }
    }

    #[inline]
    pub fn to_joint_target(self) -> JointTarget {
        if self.is_mit {
            JointTarget::mit(self.position, self.velocity, self.kp, self.kd, self.torque)
        } else {
            JointTarget::position(self.position)
        }
    }
}

/// Desired control target for a single joint
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointTarget {
    /// Target position in radians
    pub position: f32,
    /// Target velocity in rad/s (optional)
    pub velocity: Option<f32>,
    /// Target feedforward torque in Nm (optional)
    pub torque: Option<f32>,
    /// Position stiffness gain Kp (optional, used in impedance/MIT control)
    pub kp: Option<f32>,
    /// Velocity damping gain Kd (optional, used in impedance/MIT control)
    pub kd: Option<f32>,
}

impl JointTarget {
    /// Create a pure position target
    pub fn position(position: f32) -> Self {
        Self {
            position,
            velocity: None,
            torque: None,
            kp: None,
            kd: None,
        }
    }

    /// Create an MIT/impedance control target
    pub fn mit(position: f32, velocity: f32, kp: f32, kd: f32, torque: f32) -> Self {
        Self {
            position,
            velocity: Some(velocity),
            torque: Some(torque),
            kp: Some(kp),
            kd: Some(kd),
        }
    }
}

/// Errors occurring at the unified driver layer
/// Transport failure kind stored inline in [`MitFenceTripReason`] (zero heap allocation).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxFailKind {
    WouldBlock,
    Enobufs,
    Timeout,
    Other,
}

impl TxFailKind {
    #[inline]
    fn from_transport(e: &TransportError) -> Self {
        match e {
            TransportError::WouldBlock => Self::WouldBlock,
            TransportError::NoBufferSpace => Self::Enobufs,
            TransportError::Timeout => Self::Timeout,
            _ => Self::Other,
        }
    }
}

impl std::fmt::Display for TxFailKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WouldBlock => f.write_str("Operation would block"),
            Self::Enobufs => f.write_str("Transmit queue full (ENOBUFS)"),
            Self::Timeout => f.write_str("Timeout error"),
            Self::Other => f.write_str("transport error"),
        }
    }
}

/// Inline zero-allocation reason that tripped the Damiao MIT deadline fence.
/// Formatted to a `String` only outside the RT tick (`Display` / `ArmDriver::mit_fence_trip`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MitFenceTripReason {
    FeedbackStale { joint: u8, age: Option<Duration>, deadline: Duration },
    OutputGap { gap: Duration, deadline: Duration },
    RxBacklog { frames: u16 },
    EstopBeforeBatch { total_joints: u8 },
    EstopDuringBatch { completed_joints: u8, total_joints: u8 },
    EstopBetweenAttempts { joint: u8, completed_joints: u8, total_joints: u8 },
    EstopBeforeFlush { total_joints: u8 },
    EstopAfterFlush { total_joints: u8 },
    TxBackpressuredBeforeBatch,
    TxBudgetExceededPreflight { needed: u16, remaining: u16, max: u16 },
    TxBudgetDeadlineBeforeBatch,
    TxBudgetExhausted { completed_joints: u8, total_joints: u8 },
    TargetUnavailable { joint: u8, completed_joints: u8, total_joints: u8 },
    TransmitFailed { joint: u8, completed_joints: u8, total_joints: u8, kind: TxFailKind },
    FlushFailed { kind: TxFailKind },
    PreflightRejected,
}

impl std::fmt::Display for MitFenceTripReason {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::FeedbackStale { joint, age, deadline } => {
                write!(f, "joint {joint} feedback age {age:?} reached {deadline:?}")
            }
            Self::OutputGap { gap, deadline } => {
                write!(f, "gap between dynamic outputs {gap:?} reached {deadline:?}")
            }
            Self::RxBacklog { frames } => {
                write!(f, "RX backlog: queue not drained after {frames} frames")
            }
            Self::EstopBeforeBatch { total_joints } => {
                write!(f, "E-stop before the batch (0 of {total_joints} joints)")
            }
            Self::EstopDuringBatch { completed_joints, total_joints } => {
                write!(f, "E-stop during the batch after {completed_joints} of {total_joints} joints")
            }
            Self::EstopBetweenAttempts { joint, completed_joints, total_joints } => {
                write!(f, "E-stop between transmit attempts to joint {joint} after {completed_joints} of {total_joints} joints")
            }
            Self::EstopBeforeFlush { total_joints } => {
                write!(f, "E-stop before target batch flush after {total_joints} of {total_joints} joints")
            }
            Self::EstopAfterFlush { total_joints } => {
                write!(f, "E-stop during final transmit or flush after {total_joints} of {total_joints} joints")
            }
            Self::TxBackpressuredBeforeBatch => {
                f.write_str("TX pass already backpressured before MIT batch")
            }
            Self::TxBudgetExceededPreflight { needed, remaining, max } => {
                write!(f, "MIT batch needs {needed} frames, exceeds remaining TX budget ({remaining} of {max})")
            }
            Self::TxBudgetDeadlineBeforeBatch => {
                f.write_str("TX budget deadline expired before MIT batch")
            }
            Self::TxBudgetExhausted { completed_joints, total_joints } => {
                write!(f, "TX budget exhausted after {completed_joints} of {total_joints} joints")
            }
            Self::TargetUnavailable { joint, completed_joints, total_joints } => {
                write!(f, "joint {joint} target unavailable after {completed_joints} of {total_joints} joints")
            }
            Self::TransmitFailed { joint, completed_joints, total_joints, kind } => {
                write!(f, "transmit to joint {joint} failed after {completed_joints} of {total_joints} joints: {kind}")
            }
            Self::FlushFailed { kind } => {
                write!(f, "flush failed: {kind}")
            }
            Self::PreflightRejected => {
                f.write_str("target batch rejected at preflight")
            }
        }
    }
}

/// Machine-readable recovery action attached to all `MOTOR_TIMEOUT_UNSET` refusal shapes.
pub const MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION: &str = "restore_motor_settings";

/// Compatibility repair label attached to `MOTOR_TIMEOUT_UNSET` zero-frame enable refusals.
pub const MOTOR_TIMEOUT_UNSET_REPAIR_HINT: &str =
    "Enable restores it automatically when the motors are disabled; if it still fails, restore motor settings from the cockpit banner or restart the service.";

/// Fixed-size, `Copy` details for a zero-frame `MOTOR_TIMEOUT_UNSET` enable refusal (0 allocs on RT).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MotorTimeoutUnsetInfo {
    /// Bitmask of 0-based joint indices whose `RID_TIMEOUT` did not match configured `expected`.
    pub joint_mask: u32,
    /// Per-joint expected TIMEOUT counts (valid for indices set in `joint_mask`).
    pub expected: [u32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint observed TIMEOUT counts (valid for indices set in `joint_mask`).
    pub observed: [u32; crate::rt_core::mailbox::MAX_DOF],
}

impl MotorTimeoutUnsetInfo {
    #[inline]
    pub const fn empty() -> Self {
        Self {
            joint_mask: 0,
            expected: [0; crate::rt_core::mailbox::MAX_DOF],
            observed: [0; crate::rt_core::mailbox::MAX_DOF],
        }
    }

    #[inline]
    pub fn record(&mut self, joint: usize, expected: u32, observed: u32) {
        if joint < crate::rt_core::mailbox::MAX_DOF {
            self.joint_mask |= 1u32 << joint;
            self.expected[joint] = expected;
            self.observed[joint] = observed;
        }
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.joint_mask == 0
    }

    #[inline]
    pub fn first(&self) -> Option<(usize, u32, u32)> {
        if self.joint_mask == 0 {
            return None;
        }
        let j = self.joint_mask.trailing_zeros() as usize;
        if j < crate::rt_core::mailbox::MAX_DOF {
            Some((j, self.expected[j], self.observed[j]))
        } else {
            None
        }
    }

    pub fn write_summary(&self, f: &mut impl std::fmt::Write) -> std::fmt::Result {
        let mut mask = self.joint_mask;
        let mut first = true;
        while mask != 0 {
            let j = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if j >= crate::rt_core::mailbox::MAX_DOF {
                break;
            }
            if !first {
                f.write_str("; ")?;
            }
            first = false;
            write!(
                f,
                "joint {} TIMEOUT readback mismatch: expected {} counts, observed {} counts",
                j + 1,
                self.expected[j],
                self.observed[j]
            )?;
        }
        if first {
            f.write_str("motor TIMEOUT readback mismatch")?;
        }
        Ok(())
    }
}

impl std::fmt::Display for MotorTimeoutUnsetInfo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.write_summary(f)
    }
}

/// Owned, wire-formatted details for a zero-frame `MOTOR_TIMEOUT_UNSET` refusal (off-RT only).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorTimeoutUnsetDetails {
    pub recovery_action: String,
    pub joints: Vec<String>,
    pub expected: std::collections::BTreeMap<String, u32>,
    pub observed: std::collections::BTreeMap<String, u32>,
    pub repair: String,
    pub message: String,
}

/// Advisory observations from a submitted startup RAM TIMEOUT write.
#[derive(Debug)]
pub struct StartupTimeoutSubmission {
    pub motor_id: u16,
    pub before: Option<u32>,
    pub ack: Option<u32>,
    pub readback: Option<u32>,
    /// A transport or stop error interrupted the advisory exchanges after submission.
    pub interrupted: Option<ArmDriverError>,
}

/// Outcome of one startup reconciliation before ownership handoff.
#[derive(Debug)]
pub enum StartupTimeoutOutcome {
    AlreadyMatches,
    Written(StartupTimeoutSubmission),
    DeliveryUncertain { motor_id: u16, error: ArmDriverError },
}

/// One arm joint for which the driver submitted a startup RAM TIMEOUT write.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StartupTimeoutJointWrite {
    pub joint: usize,
    pub joint_name: String,
    pub motor_id: u16,
    pub counts: u32,
    pub before: Option<u32>,
    pub ack: Option<u32>,
    pub readback: Option<u32>,
}

/// Outcome of startup Damiao RAM `RID_TIMEOUT` reconciliation.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct StartupTimeoutRestoreReport {
    /// True when a deadline or definitive failure interrupted startup reconciliation.
    pub interrupted: bool,
    /// Submitted RAM `0x55` writes with advisory observations. Enable re-verifies TIMEOUT.
    pub written: Vec<StartupTimeoutJointWrite>,
    /// Submitted overwrites of an advisory nonzero mismatch, as (joint, requested, observed).
    pub overwritten: Vec<(usize, u32, u32)>,
    /// Writes attempted with an ambiguous delivery error, as (joint, error).
    pub uncertain: Vec<(usize, String)>,
    /// Arm joints where a pre-send failure or post-submit interruption stopped reconciliation.
    pub failed: Vec<(usize, String)>,
    /// Present when startup restore was skipped before any register write.
    pub skipped_reason: Option<String>,
    /// True when startup causally confirmed all axes physically disarmed (`state == 0`).
    pub disarmed_confirmed: bool,
}

impl std::fmt::Display for MotorTimeoutUnsetDetails {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl MotorTimeoutUnsetDetails {
    /// Single shared formatter for detailed and fallback `MOTOR_TIMEOUT_UNSET` refusals
    /// across REST, legacy WS, executor WS rejections/terminals, and fallback code mapping.
    pub fn format(info: Option<MotorTimeoutUnsetInfo>, joint_names: &[String]) -> Self {
        let mut joints = Vec::new();
        let mut expected = std::collections::BTreeMap::new();
        let mut observed = std::collections::BTreeMap::new();
        let message = match info {
            Some(info) if !info.is_empty() => {
                let mut mask = info.joint_mask;
                while mask != 0 {
                    let j = mask.trailing_zeros() as usize;
                    mask &= mask - 1;
                    if j >= crate::rt_core::mailbox::MAX_DOF {
                        break;
                    }
                    let name = joint_names
                        .get(j)
                        .cloned()
                        .unwrap_or_else(|| format!("J{}", j + 1));
                    expected.insert(name.clone(), info.expected[j]);
                    observed.insert(name.clone(), info.observed[j]);
                    joints.push(name);
                }
                let summary = info.to_string();
                let items: Vec<String> = joints
                    .iter()
                    .map(|name| format!("{name}={}", observed[name]))
                    .collect();
                format!("{summary} ({})", items.join(", "))
            }
            _ => "Motor TIMEOUT readback mismatch; enable refused with zero enable frames.".to_string(),
        };
        Self {
            recovery_action: MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION.to_string(),
            joints,
            expected,
            observed,
            repair: MOTOR_TIMEOUT_UNSET_REPAIR_HINT.to_string(),
            message,
        }
    }

    /// Wire-level `details` JSON object flattened into REST and WS `MOTOR_TIMEOUT_UNSET` replies.
    pub fn to_wire_details(&self) -> serde_json::Value {
        serde_json::json!({
            "recovery_action": self.recovery_action,
            "joints": self.joints,
            "expected": self.expected,
            "observed": self.observed,
            "repair": self.repair,
        })
    }
}

impl MotorTimeoutUnsetInfo {
    pub fn into_details(self, joint_names: &[String]) -> MotorTimeoutUnsetDetails {
        MotorTimeoutUnsetDetails::format(Some(self), joint_names)
    }
}

/// Fixed-size, `Copy` details for a `CTRL_MODE` readback mismatch during enable (0 allocs on RT).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CtrlModeReadbackMismatchInfo {
    /// 0-based joint index from [`ArmDriverError::CtrlModeReadbackMismatch`].
    pub joint: usize,
    pub expected: u32,
    pub observed: u32,
}

impl CtrlModeReadbackMismatchInfo {
    #[inline]
    pub const fn new(joint: usize, expected: u32, observed: u32) -> Self {
        Self { joint, expected, observed }
    }

    /// Public 1-based joint number for wire serialization.
    #[inline]
    pub const fn joint_one_based(self) -> usize {
        self.joint + 1
    }

    /// Nested JSON object `{"joint": <1-based>, "expected": <u32>, "observed": <u32>}`.
    pub fn to_wire_object(self) -> serde_json::Value {
        serde_json::json!({
            "joint": self.joint_one_based(),
            "expected": self.expected,
            "observed": self.observed,
        })
    }

    /// Wire-level `details` JSON object flattened into REST and WS `ENABLE_FAILED` replies.
    pub fn to_wire_details(self) -> serde_json::Value {
        serde_json::json!({
            "ctrl_mode_readback_mismatch": self.to_wire_object(),
        })
    }
}

impl ArmDriverError {
    /// Projects typed `CtrlModeReadbackMismatch` fields without allocation on RT.
    #[inline]
    pub const fn ctrl_mode_readback_mismatch(&self) -> Option<CtrlModeReadbackMismatchInfo> {
        match *self {
            Self::CtrlModeReadbackMismatch { joint, expected, observed } => {
                Some(CtrlModeReadbackMismatchInfo::new(joint, expected, observed))
            }
            _ => None,
        }
    }
}

pub const FEETECH_GOAL_MISMATCH: &str = "FEETECH_GOAL_MISMATCH";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FeetechEnableExpiryPhase {
    Survey,
    Preseed,
    Verify,
}

impl FeetechEnableExpiryPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Survey => "survey",
            Self::Preseed => "preseed",
            Self::Verify => "verify",
        }
    }
}

pub const FEETECH_EXPIRY_MAX_AXES: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FeetechAxisExpiryProof {
    pub servo_id: u8,
    pub reads: u8,
    pair_age_ms_raw: u16,
    pos_age_ms_raw: u16,
}

impl FeetechAxisExpiryProof {
    pub const EMPTY: Self = Self {
        servo_id: 0,
        reads: 0,
        pair_age_ms_raw: u16::MAX,
        pos_age_ms_raw: u16::MAX,
    };

    pub const fn new(
        servo_id: u8,
        reads: u8,
        pair_age_ms: Option<u16>,
        pos_age_ms: Option<u16>,
    ) -> Self {
        Self {
            servo_id,
            reads,
            pair_age_ms_raw: match pair_age_ms {
                Some(ms) if ms < u16::MAX => ms,
                Some(_) => u16::MAX - 1,
                None => u16::MAX,
            },
            pos_age_ms_raw: match pos_age_ms {
                Some(ms) if ms < u16::MAX => ms,
                Some(_) => u16::MAX - 1,
                None => u16::MAX,
            },
        }
    }

    pub const fn pair_age_ms(self) -> Option<u16> {
        if self.pair_age_ms_raw == u16::MAX { None } else { Some(self.pair_age_ms_raw) }
    }

    pub const fn pos_age_ms(self) -> Option<u16> {
        if self.pos_age_ms_raw == u16::MAX { None } else { Some(self.pos_age_ms_raw) }
    }
}

impl Serialize for FeetechAxisExpiryProof {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeStruct;
        let mut s = serializer.serialize_struct("FeetechAxisExpiryProof", 4)?;
        s.serialize_field("servo_id", &self.servo_id)?;
        s.serialize_field("reads", &self.reads)?;
        s.serialize_field("pair_age_ms", &self.pair_age_ms())?;
        s.serialize_field("pos_age_ms", &self.pos_age_ms())?;
        s.end()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FeetechEnableExpiryDiag {
    pub phase: FeetechEnableExpiryPhase,
    pub elapsed_ms: u16,
    pub window_ms: u16,
    pub retries: u8,
    pub release_deferrals: u8,
    pub axis_count: u8,
    pub axes: [FeetechAxisExpiryProof; FEETECH_EXPIRY_MAX_AXES],
}

impl Serialize for FeetechEnableExpiryDiag {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeStruct;
        let count = usize::from(self.axis_count).min(self.axes.len());
        let mut s = serializer.serialize_struct("FeetechEnableExpiryDiag", 6)?;
        s.serialize_field("phase", &self.phase)?;
        s.serialize_field("elapsed_ms", &self.elapsed_ms)?;
        s.serialize_field("window_ms", &self.window_ms)?;
        s.serialize_field("retries", &self.retries)?;
        s.serialize_field("release_deferrals", &self.release_deferrals)?;
        s.serialize_field("axes", &self.axes[..count])?;
        s.end()
    }
}

impl core::fmt::Display for FeetechEnableExpiryDiag {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "[phase={} {}/{}ms retries={} defers={} axes=",
            self.phase.as_str(),
            self.elapsed_ms,
            self.window_ms,
            self.retries,
            self.release_deferrals,
        )?;
        let count = usize::from(self.axis_count).min(self.axes.len());
        for (i, axis) in self.axes[..count].iter().enumerate() {
            if i > 0 {
                f.write_str(",")?;
            }
            write!(f, "{}:{}r@", axis.servo_id, axis.reads)?;
            match axis.pair_age_ms() {
                Some(ms) => write!(f, "{ms}")?,
                None => f.write_str("-")?,
            }
            f.write_str("/")?;
            match axis.pos_age_ms() {
                Some(ms) => write!(f, "{ms}ms")?,
                None => f.write_str("-")?,
            }
        }
        f.write_str("]")
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct FeetechEnableSurveyExpiredInfo {
    pub unreadable_mask: u8,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setting_mismatch: Option<crate::model::FeetechSettingMismatch>,
    pub expiry_diag: FeetechEnableExpiryDiag,
}

impl FeetechEnableSurveyExpiredInfo {
    pub const fn as_limit_refusal(&self) -> crate::model::FeetechLimitRefusal {
        crate::model::FeetechLimitRefusal {
            joints: [None; crate::rt_core::ids::MAX_DOF],
            unreadable_mask: self.unreadable_mask,
            setting_mismatch: self.setting_mismatch,
        }
    }
}

impl core::fmt::Display for FeetechEnableSurveyExpiredInfo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{} {}", self.as_limit_refusal(), self.expiry_diag)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct FeetechGoalMismatchInfo {
    pub servo_id: u8,
    pub register: &'static str,
    pub observed: Option<i32>,
    pub expected: u16,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub expiry_diag: Option<FeetechEnableExpiryDiag>,
}

impl core::fmt::Display for FeetechGoalMismatchInfo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{FEETECH_GOAL_MISMATCH}: Servo {} ", self.servo_id)?;
        if let Some(observed) = self.observed {
            write!(f, "{} reads {observed}, expected {} steps.", self.register, self.expected)?;
        } else {
            write!(f, "{} could not be verified, expected {} steps.", self.register, self.expected)?;
        }
        if let Some(diag) = self.expiry_diag {
            write!(f, " {diag}")?;
        }
        f.write_str(" Protective torque disable requested. Check that torque is off, then power-cycle the servos before retrying Enable.")
    }
}

#[derive(Debug, Error)]
pub enum ArmDriverError {
    #[error("Transport error: {0}")]
    Transport(#[from] TransportError),

    #[error("Protocol error: {0}")]
    Protocol(String),

    #[error("Protocol error: {0}")]
    ProtocolStatic(&'static str),

    #[error("{0}")]
    FeetechPositionOutsideLimits(crate::model::FeetechLimitRefusal),

    #[error("{0}")]
    FeetechEnableSurveyExpired(FeetechEnableSurveyExpiredInfo),

    #[error("{0}")]
    FeetechGoalMismatch(FeetechGoalMismatchInfo),

    #[error("Protocol error: ambiguous duplicate 1-byte register reply from servo {0}")]
    AmbiguousDuplicateReply(u8),

    #[error("Hardware fault: Feetech torque-enable readback failed ({error_code}) on servo {servo_id}")]
    FeetechReadbackFailed { servo_id: u8, error_code: &'static str },

    #[error("Joint count mismatch: expected {expected}, got {actual}")]
    JointCountMismatch { expected: usize, actual: usize },

    #[error("Hardware fault: {0}")]
    HardwareFault(String),

    #[error("Timeout waiting for response from joint {0}")]
    Timeout(u8),

    #[error("Transmit deferred by TX budget or queue backpressure ({pending} frames queued)")]
    TxDeferred { pending: usize },

    #[error("{ESTOP_INHIBITED}")]
    EstopInhibited,

    #[error("motion target dropped: lease generation fenced")]
    LeaseFenced,

    #[error("MIT deadline fence tripped: {0}")]
    MitFenceTripped(MitFenceTripReason),

    #[error("torque transition pending: no target before its confirmation")]
    TorqueTransitionPending,

    #[error("pending TX drain is disabled while the MIT fence is active")]
    PendingTxDisabledUnderMitFence,

    #[error("joint {} position-force mode not confirmed: capped operation unavailable, no frame sent", joint + 1)]
    PosForceModeUnconfirmed { joint: usize },

    #[error("joint {} position-force feedback stale: holding (no motion), no frame sent", joint + 1)]
    PosForceFeedbackStale { joint: usize },

    #[error("joint {} position-force feedback stale before transmit", joint + 1)]
    PosForceFeedbackStaleBeforeTransmit { joint: usize },

    #[error("joint {} position-force feedback stale or target invalid, no frame sent", joint + 1)]
    PosForceTargetUnavailable { joint: usize },

    #[error("joint {} position-force target is not finite, no frame sent", joint + 1)]
    PosForceTargetNotFinite { joint: usize },

    #[error("joint {} position-force speed encodes to 0 on the wire, no frame sent", joint + 1)]
    PosForceSpeedZero { joint: usize },

    #[error("joint {} CTRL_MODE readback: request not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForceReadbackTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: reads {observed}, expected {expected}; capped operation unavailable", joint + 1)]
    CtrlModeReadbackMismatch { joint: usize, expected: u32, observed: u32 },

    #[error("joint {} CTRL_MODE readback: no fresh reply within {timeout_ms} ms; capped operation unavailable", joint + 1)]
    CtrlModeReadbackMissing { joint: usize, timeout_ms: u64 },

    #[error("joint {} CTRL_MODE readback: ambiguous or conflicting reply; capped operation unavailable", joint + 1)]
    CtrlModeReadbackAmbiguous { joint: usize },

    #[error("joint {} CTRL_MODE readback: no fresh measured position for pre-enable hold; capped operation unavailable", joint + 1)]
    PosForcePreEnableRefreshMissing { joint: usize },

    #[error("joint {} CTRL_MODE readback: pre-enable refresh not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForcePreEnableRefreshTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: pre-enable hold refused: needs stationary torque-off feedback (still {still}, torque off {off}, status {status}); capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldUnsafe { joint: usize, still: bool, off: bool, status: u8 },

    #[error("joint {} CTRL_MODE readback: pre-enable hold frame unavailable; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldUnavailable { joint: usize },

    #[error("joint {} TIMEOUT readback mismatch: expected {expected} counts, observed {observed} counts", joint + 1)]
    TimeoutReadbackMismatch { joint: usize, expected: u32, observed: u32 },

    #[error("joint {} TIMEOUT readback: no fresh reply within {timeout_ms} ms", joint + 1)]
    TimeoutReadbackMissing { joint: usize, timeout_ms: u64 },

    #[error("joint {} TIMEOUT readback: ambiguous or conflicting reply", joint + 1)]
    TimeoutReadbackAmbiguous { joint: usize },

    #[error("joint {} TIMEOUT readback: request not sent: {kind}", joint + 1)]
    TimeoutReadbackTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: pre-enable hold not sent: TX budget exhausted; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldBudgetExhausted { joint: usize },

    #[error("joint {} CTRL_MODE readback: pre-enable hold not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldTxFailed { joint: usize, kind: TxFailKind },

    #[error("TX pending queue capacity ({capacity}) exceeded (queued {queued}, new {new})")]
    TxQueueFull { queued: usize, new: usize, capacity: usize },

    #[error("Torque stays on: arm is not proven at resting pose (TORQUE_OFF_WOULD_DROP)")]
    TorqueOffWouldDrop,

    #[error("Torque disable request expired after 1 s while stopped (TORQUE_OFF_WOULD_DROP)")]
    DisableRequestExpired,

    #[error("Hardware fault: mapping range check unverified before budgeted enable")]
    RangeCheckUnverified,

    #[error("No motor register reply (affected joint mask: {joint_mask:#x}). Check motor power and press Enable again.")]
    MotorNoReply { joint_mask: u32 },

    #[error("Motor register verification could not be completed: {0}")]
    EnableRegisterPreflight(&'static str),

    #[error("WATCHDOG_BUDGET_INSUFFICIENT: tx_budget.max_frames ({max_frames}) < required ({required}) for energized watchdog continuity")]
    WatchdogBudgetInsufficient { max_frames: usize, required: usize },

    #[error("WATCHDOG_CONTINUITY_ABORT: failed to service due continuity hold on joint {} within release budget", joint + 1)]
    WatchdogContinuityMissed { joint: usize },

    #[error("Hardware fault: mapping range mismatch before enable")]
    RangeCheckMismatch,

    #[error("Hardware fault: CAN RX buffer not drained before handshake")]
    RxDrainTimeout,

    #[error(
        "Hardware fault: Not all Damiao motors entered enabled state within {} ms: feedback_valid={feedback_valid}, status={:?}",
        DAMIAO_ENABLE_CONFIRM.as_millis(),
        &statuses[..usize::from(*dof)]
    )]
    EnableTimeout {
        feedback_valid: bool,
        statuses: [u8; crate::rt_core::mailbox::MAX_DOF],
        dof: u8,
    },

    #[error(
        "Hardware fault: Joint {joint} (CAN ID 0x{motor_id:X}) reported fault: {}",
        damiao_fault_name(*status).unwrap_or("Motor Hardware Fault")
    )]
    MotorHardwareFault {
        joint: usize,
        motor_id: u16,
        status: u8,
    },

    #[error("Hardware fault: Disable failed to complete; the MIT fence stays")]
    DisableMitFenceUnconfirmed,

    #[error("Enable authority expired before hardware transmit")]
    EnableAuthorityExpired,

    #[error(
        "Hardware fault: joint {} pre-enable freshen failed: no fresh measured position within {} ms (needs fresh stationary feedback: fresh false)",
        joint + 1,
        ENABLE_FRESHEN_TIMEOUT.as_millis()
    )]
    EnableFreshenTimeout { joint: usize },

    #[error(
        "Hardware fault: joint {} pre-enable freshen refused: needs fresh stationary feedback with torque off (fresh true, still {still}, torque off {off}, status {status}); capped operation unavailable",
        joint + 1
    )]
    EnableFreshenUnsafeGripper {
        joint: usize,
        still: bool,
        off: bool,
        status: u8,
    },

    #[error("{}", format_partial_disable(*reason, *applied_mask, *uncertain_mask, *remaining_mask, *dof))]
    PartialDisable {
        reason: PartialDisableReason,
        applied_mask: u64,
        uncertain_mask: u64,
        remaining_mask: u64,
        dof: u8,
    },

    #[error(
        "Hardware fault: joint {} watchdog continuity abort: no control frame transmitted for {} ms during enable (fail-closed before Damiao TIMEOUT expiry)",
        joint + 1,
        age_ms
    )]
    WatchdogContinuityAbort { joint: usize, age_ms: u64 },
}

/// Reason a multi-tick torque-disable sequence aborted after dispatching one or more motors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartialDisableReason {
    Estop,
    Stopped,
    LeaseLost,
    DeadlineExpired,
    MotionBeyondRest { joint: u8 },
    TransportError,
}

fn write_joint_mask_list(f: &mut std::fmt::Formatter<'_>, mask: u64, dof: u8) -> std::fmt::Result {
    f.write_str("[")?;
    let mut first = true;
    let limit = usize::from(dof).min(64);
    for i in 0..limit {
        if (mask & (1u64 << i)) != 0 {
            if !first {
                f.write_str(", ")?;
            }
            first = false;
            write!(f, "J{}", i + 1)?;
        }
    }
    f.write_str("]")
}

struct PartialDisableDisplay {
    reason: PartialDisableReason,
    applied_mask: u64,
    uncertain_mask: u64,
    remaining_mask: u64,
    dof: u8,
}

impl std::fmt::Display for PartialDisableDisplay {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.reason {
            PartialDisableReason::Estop => f.write_str("Torque disable aborted (E-stop mid-sequence); applied ")?,
            PartialDisableReason::Stopped => f.write_str("Torque disable aborted (stop mid-sequence); applied ")?,
            PartialDisableReason::LeaseLost => f.write_str("Torque disable aborted (lease lost mid-sequence); applied ")?,
            PartialDisableReason::DeadlineExpired => f.write_str("Torque disable aborted (deadline expired mid-sequence); applied ")?,
            PartialDisableReason::MotionBeyondRest { joint } => {
                write!(f, "Torque disable aborted (J{} moved beyond rest tolerance); applied ", usize::from(joint) + 1)?;
            }
            PartialDisableReason::TransportError => f.write_str("Torque disable aborted (transport error mid-sequence); applied ")?,
        }
        write_joint_mask_list(f, self.applied_mask, self.dof)?;
        f.write_str(", uncertain ")?;
        write_joint_mask_list(f, self.uncertain_mask, self.dof)?;
        f.write_str(", not attempted ")?;
        write_joint_mask_list(f, self.remaining_mask, self.dof)
    }
}

fn format_partial_disable(
    reason: PartialDisableReason,
    applied_mask: u64,
    uncertain_mask: u64,
    remaining_mask: u64,
    dof: u8,
) -> PartialDisableDisplay {
    PartialDisableDisplay {
        reason,
        applied_mask,
        uncertain_mask,
        remaining_mask,
        dof,
    }
}
