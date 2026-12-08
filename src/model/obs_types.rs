use serde::{Deserialize, Serialize};

/// Cartesian TCP pose and orientation of the end link in the base frame.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TcpState {
    pub xyz_m: [f32; 3],
    pub rpy_rad: [f32; 3],
    pub quat_wxyz: [f32; 4],
}

/// Gripper state observation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GripperObs {
    pub joint: usize,
    pub rad: f32,
    pub fraction: f32,
    pub opening_m: Option<f32>,
    pub stalled: bool,
    /// The stall latch was set by the torque cap (`gripper_policy.max_close_torque_nm`) and holds.
    #[serde(default)]
    pub force_limited: bool,
    /// Torque cap trips since start.
    #[serde(default)]
    pub force_limit_trips: u64,
    /// Learned free-motion torque of the jaw (`crate::gripper_baseline`); absent from older armd.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub baseline: Option<GripperBaselineObs>,
}

/// `observation.gripper.baseline`: state of the learned free-motion torque baseline.
/// Stored inline (`HolderLabel`) so `fill_observation` does zero heap allocations per tick.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct GripperBaselineObs {
    /// `"unlearned"`, `"learning"` or `"learned"`.
    pub state: HolderLabel,
    /// Unloaded moves learned per direction.
    pub close_moves: u64,
    pub open_moves: u64,
    /// Moves with a position bin rejected as an outlier (not learned).
    pub rejected_moves: u64,
    /// Last grasp contact verdict: torque, threshold, baseline and margin (|τ| − baseline).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_contact: Option<crate::gripper_baseline::ContactInfo>,
}

/// A short label stored inline (at most [`HolderLabel::CAPACITY`] bytes): a lease holder's
/// label (the limit `acquire_lease` enforces), a policy stop reason, a gravity-compensation
/// phase. Copying, setting and clearing it never allocate or free.
/// Serializes as a JSON string; a longer string is cut at a character boundary.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct HolderLabel {
    len: u8,
    buf: [u8; HolderLabel::CAPACITY],
}

impl HolderLabel {
    pub const CAPACITY: usize = 128;

    /// `s`, cut at the last character boundary within [`Self::CAPACITY`] bytes.
    pub fn new(s: &str) -> Self {
        let mut n = s.len().min(Self::CAPACITY);
        while !s.is_char_boundary(n) { n -= 1; }
        let mut buf = [0u8; Self::CAPACITY];
        buf[..n].copy_from_slice(&s.as_bytes()[..n]);
        Self { len: n as u8, buf }
    }

    /// Exact inline copy when `s` fits within [`Self::CAPACITY`] bytes; `None` if longer
    /// (fail-closed for identity comparisons where truncation could alias two IDs).
    pub fn try_new(s: &str) -> Option<Self> {
        if s.len() > Self::CAPACITY {
            return None;
        }
        let mut buf = [0u8; Self::CAPACITY];
        buf[..s.len()].copy_from_slice(s.as_bytes());
        Some(Self { len: s.len() as u8, buf })
    }

    pub fn as_str(&self) -> &str {
        // SAFETY-free: `new` copies a prefix ending at a char boundary of a `str`
        std::str::from_utf8(&self.buf[..usize::from(self.len)]).unwrap_or_default()
    }
}

impl Default for HolderLabel {
    fn default() -> Self { Self { len: 0, buf: [0; Self::CAPACITY] } }
}

impl std::ops::Deref for HolderLabel {
    type Target = str;
    fn deref(&self) -> &str { self.as_str() }
}

impl From<&str> for HolderLabel {
    fn from(s: &str) -> Self { Self::new(s) }
}

impl From<String> for HolderLabel {
    fn from(s: String) -> Self { Self::new(&s) }
}

impl From<&String> for HolderLabel {
    fn from(s: &String) -> Self { Self::new(s) }
}

impl AsRef<str> for HolderLabel {
    fn as_ref(&self) -> &str { self.as_str() }
}

impl std::fmt::Debug for HolderLabel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { std::fmt::Debug::fmt(self.as_str(), f) }
}

impl std::fmt::Display for HolderLabel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str(self.as_str()) }
}

impl PartialEq<str> for HolderLabel {
    fn eq(&self, other: &str) -> bool { self.as_str() == other }
}

impl PartialEq<&str> for HolderLabel {
    fn eq(&self, other: &&str) -> bool { self.as_str() == *other }
}

impl PartialEq<HolderLabel> for &str {
    fn eq(&self, other: &HolderLabel) -> bool { *self == other.as_str() }
}

impl PartialEq<String> for HolderLabel {
    fn eq(&self, other: &String) -> bool { self.as_str() == other.as_str() }
}

impl PartialEq<HolderLabel> for String {
    fn eq(&self, other: &HolderLabel) -> bool { self.as_str() == other.as_str() }
}

impl Serialize for HolderLabel {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> { s.serialize_str(self.as_str()) }
}

impl<'de> Deserialize<'de> for HolderLabel {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let s = String::deserialize(d)?;
        Ok(Self::new(&s))
    }
}

/// Reusable heap `String` buffer parked on an [`ArmObservation`] slot while `safety_state`
/// does not own a string (`Idle`, `Armed`, `EStop`, `ThermalTrip`, `BusLoss`, `WatchdogTimeout`).
/// Ignored by `PartialEq` and `serde`; cloned empty for off-thread snapshots so only RT
/// triple-buffer slots carry preallocated capacity.
#[derive(Debug, Default)]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) struct SafetyTextSpare(pub(super) String);

impl PartialEq for SafetyTextSpare {
    fn eq(&self, _other: &Self) -> bool { true }
}

impl Clone for SafetyTextSpare {
    fn clone(&self) -> Self { Self(String::new()) }
    fn clone_from(&mut self, _source: &Self) {}
}

/// Reusable preallocated [`crate::kinematics::WorkspaceViolationDetail`] parked on an
/// [`ArmObservation`] slot while `workspace_violation` is `None`, so RT `fill_observation`
/// transitions perform 0 heap allocations or frees. Ignored by `PartialEq` and `serde`.
#[derive(Debug, Default)]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) struct WorkspaceViolationSpare(pub(super) Option<crate::kinematics::WorkspaceViolationDetail>);

impl PartialEq for WorkspaceViolationSpare {
    fn eq(&self, _other: &Self) -> bool { true }
}

impl Clone for WorkspaceViolationSpare {
    fn clone(&self) -> Self { Self(None) }
    fn clone_from(&mut self, _source: &Self) {}
}

/// Effective control-loop owner reported in observations and diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectiveOwner {
    /// Legacy supervisor-lock control loop.
    #[default]
    Legacy,
    /// Ownership transfer to the RT executor is in flight.
    Transferring,
    /// Synchronous RT executor (`armd-control`) owning `ArmCore` and the actuator bus.
    Executor,
    /// Executor ownership failed (e.g. detached SAFE-HOLD writer retains the driver).
    Failed,
}

impl EffectiveOwner {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Legacy => "legacy",
            Self::Transferring => "transferring",
            Self::Executor => "executor",
            Self::Failed => "failed",
        }
    }
}

/// Why the daemon is running under its current `effective_owner`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum OwnerReason {
    /// Default / test supervisor constructed directly without startup owner resolution.
    #[default]
    Default = 0,
    /// Selected explicitly via CLI `--owner`.
    ExplicitCli = 1,
    /// Selected explicitly via `ARMD_RT_OWNER`.
    ExplicitEnv = 2,
    /// Selected explicitly via config (`arm.armd_owner`).
    ExplicitConfig = 3,
    /// Automatic selection chose `executor` for a qualified follower and profile (`rebot-dm` or `mock`).
    AutoQualified = 4,
    /// Automatic selection fell back to `legacy` because the follower is not qualified for the RT executor.
    AutoFallbackUnqualifiedFollower = 5,
    /// Automatic selection fell back to `legacy` because the profile enables MIT joint tracking.
    AutoFallbackMitProfile = 6,
    /// Automatic selection fell back to `legacy` because the profile DOF exceeds the RT executor limit.
    AutoFallbackDofLimit = 7,
    /// Executor startup failed recoverably on real hardware and handed back to `legacy` holding (DRV-F1).
    StartupFallbackToLegacy = 8,
    /// Executor startup failed while a detached SAFE-HOLD writer retained the driver (B4 / `OWNER_FAILED`).
    StartupFailedDetachedSafeHold = 9,
}

impl OwnerReason {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::ExplicitCli => "explicit_cli",
            Self::ExplicitEnv => "explicit_env",
            Self::ExplicitConfig => "explicit_config",
            Self::AutoQualified => "auto_qualified",
            Self::AutoFallbackUnqualifiedFollower => "auto_fallback_unqualified_follower",
            Self::AutoFallbackMitProfile => "auto_fallback_mit_profile",
            Self::AutoFallbackDofLimit => "auto_fallback_dof_limit",
            Self::StartupFallbackToLegacy => "startup_fallback_to_legacy",
            Self::StartupFailedDetachedSafeHold => "startup_failed_detached_safe_hold",
        }
    }

    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::ExplicitCli,
            2 => Self::ExplicitEnv,
            3 => Self::ExplicitConfig,
            4 => Self::AutoQualified,
            5 => Self::AutoFallbackUnqualifiedFollower,
            6 => Self::AutoFallbackMitProfile,
            7 => Self::AutoFallbackDofLimit,
            8 => Self::StartupFallbackToLegacy,
            9 => Self::StartupFailedDetachedSafeHold,
            _ => Self::Default,
        }
    }

    pub const fn is_fallback(self) -> bool {
        matches!(
            self,
            Self::AutoFallbackUnqualifiedFollower
                | Self::AutoFallbackMitProfile
                | Self::AutoFallbackDofLimit
                | Self::StartupFallbackToLegacy
                | Self::StartupFailedDetachedSafeHold
        )
    }
}

/// Policy runtime execution state published in `observation.policy`.
#[derive(Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PolicyObservation {
    pub active: bool,
    pub action_id: u64,
    pub policy_id: String,
    pub artifact_digest: String,
    pub backend: String,
    pub mode: String,
    pub steps: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_input_age_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_vision_age_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vision_frame_id: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_shadow_target: Option<Vec<f32>>,
    /// Inline (no allocation or free when the tick sets or clears it).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stop_reason: Option<HolderLabel>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub residual_enabled: bool,
}

crate::fieldwise_clone!(PolicyObservation { active, action_id, policy_id, artifact_digest, backend, mode, steps, last_input_age_ms, last_vision_age_ms, vision_frame_id, last_shadow_target, stop_reason, residual_enabled });

impl PolicyObservation {
    /// Preallocated empty `PolicyObservation` reused by `armd-control` spares (0 RT alloc/free).
    pub fn preallocated_rt() -> Self {
        Self {
            active: false,
            action_id: 0,
            policy_id: String::with_capacity(HolderLabel::CAPACITY),
            artifact_digest: String::with_capacity(HolderLabel::CAPACITY),
            backend: String::with_capacity(64),
            mode: String::with_capacity(16),
            steps: 0,
            last_input_age_ms: None,
            last_vision_age_ms: None,
            vision_frame_id: None,
            last_shadow_target: None,
            stop_reason: None,
            residual_enabled: false,
        }
    }
}

/// Gripper zero state published in `observation.gripper_zero`.
#[derive(Debug, Serialize, Deserialize, PartialEq)]
pub struct GripperZeroObservation {
    /// `ok`, `out_of_range`, `checked`, or `calib_invalid`.
    pub state: String,
    pub j7: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset_rad: Option<f32>,
}

crate::fieldwise_clone!(GripperZeroObservation { state, j7, offset_rad });

/// A motor fault code reported in the motor's feedback (`observation.motor_errors`).
#[derive(Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct MotorError {
    pub code: u8,
    pub name: std::borrow::Cow<'static, str>,
}

crate::fieldwise_clone!(MotorError { code, name });

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ControlMode {
    #[default]
    Position,
    GravityComp,
}

/// A code with a human-readable message (entry blocker or exit reason).
/// Inline storage keeps observation publishing (`fill_observation`) allocation-free on the control thread.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ModeReason {
    pub code: crate::safety::BoundedText<48>,
    pub message: crate::safety::BoundedText<256>,
}

/// Why the last gravity-compensation session ended.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct GravityCompExit {
    pub code: HolderLabel,
    pub message: HolderLabel,
    /// Observation timestamp of the exit (s).
    pub at: f64,
}

/// Gravity-compensation state published with every observation.
#[derive(Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct GravityCompObservation {
    /// The profile and driver support the mode.
    pub supported: bool,
    /// Why entering is refused right now (None when allowed or already active).
    pub blocker: Option<ModeReason>,
    /// `ramp_in`, `active`, `exiting` or `exit_failed`; None in position mode. Inline (no
    /// allocation or free when the tick sets or clears it).
    pub phase: Option<HolderLabel>,
    /// Feed-forward fade-in progress, 0..1.
    pub ramp: f32,
    pub scale: f32,
    pub damping_kd: Vec<f32>,
    /// Feed-forward torque sent to J1-J6 this tick (N·m).
    pub tau_ff: Vec<f32>,
    pub last_exit: Option<GravityCompExit>,
    /// True while in gravity compensation and the measured pose is outside the active workspace
    /// (any box face, max reach, floor, or keep-out box). Always false outside gravity comp.
    #[serde(default)]
    pub workspace_outside: bool,
    /// Deepest violated workspace constraint identifier while `workspace_outside` is true
    /// (`box_{min,max}_{x,y,z}`, `max_reach`, `floor_z`, or `keepout:<name>`). Inline (0 alloc).
    #[serde(default)]
    pub workspace_edge: Option<HolderLabel>,
    /// Deepest intrusion depth in metres while `workspace_outside` is true.
    #[serde(default)]
    pub workspace_depth_m: Option<f64>,
    /// Inward Cartesian direction back inside the workspace while `workspace_outside` is true.
    #[serde(default)]
    pub workspace_recovery_dir: Option<crate::chain::WorkspaceRecoveryDir>,
}

crate::fieldwise_clone!(GravityCompObservation {
    supported,
    blocker,
    phase,
    ramp,
    scale,
    damping_kd,
    tau_ff,
    last_exit,
    workspace_outside,
    workspace_edge,
    workspace_depth_m,
    workspace_recovery_dir
});

/// Field description in the observation schema
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SchemaField {
    pub name: String,
    pub dtype: String,
    pub shape: Vec<usize>,
    pub unit: Option<String>,
}
