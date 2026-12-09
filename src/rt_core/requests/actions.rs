//! Action-family RT request kinds, off-thread preparation from published snapshots,
//! single-entry-point owner authority/freshness/admission rules, and macro lifecycle
//! (PR P: spec sections A6 + A7).
//!
//! All seven request kinds share ONE owner-side install function each, called by BOTH
//! the synchronous RT executor (through [`commit_action`]) and the legacy supervisor-lock
//! owner (through the `install_*` functions after off-lock `prepare_*`).

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::backlash;
use crate::grasp::GraspSetup;
use crate::macro_action::{ChildSpec, ChildTicket, MacroRun};
use crate::model::{ArmConfig, HolderLabel, JointLimit, WorkspacePolicy};
use crate::motion::{
    self, ActiveTrajectory, GoalFrame, GripperCommand, GripperMotion, GripperRequest,
    JointPath, LearnMode, MotionError, PathMode, PlanInput, Reference, StepErrorText,
};
use crate::poses::PoseList;
use crate::power::PowerBudget;
use crate::recording::EpisodeStore;
use crate::replay::{self, ReplayInput, ReplayPlan, ReplayRequest};
use crate::rt_core::broker::{
    ActionId, Authority, BootId, Broker, ClientId, CommandRefusalDetail, DeliveryDecision, Descriptor, PlanHandle,
    PlanSlotRef, Reply, RequestId, Stamp,
};
use crate::rt_core::config_iface::ConfigDomain;
use crate::rt_core::ids::ArmId;
use crate::rt_core::mailbox::MAX_DOF;
use crate::rt_core::ops::{
    static_code, tool_digest_hash, CommitCtx, CommitRefusal, Committed, EpisodeRef, PathKind,
    PlanSlot, Primitive,
};
use crate::rt_core::publish::{PublishedOwnerMeta, Snapshot};
use crate::safety::{BoundedText, SafetyError, SafetyState};
use crate::sequences::SequenceStore;
use crate::supervisor::{
    AdmissionStamp, Admitted, ArmError, ArmSupervisor, GripperBaselineCmd, HeldObject,
    JointGoalSnapshot, PreparedQuintic, SupervisorInner, OWNER_EXECUTOR,
};
pub use crate::rt_core::session::{
    admit_internal, ActiveSession, PhaseStepOutcome, PreparedSession, ReleaseCtx,
    SessionAdmitError,
    SessionAuthority, SessionDriver, SessionDriverStats, SessionId, SessionKind, SessionOutcome,
    SessionSlot, SessionState, SessionStep, SessionTerminalReason, SessionTerminalRecord,
    WorkerReply, WorkerReplyError, WorkerTicket,
};
use crate::trajectory::TrajectoryPlanner;

/// Default prepare-to-install deadline window when a caller does not supply an explicit deadline.
pub const DEFAULT_ACTION_DEADLINE: Duration = Duration::from_secs(30);
/// Default short submission deadline for `FinishMacro` so an orchestrator reporting timeout
/// after the parent macro's own deadline elapsed is not rejected by `DEADLINE_EXPIRED`.
pub const DEFAULT_FINISH_DEADLINE: Duration = Duration::from_secs(5);

// ---------------------------------------------------------------------------------------
// Lock-free exact connection-close fence (A1 RT extension)

/// Number of `AtomicU64` words in [`ClosedBitset`] (`1024 * 64 = 65,536` exact IDs: `1..=65535`).
const CLOSED_BITSET_WORDS: usize = 1024;
/// First connection ID handled by the conservative overflow watermark.
pub const CLOSED_BITSET_EXACT_LIMIT: u64 = (CLOSED_BITSET_WORDS as u64) * 64;

/// Lock-free, zero-allocation, zero-overflow closed-connection fence shared between
/// [`Broker`] and [`SupervisorInner`].
///
/// - Connection IDs `1..65536` have **exact** per-ID membership (no false positives on lower
///   still-open connections, O(1) `SeqCst` mark, O(1) `SeqCst` lookup).
/// - Connection ID `0` is never closed (non-WS / internal caller sentinel).
/// - Connection IDs `>= 65536` update `overflow_min_closed` monotonically downward (once non-zero)
///   and fail closed for every `id >= overflow_min_closed` without affecting `1..65536`.
pub struct ClosedBitset {
    bits: Box<[AtomicU64; CLOSED_BITSET_WORDS]>,
    overflow_min_closed: AtomicU64,
}

impl Default for ClosedBitset {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for ClosedBitset {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ClosedBitset")
            .field("overflow_min_closed", &self.overflow_min_closed.load(Ordering::Relaxed))
            .finish()
    }
}

impl ClosedBitset {
    pub fn new() -> Self {
        let words: Vec<AtomicU64> = (0..CLOSED_BITSET_WORDS).map(|_| AtomicU64::new(0)).collect();
        let bits: Box<[AtomicU64; CLOSED_BITSET_WORDS]> =
            words.into_boxed_slice().try_into().expect("exact bitset length");
        Self {
            bits,
            overflow_min_closed: AtomicU64::new(0),
        }
    }

    /// Marks `connection_id` closed with `SeqCst` visibility to `armd-control`.
    pub fn mark_closed(&self, connection_id: u64) {
        if connection_id == 0 {
            return;
        }
        if connection_id < CLOSED_BITSET_EXACT_LIMIT {
            let word = (connection_id / 64) as usize;
            let mask = 1u64 << (connection_id % 64);
            self.bits[word].fetch_or(mask, Ordering::SeqCst);
        } else {
            let mut cur = self.overflow_min_closed.load(Ordering::SeqCst);
            loop {
                let next = if cur == 0 { connection_id } else { cur.min(connection_id) };
                if next == cur {
                    break;
                }
                match self.overflow_min_closed.compare_exchange_weak(
                    cur,
                    next,
                    Ordering::SeqCst,
                    Ordering::SeqCst,
                ) {
                    Ok(_) => break,
                    Err(observed) => cur = observed,
                }
            }
        }
    }

    /// Returns `true` if `connection_id` (`>= 1`) has been marked closed.
    pub fn is_closed(&self, connection_id: u64) -> bool {
        if connection_id == 0 {
            return false;
        }
        if connection_id < CLOSED_BITSET_EXACT_LIMIT {
            let word = (connection_id / 64) as usize;
            let mask = 1u64 << (connection_id % 64);
            (self.bits[word].load(Ordering::SeqCst) & mask) != 0
        } else {
            let min_closed = self.overflow_min_closed.load(Ordering::SeqCst);
            min_closed != 0 && connection_id >= min_closed
        }
    }
}

// ---------------------------------------------------------------------------------------
// Compact Copy request & staged-slot descriptors (A6 + A7)

/// Standalone prepared action family (A6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreparedActionKind {
    MoveToLinear,
    MoveRelativeLinear,
    MoveToJoint,
    MoveRelativeJoint,
    MoveToPose,
    Gripper,
    GripperZeroCheck,
    Replay,
}

impl PreparedActionKind {
    pub fn action_kind_str(self) -> &'static str {
        match self {
            Self::MoveToLinear | Self::MoveToJoint => "move_to",
            Self::MoveRelativeLinear | Self::MoveRelativeJoint => "move_relative",
            Self::MoveToPose => "move_to_pose",
            Self::Gripper => "gripper",
            Self::GripperZeroCheck => "gripper_zero_check",
            Self::Replay => "replay",
        }
    }
}

/// Macro parent kind (A7: the 5 migrated workflow adapters).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacroKind {
    Grasp,
    Place,
    Sequence,
    CalibHover,
    MeasureMultiview,
    GripperCalibrate,
    ServoIdentify,
}

impl MacroKind {
    pub fn action_kind_str(self) -> &'static str {
        match self {
            Self::Grasp => "grasp",
            Self::Place => "place",
            Self::Sequence => "sequence",
            Self::CalibHover => "calib_hover",
            Self::MeasureMultiview => "measure_multiview",
            Self::GripperCalibrate => "gripper_calibrate",
            Self::ServoIdentify => "identify_servo",
        }
    }
}

/// Terminal state requested by [`FinishMacroSpec`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FinishState {
    Done,
    Failed,
    Cancelled,
}

impl FinishState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Done => "done",
            Self::Failed => "failed",
            Self::Cancelled => "cancelled",
        }
    }
}

/// Held-object update requested atomically on macro finish (applied only when the parent
/// is alive and passes the quiescence gate on `FinishState::Done`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HeldUpdate {
    #[default]
    Unchanged,
    Clear,
    Set {
        label: HolderLabel,
        spill_safe: bool,
    },
}

/// Compact `Copy` mirror of [`GripperCommand`] for [`StagedAction::Gripper`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GripperCommandKind {
    Open,
    Close,
    Move,
    Seek,
}

impl From<GripperCommand> for GripperCommandKind {
    fn from(c: GripperCommand) -> Self {
        match c {
            GripperCommand::Open => Self::Open,
            GripperCommand::Close => Self::Close,
            GripperCommand::Move => Self::Move,
            GripperCommand::Seek => Self::Seek,
        }
    }
}

impl From<GripperCommandKind> for GripperCommand {
    fn from(c: GripperCommandKind) -> Self {
        match c {
            GripperCommandKind::Open => Self::Open,
            GripperCommandKind::Close => Self::Close,
            GripperCommandKind::Move => Self::Move,
            GripperCommandKind::Seek => Self::Seek,
        }
    }
}

/// Second-leg same-side approach quintic staged inline (`Copy`, zero-alloc on RT).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StagedQuinticLeg {
    pub target: [f32; MAX_DOF],
    pub duration_s: f64,
    pub power_scale: Option<f64>,
}

/// Learning destination for a staged gripper motion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StagedLearn {
    #[default]
    Opening,
    Calibration,
}

/// Fixed-size action payload staged into [`PlanSlot`] (`Primitive::Action(StagedAction)`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StagedAction {
    /// Prepared linear Cartesian path (samples live in `PlanSlot::path`).
    Cartesian {
        child: Option<ChildSpec>,
        kind: PreparedActionKind,
        dof: u8,
        start: [f32; MAX_DOF],
        measured_start: [f32; MAX_DOF],
        has_measured_start: bool,
        duration_s: f64,
        power_scale: Option<f64>,
        approach_then: Option<StagedQuinticLeg>,
        /// Adaptive arm-only path: enforces quiescent start, no hold filter, exact J7 invariance
        /// across all samples, and owner-side `PathTrajectory::with_hold_j7` lock.
        lock_j7_hold: bool,
    },
    /// Prepared joint-space quintic (`move_to`/`move_relative` `path: "joint"`,
    /// `move_to_pose`, or macro `JointQuinticLimited` child).
    Joint {
        child: Option<ChildSpec>,
        kind: PreparedActionKind,
        dof: u8,
        start: [f32; MAX_DOF],
        v0: [f32; MAX_DOF],
        target: [f32; MAX_DOF],
        requested_target: [f32; MAX_DOF],
        duration_s: f64,
        max_velocity: [f32; MAX_DOF],
        power_scale: Option<f64>,
        settle: bool,
        approach_then: Option<StagedQuinticLeg>,
        /// Optional explicit planning-limit joint mask (`PlanningScope::mask`); `None` disables
        /// planning-only limit enforcement (explicit joint-space commands such as `move_to_pose`
        /// and `sequences`, which keep hard limits).
        checked_joints: Option<u16>,
    },
    /// Prepared standalone or macro-child gripper motion.
    Gripper {
        learn: StagedLearn,
        child: Option<ChildSpec>,
        dof: u8,
        start: [f32; MAX_DOF],
        command: GripperCommandKind,
        fraction: Option<f64>,
        grasp: bool,
        close_torque_nm: Option<f32>,
        speed: f64,
        timeout_s: Option<f64>,
        max_budget_s: Option<f64>,
        extend_pos_force_close_timeout: bool,
        /// `speed_scale` checked against `commissioning_required` off-thread.
        speed_scale: Option<f64>,
    },
    /// Prepared mechanical gripper zero check (`gripper_zero_check`) backed by PR0B
    /// `SessionDriver` (`SessionKind::GripperZeroCheck`) and optional PR C offset store.
    GripperZeroCheck {
        dof: u8,
        start: [f32; MAX_DOF],
        store_offset: bool,
        threshold_rad: f32,
        tool_digest: u64,
        operator_grant: crate::auth::OperatorGrant,
        /// Off-RT staged `ZeroCheckPersistContext` handle (`0` when `store_offset == false`).
        persist_ctx_id: u64,
    },
    /// Prepared episode replay (resampled trajectory lives in `PlanSlot::path`; approach quintic
    /// to frame 0 is pre-planned, power-fitted, and workspace-swept off-thread at prepare time).
    Replay {
        child: Option<ChildSpec>,
        dof: u8,
        start: [f32; MAX_DOF],
        episode: EpisodeRef,
        speed: f32,
        gripper: bool,
        sample_dt: f64,
        duration_s: f64,
        power_scale: Option<f64>,
        approach_duration_s: f64,
        approach_power_scale: Option<f64>,
        tool_digest: u64,
    },
}

impl StagedAction {
    pub fn child(&self) -> Option<&ChildSpec> {
        match self {
            Self::Cartesian { child, .. }
            | Self::Joint { child, .. }
            | Self::Gripper { child, .. }
            | Self::Replay { child, .. } => child.as_ref(),
            Self::GripperZeroCheck { .. } => None,
        }
    }

    pub fn dof_and_start(&self) -> (usize, &[f32; MAX_DOF]) {
        match self {
            Self::Cartesian { dof, start, .. }
            | Self::Joint { dof, start, .. }
            | Self::Gripper { dof, start, .. }
            | Self::GripperZeroCheck { dof, start, .. }
            | Self::Replay { dof, start, .. } => (usize::from(*dof), start),
        }
    }
}

mod begin_macro;
pub use begin_macro::BeginMacroSpec;

/// Request descriptor payload for `FinishMacro` (A7). Reserves ACK/Refused only; triggers
/// emission of the parent's independently reserved terminal after physical quiescence.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinishMacroSpec {
    pub parent: ActionId,
    pub prepared_boot: BootId,
    pub state: FinishState,
    pub code: HolderLabel,
    pub message: StepErrorText,
    pub holding: Option<bool>,
    pub gripper_gap_rad: Option<f32>,
    pub held: HeldUpdate,
    /// Optional revision fences checked atomically on `FinishState::Done` before committing `held`.
    pub check_workspace_revision: bool,
    pub calibration_revision: Option<u64>,
    pub grasp_setup_revision: Option<u64>,
    pub gripper_calib_revision: Option<u64>,
    pub power_budget_revision: Option<u64>,
}

impl FinishMacroSpec {
    pub fn done(parent: ActionId, prepared_boot: BootId) -> Self {
        Self {
            parent,
            prepared_boot,
            state: FinishState::Done,
            code: HolderLabel::default(),
            message: StepErrorText::empty(),
            holding: None,
            gripper_gap_rad: None,
            held: HeldUpdate::Unchanged,
            check_workspace_revision: false,
            calibration_revision: None,
            grasp_setup_revision: None,
            gripper_calib_revision: None,
            power_budget_revision: None,
        }
    }

    pub fn failed(parent: ActionId, prepared_boot: BootId, code: &str, message: &str) -> Self {
        Self {
            parent,
            prepared_boot,
            state: FinishState::Failed,
            code: HolderLabel::new(code),
            message: StepErrorText::new(message),
            holding: None,
            gripper_gap_rad: None,
            held: HeldUpdate::Unchanged,
            check_workspace_revision: false,
            calibration_revision: None,
            grasp_setup_revision: None,
            gripper_calib_revision: None,
            power_budget_revision: None,
        }
    }

    pub fn cancelled(parent: ActionId, prepared_boot: BootId, code: Option<&str>, message: Option<&str>) -> Self {
        Self {
            parent,
            prepared_boot,
            state: FinishState::Cancelled,
            code: code.map(HolderLabel::new).unwrap_or_default(),
            message: message.map(StepErrorText::new).unwrap_or_default(),
            holding: None,
            gripper_gap_rad: None,
            held: HeldUpdate::Unchanged,
            check_workspace_revision: false,
            calibration_revision: None,
            grasp_setup_revision: None,
            gripper_calib_revision: None,
            power_budget_revision: None,
        }
    }
}

/// Action-family broker command carried inside `CommandKind::Action(ActionCommand)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ActionCommand {
    /// A6 standalone prepared action staged in `plan` (reserves ACK/Refused + Terminal).
    InstallPrepared {
        plan: PlanHandle,
        kind: PreparedActionKind,
        prepared_boot: BootId,
        /// Original A1 admission `request_id` (`0` = fall back to broker `RequestId`).
        admission_request_id: u64,
        check_workspace_revision: bool,
        poses_revision: Option<u64>,
        calibration_revision: Option<u64>,
        gripper_calib_revision: Option<u64>,
        power_budget_revision: Option<u64>,
    },
    /// A7 macro parent start (reserves ACK/Refused + Parent Terminal independently).
    BeginMacro(BeginMacroSpec),
    /// A7 macro child install staged in `plan` (reserves ACK/Refused only; parent owns Terminal).
    InstallChild {
        plan: PlanHandle,
        prepared_boot: BootId,
        check_workspace_revision: bool,
        calibration_revision: Option<u64>,
        grasp_setup_revision: Option<u64>,
        gripper_calib_revision: Option<u64>,
        power_budget_revision: Option<u64>,
    },
    /// A7 macro parent finish (reserves ACK/Refused only; triggers parent Terminal).
    FinishMacro(FinishMacroSpec),
}

impl ActionCommand {
    /// Whether this command starts a new top-level action/parent and reserves a Terminal reply.
    pub fn starts_action(&self) -> bool {
        matches!(self, Self::InstallPrepared { .. } | Self::BeginMacro(_))
    }

    /// The plan slot staged for this command, if any.
    pub fn plan(&self) -> Option<PlanHandle> {
        match self {
            Self::InstallPrepared { plan, .. } | Self::InstallChild { plan, .. } => Some(*plan),
            Self::BeginMacro(_) | Self::FinishMacro(_) => None,
        }
    }

    /// Whether this command installs a macro child (retires its slot when the child finishes,
    /// without superseding the parent's `Installed` terminal token).
    pub fn is_child(&self) -> bool {
        matches!(self, Self::InstallChild { .. })
    }
}

/// Submission wrapper for `Submit::Action(ActionSubmit<'a, P>)`.
pub enum ActionSubmit<'a, P> {
    InstallPrepared {
        write: &'a dyn Fn(&mut P),
        kind: PreparedActionKind,
        prepared_boot: BootId,
        admission_request_id: u64,
        check_workspace_revision: bool,
        poses_revision: Option<u64>,
        calibration_revision: Option<u64>,
        gripper_calib_revision: Option<u64>,
        power_budget_revision: Option<u64>,
    },
    BeginMacro(BeginMacroSpec),
    InstallChild {
        write: &'a dyn Fn(&mut P),
        prepared_boot: BootId,
        check_workspace_revision: bool,
        calibration_revision: Option<u64>,
        grasp_setup_revision: Option<u64>,
        gripper_calib_revision: Option<u64>,
        power_budget_revision: Option<u64>,
    },
    FinishMacro(FinishMacroSpec),
}

impl<P> ActionSubmit<'_, P> {
    pub fn starts_action(&self) -> bool {
        matches!(self, Self::InstallPrepared { .. } | Self::BeginMacro(_))
    }
}

// ---------------------------------------------------------------------------------------
// Single-entry-point authority, freshness, and admission rules

/// Unified authority envelope carried from off-thread preparation to owner-side install on
/// BOTH Legacy and RT Executor owners.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActionStamp {
    pub arm: ArmId,
    pub boot: BootId,
    pub admission: AdmissionStamp,
    pub config_revision: u64,
    pub calibration_revision: Option<u64>,
    pub poses_revision: Option<u64>,
    pub sequences_revision: Option<u64>,
    pub grasp_setup_revision: Option<u64>,
    pub gripper_calib_revision: Option<u64>,
    pub power_budget_revision: Option<u64>,
    pub parent_generation: u64,
    pub deadline: Instant,
}

impl ActionStamp {
    /// Converts a broker [`Descriptor`] plus optional domain revisions into an [`ActionStamp`],
    /// preserving original connection identity (`d.stamp.client.0`), original single-use A1
    /// `admission_request_id` (falling back to broker `d.stamp.request.0` when `0`), and
    /// verifying `prepared_boot`.
    #[allow(clippy::too_many_arguments)]
    pub fn from_descriptor(
        d: &Descriptor,
        prepared_boot: BootId,
        admission_request_id: u64,
        calibration_revision: Option<u64>,
        poses_revision: Option<u64>,
        sequences_revision: Option<u64>,
        grasp_setup_revision: Option<u64>,
        gripper_calib_revision: Option<u64>,
        power_budget_revision: Option<u64>,
    ) -> Self {
        // Fail closed if descriptor boot and prepared_boot disagree or either is zero.
        let boot = if prepared_boot == d.stamp.boot && !prepared_boot.is_zero() {
            prepared_boot
        } else {
            BootId(0)
        };
        let admission = if admission_request_id != 0 {
            AdmissionStamp {
                stop_gen: d.stamp.authority.stop_generation,
                estop_epoch: d.stamp.authority.epoch,
                lease_gen: d.stamp.authority.lease_generation,
                connection_id: d.stamp.client.0,
                request_id: admission_request_id,
            }
        } else {
            AdmissionStamp::from_broker_conn(
                d.stamp.authority.stop_generation,
                d.stamp.authority.epoch,
                d.stamp.authority.lease_generation,
                d.stamp.client.0,
                d.stamp.request.0,
            )
        };
        Self {
            arm: d.stamp.arm,
            boot,
            admission,
            config_revision: d.stamp.authority.config_revision,
            calibration_revision,
            poses_revision,
            sequences_revision,
            grasp_setup_revision,
            gripper_calib_revision,
            power_budget_revision,
            parent_generation: d.stamp.authority.parent_generation,
            deadline: d.stamp.deadline,
        }
    }

    /// Derives a child [`ActionStamp`] for a macro sub-motion carrying a fresh single-use
    /// A1 `AdmissionStamp::for_macro_child` while preserving parent authority verbatim.
    pub fn for_child(self, parent: ActionId, deadline: Instant) -> Self {
        Self {
            admission: self.admission.for_macro_child(),
            parent_generation: parent.0,
            deadline,
            ..self
        }
    }

    /// Constructs the corresponding broker [`Authority`].
    pub fn broker_authority(&self) -> Authority {
        Authority {
            lease_generation: self.admission.lease_gen,
            epoch: self.admission.estop_epoch,
            stop_generation: self.admission.stop_gen,
            config_revision: self.config_revision,
            parent_generation: self.parent_generation,
        }
    }
}

/// Owner-side commit clock and target identity passed into the single authority checker.
#[derive(Debug, Clone, Copy)]
pub struct OwnerCheckCtx {
    pub arm: ArmId,
    pub boot: BootId,
    pub now: Instant,
    pub stop_generation: u64,
    /// True on RT executor commits where `commit_feedback_valid()` is enforced.
    pub require_rt_feedback: bool,
}

impl OwnerCheckCtx {
    pub fn from_commit_ctx(ctx: &CommitCtx) -> Self {
        Self {
            arm: ctx.arm,
            boot: ctx.boot,
            now: ctx.now,
            stop_generation: ctx.stop_generation,
            require_rt_feedback: true,
        }
    }

    pub fn for_legacy(inner: &SupervisorInner) -> Self {
        Self {
            arm: inner.core.id(),
            boot: inner.boot_id,
            now: Instant::now(),
            stop_generation: inner.current_stop_gen(),
            require_rt_feedback: false,
        }
    }
}

/// Zero-alloc static refusal code produced by the single owner-side checks, convertible to
/// rich [`ArmError`] on Legacy paths without allocating on RT paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActionRefusal {
    pub code: &'static str,
}

impl ActionRefusal {
    pub const fn new(code: &'static str) -> Self {
        Self { code }
    }

    pub fn from_safety(err: SafetyError) -> Self {
        Self {
            code: static_code(ArmError::Safety(err)),
        }
    }

    pub fn into_arm_error(self, inner: &SupervisorInner) -> ArmError {
        self.into_arm_error_with_epoch(inner.safety.epoch_id())
    }

    pub fn into_arm_error_with_epoch(self, expected_epoch: u64) -> ArmError {
        match self.code {
            "WRONG_TARGET" => ArmError::Rejected {
                status: 409,
                code: "WRONG_TARGET".into(),
                message: "Action was prepared for a different arm or daemon boot".into(),
            },
            "DEADLINE_EXPIRED" => ArmError::Rejected {
                status: 408,
                code: "DEADLINE_EXPIRED".into(),
                message: "Action deadline expired before installation".into(),
            },
            "STOPPED" => ArmError::Safety(SafetyError::Stopped),
            "LEASE_LOST" => ArmError::Safety(SafetyError::LeaseLost),
            "ESTOP_ACTIVE" => ArmError::Safety(SafetyError::EStopActive),
            "EPOCH_MISMATCH" => ArmError::Safety(SafetyError::EpochMismatch {
                expected: expected_epoch,
                received: 0,
            }),
            "PLAN_STALE" => ArmError::Motion(MotionError::PlanStale(
                "state or revision changed while planning".into(),
            )),
            "CALIBRATION_CHANGED" => ArmError::Rejected {
                status: 409,
                code: "CALIBRATION_CHANGED".into(),
                message: "Calibration changed while planning".into(),
            },
            "PARENT_REPLACED" => ArmError::Rejected {
                status: 409,
                code: "PARENT_REPLACED".into(),
                message: "Macro parent action ended or was replaced".into(),
            },
            "CONFIG_BUSY" => ArmError::Rejected {
                status: 409,
                code: "CONFIG_BUSY".into(),
                message: "Configuration change is in progress".into(),
            },
            "FEEDBACK_STALE" => ArmError::Rejected {
                status: 503,
                code: "FEEDBACK_STALE".into(),
                message: "Joint feedback is stale or invalid".into(),
            },
            "J7_FEEDBACK_STALE" => ArmError::RejectedStatic {
                status: 409,
                code: "J7_FEEDBACK_STALE",
                message: "Gripper (J7) position-force feedback is stale (> 100 ms); new gripper targets are refused until fresh feedback returns",
            },
            "MOTION_BUSY" => ArmError::Motion(MotionError::MotionBusy(
                "a motion or macro sub-motion is running".into(),
            )),
            "STAMP_REUSED" | "STALE_ADMISSION" => ArmError::Safety(SafetyError::StampAlreadyConsumed),
            "TERMINALS_BUSY" => ArmError::Safety(SafetyError::TerminalsBusy),
            "TOOL_MISMATCH" => ArmError::Rejected {
                status: 409,
                code: "TOOL_MISMATCH".into(),
                message: "Active tool changed since preparation".into(),
            },
            "UNSUPPORTED" => ArmError::Motion(MotionError::Unsupported(
                "Operation is not supported for this profile or configuration".into(),
            )),
            "INVALID_COMMAND" => ArmError::Motion(MotionError::InvalidCommand(
                "Invalid command parameters".into(),
            )),
            "NOT_ARMED" => ArmError::Safety(SafetyError::NotArmed(SafetyState::Idle)),
            "FAULT_ACTIVE" => ArmError::Safety(SafetyError::FaultActive(
                crate::safety::FaultReason::Other("Fault active".into()),
            )),
            "HANDOVER_SETTLING" => ArmError::Safety(SafetyError::HandoverSettling),
            "COLLISION_HOLD" => ArmError::Safety(SafetyError::CollisionHold(
                "collision hold active".into(),
            )),
            "OBJECT_HELD" => ArmError::Rejected {
                status: 409,
                code: "OBJECT_HELD".into(),
                message: "Gripper holds an object (or its release did not finish); open the gripper fully before the zero check".into(),
            },
            "OPERATOR_REQUIRED" => ArmError::Rejected {
                status: 403,
                code: "OPERATOR_REQUIRED".into(),
                message: "Operator session required for gripper_zero_check (store_offset=true)".into(),
            },
            "SESSION_BUSY" | "TRANSITION_BUSY" | "DISABLE_PENDING" => {
                ArmError::Motion(MotionError::MotionBusy(
                    "another motion, session, or torque transition is running".into(),
                ))
            }
            "IK_UNREACHABLE" => ArmError::Rejected { status: 422, code: "IK_UNREACHABLE".into(), message: "Trajectory exceeds joint planning limits at commit".into() },
            other => begin_macro::map_measurement_refusal(other).unwrap_or_else(|| ArmError::Rejected { status: 409, code: other.into(), message: format!("Action refused: {other}") }),
        }
    }

    /// Translate an RT refusal code and optional per-request planning-limit diagnostic carried
    /// directly in [`Reply::Refused`] into an [`ArmError`].
    pub fn into_arm_error_with_detail(self, expected_epoch: u64, detail: Option<motion::PlanningLimitViolationRt>, limits: Option<&[JointLimit]>) -> ArmError {
        self.into_arm_error_with_workspace(expected_epoch, detail, limits, None)
    }

    /// Like [`Self::into_arm_error_with_detail`], preserving `ws_detail` on `WORKSPACE_VIOLATION`.
    pub fn into_arm_error_with_workspace(
        self, expected_epoch: u64, detail: Option<motion::PlanningLimitViolationRt>,
        limits: Option<&[JointLimit]>, ws_detail: Option<crate::kinematics::WorkspaceViolationDetail>,
    ) -> ArmError {
        if self.code == "WORKSPACE_VIOLATION" {
            if let Some(d) = ws_detail {
                let limit = d.constraint_id.clone().unwrap_or_else(|| "workspace".into());
                return ArmError::Safety(SafetyError::WorkspaceViolation { limit, value: 0.0, bound: 0.0, point: 0, detail: Box::new(d) });
            }
        }
        if self.code == "IK_UNREACHABLE" {
            if let Some(v) = detail { return ArmError::Motion(v.into_motion_error(limits.unwrap_or(&[]), None)); }
        }
        self.into_arm_error_with_epoch(expected_epoch)
    }
}

fn commit_refusal_to_arm_error(inner: &SupervisorInner, r: CommitRefusal) -> ArmError {
    ActionRefusal::new(r.code).into_arm_error_with_workspace(
        inner.safety.epoch_id(),
        r.detail.and_then(CommandRefusalDetail::planning_limit),
        Some(&inner.config.limits),
        inner.workspace_violation.clone(),
    )
}

pub(crate) fn check_cartesian_path_planning_rt(
    inner: &SupervisorInner,
    dof: usize,
    live_q: &[f32],
    samples: &[[f32; MAX_DOF]],
) -> Result<(), CommitRefusal> {
    let scope = crate::model::PlanningScope::arm_only(&inner.config);
    motion::check_start_planning_limits_rt(&live_q[..dof], &inner.config.limits, scope)?;
    if let Some((first, rest)) = samples.split_first() {
        motion::check_start_planning_limits_rt(&first[..dof], &inner.config.limits, scope)?;
        for q in rest {
            motion::check_planning_limits_rt(&q[..dof], &inner.config.limits, scope)?;
        }
    }
    Ok(())
}

/// **Single entry point for authority checks** (boot, arm, deadline, stop generation, epoch,
/// lease generation, domain revisions, parent generation, config inhibition, RT feedback, and
/// A1 preflight admission including `ClosedConnections` / `ClosedBitset` / `ConsumedStamps`).
///
/// Called by EVERY owner-side install function in PR P (both Legacy and RT Executor).
pub fn check_action_authority(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    check_workspace_rev: bool,
    require_single_use_admission: bool,
) -> Result<(), ActionRefusal> {
    check_action_authority_ex(
        inner,
        stamp,
        ctx,
        check_workspace_rev,
        require_single_use_admission,
        false,
    )
}

fn check_action_authority_ex(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    check_workspace_rev: bool,
    require_single_use_admission: bool,
    is_stop_finish: bool,
) -> Result<(), ActionRefusal> {
    let current = Authority {
        lease_generation: inner.lease_valid_at(ctx.now).map_or(0, |l| l.generation),
        epoch: inner.safety.epoch_id(),
        stop_generation: ctx.stop_generation,
        config_revision: if check_workspace_rev {
            crate::supervisor::SupervisorInner::revision(inner, ConfigDomain::Workspace)
        } else {
            stamp.config_revision
        },
        parent_generation: inner
            .last_action
            .as_ref()
            .filter(|a| a.is_running())
            .map_or(0, |a| a.id),
    };
    let wire_stamp = Stamp {
        arm: stamp.arm,
        boot: stamp.boot,
        request: RequestId(stamp.admission.request_id.max(1)),
        client: ClientId(stamp.admission.connection_id),
        client_seq: 0,
        authority: stamp.broker_authority(),
        deadline: stamp.deadline,
    };
    if stamp.admission.connection_id != 0 {
        if !inner.is_connection_closed(stamp.admission.connection_id)
            && !inner.is_connection_live(stamp.admission.connection_id)
        {
            return Err(ActionRefusal::new("DISCONNECTED"));
        }
    } else if inner.lease_enabled && stamp.admission.lease_gen != 0 {
        return Err(ActionRefusal::new("DISCONNECTED"));
    }
    if stamp.admission.estop_epoch != inner.safety.epoch_id()
        && (inner.e_stop_latched.load(Ordering::SeqCst)
            || matches!(inner.safety.state(), SafetyState::EStop))
    {
        return Err(ActionRefusal::new("ESTOP_ACTIVE"));
    }
    if let Some(code) = wire_stamp.check(ctx.arm, ctx.boot, ctx.now, &current) {
        return Err(ActionRefusal::new(code));
    }
    if inner.lease_enabled && stamp.admission.lease_gen == 0 {
        return Err(ActionRefusal::new("NO_LEASE"));
    }
    if stamp.admission.connection_id != 0 && inner.is_connection_closed(stamp.admission.connection_id)
    {
        return Err(ActionRefusal::new("LEASE_LOST"));
    }
    inner
        .check_descriptor_lease_owner(stamp.admission.connection_id, stamp.admission.lease_gen)
        .map_err(ActionRefusal::new)?;
    if let Some(cal_rev) = stamp.calibration_revision {
        if inner.calibration_revision != cal_rev {
            return Err(ActionRefusal::new("CALIBRATION_CHANGED"));
        }
    }
    if let Some(poses_rev) = stamp.poses_revision {
        if inner.poses.revision != poses_rev {
            return Err(ActionRefusal::new("PLAN_STALE"));
        }
    }
    if let Some(seq_rev) = stamp.sequences_revision {
        if inner.sequences.revision != seq_rev {
            return Err(ActionRefusal::new("PLAN_STALE"));
        }
    }
    if let Some(gs_rev) = stamp.grasp_setup_revision {
        if inner.grasp_setup_revision != gs_rev {
            return Err(ActionRefusal::new("PLAN_STALE"));
        }
    }
    if let Some(gc_rev) = stamp.gripper_calib_revision {
        if inner.gripper_calib_revision != gc_rev {
            return Err(ActionRefusal::new("PLAN_STALE"));
        }
    }
    if let Some(pb_rev) = stamp.power_budget_revision {
        if inner.power_budget_revision != pb_rev {
            return Err(ActionRefusal::new("PLAN_STALE"));
        }
    }
    if !is_stop_finish && inner.core.motion_inhibited_by_config() {
        return Err(ActionRefusal::new("CONFIG_BUSY"));
    }
    if !is_stop_finish {
        let parent_id = (stamp.parent_generation != 0).then_some(ActionId(stamp.parent_generation));
        if inner.sessions.blocks_ordinary_output(parent_id) {
            return Err(ActionRefusal::new("MOTION_BUSY"));
        }
    }
    if !is_stop_finish && ctx.require_rt_feedback && !inner.commit_feedback_valid() {
        return Err(ActionRefusal::new("FEEDBACK_STALE"));
    }
    if require_single_use_admission {
        inner
            .preflight_admission(stamp.admission)
            .map_err(ActionRefusal::from_safety)?;
    }
    Ok(())
}

/// Strict start-position freshness for both owners.
pub fn check_start_fresh(commanded: &[f32], prepared_start: &[f32]) -> Result<(), ActionRefusal> {
    SupervisorInner::start_matches(prepared_start, commanded, None).then_some(()).ok_or(ActionRefusal::new("PLAN_STALE"))
}

/// Fences the certified `measured_positions` baseline at install when a workspace policy is active:
/// returns `PLAN_STALE` if any arm joint drifted beyond [`crate::supervisor::MEASURED_START_DRIFT_TOL_RAD`]
/// (20 mrad), otherwise re-evaluates the terminal workspace rule against the live measured start and
/// the plan's `endpoint` (bounded zero-alloc FK) returning `WORKSPACE_VIOLATION` on refusal.
pub fn check_measured_fresh(
    inner: &mut SupervisorInner,
    measured_start: &[f32],
    endpoint: &[f32],
    phase: &'static str,
) -> Result<(), ActionRefusal> {
    inner
        .check_measured_start_terminal_rt(measured_start, endpoint, phase)
        .map_err(|e| match e {
            crate::supervisor::MeasuredStartFenceErr::PlanStale => ActionRefusal::new("PLAN_STALE"),
            crate::supervisor::MeasuredStartFenceErr::WorkspaceViolation => {
                ActionRefusal::new("WORKSPACE_VIOLATION")
            }
        })
}

/// **Single entry point for single-use A1 admission consumption**: syncs `stop_generation`
/// and consumes `stamp.admission` via A1's [`SupervisorInner::check_admission`].
pub fn consume_action_admission<'g>(
    inner: &'g mut SupervisorInner,
    stamp: &ActionStamp,
    stop_generation: u64,
) -> Result<Admitted<'g>, ActionRefusal> {
    inner.sync_stop_generation(stop_generation);
    inner
        .check_admission(stamp.admission)
        .map_err(ActionRefusal::from_safety)
}

// ---------------------------------------------------------------------------------------
// Revision-tagged off-thread planning environment & snapshot

/// Slow-changing planning configuration and catalogs published off-thread via [`StateHub`]
/// (never touched by `armd-control`), tagged with the exact owner revisions it matches.
#[derive(Debug, Clone)]
pub struct ActionPrepEnv {
    pub config: ArmConfig,
    pub workspace_policy: Option<WorkspacePolicy>,
    pub power_budget: Option<PowerBudget>,
    pub poses: PoseList,
    pub sequences: SequenceStore,
    pub grasp_setup: Option<GraspSetup>,
    pub episodes: EpisodeStore,
    pub gripper_close_speed_limit: Option<f32>,
    pub gripper_ceiling_torque_estimate: Option<f32>,
    pub has_torque_feedback: bool,
    pub has_load_feedback: bool,
    pub calibration: Option<crate::calibration::CalibrationFile>,
    pub camera_calibrated: bool,
    pub requires_real_jaw_curve: bool,
    pub driver_present: bool,
    pub follower: Option<String>,
    pub joint_zero_offsets: Vec<f32>,
    // Exact owner revisions captured alongside this environment.
    pub workspace_revision: u64,
    pub calibration_revision: u64,
    pub poses_revision: u64,
    pub sequences_revision: u64,
    pub grasp_setup_revision: u64,
    pub gripper_calib_revision: u64,
    pub power_budget_revision: u64,
    pub tool_digest_hash: u64,
}

impl ActionPrepEnv {
    /// Captures a coherent revision-tagged planning environment from `inner` (called off-RT
    /// at startup, before executor transfer, and after config mutations).
    pub fn from_inner(inner: &SupervisorInner) -> Self {
        let (has_torque_feedback, has_load_feedback) = match inner.driver.as_ref() {
            Some(d) => d.with_ref(|drv| {
                let caps = drv.capabilities();
                (caps.torque_feedback, caps.load_feedback)
            }).unwrap_or((false, false)),
            None => (true, !inner.loads.is_empty()),
        };
        let mut sequences = inner.sequences.clone();
        sequences.pins = inner.active_sequence_pins().cloned();
        Self {
            config: inner.config.clone(),
            workspace_policy: inner.workspace_policy().map(|(ws, _)| ws.clone()),
            power_budget: inner.power_budget().cloned(),
            poses: inner.poses.list.clone(),
            sequences,
            grasp_setup: inner.grasp_setup(),
            episodes: inner.episodes.clone(),
            gripper_close_speed_limit: inner.gripper_close_speed_limit(),
            gripper_ceiling_torque_estimate: inner.gripper_ceiling_torque_estimate(),
            has_torque_feedback,
            has_load_feedback,
            calibration: inner.calibration.clone(),
            camera_calibrated: inner.camera_calibrated(),
            requires_real_jaw_curve: inner.requires_real_jaw_curve(),
            driver_present: inner.driver.is_some(),
            follower: inner.follower.clone(),
            joint_zero_offsets: inner.joint_zero_offsets.clone(),
            workspace_revision: inner.workspace_revision,
            calibration_revision: inner.calibration_revision,
            poses_revision: inner.poses.revision,
            sequences_revision: inner.sequences.revision,
            grasp_setup_revision: inner.grasp_setup_revision,
            gripper_calib_revision: inner.gripper_calib_revision,
            power_budget_revision: inner.power_budget_revision,
            tool_digest_hash: tool_digest_hash(&inner.config.active_tool.config_digest),
        }
    }

    /// Verifies that every revision in this environment matches a live [`PublishedOwnerMeta`]
    /// sample (fail-closed: any mismatch refuses with `PLAN_STALE`).
    pub fn matches_owner_meta(&self, owner: &PublishedOwnerMeta) -> bool {
        self.workspace_revision == owner.authority.config_revision
            && self.calibration_revision == owner.calibration_revision
            && self.poses_revision == owner.poses_revision
            && self.sequences_revision == owner.sequences_revision
            && self.grasp_setup_revision == owner.grasp_setup_revision
            && self.gripper_calib_revision == owner.gripper_calib_revision
            && self.power_budget_revision == owner.power_budget_revision
            && self.tool_digest_hash == owner.tool_digest_hash
    }

    /// Planning velocity limits (`planning_limits()` equivalent), optionally scaled on non-gripper joints.
    pub fn planning_limits(&self, speed_scale: Option<f64>) -> Vec<JointLimit> {
        let scale = self.config.speed_cap.and_then(|c| c.joint_velocity_scale).unwrap_or(1.0);
        let gripper_idx = self.config.gripper_index();
        self.config
            .limits
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let mut lim = l.clone();
                if Some(i) != gripper_idx {
                    if let Some(cap) = self.config.planned_max_velocity {
                        lim.max_velocity = lim.max_velocity.min(cap);
                    }
                    lim.max_velocity *= scale;
                    if let Some(s) = speed_scale {
                        lim.max_velocity *= s as f32;
                    }
                }
                lim
            })
            .collect()
    }

    /// Same-side approach plan computed off-lock from `self.config` (exact match to
    /// `SupervisorInner::approach_plan`).
    pub fn approach_plan(
        &self,
        use_: &str,
        request: backlash::Request,
    ) -> Result<backlash::Plan, Option<&'static str>> {
        let policy = match backlash::resolve(self.config.backlash_approach.as_ref(), use_, request) {
            backlash::Resolved::Direct(r) => return Err(r),
            backlash::Resolved::SameSide(p) => p,
        };
        let arm = self.config.arm_joint_indices();
        let joints = policy.joint_indices(&self.config.joint_names, &arm);
        let planning = self.planning_limits(None);
        let mut seg_limits = backlash::segment_limits(&planning, &joints, policy.speed_rad_s);
        if self.config.active_tool.commissioning_required {
            let gripper_idx = self.config.gripper_index();
            for (i, (seg, base)) in seg_limits.iter_mut().zip(&planning).enumerate() {
                if Some(i) != gripper_idx {
                    seg.max_velocity = seg.max_velocity.min(base.max_velocity * 0.2).min(0.2);
                }
            }
        }
        Ok(backlash::Plan {
            policy,
            joints,
            seg_limits,
            joint_names: self.config.joint_names.clone(),
            arm_dof: arm.len(),
        })
    }

    /// Joint-space IK seed poses besides the current joints (home + resting pose).
    pub fn goal_seed_poses(&self) -> Vec<[f64; 6]> {
        let arm_dof = self.config.arm_dof();
        let q6 = |q: &[f32]| crate::kinematics::q6(&q[..arm_dof.min(q.len())]);
        let mut seeds = vec![q6(&self.config.home_positions)];
        let rest = q6(self.config.resting_positions());
        if rest != seeds[0] {
            seeds.push(rest);
        }
        seeds
    }
}

/// Complete, revision-coherent snapshot used by off-thread preparation (`prepare_*`) and
/// macro orchestrators on BOTH Legacy and RT Executor owners.
#[derive(Debug, Clone)]
pub struct ActionSnapshot {
    pub(crate) executor: bool,
    pub torque_hold: Option<crate::torque_guard::TorqueHold>,
    pub power_hold: Option<crate::power::PowerHold>,
    pub env: Arc<ActionPrepEnv>,
    pub owner: PublishedOwnerMeta,
    pub safety_state: SafetyState,
    pub commanded_positions: Vec<f32>,
    pub commanded_velocities: Vec<f32>,
    pub measured_positions: Vec<f32>,
    pub measured_velocities: Vec<f32>,
    pub feedback_instants: Vec<Option<Instant>>,
    pub feedback_seqs: Vec<u64>,
    pub feedback_queue_bounds: Vec<Option<Instant>>,
    pub stamp: ActionStamp,
}

impl ActionSnapshot {
    /// Assembles a revision-coherent snapshot strictly from published [`StateHub`] state
    /// (zero `SupervisorLock` — used on `OWNER_EXECUTOR`). Fails closed with `PLAN_STALE`
    /// if `prep_env` revisions do not match `snap.rt.owner` revisions.
    pub fn from_published(
        snap: &Snapshot,
        env: Arc<ActionPrepEnv>,
        admission: AdmissionStamp,
        deadline: Instant,
    ) -> Result<Self, ArmError> {
        let owner = snap.rt.owner;
        if owner.boot.is_zero() {
            return Err(ArmError::Rejected {
                status: 503,
                code: "OBSERVATION_UNAVAILABLE".into(),
                message: "No live owner metadata published yet".into(),
            });
        }
        if !env.matches_owner_meta(&owner) {
            return Err(ArmError::Motion(MotionError::PlanStale(
                "published planning environment revision lags owner revision".into(),
            )));
        }
        let stamp = ActionStamp {
            arm: owner.arm,
            boot: owner.boot,
            admission,
            config_revision: env.workspace_revision,
            calibration_revision: Some(env.calibration_revision),
            poses_revision: Some(env.poses_revision),
            sequences_revision: Some(env.sequences_revision),
            grasp_setup_revision: Some(env.grasp_setup_revision),
            gripper_calib_revision: Some(env.gripper_calib_revision),
            power_budget_revision: Some(env.power_budget_revision),
            parent_generation: owner.authority.parent_generation,
            deadline,
        };
        Ok(Self {
            executor: true,
            torque_hold: owner.torque_hold,
            power_hold: owner.power_hold,
            env,
            owner,
            safety_state: snap.obs.safety_state.clone(),
            commanded_positions: snap.rt.commanded_positions.clone(),
            commanded_velocities: snap.rt.commanded_velocities.clone(),
            measured_positions: snap.rt.positions.clone(),
            measured_velocities: snap.rt.velocities.clone(),
            feedback_instants: snap.rt.feedback_instants.clone(),
            feedback_seqs: snap.rt.feedback_seqs.clone(),
            feedback_queue_bounds: snap.rt.feedback_queue_bounds.clone(),
            stamp,
        })
    }

    /// Captures a snapshot from a short read/write guard of `SupervisorInner` (Legacy owner:
    /// zero planning under the lock; reflects direct mutations even without a tick loop).
    pub fn from_inner(inner: &SupervisorInner, admission: AdmissionStamp, deadline: Instant) -> Self {
        let env = Arc::new(ActionPrepEnv::from_inner(inner));
        let owner = inner.published_owner_meta();
        let stamp = ActionStamp {
            arm: owner.arm,
            boot: owner.boot,
            admission,
            config_revision: env.workspace_revision,
            calibration_revision: Some(env.calibration_revision),
            poses_revision: Some(env.poses_revision),
            sequences_revision: Some(env.sequences_revision),
            grasp_setup_revision: Some(env.grasp_setup_revision),
            gripper_calib_revision: Some(env.gripper_calib_revision),
            power_budget_revision: Some(env.power_budget_revision),
            parent_generation: owner.authority.parent_generation,
            deadline,
        };
        Self {
            executor: inner.rt_executor_owned,
            torque_hold: owner.torque_hold,
            power_hold: owner.power_hold,
            env,
            owner,
            safety_state: inner.safety.state().clone(),
            commanded_positions: inner.commanded_positions.clone(),
            commanded_velocities: inner.commanded_velocities.clone(),
            measured_positions: inner.measured_positions.clone(),
            measured_velocities: inner.measured_velocities.clone(),
            feedback_instants: inner.core.feedback().instants().to_vec(),
            feedback_seqs: inner.core.feedback().seqs().to_vec(),
            feedback_queue_bounds: inner.joint_feedback_queue_bounds.clone(),
            stamp,
        }
    }

    /// Captures a snapshot from `sup` respecting the active owner mode:
    /// - `OWNER_EXECUTOR`: reads ONLY `StateHub::latest()` + `StateHub::prep_env()` (0 lock).
    /// - `OWNER_LEGACY`: takes a brief `read()` lock (never writes or plans under lock).
    pub async fn capture(
        sup: &ArmSupervisor,
        admission: AdmissionStamp,
        deadline: Instant,
    ) -> Result<Self, ArmError> {
        if sup.owner_mode() == OWNER_EXECUTOR {
            let snap = sup.hub().latest().ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "OBSERVATION_UNAVAILABLE".into(),
                message: "No published snapshot available yet".into(),
            })?;
            let env = sup.hub().prep_env().ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "OBSERVATION_UNAVAILABLE".into(),
                message: "No published planning environment available yet".into(),
            })?;
            Self::from_published(&snap, env, admission, deadline)
        } else {
            let inner = sup.inner().read().await;
            if inner.detached {
                return Err(ArmError::Rejected {
                    status: 503,
                    code: "OWNER_TRANSFERRED".into(),
                    message: "Ownership transferred to RT executor".into(),
                });
            }
            Ok(Self::from_inner(&inner, admission, deadline))
        }
    }
}

/// Type-safe, lease-free read-only planning snapshot (NO [`ActionStamp`] or [`AdmissionStamp`]).
///
/// Used by lease-free dry-run endpoints (e.g. `POST /api/v1/action/grasp` with `dry_run: true`)
/// on BOTH Legacy and RT Executor owners with zero `SupervisorLock` on `OWNER_EXECUTOR`.
/// Because it carries no admission authority, it can never be passed into an owner commit gate.
#[derive(Debug, Clone)]
pub struct ReadOnlySnapshot {
    pub env: Arc<ActionPrepEnv>,
    pub owner: PublishedOwnerMeta,
    pub safety_state: SafetyState,
    pub commanded_positions: Vec<f32>,
    pub commanded_velocities: Vec<f32>,
    pub measured_positions: Vec<f32>,
}

impl ReadOnlySnapshot {
    /// Captures a coherent read-only planning snapshot from `sup`:
    /// - `OWNER_EXECUTOR`: reads ONLY `StateHub::latest()` + `StateHub::prep_env()` (0 lock).
    /// - `OWNER_LEGACY`: takes a brief `read()` lock.
    pub async fn capture(sup: &ArmSupervisor) -> Result<Self, ArmError> {
        if sup.owner_mode() == OWNER_EXECUTOR {
            let snap = sup.hub().latest().ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "OBSERVATION_UNAVAILABLE".into(),
                message: "No published snapshot available yet".into(),
            })?;
            let env = sup.hub().prep_env().ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "OBSERVATION_UNAVAILABLE".into(),
                message: "No published planning environment available yet".into(),
            })?;
            let owner = snap.rt.owner;
            if owner.boot.is_zero() {
                return Err(ArmError::Rejected {
                    status: 503,
                    code: "OBSERVATION_UNAVAILABLE".into(),
                    message: "No live owner metadata published yet".into(),
                });
            }
            if !env.matches_owner_meta(&owner) {
                return Err(ArmError::Motion(MotionError::PlanStale(
                    "published planning environment revision lags owner revision".into(),
                )));
            }
            Ok(Self {
                env,
                owner,
                safety_state: snap.obs.safety_state.clone(),
                commanded_positions: snap.rt.commanded_positions.clone(),
                commanded_velocities: snap.rt.commanded_velocities.clone(),
                measured_positions: snap.rt.positions.clone(),
            })
        } else {
            let inner = sup.inner().read().await;
            if inner.detached {
                return Err(ArmError::Rejected {
                    status: 503,
                    code: "OWNER_TRANSFERRED".into(),
                    message: "Ownership transferred to RT executor".into(),
                });
            }
            Ok(Self {
                env: Arc::new(ActionPrepEnv::from_inner(&inner)),
                owner: inner.published_owner_meta(),
                safety_state: inner.safety.state().clone(),
                commanded_positions: inner.commanded_positions.clone(),
                commanded_velocities: inner.commanded_velocities.clone(),
                measured_positions: inner.measured_positions.clone(),
            })
        }
    }

    /// Checks operational preconditions against this read-only snapshot (mirrors `ActionSnapshot`).
    pub fn check_preconditions(&self) -> Result<(), ArmError> {
        if self.owner.handover_settling {
            return Err(SafetyError::HandoverSettling.into());
        }
        match &self.safety_state {
            SafetyState::EStop => return Err(SafetyError::EStopActive.into()),
            SafetyState::Fault(r) => return Err(SafetyError::FaultActive(r.clone()).into()),
            s if !s.is_operational() => return Err(SafetyError::NotArmed(s.clone()).into()),
            _ => {}
        }
        if self.owner.pending_rearm || self.owner.pending_normal_unload {
            return Err(SafetyError::NotArmed(self.safety_state.clone()).into());
        }
        if self.owner.collision_hold {
            return Err(SafetyError::CollisionHold("collision hold active".into()).into());
        }
        if self.owner.config_inhibited {
            return Err(ArmError::Rejected {
                status: 409,
                code: "CONFIG_BUSY".into(),
                message: "Configuration change is in progress".into(),
            });
        }
        if self.owner.calibration_busy {
            return Err(MotionError::MotionBusy("a calibration apply is running".into()).into());
        }
        if self.owner.zero_check_persisting {
            return Err(MotionError::MotionBusy("gripper calibration is being persisted".into()).into());
        }
        if self.owner.policy_busy {
            return Err(MotionError::MotionBusy("a policy run is active".into()).into());
        }
        if self.owner.motion_active {
            return Err(MotionError::MotionBusy("a trajectory is running".into()).into());
        }
        if self.commanded_velocities.iter().any(|v| v.abs() >= 1e-3) {
            return Err(MotionError::MotionBusy("the arm is still moving".into()).into());
        }
        if self.owner.gravity_comp_active {
            return Err(MotionError::MotionBusy("gravity compensation is active".into()).into());
        }
        Ok(())
    }

    /// Builds a [`PlanInput`] in `goal_frame` strictly from this read-only snapshot (0 lock).
    pub fn plan_input_in(&self, goal_frame: GoalFrame) -> Result<PlanInput, ArmError> {
        if self.env.config.kinematics.is_none() || !self.env.config.has_cartesian_with_gripper() {
            return Err(MotionError::Unsupported(
                "Cartesian actions need a kinematics model and an arm with gripper".into(),
            )
            .into());
        }
        self.check_preconditions()?;
        let arm_dof = self.env.config.arm_dof();
        let gripper_idx = self.env.config.gripper_index().unwrap_or(arm_dof);
        Ok(PlanInput {
            q0: crate::kinematics::q6(
                &self.commanded_positions[..arm_dof.min(self.commanded_positions.len())],
            ),
            j7: self.commanded_positions.get(gripper_idx).copied().unwrap_or(0.0),
            limits: self.env.planning_limits(None),
            speed_cap: self.env.config.speed_cap,
            ws: self.env.workspace_policy.clone(),
            cam: self.env.config.camera_mount.clone(),
            arm: self.env.config.arm_model.clone(),
            epoch: self.owner.authority.epoch,
            workspace_revision: self.env.workspace_revision,
            power: self.env.power_budget.clone(),
            static_restricted: self.owner.static_restricted,
            tcp_offset: self.env.config.tcp_offset,
            goal_frame,
        })
    }
}

impl ActionSnapshot {

    /// Checks operational preconditions against the published snapshot (mirrors
    /// `SupervisorInner::action_preconditions` + `gravity_comp_motion_busy`).
    pub fn check_preconditions(&self) -> Result<(), ArmError> {
        self.check_preconditions_inner(false)
    }

    /// Checks operational preconditions for gripper actions (mirrors `action_preconditions`:
    /// gripper remains allowed while gravity compensation is active).
    pub fn check_gripper_preconditions(&self) -> Result<(), ArmError> {
        self.check_preconditions_inner(true)
    }

    fn check_preconditions_inner(&self, allow_gravity_comp: bool) -> Result<(), ArmError> {
        if self.owner.handover_settling {
            return Err(SafetyError::HandoverSettling.into());
        }
        match &self.safety_state {
            SafetyState::EStop => return Err(SafetyError::EStopActive.into()),
            SafetyState::Fault(r) => return Err(SafetyError::FaultActive(r.clone()).into()),
            s if !s.is_operational() => return Err(SafetyError::NotArmed(s.clone()).into()),
            _ => {}
        }
        if self.owner.pending_rearm || self.owner.pending_normal_unload {
            return Err(SafetyError::NotArmed(self.safety_state.clone()).into());
        }
        if self.owner.collision_hold {
            return Err(SafetyError::CollisionHold("collision hold active".into()).into());
        }
        if self.owner.config_inhibited {
            return Err(ArmError::Rejected {
                status: 409,
                code: "CONFIG_BUSY".into(),
                message: "Configuration change is in progress".into(),
            });
        }
        if self.owner.calibration_busy {
            return Err(MotionError::MotionBusy("a calibration apply is running".into()).into());
        }
        if self.owner.zero_check_persisting {
            return Err(
                MotionError::MotionBusy("gripper calibration is being persisted".into()).into(),
            );
        }
        if self.owner.policy_busy {
            return Err(MotionError::MotionBusy("a policy run is active".into()).into());
        }
        if self.owner.motion_active {
            return Err(MotionError::MotionBusy("a trajectory is running".into()).into());
        }
        if self.commanded_velocities.iter().any(|v| v.abs() >= 1e-3) {
            return Err(MotionError::MotionBusy("the arm is still moving".into()).into());
        }
        if !allow_gravity_comp && self.owner.gravity_comp_active {
            return Err(
                MotionError::MotionBusy("gravity compensation is active".into()).into(),
            );
        }
        Ok(())
    }

    /// Builds a [`PlanInput`] in `goal_frame` completely from this published snapshot (0 lock).
    pub fn plan_input_in(&self, goal_frame: GoalFrame) -> Result<PlanInput, ArmError> {
        if self.env.config.kinematics.is_none() || !self.env.config.has_cartesian_with_gripper() {
            return Err(MotionError::Unsupported(
                "Cartesian actions need a kinematics model and an arm with gripper".into(),
            )
            .into());
        }
        self.check_preconditions()?;
        let arm_dof = self.env.config.arm_dof();
        let gripper_idx = self.env.config.gripper_index().unwrap_or(arm_dof);
        Ok(PlanInput {
            q0: crate::kinematics::q6(
                &self.commanded_positions[..arm_dof.min(self.commanded_positions.len())],
            ),
            j7: self
                .commanded_positions
                .get(gripper_idx)
                .copied()
                .unwrap_or(0.0),
            limits: self.env.planning_limits(None),
            speed_cap: self.env.config.speed_cap,
            ws: self.env.workspace_policy.clone(),
            cam: self.env.config.camera_mount.clone(),
            arm: self.env.config.arm_model.clone(),
            epoch: self.owner.authority.epoch,
            workspace_revision: self.env.workspace_revision,
            power: self.env.power_budget.clone(),
            static_restricted: self.owner.static_restricted,
            tcp_offset: self.env.config.tcp_offset,
            goal_frame,
        })
    }

    /// Builds a [`JointGoalSnapshot`] for off-lock quintic planning from this snapshot.
    pub fn joint_goal_snapshot(&self, speed_scale: f64) -> JointGoalSnapshot {
        JointGoalSnapshot {
            start: self.commanded_positions.clone(),
            measured: self.measured_positions.clone(),
            v0: self.commanded_velocities.clone(),
            limits: self.env.planning_limits(Some(speed_scale)),
            arm_dof: self.env.config.arm_dof(),
            gripper_index: self.env.config.gripper_index(),
        }
    }

    /// Builds a [`ReplayInput`] from this snapshot without taking `SupervisorLock`
    /// (exact match to `SupervisorInner::replay_input`).
    pub fn replay_input(
        &self,
        request: ReplayRequest,
        epoch: u64,
    ) -> Result<ReplayInput, ArmError> {
        if self.env.config.active_tool.commissioning_required {
            return Err(SafetyError::CommissioningRequired(
                "replay (blocked while active tool requires commissioning; use jog/move_to/move_relative/gripper at speed_scale <= 0.2)".into(),
            )
            .into());
        }
        if self.owner.authority.epoch != epoch {
            return Err(SafetyError::EpochMismatch {
                expected: self.owner.authority.epoch,
                received: epoch,
            }
            .into());
        }
        let path = self.env.episodes.path_of(&request.episode)?;
        self.check_preconditions()?;
        Ok(ReplayInput {
            path,
            profile_id: self.env.config.profile_id.clone(),
            dof: self.env.config.dof,
            arm_dof: self.env.config.arm_dof(),
            gripper_idx: self.env.config.gripper_index(),
            joint_names: self.env.config.limits.iter().map(|l| l.name.clone()).collect(),
            limits: self.env.config.limits.clone(),
            speed_limits: self.env.planning_limits(None),
            ws: self
                .env
                .workspace_policy
                .clone()
                .map(|ws| (ws, self.env.config.camera_mount.clone())),
            arm: self.env.config.arm_model.clone(),
            start: self.commanded_positions.clone(),
            control_hz: self.env.config.control_frequency_hz,
            epoch,
            workspace_revision: self.env.workspace_revision,
            power: self.env.power_budget.clone(),
            static_restricted: self.owner.static_restricted,
            store: self.env.episodes.clone(),
            zero_offsets: self.env.joint_zero_offsets.clone(),
            tcp_offset: self.env.config.tcp_offset,
            active_tool: self.env.config.active_tool.clone(),
            request,
        })
    }
}

// ---------------------------------------------------------------------------------------
// Off-thread prepared payloads (shared by Legacy and Executor)

/// Pre-validated second-leg same-side approach quintic (shared identically by Legacy and RT Executor).
#[derive(Debug, Clone)]
pub struct PreparedApproachLeg {
    pub seg: crate::trajectory::MultiJointQuinticTrajectory,
    pub target: Vec<f32>,
    pub power_scale: Option<f64>,
    pub staged: StagedQuinticLeg,
}

/// Off-thread-validated Cartesian leg selection shared identically by Legacy and RT Executor:
/// either two-leg `(cp.path, Some(leg2))` or direct fallback `(direct, None)`, with `DescentRules`
/// (`table` + `from_above`), commissioning TCP speed cap, power fit, and swept workspace enforced
/// on the EXACT returned legs (and returning `Err(WorkspaceViolation)` if a direct fallback crosses
/// the table envelope).
#[derive(Debug, Clone)]
pub struct ResolvedCartesianLegs {
    pub path: JointPath,
    pub approach_leg: Option<PreparedApproachLeg>,
    pub outcome: Option<backlash::Outcome>,
    pub expected_duration_s: f64,
}

/// Prepared linear Cartesian move (`move_to` / `move_relative`).
#[derive(Debug, Clone)]
pub struct PreparedCartesianAction {
    pub kind: PreparedActionKind,
    pub stamp: ActionStamp,
    pub start: Vec<f32>,
    pub measured_start: Vec<f32>,
    pub input: PlanInput,
    pub resolved: ResolvedCartesianLegs,
    pub return_cert: Option<crate::chain::ReturnCertificate>,
    pub tag: Option<String>,
    pub expected_duration_s: f64,
    pub jog: bool, // `move_relative` `jog: true` (`motion::parse_jog`)
}

fn segment_peak_tcp_speed_mps_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
) -> f64 {
    let n = ((traj.duration / 0.005).ceil() as usize).clamp(8, 512);
    let dt = traj.duration / n as f64;
    if dt <= 0.0 {
        return 0.0;
    }
    let mut prev = arm
        .fk_f32(&traj.sample(0.0).positions)
        .map(|e| motion::end_to_tcp(&e, &tcp_offset).p);
    let mut max_mps = 0.0f64;
    for k in 1..=n {
        let t = (k as f64 * dt).min(traj.duration);
        let cur = arm
            .fk_f32(&traj.sample(t).positions)
            .map(|e| motion::end_to_tcp(&e, &tcp_offset).p);
        if let (Some(p0), Some(p1)) = (prev, cur) {
            let d = crate::kinematics::norm(&crate::kinematics::sub(&p1, &p0));
            max_mps = max_mps.max(d / dt);
        }
        prev = cur;
    }
    max_mps
}

fn arm_err_code_str(e: ArmError) -> String {
    let api = crate::api::rest::ApiError::from(e);
    api.code.unwrap_or(api.error)
}

#[allow(clippy::too_many_arguments)]
fn validate_approach_segment_off_lock(
    start: &[f32],
    target: &[f32],
    seg_limits: &[JointLimit],
    hard_limits: &[JointLimit],
    planning_scope: Option<crate::model::PlanningScope>,
    ws: Option<&WorkspacePolicy>,
    cam: &crate::model::CameraMount,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
    power_budget: Option<&PowerBudget>,
    static_restricted: bool,
    commissioning_required: bool,
    rules: Option<&backlash::DescentRules>,
) -> Result<(crate::trajectory::MultiJointQuinticTrajectory, Option<f64>, Vec<Vec<f32>>), String> {
    let dof = start.len();
    if dof == 0 || dof > MAX_DOF || target.len() != dof || hard_limits.len() != dof {
        return Err("segment: invalid DOF".into());
    }
    for (label, qs) in [("pre_target", start), ("segment", target)] {
        for (q, lim) in qs.iter().zip(hard_limits) {
            if !q.is_finite() || *q < lim.min_position || *q > lim.max_position {
                return Err(format!("{label}: OUT_OF_LIMITS"));
            }
        }
    }
    if let Some(scope) = planning_scope {
        motion::check_planning_limits_f32(start, hard_limits, scope, Some(0.0))
            .map_err(|e| format!("pre_target: {}", e.code()))?;
        motion::check_planning_limits_f32(target, hard_limits, scope, Some(1.0))
            .map_err(|e| format!("segment: {}", e.code()))?;
    }
    let zeros = vec![0.0f32; dof];
    let mut traj = TrajectoryPlanner::plan(
        start,
        &zeros,
        target,
        &zeros,
        Some(backlash::MIN_SEGMENT_S),
        seg_limits,
    )
    .map_err(|e| format!("segment: {e}"))?;
    if commissioning_required {
        let cap_mps = 0.2 * motion::MAX_LINEAR_MPS;
        let max_tcp_mps = segment_peak_tcp_speed_mps_off_lock(&traj, arm, tcp_offset);
        if max_tcp_mps > cap_mps + 1e-6 {
            let min_dur = (traj.duration * (max_tcp_mps / cap_mps) * 1.02).max(backlash::MIN_SEGMENT_S);
            traj = TrajectoryPlanner::plan(start, &zeros, target, &zeros, Some(min_dur), seg_limits)
                .map_err(|e| format!("segment: {e}"))?;
        }
    }
    let (traj, power_scale) = fit_quintic_power_off_lock(
        traj,
        start,
        &zeros,
        target,
        seg_limits,
        power_budget,
        arm,
        static_restricted,
    )
    .map_err(|e| format!("segment: {}", arm_err_code_str(e)))?;
    if let Some(scope) = planning_scope {
        motion::check_quintic_planning_limits(&traj, hard_limits, scope)
            .map_err(|e| format!("segment: {}", e.code()))?;
    }
    let seg_samples = if let Some(ws) = ws {
        workspace_samples_and_check_off_lock(&traj, start, None, ws, cam, arm, tcp_offset)
            .map_err(|e| format!("segment: {}", arm_err_code_str(e)))?
    } else {
        (0..=20)
            .map(|k| traj.sample(traj.duration * k as f64 / 20.0).positions)
            .collect()
    };
    if let Some(points) = rules.map(|r| r.from_above.as_slice()).filter(|p| !p.is_empty()) {
        if let Some(z_target) = backlash::lowest_z(arm, points, target) {
            for q in &seg_samples {
                if backlash::lowest_z(arm, points, q)
                    .is_some_and(|z| z < z_target - backlash::BELOW_TOL_M)
                {
                    return Err("from_below: fitted segment passes below the target height".into());
                }
            }
        }
    }
    Ok((traj, power_scale, seg_samples))
}

/// **Single off-thread Cartesian leg selector** shared by standalone `move_to`/`move_relative` and
/// `MacroCtx::move_arm_staged_in_with_table_guarded` across BOTH Legacy and RT Executor owners.
///
/// Validates the exact fitted second-leg quintic against soft limits, commissioning TCP cap, power
/// budget, swept workspace keepout, `rules.from_above`, and `rules.table`; on any fallback to
/// `direct` (or when `Pre::Off`/`Pre::Direct`), validates `direct` against `rules.table`, returning
/// `Err(MotionError::WorkspaceViolation)` if `direct` crosses the measured table envelope.
#[allow(clippy::too_many_arguments)]
pub fn resolve_cartesian_legs_with_rules(
    input: &PlanInput,
    hard_limits: &[JointLimit],
    direct: JointPath,
    pre: backlash::Pre,
    approach_plan: Option<&backlash::Plan>,
    rules: Option<&backlash::DescentRules>,
    commissioning_required: bool,
    torque_or_power_hold_active: bool,
) -> Result<ResolvedCartesianLegs, ArmError> {
    let check_direct_table = |path: &JointPath| -> Result<(), ArmError> {
        if let Some((points, bound)) = rules.and_then(|r| r.table.as_ref()) {
            backlash::check_table_clear(&input.arm, points, *bound, path.q.iter().map(|q| q.as_slice()))
                .map_err(|v| ArmError::from(v.into_motion_error()))?;
        }
        Ok(())
    };
    let direct_fallback = |direct: JointPath, reason: Option<String>| -> Result<ResolvedCartesianLegs, ArmError> {
        check_direct_table(&direct)?;
        let expected_duration_s = direct.duration + 0.5;
        Ok(ResolvedCartesianLegs {
            path: direct,
            approach_leg: None,
            outcome: reason.map(backlash::Outcome::direct),
            expected_duration_s,
        })
    };

    let (cp, plan) = match (pre, approach_plan) {
        (backlash::Pre::Ready(cp), Some(plan)) => (cp, plan),
        (backlash::Pre::Direct(reason), _) => return direct_fallback(direct, Some(reason)),
        _ => return direct_fallback(direct, None),
    };
    if torque_or_power_hold_active {
        return direct_fallback(direct, Some("segment: a torque or power hold is in force".into()));
    }
    let dof = cp.path.dof;
    let seg_res = validate_approach_segment_off_lock(
        cp.path.last_slice(),
        &cp.target,
        &plan.seg_limits,
        hard_limits,
        Some(crate::model::PlanningScope::first_n(input.arm.arm_dof())),
        input.ws.as_ref(),
        &input.cam,
        &input.arm,
        input.tcp_offset,
        input.power.as_ref(),
        input.static_restricted,
        commissioning_required,
        rules,
    );
    let (seg, seg_scale, seg_samples) = match seg_res {
        Ok(v) => v,
        Err(reason) => return direct_fallback(direct, Some(reason)),
    };
    if let Some((points, bound)) = rules.and_then(|r| r.table.as_ref()) {
        if let Err(reason) = backlash::table_clear_iter(
            &input.arm,
            points,
            *bound,
            cp.path
                .q
                .iter()
                .map(|q| q.as_slice())
                .chain(seg_samples.iter().map(Vec::as_slice)),
        ) {
            return direct_fallback(direct, Some(reason));
        }
    }
    let mut target_arr = [0.0f32; MAX_DOF];
    target_arr[..dof].copy_from_slice(&cp.target[..dof]);
    let staged = StagedQuinticLeg {
        target: target_arr,
        duration_s: seg.duration,
        power_scale: seg_scale,
    };
    let flipped: Vec<String> = cp
        .flipped
        .iter()
        .map(|&j| {
            plan.joint_names
                .get(j)
                .cloned()
                .unwrap_or_else(|| j.to_string())
        })
        .collect();
    let outcome = backlash::Outcome::same_side(&cp.signs, plan.arm_dof, flipped);
    let expected_duration_s = cp.path.duration + 0.5 + seg.duration;
    Ok(ResolvedCartesianLegs {
        path: cp.path,
        approach_leg: Some(PreparedApproachLeg {
            seg,
            target: cp.target,
            power_scale: seg_scale,
            staged,
        }),
        outcome: Some(outcome),
        expected_duration_s,
    })
}

impl PreparedCartesianAction {
    /// Stages this prepared Cartesian path into a broker [`PlanSlot`] (no IK on RT).
    pub fn to_plan_slot(&self, child: Option<ChildSpec>) -> Result<PlanSlot, &'static str> {
        let path = &self.resolved.path;
        let approach_then = self.resolved.approach_leg.as_ref().map(|l| l.staged);
        if self.start.len() != path.dof || self.start.len() > MAX_DOF {
            return Err("INVALID_COMMAND");
        }
        let mut slot = PlanSlot::default();
        for (q, &s) in path.q.iter().zip(&path.s) {
            slot.path.push(&q[..path.dof], s)?;
        }
        let (mut start, mut measured_start) = ([0.0f32; MAX_DOF], [f32::NAN; MAX_DOF]);
        start[..self.start.len()].copy_from_slice(&self.start);
        let has_measured_start = self.measured_start.len() == path.dof;
        if has_measured_start { measured_start[..path.dof].copy_from_slice(&self.measured_start); }
        slot.primitive = Primitive::Action(StagedAction::Cartesian {
            child, kind: self.kind, dof: path.dof as u8, start, measured_start, has_measured_start,
            duration_s: path.duration, power_scale: self.input.power.as_ref().map(|_| path.power_scale),
            approach_then, lock_j7_hold: false,
        });
        let (pid, cseq) = child.map_or((0, 0), |c| (c.ticket.parent.0, c.ticket.child_seq));
        slot.return_cert = self.return_cert.map(|c| c.with_identity(c.stop_generation, pid, cseq));
        slot.approach_cert = self.resolved.approach_leg.as_ref().and_then(|leg| {
            slot.return_cert.as_ref().map(|c| {
                crate::chain::ApproachCertBinding::new(
                    c.workspace_revision, c.authority_epoch, c.stop_generation, pid, cseq,
                    &path.last_slice()[..path.dof], &leg.staged.target[..path.dof], leg.staged.duration_s,
                )
            })
        });
        (slot.static_restricted, slot.jog) = (self.input.static_restricted, self.jog);
        Ok(slot.with_action_tag(self.tag.as_deref()))
    }
}

/// Prepared joint move (`move_to` / `move_relative` `path: "joint"` or `move_to_pose`).
/// Both legs (when same-side approach applies) are planned, power-fitted, and workspace-checked
/// off-thread so Legacy and RT Executor install the EXACT same motion without lock-time planning.
#[derive(Debug, Clone)]
pub struct PreparedJointAction {
    pub kind: PreparedActionKind,
    pub stamp: ActionStamp,
    pub start: Vec<f32>,
    pub target: Vec<f32>,
    pub limits: Vec<JointLimit>,
    pub speed_scale: f64,
    pub prepared_quintic: PreparedQuintic,
    pub approach_leg: Option<PreparedApproachLeg>,
    pub approach_outcome: Option<backlash::Outcome>,
    pub tag: Option<String>,
    pub expected_duration_s: f64,
    pub settle: bool,
    pub checked_joints: Option<crate::model::PlanningScope>,
}

impl PreparedJointAction {
    /// Stages this prepared joint move into a broker [`PlanSlot`] (zero-alloc on RT).
    pub fn to_plan_slot(&self, child: Option<ChildSpec>) -> Result<PlanSlot, &'static str> {
        let dof = self.start.len();
        if dof == 0
            || dof > MAX_DOF
            || self.prepared_quintic.target.len() != dof
            || self.limits.len() != dof
        {
            return Err("INVALID_COMMAND");
        }
        let mut start = [0.0f32; MAX_DOF];
        let mut v0 = [0.0f32; MAX_DOF];
        let mut target = [0.0f32; MAX_DOF];
        let mut max_velocity = [0.0f32; MAX_DOF];
        start[..dof].copy_from_slice(&self.start);
        let v0_n = self.prepared_quintic.v0.len().min(dof);
        v0[..v0_n].copy_from_slice(&self.prepared_quintic.v0[..v0_n]);
        target[..dof].copy_from_slice(&self.prepared_quintic.target);
        let mut requested_target = target;
        requested_target[..dof].copy_from_slice(&self.prepared_quintic.requested_target);
        for (i, l) in self.limits.iter().enumerate() { max_velocity[i] = l.max_velocity; }
        let duration_s = self.prepared_quintic.traj.duration;
        let power_scale = self.prepared_quintic.power_scale;
        let approach_then = self.approach_leg.as_ref().map(|l| l.staged);
        let mut slot = PlanSlot::default();
        slot.set(Primitive::Action(StagedAction::Joint {
            child, kind: self.kind, dof: dof as u8, start, v0, target, requested_target, duration_s,
            max_velocity, power_scale, settle: self.settle, approach_then,
            checked_joints: self.checked_joints.map(|s| s.mask),
        }));
        let (pid, cseq) = child.map_or((0, 0), |c| (c.ticket.parent.0, c.ticket.child_seq));
        slot.static_restricted = self.prepared_quintic.static_restricted;
        slot.return_cert = self.prepared_quintic.return_cert.map(|c| c.with_identity(c.stop_generation, pid, cseq));
        slot.measured_start = (self.prepared_quintic.measured.len() == dof).then(|| {
            let mut m = [0.0f32; MAX_DOF];
            m[..dof].copy_from_slice(&self.prepared_quintic.measured);
            m
        });
        slot.approach_cert = self.approach_leg.as_ref().and_then(|leg| {
            slot.return_cert.as_ref().map(|c| {
                crate::chain::ApproachCertBinding::new(
                    c.workspace_revision, c.authority_epoch, c.stop_generation, pid, cseq,
                    &target[..dof], &leg.staged.target[..dof], leg.staged.duration_s,
                )
            })
        });
        Ok(slot.with_action_tag(self.tag.as_deref()).with_pose_approach(self.approach_outcome.as_ref().filter(|_| child.is_none() && self.kind == PreparedActionKind::MoveToPose)))
    }
}

/// Prepared gripper action (`gripper` standalone or macro child).
#[derive(Debug, Clone)]
pub struct PreparedGripperAction {
    pub stamp: ActionStamp,
    pub start: Vec<f32>,
    pub request: GripperRequest,
    pub speed_scale: Option<f64>,
    pub baseline_cmd: GripperBaselineCmd,
    pub expected_duration_s: f64,
    pub timeout_s: f64,
    pub is_pos_force_close: bool,
    pub max_budget_s: Option<f64>,
    pub extend_pos_force_close_timeout: bool,
}

impl PreparedGripperAction {
    /// Stages this prepared gripper action into a broker [`PlanSlot`].
    pub fn to_plan_slot(&self, child: Option<ChildSpec>) -> Result<PlanSlot, &'static str> {
        let dof = self.start.len();
        if dof == 0 || dof > MAX_DOF {
            return Err("INVALID_COMMAND");
        }
        let mut start = [0.0f32; MAX_DOF];
        start[..dof].copy_from_slice(&self.start);
        let mut slot = PlanSlot::default();
        slot.set(Primitive::Action(StagedAction::Gripper {
            learn: StagedLearn::Opening,
            child,
            dof: dof as u8,
            start,
            command: self.request.command.into(),
            fraction: self.request.fraction,
            grasp: self.request.grasp,
            close_torque_nm: None,
            speed: self.request.speed,
            timeout_s: self.request.timeout_s,
            max_budget_s: self.max_budget_s,
            extend_pos_force_close_timeout: self.extend_pos_force_close_timeout,
            speed_scale: self.speed_scale,
        }));
        Ok(slot.with_action_tag(self.request.tag.as_deref()))
    }
}

/// Prepared replay action (`replay` standalone or macro child).
#[derive(Debug, Clone)]
pub struct PreparedReplayAction {
    pub stamp: ActionStamp,
    pub start: Vec<f32>,
    pub plan: ReplayPlan,
    pub tool_digest: u64,
    pub expected_duration_s: f64,
}

impl PreparedReplayAction {
    /// Stages this prepared replay into a broker [`PlanSlot`] (no file I/O on RT), carrying
    /// the exact off-thread fitted & workspace-swept [`crate::replay::PreparedReplayApproach`].
    pub fn to_plan_slot(&self, child: Option<ChildSpec>) -> Result<PlanSlot, &'static str> {
        let approach = self.plan.prepared_approach.ok_or("INVALID_COMMAND")?;
        let dof = usize::from(approach.dof);
        if dof == 0 || dof > MAX_DOF {
            return Err("INVALID_COMMAND");
        }
        let episode = EpisodeRef::new(&self.plan.input.request.episode).ok_or("INVALID_COMMAND")?;
        let mut slot = PlanSlot::default();
        for (i, sample) in self.plan.samples.iter().enumerate() {
            slot.path.push(sample, i as f64)?;
        }
        slot.replay_approach = Some(approach);
        slot.primitive = Primitive::Action(StagedAction::Replay {
            child,
            dof: dof as u8,
            start: approach.start,
            episode,
            speed: self.plan.input.request.speed as f32,
            gripper: self.plan.input.request.gripper,
            sample_dt: self.plan.sample_dt,
            duration_s: self.plan.duration,
            power_scale: self.plan.power_scale,
            approach_duration_s: approach.duration_s,
            approach_power_scale: approach.power_scale,
            tool_digest: self.tool_digest,
        });
        slot.static_restricted = self.plan.input.static_restricted;
        Ok(slot.with_action_tag(self.plan.input.request.tag.as_deref()))
    }
}

// ---------------------------------------------------------------------------------------
// Off-thread preparation functions (pure snapshot -> prepared payload; 0 SupervisorLock)

/// Off-thread preparation for `/api/v1/action/gripper` from a published [`ActionSnapshot`].
/// Preserves exact wire validation order: `speed_scale` bounds & commissioning `0.2 + 1e-6`
/// cutoff, explicit `speed` precedence, `baseline: null` allowed vs non-null rejected,
/// `speed > 0.4 + 1e-6` commissioning check, gripper policy & torque-feedback check, and
/// pos-force wire quantization.
pub fn prepare_gripper(
    snap: &ActionSnapshot,
    body: &Value,
    baseline_cmd: GripperBaselineCmd,
) -> Result<PreparedGripperAction, ArmError> {
    if !body.is_object() {
        return Err(MotionError::InvalidCommand("Command body must be an object".into()).into());
    }
    let mut request = motion::parse_gripper(body)?;
    let speed_scale = motion::num(body, "speed_scale")?;
    if let Some(scale) = speed_scale {
        if !(0.05..=1.0).contains(&scale) {
            return Err(
                MotionError::InvalidCommand("speed_scale must be in [0.05, 1.0]".into()).into(),
            );
        }
        if snap.env.config.active_tool.commissioning_required && scale > 0.2 + 1e-6 {
            return Err(SafetyError::CommissioningRequired(format!(
                "gripper (speed_scale {scale:.2} > 0.2)"
            ))
            .into());
        }
        if body.get("speed").is_none_or(Value::is_null) {
            request.speed = (2.0 * scale).clamp(0.01, 2.0);
        }
    }
    if body.get("baseline").is_some_and(|v| !v.is_null()) {
        return Err(MotionError::InvalidCommand(
            "baseline is not a gripper action field; calibrate with /api/v1/action/gripper_calibrate".into(),
        )
        .into());
    }
    prepare_gripper_request(snap, request, speed_scale, baseline_cmd, None, false)
}

/// Off-thread preparation for a parsed [`GripperRequest`] (shared by standalone `gripper` and
/// macro gripper children).
pub fn prepare_gripper_request(
    snap: &ActionSnapshot,
    request: GripperRequest,
    speed_scale: Option<f64>,
    baseline_cmd: GripperBaselineCmd,
    max_budget_s: Option<f64>,
    extend_pos_force_close_timeout: bool,
) -> Result<PreparedGripperAction, ArmError> {
    let gripper_idx = snap.env.config.gripper_index().ok_or_else(|| {
        MotionError::Unsupported("Gripper actions need a profile with a gripper joint".into())
    })?;
    let policy = snap.env.config.gripper_policy.clone().ok_or_else(|| {
        MotionError::Unsupported("Gripper actions need a profile with a gripper policy".into())
    })?;
    if max_budget_s.is_none()
        && snap.env.config.active_tool.commissioning_required
        && request.speed > 0.4 + 1e-6
    {
        return Err(SafetyError::CommissioningRequired(format!(
            "gripper (speed {:.2} rad/s > 0.40 rad/s)",
            request.speed
        ))
        .into());
    }
    // Note: macro children run while parent macro is alive (motion_active is false between children).
    // Standalone gripper remains permitted while gravity compensation is active (`action_preconditions`).
    if max_budget_s.is_none() {
        snap.check_gripper_preconditions()?;
    }
    if policy.max_close_torque_nm.is_some() {
        let close_dir = if policy.closed_rad >= policy.open_rad { 1.0_f32 } else { -1.0_f32 };
        let cur = snap.commanded_positions.get(gripper_idx).copied().unwrap_or(0.0);
        let target = match request.command {
            GripperCommand::Open => policy.open_rad,
            GripperCommand::Close => policy.closed_rad,
            GripperCommand::Move => {
                policy.closed_rad + request.fraction.unwrap_or(0.0) as f32 * (policy.open_rad - policy.closed_rad)
            }
            GripperCommand::Seek => policy.closed_rad + close_dir * 0.6,
        };
        let is_closing = matches!(request.command, GripperCommand::Close | GripperCommand::Seek)
            || (target - cur) * close_dir > 1e-4;
        if is_closing && snap.env.driver_present && !snap.env.has_torque_feedback {
            return Err(MotionError::Unsupported(
                "Gripper close requires torque_feedback when max_close_torque_nm is configured"
                    .into(),
            )
            .into());
        }
    }
    let start_g = snap.commanded_positions.get(gripper_idx).copied().unwrap_or(0.0);
    let mut motion = GripperMotion::try_with_close_speed_limit(
        request.clone(),
        policy,
        snap.env.config.limits[gripper_idx].clone(),
        start_g,
        gripper_idx,
        snap.env.gripper_close_speed_limit,
    )?
    .with_ceiling_torque_estimate(snap.env.gripper_ceiling_torque_estimate);
    let is_pos_force_close = snap.env.gripper_close_speed_limit.is_some() && motion.is_closing();
    if is_pos_force_close && extend_pos_force_close_timeout && motion.request.timeout_s.is_some() {
        motion.use_default_timeout();
    }
    let expected_duration_s = motion.expected_duration();
    let timeout_s = motion.timeout_s;
    if let Some(budget_s) = max_budget_s {
        if !(budget_s.is_finite() && budget_s > 0.0) {
            return Err(MotionError::InvalidCommand(format!(
                "remaining macro budget exhausted ({budget_s:.3} s <= 0)"
            ))
            .into());
        }
        if is_pos_force_close && expected_duration_s > budget_s {
            return Err(MotionError::InvalidCommand(format!(
                "gripper motion needs {expected_duration_s:.1} s (deadline {timeout_s:.1} s), exceeding remaining macro budget {budget_s:.1} s"
            ))
            .into());
        }
    }
    let mut stamp = snap.stamp;
    stamp.parent_generation = 0;
    stamp.poses_revision = None;
    stamp.sequences_revision = None;
    stamp.grasp_setup_revision = None;
    stamp.calibration_revision = None;
    stamp.power_budget_revision = None;
    Ok(PreparedGripperAction {
        stamp,
        start: snap.commanded_positions.clone(),
        request,
        speed_scale,
        baseline_cmd,
        expected_duration_s,
        timeout_s,
        is_pos_force_close,
        max_budget_s,
        extend_pos_force_close_timeout,
    })
}

/// Off-thread prepared mechanical gripper zero check (`/api/v1/action/gripper_zero_check`),
/// ready to stage into [`PlanSlot`] for executor PR0B session admission (0 RT heap allocs).
#[derive(Debug, Clone)]
pub struct PreparedGripperZeroCheck {
    pub stamp: ActionStamp,
    pub start: Vec<f32>,
    pub store_offset: bool,
    pub threshold_rad: f32,
    pub tool_digest: u64,
    pub operator_grant: crate::auth::OperatorGrant,
    pub expected_duration_s: f64,
    pub timeout_s: f64,
}

impl PreparedGripperZeroCheck {
    pub fn to_plan_slot(&self, persist_ctx_id: u64) -> Result<PlanSlot, &'static str> {
        let dof = self.start.len();
        if dof == 0 || dof > MAX_DOF {
            return Err("INVALID_COMMAND");
        }
        let mut start = [0.0f32; MAX_DOF];
        start[..dof].copy_from_slice(&self.start);
        let mut slot = PlanSlot::with_path_capacity(0);
        slot.set(Primitive::Action(StagedAction::GripperZeroCheck {
            dof: dof as u8,
            start,
            store_offset: self.store_offset,
            threshold_rad: self.threshold_rad,
            tool_digest: self.tool_digest,
            operator_grant: self.operator_grant,
            persist_ctx_id,
        }));
        Ok(slot)
    }
}

/// Off-thread preparation for `/api/v1/action/gripper_zero_check` from a coherent PR0A
/// [`ServiceSnapshot`](crate::rt_core::publish::ServiceSnapshot) and [`PublishedConfig`].
///
/// Mirrors `SupervisorInner::start_gripper_zero_check_with_auth_inner` validation precedence
/// 1-to-1 and pre-allocates `Box<ZeroCheckPersistContext>` strictly off-RT when `store_offset=true`.
#[allow(clippy::too_many_arguments)]
pub fn prepare_gripper_zero_check(
    svc: &crate::rt_core::publish::ServiceSnapshot,
    pub_cfg: &crate::rt_core::requests::config::PublishedConfig,
    admission: AdmissionStamp,
    deadline: Instant,
    body: &Value,
    operator_grant: crate::auth::OperatorGrant,
    operator_auth: Option<(crate::auth::OperatorAuth, Option<String>)>,
) -> Result<(PreparedGripperZeroCheck, Option<Box<crate::supervisor::ZeroCheckPersistContext>>), ArmError> {
    if !body.is_object() {
        return Err(MotionError::InvalidCommand("Command body must be an object".into()).into());
    }
    let env = svc.prep_env.as_ref().ok_or_else(|| {
        ArmError::Motion(MotionError::PlanStale(
            "published planning environment unavailable".into(),
        ))
    })?;
    if pub_cfg.gripper_calib_revision != svc.revisions.gripper_calib
        || tool_digest_hash(&pub_cfg.config.active_tool.config_digest)
            != svc.revisions.tool_digest_hash
    {
        return Err(ArmError::Motion(MotionError::PlanStale(
            "published gripper calibration configuration lags RT owner revision".into(),
        )));
    }
    let gripper_idx = env.config.gripper_index().ok_or_else(|| {
        MotionError::Unsupported("Gripper zero check needs a profile with a gripper joint".into())
    })?;
    let Some(policy) = env.config.gripper_policy.clone() else {
        return Err(MotionError::Unsupported(
            "Gripper zero check needs a profile with a gripper policy".into(),
        )
        .into());
    };
    if !policy.zero_check_supported {
        return Err(MotionError::Unsupported(
            "Gripper zero check is not supported for this gripper policy".into(),
        )
        .into());
    }
    if admission.estop_epoch != svc.epoch_id {
        return Err(SafetyError::EpochMismatch {
            expected: svc.epoch_id,
            received: admission.estop_epoch,
        }
        .into());
    }
    let owner = &svc.snapshot.rt.owner;
    if owner.handover_settling {
        return Err(SafetyError::HandoverSettling.into());
    }
    match &svc.snapshot.obs.safety_state {
        SafetyState::EStop => return Err(SafetyError::EStopActive.into()),
        SafetyState::Fault(r) => return Err(SafetyError::FaultActive(r.clone()).into()),
        s if !s.is_operational() => return Err(SafetyError::NotArmed(s.clone()).into()),
        _ => {}
    }
    if owner.pending_rearm || owner.pending_normal_unload {
        return Err(SafetyError::NotArmed(svc.snapshot.obs.safety_state.clone()).into());
    }
    if svc.snapshot.obs.disable_pending {
        return Err(MotionError::MotionBusy("a torque transition or park is pending".into()).into());
    }
    if owner.gravity_comp_active {
        return Err(MotionError::MotionBusy("gravity compensation is active".into()).into());
    }
    if owner.collision_hold {
        return Err(SafetyError::CollisionHold("collision hold active".into()).into());
    }
    if owner.config_inhibited {
        return Err(ArmError::Rejected {
            status: 409,
            code: "CONFIG_BUSY".into(),
            message: "Configuration change is in progress".into(),
        });
    }
    if owner.calibration_busy {
        return Err(MotionError::MotionBusy("a calibration apply is running".into()).into());
    }
    if owner.zero_check_persisting {
        return Err(MotionError::MotionBusy("gripper calibration is being persisted".into()).into());
    }
    if owner.policy_busy {
        return Err(MotionError::MotionBusy("a policy run is active".into()).into());
    }
    if owner.motion_active {
        return Err(MotionError::MotionBusy("a trajectory is running".into()).into());
    }
    if svc
        .snapshot
        .rt
        .commanded_velocities
        .iter()
        .any(|v| v.abs() >= 1e-3)
    {
        return Err(MotionError::MotionBusy("the arm is still moving".into()).into());
    }
    if !svc.snapshot.obs.is_torqued {
        return Err(SafetyError::NotArmed(svc.snapshot.obs.safety_state.clone()).into());
    }
    if owner.held.is_some() {
        return Err(ArmError::Rejected {
            status: 409,
            code: "OBJECT_HELD".into(),
            message: "Gripper holds an object (or its release did not finish); open the gripper fully before the zero check".into(),
        });
    }
    let store_offset = body
        .get("store_offset")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let threshold_rad = body
        .get("threshold_rad")
        .and_then(Value::as_f64)
        .map(|v| v as f32)
        .unwrap_or(0.10);
    if !threshold_rad.is_finite() || threshold_rad <= 0.0 {
        return Err(MotionError::InvalidCommand(
            "threshold_rad must be positive and finite".into(),
        )
        .into());
    }
    if store_offset
        && pub_cfg.operator_auth_enforced
        && !operator_grant.is_valid_at(Instant::now(), true)
    {
        return Err(ArmError::Rejected {
            status: 403,
            code: "OPERATOR_REQUIRED".into(),
            message: "Operator session required for gripper_zero_check (store_offset=true)".into(),
        });
    }
    let request = GripperRequest {
        command: GripperCommand::Seek,
        fraction: None,
        grasp: false,
        speed: 0.3,
        timeout_s: None,
        tag: None,
    };
    if policy.max_close_torque_nm.is_some() && env.driver_present && !env.has_torque_feedback {
        return Err(MotionError::Unsupported(
            "Gripper close requires torque_feedback when max_close_torque_nm is configured".into(),
        )
        .into());
    }
    let start_g = svc
        .snapshot
        .rt
        .commanded_positions
        .get(gripper_idx)
        .copied()
        .unwrap_or(0.0);
    let motion = GripperMotion::try_with_close_speed_limit(
        request,
        policy,
        env.config.limits[gripper_idx].clone(),
        start_g,
        gripper_idx,
        env.gripper_close_speed_limit,
    )?
    .with_ceiling_torque_estimate(env.gripper_ceiling_torque_estimate);
    let expected_duration_s = motion.expected_duration();
    let timeout_s = motion.timeout_s;

    let persist_ctx = if store_offset {
        let path = pub_cfg
            .gripper_calib_path
            .clone()
            .unwrap_or_else(crate::gripper_calib::path_from_env);
        let gripper_limit = pub_cfg
            .config
            .gripper_index()
            .and_then(|idx| pub_cfg.config.limits.get(idx))
            .cloned();
        Some(Box::new(crate::supervisor::ZeroCheckPersistContext {
            path,
            jaw_opening: pub_cfg.gripper_calib_jaw_opening.clone(),
            stale: pub_cfg.gripper_calib_stale.clone(),
            tool_id: pub_cfg.config.active_tool.id.clone(),
            tool_config_digest: pub_cfg.config.active_tool.config_digest.clone(),
            active_tool_is_stock: pub_cfg.config.active_tool.is_stock,
            base_gripper_policy: pub_cfg
                .base_gripper_policy
                .clone()
                .or_else(|| pub_cfg.config.gripper_policy.clone()),
            gripper_limit,
            operator_auth,
            sat_msg_buf: String::with_capacity(64),
        }))
    } else {
        None
    };

    let stamp = ActionStamp {
        arm: svc.arm,
        boot: svc.boot,
        admission,
        config_revision: svc.revisions.workspace,
        calibration_revision: Some(svc.revisions.calibration),
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: None,
        gripper_calib_revision: Some(svc.revisions.gripper_calib),
        power_budget_revision: None,
        parent_generation: 0,
        deadline,
    };

    Ok((
        PreparedGripperZeroCheck {
            stamp,
            start: svc.snapshot.rt.commanded_positions.clone(),
            store_offset,
            threshold_rad,
            tool_digest: svc.revisions.tool_digest_hash,
            operator_grant,
            expected_duration_s,
            timeout_s,
        },
        persist_ctx,
    ))
}

/// Off-thread preparation for `/api/v1/action/move_to_pose` from a published [`ActionSnapshot`].
/// Preserves exact commissioning, pose lookup, DOF/profile/joint_names compatibility,
/// `TOOL_MISMATCH` provenance check, gripper hold when `include_gripper == false`, and off-lock
/// quintic + power-fit + workspace sweep planning.
pub fn prepare_saved_pose(
    snap: &ActionSnapshot,
    body: &Value,
) -> Result<PreparedJointAction, ArmError> {
    if !body.is_object() {
        return Err(MotionError::InvalidCommand("Command body must be an object".into()).into());
    }
    let name = body
        .get("name")
        .and_then(Value::as_str)
        .ok_or_else(|| MotionError::InvalidCommand("name must be a string".into()))?;
    if !crate::poses::valid_name(name) {
        return Err(
            MotionError::InvalidCommand("name must match ^[A-Za-z0-9_-]{1,64}$".into()).into(),
        );
    }
    let include_gripper = motion::flag(body, "include_gripper", false)?;
    let speed_scale = crate::poses::speed_scale(body)?;
    let tag = motion::tag(body)?;
    let approach = backlash::parse_request(body)?;

    if snap.env.config.active_tool.commissioning_required {
        return Err(SafetyError::CommissioningRequired(
            "move_to_pose (blocked while active tool requires commissioning; use jog/move_to/move_relative/gripper at speed_scale <= 0.2)".into(),
        )
        .into());
    }
    let pose = snap
        .env
        .poses
        .poses
        .iter()
        .find(|p| p.name == name)
        .ok_or_else(|| ArmError::Rejected {
            status: 404,
            code: "POSE_NOT_FOUND".into(),
            message: format!("No pose named '{name}'"),
        })?;
    let cfg = &snap.env.config;
    let cfg_joint_names: Vec<String> = cfg.limits.iter().map(|l| l.name.clone()).collect();
    let effective_pid = pose.profile_id.as_ref().or(snap.env.poses.profile_id.as_ref());
    if let (Some(pose_pid), Some(ref cfg_pid)) = (effective_pid, &cfg.profile_id) {
        if pose_pid != cfg_pid {
            return Err(ArmError::Rejected {
                status: 400,
                code: "POSE_DOF_MISMATCH".into(),
                message: format!(
                    "Pose '{name}' profile_id '{pose_pid}' does not match active config profile_id '{cfg_pid}'"
                ),
            });
        }
    }
    let effective_arm_dof = pose.arm_dof.or(snap.env.poses.arm_dof);
    if cfg.arm_dof() == 5 && effective_arm_dof.is_none() {
        return Err(ArmError::Rejected {
            status: 400,
            code: "POSE_DOF_MISMATCH".into(),
            message: format!("Pose '{name}' missing arm_dof on 5-DOF profile"),
        });
    }
    if let Some(ad) = effective_arm_dof {
        if ad != cfg.arm_dof() {
            return Err(ArmError::Rejected {
                status: 400,
                code: "POSE_DOF_MISMATCH".into(),
                message: format!(
                    "Pose '{name}' arm_dof {ad} does not match active config arm_dof {}",
                    cfg.arm_dof()
                ),
            });
        }
    }
    if let Some(gj) = pose.gripper_joint {
        if Some(gj) != cfg.gripper_index() {
            return Err(ArmError::Rejected {
                status: 400,
                code: "POSE_DOF_MISMATCH".into(),
                message: format!(
                    "Pose '{name}' gripper_joint {gj} does not match active config gripper_joint {:?}",
                    cfg.gripper_index()
                ),
            });
        }
    }
    if let Some(ref jn) = pose.joint_names {
        if jn != &cfg_joint_names {
            return Err(ArmError::Rejected {
                status: 400,
                code: "POSE_DOF_MISMATCH".into(),
                message: format!(
                    "Pose '{name}' joint_names do not match active config joint_names"
                ),
            });
        }
    }
    if pose.positions.len() != cfg.dof {
        return Err(MotionError::InvalidCommand(format!(
            "positions must have {} entries",
            cfg.dof
        ))
        .into());
    }
    for (&p, l) in pose.positions.iter().zip(&cfg.limits) {
        if !p.is_finite() || p < l.min_position || p > l.max_position {
            return Err(MotionError::InvalidCommand(format!(
                "joint '{}' position {p} outside [{}, {}]",
                l.name, l.min_position, l.max_position
            ))
            .into());
        }
    }
    let gripper_idx = cfg.gripper_index();
    if include_gripper
        && gripper_idx.is_some()
        && !cfg
            .active_tool
            .matches_record(pose.tool_id.as_deref(), pose.tool_config_digest.as_deref())
    {
        return Err(ArmError::Rejected {
            status: 409,
            code: "TOOL_MISMATCH".into(),
            message: format!(
                "Pose '{name}' gripper position was saved with tool {:?} ({:?}), which does not match active tool '{}' ({}); pass include_gripper: false to move arm joints only",
                pose.tool_id,
                pose.tool_config_digest,
                cfg.active_tool.id,
                cfg.active_tool.config_digest
            ),
        });
    }
    snap.check_preconditions()?;
    let mut target = snap.commanded_positions.clone();
    for i in (0..cfg.dof).filter(|i| Some(*i) != gripper_idx) {
        target[i] = pose.positions[i];
    }
    if let (true, Some(g)) = (include_gripper, gripper_idx) {
        target[g] = pose.positions[g];
    }
    let limits = snap.env.planning_limits(Some(speed_scale));
    let (prepared_quintic, approach_leg, approach_outcome, expected_duration_s) =
        prepare_joint_motion_off_lock(snap, &target, &limits, "move_to_pose", approach, None)?;
    let mut stamp = snap.stamp;
    stamp.parent_generation = 0;
    stamp.sequences_revision = None;
    stamp.grasp_setup_revision = None;
    stamp.gripper_calib_revision = None;
    stamp.calibration_revision = None;
    Ok(PreparedJointAction {
        kind: PreparedActionKind::MoveToPose,
        stamp,
        start: snap.commanded_positions.clone(),
        target,
        limits,
        speed_scale,
        prepared_quintic,
        approach_leg,
        approach_outcome,
        tag,
        expected_duration_s,
        settle: true,
        checked_joints: None,
    })
}

/// Off-thread preparation for `/api/v1/action/replay` from a published [`ActionSnapshot`].
pub fn prepare_replay(
    snap: &ActionSnapshot,
    body: &Value,
) -> Result<PreparedReplayAction, ArmError> {
    if !body.is_object() {
        return Err(MotionError::InvalidCommand("Command body must be an object".into()).into());
    }
    let request = replay::parse_replay(body)?;
    let input = snap.replay_input(request, snap.owner.authority.epoch)?;
    prepare_replay_from_input(snap, input)
}

/// Off-thread preparation from an already-captured [`ReplayInput`].
pub fn prepare_replay_from_input(
    snap: &ActionSnapshot,
    input: ReplayInput,
) -> Result<PreparedReplayAction, ArmError> {
    let plan = replay::plan(input)?;
    let tool_digest = snap.env.tool_digest_hash;
    let eff_speed = plan.input.request.speed * plan.power_scale.unwrap_or(1.0);
    let expected_duration_s = plan.approach.duration + plan.duration / eff_speed.max(1e-6) + 0.5;
    let mut stamp = snap.stamp;
    stamp.parent_generation = 0;
    stamp.poses_revision = None;
    stamp.sequences_revision = None;
    stamp.grasp_setup_revision = None;
    stamp.gripper_calib_revision = None;
    stamp.calibration_revision = None;
    Ok(PreparedReplayAction {
        stamp,
        start: snap.commanded_positions.clone(),
        plan,
        tool_digest,
        expected_duration_s,
    })
}

/// Result of off-thread `prepare_move_to` / `prepare_move_relative`.
#[derive(Debug, Clone)]
#[allow(clippy::large_enum_variant)]
pub enum PreparedMoveAction {
    Cartesian(PreparedCartesianAction),
    Joint(PreparedJointAction),
}

impl PreparedMoveAction {
    pub fn kind(&self) -> PreparedActionKind {
        match self {
            Self::Cartesian(c) => c.kind,
            Self::Joint(j) => j.kind,
        }
    }

    pub fn expected_duration_s(&self) -> f64 {
        match self {
            Self::Cartesian(c) => c.expected_duration_s,
            Self::Joint(j) => j.expected_duration_s,
        }
    }

    pub fn to_plan_slot(&self, child: Option<ChildSpec>) -> Result<PlanSlot, &'static str> {
        match self {
            Self::Cartesian(c) => c.to_plan_slot(child),
            Self::Joint(j) => j.to_plan_slot(child),
        }
    }
}

/// Off-thread preparation for `/api/v1/action/move_to` from a published [`ActionSnapshot`].
pub fn prepare_move_to(
    snap: &ActionSnapshot,
    body: &Value,
) -> Result<PreparedMoveAction, ArmError> {
    prepare_move_with_branch_hint(snap, body, false).map_err(|(e, _)| e)
}

/// Off-thread preparation for `/api/v1/action/move_relative` from a published [`ActionSnapshot`].
pub fn prepare_move_relative(
    snap: &ActionSnapshot,
    body: &Value,
) -> Result<PreparedMoveAction, ArmError> {
    prepare_move_with_branch_hint(snap, body, true).map_err(|(e, _)| e)
}

/// Off-thread preparation for `move_to` / `move_relative`, additionally reporting whether
/// `path: "joint"` is feasible when a straight line fails with `IK_BRANCH_FLIP` (so WS can
/// append `JOINT_PATH_HINT` without taking `SupervisorLock`).
pub fn prepare_move_with_branch_hint(
    snap: &ActionSnapshot,
    body: &Value,
    relative: bool,
) -> Result<PreparedMoveAction, (ArmError, bool)> {
    prepare_move_common(snap, body, relative)
}

fn joint_goal_feasible_off_lock(snap: &ActionSnapshot, q: &[f64; 6]) -> bool {
    let target = crate::supervisor::joint_goal_target_from(
        &snap.commanded_positions,
        q,
        snap.env.config.arm_dof(),
        snap.env.config.gripper_index(),
    );
    let limits = snap.env.planning_limits(None);
    let scope = crate::model::PlanningScope::arm_only(&snap.env.config);
    if target
        .iter()
        .zip(&snap.env.config.limits)
        .any(|(t, l)| !t.is_finite() || *t < l.min_position || *t > l.max_position)
    {
        return false;
    }
    if motion::check_planning_limits_f32(&snap.commanded_positions, &snap.env.config.limits, scope, Some(0.0)).is_err()
        || motion::check_planning_limits_f32(&target, &snap.env.config.limits, scope, None).is_err()
    {
        return false;
    }
    let zeros = vec![0.0f32; snap.env.config.dof];
    let Ok(traj) = TrajectoryPlanner::plan(
        &snap.commanded_positions,
        &zeros,
        &target,
        &zeros,
        None,
        &limits,
    ) else {
        return false;
    };
    if motion::check_quintic_planning_limits(&traj, &snap.env.config.limits, scope).is_err() {
        return false;
    }
    if let Some(ws) = snap.env.workspace_policy.as_ref() {
        check_quintic_workspace_from_measured_off_lock(
            &traj,
            &snap.commanded_positions,
            Some(&snap.measured_positions),
            ws,
            &snap.env.config.camera_mount,
            &snap.env.config.arm_model,
            snap.env.config.tcp_offset,
        )
        .is_ok()
    } else {
        true
    }
}

fn prepare_move_common(
    snap: &ActionSnapshot,
    body: &Value,
    relative: bool,
) -> Result<PreparedMoveAction, (ArmError, bool)> {
    let no_hint = |e: ArmError| (e, false);
    if !body.is_object() {
        return Err(no_hint(
            MotionError::InvalidCommand("Command body must be an object".into()).into(),
        ));
    }
    let kind_name = if relative { "move_relative" } else { "move_to" };
    let (spec, mut speed, tag) = if relative {
        motion::parse_move_relative(body)
            .map_err(ArmError::from)
            .map_err(no_hint)?
    } else {
        motion::parse_move_to(body)
            .map_err(ArmError::from)
            .map_err(no_hint)?
    };
    let precise = motion::flag(body, "precise", false).map_err(ArmError::from).map_err(no_hint)?;
    let request = backlash::parse_request(body).map_err(ArmError::from).map_err(no_hint)?;
    let path_mode = motion::parse_path_mode(body).map_err(ArmError::from).map_err(no_hint)?;
    let same_side = precise || request != backlash::Request::Profile;
    let jog = motion::parse_jog(body, relative, path_mode, same_side).map_err(ArmError::from).map_err(no_hint)?;
    if path_mode == PathMode::Joint && body.get("speed").is_some_and(|v| !v.is_null()) {
        return Err(no_hint(
            MotionError::InvalidCommand(
                "speed applies to path \"linear\"; path \"joint\" takes speed_scale (0.1..1.0)"
                    .into(),
            )
            .into(),
        ));
    }
    let linear_speed_scale = if path_mode == PathMode::Linear {
        if let Some(s) = motion::num(body, "speed_scale")
            .map_err(ArmError::from)
            .map_err(no_hint)?
        {
            if !(0.05..=1.0).contains(&s) {
                return Err(no_hint(
                    MotionError::InvalidCommand("speed_scale must be in [0.05, 1.0]".into()).into(),
                ));
            }
            if body.get("speed").is_none_or(Value::is_null) {
                speed.linear = (motion::MAX_LINEAR_MPS * s).min(motion::MAX_LINEAR_MPS);
                speed.angular = (motion::MAX_ANGULAR_RPS * s).min(motion::MAX_ANGULAR_RPS);
            }
            Some(s)
        } else {
            None
        }
    } else {
        None
    };
    let input = snap.plan_input_in(GoalFrame::Tcp).map_err(no_hint)?;
    let (goal, opts) = motion::resolve_goal_opts(&input, &spec);
    let seeds = motion::goal_seeds(&input, &goal, &snap.env.goal_seed_poses());
    let mut stamp = snap.stamp;
    stamp.parent_generation = 0;
    stamp.poses_revision = None;
    stamp.sequences_revision = None;
    stamp.grasp_setup_revision = None;
    stamp.gripper_calib_revision = None;
    stamp.calibration_revision = None;

    match path_mode {
        PathMode::Linear => {
            if snap.env.config.active_tool.commissioning_required {
                let scale_ok = linear_speed_scale.is_none_or(|s| s <= 0.2 + 1e-6);
                let speed_ok = speed.linear <= 0.2 * motion::MAX_LINEAR_MPS + 1e-6
                    && speed.angular <= 0.2 * motion::MAX_ANGULAR_RPS + 1e-6;
                if !scale_ok || !speed_ok {
                    return Err(no_hint(
                        SafetyError::CommissioningRequired(format!(
                            "{kind_name} (requires speed_scale <= 0.2 or speed <= {:.3} m/s / {:.2} rad/s)",
                            0.2 * motion::MAX_LINEAR_MPS,
                            0.2 * motion::MAX_ANGULAR_RPS
                        ))
                        .into(),
                    ));
                }
            }
            let approach = if same_side {
                snap.env.approach_plan("move_to_precise", request)
            } else {
                Err(None)
            };
            let half_rel = relative.then(|| SupervisorInner::half_relative_goal(&input, &spec)).flatten();
            let (direct, return_cert) = match SupervisorInner::plan_cartesian_certified_off_lock(&input, Some(&snap.measured_positions), goal, speed, opts, half_rel) {
                Ok(pair) => pair,
                Err((arm_err, is_flip)) => {
                    let hint = is_flip
                        && motion::solve_goal_joints(&input, &goal, opts, &seeds).ok().is_some_and(|q| joint_goal_feasible_off_lock(snap, &q));
                    return Err((arm_err, hint));
                }
            };
            let pre = match &approach {
                Ok(plan) => backlash::plan_cartesian_pre(&input, &direct, plan, None, speed, opts),
                Err(Some(r)) => backlash::Pre::Direct((*r).to_string()),
                Err(None) => backlash::Pre::Off,
            };
            let approach_ok = approach.ok();
            let direct_backup = approach_ok.as_ref().map(|_| direct.clone());
            let mut resolved = resolve_cartesian_legs_with_rules(
                &input, &snap.env.config.limits, direct, pre, approach_ok.as_ref(), None,
                snap.env.config.active_tool.commissioning_required, snap.owner.torque_or_power_hold,
            ).map_err(no_hint)?;
            let leg1_cert = if resolved.approach_leg.is_some() {
                match SupervisorInner::certify_cartesian_path_off_lock(&input, Some(&snap.measured_positions), &resolved.path, "plan") {
                    Ok(cert) => cert,
                    Err(_) => {
                        if let Some(d) = direct_backup {
                            resolved = ResolvedCartesianLegs { expected_duration_s: d.duration + 0.5, path: d, approach_leg: None, outcome: Some(backlash::Outcome::direct("pre_path: workspace certificate failed")) };
                        }
                        return_cert
                    }
                }
            } else { return_cert };
            let return_cert = leg1_cert.map(|c| c.with_identity(snap.stamp.admission.stop_gen, 0, 0));
            let expected_duration_s = resolved.expected_duration_s;
            Ok(PreparedMoveAction::Cartesian(PreparedCartesianAction {
                kind: if relative {
                    PreparedActionKind::MoveRelativeLinear
                } else {
                    PreparedActionKind::MoveToLinear
                },
                stamp,
                start: snap.commanded_positions.clone(),
                measured_start: snap.measured_positions.clone(),
                input,
                jog: jog && resolved.approach_leg.is_none(),
                resolved,
                return_cert,
                tag,
                expected_duration_s,
            }))
        }
        PathMode::Joint => {
            let speed_scale = crate::poses::speed_scale(body).map_err(no_hint)?;
            if snap.env.config.active_tool.commissioning_required && speed_scale > 0.2 + 1e-6 {
                return Err(no_hint(
                    SafetyError::CommissioningRequired(format!(
                        "{kind_name} (speed_scale {speed_scale:.2} > 0.2)"
                    ))
                    .into(),
                ));
            }
            let q = motion::solve_goal_joints(&input, &goal, opts, &seeds)
                .map_err(ArmError::from)
                .map_err(no_hint)?;
            let jsnap = snap.joint_goal_snapshot(speed_scale);
            let target = crate::supervisor::joint_goal_target_from(
                &jsnap.start,
                &q,
                jsnap.arm_dof,
                jsnap.gripper_index,
            );
            let approach_req = if same_side {
                request
            } else {
                // Plain `move_to` (not `precise` and default profile request) never applies `move_to_precise`.
                backlash::Request::Profile
            };
            let approach_use = if same_side { "move_to_precise" } else { "" };
            let scope = Some(crate::model::PlanningScope::arm_only(&snap.env.config));
            let (prepared_quintic, approach_leg, approach_outcome, expected_duration_s) =
                prepare_joint_motion_off_lock(snap, &target, &jsnap.limits, approach_use, approach_req, scope).map_err(|e| {
                    if relative { SupervisorInner::attach_relative_joint_advice_off_lock(&input, &spec, opts, &seeds, &jsnap, e, |ht| prepare_joint_motion_off_lock(snap, ht, &jsnap.limits, approach_use, approach_req, scope).is_ok()) } else { e }
                }).map_err(no_hint)?;
            Ok(PreparedMoveAction::Joint(PreparedJointAction {
                kind: if relative {
                    PreparedActionKind::MoveRelativeJoint
                } else {
                    PreparedActionKind::MoveToJoint
                },
                stamp,
                start: snap.commanded_positions.clone(),
                target,
                limits: jsnap.limits,
                speed_scale,
                prepared_quintic,
                approach_leg,
                approach_outcome,
                tag,
                expected_duration_s,
                settle: false,
                checked_joints: scope,
            }))
        }
    }
}

/// Off-thread helper: stage a prepared Cartesian macro child into a [`PlanSlot`].
pub fn prepare_child_cartesian_slot(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    prepare_child_cartesian_slot_with_approach(start, path, power_scale, None, child)
}

/// Off-thread helper: stage a prepared Cartesian macro child with an optional second-leg
/// same-side approach quintic into a [`PlanSlot`].
pub fn prepare_child_cartesian_slot_with_approach(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    approach_then: Option<StagedQuinticLeg>,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    prepare_child_cartesian_slot_with_options(start, path, power_scale, approach_then, false, child)
}

/// Off-thread helper: stage a prepared Cartesian / swept-joint [`JointPath`] macro child into a
/// [`PlanSlot`], optionally enforcing owner-side J7 hold lock and exact start/quiescence gates.
pub fn prepare_child_cartesian_slot_with_options(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    approach_then: Option<StagedQuinticLeg>,
    lock_j7_hold: bool,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    if start.len() != path.dof || start.len() > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let mut slot = PlanSlot::default();
    for (q, &s) in path.q.iter().zip(&path.s) {
        slot.path.push(&q[..path.dof], s)?;
    }
    let mut start_arr = [0.0f32; MAX_DOF];
    start_arr[..start.len()].copy_from_slice(start);
    slot.primitive = Primitive::Action(StagedAction::Cartesian {
        child: Some(child), kind: PreparedActionKind::MoveToLinear, dof: path.dof as u8,
        start: start_arr, measured_start: [0.0; MAX_DOF], has_measured_start: false,
        duration_s: path.duration, power_scale, approach_then, lock_j7_hold,
    });
    Ok(slot)
}

/// Stage a pre-certified [`PreparedQuintic`] macro child into a [`PlanSlot`] with V1 identity binding.
pub fn prepare_child_joint_slot_certified(
    snap: &ActionSnapshot, prepared: &PreparedQuintic, limits: &[JointLimit], child: ChildSpec,
    checked_joints: Option<crate::model::PlanningScope>,
) -> Result<PlanSlot, &'static str> {
    let dof = prepared.start.len();
    if dof == 0 || dof > MAX_DOF || prepared.target.len() != dof || limits.len() != dof { return Err("INVALID_COMMAND"); }
    let (mut s, mut v0, mut t, mut mv) = ([0.0f32; MAX_DOF], [0.0f32; MAX_DOF], [0.0f32; MAX_DOF], [0.0f32; MAX_DOF]);
    s[..dof].copy_from_slice(&prepared.start);
    let v0_n = prepared.v0.len().min(dof);
    v0[..v0_n].copy_from_slice(&prepared.v0[..v0_n]);
    t[..dof].copy_from_slice(&prepared.target);
    let mut requested_target = t;
    requested_target[..dof].copy_from_slice(&prepared.requested_target);
    for (i, l) in limits.iter().enumerate() { mv[i] = l.max_velocity; }
    let mut slot = PlanSlot::default();
    slot.set(Primitive::Action(StagedAction::Joint {
        child: Some(child), kind: PreparedActionKind::MoveToPose, dof: dof as u8, start: s, v0, target: t, requested_target,
        duration_s: prepared.traj.duration, max_velocity: mv, power_scale: prepared.power_scale,
        settle: true, approach_then: None, checked_joints: checked_joints.map(|c| c.mask),
    }));
    slot.static_restricted = prepared.static_restricted;
    slot.return_cert = prepared.return_cert.map(|c| c.with_identity(snap.stamp.admission.stop_gen, child.ticket.parent.0, child.ticket.child_seq));
    slot.measured_start = (prepared.measured.len() == dof).then(|| { let mut m = [0.0f32; MAX_DOF]; m[..dof].copy_from_slice(&prepared.measured); m });
    Ok(slot)
}

/// Off-thread helper: stage a prepared gripper macro child into a [`PlanSlot`].
#[allow(clippy::too_many_arguments)]
pub fn prepare_child_gripper_slot(
    start: &[f32],
    command: GripperCommand,
    fraction: Option<f64>,
    grasp: bool,
    speed: f64,
    timeout_s: Option<f64>,
    max_budget_s: Option<f64>,
    extend_pos_force_close_timeout: bool,
    child: ChildSpec,
    learn: StagedLearn,
) -> Result<PlanSlot, &'static str> {
    let request = GripperRequest { command, fraction, grasp, speed, timeout_s, tag: None };
    prepare_child_gripper_slot_with_torque(start, &request, None, max_budget_s, extend_pos_force_close_timeout, child, learn)
}

pub(crate) fn prepare_child_gripper_slot_with_torque(
    start: &[f32],
    request: &GripperRequest,
    close_torque_nm: Option<f32>,
    max_budget_s: Option<f64>,
    extend_pos_force_close_timeout: bool,
    child: ChildSpec,
    learn: StagedLearn,
) -> Result<PlanSlot, &'static str> {
    let dof = start.len();
    if dof == 0 || dof > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let mut s = [0.0f32; MAX_DOF];
    s[..dof].copy_from_slice(start);
    let mut slot = PlanSlot::default();
    slot.set(Primitive::Action(StagedAction::Gripper {
        learn,
        child: Some(child),
        dof: dof as u8,
        start: s,
        command: request.command.into(),
        fraction: request.fraction,
        grasp: request.grasp,
        close_torque_nm,
        speed: request.speed,
        timeout_s: request.timeout_s,
        max_budget_s,
        extend_pos_force_close_timeout,
        speed_scale: None,
    }));
    Ok(slot)
}

/// Off-thread helper: stage a prepared replay macro child into a [`PlanSlot`].
/// Always carries `plan.prepared_approach` (and its original planned `start`) directly from
/// `plan` so a caller can never substitute a different start pose than the one fitted & swept.
pub fn prepare_child_replay_slot(
    plan: &ReplayPlan,
    tool_digest: u64,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    let approach = plan.prepared_approach.ok_or("INVALID_COMMAND")?;
    let dof = usize::from(approach.dof);
    if dof == 0 || dof > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let episode = EpisodeRef::new(&plan.input.request.episode).ok_or("INVALID_COMMAND")?;
    let mut slot = PlanSlot::default();
    for (i, sample) in plan.samples.iter().enumerate() {
        slot.path.push(sample, i as f64)?;
    }
    slot.replay_approach = Some(approach);
    slot.primitive = Primitive::Action(StagedAction::Replay {
        child: Some(child),
        dof: dof as u8,
        start: approach.start,
        episode,
        speed: plan.input.request.speed as f32,
        gripper: plan.input.request.gripper,
        sample_dt: plan.sample_dt,
        duration_s: plan.duration,
        power_scale: plan.power_scale,
        approach_duration_s: approach.duration_s,
        approach_power_scale: approach.power_scale,
        tool_digest,
    });
    slot.static_restricted = plan.input.static_restricted;
    Ok(slot)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn fit_quintic_power_off_lock(
    traj: crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    v0: &[f32],
    target: &[f32],
    limits: &[JointLimit],
    budget: Option<&PowerBudget>,
    arm: &crate::chain::ArmModel,
    strict_lowering: bool,
) -> Result<(crate::trajectory::MultiJointQuinticTrajectory, Option<f64>), ArmError> {
    crate::power::power_fit_quintic_with(
        budget,
        arm,
        arm.arm_dof(),
        traj,
        start,
        v0,
        target,
        limits,
        true,
        strict_lowering,
    )
}

fn workspace_samples_and_check_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory, _start: &[f32], measured: Option<&[f32]>,
    ws: &WorkspacePolicy, cam: &crate::model::CameraMount, arm: &crate::chain::ArmModel, tcp_offset: [f64; 3],
) -> Result<Vec<Vec<f32>>, ArmError> {
    let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(arm, ws, cam, tcp_offset);
    eval.certify_quintic_from_measured(measured, traj, 0, 0, "sweep").map_err(|f| {
        if f.return_witness.is_some() { crate::chain::workspace_failure_to_detailed_arm_error(&f, None) } else { SafetyError::from_workspace(f).into() }
    })?;
    Ok(SupervisorInner::trajectory_samples(traj))
}

pub(crate) fn check_quintic_workspace_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    ws: &WorkspacePolicy,
    cam: &crate::model::CameraMount,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
) -> Result<(), ArmError> {
    workspace_samples_and_check_off_lock(traj, start, None, ws, cam, arm, tcp_offset).map(|_| ())
}

pub(crate) fn check_quintic_workspace_from_measured_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    measured: Option<&[f32]>,
    ws: &WorkspacePolicy,
    cam: &crate::model::CameraMount,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
) -> Result<(), ArmError> {
    workspace_samples_and_check_off_lock(traj, start, measured, ws, cam, arm, tcp_offset).map(|_| ())
}

pub(crate) fn build_prepared_quintic_off_lock(
    snap: &ActionSnapshot,
    target: &[f32],
    limits: &[JointLimit],
    scope: Option<crate::model::PlanningScope>,
) -> Result<PreparedQuintic, ArmError> {
    let cfg = &snap.env.config;
    for (p, l) in target.iter().zip(&cfg.limits) {
        if !p.is_finite() {
            return Err(SafetyError::InvalidValue.into());
        }
        if *p < l.min_position || *p > l.max_position {
            return Err(SafetyError::SoftLimitExceeded {
                joint: l.name.clone(),
                value: *p,
                min: l.min_position,
                max: l.max_position,
            }
            .into());
        }
    }
    let requested_target = target.to_vec();
    let mut effective_target = requested_target.clone();
    if snap.executor {
        crate::rt_core::requests::motion::filter_hold_targets(snap.torque_hold, snap.power_hold, &mut effective_target);
    }
    let target = effective_target.as_slice();
    if let Some(sc) = scope {
        motion::check_start_planning_limits_f32(&snap.commanded_positions, &cfg.limits, sc, Some(0.0))?;
        motion::check_planning_limits_f32(target, &cfg.limits, sc, None)?;
    }
    let zero_v = vec![0.0f32; cfg.dof];
    let traj = TrajectoryPlanner::plan(
        &snap.commanded_positions,
        &snap.commanded_velocities,
        target,
        &zero_v,
        None,
        limits,
    )?;
    let (traj, power_scale) = fit_quintic_power_off_lock(
        traj,
        &snap.commanded_positions,
        &snap.commanded_velocities,
        target,
        limits,
        snap.env.power_budget.as_ref(),
        &cfg.arm_model,
        snap.owner.static_restricted,
    )?;
    if let Some(sc) = scope {
        motion::check_quintic_planning_limits(&traj, &cfg.limits, sc)?;
    }
    let return_cert = if let Some(ws) = snap.env.workspace_policy.as_ref() {
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        Some(eval.certify_quintic_from_measured(Some(&snap.measured_positions), &traj, snap.env.workspace_revision, snap.stamp.admission.estop_epoch, "sweep").map_err(|f| {
            if f.return_witness.is_some() { crate::chain::workspace_failure_to_detailed_arm_error(&f, None) } else { SafetyError::from_workspace(f).into() }
        })?.with_identity(snap.stamp.admission.stop_gen, 0, 0))
    } else { None };
    Ok(PreparedQuintic {
        start: snap.commanded_positions.clone(), measured: snap.measured_positions.clone(), v0: snap.commanded_velocities.clone(),
        target: effective_target, requested_target, limits: limits.to_vec(), workspace_revision: snap.env.workspace_revision, tcp_offset: cfg.tcp_offset,
        power: snap.env.power_budget.clone(), static_restricted: snap.owner.static_restricted, checked_workspace: snap.env.workspace_policy.is_some(),
        return_cert, traj, power_scale,
    })
}

/// **Single off-thread joint motion planner** (shared by `move_to_pose` and `move_to`/`move_relative`
/// `path: "joint"` across BOTH Legacy and RT Executor owners): resolves and validates both legs
/// when same-side backlash approach applies, or falls back cleanly to a validated direct quintic.
#[allow(clippy::type_complexity)]
fn prepare_joint_motion_off_lock(
    snap: &ActionSnapshot,
    target: &[f32],
    limits: &[JointLimit],
    approach_use: &str,
    request: backlash::Request,
    scope: Option<crate::model::PlanningScope>,
) -> Result<(PreparedQuintic, Option<PreparedApproachLeg>, Option<backlash::Outcome>, f64), ArmError> {
    let cfg = &snap.env.config;
    let approach_plan = if approach_use.is_empty() {
        Err(None)
    } else {
        snap.env.approach_plan(approach_use, request)
    };
    let direct_fallback = |reason: Option<String>| -> Result<_, ArmError> {
        let pq = build_prepared_quintic_off_lock(snap, target, limits, scope)?;
        let dur = pq.traj.duration;
        Ok((pq, None, reason.map(backlash::Outcome::direct), dur))
    };
    let plan = match approach_plan {
        Ok(p) => p,
        Err(None) => return direct_fallback(None),
        Err(Some(r)) => return direct_fallback(Some(r.to_string())),
    };
    if snap.owner.torque_or_power_hold {
        return direct_fallback(Some("segment: a torque or power hold is in force".into()));
    }
    let delta = plan.policy.delta_rad();
    let (pre, signs) = match backlash::pre_target_scoped(target, &plan.joints, delta, &cfg.limits, scope) {
        Ok(x) => x,
        Err(r) => return direct_fallback(Some(format!("pre_target: {r}"))),
    };
    let mut seg_limits = plan.seg_limits.clone();
    for (seg, lim) in seg_limits.iter_mut().zip(limits) {
        seg.max_velocity = seg.max_velocity.min(lim.max_velocity);
    }
    let (seg, seg_scale, _) = match validate_approach_segment_off_lock(
        &pre,
        target,
        &seg_limits,
        &cfg.limits,
        scope,
        snap.env.workspace_policy.as_ref(),
        &cfg.camera_mount,
        &cfg.arm_model,
        cfg.tcp_offset,
        snap.env.power_budget.as_ref(),
        snap.owner.static_restricted,
        cfg.active_tool.commissioning_required,
        None,
    ) {
        Ok(x) => x,
        Err(r) => return direct_fallback(Some(r)),
    };
    let leg1 = match build_prepared_quintic_off_lock(snap, &pre, limits, scope) {
        Ok(pq) => pq,
        Err(e) => return direct_fallback(Some(format!("pre_target: {}", arm_err_code_str(e)))),
    };
    let dof = target.len();
    let mut target_arr = [0.0f32; MAX_DOF];
    target_arr[..dof].copy_from_slice(target);
    let staged = StagedQuinticLeg {
        target: target_arr,
        duration_s: seg.duration,
        power_scale: seg_scale,
    };
    let total_dur = leg1.traj.duration + seg.duration;
    let outcome = backlash::Outcome::same_side(&signs, plan.arm_dof, Vec::new());
    Ok((
        leg1,
        Some(PreparedApproachLeg {
            seg,
            target: target.to_vec(),
            power_scale: seg_scale,
            staged,
        }),
        Some(outcome),
        total_dur,
    ))
}

// ---------------------------------------------------------------------------------------
// ONE owner-side install function per request kind (7 functions, Legacy + RT Executor)

/// Outcome of a standalone install (`ActionId`, expected duration s).
pub type InstalledAction = (u64, f64);

/// **1. ONE owner-side install for linear Cartesian moves** (`move_to`, `move_relative`).
/// Legacy passes `PreparedCartesianAction`; RT Executor passes a pinned `PlanSlotRef`.
pub fn install_move_cartesian(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    payload: CartesianInstallPayload,
) -> Result<InstalledAction, ArmError> {
    check_action_authority(inner, stamp, ctx, true, true)
        .map_err(|r| r.into_arm_error(inner))?;
    match payload {
        CartesianInstallPayload::Legacy(prep) => {
            check_start_fresh(&inner.commanded_positions, &prep.start).map_err(|r| r.into_arm_error(inner))?;
            let end_q = prep
                .resolved
                .path
                .q
                .last()
                .ok_or_else(|| ActionRefusal::new("PLAN_STALE").into_arm_error(inner))?;
            if !inner.cartesian_samples_keep_j7(&prep.start, &prep.resolved.path.q) { return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner)); }
            check_measured_fresh(inner, &prep.measured_start, end_q, "plan")
                .map_err(|r| commit_refusal_to_arm_error(inner, CommitRefusal::code(r.code)))?;
            inner.check_cartesian_path_planning_legacy(&inner.commanded_positions, &prep.resolved.path)?;
            if let Some(leg) = prep.resolved.approach_leg.as_ref() {
                motion::check_quintic_planning_limits(&leg.seg, &inner.config.limits, crate::model::PlanningScope::arm_only(&inner.config))?;
            }
            let epoch = inner.safety.epoch_id();
            let admitted = consume_action_admission(inner, stamp, ctx.stop_generation).map_err(|r| r.into_arm_error_with_epoch(epoch))?;
            let (jog, approach_seg) = (prep.jog, prep.resolved.approach_leg.map(|l| (l.seg, l.target, l.power_scale)));
            let installed = SupervisorInner::install_resolved_path(
                admitted, &prep.input, prep.resolved.path, approach_seg, prep.resolved.outcome.as_ref(), prep.kind.action_kind_str(), prep.tag,
            )?;
            if jog { motion::set_active_path_jog(&mut inner.active_trajectory, installed.0); }
            Ok(installed)
        }
        CartesianInstallPayload::Slot { kind, dof, start, measured_start, slot, duration_s, power_scale, approach_then } => {
            install_move_cartesian_slot_rt(inner, stamp, ctx, kind, dof, &start, measured_start.as_ref(), slot, duration_s, power_scale, approach_then)
                .map_err(|r| commit_refusal_to_arm_error(inner, r))
        }
    }
}

/// Payload for [`install_move_cartesian`].
pub enum CartesianInstallPayload {
    Legacy(Box<PreparedCartesianAction>),
    Slot {
        kind: PreparedActionKind,
        dof: usize,
        start: [f32; MAX_DOF],
        measured_start: Option<[f32; MAX_DOF]>,
        slot: PlanSlotRef<PlanSlot>,
        duration_s: f64,
        power_scale: Option<f64>,
        approach_then: Option<StagedQuinticLeg>,
    },
}

/// Single zero-alloc RT validator for an optional second-leg same-side approach quintic
/// (shared by `install_move_cartesian_slot_rt`, `install_move_joint_rt`, and
/// `install_macro_child_slot_rt`): enforces finite duration/target, safety motion validation,
/// planning-limit certification, and inline swept-workspace keepout BEFORE admission consumption.
fn validate_approach_leg_rt(
    inner: &mut SupervisorInner, epoch: u64, dof: usize, leg_start: &[f32], leg: StagedQuinticLeg,
    scope: Option<crate::model::PlanningScope>, approach_cert: Option<crate::chain::ApproachCertBinding>,
    expected_child: Option<(u64, u32)>,
) -> Result<(crate::trajectory::MultiJointQuinticTrajectory, StagedQuinticLeg), CommitRefusal> {
    if !leg.duration_s.is_finite() || leg.duration_s <= 0.0 || leg.target[..dof].iter().any(|v| !v.is_finite()) { return Err(CommitRefusal::code("INVALID_COMMAND")); }
    inner.safety.validate_motion_command(Some(epoch), &leg.target[..dof], &inner.config.limits).map_err(|e| CommitRefusal::code(static_code(ArmError::Safety(e))))?;
    let zeros = [0.0f32; MAX_DOF];
    let seg = crate::trajectory::MultiJointQuinticTrajectory::new(&leg_start[..dof], &zeros[..dof], &leg.target[..dof], &zeros[..dof], leg.duration_s).map_err(|_| CommitRefusal::code("INVALID_COMMAND"))?;
    if let Some(sc) = scope { motion::check_quintic_planning_limits_rt(&seg, &inner.config.limits, sc)?; }
    if inner.workspace_policy().is_some() {
        let Some(ac) = approach_cert else { return Err(CommitRefusal::code("PLAN_STALE")); };
        let (pid, cseq) = expected_child.unwrap_or((0, 0));
        if !ac.matches(
            inner.workspace_revision, inner.safety.epoch_id(), inner.current_stop_gen(), pid, cseq,
            &leg_start[..dof], &leg.target[..dof], leg.duration_s,
        ) {
            return Err(CommitRefusal::code("PLAN_STALE"));
        }
    }
    inner.check_static_load_endpoint_inline(&leg_start[..dof], &leg.target[..dof]).map_err(CommitRefusal::code)?;
    Ok((seg, leg))
}

use crate::rt_core::requests::motion::verify_staged_hold_target;

fn bridge_refusal(err: crate::supervisor::MeasuredStartFenceErr) -> CommitRefusal {
    use crate::supervisor::MeasuredStartFenceErr::*;
    CommitRefusal::code(match err { PlanStale => "PLAN_STALE", WorkspaceViolation => "WORKSPACE_VIOLATION" })
}

#[allow(clippy::too_many_arguments)]
fn install_move_cartesian_slot_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    kind: PreparedActionKind,
    dof: usize,
    start: &[f32; MAX_DOF],
    measured_start: Option<&[f32; MAX_DOF]>,
    slot: PlanSlotRef<PlanSlot>,
    duration_s: f64,
    power_scale: Option<f64>,
    approach_then: Option<StagedQuinticLeg>,
) -> Result<InstalledAction, CommitRefusal> {
    if dof == 0 || dof > MAX_DOF { return Err(CommitRefusal::code("INVALID_COMMAND")); }
    let mut post_q = [0.0f32; MAX_DOF];
    let (post_dof, _) = inner.post_quiesce_commanded_positions(&mut post_q);
    check_start_fresh(&post_q[..post_dof], &start[..dof]).map_err(|r| CommitRefusal::code(r.code))?;
    inner.validate_prepared_joint_path(dof, &slot.path, duration_s)?;
    if !inner.cartesian_samples_keep_j7(&start[..dof], slot.path.samples()) { return Err(CommitRefusal::code("PLAN_STALE")); }
    let last_slice = &slot.path.samples()[slot.path.len() - 1][..dof];
    let mut last_buf = [0.0f32; MAX_DOF];
    last_buf[..dof].copy_from_slice(last_slice);
    if inner.workspace_policy().is_some() {
        let Some(m) = measured_start else { return Err(CommitRefusal::code("PLAN_STALE")); };
        let arm_dof = inner.config.arm_dof().min(dof);
        let cert = slot.return_cert.as_ref().filter(|c| c.matches_cartesian(slot.path.samples(), slot.path.params(), arm_dof, duration_s));
        inner.check_measured_start_bridge_rt(cert, crate::chain::CertCurveKind::Linear, &m[..dof], &slot.path.samples()[0][..dof], &last_buf[..dof], None, "plan")
            .map_err(bridge_refusal)?;
    }
    check_cartesian_path_planning_rt(inner, dof, &post_q[..post_dof], slot.path.samples())?;
    if inner.gravity_comp.is_some() {
        return Err(CommitRefusal::code("MOTION_BUSY"));
    }
    inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
    let arm_scope = Some(crate::model::PlanningScope::arm_only(&inner.config));
    let then_traj = match approach_then {
        Some(leg) => Some(validate_approach_leg_rt(
            inner, stamp.admission.estop_epoch, dof, &last_buf[..dof], leg, arm_scope, slot.approach_cert, None,
        )?),
        None => None,
    };
    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)
        .map_err(|r| CommitRefusal::code(r.code))?;
    let (this, proof) = admitted
        .consume()
        .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
    this.check_terminal_fifo_for_new_action()
        .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
    if let Some(old_id) = this.macro_run.as_ref().map(|m| m.id) {
        let _ = this.quiesce_macro_children_rt(old_id);
    }
    let duration = this
        .start_path_motion_slice_inner(&proof, stamp.admission.estop_epoch, &last_buf[..dof], duration_s)
        .map_err(|e| CommitRefusal::code(static_code(e)))?;
    let id = this.begin_action_rt_tagged(kind.action_kind_str(), slot.action_tag);
    if let Some(s) = power_scale {
        this.note_action_power_scale(id, s);
    }
    let arm_dof = this.config.arm_dof();
    let base_ref = Reference::Path(motion::PathTrajectory::from_plan_slot(slot, dof, arm_dof, duration_s));
    let total_dur = if let Some((seg, leg)) = then_traj {
        let d2 = seg.duration;
        if let Some(s) = leg.power_scale {
            this.note_action_power_scale(id, s);
        }
        crate::rt_core::scratch::copy_into(&mut this.target_positions, &leg.target[..dof]);
        this.replace_active_trajectory(Some(ActiveTrajectory::with_approach(
            Some(id),
            base_ref,
            seg,
        )));
        if let Some(a) = this.last_action.as_mut().filter(|a| a.id == id) {
            a.phase = Some(HolderLabel::new("move"));
        }
        duration + 0.5 + d2
    } else {
        this.replace_active_trajectory(Some(ActiveTrajectory::new(Some(id), base_ref)));
        duration + 0.5
    };
    Ok((id, total_dur))
}

/// **2. ONE owner-side install for joint moves** (`move_to`/`move_relative` `path: "joint"`,
/// `move_to_pose` saved pose).
pub fn install_move_joint(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    payload: JointInstallPayload,
) -> Result<InstalledAction, ArmError> {
    check_action_authority(inner, stamp, ctx, true, true)
        .map_err(|r| r.into_arm_error(inner))?;
    match payload {
        JointInstallPayload::Legacy(mut prep) => {
            check_start_fresh(&inner.commanded_positions, &prep.start)
                .map_err(|r| r.into_arm_error(inner))?;
            if prep.kind == PreparedActionKind::MoveToPose {
                inner.check_commissioning_for_ordinary_motion("move_to_pose")?;
            }
            inner.check_prepared_fresh(stamp.admission.estop_epoch)?;
            if inner.power.is_static_restricted() && !prep.prepared_quintic.static_restricted {
                return Err(MotionError::PlanStale(
                    "static overload restriction activated after plan preparation".into(),
                )
                .into());
            }
            // Pre-certify the exact executable leg1 quintic (accounting for live start/velocity
            // and side-effect-free torque/power hold preview) and optional leg2 BEFORE admission
            // consumption, using the exact same prepared duration, static-load fence, and leg-2
            // rebuild rules as RT Executor so both owners certify and install identical curves.
            let mut leg1_target = prep.prepared_quintic.target.clone();
            inner.safety.validate_motion_command(
                Some(stamp.admission.estop_epoch),
                &leg1_target,
                &inner.config.limits,
            )?;
            let torque_clamped = inner.preview_torque_hold_filter(&mut leg1_target);
            let power_clamped = inner.preview_power_hold_filter(&mut leg1_target);
            if inner.static_load_check_active() {
                let arm_n = inner
                    .config
                    .arm_dof()
                    .min(leg1_target.len())
                    .min(prep.prepared_quintic.target.len())
                    .min(inner.commanded_velocities.len())
                    .min(prep.prepared_quintic.v0.len());
                if (0..arm_n).any(|i| {
                    (leg1_target[i] - prep.prepared_quintic.target[i]).abs() > 1e-6
                        || (inner.commanded_velocities[i] - prep.prepared_quintic.v0[i]).abs() > 1e-3
                }) {
                    return Err(MotionError::PlanStale(
                        "arm target or velocity changed after static load certification".into(),
                    )
                    .into());
                }
                let cur_q = inner.commanded_positions.clone();
                if inner
                    .check_static_load_endpoint_inline(&cur_q, &leg1_target)
                    .is_err()
                {
                    return Err(MotionError::StaticLoadLimit.into());
                }
            }
            let target_clamped = leg1_target != prep.prepared_quintic.target;
            let (prepared_for_install, exact_for_install) = if let Some(scope) = prep.checked_joints {
                let reuse_ok = prep.prepared_quintic.start == inner.commanded_positions
                    && prep.prepared_quintic.measured.len() == inner.measured_positions.len()
                    && prep.prepared_quintic.measured.iter().zip(&inner.measured_positions).all(|(a, b)| (a - b).abs() < 1e-4)
                    && prep.prepared_quintic.v0 == inner.commanded_velocities
                    && !target_clamped
                    && prep.prepared_quintic.limits.as_slice() == prep.limits.as_slice()
                    && prep.prepared_quintic.workspace_revision == inner.workspace_revision
                    && prep.prepared_quintic.tcp_offset == inner.config.tcp_offset
                    && prep.prepared_quintic.power.as_ref() == inner.power_budget()
                    && (!inner.power.is_static_restricted() || prep.prepared_quintic.static_restricted)
                    && prep.prepared_quintic.checked_workspace == inner.workspace_policy().is_some();
                let res = if reuse_ok {
                    motion::check_quintic_planning_limits(&prep.prepared_quintic.traj, &inner.config.limits, scope)?;
                    (Some(prep.prepared_quintic), None)
                } else {
                    let zeros = vec![0.0f32; inner.config.dof];
                    let rebuilt = crate::trajectory::MultiJointQuinticTrajectory::new(
                        &inner.commanded_positions,
                        &inner.commanded_velocities,
                        &leg1_target,
                        &zeros,
                        prep.prepared_quintic.traj.duration,
                    )?;
                    motion::check_quintic_planning_limits(&rebuilt, &inner.config.limits, scope)?;
                    let samples = inner.workspace_samples_from_measured(&rebuilt, Some(&inner.measured_positions))?;
                    inner.check_workspace_path_from_measured(&inner.commanded_positions, Some(&inner.measured_positions), samples.iter().map(Vec::as_slice))?;
                    (None, Some((rebuilt, prep.prepared_quintic.power_scale)))
                };
                if let Some(leg) = prep.approach_leg.as_mut() {
                    if target_clamped {
                        inner.safety.validate_motion_command(
                            Some(stamp.admission.estop_epoch),
                            &leg.target,
                            &inner.config.limits,
                        )?;
                        let zeros = vec![0.0f32; inner.config.dof];
                        let rebuilt_leg2 = crate::trajectory::MultiJointQuinticTrajectory::new(
                            &leg1_target,
                            &zeros,
                            &leg.target,
                            &zeros,
                            leg.seg.duration,
                        )?;
                        motion::check_quintic_planning_limits(&rebuilt_leg2, &inner.config.limits, scope)?;
                        let samples = inner.workspace_samples(&rebuilt_leg2)?;
                        inner.check_workspace_path(&leg1_target, samples.iter().map(Vec::as_slice))?;
                        leg.seg = rebuilt_leg2;
                    } else {
                        motion::check_quintic_planning_limits(&leg.seg, &inner.config.limits, scope)?;
                    }
                    if inner.static_load_check_active()
                        && inner
                            .check_static_load_endpoint_inline(&leg1_target, &leg.target)
                            .is_err()
                    {
                        return Err(MotionError::StaticLoadLimit.into());
                    }
                }
                res
            } else {
                // Unscoped moves with a pre-planned approach leg still rebuild leg 2 if a hold
                // clamps leg 1 after preparation, preventing a jump between leg 1 and leg 2.
                if let Some(leg) = prep.approach_leg.as_mut() {
                    if target_clamped {
                        inner.safety.validate_motion_command(
                            Some(stamp.admission.estop_epoch),
                            &leg.target,
                            &inner.config.limits,
                        )?;
                        let zeros = vec![0.0f32; inner.config.dof];
                        let rebuilt_leg2 = crate::trajectory::MultiJointQuinticTrajectory::new(
                            &leg1_target,
                            &zeros,
                            &leg.target,
                            &zeros,
                            leg.seg.duration,
                        )?;
                        let samples = inner.workspace_samples(&rebuilt_leg2)?;
                        inner.check_workspace_path(&leg1_target, samples.iter().map(Vec::as_slice))?;
                        leg.seg = rebuilt_leg2;
                    }
                    if inner.static_load_check_active()
                        && inner
                            .check_static_load_endpoint_inline(&leg1_target, &leg.target)
                            .is_err()
                    {
                        return Err(MotionError::StaticLoadLimit.into());
                    }
                }
                (Some(prep.prepared_quintic), None)
            };
            let epoch = inner.safety.epoch_id();
            let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)
                .map_err(|r| r.into_arm_error_with_epoch(epoch))?;
            let (this, proof) = admitted.consume()?;
            let (_, id, d1) = this.start_quintic_exact_scoped(
                &proof,
                leg1_target,
                None,
                Some(stamp.admission.estop_epoch),
                prep.kind.action_kind_str(),
                prep.tag,
                &prep.limits,
                prepared_for_install,
                exact_for_install,
                prep.checked_joints,
            )?;
            if let Some(j) = torque_clamped {
                this.note_motion_limit(crate::model::MotionLimitReason::Torque, Some(j));
            }
            if let Some(j) = power_clamped {
                this.note_motion_limit(crate::model::MotionLimitReason::Power, Some(j));
            }
            let duration = if let Some(leg) = prep.approach_leg {
                let d2 = leg.seg.duration;
                if let Some(active) = this.active_trajectory.take() {
                    let mut wrapped =
                        ActiveTrajectory::with_approach(active.action_id, active.reference, leg.seg);
                    wrapped.motion_limits = active.motion_limits;
                    this.active_trajectory = Some(wrapped);
                }
                this.target_positions = leg.target;
                if let Some(s) = leg.power_scale {
                    this.note_action_power_scale(id, s);
                }
                if let Some(a) = this.last_action.as_mut().filter(|a| a.id == id) {
                    a.phase = Some(HolderLabel::new("move"));
                }
                d1 + d2
            } else {
                d1
            };
            if let Some(outcome) = prep.approach_outcome {
                if let Some(a) = this.last_action.as_mut().filter(|a| a.id == id) {
                    outcome.apply(a);
                }
                if let Some(a) = this.last_action.as_ref().filter(|a| a.id == id) {
                    this.mirror_rich_action_off_rt(a);
                }
            }
            Ok((id, duration))
        }
    }
}

/// Payload for [`install_move_joint`].
#[allow(clippy::large_enum_variant)]
pub enum JointInstallPayload {
    Legacy(Box<PreparedJointAction>),
}

#[allow(clippy::too_many_arguments)]
fn install_move_joint_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    kind: PreparedActionKind,
    dof: usize,
    start: &[f32; MAX_DOF],
    measured_start: Option<&[f32; MAX_DOF]>,
    staged_v0: &[f32; MAX_DOF],
    target: &[f32; MAX_DOF],
    requested_target: &[f32; MAX_DOF],
    duration_s: f64,
    max_velocity: [f32; MAX_DOF],
    power_scale: Option<f64>,
    _settle: bool,
    approach_then: Option<StagedQuinticLeg>,
    checked_joints: Option<u16>,
    slot: &PlanSlot,
) -> Result<InstalledAction, CommitRefusal> {
    if dof == 0 || dof > MAX_DOF || !duration_s.is_finite() || duration_s <= 0.0 {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    }
    if target[..dof].iter().any(|v| !v.is_finite()) {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    }
    let mut post_q = [0.0f32; MAX_DOF];
    let (post_dof, quiesce_macro_gripper) = inner.post_quiesce_commanded_positions(&mut post_q);
    check_start_fresh(&post_q[..post_dof], &start[..dof]).map_err(|r| CommitRefusal::code(r.code))?;
    if inner.config.active_tool.commissioning_required && kind == PreparedActionKind::MoveToPose {
        return Err(CommitRefusal::code("COMMISSIONING_REQUIRED"));
    }
    if inner.gravity_comp.is_some() {
        return Err(CommitRefusal::code("MOTION_BUSY"));
    }
    inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
    let (mut limits_buf, lim_n) = inner
        .planning_limits_inline(None)
        .ok_or(CommitRefusal::code("INVALID_COMMAND"))?;
    if lim_n != dof {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    }
    for i in 0..dof {
        if max_velocity[i].is_finite() && max_velocity[i] > 0.0 {
            limits_buf[i].max_velocity = limits_buf[i].max_velocity.min(max_velocity[i]);
        }
    }
    let (tgt, torque_clamped, power_clamped) =
        verify_staged_hold_target(inner, stamp, dof, requested_target, target)?;
    if approach_then.is_some() && (inner.torque_guard.hold.is_some() || inner.power.gov.hold.is_some()) {
        return Err(CommitRefusal::code("PLAN_STALE"));
    }
    if inner.config.gripper_index().is_some_and(|g| {
        g < dof
            && ((tgt[g] - post_q[g]).abs() > 1e-4
                || approach_then.as_ref().is_some_and(|leg| (leg.target[g] - post_q[g]).abs() > 1e-4))
    }) {
        inner.check_pos_force_gripper_fresh_static()?;
    }
    let zeros = [0.0f32; MAX_DOF];
    let mut start_vel = [0.0f32; MAX_DOF];
    start_vel[..dof].copy_from_slice(&inner.commanded_velocities[..dof]);
    if quiesce_macro_gripper {
        if let Some(g) = inner.config.gripper_index().filter(|&g| g < dof) {
            start_vel[g] = 0.0;
        }
    }
    let scope = checked_joints.map(crate::model::PlanningScope::from_mask);
    let arm_n = inner.config.arm_dof().min(dof);
    // A static-load proof also requires the prepared arm velocity to remain fresh.
    if inner.static_load_check_active() {
        if (0..arm_n).any(|i| (start_vel[i] - staged_v0[i]).abs() > 1e-3) {
            return Err(CommitRefusal::code("PLAN_STALE"));
        }
        inner
            .check_static_load_endpoint_inline(&post_q[..dof], &tgt[..dof])
            .map_err(CommitRefusal::code)?;
    }
    let (mut curve_q, mut curve_v, certified_arm_n) = (post_q, start_vel, if inner.workspace_policy().is_some() { arm_n } else { 0 });
    curve_q[..certified_arm_n].copy_from_slice(&start[..certified_arm_n]);
    curve_v[..certified_arm_n].copy_from_slice(&staged_v0[..certified_arm_n]);
    let traj = crate::trajectory::MultiJointQuinticTrajectory::new(
        &curve_q[..dof],
        &curve_v[..dof],
        &tgt[..dof],
        &zeros[..dof],
        duration_s,
    )
    .map_err(|_| CommitRefusal::code("INVALID_COMMAND"))?;
    if let Some(sc) = scope {
        motion::check_quintic_planning_limits_rt(&traj, &inner.config.limits, sc)?;
    }
    inner.verify_rt_quintic_cert(
        dof, &start[..dof], &post_q[..dof], &staged_v0[..dof], &start_vel[..dof],
        &target[..dof], &tgt[..dof], duration_s, measured_start, slot.return_cert.as_ref(), None,
    ).map_err(bridge_refusal)?;
    let then_traj = match approach_then {
        Some(leg) => Some(validate_approach_leg_rt(
            inner, stamp.admission.estop_epoch, dof, &tgt[..dof], leg, scope, slot.approach_cert, None,
        )?),
        None => None,
    };

    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)
        .map_err(|r| CommitRefusal::code(r.code))?;
    let (this, _proof) = admitted
        .consume()
        .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
    this.check_terminal_fifo_for_new_action()
        .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
    this.commit_hold_filter_notes(torque_clamped, power_clamped);
    if let Some(old_id) = this.macro_run.as_ref().map(|m| m.id) {
        let _ = this.quiesce_macro_children_rt(old_id);
    }
    if this
        .config
        .gripper_index()
        .is_some_and(|g| g < dof && (tgt[g] - this.commanded_positions[g]).abs() > 1e-4)
    {
        this.gripper_hold_vel_ceiling = None;
    }
    this.release_servo_target();
    this.servo_settled_ticks.fill(0);
    this.force_clear_servo_ws_min_depths_rt();
    crate::rt_core::scratch::copy_into(&mut this.target_positions, &tgt[..dof]);
    this.safety
        .mark_motion_started()
        .map_err(|e| CommitRefusal::code(static_code(ArmError::Safety(e))))?;
    this.touch_active_lease_at(ctx.now.max(Instant::now()));
    let id = this.begin_action_rt_tagged(kind.action_kind_str(), slot.action_tag);
    this.last_action.as_mut().expect("just began action").rt_pose_approach = slot.pose_approach;
    if let Some(s) = power_scale {
        this.note_action_power_scale(id, s);
    }
    let mut caps = [0.0f32; MAX_DOF];
    for i in 0..dof {
        caps[i] = limits_buf[i].max_velocity;
    }
    let total_dur = if let Some((seg, leg)) = then_traj {
        let d2 = seg.duration;
        if let Some(s) = leg.power_scale {
            this.note_action_power_scale(id, s);
        }
        crate::rt_core::scratch::copy_into(&mut this.target_positions, &leg.target[..dof]);
        let active = ActiveTrajectory::with_approach(Some(id), Reference::Quintic(traj), seg)
            .with_motion_max_velocity(caps);
        this.replace_active_trajectory(Some(active));
        if let Some(a) = this.last_action.as_mut().filter(|a| a.id == id) {
            a.phase = Some(HolderLabel::new("move"));
        }
        duration_s + d2
    } else {
        let active = ActiveTrajectory::quintic(traj, Some(id)).with_motion_max_velocity(caps);
        this.replace_active_trajectory(Some(active));
        duration_s
    };
    Ok((id, total_dur))
}

/// **3. ONE owner-side install for standalone gripper actions** (`gripper`).
pub fn install_gripper(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    payload: GripperInstallPayload,
) -> Result<InstalledAction, ArmError> {
    check_action_authority(inner, stamp, ctx, false, true)
        .map_err(|r| r.into_arm_error(inner))?;
    match payload {
        GripperInstallPayload::Legacy(prep) => {
            check_start_fresh(&inner.commanded_positions, &prep.start)
                .map_err(|r| r.into_arm_error(inner))?;
            if let Some(scale) = prep.speed_scale {
                if inner.config.active_tool.commissioning_required && scale > 0.2 + 1e-6 {
                    return Err(SafetyError::CommissioningRequired(format!(
                        "gripper (speed_scale {scale:.2} > 0.2)"
                    ))
                    .into());
                }
            }
            inner.check_prepared_fresh(stamp.admission.estop_epoch)?;
            let epoch = inner.safety.epoch_id();
            let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)
                .map_err(|r| r.into_arm_error_with_epoch(epoch))?;
            SupervisorInner::start_gripper_with_baseline(
                admitted,
                prep.request,
                stamp.admission.estop_epoch,
                prep.baseline_cmd,
            )
        }
        GripperInstallPayload::Rt {
            dof,
            start,
            command,
            fraction,
            grasp,
            speed,
            timeout_s,
            speed_scale,
        } => install_gripper_rt(
            inner,
            stamp,
            ctx,
            dof,
            &start,
            command,
            fraction,
            grasp,
            speed,
            timeout_s,
            speed_scale, None,
        )
        .map_err(|code| ActionRefusal::new(code).into_arm_error(inner)),
    }
}

/// Payload for [`install_gripper`].
pub enum GripperInstallPayload {
    Legacy(Box<PreparedGripperAction>),
    Rt {
        dof: usize,
        start: [f32; MAX_DOF],
        command: GripperCommandKind,
        fraction: Option<f64>,
        grasp: bool,
        speed: f64,
        timeout_s: Option<f64>,
        speed_scale: Option<f64>,
    },
}

#[allow(clippy::too_many_arguments)]
fn install_gripper_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    dof: usize,
    start: &[f32; MAX_DOF],
    command: GripperCommandKind,
    fraction: Option<f64>,
    grasp: bool,
    speed: f64,
    timeout_s: Option<f64>,
    speed_scale: Option<f64>,
    tag: Option<HolderLabel>,
) -> Result<InstalledAction, &'static str> {
    if dof == 0 || dof > MAX_DOF || !speed.is_finite() || speed <= 0.0 {
        return Err("INVALID_COMMAND");
    }
    let mut post_q = [0.0f32; MAX_DOF];
    let (post_dof, _) = inner.post_quiesce_commanded_positions(&mut post_q);
    check_start_fresh(&post_q[..post_dof], &start[..dof]).map_err(|r| r.code)?;
    let gripper_idx = inner.config.gripper_index().ok_or("UNSUPPORTED")?;
    let policy = inner
        .config
        .gripper_policy
        .as_ref()
        .ok_or("UNSUPPORTED")?
        .clone_without_jaw_opening();
    if inner.config.active_tool.commissioning_required
        && (speed_scale.is_some_and(|s| s > 0.2 + 1e-6) || speed > 0.4 + 1e-6)
    {
        return Err("COMMISSIONING_REQUIRED");
    }
    inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
    inner.check_pos_force_gripper_fresh_static()?;
    let request = GripperRequest {
        command: command.into(),
        fraction,
        grasp,
        speed,
        timeout_s,
        tag: None,
    };
    if policy.max_close_torque_nm.is_some() {
        inner.check_gripper_close_torque_feedback_rt(
            request.command,
            request.fraction,
            &policy,
            gripper_idx,
        )?;
    }
    let close_cap = inner.gripper_close_speed_limit();
    let ceiling_est = inner.gripper_ceiling_torque_estimate();
    let lim = &inner.config.limits[gripper_idx];
    let limit_zero_alloc = JointLimit {
        name: String::new(),
        min_position: lim.min_position,
        max_position: lim.max_position,
        max_velocity: lim.max_velocity,
        max_acceleration: lim.max_acceleration,
        planning_min_position: lim.planning_min_position,
        planning_max_position: lim.planning_max_position,
    };
    let baseline_data = inner.gripper_baseline_data_rt();
    let mut motion = GripperMotion::try_with_close_speed_limit_static(
        request,
        policy,
        limit_zero_alloc,
        post_q[gripper_idx],
        gripper_idx,
        close_cap,
    )?
    .with_ceiling_torque_estimate(ceiling_est);
    let duration = motion.expected_duration();
    let target_g = motion.target;
    let is_open = matches!(motion.request.command, GripperCommand::Open);
    let wire_vel_ceiling = motion.wire_velocity_ceiling();

    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation).map_err(|r| r.code)?;
    let (this, _proof) = admitted.consume().map_err(|e| static_code(e.into()))?;
    this.check_terminal_fifo_for_new_action()
        .map_err(|e| static_code(e.into()))?;
    if let Some(old_id) = this.macro_run.as_ref().map(|m| m.id) {
        let _ = this.quiesce_macro_children_rt(old_id);
    }
    this.safety
        .mark_motion_started()
        .map_err(|e| static_code(ArmError::Safety(e)))?;
    // Infallible commit tail: take and attach a learning-buffer spare ONLY after final admission
    // and motion-start checks succeed so refused installs never drain or drop pool buffers.
    motion = this.attach_gripper_learning_rt(motion, baseline_data, LearnMode::Opening);
    this.releasing = is_open;
    this.gripper_hold_vel_ceiling = Some(wire_vel_ceiling);
    this.release_servo_target();
    this.servo_settled_ticks.fill(0);
    this.clear_servo_ws_min_depths_rt();
    crate::rt_core::scratch::copy_into(&mut this.target_positions, &this.commanded_positions);
    if gripper_idx < this.target_positions.len() {
        this.target_positions[gripper_idx] = target_g;
    }
    this.touch_active_lease_at(ctx.now.max(Instant::now()));
    let id = this.begin_action_rt_tagged("gripper", tag);
    let boxed = this.box_gripper_motion_rt(motion);
    this.replace_active_trajectory(Some(ActiveTrajectory::new(
        Some(id),
        Reference::Gripper(boxed),
    )));
    Ok((id, duration))
}

/// Zero-allocation RT owner install for mechanical gripper zero check (`/api/v1/action/gripper_zero_check`)
/// backed by PR0B `SessionDriver` (`SessionSlot::ExclusiveOutput`, `SessionKind::GripperZeroCheck`).
///
/// Explicit transactional ordering:
/// 1. ALL fallible checks (authority, start freshness, revisions/tool digest, preconditions,
///    `is_torqued`, `!held`, live conditional `OperatorGrant`, torque feedback, `GripperMotion`
///    construction, `exclusive_output_conflict_for`, terminal FIFO, and operational safety state)
///    run strictly BEFORE consuming A1 admission or mutating any action/output state.
/// 2. `admit_session_with_proof` runs strictly BEFORE `begin_action_rt` so an admission refusal
///    never supersedes a running action or leaves half-installed state.
/// 3. Session `child_deadline` is strictly outside `GripperMotion::timeout_s` (+2.0 s) so normal
///    seek timeout produces the exact legacy `GRIPPER_TIMEOUT` while still bounding TX cutoffs.
#[allow(clippy::too_many_arguments)]
fn install_gripper_zero_check_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    dof: usize,
    start: &[f32; MAX_DOF],
    store_offset: bool,
    threshold_rad: f32,
    tool_digest: u64,
    operator_grant: crate::auth::OperatorGrant,
    persist_ctx_id: u64,
) -> Result<InstalledAction, &'static str> {
    if dof == 0 || dof > MAX_DOF || !threshold_rad.is_finite() || threshold_rad <= 0.0 {
        return Err("INVALID_COMMAND");
    }
    if store_offset && persist_ctx_id == 0 {
        return Err("INVALID_COMMAND");
    }
    if tool_digest_hash(&inner.config.active_tool.config_digest) != tool_digest {
        return Err("TOOL_MISMATCH");
    }
    let mut post_q = [0.0f32; MAX_DOF];
    let (post_dof, _) = inner.post_quiesce_commanded_positions(&mut post_q);
    check_start_fresh(&post_q[..post_dof], &start[..dof]).map_err(|r| r.code)?;
    let gripper_idx = inner.config.gripper_index().ok_or("UNSUPPORTED")?;
    let policy = inner
        .config
        .gripper_policy
        .as_ref()
        .ok_or("UNSUPPORTED")?
        .clone_without_jaw_opening();
    if !policy.zero_check_supported {
        return Err("UNSUPPORTED");
    }
    if stamp.admission.estop_epoch != inner.safety.epoch_id() {
        return Err("EPOCH_MISMATCH");
    }
    if inner.handover_settling_since.is_some() {
        return Err("HANDOVER_SETTLING");
    }
    if inner.disable_pending || inner.torque_transition.is_some() || inner.park_continuation.is_some() {
        return Err("MOTION_BUSY");
    }
    inner.action_preconditions_static()?;
    inner.check_pos_force_gripper_fresh_static()?;
    if !inner.is_torqued {
        return Err("NOT_ARMED");
    }
    if inner.held.is_some() {
        return Err("OBJECT_HELD");
    }
    let operator = crate::auth::OperatorRequirement::when(store_offset, operator_grant);
    inner.check_operator_requirement(operator, ctx.now)?;
    let request = GripperRequest {
        command: GripperCommand::Seek,
        fraction: None,
        grasp: false,
        speed: 0.3,
        timeout_s: None,
        tag: None,
    };
    if policy.max_close_torque_nm.is_some() {
        inner.check_gripper_close_torque_feedback_rt(
            request.command,
            request.fraction,
            &policy,
            gripper_idx,
        )?;
    }
    let close_cap = inner.gripper_close_speed_limit();
    let ceiling_est = inner.gripper_ceiling_torque_estimate();
    let lim = &inner.config.limits[gripper_idx];
    let limit_zero_alloc = JointLimit {
        name: String::new(),
        min_position: lim.min_position,
        max_position: lim.max_position,
        max_velocity: lim.max_velocity,
        max_acceleration: lim.max_acceleration,
        planning_min_position: lim.planning_min_position,
        planning_max_position: lim.planning_max_position,
    };
    let motion = GripperMotion::try_with_close_speed_limit_static(
        request,
        policy,
        limit_zero_alloc,
        post_q[gripper_idx],
        gripper_idx,
        close_cap,
    )?
    .with_ceiling_torque_estimate(ceiling_est);
    let duration = motion.expected_duration();
    let motion_timeout_s = motion.hard_timeout_s();
    let target_g = motion.target;
    let wire_vel_ceiling = motion.wire_velocity_ceiling();

    // Check session slot exclusivity, terminal FIFO, and safety state strictly BEFORE admission/mutation.
    if let Some(conflict) = inner.exclusive_output_conflict_for(SessionKind::GripperZeroCheck, None) {
        return Err(conflict);
    }
    inner
        .check_terminal_fifo_for_new_action()
        .map_err(|e| static_code(e.into()))?;
    if !matches!(inner.safety.state(), SafetyState::Armed | SafetyState::Moving) {
        return Err("NOT_ARMED");
    }

    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation).map_err(|r| r.code)?;
    let (this, proof) = admitted.consume().map_err(|e| static_code(e.into()))?;

    let predicted_id = this.peek_next_action_id();
    let mut prepared_session = PreparedSession::exclusive(
        SessionKind::GripperZeroCheck,
        ClientId(proof.stamp().connection_id),
    );
    prepared_session.action_id = Some(ActionId(predicted_id));
    prepared_session.child_deadline =
        Some(ctx.now + Duration::from_secs_f64(motion_timeout_s + 2.0));
    prepared_session.deadline = Some(
        ctx.now
            + Duration::from_secs_f64(motion_timeout_s + if store_offset { 10.0 } else { 3.0 }),
    );
    prepared_session.timeout_code = "GRIPPER_TIMEOUT";
    prepared_session.child_timeout_code = "GRIPPER_TIMEOUT";
    prepared_session.operator = operator;
    prepared_session.revoke_on_stop = true;
    prepared_session.escalate_safe_hold_on_uncertain = true;

    // Single P-F1 terminal owned by ReleaseEngine::active -> explicit internal session admission.
    let sid = this
        .admit_internal_with_proof(prepared_session, &proof, ctx.now)
        .map_err(SessionAdmitError::code)?;
    if let Err(e) = this.safety.mark_motion_started() {
        let _ = this.sessions.cancel_slot(
            SessionSlot::ExclusiveOutput,
            sid,
            SessionTerminalReason::Cancelled("NOT_ARMED"),
            false,
        );
        let _ = this
            .sessions
            .clear_terminal_slot(SessionSlot::ExclusiveOutput, sid);
        return Err(static_code(ArmError::Safety(e)));
    }

    // Infallible commit tail (0 heap allocations, 0 heap frees).
    let id = this.begin_action_rt("gripper_zero_check");
    debug_assert_eq!(id, predicted_id);
    this.gripper_hold_vel_ceiling = Some(wire_vel_ceiling);
    this.release_servo_target();
    this.servo_settled_ticks.fill(0);
    this.clear_servo_ws_min_depths_rt();
    crate::rt_core::scratch::copy_into(&mut this.target_positions, &this.commanded_positions);
    if gripper_idx < this.target_positions.len() {
        this.target_positions[gripper_idx] = target_g;
    }
    this.last_heartbeat = ctx.now;
    this.gripper_stalled = false;
    this.gripper_high_torque_ticks = 0;
    this.gripper_low_torque_ticks = 0;
    this.gripper_stall_window.reset();
    let base_closed_rad = this
        .base_gripper_policy
        .as_ref()
        .map_or(0.0, |p| p.closed_rad);
    let boxed = this.box_gripper_motion_rt(motion);
    this.replace_active_trajectory(Some(ActiveTrajectory::new(
        Some(id),
        Reference::Gripper(boxed),
    )));
    this.zero_check_params = Some(crate::supervisor::ZeroCheckParams {
        action_id: id,
        store_offset,
        threshold_rad,
        base_closed_rad,
        persist_ctx: None,
        persist_ctx_id,
        session_id: Some(sid),
        connection_id: proof.stamp().connection_id,
        operator_grant: store_offset.then_some(operator_grant),
    });
    Ok((id, duration))
}

/// **4. ONE owner-side install for standalone replay actions** (`replay`).
pub fn install_replay(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    payload: ReplayInstallPayload,
) -> Result<InstalledAction, ArmError> {
    check_action_authority(inner, stamp, ctx, true, true)
        .map_err(|r| r.into_arm_error(inner))?;
    match payload {
        ReplayInstallPayload::Legacy(prep) => {
            check_start_fresh(&inner.commanded_positions, &prep.start)
                .map_err(|r| r.into_arm_error(inner))?;
            if tool_digest_hash(&inner.config.active_tool.config_digest) != prep.tool_digest {
                return Err(ActionRefusal::new("TOOL_MISMATCH").into_arm_error(inner));
            }
            inner.check_prepared_fresh(stamp.admission.estop_epoch)?;
            if inner.power.is_static_restricted() && !prep.plan.input.static_restricted {
                return Err(MotionError::PlanStale(
                    "static overload restriction activated after plan preparation".into(),
                )
                .into());
            }
            let epoch = inner.safety.epoch_id();
            let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)
                .map_err(|r| r.into_arm_error_with_epoch(epoch))?;
            SupervisorInner::install_replay(admitted, prep.plan)
        }
        ReplayInstallPayload::Slot {
            dof,
            start,
            slot,
            kind,
            duration_s,
            power_scale,
            approach_duration_s,
            approach_power_scale,
        } => install_replay_slot_rt(
            inner,
            stamp,
            ctx,
            dof,
            &start,
            slot,
            kind,
            duration_s,
            power_scale,
            approach_duration_s,
            approach_power_scale,
        )
        .map_err(|code| ActionRefusal::new(code).into_arm_error(inner)),
    }
}

/// Payload for [`install_replay`].
pub enum ReplayInstallPayload {
    Legacy(Box<PreparedReplayAction>),
    Slot {
        dof: usize,
        start: [f32; MAX_DOF],
        slot: PlanSlotRef<PlanSlot>,
        kind: PathKind,
        duration_s: f64,
        power_scale: Option<f64>,
        approach_duration_s: f64,
        approach_power_scale: Option<f64>,
    },
}

#[allow(clippy::too_many_arguments)]
fn install_replay_slot_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    dof: usize,
    start: &[f32; MAX_DOF],
    slot: PlanSlotRef<PlanSlot>,
    kind: PathKind,
    duration_s: f64,
    power_scale: Option<f64>,
    approach_duration_s: f64,
    approach_power_scale: Option<f64>,
) -> Result<InstalledAction, &'static str> {
    if dof == 0 || dof > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let mut post_q = [0.0f32; MAX_DOF];
    let (post_dof, _) = inner.post_quiesce_commanded_positions(&mut post_q);
    check_start_fresh(&post_q[..post_dof], &start[..dof]).map_err(|r| r.code)?;
    if inner.gravity_comp.is_some() {
        return Err("MOTION_BUSY");
    }
    inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
    let checked = inner.validate_prepared_replay(
        dof,
        &slot.path,
        kind,
        duration_s,
        stamp.admission.estop_epoch,
    )?;
    let prepared = inner.prepared_replay_from_slot_preplanned(
        dof,
        &start[..dof],
        slot,
        checked,
        duration_s,
        power_scale,
        approach_duration_s,
        approach_power_scale,
    )?;
    inner
        .check_terminal_fifo_for_new_action()
        .map_err(|e| static_code(e.into()))?;
    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation).map_err(|r| r.code)?;
    SupervisorInner::install_prepared_replay(admitted, prepared).map_err(static_code)
}

fn check_adaptive_begin_fence(spec: &BeginMacroSpec) -> Result<(), ActionRefusal> {
    if spec.j7_intent_only
        && (!spec.check_start
            || !spec.check_workspace_revision
            || spec.calibration_revision.is_none()
            || spec.grasp_setup_revision.is_none()
            || spec.gripper_calib_revision.is_none()
            || spec.power_budget_revision.is_none())
    {
        return Err(ActionRefusal::new("INVALID_COMMAND"));
    }
    Ok(())
}

/// **5. ONE owner-side install for `BeginMacro` (A7)**: validates authority, optional start
/// freshness, domain revisions, consumes A1 `Admitted<'g>`, detaches/quiesces any replaced
/// active macro, allocates parent `ActionId`, and records [`MacroRun`] with optional
/// owner-enforced whole-macro deadline.
pub fn install_begin_macro(
    inner: &mut SupervisorInner, stamp: &ActionStamp, ctx: &OwnerCheckCtx, spec: &BeginMacroSpec,
    legacy_tag: Option<String>, legacy_task: Option<String>,
) -> Result<u64, ActionRefusal> {
    install_begin_macro_with_measurement(inner, stamp, ctx, spec, legacy_tag, legacy_task, None)
}
pub(crate) fn install_begin_macro_with_measurement(
    inner: &mut SupervisorInner, stamp: &ActionStamp, ctx: &OwnerCheckCtx, spec: &BeginMacroSpec,
    legacy_tag: Option<String>, legacy_task: Option<String>, initial_measurement: Option<serde_json::Value>,
) -> Result<u64, ActionRefusal> {
    check_adaptive_begin_fence(spec)?;
    begin_macro::check_measurement_ref_fence(inner, stamp, ctx.now, spec)?;
    check_action_authority(inner, stamp, ctx, spec.check_workspace_revision, true)?;
    if spec.kind == MacroKind::GripperCalibrate {
        if !inner.rt_executor_owned {
            return Err(ActionRefusal::new("INVALID_COMMAND"));
        }
        if !inner.can_admit_macro_run() || inner.macro_run.as_ref().is_some_and(|run| run.calibration.is_some()) {
            return Err(ActionRefusal::new("CALIBRATION_BUSY"));
        }
    }
    if spec.check_start {
        let dof = usize::from(spec.dof);
        if dof == 0 || dof > MAX_DOF {
            return Err(ActionRefusal::new("INVALID_COMMAND"));
        }
        let mut post_q = [0.0f32; MAX_DOF];
        let (post_dof, _) = inner.post_quiesce_commanded_positions(&mut post_q);
        check_start_fresh(&post_q[..post_dof], &spec.start[..dof])?;
    }
    if spec.macro_deadline.is_some_and(|d| ctx.now > d) {
        return Err(ActionRefusal::new("DEADLINE_EXPIRED"));
    }
    if inner.rt_executor_owned {
        if inner.gravity_comp.is_some() {
            return Err(ActionRefusal::new("MOTION_BUSY"));
        }
        inner
            .check_terminal_fifo_for_new_action()
            .map_err(|e| ActionRefusal::new(static_code(e.into())))?;
        inner
            .check_prepared_fresh_static(stamp.admission.estop_epoch)
            .map_err(ActionRefusal::new)?;
    } else {
        inner
            .check_terminal_fifo_for_new_action()
            .map_err(|e| ActionRefusal::new(static_code(e.into())))?;
        if spec.check_start {
            inner
                .check_prepared_fresh(stamp.admission.estop_epoch)
                .map_err(|e| ActionRefusal::new(static_code(e)))?;
        } else {
            inner
                .action_preconditions()
                .map_err(|e| ActionRefusal::new(static_code(e)))?;
        }
        inner
            .gravity_comp_motion_busy()
            .map_err(|e| ActionRefusal::new(static_code(ArmError::Motion(e))))?;
    }
    let admitted = consume_action_admission(inner, stamp, ctx.stop_generation)?;
    let (this, proof) = admitted
        .consume()
        .map_err(|e| ActionRefusal::new(static_code(e.into())))?;
    Ok(install_begin_macro_committed(this, &proof, spec, legacy_tag, legacy_task, initial_measurement))
}

/// Legacy adapter entry point for callers that already hold an A1 [`Admitted<'_>`] token
/// (e.g. `sequences::begin`, `grasp::begin`, `calib_hover::begin`, `measure_multiview::begin`).
/// Enforces the same start freshness, deadline, revision, and precondition checks and commits
/// through the single [`install_begin_macro_committed`] path.
pub fn install_begin_macro_admitted(
    admitted: Admitted<'_>,
    spec: &BeginMacroSpec,
    expected_workspace_revision: Option<u64>,
    legacy_tag: Option<String>,
    legacy_task: Option<String>,
) -> Result<u64, ArmError> {
    let (this, proof) = admitted.consume()?;
    install_begin_macro_with_proof(
        this,
        &proof,
        spec,
        expected_workspace_revision,
        legacy_tag,
        legacy_task,
    )
}

/// Same single owner-side `BeginMacro` commit path when the caller already consumed `Admitted`
/// to inspect `SupervisorInner` (e.g. computing approach estimate or reading `boot_id`/`dof`).
pub(crate) fn install_begin_macro_with_proof(
    this: &mut SupervisorInner, proof: &crate::supervisor::AdmittedProof, spec: &BeginMacroSpec,
    expected_workspace_revision: Option<u64>, legacy_tag: Option<String>, legacy_task: Option<String>,
) -> Result<u64, ArmError> {
    install_begin_macro_with_proof_and_measurement(this, proof, spec, expected_workspace_revision, legacy_tag, legacy_task, None)
}
pub(crate) fn install_begin_macro_with_proof_and_measurement(
    this: &mut SupervisorInner, proof: &crate::supervisor::AdmittedProof, spec: &BeginMacroSpec,
    expected_workspace_revision: Option<u64>, legacy_tag: Option<String>, legacy_task: Option<String>,
    initial_measurement: Option<serde_json::Value>,
) -> Result<u64, ArmError> {
    if spec.kind == MacroKind::GripperCalibrate
        || (spec.j7_intent_only
            && (check_adaptive_begin_fence(spec).is_err() || expected_workspace_revision.is_none()))
    {
        return Err(ActionRefusal::new("INVALID_COMMAND").into_arm_error(this));
    }
    let now = Instant::now();
    begin_macro::check_measurement_ref_proof(this, expected_workspace_revision, now, spec).map_err(|r| r.into_arm_error(this))?;
    if let Some(ws_rev) = expected_workspace_revision.filter(|_| spec.check_workspace_revision) {
        if this.workspace_revision != ws_rev { return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(this)); }
    }
    if let Some(cal_rev) = spec.calibration_revision {
        if this.calibration_revision != cal_rev { return Err(ActionRefusal::new("CALIBRATION_CHANGED").into_arm_error(this)); }
    }
    if let Some(poses_rev) = spec.poses_revision {
        if this.poses.revision != poses_rev { return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(this)); }
    }
    if let Some(gs_rev) = spec.grasp_setup_revision {
        if this.grasp_setup_revision != gs_rev {
            return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(this));
        }
    }
    if let Some(gc_rev) = spec.gripper_calib_revision {
        if this.gripper_calib_revision != gc_rev {
            return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(this));
        }
    }
    if let Some(pb_rev) = spec.power_budget_revision {
        if this.power_budget_revision != pb_rev {
            return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(this));
        }
    }
    if spec.check_start {
        let dof = usize::from(spec.dof);
        if dof == 0 || dof > MAX_DOF {
            return Err(MotionError::InvalidCommand("invalid start DOF".into()).into());
        }
        check_start_fresh(&this.commanded_positions, &spec.start[..dof])
            .map_err(|r| r.into_arm_error(this))?;
    }
    if spec.macro_deadline.is_some_and(|d| now > d) {
        return Err(ActionRefusal::new("DEADLINE_EXPIRED").into_arm_error(this));
    }
    this.check_terminal_fifo_for_new_action()?;
    if spec.check_start {
        this.check_prepared_fresh(proof.stamp().estop_epoch)?;
    } else {
        this.action_preconditions()?;
    }
    this.gravity_comp_motion_busy()?;
    Ok(install_begin_macro_committed(this, proof, spec, legacy_tag, legacy_task, initial_measurement))
}

fn install_begin_macro_committed(
    this: &mut SupervisorInner, proof: &crate::supervisor::AdmittedProof, spec: &BeginMacroSpec,
    legacy_tag: Option<String>, legacy_task: Option<String>, initial_measurement: Option<serde_json::Value>,
) -> u64 {
    if let Some(old_id) = this.macro_run.as_ref().map(|m| m.id) {
        let _ = this.quiesce_macro_children_rt(old_id);
    }
    let id = if this.rt_executor_owned {
        let tag = (spec.kind == MacroKind::GripperCalibrate && spec.tag_present).then_some(spec.tag);
        this.begin_action_rt_tagged(spec.kind.action_kind_str(), tag)
    } else {
        let tag = legacy_tag.or_else(|| (!spec.tag.is_empty()).then(|| spec.tag.as_str().to_owned()));
        this.begin_action(spec.kind.action_kind_str(), tag)
    };
    let mut run = MacroRun::new(id, proof.stamp().estop_epoch, proof.stamp());
    run.j7_intent_only = spec.j7_intent_only;
    if spec.kind == MacroKind::GripperCalibrate {
        let mut calibration = crate::gripper_calib::executor::CalibrationRun::default();
        calibration.revisions = (this.calibration_revision, this.gripper_calib_revision);
        run.calibration = Some(calibration);
    }
    if spec.j7_intent_only {
        // Adaptive macros restrict J7 PosForce Target permission strictly to active GripperMotion
        // children; BeginMacro never grants J7 Target permission.
        this.j7_admitted_stamp = None;
    }
    if let Some(d) = spec.macro_deadline {
        let tc = if spec.timeout_code.is_empty() { "TIMEOUT" } else { spec.timeout_code.as_str() };
        run = run.with_deadline(Some(d), tc);
    }
    this.macro_run = Some(run);
    if let Some(m) = initial_measurement { if let Some(a) = this.last_action.as_mut().filter(|a| a.id == id) { a.measurement = Some(m); } }
    this.set_action_phase(id, "start", 0.0, None, None);
    begin_macro::set_request_metadata(this, id, spec, legacy_task);
    id
}

/// Payload for [`install_macro_child`] (A7).
#[allow(clippy::large_enum_variant)]
pub enum MacroChildPayload {
    /// RT broker pinned slot (`StagedAction::{Cartesian, Joint, Gripper, Replay}`).
    Slot(PlanSlotRef<PlanSlot>),
    /// Legacy prepared Cartesian child (off-thread resolved path + optional same-side leg).
    LegacyCartesian {
        spec: ChildSpec,
        start: Vec<f32>,
        input: PlanInput,
        resolved: ResolvedCartesianLegs,
        lock_j7_hold: bool,
    },
    /// Legacy prepared joint-quintic child (`sequence` pose step / `measure_multiview`).
    LegacyJoint {
        spec: ChildSpec,
        start: Vec<f32>,
        target: Vec<f32>,
        limits: Vec<JointLimit>,
        prepared: Option<PreparedQuintic>,
        checked_joints: Option<crate::model::PlanningScope>,
    },
    /// Legacy prepared gripper child.
    LegacyGripper {
        spec: ChildSpec,
        start: Vec<f32>,
        request: GripperRequest,
        close_torque_nm: Option<f32>,
        learn: LearnMode,
        max_budget_s: Option<f64>,
        extend_pos_force_close_timeout: bool,
    },
    /// Legacy prepared replay child.
    LegacyReplay {
        spec: ChildSpec,
        start: Vec<f32>,
        plan: ReplayPlan,
        tool_digest: u64,
    },
}

/// Result of [`install_macro_child`]: `(parent_id, child_ticket, expected_duration_s, extra_gripper_info)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InstalledMacroChild {
    pub parent: ActionId,
    pub ticket: ChildTicket,
    pub duration_s: f64,
    pub gripper_timeout_s: Option<f64>,
    pub is_pos_force_close: bool,
}

/// **6. ONE owner-side install for `InstallChild` (A7)**.
///
/// Checks and installation run in this order:
/// 1. Authority: arm, boot, child deadline, stop, epoch, lease, revisions, parent generation,
///    configuration inhibition, RT feedback, and A1 connection and admission checks.
/// 2. Parent identity (`spec.ticket.parent.0 == stamp.parent_generation != 0`) and liveness (`macro_alive`).
/// 3. Parent macro deadline (`DEADLINE_EXPIRED` before A1 consumption).
/// 4. Strictly monotonic child sequence (`PLAN_STALE` for a mismatch or overflow).
/// 5. No child currently running or settling (`MOTION_BUSY`).
/// 6. Start freshness: check full shape and finiteness, skipping J7 displacement only for
///    ordinary single-leg Cartesian children whose samples keep the staged jaw.
/// 7. Structural and payload validation.
/// 8. Single-use A1 admission consumption (`consume_action_admission`).
/// 9. Child installation with a contact guard and RT child deadline bounded by the parent deadline.
pub fn install_macro_child(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    check_workspace_rev: bool,
    payload: MacroChildPayload,
) -> Result<InstalledMacroChild, ArmError> {
    check_action_authority(inner, stamp, ctx, check_workspace_rev, true)
        .map_err(|r| r.into_arm_error(inner))?;
    match payload {
        MacroChildPayload::Slot(slot) => {
            install_macro_child_slot_rt(inner, stamp, ctx, slot)
                .map_err(|r| commit_refusal_to_arm_error(inner, r))
        }
        MacroChildPayload::LegacyCartesian {
            spec,
            start,
            mut input,
            mut resolved,
            lock_j7_hold,
        } => {
            let hold_j7 = (!lock_j7_hold && resolved.approach_leg.is_none())
                .then(|| inner.cartesian_child_hold_j7(&start, &resolved.path.q)).flatten();
            let parent_id = precheck_macro_child(inner, stamp, ctx, &spec, &start, hold_j7)
                .map_err(|r| r.into_arm_error(inner))?;
            if hold_j7.is_none() && !inner.cartesian_samples_keep_j7(&start, &resolved.path.q) { return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner)); }
            inner.check_cartesian_path_planning_legacy(&inner.commanded_positions, &resolved.path)?;
            if let Some(leg) = resolved.approach_leg.as_ref() {
                motion::check_quintic_planning_limits(
                    &leg.seg,
                    &inner.config.limits,
                    crate::model::PlanningScope::arm_only(&inner.config),
                )?;
            }
            if lock_j7_hold {
                if resolved.approach_leg.is_some() {
                    return Err(ActionRefusal::new("INVALID_COMMAND").into_arm_error(inner));
                }
                if inner.torque_guard.hold.is_some() || inner.power.gov.hold.is_some() {
                    return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner));
                }
                if inner.commanded_velocities.iter().any(|v| v.abs() >= 1e-3) {
                    return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner));
                }
                if let Some(first) = resolved.path.q.first() {
                    let dof = resolved.path.dof.min(inner.commanded_positions.len());
                    if check_start_fresh(&inner.commanded_positions[..dof], &first[..dof]).is_err() {
                        return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner));
                    }
                    if let Some(g) = inner.config.gripper_index().filter(|&g| g < dof) {
                        let live_g = inner.commanded_positions[g];
                        if (first[g] - live_g).abs() > 1e-6
                            || resolved.path.q.iter().any(|s| (s[g] - live_g).abs() > 1e-6)
                        {
                            return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner));
                        }
                    }
                } else {
                    return Err(ActionRefusal::new("INVALID_COMMAND").into_arm_error(inner));
                }
            }
            if let Some(g) = hold_j7 {
                if !input.j7.is_finite() { return Err(ActionRefusal::new("PLAN_STALE").into_arm_error(inner)); }
                // The legacy path installer rechecks PlanInput and validates the sampled endpoint.
                input.j7 = inner.commanded_positions[g];
                resolved.path.q.last_mut().expect("hold requires path samples")[g] = input.j7;
            }
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(r.into_arm_error(inner));
                }
            };
            let approach_seg = resolved
                .approach_leg
                .map(|l| (l.seg, l.target, l.power_scale));
            let dur = match SupervisorInner::install_resolved_macro_path(
                admitted,
                parent_id,
                &input,
                resolved.path,
                approach_seg,
                resolved.outcome.as_ref(),
                lock_j7_hold || hold_j7.is_some(),
            ) {
                Ok(d) => d,
                Err(e) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(e);
                }
            };
            if lock_j7_hold || inner.macro_run.as_ref().is_some_and(|m| m.j7_intent_only) {
                inner.j7_admitted_stamp = None;
            }
            let ticket = arm_child_deadline_clamped(inner, parent_id, &spec, ctx.now, Some((dur * 2.0 + 5.0).min(spec.timeout_s)))
                .ok_or_else(|| ActionRefusal::new("PARENT_REPLACED").into_arm_error(inner))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
        MacroChildPayload::LegacyJoint {
            spec,
            start,
            mut target,
            limits,
            prepared,
            checked_joints,
        } => {
            let parent_id = precheck_macro_child(inner, stamp, ctx, &spec, &start, None)
                .map_err(|r| r.into_arm_error(inner))?;
            if prepared
                .as_ref()
                .is_some_and(|p| inner.power.is_static_restricted() && !p.static_restricted)
            {
                return Err(MotionError::PlanStale(
                    "static overload restriction activated after plan preparation".into(),
                )
                .into());
            }
            // Pre-certify the exact executable quintic BEFORE consuming A1 admission or mutating
            // state when planning limits apply, using the same prepared duration rule as RT Executor.
            let mut torque_clamped = None;
            let mut power_clamped = None;
            let (prepared_for_install, exact_for_install) = if let Some(scope) = checked_joints {
                let epoch = inner.macro_sub_ready(parent_id)?;
                if epoch != inner.safety.epoch_id() {
                    return Err(MotionError::PlanStale("epoch changed during the action".into()).into());
                }
                inner.action_preconditions()?;
                inner.gravity_comp_motion_busy()?;
                inner.safety.validate_motion_command(Some(epoch), &target, &inner.config.limits)?;
                let mut filtered_target = target.clone();
                torque_clamped = inner.preview_torque_hold_filter(&mut filtered_target);
                power_clamped = inner.preview_power_hold_filter(&mut filtered_target);
                if inner.static_load_check_active() {
                    if let Some(p) = prepared.as_ref() {
                        let arm_n = inner
                            .config
                            .arm_dof()
                            .min(filtered_target.len())
                            .min(p.target.len())
                            .min(inner.commanded_velocities.len())
                            .min(p.v0.len());
                        if (0..arm_n).any(|i| {
                            (filtered_target[i] - p.target[i]).abs() > 1e-6
                                || (inner.commanded_velocities[i] - p.v0[i]).abs() > 1e-3
                        }) {
                            return Err(MotionError::PlanStale(
                                "arm target or velocity changed after static load certification".into(),
                            )
                            .into());
                        }
                        let cur_q = inner.commanded_positions.clone();
                        if inner
                            .check_static_load_endpoint_inline(&cur_q, &filtered_target)
                            .is_err()
                        {
                            return Err(MotionError::StaticLoadLimit.into());
                        }
                    }
                }
                let reuse_ok = prepared.as_ref().is_some_and(|p| {
                    p.start == inner.commanded_positions
                        && p.v0 == inner.commanded_velocities
                        && p.target == filtered_target
                        && p.limits.as_slice() == limits.as_slice()
                        && p.workspace_revision == inner.workspace_revision
                        && p.tcp_offset == inner.config.tcp_offset
                        && p.power.as_ref() == inner.power_budget()
                        && (!inner.power.is_static_restricted() || p.static_restricted)
                        && p.checked_workspace == inner.workspace_policy().is_some()
                });
                if reuse_ok {
                    if let Some(p) = prepared.as_ref() {
                        motion::check_quintic_planning_limits(&p.traj, &inner.config.limits, scope)?;
                    }
                    target = filtered_target;
                    (prepared, None)
                } else {
                    let zeros = vec![0.0f32; inner.config.dof];
                    let (rebuilt, pscale) = if let Some(p) = prepared.as_ref() {
                        let r = crate::trajectory::MultiJointQuinticTrajectory::new(
                            &inner.commanded_positions,
                            &inner.commanded_velocities,
                            &filtered_target,
                            &zeros,
                            p.traj.duration,
                        )?;
                        (r, p.power_scale)
                    } else {
                        let r = TrajectoryPlanner::plan(
                            &inner.commanded_positions,
                            &inner.commanded_velocities,
                            &filtered_target,
                            &zeros,
                            None,
                            &limits,
                        )?;
                        inner.power_fit_quintic(
                            r,
                            &inner.commanded_positions,
                            &inner.commanded_velocities,
                            &filtered_target,
                            &limits,
                            true,
                        )?
                    };
                    motion::check_quintic_planning_limits(&rebuilt, &inner.config.limits, scope)?;
                    let samples = inner.workspace_samples_from_measured(&rebuilt, Some(&inner.measured_positions))?;
                    inner.check_workspace_path_from_measured(&inner.commanded_positions, Some(&inner.measured_positions), samples.iter().map(Vec::as_slice))?;
                    target = filtered_target;
                    (None, Some((rebuilt, pscale)))
                }
            } else {
                if inner.static_load_check_active() {
                    if let Some(p) = prepared.as_ref() {
                        let mut filtered_target = target.clone();
                        torque_clamped = inner.preview_torque_hold_filter(&mut filtered_target);
                        power_clamped = inner.preview_power_hold_filter(&mut filtered_target);
                        let arm_n = inner
                            .config
                            .arm_dof()
                            .min(filtered_target.len())
                            .min(p.target.len())
                            .min(inner.commanded_velocities.len())
                            .min(p.v0.len());
                        if (0..arm_n).any(|i| {
                            (filtered_target[i] - p.target[i]).abs() > 1e-6
                                || (inner.commanded_velocities[i] - p.v0[i]).abs() > 1e-3
                        }) {
                            return Err(MotionError::PlanStale(
                                "arm target or velocity changed after static load certification".into(),
                            )
                            .into());
                        }
                        let cur_q = inner.commanded_positions.clone();
                        if inner
                            .check_static_load_endpoint_inline(&cur_q, &filtered_target)
                            .is_err()
                        {
                            return Err(MotionError::StaticLoadLimit.into());
                        }
                        target = filtered_target;
                    }
                }
                (prepared, None)
            };
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(r.into_arm_error(inner));
                }
            };
            let dur = match SupervisorInner::install_macro_quintic_prepared_scoped(
                admitted,
                parent_id,
                target,
                &limits,
                prepared_for_install,
                exact_for_install,
                checked_joints,
            ) {
                Ok(d) => d,
                Err(e) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(e);
                }
            };
            if let Some(j) = torque_clamped {
                inner.note_motion_limit(crate::model::MotionLimitReason::Torque, Some(j));
            }
            if let Some(j) = power_clamped {
                inner.note_motion_limit(crate::model::MotionLimitReason::Power, Some(j));
            }
            let ticket = arm_child_deadline_clamped(inner, parent_id, &spec, ctx.now, Some((dur * 2.0 + 5.0).min(spec.timeout_s)))
                .ok_or_else(|| ActionRefusal::new("PARENT_REPLACED").into_arm_error(inner))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
        MacroChildPayload::LegacyGripper {
            spec,
            start,
            request,
            close_torque_nm,
            learn,
            max_budget_s,
            extend_pos_force_close_timeout,
        } => {
            let parent_id = precheck_macro_child(inner, stamp, ctx, &spec, &start, None)
                .map_err(|r| r.into_arm_error(inner))?;
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(r.into_arm_error(inner));
                }
            };
            let (dur, timeout_s, is_pf) = match SupervisorInner::start_macro_gripper_child(
                admitted,
                parent_id,
                request,
                learn,
                max_budget_s,
                extend_pos_force_close_timeout,
                close_torque_nm,
            ) {
                Ok(v) => v,
                Err(e) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(e);
                }
            };
            let explicit_timeout = if is_pf {
                Some(timeout_s + 10.0)
            } else {
                Some((dur + 10.0).min(spec.timeout_s))
            };
            let ticket = arm_child_deadline_clamped(inner, parent_id, &spec, ctx.now, explicit_timeout)
                .ok_or_else(|| ActionRefusal::new("PARENT_REPLACED").into_arm_error(inner))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: Some(timeout_s),
                is_pos_force_close: is_pf,
            })
        }
        MacroChildPayload::LegacyReplay {
            spec,
            start,
            plan,
            tool_digest,
        } => {
            let parent_id = precheck_macro_child(inner, stamp, ctx, &spec, &start, None)
                .map_err(|r| r.into_arm_error(inner))?;
            if tool_digest_hash(&inner.config.active_tool.config_digest) != tool_digest {
                return Err(ActionRefusal::new("TOOL_MISMATCH").into_arm_error(inner));
            }
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(r.into_arm_error(inner));
                }
            };
            let dur = match SupervisorInner::install_macro_replay(admitted, parent_id, plan) {
                Ok(d) => d,
                Err(e) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(e);
                }
            };
            let ticket = arm_child_deadline_clamped(inner, parent_id, &spec, ctx.now, Some((dur * 2.0 + 5.0).min(spec.timeout_s)))
                .ok_or_else(|| ActionRefusal::new("PARENT_REPLACED").into_arm_error(inner))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
    }
}

/// **Shared parent-authority gate** enforced on BOTH `InstallChild` and `FinishMacro`:
/// verifies that the incoming request originates from the SAME client connection and authority
/// generations recorded when the parent macro began (preventing cross-client child/finish
/// hijacking even when leases are disabled).
fn check_macro_parent_authority(
    run: &crate::macro_action::MacroRun,
    stamp: &ActionStamp,
) -> Result<(), ActionRefusal> {
    if stamp.admission.connection_id != run.stamp.connection_id {
        return Err(ActionRefusal::new("LEASE_LOST"));
    }
    if stamp.admission.lease_gen != run.stamp.lease_gen {
        return Err(ActionRefusal::new("LEASE_LOST"));
    }
    if stamp.admission.estop_epoch != run.stamp.estop_epoch {
        return Err(ActionRefusal::new("EPOCH_MISMATCH"));
    }
    if stamp.admission.stop_gen != run.stamp.stop_gen {
        return Err(ActionRefusal::new("STOPPED"));
    }
    Ok(())
}

/// Shared parent liveness, parent authority, parent deadline, strict monotonic `child_seq`,
/// quiescence, and start-position freshness prechecks run BEFORE consuming A1 admission or
/// mutating state.
fn precheck_macro_child(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    spec: &ChildSpec,
    start: &[f32],
    hold_j7: Option<usize>,
) -> Result<u64, ActionRefusal> {
    let id = spec.ticket.parent.0;
    if id == 0 || id != stamp.parent_generation {
        return Err(ActionRefusal::new("PARENT_REPLACED"));
    }
    let Some(run) = inner
        .macro_run
        .as_ref()
        .filter(|m| m.id == id && inner.macro_alive(id))
    else {
        return Err(ActionRefusal::new("PARENT_REPLACED"));
    };
    check_macro_parent_authority(run, stamp)?;
    if run.deadline.is_some_and(|d| ctx.now > d) {
        return Err(ActionRefusal::new("DEADLINE_EXPIRED"));
    }
    let Some(expected_seq) = run.next_child_seq() else {
        return Err(ActionRefusal::new("PLAN_STALE"));
    };
    if spec.ticket.child_seq != expected_seq {
        return Err(ActionRefusal::new("PLAN_STALE"));
    }
    if inner.macro_child_running(id) {
        return Err(ActionRefusal::new("MOTION_BUSY"));
    }
    if !SupervisorInner::start_matches(start, &inner.commanded_positions, hold_j7) { return Err(ActionRefusal::new("PLAN_STALE")); }
    Ok(id)
}

fn arm_child_deadline_clamped(
    inner: &mut SupervisorInner,
    parent_id: u64,
    spec: &ChildSpec,
    now: Instant,
    override_timeout_s: Option<f64>,
) -> Option<ChildTicket> {
    let raw_s = override_timeout_s.unwrap_or(spec.timeout_s);
    let clamped_s = if raw_s.is_finite() {
        raw_s.clamp(0.0, 1e6)
    } else {
        1e6
    };
    let mut deadline = now + Duration::from_secs_f64(clamped_s);
    if let Some(parent_dl) = inner
        .macro_run
        .as_ref()
        .filter(|m| m.id == parent_id)
        .and_then(|m| m.deadline)
    {
        deadline = deadline.min(parent_dl);
    }
    inner.arm_macro_child_bounded(
        parent_id,
        deadline,
        BoundedText::new(spec.timeout_code),
        StepErrorText::new("Sub-motion did not finish in time"),
    )
}

fn install_macro_child_slot_rt(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    slot: PlanSlotRef<PlanSlot>,
) -> Result<InstalledMacroChild, CommitRefusal> {
    let Primitive::Action(staged) = slot.primitive else {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    };
    let Some(spec) = staged.child().copied() else {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    };
    let (dof, start_arr) = staged.dof_and_start();
    if dof == 0 || dof > MAX_DOF {
        return Err(CommitRefusal::code("INVALID_COMMAND"));
    }
    let start = &start_arr[..dof];
    let hold_j7 = match staged {
        StagedAction::Cartesian { approach_then: None, lock_j7_hold: false, .. } =>
            inner.cartesian_child_hold_j7(start, slot.path.samples()),
        _ => None,
    };
    let parent_id = precheck_macro_child(inner, stamp, ctx, &spec, start, hold_j7)
        .map_err(|r| CommitRefusal::code(r.code))?;
    if !matches!(
        staged,
        StagedAction::Gripper { .. } | StagedAction::GripperZeroCheck { .. }
    ) && inner.power.is_static_restricted()
        && !slot.static_restricted
    {
        return Err(CommitRefusal::code("PLAN_STALE"));
    }

    match staged {
        StagedAction::Cartesian {
            measured_start,
            has_measured_start,
            duration_s,
            power_scale,
            approach_then,
            lock_j7_hold,
            ..
        } => {
            if lock_j7_hold && approach_then.is_some() {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            }
            inner.validate_prepared_joint_path(dof, &slot.path, duration_s)?;
            if hold_j7.is_none() && !inner.cartesian_samples_keep_j7(start, slot.path.samples()) { return Err(CommitRefusal::code("PLAN_STALE")); }
            let last_slice = &slot.path.samples()[slot.path.len() - 1][..dof];
            let last_buf = inner.cartesian_child_endpoint(last_slice, hold_j7);
            let child_id = Some((parent_id, spec.ticket.child_seq));
            if inner.workspace_policy().is_some() {
                if !has_measured_start { return Err(CommitRefusal::code("PLAN_STALE")); }
                let arm_dof = inner.config.arm_dof().min(dof);
                let cert = slot.return_cert.as_ref().filter(|c| c.matches_cartesian(slot.path.samples(), slot.path.params(), arm_dof, duration_s));
                inner.check_measured_start_bridge_rt(cert, crate::chain::CertCurveKind::Linear, &measured_start[..dof], &slot.path.samples()[0][..dof], &last_buf[..dof], child_id, "plan")
                    .map_err(bridge_refusal)?;
            }
            check_cartesian_path_planning_rt(inner, dof, &inner.commanded_positions, slot.path.samples())?;
            inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
            if lock_j7_hold {
                if inner.torque_guard.hold.is_some() || inner.power.gov.hold.is_some() {
                    return Err(CommitRefusal::code("PLAN_STALE"));
                }
                if inner.commanded_velocities[..dof].iter().any(|v| v.abs() >= 1e-3) {
                    return Err(CommitRefusal::code("PLAN_STALE"));
                }
                let first = &slot.path.samples()[0][..dof];
                if check_start_fresh(&inner.commanded_positions[..dof], first).is_err() {
                    return Err(CommitRefusal::code("PLAN_STALE"));
                }
                if let Some(g) = inner.config.gripper_index().filter(|&g| g < dof) {
                    let live_g = inner.commanded_positions[g];
                    if (first[g] - live_g).abs() > 1e-6
                        || slot.path.samples().iter().any(|s| (s[g] - live_g).abs() > 1e-6)
                    {
                        return Err(CommitRefusal::code("PLAN_STALE"));
                    }
                }
            }
            let arm_scope = Some(crate::model::PlanningScope::arm_only(&inner.config));
            let then_traj = match approach_then {
                Some(leg) => Some(validate_approach_leg_rt(
                    inner, stamp.admission.estop_epoch, dof, &last_buf[..dof], leg, arm_scope, slot.approach_cert, child_id,
                )?),
                None => None,
            };
            if hold_j7.is_some() {
                inner.validate_cartesian_child_endpoint_rt(stamp.admission.estop_epoch, &last_buf[..dof])?;
            }
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(r.code));
                }
            };
            let (this, proof) = admitted
                .consume()
                .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
            if lock_j7_hold || this.macro_run.as_ref().is_some_and(|m| m.j7_intent_only) {
                this.j7_admitted_stamp = None;
            }
            let duration = match this.start_path_motion_slice_inner(
                &proof,
                stamp.admission.estop_epoch,
                &last_buf[..dof],
                duration_s,
            ) {
                Ok(d) => d,
                Err(e) => {
                    this.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(static_code(e)));
                }
            };
            if let Some(s) = power_scale {
                this.note_action_power_scale(parent_id, s);
            }
            let arm_dof = this.config.arm_dof();
            let hold_j7 = if lock_j7_hold { this.config.gripper_index() } else { hold_j7 };
            let base_ref = Reference::Path(
                motion::PathTrajectory::from_plan_slot(slot, dof, arm_dof, duration_s)
                    .with_hold_j7(hold_j7),
            );
            let total_dur = if let Some((seg, leg)) = then_traj {
                let d2 = seg.duration;
                if let Some(s) = leg.power_scale {
                    this.note_action_power_scale(parent_id, s);
                }
                crate::rt_core::scratch::copy_into(&mut this.target_positions, &leg.target[..dof]);
                this.replace_active_trajectory(Some(ActiveTrajectory::with_approach(
                    Some(parent_id),
                    base_ref,
                    seg,
                )));
                duration + 0.5 + d2
            } else {
                this.replace_active_trajectory(Some(ActiveTrajectory::new(
                    Some(parent_id),
                    base_ref,
                )));
                duration + 0.5
            };
            this.set_macro_sub_running(parent_id);
            let ticket = arm_child_deadline_clamped(this, parent_id, &spec, ctx.now, None)
                .ok_or(CommitRefusal::code("PARENT_REPLACED"))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: total_dur,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
        StagedAction::Joint {
            v0: staged_v0,
            target,
            requested_target,
            duration_s,
            max_velocity,
            power_scale,
            checked_joints,
            ..
        } => {
            if !duration_s.is_finite() || duration_s <= 0.0 || target[..dof].iter().any(|v| !v.is_finite()) {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            }
            inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
            let (mut limits_buf, lim_n) = inner
                .planning_limits_inline(None)
                .ok_or(CommitRefusal::code("INVALID_COMMAND"))?;
            if lim_n != dof {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            }
            for i in 0..dof {
                if max_velocity[i].is_finite() && max_velocity[i] > 0.0 {
                    limits_buf[i].max_velocity = limits_buf[i].max_velocity.min(max_velocity[i]);
                }
            }
            let (tgt, torque_clamped, power_clamped) =
                verify_staged_hold_target(inner, stamp, dof, &requested_target, &target)?;
            if inner.config.gripper_index().is_some_and(|g| {
                g < dof
                    && g < inner.commanded_positions.len()
                    && (tgt[g] - inner.commanded_positions[g]).abs() > 1e-4
            }) {
                inner.check_pos_force_gripper_fresh_static()?;
            }
            let scope = checked_joints.map(crate::model::PlanningScope::from_mask);
            if inner.static_load_check_active() {
                let arm_n = inner.config.arm_dof().min(dof);
                if (0..arm_n).any(|i| {
                    (inner.commanded_velocities[i] - staged_v0[i]).abs() > 1e-3
                }) {
                    return Err(CommitRefusal::code("PLAN_STALE"));
                }
                let mut cur_q = [0.0f32; MAX_DOF];
                cur_q[..dof].copy_from_slice(&inner.commanded_positions[..dof]);
                inner
                    .check_static_load_endpoint_inline(&cur_q[..dof], &tgt[..dof])
                    .map_err(CommitRefusal::code)?;
            }
            let [mut cur_q, mut cur_v, zeros] = [[0.0f32; MAX_DOF]; 3];
            cur_q[..dof].copy_from_slice(&inner.commanded_positions[..dof]);
            cur_v[..dof].copy_from_slice(&inner.commanded_velocities[..dof]);
            let arm_n = if inner.workspace_policy().is_some() { inner.config.arm_dof().min(dof) } else { 0 };
            let (mut curve_q, mut curve_v) = (cur_q, cur_v);
            curve_q[..arm_n].copy_from_slice(&start_arr[..arm_n]);
            curve_v[..arm_n].copy_from_slice(&staged_v0[..arm_n]);
            let traj = crate::trajectory::MultiJointQuinticTrajectory::new(
                &curve_q[..dof],
                &curve_v[..dof],
                &tgt[..dof],
                &zeros[..dof],
                duration_s,
            )
            .map_err(|_| CommitRefusal::code("INVALID_COMMAND"))?;
            if let Some(sc) = scope {
                motion::check_quintic_planning_limits_rt(&traj, &inner.config.limits, sc)?;
            }
            inner.verify_rt_quintic_cert(
                dof, &start_arr[..dof], &cur_q[..dof], &staged_v0[..dof], &cur_v[..dof],
                &target[..dof], &tgt[..dof], duration_s, slot.measured_start.as_ref(), slot.return_cert.as_ref(),
                Some((parent_id, spec.ticket.child_seq)),
            ).map_err(bridge_refusal)?;
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(r.code));
                }
            };
            let (this, _proof) = admitted
                .consume()
                .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
            this.commit_hold_filter_notes(torque_clamped, power_clamped);
            this.release_servo_target();
            this.servo_settled_ticks.fill(0);
            crate::rt_core::scratch::copy_into(&mut this.target_positions, &tgt[..dof]);
            if let Err(e) = this.safety.mark_motion_started() {
                this.guard_next_macro_child(parent_id, None);
                return Err(CommitRefusal::code(static_code(ArmError::Safety(e))));
            }
            if let Some(s) = power_scale {
                this.note_action_power_scale(parent_id, s);
            }
            let mut caps = [0.0f32; MAX_DOF];
            for i in 0..dof {
                caps[i] = limits_buf[i].max_velocity;
            }
            this.quintic_settle = None;
            this.replace_active_trajectory(Some(
                ActiveTrajectory::quintic(traj, Some(parent_id)).with_motion_max_velocity(caps),
            ));
            this.set_macro_sub_running(parent_id);
            let ticket = arm_child_deadline_clamped(this, parent_id, &spec, ctx.now, None)
                .ok_or(CommitRefusal::code("PARENT_REPLACED"))?;
            this.touch_active_lease_at(ctx.now.max(Instant::now()));
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: duration_s + motion::SETTLE_MAX_S,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
        StagedAction::Gripper {
            learn,
            command,
            fraction,
            grasp,
            close_torque_nm,
            speed,
            timeout_s,
            max_budget_s,
            extend_pos_force_close_timeout,
            ..
        } => {
            if !speed.is_finite() || speed <= 0.0 {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            }
            let gripper_idx = inner.config.gripper_index().ok_or(CommitRefusal::code("UNSUPPORTED"))?;
            let mut policy = inner
                .config
                .gripper_policy
                .as_ref()
                .ok_or(CommitRefusal::code("UNSUPPORTED"))?
                .clone_without_jaw_opening();
            inner.check_prepared_fresh_static(stamp.admission.estop_epoch)?;
            inner.check_pos_force_gripper_fresh_static()?;
            let request = GripperRequest {
                command: command.into(),
                fraction,
                grasp,
                speed,
                timeout_s,
                tag: None,
            };
            inner.apply_child_close_torque(&request, &mut policy, gripper_idx, close_torque_nm);
            if policy.max_close_torque_nm.is_some() {
                inner.check_gripper_close_torque_feedback_rt(
                    request.command,
                    request.fraction,
                    &policy,
                    gripper_idx,
                )?;
            }
            let close_cap = inner.gripper_close_speed_limit();
            let ceiling_est = inner.gripper_ceiling_torque_estimate();
            let lim = &inner.config.limits[gripper_idx];
            let limit_zero_alloc = JointLimit {
                name: String::new(),
                min_position: lim.min_position,
                max_position: lim.max_position,
                max_velocity: lim.max_velocity,
                max_acceleration: lim.max_acceleration,
                planning_min_position: lim.planning_min_position,
                planning_max_position: lim.planning_max_position,
            };
            let baseline_data = inner.gripper_baseline_data_rt();
            let mut motion = GripperMotion::try_with_close_speed_limit_static(
                request,
                policy,
                limit_zero_alloc,
                inner.commanded_positions[gripper_idx],
                gripper_idx,
                close_cap,
            )?
            .with_ceiling_torque_estimate(ceiling_est);
            let is_pf = close_cap.is_some() && motion.is_closing();
            if is_pf && extend_pos_force_close_timeout && motion.request.timeout_s.is_some() {
                motion.use_default_timeout();
            }
            let dur = motion.expected_duration();
            let mot_timeout_s = motion.timeout_s;
            if let Some(budget_s) = max_budget_s {
                if !(budget_s.is_finite() && budget_s > 0.0) || (is_pf && dur > budget_s) {
                    return Err(CommitRefusal::code("INVALID_COMMAND"));
                }
            }
            let calibration = inner.macro_run.as_ref().and_then(|run| run.calibration.as_ref());
            let learn = match (learn, calibration) {
                (StagedLearn::Opening, None) => LearnMode::Opening,
                (StagedLearn::Calibration, Some(run)) if run.stroke.is_none() => {
                    if inner.move_samples_spares.is_empty() {
                        return Err(CommitRefusal::code("LEARN_BUFFER_UNAVAILABLE"));
                    }
                    LearnMode::Calibration
                }
                _ => return Err(CommitRefusal::code("INVALID_COMMAND")),
            };
            let target_g = motion.target;
            let is_open = matches!(motion.request.command, GripperCommand::Open);
            let wire_vel = motion.wire_velocity_ceiling();
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(r.code));
                }
            };
            let (this, _proof) = admitted
                .consume()
                .map_err(|e| CommitRefusal::code(static_code(e.into())))?;
            if let Err(e) = this.safety.mark_motion_started() {
                this.guard_next_macro_child(parent_id, None);
                return Err(CommitRefusal::code(static_code(ArmError::Safety(e))));
            }
            this.set_macro_sub_running(parent_id);
            let override_s = is_pf.then_some(mot_timeout_s + 10.0);
            let Some(ticket) = arm_child_deadline_clamped(this, parent_id, &spec, ctx.now, override_s) else {
                this.guard_next_macro_child(parent_id, None);
                return Err(CommitRefusal::code("PARENT_REPLACED"));
            };
            // Infallible commit tail: take and attach a learning-buffer spare ONLY after final
            // admission, motion-start, and parent-child checks all succeed.
            motion = this.attach_gripper_learning_rt(motion, baseline_data, learn);
            this.releasing = is_open;
            this.gripper_hold_vel_ceiling = Some(wire_vel);
            this.release_servo_target();
            this.servo_settled_ticks.fill(0);
            this.clear_servo_ws_min_depths_rt();
            crate::rt_core::scratch::copy_into(&mut this.target_positions, &this.commanded_positions);
            if gripper_idx < this.target_positions.len() {
                this.target_positions[gripper_idx] = target_g;
            }
            this.touch_active_lease_at(ctx.now.max(Instant::now()));
            let boxed = this.box_gripper_motion_rt(motion);
            this.replace_active_trajectory(Some(ActiveTrajectory::new(
                Some(parent_id),
                Reference::Gripper(boxed),
            )));
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: Some(mot_timeout_s),
                is_pos_force_close: is_pf,
            })
        }
        StagedAction::GripperZeroCheck { .. } => Err(CommitRefusal::code("INVALID_COMMAND")),
        StagedAction::Replay {
            start,
            episode,
            speed,
            gripper,
            sample_dt,
            duration_s,
            power_scale,
            approach_duration_s,
            approach_power_scale,
            tool_digest,
            ..
        } => {
            let kind = PathKind::Replay {
                episode,
                speed,
                gripper,
                sample_dt,
                approach_duration_s,
                approach_power_scale,
                tool_digest,
            };
            let checked = inner.validate_prepared_replay(
                dof,
                &slot.path,
                kind,
                duration_s,
                stamp.admission.estop_epoch,
            )?;
            let prepared = inner.prepared_replay_from_slot_preplanned(
                dof,
                &start[..dof],
                slot,
                checked,
                duration_s,
                power_scale,
                approach_duration_s,
                approach_power_scale,
            )?;
            inner.guard_next_macro_child(parent_id, spec.contact);
            let admitted = match consume_action_admission(inner, stamp, ctx.stop_generation) {
                Ok(a) => a,
                Err(r) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(r.code));
                }
            };
            let dur = match SupervisorInner::install_macro_prepared_replay(admitted, parent_id, prepared)
            {
                Ok(d) => d,
                Err(e) => {
                    inner.guard_next_macro_child(parent_id, None);
                    return Err(CommitRefusal::code(static_code(e)));
                }
            };
            let ticket = arm_child_deadline_clamped(inner, parent_id, &spec, ctx.now, None)
                .ok_or(CommitRefusal::code("PARENT_REPLACED"))?;
            Ok(InstalledMacroChild {
                parent: ActionId(parent_id),
                ticket,
                duration_s: dur,
                gripper_timeout_s: None,
                is_pos_force_close: false,
            })
        }
    }
}

mod finish;
pub use finish::install_finish_macro;
pub(crate) use finish::recheck_calibration_finish;

// ---------------------------------------------------------------------------------------
// Single RT broker dispatcher called from `CoreOps::commit_action` in `ops.rs`

/// Dispatches one `CommandKind::Action(cmd)` on `armd-control` (zero-alloc on RT).
pub fn commit_action(
    inner: &mut SupervisorInner,
    d: &Descriptor,
    cmd: ActionCommand,
    slot: Option<PlanSlotRef<PlanSlot>>,
    ctx: &CommitCtx,
) -> Result<Committed, CommitRefusal> {
    let owner_ctx = OwnerCheckCtx::from_commit_ctx(ctx);
    match cmd {
        ActionCommand::InstallPrepared {
            kind,
            prepared_boot,
            admission_request_id,
            check_workspace_revision,
            poses_revision,
            calibration_revision,
            gripper_calib_revision,
            power_budget_revision,
            ..
        } => {
            let slot = slot.ok_or(CommitRefusal::code("PLAN_RETIRED"))?;
            let stamp = ActionStamp::from_descriptor(
                d,
                prepared_boot,
                admission_request_id,
                calibration_revision,
                poses_revision,
                None,
                None,
                gripper_calib_revision,
                power_budget_revision,
            );
            check_action_authority(inner, &stamp, &owner_ctx, check_workspace_revision, true)
                .map_err(|r| CommitRefusal::code(r.code))?;
            let Primitive::Action(staged) = slot.primitive else {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            };
            if staged.child().is_some() {
                return Err(CommitRefusal::code("INVALID_COMMAND"));
            }
            if !matches!(
                staged,
                StagedAction::Gripper { .. } | StagedAction::GripperZeroCheck { .. }
            ) && inner.power.is_static_restricted()
                && !slot.static_restricted
            {
                return Err(CommitRefusal::code("PLAN_STALE"));
            }
            let (id, _) = match staged {
                StagedAction::Cartesian {
                    dof, start, measured_start, has_measured_start, duration_s, power_scale, approach_then, ..
                } => install_move_cartesian_slot_rt(
                    inner, &stamp, &owner_ctx, kind, usize::from(dof), &start,
                    has_measured_start.then_some(&measured_start), slot, duration_s, power_scale, approach_then,
                )?,
                StagedAction::Joint {
                    dof, start, v0, target, requested_target, duration_s, max_velocity, power_scale, settle,
                    approach_then, checked_joints, ..
                } => install_move_joint_rt(
                    inner, &stamp, &owner_ctx, kind, usize::from(dof), &start,
                    slot.measured_start.as_ref(), &v0, &target, &requested_target, duration_s, max_velocity,
                    power_scale, settle, approach_then, checked_joints,
                    &slot,
                )?,
                StagedAction::Gripper {
                    learn: StagedLearn::Opening,
                    dof,
                    start,
                    command,
                    fraction,
                    grasp,
                    speed,
                    timeout_s,
                    speed_scale,
                    ..
                } => install_gripper_rt(
                    inner,
                    &stamp,
                    &owner_ctx,
                    usize::from(dof),
                    &start,
                    command,
                    fraction,
                    grasp,
                    speed,
                    timeout_s,
                    speed_scale, slot.action_tag,
                )?,
                StagedAction::Gripper { .. } => return Err(CommitRefusal::code("INVALID_COMMAND")),
                StagedAction::GripperZeroCheck {
                    dof,
                    start,
                    store_offset,
                    threshold_rad,
                    tool_digest,
                    operator_grant,
                    persist_ctx_id,
                } => install_gripper_zero_check_rt(
                    inner,
                    &stamp,
                    &owner_ctx,
                    usize::from(dof),
                    &start,
                    store_offset,
                    threshold_rad,
                    tool_digest,
                    operator_grant,
                    persist_ctx_id,
                )?,
                StagedAction::Replay {
                    dof,
                    start,
                    episode,
                    speed,
                    gripper,
                    sample_dt,
                    duration_s,
                    power_scale,
                    approach_duration_s,
                    approach_power_scale,
                    tool_digest,
                    ..
                } => install_replay_slot_rt(
                    inner,
                    &stamp,
                    &owner_ctx,
                    usize::from(dof),
                    &start,
                    slot,
                    PathKind::Replay {
                        episode,
                        speed,
                        gripper,
                        sample_dt,
                        approach_duration_s,
                        approach_power_scale,
                        tool_digest,
                    },
                    duration_s,
                    power_scale,
                    approach_duration_s,
                    approach_power_scale,
                )?,
            };
            Ok(Committed::for_action(d, Some(ActionId(id))))
        }
        ActionCommand::BeginMacro(spec) => {
            let stamp = ActionStamp::from_descriptor(
                d,
                spec.prepared_boot,
                spec.admission_request_id,
                spec.calibration_revision,
                spec.poses_revision,
                spec.sequences_revision,
                spec.grasp_setup_revision,
                spec.gripper_calib_revision,
                spec.power_budget_revision,
            );
            let id = install_begin_macro(inner, &stamp, &owner_ctx, &spec, None, None)
                .map_err(|r| CommitRefusal::code(r.code))?;
            Ok(Committed::for_action(d, Some(ActionId(id))))
        }
        ActionCommand::InstallChild {
            prepared_boot,
            check_workspace_revision,
            calibration_revision,
            grasp_setup_revision,
            gripper_calib_revision,
            power_budget_revision,
            ..
        } => {
            let slot = slot.ok_or(CommitRefusal::code("PLAN_RETIRED"))?;
            let stamp = ActionStamp::from_descriptor(
                d,
                prepared_boot,
                0,
                calibration_revision,
                None,
                None,
                grasp_setup_revision,
                gripper_calib_revision,
                power_budget_revision,
            );
            check_action_authority(inner, &stamp, &owner_ctx, check_workspace_revision, true)
                .map_err(|r| CommitRefusal::code(r.code))?;
            let installed = install_macro_child_slot_rt(inner, &stamp, &owner_ctx, slot)?;
            Ok(Committed::for_action(d, Some(installed.parent)))
        }
        ActionCommand::FinishMacro(spec) => {
            let stamp = ActionStamp::from_descriptor(
                d,
                spec.prepared_boot,
                0,
                spec.calibration_revision,
                None,
                None,
                spec.grasp_setup_revision,
                spec.gripper_calib_revision,
                spec.power_budget_revision,
            );
            let parent = install_finish_macro(inner, &stamp, &owner_ctx, &spec, None)
                .map_err(|r| CommitRefusal::code(r.code))?;
            Ok(Committed::for_action(d, Some(parent)))
        }
    }
}

// ---------------------------------------------------------------------------------------
// Caller-owned bounded cross-family-safe ordered reply delivery

/// Immutable per-request metadata recorded at submit time (keyed by `RequestId`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SubmittedActionMeta {
    pub client: ClientId,
    pub expected_duration_s: f64,
    pub internal: bool,
    pub expects_terminal: bool,
}

/// Ordered delivery event emitted to a client writer (or internal orchestrator) preserving
/// exact `Broker::try_poll` cross-family FIFO order and bounded backpressure.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ActionDeliveryEvent {
    Client {
        client: ClientId,
        reply: Reply,
        expected_duration_s: Option<f64>,
    },
    Internal {
        client: ClientId,
        reply: Reply,
    },
    OtherFamily {
        client: ClientId,
        reply: Reply,
    },
}

/// Caller-owned, zero-unbounded-buffer reply dispatcher over [`Broker::try_poll`].
///
/// - Never hijacks `Broker::poll` from other families or tests.
/// - Preserves exact FIFO order across ALL families (`Terminal(old)` -> `Ack(new)` -> `Terminal(new)`).
/// - When a client's downstream writer returns `DeliveryDecision::Backpressured`, the reply
///   remains in the bounded `Broker` reply ring (keeping its reservation intact so admission
///   backpressures cleanly with `RepliesFull`, with zero unbounded queues and zero drops).
/// - Binds prepared `expected_duration_s` immutably to `RequestId` at submission time.
#[derive(Debug, Default)]
pub struct ActionDelivery {
    meta: HashMap<RequestId, SubmittedActionMeta>,
}

impl ActionDelivery {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers an action-family request immediately after `Broker::submit` returns `Ok(req)`.
    pub fn register(
        &mut self,
        request: RequestId,
        client: ClientId,
        expected_duration_s: f64,
        internal: bool,
        expects_terminal: bool,
    ) {
        self.meta.insert(
            request,
            SubmittedActionMeta {
                client,
                expected_duration_s,
                internal,
                expects_terminal,
            },
        );
    }

    /// Discards tracked metadata for a disconnected client so `meta` never leaks entries
    /// whose replies are abandoned inside [`Broker::try_poll`].
    pub fn disconnect(&mut self, client: ClientId) {
        self.meta.retain(|_, m| m.client != client);
    }

    /// Returns the number of tracked action requests still awaiting completion.
    pub fn tracked(&self) -> usize {
        self.meta.len()
    }

    /// Drains replies from `broker` in exact global FIFO order via [`Broker::try_poll`],
    /// stopping immediately on [`DeliveryDecision::Backpressured`] so bounded capacity and
    /// cross-family ordering stay intact.
    pub fn poll<P>(
        &mut self,
        broker: &mut Broker<P>,
        mut deliver: impl FnMut(ActionDeliveryEvent) -> DeliveryDecision,
    ) -> usize {
        let meta = &mut self.meta;
        broker.try_poll(|client, reply| {
            let req = reply.request();
            let event = match meta.get(&req).copied() {
                Some(m) if m.internal => ActionDeliveryEvent::Internal { client, reply },
                Some(m) => ActionDeliveryEvent::Client {
                    client,
                    reply,
                    expected_duration_s: matches!(reply, Reply::Ack { .. })
                        .then_some(m.expected_duration_s),
                },
                None => ActionDeliveryEvent::OtherFamily { client, reply },
            };
            let decision = deliver(event);
            if decision != DeliveryDecision::Backpressured {
                let done = match reply {
                    Reply::Refused { .. } | Reply::Terminal { .. } | Reply::Lease { .. } => true,
                    Reply::Ack { .. } => meta.get(&req).is_some_and(|m| !m.expects_terminal),
                };
                if done {
                    meta.remove(&req);
                }
            }
            decision
        })
    }
}
