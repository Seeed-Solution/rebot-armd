//! Observation-only `TorqueController` SHADOW mode runtime, bounded driver staging,
//! lock-free SPSC ring transport, and off-thread comparator/diagnostics/blackbox sink.
//!
//! # Guarantees (Reducer PR1)
//! - **Zero live behavioral change**: live owner/driver logic remains the sole actuator authority.
//! - **Zero heap ops & zero lock attempts on RT**: normal releases, transition wakes, driver
//!   staging overflow, owner FIFO overflow, and outgoing SPSC ring saturation perform 0 heap
//!   allocations, 0 frees, and 0 mutex/lock attempts.
//! - **Single ordered input stream & outer-boundary flush**: driver observations are drained into
//!   `pending_inputs` before dropping any driver guard; owner events append to the same FIFO with
//!   their live edge timestamps; `flush_deferred_steps()` runs strictly at outer post-write
//!   boundaries (never mid-release before deadline-sensitive live TX).
//! - **Monotonic first-loss sequence cutoffs**: staging overflow and ring overflow publish
//!   monotonic `first_*_loss_seq` watermarks; records strictly before the cutoff are credited
//!   normally, while the cutoff and all subsequent records latch `interval_unverifiable = true`
//!   permanently for the session.

use std::io;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU64, AtomicU8, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rtrb::{Consumer, Producer, PushError, RingBuffer};
use serde::{Deserialize, Serialize};

use crate::diagnostics::rotating::RotatingFile;
use crate::model::ArmConfig;
use crate::motor_mode::ControlMode;
use crate::transport::DriverClock;

use super::invariants::check_invariants;
use super::reducer::step;
pub use super::shadow_metrics::*;
use super::types::*;

// =========================================================================
// Constants
// =========================================================================

/// Fixed capacity of each driver's inline observation staging buffer (sized to absorb both
/// budgeted RT RX passes and up to a 1 s legacy blocking disable poll without spurious overflow).
pub const DRIVER_SHADOW_STAGING_CAP: usize = 1024;

/// Fixed capacity of the owner's unified ordered input FIFO per release/wake (`>= DRIVER_SHADOW_STAGING_CAP`).
pub const OWNER_PENDING_INPUTS_CAP: usize = 1024;

/// Preallocated capacity of the SPSC ring from producer (`SupervisorInner`) to off-thread comparator.
pub const SHADOW_RING_CAPACITY: usize = 1024;

/// Bounded recent-divergence ring exposed in `/api/v1/diagnostics` (`torque_shadow`).
pub const RECENT_DIVERGENCES_CAP: usize = 32;

/// Monotonic origin bias (µs, ~2.77 hours) so valid pre-origin timestamps stay strictly `< now_us`
/// without saturating to 0.
pub const SHADOW_ORIGIN_BIAS_US: u64 = 10_000_000_000;

/// Shadow blackbox rotating file name (kept strictly separate from primary `bb.jsonl`).
pub const SHADOW_BB_FILE: &str = "bb_shadow.jsonl";
/// Shadow blackbox rotation size (512 KiB).
pub const SHADOW_BB_MAX_BYTES: u64 = 512 * 1024;
/// Number of rotated shadow blackbox backups (`bb_shadow.jsonl.1`, `bb_shadow.jsonl.2`).
pub const SHADOW_BB_KEEP: usize = 2;

/// Environment variable overriding `ArmConfig::torque_shadow_enabled` at daemon startup.
pub const ENV_TORQUE_SHADOW: &str = "ARMD_TORQUE_SHADOW";

// =========================================================================
// Kill Switch & Config Resolution
// =========================================================================

/// Resolve the effective startup shadow-mode enable flag from profile config and optional
/// `ARMD_TORQUE_SHADOW` environment value.
///
/// Precedence: environment variable overrides profile flag when present and non-empty.
/// Accepted values (case-insensitive): `"1" | "true" | "on" | "yes"` => `true`,
/// `"0" | "false" | "off" | "no"` => `false`. Any other non-empty string fails startup.
pub fn resolve_shadow_enabled(profile_flag: bool, env_val: Option<&str>) -> Result<bool, String> {
    let Some(raw) = env_val.map(str::trim).filter(|s| !s.is_empty()) else {
        return Ok(profile_flag);
    };
    match raw.to_ascii_lowercase().as_str() {
        "1" | "true" | "on" | "yes" => Ok(true),
        "0" | "false" | "off" | "no" => Ok(false),
        _ => Err(format!(
            "Invalid {ENV_TORQUE_SHADOW}='{raw}': expected 1/0, true/false, on/off, or yes/no"
        )),
    }
}

/// Derive a validated [`TorqueConfig`] from an [`ArmConfig`] and mounted driver vendor family.
pub fn torque_config_from_arm_config(
    cfg: &ArmConfig,
    vendor: VendorKind,
    _has_driver: bool,
) -> TorqueConfig {
    let mut tc = TorqueConfig::default();
    let dof = cfg.dof.clamp(1, MAX_CHANNELS) as u8;
    tc.channel_count = dof;
    tc.recipient_count = dof;
    tc.group_count = 1;
    tc.device_count = 1;

    let poison_silence_us = match vendor {
        VendorKind::Feetech | VendorKind::FashionStar => FEETECH_POISON_SILENCE_US,
        _ => 0,
    };

    tc.devices[0] = DeviceConfig {
        id: 0,
        bus_id: 0,
        tx_quota_per_release: 16,
        reserved_safety_tx: 8,
        deadline_us: DEFAULT_DISABLE_DEADLINE_US,
        device_wide_mode_switch: false,
        poison_silence_us,
        panic_bus_loss_limit_us: DEFAULT_PANIC_BUS_LOSS_LIMIT_US,
    };

    let disable_repeats = match vendor {
        VendorKind::Damiao => DAMIAO_DISABLE_REPEATS,
        _ => 1,
    };

    tc.groups[0] = GroupConfig {
        id: 0,
        channels: ChannelMask::from_count(dof),
        recipients: ChannelMask::from_count(dof),
        devices: DeviceMask::bit(0),
        disable_repeats,
        disable_repeat_interval_us: DAMIAO_DISABLE_REPEAT_INTERVAL_US,
        disable_deadline_us: DEFAULT_DISABLE_DEADLINE_US,
        enable_deadline_us: super::pr3_model::enable_deadline_us_for_vendor(vendor),
        has_park_path: cfg.resting_pose.is_some(),
    };

    let gripper_idx = cfg.gripper_index();
    let rest_positions = cfg.resting_positions();
    let rest_tol = if cfg.rest_pose_tolerance_rad.is_finite() && cfg.rest_pose_tolerance_rad > 0.0 {
        cfg.rest_pose_tolerance_rad
    } else {
        0.05
    };
    let trip_c = if cfg.max_temperature.is_finite() && cfg.max_temperature > 0.0 {
        cfg.max_temperature
    } else {
        70.0
    };
    let rest_qualified = !matches!(vendor, VendorKind::FashionStar);
    let has_pos_force_j7 = cfg
        .damiao_gripper
        .as_ref()
        .is_some_and(|g| g.mode == crate::model::DamiaoGripperMode::PosForce);

    for i in 0..dof {
        let idx = i as usize;
        let is_gripper = gripper_idx == Some(idx);
        let role = if is_gripper {
            JointRole::Gripper(GripperReleasePolicy::LegacyJ7)
        } else {
            JointRole::LoadBearing
        };
        let desired_mode = match vendor {
            VendorKind::Damiao => {
                if is_gripper && has_pos_force_j7 {
                    ControlMode::PositionForce
                } else {
                    ControlMode::PositionVelocity
                }
            }
            VendorKind::Feetech | VendorKind::FashionStar => ControlMode::Position,
            VendorKind::RobStride | VendorKind::GenericGrouped => ControlMode::PositionVelocity,
        };
        let rest_pos = rest_positions.get(idx).copied().filter(|v| v.is_finite()).unwrap_or(0.0);
        let rp = cfg.resting_pose.as_ref();
        let max_vel = rp.map(|r| r.max_velocity_of(idx)).filter(|v| v.is_finite() && *v > 0.0);
        let joint_rest_tol = rp
            .and_then(|r| r.position_tolerances.get(idx).copied())
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(rest_tol);

        tc.channels[idx] = ChannelConfig {
            id: i,
            device: 0,
            group: 0,
            recipient: i,
            role,
            active_tool_qualification: ActiveToolConfig::NotActiveTool,
            vendor,
            desired_mode,
            rest_position_rad: rest_pos,
            rest_tolerance_rad: if is_gripper { 0.0 } else { joint_rest_tol },
            rest_max_velocity_rad_s: max_vel,
            supports_mit_damping: matches!(vendor, VendorKind::Damiao) && !is_gripper,
            damping: DampingConfig::default(),
            thermal: ThermalConfig {
                derate_start_c: None,
                trip_c,
            },
            damiao_timeout_reg: None,
            max_capture_age_us: DEFAULT_CAPTURE_MAX_AGE_US,
        };
        tc.recipients[idx] = RecipientConfig {
            id: i,
            device: 0,
            group: 0,
            channels: ChannelMask::bit(i),
            grouped_packet_mask: ChannelMask::bit(i),
            role,
            vendor,
            rest_evidence_qualified: rest_qualified,
        };
    }

    tc
}

// =========================================================================
// Owner, Clock & Provenance Types
// =========================================================================

/// Control owner producing shadow records.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ShadowOwner {
    #[default]
    Legacy,
    Executor,
}

/// Provenance of a sample or mode verification (never disguises native/mock assumptions as causal readback).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceProvenance {
    #[default]
    HardwareCausal,
    DriverNativeFixed,
    SimDriver,
    MockSynthetic,
}

/// All 5 live RX timestamp outcomes preserved into shadow normalization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxStampKind {
    /// Mapped monotonic RX instant with optional live clock offset drift in nanoseconds
    /// and live settle-boundary status.
    Valid {
        rx_at: Instant,
        drift_ns: u64,
        live_post_settle: bool,
    },
    /// Future-dated RX timestamp (`rx_at > decode_now` or rejected by kernel realtime future check).
    Future,
    /// Missing kernel/transport RX timestamp (`rx_time == None`).
    Missing { reset_window: bool },
    /// Present RX timestamp that could not be mapped to the monotonic write clock.
    Unmappable,
    /// Live clock-offset drift `> 1 ms` detected (triggers rest-window reset; CAN drivers also rebase settle).
    OffsetDrifted { rebased_settle: bool },
    /// Valid monotonic RX stamp, but live rest-evidence continuity prerequisites failed
    /// (e.g., unknown CAN queue bound, incomplete RX boundary, or invalid joint numeric state).
    /// Must NOT be credited to the K=3 rest window and must reset the rest window.
    UnqualifiedRestEvidence { rx_at: Instant, drift_ns: u64 },
}

/// Lock-free monotonic clock adapter anchored once at initialization.
pub struct ShadowClock {
    clock: Option<Arc<dyn DriverClock>>,
    origin: Instant,
    last_now_us: u64,
}

impl ShadowClock {
    pub fn new(clock: Option<Arc<dyn DriverClock>>) -> Self {
        let origin = clock.as_ref().map_or_else(Instant::now, |c| c.now());
        Self {
            clock,
            origin,
            last_now_us: SHADOW_ORIGIN_BIAS_US,
        }
    }

    /// Lock-free monotonic `Instant` in the driver's clock domain (or `Instant::now()` when driverless).
    #[inline]
    pub fn now_instant(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, |c| c.now())
    }

    /// Convert any `Instant` (including pre-origin instants) into biased monotonic µs relative to `origin`.
    #[inline]
    pub(crate) fn instant_to_us_from_origin(origin: Instant, ts: Instant) -> u64 {
        if ts >= origin {
            let delta = ts.duration_since(origin).as_micros().min(u128::from(u64::MAX)) as u64;
            SHADOW_ORIGIN_BIAS_US.saturating_add(delta)
        } else {
            let delta = origin.duration_since(ts).as_micros().min(u128::from(u64::MAX)) as u64;
            SHADOW_ORIGIN_BIAS_US.saturating_sub(delta)
        }
    }

    /// Convert any `Instant` (including pre-origin instants) into biased monotonic µs.
    #[inline]
    pub fn instant_to_us(&self, ts: Instant) -> u64 {
        Self::instant_to_us_from_origin(self.origin, ts)
    }

    /// Advance monotonic owner `now_us` from an `Instant`.
    #[inline]
    pub fn advance_now_us(&mut self, ts: Instant) -> u64 {
        let raw = self.instant_to_us(ts);
        let mono = self.last_now_us.max(raw);
        self.last_now_us = mono;
        mono
    }

    /// Normalize a valid RX instant relative to `decode_now` and optional `last_motion_write_us`,
    /// preserving sub-microsecond future rejection (`rx_at > decode_now` => `now_us + 1`) and
    /// sub-microsecond strict `> 20 ms` post-motion settle boundaries.
    #[inline]
    pub fn normalize_valid_rx_us(
        &mut self,
        rx_at: Instant,
        decode_now: Instant,
        last_motion_write_us: Option<u64>,
        live_post_settle: bool,
    ) -> (u64, u64) {
        let mut now_us = self.advance_now_us(decode_now);
        if rx_at > decode_now {
            // Sub-microsecond future RX must never collapse onto `<= now_us`.
            return (now_us.saturating_add(1), now_us);
        }
        let mut rx_us = self.instant_to_us(rx_at);
        if rx_us > now_us {
            now_us = rx_us;
            self.last_now_us = now_us;
        }
        if live_post_settle {
            if let Some(mw_us) = last_motion_write_us {
                let min_post_settle = mw_us.saturating_add(REST_SETTLE_US).saturating_add(1);
                if rx_us < min_post_settle {
                    // Only bump across a sub-µs flooring edge (difference <= 1 µs); never fabricate settle.
                    if min_post_settle.saturating_sub(rx_us) <= 1 {
                        rx_us = min_post_settle;
                        if now_us < rx_us {
                            now_us = rx_us;
                            self.last_now_us = now_us;
                        }
                    }
                }
            }
        }
        (rx_us, now_us)
    }
}

// =========================================================================
// Driver-Side Bounded Inline Staging (Zero Alloc, Zero Lock)
// =========================================================================

/// Fixed-size `Copy` observation staged inline by drivers while already holding `&mut self`.
#[derive(Debug, Clone, Copy)]
pub enum ShadowDriverObs {
    CausalSample {
        channel: u8,
        sample_id: u64,
        stamp: RxStampKind,
        decode_now: Instant,
        position_rad: f32,
        velocity_rad_s: Option<f32>,
        temperature_c: Option<f32>,
        reported_enabled: Option<bool>,
        correlated_after_write_done: Option<Instant>,
        poll_issued: Option<Instant>,
        provenance: EvidenceProvenance,
    },
    WriteResult {
        device: u8,
        kind: WriteKind,
        write_done: Instant,
        now: Instant,
        target_mask: ChannelMask,
        outcomes: [MotorWriteOutcome; MAX_CHANNELS],
        /// True when a post-enqueue/flush error left wire delivery uncertain (`Ambiguous`).
        ambiguous_gap: bool,
    },
    ModeVerified {
        channel: u8,
        mode: ControlMode,
        now: Instant,
        provenance: EvidenceProvenance,
    },
    TimeoutReadback {
        channel: u8,
        raw_reg: u32,
        now: Instant,
    },
    SerialTimeout {
        device: u8,
        now: Instant,
    },
}

pub use super::shadow_backlog::{
    BacklogSlotProgress, MAX_TAP_SLOT_BYTES, SHADOW_BACKLOG_MAX_AGE_RELEASES,
    SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS,
};
pub use super::shadow_staging::{
    ShadowBbCompact, ShadowDriverStaging, ShadowOverflowAtomics, ShadowStagingDrain,
};

// =========================================================================
// Compact Comparison, Taxonomy & SPSC Record Types
// =========================================================================

/// Compact summary of one `torque::step` `ActionSet` (fixed-size `Copy`, no heap).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ActionSummary {
    pub hold_mask: ChannelMask,
    pub damp_mask: ChannelMask,
    pub enable_mask: ChannelMask,
    pub enable_attempt_id: u64,
    pub disable_kind: Option<DisableKind>,
    pub disable_recipients: ChannelMask,
    pub disable_dispatch_id: u64,
    pub disable_deadline_us: u64,
    pub disable_repeat_index: u8,
    pub disable_completed: bool,
    pub disable_partial: bool,
    pub disable_timed_out: bool,
    pub refusal: Option<RefusalCode>,
    pub motion_allowed: Option<ChannelMask>,
    pub park_requested: bool,
    pub park_id: u64,
    pub contention_escalated: DeviceMask,
    pub unheld_mask: ChannelMask,
}

impl ActionSummary {
    pub fn from_action_set(actions: &ActionSet) -> Self {
        let mut hold_mask = ChannelMask::EMPTY;
        let mut damp_mask = ChannelMask::EMPTY;
        for c in 0..MAX_CHANNELS {
            if actions.holds[c].is_some() {
                hold_mask.insert(c as u8);
            }
            if actions.damps[c].is_some() {
                damp_mask.insert(c as u8);
            }
        }
        let (enable_mask, enable_attempt_id) = actions.enables[0]
            .map_or((ChannelMask::EMPTY, 0), |e| (e.channels, e.attempt_id));
        let (
            disable_kind,
            disable_recipients,
            disable_dispatch_id,
            disable_deadline_us,
            disable_repeat_index,
        ) = actions.disables[0].map_or((None, ChannelMask::EMPTY, 0, 0, 0), |d| {
            (
                Some(d.kind),
                d.recipients,
                d.dispatch_id,
                d.deadline_us,
                d.repeat_index,
            )
        });
        let (disable_completed, disable_partial, disable_timed_out) = actions.disable_completions[0]
            .map_or((false, false, false), |c| {
                (true, c.partial_or_ambiguous, c.timed_out)
            });
        let refusal = actions.refusals[0]
            .or(actions.invalid_group_refusal)
            .map(|r| r.code);
        let motion_allowed = actions.motion_allowed[0].map(|m| m.channels);
        let (park_requested, park_id) = actions.park_requests[0]
            .map_or((false, 0), |p| (true, p.park_id));

        Self {
            hold_mask,
            damp_mask,
            enable_mask,
            enable_attempt_id,
            disable_kind,
            disable_recipients,
            disable_dispatch_id,
            disable_deadline_us,
            disable_repeat_index,
            disable_completed,
            disable_partial,
            disable_timed_out,
            refusal,
            motion_allowed,
            park_requested,
            park_id,
            contention_escalated: actions.contention_escalations,
            unheld_mask: actions.telemetry.unheld_mask,
        }
    }
}

/// Live refusal classification observed at owner entry points.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LiveRefusalKind {
    TorqueOffWouldDrop,
    ArmNotAtRestingPose,
    EnableFailed,
    DisableInProgress,
    FaultLatched,
    EStopActive,
    BusyOrTransition,
    DriverBusy,
    Unsupported,
    Other,
}

/// Live owner decision captured at the tap edge for comparator join.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LiveDecisionSummary {
    /// True when this record carries a live decision checkpoint to compare against reducer output.
    pub comparable: bool,
    pub live_intent: TorqueIntent,
    pub live_is_torqued: bool,
    pub live_stopped: bool,
    pub live_hold_mask: ChannelMask,
    /// Joints held by live using previously-captured stale targets (`JointHoldStatus::HeldStaleTarget`).
    #[serde(default)]
    pub live_stale_held_mask: ChannelMask,
    pub live_enable_started: bool,
    pub live_disable_kind: Option<DisableKind>,
    pub live_disable_recipients: ChannelMask,
    pub live_refusal: Option<LiveRefusalKind>,
    pub live_motion_allowed: Option<bool>,
    pub live_partial_disable: bool,
    pub live_contention_escalated: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_grasp_setpoint_bits: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_grasp_force_limit_raw: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_quarantine_us: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_sample_accepted: Option<bool>,
}

/// Capability / operation join metadata attached to each `ShadowRecord`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct JoinMeta {
    pub live_op_id: u64,
    pub capability_id: u64,
    pub generation: u64,
    pub group: u8,
    pub device: u8,
    pub recipient_mask: ChannelMask,
    pub unmatched_live_write: bool,
}

/// Explicit coverage gap tags surfaced in diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CoverageGapKind {
    MissingRxTimestamp,
    UnmappableRxTimestamp,
    TimeoutReadbackUnavailable,
    TimeoutReadbackOutOfRange,
    NativeModeAssumed,
    GraspForceCeilingMissing,
    WorkerPanicHookAbsent,
    BusLossDeviceAttribution,
    AmbiguousWriteOutcomeUnavailable,
    MockSyntheticSample,
    /// Live rest-pose gate verdict was not observed (e.g. `None` from safe-hold endpoint or
    /// Feetech's internal dispatch gate).
    RestGateUnobserved,
    /// Enable start had no stored live expiry (terminal start or backend without stored expiry).
    EnableDeadlineUnobserved,
}

/// Explicitly reviewed PR2-only differences (visible in diagnostics, not unexplained mismatches).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReviewedPr2Kind {
    ProtectiveDamping,
    ThermalDerating,
    TimeoutReadbackGate,
    FuPanicBaselineMismatch,
    ProcessExitAlreadyDisabled,
    LiveDriftSettleRebase,
    DriverPreflightVsAwaitRestGate,
    /// Live continued holding a previously-captured joint (`HeldStaleTarget`) while its feedback
    /// briefly aged beyond `max_capture_age_us`, verified against reducer `had_valid_capture`.
    LiveHeldStaleTarget,
}

/// Primary divergence taxonomy from `reducer-pr1-shadow-spec.md`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DivergenceCategory {
    ExtraAction,
    MissingAction,
    AuthorityRecipientMismatch,
    CausalTimingOrder,
    OutcomeRefusalMismatch,
    InvariantViolation,
    CoverageGap,
    ReviewedPr2Only,
}

/// Discriminant for SPSC records sent to the off-thread comparator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ShadowRecordKind {
    Step,
    JointZeroRecalibrated,
    CoverageGapOnly,
}

/// Compact fixed-size `Copy` record pushed over the preallocated SPSC ring (`rtrb`).
#[derive(Debug, Clone, Copy)]
pub struct ShadowRecord {
    pub seq: u64,
    pub owner: ShadowOwner,
    pub release_id: u64,
    pub now_us: u64,
    pub kind: ShadowRecordKind,
    pub event: Option<Event>,
    pub rt_actions: ActionSummary,
    /// Predicted hold mask from the most recent `Release` step, carried separately from
    /// `rt_actions` so `LockContended` replay comparisons never see a mutated action summary.
    pub predicted_hold_mask: ChannelMask,
    pub live: LiveDecisionSummary,
    pub join: JoinMeta,
    pub post_drive_state: DriveState,
    pub post_intent: TorqueIntent,
    pub coverage_gap: Option<CoverageGapKind>,
    pub reviewed_pr2: Option<ReviewedPr2Kind>,
    /// Verdict provenance: always `false` in PR4a (reserved for PR4b authority gating).
    pub enforced: bool,
    /// Dispatch/enable attempt identifier correlated with dispatch evidence (`0` when N/A).
    pub dispatch_attempt_id: u64,
    /// Whether dispatch evidence on this record is per-axis or batch-attributed.
    pub dispatch_attribution: super::shadow_dispatch::DispatchAttribution,
}

/// Test-only fault injection hook (never exposed on HTTP/WS/CLI/env/profile JSON).
#[doc(hidden)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ShadowFaultInjection {
    #[default]
    None,
    /// Inject a spurious disable command into RT `ActionSummary` on the next step.
    InjectSpuriousDisable { recipients: ChannelMask },
    /// Suppress predicted holds on the next release comparison.
    SuppressHolds,
    /// Flip refusal to `TorqueOffWouldDrop` on the next comparable decision.
    InjectRefusal(RefusalCode),
    /// Corrupt recipient mask on the next disable command.
    CorruptDisableRecipients(ChannelMask),
    /// Inject a wrong live quarantine duration (µs) on the next `SerialTimeout` comparison.
    InjectWrongLiveQuarantineUs(u64),
    /// Mark the next invalid `CausalSample` as erroneously accepted by live.
    InjectLiveAcceptedInvalidSample,
}

// =========================================================================
// Unified Ordered Input FIFO (`pending_inputs`) & Inline `ShadowRuntime`
// =========================================================================

/// One ordered input item captured at its exact live edge (`driver` or `owner`) and reduced
/// strictly at the outer post-write boundary.
#[derive(Debug, Clone, Copy)]
pub struct ShadowInput {
    pub seq: u64,
    pub edge_instant: Instant,
    pub order_rank: u8,
    pub order_seq: u64,
    pub kind: ShadowInputKind,
    pub attribution: super::shadow_dispatch::DispatchAttribution,
    pub(super) captured_release: u64,
}

#[derive(Debug, Clone, Copy)]
pub enum ShadowInputKind {
    DriverObs(ShadowDriverObs),
    Release {
        release_seq: u64,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    TransitionWake {
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    EnableStart {
        live_op_id: u64,
        enable_deadline_at: Option<Instant>,
        live_refusal: Option<LiveRefusalKind>,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    EnableCancelledPreTx {
        live_op_id: u64,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    HandshakeResult {
        live_op_id: u64,
        confirmed_mask: ChannelMask,
        outcome: HandshakeOutcome,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    DisableRequest {
        live_op_id: u64,
        explicit_release_authorized: bool,
        live_refusal: Option<LiveRefusalKind>,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    Stop {
        kind: StopKind,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    FaultClear {
        live_refusal: Option<LiveRefusalKind>,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    Thermal {
        channel: u8,
        temperature_c: f32,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    BusLoss {
        device: u8,
        multi_device_gap: bool,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    MotionCommand {
        channels: ChannelMask,
        live_allowed: bool,
        live_refusal: Option<LiveRefusalKind>,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    GraspStateUpdate {
        channel: u8,
        setpoint_rad: f32,
        force_limit_raw: Option<u16>,
        live_sent_accepted: bool,
    },
    MitOwnershipChange {
        channels: ChannelMask,
        target_mode: ControlMode,
        device_wide: bool,
    },
    ProcessExit {
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    Panic {
        tier: PanicTier,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    LiveHoldCheckpoint {
        hold_mask: ChannelMask,
        stale_held_mask: ChannelMask,
        contended: bool,
        escalated: bool,
        live_intent: TorqueIntent,
        live_is_torqued: bool,
        live_stopped: bool,
    },
    ParkLifecycle {
        live_op_id: u64,
        admitted: bool,
        settled_ok: Option<bool>,
    },
    JointZeroRecalibrated,
    CoverageGap {
        gap: CoverageGapKind,
    },
    AxisFenceUpdate {
        device: u8,
        inhibit_mask: ChannelMask,
        isolated_mask: ChannelMask,
    },
    RestEnvelopeUpdate {
        verdict: super::pr3_model::RestEnvelopeVerdict,
    },
    ProcessExitDeferred {
        deadline_us: u64,
    },
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct EnableBinding {
    pub(super) active: bool,
    pub(super) live_op_id: u64,
    attempt_id: u64,
    generation: u64,
    channels: ChannelMask,
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct DisableBinding {
    pub(super) active: bool,
    pub(super) live_op_id: u64,
    tx_id: u64,
    dispatch_id: u64,
    generation: u64,
    kind: Option<DisableKind>,
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct ParkBinding {
    pub(super) active: bool,
    is_tier1_panic: bool,
    pub(super) park_id: Option<u64>,
    generation: u64,
}

/// Zero-cost wrapper making `rtrb::Producer<T>` `Sync` by exposing ONLY `&mut self` access.
///
/// SAFETY: `Producer<T>` is `Send` (for `T: Send`) and is never accessed through `&self`
/// (shared references cannot call any method or touch the inner `Cell`), so sharing
/// `&ExclusiveProducer<T>` across threads cannot introduce data races.
struct ExclusiveProducer<T>(Producer<T>);

// SAFETY: `ExclusiveProducer<T>` provides no `&self` access to the inner `Producer<T>`,
// and all mutation requires `&mut self` (exclusive ownership).
unsafe impl<T: Send> Sync for ExclusiveProducer<T> {}

impl<T> ExclusiveProducer<T> {
    #[inline]
    fn new(tx: Producer<T>) -> Self {
        Self(tx)
    }

    #[inline]
    fn push(&mut self, value: T) -> Result<(), PushError<T>> {
        self.0.push(value)
    }
}

/// Heap-backed producer state bundled behind a single `Option<Box<_>>` so:
/// 1. Disabled runtimes allocate ZERO bytes of reducer state, FIFO, scratch, or SPSC ring.
/// 2. On RT control-thread teardown or unwind, `ShadowRuntime::drop` retires this box
///    lock-free into `ShadowHubCore::retired_head` (0 allocs, 0 frees, 0 locks on RT) so
///    off-thread reclamation frees it outside `armd-control`.
#[derive(Debug, Clone, Copy)]
pub(super) struct RetiredTailMeta {
    owner: ShadowOwner,
    vendor: VendorKind,
    clock_origin: Instant,
    clock_last_now_us: u64,
    pub(super) next_input_seq: u64,
    next_order_seq: u64,
    next_live_op_id: u64,
    last_release_hold_mask: ChannelMask,
    enable_binding: EnableBinding,
    disable_binding: DisableBinding,
    park_binding: ParkBinding,
    pending_head: usize,
    pending_len: usize,
    unresolved_losses: super::shadow_backlog::UnresolvedLossQueue,
    driver_staging_undrained: u64,
    driver_staging_dropped: u64,
}

pub(super) struct ShadowRuntimeInner {
    state: Box<TorqueState>,
    pub(super) pending_inputs: Box<[Option<ShadowInput>]>,
    driver_scratch: Box<[Option<ShadowDriverObs>]>,
    pub(super) tap_buf: super::shadow_tap::ReleaseTapBuffer,
    pub(super) backlog_ages: super::shadow_backlog::BacklogAgeTrackers,
    ring_tx: ExclusiveProducer<ShadowRecord>,
    retired_tail: Option<RetiredTailMeta>,
    next_retired: *mut ShadowRuntimeInner,
}

// SAFETY: `ShadowRuntimeInner` is uniquely owned by `ShadowRuntime` (access requires `&mut self`
// on `ExclusiveProducer`), and `next_retired` is only written while uniquely owned or popped
// exclusively by off-thread reclamation.
unsafe impl Send for ShadowRuntimeInner {}
unsafe impl Sync for ShadowRuntimeInner {}

/// Inline shadow runtime owned by `SupervisorInner` (one per active owner).
///
/// Zero heap allocations and zero locks after initialization, and zero frees on RT teardown.
pub struct ShadowRuntime {
    enabled: bool,
    owner: ShadowOwner,
    vendor: VendorKind,
    clock: ShadowClock,
    pub(super) next_input_seq: u64,
    pub(super) next_order_seq: u64,
    next_live_op_id: u64,
    last_release_hold_mask: ChannelMask,
    pub(super) enable_binding: EnableBinding,
    pub(super) disable_binding: DisableBinding,
    pub(super) park_binding: ParkBinding,
    pub(super) pending_head: usize,
    pub(super) pending_len: usize,
    pub(super) backlog: super::shadow_backlog::ShadowBacklogState,
    pub(super) inner: Option<Box<ShadowRuntimeInner>>,
    pub(super) overflow: Arc<ShadowOverflowAtomics>,
    /// Retained handle to the paired off-thread hub (used by direct `SupervisorInner` tests and
    /// cloned into `ArmSupervisor` at startup; never locked on RT!).
    hub: Option<Arc<TorqueShadowHub>>,
    /// MIT ownership mask cleared during a timed panic disable; emitted strictly after outcome seal.
    deferred_mit_off_mask: ChannelMask,
    /// Compact lock-free tap deduplication state (observed safety fault bits & last grasp update).
    tap_tracker: ShadowTapTracker,
    #[doc(hidden)]
    injected_fault: ShadowFaultInjection,
}

impl Drop for ShadowRuntime {
    fn drop(&mut self) {
        self.finish_pending_insertion();
        if let Some(mut boxed) = self.inner.take() {
            let driver_staging_undrained =
                self.overflow.staging_live_undrained.swap(0, Ordering::AcqRel);
            let driver_staging_dropped =
                self.overflow.staging_live_dropped.swap(0, Ordering::AcqRel);
            if self.pending_len > 0
                || self.has_unresolved_loss()
                || boxed.tap_buf.has_pending_or_dropped()
                || driver_staging_undrained > 0
                || driver_staging_dropped > 0
            {
                boxed.retired_tail = Some(RetiredTailMeta {
                    owner: self.owner,
                    vendor: self.vendor,
                    clock_origin: self.clock.origin,
                    clock_last_now_us: self.clock.last_now_us,
                    next_input_seq: self.next_input_seq,
                    next_order_seq: self.next_order_seq,
                    next_live_op_id: self.next_live_op_id,
                    last_release_hold_mask: self.last_release_hold_mask,
                    enable_binding: self.enable_binding,
                    disable_binding: self.disable_binding,
                    park_binding: self.park_binding,
                    pending_head: self.pending_head,
                    pending_len: self.pending_len,
                    unresolved_losses: self.backlog.unresolved_losses,
                    driver_staging_undrained,
                    driver_staging_dropped,
                });
            }
            if let Some(ref hub) = self.hub {
                hub.retire_runtime_inner(boxed);
            }
        }
    }
}

impl ShadowRuntime {
    /// Disabled runtime with zero reducer/ring/buffer allocation (`torque_shadow_enabled = false` or `detached_shell`).
    pub fn disabled(_cfg: &ArmConfig) -> Self {
        Self {
            enabled: false,
            owner: ShadowOwner::Legacy,
            vendor: VendorKind::Damiao,
            clock: ShadowClock::new(None),
            next_input_seq: 1,
            next_order_seq: 1,
            next_live_op_id: 1,
            last_release_hold_mask: ChannelMask::EMPTY,
            enable_binding: EnableBinding::default(),
            disable_binding: DisableBinding::default(),
            park_binding: ParkBinding::default(),
            pending_head: 0,
            pending_len: 0,
            backlog: super::shadow_backlog::ShadowBacklogState::default(),
            inner: None,
            overflow: Arc::new(ShadowOverflowAtomics::new()),
            hub: None,
            deferred_mit_off_mask: ChannelMask::EMPTY,
            tap_tracker: ShadowTapTracker::default(),
            injected_fault: ShadowFaultInjection::None,
        }
    }

    fn new_disabled_pair(vendor: VendorKind, driver_clock: Option<Arc<dyn DriverClock>>) -> (Self, Arc<TorqueShadowHub>) {
        let overflow = Arc::new(ShadowOverflowAtomics::new());
        let hub = Arc::new(TorqueShadowHub::disabled(Arc::clone(&overflow)));
        let rt = Self {
            enabled: false, owner: ShadowOwner::Legacy, vendor, clock: ShadowClock::new(driver_clock),
            next_input_seq: 1, next_order_seq: 1, next_live_op_id: 1, last_release_hold_mask: ChannelMask::EMPTY,
            enable_binding: EnableBinding::default(), disable_binding: DisableBinding::default(),
            park_binding: ParkBinding::default(), pending_head: 0, pending_len: 0,
            backlog: super::shadow_backlog::ShadowBacklogState::default(), inner: None,
            overflow, hub: Some(Arc::clone(&hub)), deferred_mit_off_mask: ChannelMask::EMPTY,
            tap_tracker: ShadowTapTracker::default(), injected_fault: ShadowFaultInjection::None,
        };
        (rt, hub)
    }

    /// Construct a new inline `ShadowRuntime` and its paired [`TorqueShadowHub`].
    /// When `enabled == false`, skips `TorqueState`, `rtrb::RingBuffer`, and FIFO allocation completely.
    pub fn new_with_hub(
        cfg: &ArmConfig,
        enabled: bool,
        vendor: VendorKind,
        has_driver: bool,
        driver_clock: Option<Arc<dyn DriverClock>>,
    ) -> (Self, Arc<TorqueShadowHub>) {
        if !enabled {
            return Self::new_disabled_pair(vendor, driver_clock);
        }
        let tc = torque_config_from_arm_config(cfg, vendor, has_driver);
        let stop_settle_max_us = super::shadow_parity::compute_stop_settle_max_us(cfg);
        Self::from_torque_config_with_settle_bound(tc, true, vendor, driver_clock, stop_settle_max_us)
    }

    /// Construct from an explicit [`TorqueConfig`] (also used for synthetic grouped-hand tests).
    pub fn from_torque_config(
        tc: TorqueConfig,
        enabled: bool,
        vendor: VendorKind,
        driver_clock: Option<Arc<dyn DriverClock>>,
    ) -> (Self, Arc<TorqueShadowHub>) {
        Self::from_torque_config_with_settle_bound(
            tc, enabled, vendor, driver_clock, super::shadow_parity::STOP_SETTLE_FALLBACK_US,
        )
    }

    fn from_torque_config_with_settle_bound(
        tc: TorqueConfig,
        enabled: bool,
        vendor: VendorKind,
        driver_clock: Option<Arc<dyn DriverClock>>,
        stop_settle_max_us: u64,
    ) -> (Self, Arc<TorqueShadowHub>) {
        if !enabled {
            return Self::new_disabled_pair(vendor, driver_clock);
        }
        let overflow = Arc::new(ShadowOverflowAtomics::new());

        let mut state = Box::new(TorqueState::new(tc).expect("valid TorqueConfig"));
        let has_mode_rb = has_causal_mode_readback(vendor);
        if !has_mode_rb {
            seed_state_native_modes(&mut state);
        }
        let clock = ShadowClock::new(driver_clock.clone());
        let (tx, rx) = RingBuffer::<ShadowRecord>::new(SHADOW_RING_CAPACITY);
        let consumer_state = state.clone();
        let hub = Arc::new(TorqueShadowHub::enabled(
            rx, consumer_state, Arc::clone(&overflow), ShadowOwner::Legacy, clock.origin, driver_clock, stop_settle_max_us,
        ));
        let inner = Box::new(ShadowRuntimeInner {
            state,
            pending_inputs: vec![None; OWNER_PENDING_INPUTS_CAP].into_boxed_slice(),
            driver_scratch: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
            tap_buf: super::shadow_tap::ReleaseTapBuffer::new(),
            backlog_ages: super::shadow_backlog::BacklogAgeTrackers::default(),
            ring_tx: ExclusiveProducer::new(tx),
            retired_tail: None,
            next_retired: std::ptr::null_mut(),
        });
        let rt = Self {
            enabled: true,
            owner: ShadowOwner::Legacy,
            vendor,
            clock,
            next_input_seq: 1,
            next_order_seq: 1,
            next_live_op_id: 1,
            last_release_hold_mask: ChannelMask::EMPTY,
            enable_binding: EnableBinding::default(),
            disable_binding: DisableBinding::default(),
            park_binding: ParkBinding::default(),
            pending_head: 0,
            pending_len: 0,
            backlog: super::shadow_backlog::ShadowBacklogState::default(),
            inner: Some(inner),
            overflow,
            hub: Some(Arc::clone(&hub)),
            deferred_mit_off_mask: ChannelMask::EMPTY,
            tap_tracker: ShadowTapTracker::default(),
            injected_fault: ShadowFaultInjection::None,
        };
        (rt, hub)
    }

    #[inline]
    pub fn tap_tracker(&self) -> &ShadowTapTracker {
        &self.tap_tracker
    }

    #[inline]
    pub fn tap_tracker_mut(&mut self) -> &mut ShadowTapTracker {
        &mut self.tap_tracker
    }

    /// Record MIT channels cleared inside a timed panic disable without sampling the clock or
    /// enqueueing until after the live panic deadline observer seals the outcome.
    #[inline]
    pub fn note_deferred_mit_off(&mut self, mask: ChannelMask) {
        self.deferred_mit_off_mask = ChannelMask(self.deferred_mit_off_mask.raw() | mask.raw());
    }

    /// Consume and clear any deferred MIT-off mask recorded during a timed panic disable.
    #[inline]
    pub fn take_deferred_mit_off(&mut self) -> ChannelMask {
        let m = self.deferred_mit_off_mask;
        self.deferred_mit_off_mask = ChannelMask::EMPTY;
        m
    }
}

/// Live supervisor state snapshot synchronized into both inline and off-thread `TorqueState`
/// when mounting or remounting a driver (`reinit_for_driver_synced`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LiveBootSync {
    pub live_is_torqued: bool,
    pub live_stopped: bool,
    pub estop_latched: bool,
    pub has_fault: bool,
    pub failed_hold: bool,
}

impl ShadowRuntime {
    /// Re-initialize inline `TorqueState`, clock, and consumer mirror when a driver is mounted.
    ///
    /// Preserves session-wide overflow latches (`first_*_loss_seq`, `interval_unverifiable`),
    /// monotonic sequence numbers, divergence counters, and `TorqueShadowHub` identity across
    /// driver remounts. Bypasses all allocation when disabled.
    pub fn reinit_for_driver(
        &mut self,
        cfg: &ArmConfig,
        vendor: VendorKind,
        driver_clock: Option<Arc<dyn DriverClock>>,
    ) {
        self.reinit_for_driver_synced(cfg, vendor, driver_clock, LiveBootSync::default());
    }

    /// Re-initialize inline `TorqueState`, clock, and consumer mirror when a driver is mounted or
    /// remounted, seeding the initial group state from `sync` so boot/remount starts in sync with
    /// the live supervisor (cold boot => `SwitchOnDisabled/Off`; remount while armed/stopped/faulted
    /// => matching state).
    pub fn reinit_for_driver_synced(
        &mut self,
        cfg: &ArmConfig,
        vendor: VendorKind,
        driver_clock: Option<Arc<dyn DriverClock>>,
        sync: LiveBootSync,
    ) {
        // Flush any queued old-driver FIFO inputs in the PREVIOUS driver's clock domain before
        // installing the new driver clock and reinitializing the state mirrors.
        self.flush_deferred_steps();
        self.vendor = vendor;
        let consumer_clock = driver_clock.clone();
        self.clock = ShadowClock::new(driver_clock);
        if !self.is_enabled() {
            return;
        }
        // Flush any already-queued pre-remount records cleanly before switching driver topology.
        self.flush_deferred_steps();
        if let Some(ref hub) = self.hub {
            hub.drain_now();
        }
        let tc = torque_config_from_arm_config(cfg, vendor, true);
        let mut new_state = Box::new(TorqueState::new(tc).expect("valid derived TorqueConfig"));
        let has_mode_rb = has_causal_mode_readback(vendor);
        if !has_mode_rb {
            seed_state_native_modes(&mut new_state);
        }
        let _ = step(
            &mut new_state,
            Event::BootSync {
                sync: super::pr3_model::BootSyncParams {
                    group: 0,
                    live_is_torqued: sync.live_is_torqued,
                    live_stopped: sync.live_stopped,
                    estop_latched: sync.estop_latched,
                    has_fault: sync.has_fault,
                    failed_hold: sync.failed_hold,
                },
                now_us: 0,
            },
        );
        self.pending_head = 0;
        self.pending_len = 0;
        self.backlog.reset_for_remount();
        self.enable_binding = EnableBinding::default();
        self.disable_binding = DisableBinding::default();
        self.park_binding = ParkBinding::default();
        self.last_release_hold_mask = ChannelMask::EMPTY;

        let (tx, rx) = RingBuffer::<ShadowRecord>::new(SHADOW_RING_CAPACITY);
        let consumer_state = new_state.clone();
        if let Some(ref mut inner) = self.inner {
            *inner.state = *new_state;
            for slot in inner.pending_inputs.iter_mut() {
                *slot = None;
            }
            inner.tap_buf.reset_driver_cursors();
            inner.backlog_ages.clear();
            inner.ring_tx = ExclusiveProducer::new(tx);
        } else {
            self.inner = Some(Box::new(ShadowRuntimeInner {
                state: new_state,
                pending_inputs: vec![None; OWNER_PENDING_INPUTS_CAP].into_boxed_slice(),
                driver_scratch: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
                tap_buf: super::shadow_tap::ReleaseTapBuffer::new(),
                backlog_ages: super::shadow_backlog::BacklogAgeTrackers::default(),
                ring_tx: ExclusiveProducer::new(tx),
                retired_tail: None,
                next_retired: std::ptr::null_mut(),
            }));
        }
        // Preserve `next_input_seq` and all session overflow watermarks/counters across remount!
        if let Some(ref hub) = self.hub {
            hub.reinit_consumer_preserving_session(
                rx, consumer_state, self.next_input_seq, self.clock.origin, consumer_clock,
            );
        }
    }

    /// Record staging loss when a driver guard could not drain normally (e.g. panic unwind or
    /// abandoned timed-out driver call), latching session `interval_unverifiable` immediately.
    #[inline]
    pub fn record_external_staging_loss(&mut self, dropped: u64) {
        if !self.is_enabled() || dropped == 0 {
            return;
        }
        let first_lost = self.alloc_seq();
        self.next_input_seq = self
            .next_input_seq
            .saturating_add(dropped.saturating_sub(1));
        self.overflow
            .last_allocated_seq
            .fetch_max(self.next_input_seq.saturating_sub(1), Ordering::Release);
        self.overflow.record_staging_loss(first_lost, dropped);
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.enabled && !self.backlog.session_discarded
    }

    #[inline]
    pub fn owner(&self) -> ShadowOwner {
        self.owner
    }

    /// Update active owner tag lock-free across handoff or rollback WITHOUT resetting state,
    /// sequence, or loss latches, and WITHOUT touching any comparator or disk I/O lock.
    pub fn set_owner(&mut self, owner: ShadowOwner) {
        self.owner = owner;
        if let Some(ref hub) = self.hub {
            hub.set_owner(owner);
        }
    }

    #[inline]
    pub fn hub(&self) -> Option<&Arc<TorqueShadowHub>> {
        self.hub.as_ref()
    }

    #[inline]
    pub fn overflow_atomics(&self) -> &Arc<ShadowOverflowAtomics> {
        &self.overflow
    }

    #[inline]
    pub fn state(&self) -> Option<&TorqueState> {
        self.inner.as_deref().map(|i| i.state.as_ref())
    }

    #[inline]
    pub fn alloc_live_op_id(&mut self) -> u64 {
        let id = self.next_live_op_id;
        self.next_live_op_id = self.next_live_op_id.wrapping_add(1).max(1);
        id
    }

    /// Test-only fault injection setter (never exposed via HTTP/WS/CLI/env/profile JSON).
    #[doc(hidden)]
    pub fn set_injected_fault(&mut self, fault: ShadowFaultInjection) {
        self.injected_fault = fault;
    }

    #[inline]
    pub(super) fn alloc_seq(&mut self) -> u64 {
        let s = self.next_input_seq;
        self.next_input_seq = self.next_input_seq.saturating_add(1);
        self.overflow.last_allocated_seq.fetch_max(s, Ordering::Release);
        s
    }

    #[inline]
    pub fn enqueue(&mut self, kind: ShadowInputKind) {
        if !self.is_enabled() {
            return;
        }
        let edge_instant = self.clock.now_instant();
        self.enqueue_at(edge_instant, kind);
    }

    #[inline]
    pub fn enqueue_at(&mut self, edge_instant: Instant, kind: ShadowInputKind) {
        if !self.is_enabled() {
            return;
        }
        if matches!(kind, ShadowInputKind::EnableStart { .. } | ShadowInputKind::EnableCancelledPreTx { .. }) {
            if let Some(ref mut inner) = self.inner { inner.tap_buf.reset_enable_dispatch_tracking(); }
        }
        let order_seq = self.alloc_order_seq();
        self.insert_ordered_input(edge_instant, super::shadow_tap::ORDER_RANK_NORMAL, order_seq, kind);
    }

    /// Copy an already-computed `Option<RestPoseGateStatus>` into shadow by value (0 clock reads).
    #[inline]
    pub fn observe_rest_pose_gate(&mut self, at: Instant, status: Option<crate::driver::RestPoseGateStatus>) {
        if !self.is_enabled() {
            return;
        }
        self.enqueue_at(at, ShadowInputKind::RestEnvelopeUpdate { verdict: super::pr3_model::RestEnvelopeVerdict::from_rest_pose_gate(status) });
    }

    /// Copy staged observations out of a driver into `pending_inputs` in arrival order.
    #[inline]
    pub fn drain_driver_staging_into_fifo(
        &mut self,
        drain_fn: impl FnOnce(&mut [Option<ShadowDriverObs>]) -> ShadowStagingDrain,
    ) {
        if !self.is_enabled() { return; }
        let mut writes = 0usize;
        self.drain_driver_staging_into_fifo_inner(drain_fn, super::shadow_dispatch::DispatchAttribution::PerAxis, true, &mut writes);
    }

    #[inline]
    pub fn drain_from_driver(&mut self, drv: &mut dyn crate::driver::ArmDriver) {
        let _ = self.drain_from_driver_counting_writes(drv);
    }

    #[inline]
    pub(super) fn drain_from_driver_counting_writes(&mut self, drv: &mut dyn crate::driver::ArmDriver) -> usize {
        if !self.is_enabled() { return 0; }
        let attr = drv.shadow().enable_dispatch_attribution();
        let stages_own = drv.shadow().stages_own_write_results();
        let mut writes = 0usize;
        self.drain_driver_staging_into_fifo_inner(|buf| drv.shadow_mut().drain_shadow_observations(buf), attr, stages_own, &mut writes);
        writes
    }

    #[inline]
    pub(super) fn record_external_staging_loss_at(&mut self, dropped: u64, boundary: super::shadow_staging::LossBoundary) {
        if !self.is_enabled() || dropped == 0 { return; }
        if self.has_pending_insertion() { self.finish_pending_insertion(); }
        let first_lost = self.alloc_seq();
        self.next_input_seq = self.next_input_seq.saturating_add(dropped.saturating_sub(1));
        self.overflow.last_allocated_seq.fetch_max(self.next_input_seq.saturating_sub(1), Ordering::Release);
        let cutoff = self.inner.as_ref().map_or(first_lost, |inner| {
            super::shadow_staging::loss_cutoff_seq(&inner.pending_inputs, self.pending_head, self.pending_len, boundary, first_lost)
        });
        self.overflow.record_staging_loss(cutoff, dropped);
    }

    #[inline]
    fn drain_driver_staging_into_fifo_inner(
        &mut self,
        drain_fn: impl FnOnce(&mut [Option<ShadowDriverObs>]) -> ShadowStagingDrain,
        write_attr: super::shadow_dispatch::DispatchAttribution,
        stages_own_writes: bool,
        write_count: &mut usize,
    ) {
        self.finish_pending_insertion();
        let Some(ref mut inner) = self.inner else { return; };
        let _probe_drain_t0 = crate::rt_core::probe::phase_start!();
        self.overflow.reset_drain_loss_boundary();
        let drain = drain_fn(&mut inner.driver_scratch);
        let count = drain.copied;
        let driver_dropped = drain.dropped;
        let mut max_kept_key: Option<(Instant, u8, u64)> = None;
        for i in 0..count {
            let obs = self.inner.as_mut().and_then(|inner| inner.driver_scratch[i].take());
            if let Some(obs) = obs {
                debug_assert!(stages_own_writes || !matches!(obs, ShadowDriverObs::WriteResult { kind: WriteKind::Enable, .. }), "non-staging driver must not stage WriteKind::Enable");
                let is_write = matches!(obs, ShadowDriverObs::WriteResult { .. });
                if is_write { *write_count += 1; }
                let edge_ts = driver_obs_edge_instant(&obs);
                let order_seq = self.alloc_order_seq();
                let key = (edge_ts, super::shadow_tap::ORDER_RANK_NORMAL, order_seq);
                max_kept_key = Some(max_kept_key.map_or(key, |prev| prev.max(key)));
                let attr = if is_write { write_attr } else { super::shadow_dispatch::DispatchAttribution::PerAxis };
                self.insert_ordered_input_attributed(edge_ts, super::shadow_tap::ORDER_RANK_NORMAL, order_seq, ShadowInputKind::DriverObs(obs), attr);
            }
        }
        let ov_boundary = self.overflow.take_drain_loss_boundary();
        crate::rt_core::probe::mark!(staging_drain, _probe_drain_t0, count);
        if drain.remaining == 0 && driver_dropped > 0 {
            let boundary = ov_boundary.unwrap_or_else(|| max_kept_key.map_or(super::shadow_staging::LossBoundary::AtFallbackSeq, super::shadow_staging::LossBoundary::AfterKey));
            self.record_external_staging_loss_at(driver_dropped, boundary);
        }
    }

    #[inline]
    pub fn pending_len(&self) -> usize {
        self.pending_len + self.inner.as_ref().map_or(0, |i| i.tap_buf.len())
    }

    #[inline]
    pub fn has_pending_steps(&self) -> bool {
        self.is_enabled() && (self.pending_len > 0 || self.has_pending_insertion() || self.has_unresolved_loss() || self.inner.as_ref().is_some_and(|i| i.tap_buf.has_pending_or_dropped()))
    }

    pub fn flush_deferred_steps_bounded(
        &mut self,
        max_inputs: usize,
        stop_at: Option<Instant>,
        mut now_fn: impl FnMut() -> Instant,
    ) -> usize {
        if !self.is_enabled() || max_inputs == 0 || self.inner.is_none() || self.has_pending_insertion() {
            return 0;
        }
        let has_tap = self.inner.as_ref().is_some_and(|i| i.tap_buf.has_pending_or_dropped());
        if has_tap {
            if stop_at.is_some_and(|dl| now_fn() > dl) {
                return 0;
            }
            self.commit_release_tap_buffer();
        }
        if self.pending_len == 0 || !self.can_reduce_pending(None) {
            return 0;
        }
        let mut processed = 0usize;
        crate::rt_core::probe::mark!(reducer_begin);
        while processed < max_inputs && self.pending_len > 0 {
            if stop_at.is_some_and(|dl| now_fn() > dl) {
                break;
            }
            let cur = self.backlog.current_release_epoch;
            let input = self.inner.as_mut().and_then(|inner| {
                let cap = inner.pending_inputs.len();
                let item = inner.pending_inputs[self.pending_head].take();
                self.pending_head = (self.pending_head + 1) % cap;
                self.pending_len -= 1;
                if let Some(ref it) = item {
                    inner.backlog_ages.pending.remove_at(it.captured_release, cur);
                }
                item
            });
            if let Some(input) = input {
                let _probe_item_t0 = crate::rt_core::probe::phase_start!();
                self.process_one_input(input);
                crate::rt_core::probe::mark!(reducer_item_done, _probe_item_t0);
                processed += 1;
            }
        }
        crate::rt_core::probe::mark!(reducer_end, processed);
        processed
    }

    /// Unbounded outer post-write flush (legacy owner, handback, teardown, tests).
    pub fn flush_deferred_steps(&mut self) {
        if !self.is_enabled() {
            return;
        }
        self.finish_pending_insertion();
        self.commit_release_tap_buffer();
        self.resolve_all_unresolved_losses();
        let n = self.pending_len;
        if n > 0 {
            self.flush_deferred_steps_bounded(n, None, Instant::now);
        }
    }

    /// Test / synchronous helper: flush pending steps and wake/drain the off-thread hub.
    pub fn flush_and_drain_sync(&mut self) {
        self.flush_deferred_steps();
        if let Some(ref hub) = self.hub {
            hub.drain_now();
        }
    }

    fn push_record(&mut self, rec: ShadowRecord) {
        let Some(ref mut inner) = self.inner else {
            return;
        };
        if let Err(PushError::Full(_)) = inner.ring_tx.push(rec) {
            self.overflow.record_ring_loss(rec.seq);
        }
    }

    #[inline]
    fn state_mut(&mut self) -> &mut TorqueState {
        self.inner
            .as_mut()
            .expect("enabled ShadowRuntime has inner")
            .state
            .as_mut()
    }

    #[inline]
    fn state_ref(&self) -> &TorqueState {
        self.inner
            .as_ref()
            .expect("enabled ShadowRuntime has inner")
            .state
            .as_ref()
    }

    fn apply_fault_injection(&mut self, summary: &mut ActionSummary) {
        match self.injected_fault {
            ShadowFaultInjection::None => {}
            ShadowFaultInjection::InjectSpuriousDisable { recipients } => {
                self.injected_fault = ShadowFaultInjection::None;
                summary.disable_kind = Some(DisableKind::Requested);
                summary.disable_recipients = recipients;
            }
            ShadowFaultInjection::SuppressHolds => {
                self.injected_fault = ShadowFaultInjection::None;
                summary.hold_mask = ChannelMask::EMPTY;
            }
            ShadowFaultInjection::InjectRefusal(code) => {
                self.injected_fault = ShadowFaultInjection::None;
                summary.refusal = Some(code);
            }
            ShadowFaultInjection::CorruptDisableRecipients(mask) => {
                self.injected_fault = ShadowFaultInjection::None;
                if summary.disable_kind.is_some() {
                    summary.disable_recipients = mask;
                }
            }
            ShadowFaultInjection::InjectWrongLiveQuarantineUs(_)
            | ShadowFaultInjection::InjectLiveAcceptedInvalidSample => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_record(
        &mut self,
        seq: u64,
        now_us: u64,
        kind: ShadowRecordKind,
        event: Option<Event>,
        rt_actions: ActionSummary,
        live: LiveDecisionSummary,
        join: JoinMeta,
        coverage_gap: Option<CoverageGapKind>,
        reviewed_pr2: Option<ReviewedPr2Kind>,
    ) {
        self.emit_record_attributed(
            seq,
            now_us,
            kind,
            event,
            rt_actions,
            live,
            join,
            coverage_gap,
            reviewed_pr2,
            super::shadow_dispatch::DispatchAttribution::PerAxis,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_record_attributed(
        &mut self,
        seq: u64,
        now_us: u64,
        kind: ShadowRecordKind,
        event: Option<Event>,
        rt_actions: ActionSummary,
        live: LiveDecisionSummary,
        join: JoinMeta,
        coverage_gap: Option<CoverageGapKind>,
        reviewed_pr2: Option<ReviewedPr2Kind>,
        dispatch_attribution: super::shadow_dispatch::DispatchAttribution,
    ) {
        let st = self.state_ref();
        let dispatch_attempt_id = match event {
            Some(Event::WriteResult(wr)) => wr.dispatch_id,
            Some(Event::EnableStart { .. }) => {
                if rt_actions.enable_attempt_id != 0 {
                    rt_actions.enable_attempt_id
                } else {
                    join.capability_id
                }
            }
            Some(Event::EnableCancelledPreTx { attempt_id, .. })
            | Some(Event::HandshakeResult { attempt_id, .. }) => attempt_id,
            Some(Event::DisableRequest { .. }) => {
                if rt_actions.disable_dispatch_id != 0 {
                    rt_actions.disable_dispatch_id
                } else {
                    join.capability_id
                }
            }
            _ => 0,
        };
        let rec = ShadowRecord {
            seq,
            owner: self.owner,
            release_id: st.current_release_id,
            now_us,
            kind,
            event,
            rt_actions,
            predicted_hold_mask: self.last_release_hold_mask,
            live,
            join,
            post_drive_state: st.groups[0].drive_state,
            post_intent: st.groups[0].torque_intent,
            coverage_gap,
            reviewed_pr2,
            enforced: false,
            dispatch_attempt_id,
            dispatch_attribution,
        };
        self.push_record(rec);
    }

    fn update_bindings_from_actions(
        &mut self,
        actions: &ActionSet,
        live_op_id: u64,
        is_tier1_panic: bool,
    ) {
        if let Some(ecmd) = actions.enables[0] {
            self.enable_binding = EnableBinding {
                active: true,
                live_op_id,
                attempt_id: ecmd.attempt_id,
                generation: ecmd.generation,
                channels: ecmd.channels,
            };
        }
        if self.state_ref().groups[0].drive_state != DriveState::ReadyToSwitchOn
            || self.state_ref().groups[0].enable_tx.is_none()
        {
            self.enable_binding.active = false;
        }
        if let Some(dcmd) = actions.disables[0] {
            self.disable_binding = DisableBinding {
                active: true,
                live_op_id: if self.disable_binding.active && self.disable_binding.tx_id == dcmd.tx_id {
                    self.disable_binding.live_op_id
                } else {
                    live_op_id
                },
                tx_id: dcmd.tx_id,
                dispatch_id: dcmd.dispatch_id,
                generation: dcmd.generation,
                kind: Some(dcmd.kind),
            };
        }
        // Clear disable_binding immediately once no pending wire disable dispatch is unresolved
        // so between-repeat unpredicted writes cannot match a stale dispatch_id.
        if self.state_ref().groups[0].pending_disable_dispatch.is_none() {
            self.disable_binding.active = false;
        }
        if let Some(pcmd) = actions.park_requests[0] {
            self.park_binding = ParkBinding {
                active: true,
                is_tier1_panic,
                park_id: Some(pcmd.park_id),
                generation: pcmd.generation,
            };
        }
    }

    /// Out-of-line step + summary helper so `ActionSet` (~4.5 KB) occupies only a single stack
    /// slot rather than N separate unoptimized match-arm slots inside `process_one_input` and
    /// `process_driver_obs` (keeps debug/RT stack usage bounded to < 8 KB).
    #[inline(never)]
    fn run_step_summarized(
        &mut self,
        event: Event,
        update_bindings: bool,
        live_op_id: u64,
        is_tier1_panic: bool,
        apply_fault: bool,
    ) -> ActionSummary {
        let actions = step(self.state_mut(), event);
        if update_bindings {
            self.update_bindings_from_actions(&actions, live_op_id, is_tier1_panic);
        }
        let mut summary = ActionSummary::from_action_set(&actions);
        if apply_fault {
            self.apply_fault_injection(&mut summary);
        }
        summary
    }

    #[inline(never)]
    pub(super) fn process_one_input(&mut self, input: ShadowInput) {
        let seq = input.seq;

        match input.kind {
            ShadowInputKind::JointZeroRecalibrated => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                apply_joint_zero_recalibration(self.state_mut());
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::JointZeroRecalibrated,
                    None,
                    ActionSummary::default(),
                    LiveDecisionSummary::default(),
                    JoinMeta::default(),
                    None,
                    None,
                );
            }
            ShadowInputKind::CoverageGap { gap } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::CoverageGapOnly,
                    None,
                    ActionSummary::default(),
                    LiveDecisionSummary::default(),
                    JoinMeta::default(),
                    Some(gap),
                    None,
                );
            }
            ShadowInputKind::AxisFenceUpdate {
                device,
                inhibit_mask,
                isolated_mask,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::AxisFenceUpdate {
                    device,
                    inhibit_mask,
                    isolated_mask,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, false, 0, false, false);
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary::default(),
                    JoinMeta { device, ..JoinMeta::default() },
                    None,
                    None,
                );
            }
            ShadowInputKind::RestEnvelopeUpdate { verdict } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::RestEnvelopeUpdate { group: 0, verdict, now_us };
                let rt_actions = self.run_step_summarized(event, true, 0, false, false);
                let gap = (verdict == super::pr3_model::RestEnvelopeVerdict::Unobserved)
                    .then_some(CoverageGapKind::RestGateUnobserved);
                self.emit_record(seq, now_us, ShadowRecordKind::Step, Some(event), rt_actions, LiveDecisionSummary::default(), JoinMeta::default(), gap, None);
            }
            ShadowInputKind::ProcessExitDeferred { deadline_us } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::ProcessExitDeferred {
                    group: 0,
                    deadline_us,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, 0, false, false);
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary::default(),
                    JoinMeta::default(),
                    None,
                    None,
                );
            }
            ShadowInputKind::DriverObs(obs) => self.process_driver_obs(seq, obs, input.attribution),
            ShadowInputKind::Release {
                release_seq: _,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::Release { now_us };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                self.last_release_hold_mask = rt_actions.hold_mask;
                let reviewed_pr2 = if !rt_actions.damp_mask.is_empty() {
                    Some(ReviewedPr2Kind::ProtectiveDamping)
                } else {
                    None
                };
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: false, // Holds are compared at LiveHoldCheckpoint after Step 5
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    reviewed_pr2,
                );
            }
            ShadowInputKind::TransitionWake {
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::TransitionWake { now_us };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: false,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        capability_id: self.disable_binding.dispatch_id,
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::EnableStart {
                live_op_id,
                enable_deadline_at,
                live_refusal,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let enable_deadline_us = enable_deadline_at.map(|dl| self.clock.instant_to_us(dl));
                let event = Event::EnableStart { group: 0, now_us, enable_deadline_us };
                let rt_actions = self.run_step_summarized(event, true, live_op_id, false, true);
                let reviewed_pr2 = (rt_actions.refusal == Some(RefusalCode::TimeoutMismatch))
                    .then_some(ReviewedPr2Kind::TimeoutReadbackGate);
                let gap = (enable_deadline_us.is_none() && live_refusal.is_none())
                    .then_some(CoverageGapKind::EnableDeadlineUnobserved);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_enable_started: live_refusal.is_none(),
                        live_refusal,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        live_op_id,
                        capability_id: self.enable_binding.attempt_id,
                        generation: gen,
                        recipient_mask: self.enable_binding.channels,
                        ..JoinMeta::default()
                    },
                    gap,
                    reviewed_pr2,
                );
            }
            ShadowInputKind::EnableCancelledPreTx {
                live_op_id,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let attempt_id = if self.enable_binding.active
                    && (live_op_id == 0 || self.enable_binding.live_op_id == live_op_id)
                {
                    self.enable_binding.attempt_id
                } else {
                    0
                };
                let event = Event::EnableCancelledPreTx {
                    group: 0,
                    attempt_id,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, live_op_id, false, false);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: false,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        live_op_id,
                        capability_id: attempt_id,
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::HandshakeResult {
                live_op_id,
                confirmed_mask,
                outcome,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                // Bind strictly by `live_op_id` whenever non-zero so a stale result cannot attach
                // to a newer enable attempt.
                let attempt_id = if self.enable_binding.active
                    && ((live_op_id != 0 && self.enable_binding.live_op_id == live_op_id)
                        || (live_op_id == 0 && self.enable_binding.live_op_id == 0))
                {
                    self.enable_binding.attempt_id
                } else {
                    0
                };
                let event = Event::HandshakeResult {
                    group: 0,
                    attempt_id,
                    now_us,
                    confirmed_mask,
                    outcome,
                };
                let rt_actions = self.run_step_summarized(event, true, live_op_id, false, true);
                let live_refusal = match outcome {
                    HandshakeOutcome::Failed | HandshakeOutcome::FaultReported { .. } => {
                        Some(LiveRefusalKind::EnableFailed)
                    }
                    HandshakeOutcome::Pending | HandshakeOutcome::Confirmed => None,
                };
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: !matches!(outcome, HandshakeOutcome::Pending),
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_refusal,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        live_op_id,
                        capability_id: attempt_id,
                        generation: gen,
                        recipient_mask: confirmed_mask,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::DisableRequest {
                live_op_id,
                explicit_release_authorized,
                live_refusal,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::DisableRequest {
                    group: 0,
                    now_us,
                    explicit_release_authorized,
                    recipient_mask_override: None,
                };
                let rt_actions = self.run_step_summarized(event, true, live_op_id, false, true);
                // Exact PR2 reviewed exception: ONLY live rest-pose preflight refusals
                // (`TorqueOffWouldDrop` / `ArmNotAtRestingPose`) differ from reducer `AwaitRestGate`.
                // Unrelated refusals like `DriverBusy` or `BusyOrTransition` MUST NOT be masked!
                let reviewed_pr2 = if matches!(
                    live_refusal,
                    Some(LiveRefusalKind::TorqueOffWouldDrop | LiveRefusalKind::ArmNotAtRestingPose)
                ) && rt_actions.refusal.is_none()
                    && self.state_ref().groups[0]
                        .disable_tx
                        .is_some_and(|tx| matches!(tx.phase, DisablePhase::AwaitRestGate))
                {
                    Some(ReviewedPr2Kind::DriverPreflightVsAwaitRestGate)
                } else {
                    None
                };
                let gen = self.state_ref().groups[0].stop_generation;
                let recipients = self.state_ref().config.groups[0].recipients;
                let feetech_internal_gate = self.vendor == VendorKind::Feetech
                    && !explicit_release_authorized
                    && live_refusal.is_none();
                let rest_gap = feetech_internal_gate.then_some(CoverageGapKind::RestGateUnobserved);
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: !feetech_internal_gate,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_refusal,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        live_op_id,
                        capability_id: self.disable_binding.dispatch_id,
                        generation: gen,
                        recipient_mask: recipients,
                        ..JoinMeta::default()
                    },
                    rest_gap,
                    reviewed_pr2,
                );
            }
            ShadowInputKind::Stop {
                kind,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::Stop {
                    groups: GroupMask::bit(0),
                    kind,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::FaultClear {
                live_refusal,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::FaultClear {
                    groups: GroupMask::bit(0),
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_refusal,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::Thermal {
                channel,
                temperature_c,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::Thermal {
                    channel,
                    temperature_c,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let reviewed_pr2 = if !rt_actions.damp_mask.is_empty() {
                    Some(ReviewedPr2Kind::ProtectiveDamping)
                } else {
                    None
                };
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: false,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        capability_id: self.disable_binding.dispatch_id,
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    reviewed_pr2,
                );
            }
            ShadowInputKind::BusLoss {
                device,
                multi_device_gap,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::BusLoss { device, now_us };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        device,
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    multi_device_gap.then_some(CoverageGapKind::BusLossDeviceAttribution),
                    None,
                );
            }
            ShadowInputKind::MotionCommand {
                channels,
                live_allowed,
                live_refusal,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::MotionCommand {
                    group: 0,
                    channels,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, false, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_motion_allowed: Some(live_allowed),
                        live_refusal,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        recipient_mask: channels,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::GraspStateUpdate {
                channel,
                setpoint_rad,
                force_limit_raw,
                live_sent_accepted,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::GraspStateUpdate { channel, setpoint_rad, force_limit_raw, now_us };
                let rt_actions = if live_sent_accepted {
                    self.run_step_summarized(event, false, 0, false, false)
                } else {
                    ActionSummary::default()
                };
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: live_sent_accepted,
                        live_grasp_setpoint_bits: live_sent_accepted.then_some(setpoint_rad.to_bits()),
                        live_grasp_force_limit_raw: if live_sent_accepted { force_limit_raw } else { None },
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta { recipient_mask: ChannelMask::bit(channel), ..JoinMeta::default() },
                    (live_sent_accepted && force_limit_raw.is_none()).then_some(CoverageGapKind::GraspForceCeilingMissing),
                    None,
                );
            }
            ShadowInputKind::MitOwnershipChange {
                channels,
                target_mode,
                device_wide,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::MitOwnershipChange {
                    group: 0,
                    channels,
                    target_mode,
                    device_wide,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, true, 0, false, false);
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary::default(),
                    JoinMeta {
                        generation: gen,
                        recipient_mask: channels,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::ProcessExit {
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::ProcessExit { now_us };
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let reviewed_pr2 = if live_intent == TorqueIntent::Off
                    && rt_actions.disable_kind == Some(DisableKind::Protective)
                {
                    Some(ReviewedPr2Kind::ProcessExitAlreadyDisabled)
                } else {
                    None
                };
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        capability_id: self.disable_binding.dispatch_id,
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    reviewed_pr2,
                );
            }
            ShadowInputKind::Panic {
                tier,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                let event = Event::Panic { tier, now_us };
                let rt_actions = self.run_step_summarized(
                    event,
                    true,
                    0,
                    matches!(tier, PanicTier::WorkerPanic { .. }),
                    true,
                );
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    None,
                    Some(ReviewedPr2Kind::FuPanicBaselineMismatch),
                );
            }
            ShadowInputKind::LiveHoldCheckpoint {
                hold_mask,
                stale_held_mask,
                contended,
                escalated,
                live_intent,
                live_is_torqued,
                live_stopped,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                if contended {
                    let target = self.state_ref().config.groups[0].channels;
                    let gen = self.state_ref().groups[0].stop_generation;
                    let wr = WriteResult::uniform(
                        0,
                        0,
                        WriteKind::Hold,
                        0,
                        gen,
                        now_us,
                        now_us,
                        target,
                        MotorWriteOutcome::LockContended,
                    );
                    let event = Event::WriteResult(wr);
                    // Keep `step_sum` strictly identical to `ActionSummary::from_action_set(&actions)`
                    // so off-thread replay never gets a false `ExtraAction` from `last_release_hold_mask`.
                    let step_sum = self.run_step_summarized(event, false, 0, false, true);
                    self.emit_record(
                        seq,
                        now_us,
                        ShadowRecordKind::Step,
                        Some(event),
                        step_sum,
                        LiveDecisionSummary {
                            comparable: true,
                            live_intent,
                            live_is_torqued,
                            live_stopped,
                            live_hold_mask: hold_mask,
                            live_stale_held_mask: stale_held_mask,
                            live_contention_escalated: escalated,
                            ..LiveDecisionSummary::default()
                        },
                        JoinMeta {
                            generation: gen,
                            recipient_mask: hold_mask,
                            ..JoinMeta::default()
                        },
                        None,
                        None,
                    );
                    return;
                }
                // Evaluate the reducer's predicted hold mask at the checkpoint itself (after
                // Step-2 transition service and RX intake have already applied to `self.state_ref`)
                // so comparison aligns with live measured-hold selection within the same release.
                let pred_hold = super::pr3_model::predict_group_hold_mask_with_partial_disable(
                    self.state_ref(),
                    0,
                    now_us,
                );
                let mut rt_actions = ActionSummary {
                    hold_mask: pred_hold,
                    ..ActionSummary::default()
                };
                self.apply_fault_injection(&mut rt_actions);
                self.last_release_hold_mask = rt_actions.hold_mask;
                let gen = self.state_ref().groups[0].stop_generation;
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::CoverageGapOnly,
                    None,
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: live_stopped && live_intent == TorqueIntent::On,
                        live_intent,
                        live_is_torqued,
                        live_stopped,
                        live_hold_mask: hold_mask,
                        live_stale_held_mask: stale_held_mask,
                        live_contention_escalated: escalated,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        generation: gen,
                        recipient_mask: hold_mask,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
            ShadowInputKind::ParkLifecycle {
                live_op_id,
                admitted,
                settled_ok,
            } => {
                let now_us = self.clock.advance_now_us(input.edge_instant);
                if self.park_binding.active
                    && self.park_binding.is_tier1_panic
                    && self.park_binding.park_id.is_some()
                {
                    let park_id = self.park_binding.park_id.unwrap_or(0);
                    let event_opt = if let Some(succeeded) = settled_ok {
                        self.park_binding.active = false;
                        Some(Event::ParkSettled {
                            group: 0,
                            park_id,
                            succeeded,
                            now_us,
                        })
                    } else if admitted {
                        Some(Event::ParkAccepted {
                            group: 0,
                            park_id,
                            now_us,
                        })
                    } else {
                        None
                    };
                    if let Some(event) = event_opt {
                        let rt_actions = self.run_step_summarized(event, false, 0, false, false);
                        self.emit_record(
                            seq,
                            now_us,
                            ShadowRecordKind::Step,
                            Some(event),
                            rt_actions,
                            LiveDecisionSummary::default(),
                            JoinMeta {
                                live_op_id,
                                capability_id: park_id,
                                generation: self.park_binding.generation,
                                ..JoinMeta::default()
                            },
                            None,
                            None,
                        );
                    } else {
                        // Always emit a sequence-preserving record for every allocated `seq`.
                        self.emit_record(
                            seq,
                            now_us,
                            ShadowRecordKind::CoverageGapOnly,
                            None,
                            ActionSummary::default(),
                            LiveDecisionSummary::default(),
                            JoinMeta {
                                live_op_id,
                                capability_id: park_id,
                                generation: self.park_binding.generation,
                                ..JoinMeta::default()
                            },
                            None,
                            None,
                        );
                    }
                } else {
                    let gen = self.state_ref().groups[0].stop_generation;
                    if settled_ok.is_some() {
                        self.park_binding.active = false;
                    } else if admitted {
                        self.park_binding = ParkBinding {
                            active: true,
                            is_tier1_panic: false,
                            park_id: None,
                            generation: gen,
                        };
                    }
                    // Always emit a sequence-preserving record for normal park lifecycle markers
                    // so `expected_seq` never develops a false unverifiable seq gap.
                    self.emit_record(
                        seq,
                        now_us,
                        ShadowRecordKind::CoverageGapOnly,
                        None,
                        ActionSummary::default(),
                        LiveDecisionSummary::default(),
                        JoinMeta {
                            live_op_id,
                            generation: gen,
                            ..JoinMeta::default()
                        },
                        None,
                        None,
                    );
                }
            }
        }
    }

    #[inline(never)]
    fn process_driver_obs(
        &mut self,
        seq: u64,
        obs: ShadowDriverObs,
        dispatch_attribution: super::shadow_dispatch::DispatchAttribution,
    ) {
        match obs {
            ShadowDriverObs::CausalSample {
                channel,
                sample_id,
                stamp,
                decode_now,
                position_rad,
                velocity_rad_s,
                temperature_c,
                reported_enabled,
                correlated_after_write_done,
                poll_issued,
                provenance,
            } => {
                let last_mw_us = self
                    .state_ref()
                    .joints
                    .get(channel as usize)
                    .and_then(|j| j.last_motion_write_us);
                let (rx_timestamp_us, now_us, drift_us, coverage_gap, reviewed_pr2) = match stamp {
                    RxStampKind::Valid {
                        rx_at,
                        drift_ns,
                        live_post_settle,
                    } => {
                        let (rx_us, now_us) = self.clock.normalize_valid_rx_us(
                            rx_at,
                            decode_now,
                            last_mw_us,
                            live_post_settle,
                        );
                        let drift_us = if drift_ns > CLOCK_OFFSET_MAX_DRIFT_US * 1_000 {
                            (drift_ns / 1_000).max(CLOCK_OFFSET_MAX_DRIFT_US + 1)
                        } else {
                            drift_ns / 1_000
                        };
                        let gap = match provenance {
                            EvidenceProvenance::MockSynthetic => {
                                Some(CoverageGapKind::MockSyntheticSample)
                            }
                            _ => None,
                        };
                        (rx_us, now_us, drift_us, gap, None)
                    }
                    RxStampKind::Future => {
                        let now_us = self.clock.advance_now_us(decode_now);
                        (now_us.saturating_add(1), now_us, 0, None, None)
                    }
                    RxStampKind::Missing { reset_window } => {
                        let now_us = self.clock.advance_now_us(decode_now);
                        if !reset_window {
                            self.emit_record(
                                seq,
                                now_us,
                                ShadowRecordKind::CoverageGapOnly,
                                None,
                                ActionSummary::default(),
                                LiveDecisionSummary::default(),
                                JoinMeta {
                                    recipient_mask: ChannelMask::bit(channel),
                                    ..JoinMeta::default()
                                },
                                Some(CoverageGapKind::MissingRxTimestamp),
                                None,
                            );
                            return;
                        }
                        (
                            now_us.saturating_add(1),
                            now_us,
                            0,
                            Some(CoverageGapKind::MissingRxTimestamp),
                            None,
                        )
                    }
                    RxStampKind::Unmappable => {
                        let now_us = self.clock.advance_now_us(decode_now);
                        (
                            now_us.saturating_add(1),
                            now_us,
                            0,
                            Some(CoverageGapKind::UnmappableRxTimestamp),
                            None,
                        )
                    }
                    RxStampKind::OffsetDrifted { rebased_settle } => {
                        let now_us = self.clock.advance_now_us(decode_now);
                        (
                            now_us,
                            now_us,
                            CLOCK_OFFSET_MAX_DRIFT_US + 1,
                            None,
                            rebased_settle.then_some(ReviewedPr2Kind::LiveDriftSettleRebase),
                        )
                    }
                    RxStampKind::UnqualifiedRestEvidence { .. } => {
                        // Live rest gate refused credit (unknown queue bound, awaiting RX boundary,
                        // or invalid numeric data): reject sample so reducer resets the rest window
                        // and revokes unconsumed rest auth identically to live `record_disagree()`.
                        let now_us = self.clock.advance_now_us(decode_now);
                        (now_us.saturating_add(1), now_us, 0, None, None)
                    }
                };

                let correlated_after_write_done_us =
                    correlated_after_write_done.map(|t| self.clock.instant_to_us(t));
                let poll_issued_us = poll_issued.map(|t| self.clock.instant_to_us(t));

                let sample = CausalSample {
                    channel,
                    sample_id,
                    rx_timestamp_us,
                    now_us,
                    clock_offset_drift_us: drift_us,
                    position_rad,
                    velocity_rad_s,
                    temperature_c,
                    reported_enabled,
                    correlated_after_write_done_us,
                    poll_issued_us,
                    release_evidence: None,
                    is_handshake_ack_only: false,
                };
                let event = Event::CausalSample(sample);
                let rt_actions = self.run_step_summarized(event, true, 0, false, true);
                let gen = self.state_ref().groups[0].stop_generation;
                let sample_comparable = channel < self.state_ref().config.channel_count
                    && !matches!(provenance, EvidenceProvenance::MockSynthetic);
                let live_sample_accepted =
                    if matches!(self.injected_fault, ShadowFaultInjection::InjectLiveAcceptedInvalidSample) {
                        self.injected_fault = ShadowFaultInjection::None;
                        Some(true)
                    } else {
                        None
                    };
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: sample_comparable,
                        live_sample_accepted,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        recipient_mask: ChannelMask::bit(channel),
                        generation: gen,
                        ..JoinMeta::default()
                    },
                    coverage_gap,
                    reviewed_pr2,
                );
            }
            ShadowDriverObs::WriteResult {
                device,
                kind,
                write_done,
                now,
                target_mask,
                outcomes,
                ambiguous_gap,
            } => {
                let now_us = self.clock.advance_now_us(now);
                let write_done_us = self.clock.instant_to_us(write_done).min(now_us);
                let cur_gen = self.state_ref().groups[0].stop_generation;
                let (dispatch_id, generation, unmatched, live_op_id) = match kind {
                    WriteKind::DisableRequested | WriteKind::DisableProtective => {
                        let expected_dk = match kind {
                            WriteKind::DisableRequested => DisableKind::Requested,
                            WriteKind::DisableProtective => DisableKind::Protective,
                            _ => unreachable!(),
                        };
                        if self.disable_binding.active
                            && self.disable_binding.kind == Some(expected_dk)
                        {
                            (
                                self.disable_binding.dispatch_id,
                                self.disable_binding.generation,
                                false,
                                self.disable_binding.live_op_id,
                            )
                        } else {
                            (0, cur_gen, true, 0)
                        }
                    }
                    WriteKind::Enable => {
                        if self.enable_binding.active {
                            (
                                self.enable_binding.attempt_id,
                                self.enable_binding.generation,
                                false,
                                self.enable_binding.live_op_id,
                            )
                        } else {
                            (0, cur_gen, true, 0)
                        }
                    }
                    WriteKind::Hold
                    | WriteKind::Motion
                    | WriteKind::Damp
                    | WriteKind::Refresh
                    | WriteKind::ModeSwitch => (0, cur_gen, false, 0),
                };

                let wr = WriteResult {
                    group: 0,
                    device,
                    kind,
                    dispatch_id,
                    generation,
                    write_done_us,
                    now_us,
                    target_mask,
                    outcomes,
                };
                let event = Event::WriteResult(wr);
                let rt_actions = self.run_step_summarized(event, true, live_op_id, false, true);

                let live_disable_kind = match kind {
                    WriteKind::DisableRequested => Some(DisableKind::Requested),
                    WriteKind::DisableProtective => Some(DisableKind::Protective),
                    _ => None,
                };
                let (mut sent_or_ambig, mut any_fatal) = (ChannelMask::EMPTY, false);
                for c in target_mask.iter() {
                    match outcomes[c as usize] {
                        MotorWriteOutcome::Sent | MotorWriteOutcome::Ambiguous => sent_or_ambig.insert(c),
                        MotorWriteOutcome::Failed | MotorWriteOutcome::RejectedStale => any_fatal = true,
                        _ => {}
                    }
                }
                let live_partial = live_disable_kind.is_some()
                    && !sent_or_ambig.is_empty()
                    && sent_or_ambig != target_mask;
                let live_intent = self.state_ref().groups[0].torque_intent;
                let all_deferred = !target_mask.is_empty()
                    && target_mask.iter().all(|c| outcomes[c as usize] == MotorWriteOutcome::Deferred);
                let feetech_internal_defer = self.vendor == VendorKind::Feetech
                    && kind == WriteKind::DisableRequested
                    && sent_or_ambig.is_empty() && all_deferred;
                let is_comparable = !feetech_internal_defer
                    && (live_disable_kind.is_some()
                        || matches!(kind, WriteKind::Enable | WriteKind::Motion | WriteKind::Hold));
                let write_gap = ambiguous_gap
                    .then_some(CoverageGapKind::AmbiguousWriteOutcomeUnavailable)
                    .or_else(|| feetech_internal_defer.then_some(CoverageGapKind::RestGateUnobserved));

                self.emit_record_attributed(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: is_comparable,
                        live_refusal: (kind == WriteKind::Enable && any_fatal && !unmatched).then_some(LiveRefusalKind::EnableFailed),
                        live_intent,
                        live_enable_started: kind == WriteKind::Enable && !sent_or_ambig.is_empty(),
                        live_disable_kind,
                        live_disable_recipients: sent_or_ambig,
                        live_partial_disable: live_partial,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        live_op_id,
                        capability_id: dispatch_id,
                        generation,
                        group: 0,
                        device,
                        recipient_mask: target_mask,
                        unmatched_live_write: unmatched && !sent_or_ambig.is_empty(),
                    },
                    write_gap,
                    None,
                    dispatch_attribution,
                );
            }
            ShadowDriverObs::ModeVerified {
                channel,
                mode,
                now,
                provenance,
            } => {
                let now_us = self.clock.advance_now_us(now);
                let event = Event::ModeVerified {
                    channel,
                    mode,
                    now_us,
                };
                let rt_actions = self.run_step_summarized(event, false, 0, false, false);
                let gap = match provenance {
                    EvidenceProvenance::DriverNativeFixed => {
                        Some(CoverageGapKind::NativeModeAssumed)
                    }
                    _ => None,
                };
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary::default(),
                    JoinMeta {
                        recipient_mask: ChannelMask::bit(channel),
                        ..JoinMeta::default()
                    },
                    gap,
                    None,
                );
            }
            ShadowDriverObs::TimeoutReadback {
                channel,
                raw_reg,
                now,
            } => {
                let now_us = self.clock.advance_now_us(now);
                match u16::try_from(raw_reg).ok().filter(|&v| v > 0 && v <= DAMIAO_TIMEOUT_MAX_REG) {
                    Some(timeout_reg) => {
                        let event = Event::TimeoutReadback {
                            channel,
                            timeout_reg,
                            now_us,
                        };
                        let rt_actions = self.run_step_summarized(event, false, 0, false, false);
                        self.emit_record(
                            seq,
                            now_us,
                            ShadowRecordKind::Step,
                            Some(event),
                            rt_actions,
                            LiveDecisionSummary::default(),
                            JoinMeta {
                                recipient_mask: ChannelMask::bit(channel),
                                ..JoinMeta::default()
                            },
                            None,
                            None,
                        );
                    }
                    None => {
                        self.emit_record(
                            seq,
                            now_us,
                            ShadowRecordKind::CoverageGapOnly,
                            None,
                            ActionSummary::default(),
                            LiveDecisionSummary::default(),
                            JoinMeta {
                                recipient_mask: ChannelMask::bit(channel),
                                ..JoinMeta::default()
                            },
                            Some(CoverageGapKind::TimeoutReadbackOutOfRange),
                            None,
                        );
                    }
                }
            }
            ShadowDriverObs::SerialTimeout { device, now } => {
                let now_us = self.clock.advance_now_us(now);
                let event = Event::SerialTimeout { device, now_us };
                let rt_actions = self.run_step_summarized(event, false, 0, false, false);
                let live_quarantine_us =
                    if let ShadowFaultInjection::InjectWrongLiveQuarantineUs(q) = self.injected_fault {
                        self.injected_fault = ShadowFaultInjection::None;
                        Some(q)
                    } else {
                        None
                    };
                self.emit_record(
                    seq,
                    now_us,
                    ShadowRecordKind::Step,
                    Some(event),
                    rt_actions,
                    LiveDecisionSummary {
                        comparable: true,
                        live_quarantine_us,
                        ..LiveDecisionSummary::default()
                    },
                    JoinMeta {
                        device,
                        ..JoinMeta::default()
                    },
                    None,
                    None,
                );
            }
        }
    }
}

#[inline]
pub(super) fn driver_obs_edge_instant(obs: &ShadowDriverObs) -> Instant {
    match *obs {
        ShadowDriverObs::CausalSample { decode_now, .. } => decode_now,
        ShadowDriverObs::WriteResult { now, .. } => now,
        ShadowDriverObs::ModeVerified { now, .. } => now,
        ShadowDriverObs::TimeoutReadback { now, .. } => now,
        ShadowDriverObs::SerialTimeout { now, .. } => now,
    }
}

#[inline]
fn has_causal_mode_readback(vendor: VendorKind) -> bool {
    matches!(vendor, VendorKind::Damiao)
}

fn seed_state_native_modes(state: &mut TorqueState) {
    for c in 0..state.config.channel_count {
        let ci = c as usize;
        if !matches!(state.config.channels[ci].role, JointRole::PassiveSensor) {
            state.joints[ci].verified_mode = Some(state.joints[ci].desired_mode);
        }
    }
}

/// Replayable recalibration reset applied identically on both inline `TorqueState` and off-thread
/// comparator `TorqueState` when joint zero offsets change (`src/supervisor/config.rs:84`).
pub fn apply_joint_zero_recalibration(state: &mut TorqueState) {
    for c in 0..state.config.channel_count {
        let ci = c as usize;
        let rt = &mut state.joints[ci];
        rt.captured_position_rad = None;
        rt.captured_at_us = None;
        rt.last_sample_us = None;
        rt.last_measured_pos_rad = None;
        rt.last_measured_vel_rad_s = None;
        rt.last_window_sample_id = None;
        rt.last_window_release_id = None;
        rt.had_valid_capture = false;
    }
    for r in 0..state.config.recipient_count {
        state.rest_windows[r as usize].reset();
    }
    for g in 0..state.config.group_count {
        let gi = g as usize;
        if let Some(tx) = state.groups[gi].disable_tx.as_mut() {
            if let DisablePhase::AuthorizedForRelease { dispatch_id, .. } = tx.phase {
                if !tx.committed_off {
                    tx.phase = DisablePhase::AwaitRestGate;
                    if let Some(pend) = state.groups[gi].pending_disable_dispatch.as_mut() {
                        if pend.dispatch_id == dispatch_id {
                            pend.tx_still_active = false;
                        }
                    }
                }
            }
        }
    }
}

// =========================================================================
// Off-Thread Comparator, Diagnostics Snapshot & Decoupled Blackbox Sink
// (Diagnostics structs & per-kind counters live in `shadow_metrics.rs`.)
// =========================================================================

/// Dedicated sink for shadow blackbox JSONL records (`bb_shadow.jsonl`), strictly isolated from
/// the primary `"armd-blackbox"` writer thread and 1-slot observation queue.
pub trait ShadowBlackBoxSink: Send {
    fn write_shadow_line(&mut self, line: &[u8]) -> io::Result<()>;
}

impl ShadowBlackBoxSink for RotatingFile {
    fn write_shadow_line(&mut self, line: &[u8]) -> io::Result<()> {
        self.write_record(line)
    }
}

/// Bounded queue capacity for decoupled `bb_shadow.jsonl` disk writes.
const SHADOW_BB_QUEUE_CAP: usize = 256;

/// Decoupled non-blocking handle to the dedicated `"armd-shadow-bb"` file writer thread.
///
/// The comparator mutex is NEVER held across synchronous disk I/O: formatting + `try_send`
/// completes in nanoseconds, and a stalled disk sink drops excess shadow lines rather than
/// blocking owner handoff, diagnostics reads, or ring draining.
struct ShadowBbQueue {
    tx: mpsc::SyncSender<String>,
    boot: u64,
    start: Instant,
    dropped: Arc<AtomicU64>,
    done: Arc<(Mutex<bool>, Condvar)>,
}

impl ShadowBbQueue {
    fn spawn(
        mut sink: Box<dyn ShadowBlackBoxSink>,
        boot: u64,
        start: Instant,
        written: Arc<AtomicU64>,
        dropped: Arc<AtomicU64>,
    ) -> io::Result<Self> {
        let (tx, rx) = mpsc::sync_channel::<String>(SHADOW_BB_QUEUE_CAP);
        let w = written;
        let d = Arc::clone(&dropped);
        let done = Arc::new((Mutex::new(false), Condvar::new()));
        let done_bg = Arc::clone(&done);
        thread::Builder::new()
            .name("armd-shadow-bb".into())
            .spawn(move || {
                while let Ok(line) = rx.recv() {
                    match sink.write_shadow_line(line.as_bytes()) {
                        Ok(()) => {
                            w.fetch_add(1, Ordering::Relaxed);
                        }
                        Err(_) => {
                            d.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
                let mut g = done_bg.0.lock().unwrap_or_else(|e| e.into_inner());
                *g = true;
                done_bg.1.notify_all();
            })?;
        Ok(Self {
            tx,
            boot,
            start,
            dropped,
            done,
        })
    }

    /// Spawn the decoupled `"armd-shadow-bb"` writer thread and open `bb_shadow.jsonl` INSIDE the
    /// writer thread so startup/primary `bb.jsonl` never blocks on shadow disk open or rotation.
    fn spawn_dir(
        path: std::path::PathBuf,
        boot: u64,
        start: Instant,
        written: Arc<AtomicU64>,
        dropped: Arc<AtomicU64>,
    ) -> io::Result<Self> {
        let (tx, rx) = mpsc::sync_channel::<String>(SHADOW_BB_QUEUE_CAP);
        let w = written;
        let d = Arc::clone(&dropped);
        let done = Arc::new((Mutex::new(false), Condvar::new()));
        let done_bg = Arc::clone(&done);
        thread::Builder::new()
            .name("armd-shadow-bb".into())
            .spawn(move || {
                let mut sink_opt = RotatingFile::open(&path, SHADOW_BB_MAX_BYTES, SHADOW_BB_KEEP).ok();
                while let Ok(line) = rx.recv() {
                    if let Some(ref mut sink) = sink_opt {
                        match sink.write_shadow_line(line.as_bytes()) {
                            Ok(()) => {
                                w.fetch_add(1, Ordering::Relaxed);
                            }
                            Err(_) => {
                                d.fetch_add(1, Ordering::Relaxed);
                            }
                        }
                    } else {
                        d.fetch_add(1, Ordering::Relaxed);
                    }
                }
                let mut g = done_bg.0.lock().unwrap_or_else(|e| e.into_inner());
                *g = true;
                done_bg.1.notify_all();
            })?;
        Ok(Self {
            tx,
            boot,
            start,
            dropped,
            done,
        })
    }

    #[inline]
    fn try_send(&self, line: String) -> bool {
        if self.tx.try_send(line).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            false
        } else {
            true
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct PendingDisableExpectation {
    kind: DisableKind,
    generation: u64,
    dispatch_id: u64,
    deadline_us: u64,
    last_progress_release_id: u64,
    expected_recipients: ChannelMask,
    remaining_recipients: ChannelMask,
    owner: ShadowOwner,
}

struct TorqueShadowConsumer {
    enabled: bool,
    rx: Option<Consumer<ShadowRecord>>,
    state: Option<Box<TorqueState>>,
    prev_state: Option<Box<TorqueState>>,
    expected_seq: u64,
    first_unverifiable_seq: Option<u64>,
    overflow_logged_bb: bool,
    events_processed: u64,
    comparisons_total: u64,
    taxonomy: DivergenceTaxonomyCounts,
    coverage_gaps: CoverageGapCounts,
    comparisons_by_kind: EventKindComparisonCounts,
    last_state: ShadowLastState,
    recent_divergences: std::collections::VecDeque<ShadowDivergenceEntry>,
    pending_disable: Option<PendingDisableExpectation>,
    pending_stop_settle: Option<super::shadow_parity::PendingStopSettle>,
    stop_settle_max_us: u64,
    enable_deadline_unverified: bool,
    clock_origin: Instant,
    consumer_clock: Option<Arc<dyn DriverClock>>,
    bb_queue: Option<ShadowBbQueue>,
    #[cfg(any(test, feature = "testing"))]
    last_record_provenance: Option<(bool, u64, super::shadow_dispatch::DispatchAttribution)>,
}

impl TorqueShadowConsumer {
    fn new_disabled() -> Self {
        Self {
            enabled: false, rx: None, state: None, prev_state: None,
            expected_seq: 1, first_unverifiable_seq: None, overflow_logged_bb: false,
            events_processed: 0, comparisons_total: 0,
            taxonomy: DivergenceTaxonomyCounts::default(),
            coverage_gaps: CoverageGapCounts::default(),
            comparisons_by_kind: EventKindComparisonCounts::default(),
            last_state: ShadowLastState::default(),
            recent_divergences: std::collections::VecDeque::new(),
            pending_disable: None, pending_stop_settle: None,
            stop_settle_max_us: super::shadow_parity::STOP_SETTLE_FALLBACK_US,
            enable_deadline_unverified: false,
            clock_origin: Instant::now(), consumer_clock: None, bb_queue: None,
            #[cfg(any(test, feature = "testing"))]
            last_record_provenance: None,
        }
    }

    fn new_enabled(
        rx: Consumer<ShadowRecord>,
        state: Box<TorqueState>,
        clock_origin: Instant,
        consumer_clock: Option<Arc<dyn DriverClock>>,
        stop_settle_max_us: u64,
    ) -> Self {
        let prev_state = state.clone();
        Self {
            enabled: true, rx: Some(rx), state: Some(state), prev_state: Some(prev_state),
            expected_seq: 1, first_unverifiable_seq: None, overflow_logged_bb: false,
            events_processed: 0, comparisons_total: 0,
            taxonomy: DivergenceTaxonomyCounts::default(),
            coverage_gaps: CoverageGapCounts::default(),
            comparisons_by_kind: EventKindComparisonCounts::default(),
            last_state: ShadowLastState::default(),
            recent_divergences: std::collections::VecDeque::with_capacity(RECENT_DIVERGENCES_CAP),
            pending_disable: None, pending_stop_settle: None, stop_settle_max_us,
            enable_deadline_unverified: false,
            clock_origin, consumer_clock, bb_queue: None,
            #[cfg(any(test, feature = "testing"))]
            last_record_provenance: None,
        }
    }

    #[inline]
    fn consumer_now_us(&self) -> u64 {
        let now = self.consumer_clock.as_ref().map_or_else(Instant::now, |c| c.now());
        ShadowClock::instant_to_us_from_origin(self.clock_origin, now).max(self.last_state.now_us)
    }

    fn effective_atomic_cutoff(atomics: &ShadowOverflowAtomics) -> Option<u64> {
        let s = atomics.first_staging_loss_seq.load(Ordering::Acquire);
        let r = atomics.first_ring_loss_seq.load(Ordering::Acquire);
        let m = s.min(r);
        (m != u64::MAX).then_some(m)
    }

    fn update_cutoff(
        &mut self,
        candidate: Option<u64>,
        atomics: &ShadowOverflowAtomics,
        active_owner: ShadowOwner,
    ) {
        if let Some(c) = candidate {
            self.first_unverifiable_seq = Some(match self.first_unverifiable_seq {
                Some(prev) => prev.min(c),
                None => c,
            });
            atomics
                .interval_unverifiable_mirror
                .store(true, Ordering::Release);
            if !self.overflow_logged_bb
                && self.write_bb_overflow(c, atomics, active_owner)
            {
                self.overflow_logged_bb = true;
            }
        }
    }

    fn write_bb_overflow(
        &self,
        cutoff_seq: u64,
        atomics: &ShadowOverflowAtomics,
        active_owner: ShadowOwner,
    ) -> bool {
        let Some(ref q) = self.bb_queue else {
            return false;
        };
        let t_ms = q.start.elapsed().as_millis() as u64;
        let line = format!(
            "{{\"boot\":{},\"t_ms\":{},\"kind\":\"torque_shadow\",\"event\":\"overflow\",\"owner\":\"{:?}\",\"enforced\":false,\"cutoff_seq\":{},\"ring_dropped\":{},\"staging_dropped\":{},\"driver_staging_undrained_at_exit\":{},\"short_staging_drain_dropped\":{},\"short_staging_drain_events\":{},\"tail_unverifiable\":{},\"interval_unverifiable\":true}}\n",
            q.boot,
            t_ms,
            active_owner,
            cutoff_seq,
            atomics.ring_dropped_records.load(Ordering::Relaxed),
            atomics.staging_dropped_records.load(Ordering::Relaxed),
            atomics.driver_staging_undrained_at_exit.load(Ordering::Relaxed),
            atomics.short_staging_drain_dropped.load(Ordering::Relaxed),
            atomics.short_staging_drain_events.load(Ordering::Relaxed),
            atomics.tail_unverifiable.load(Ordering::Acquire),
        );
        q.try_send(line)
    }

    fn write_bb_divergence(&self, entry: &ShadowDivergenceEntry) {
        let Some(ref q) = self.bb_queue else {
            return;
        };
        let t_ms = q.start.elapsed().as_millis() as u64;
        if let Some(line) = super::shadow_metrics::format_bb_divergence(q.boot, t_ms, entry) {
            q.try_send(line);
        }
    }

    fn write_bb_summary(&self, atomics: &ShadowOverflowAtomics, active_owner: ShadowOwner) {
        if !self.enabled || self.events_processed == 0 {
            return;
        }
        let Some(ref q) = self.bb_queue else {
            return;
        };
        let t_ms = q.start.elapsed().as_millis() as u64;
        let tail_unverifiable = atomics.tail_unverifiable.load(Ordering::Acquire);
        let unverifiable = self.first_unverifiable_seq.is_some()
            || Self::effective_atomic_cutoff(atomics).is_some()
            || atomics.interval_unverifiable_mirror.load(Ordering::Acquire)
            || tail_unverifiable;
        if let Some(line) = super::shadow_metrics::format_bb_summary(
            q.boot,
            t_ms,
            active_owner,
            self.events_processed,
            self.comparisons_total,
            self.taxonomy.unexplained_total(),
            unverifiable,
            tail_unverifiable,
            atomics.driver_staging_undrained_at_exit.load(Ordering::Relaxed),
            atomics.short_staging_drain_dropped.load(Ordering::Relaxed),
            atomics.short_staging_drain_events.load(Ordering::Relaxed),
            &self.comparisons_by_kind,
        ) {
            q.try_send(line);
        }
    }

    fn push_recent(&mut self, entry: ShadowDivergenceEntry) {
        if self.recent_divergences.len() >= RECENT_DIVERGENCES_CAP {
            self.recent_divergences.pop_front();
        }
        self.recent_divergences.push_back(entry);
    }

    fn push_divergence(&mut self, entry: ShadowDivergenceEntry, atomics: &ShadowOverflowAtomics) {
        match entry.category {
            DivergenceCategory::ExtraAction => self.taxonomy.extra_action += 1,
            DivergenceCategory::MissingAction => self.taxonomy.missing_action += 1,
            DivergenceCategory::AuthorityRecipientMismatch => {
                self.taxonomy.authority_recipient_mismatch += 1
            }
            DivergenceCategory::CausalTimingOrder => self.taxonomy.causal_timing_order += 1,
            DivergenceCategory::OutcomeRefusalMismatch => {
                self.taxonomy.outcome_refusal_mismatch += 1
            }
            DivergenceCategory::InvariantViolation => self.taxonomy.invariant_violation += 1,
            DivergenceCategory::CoverageGap => self.taxonomy.coverage_gap += 1,
            DivergenceCategory::ReviewedPr2Only => self.taxonomy.reviewed_pr2_only += 1,
        }
        if let Some(ev_kind) = entry.event_kind {
            self.comparisons_by_kind.bump_category(ev_kind, entry.category);
        }
        if let Some(gap) = entry.coverage_gap {
            self.coverage_gaps.bump(gap);
        }
        atomics
            .unexplained_divergences_mirror
            .store(self.taxonomy.unexplained_total(), Ordering::Release);
        atomics
            .invariant_violations_mirror
            .store(self.taxonomy.invariant_violation, Ordering::Release);

        let should_log_bb = !matches!(
            entry.category,
            DivergenceCategory::CoverageGap | DivergenceCategory::ReviewedPr2Only
        );
        if should_log_bb {
            self.write_bb_divergence(&entry);
        }
        self.push_recent(entry);
    }

    fn drain(&mut self, atomics: &ShadowOverflowAtomics, active_owner: ShadowOwner) -> usize {
        if !self.enabled {
            return 0;
        }
        let pre_cutoff = Self::effective_atomic_cutoff(atomics);
        self.update_cutoff(pre_cutoff, atomics, active_owner);

        let mut drained = 0usize;
        while let Some(rec) = self.rx.as_mut().and_then(|rx| rx.pop().ok()) {
            drained += 1;
            self.events_processed += 1;

            if rec.seq != self.expected_seq {
                let gap_seq = self.expected_seq.min(rec.seq);
                self.update_cutoff(Some(gap_seq), atomics, active_owner);
            }
            self.expected_seq = rec.seq.saturating_add(1);

            let live_cutoff = Self::effective_atomic_cutoff(atomics);
            self.update_cutoff(live_cutoff, atomics, active_owner);
            if super::shadow_dispatch::record_has_unknown_write_outcome(&rec) {
                self.update_cutoff(Some(rec.seq), atomics, active_owner);
            }
            if self.first_unverifiable_seq.is_some_and(|cut| rec.seq >= cut) {
                self.last_state = ShadowLastState {
                    drive_state: rec.post_drive_state,
                    torque_intent: rec.post_intent,
                    release_id: rec.release_id,
                    now_us: rec.now_us,
                };
                continue;
            }

            self.consume_verifiable_record(rec, atomics);
        }

        let post_cutoff = Self::effective_atomic_cutoff(atomics);
        self.update_cutoff(post_cutoff, atomics, active_owner);
        if self.first_unverifiable_seq.is_none() && self.pending_stop_settle.is_some() {
            let now_us = self.consumer_now_us();
            if let Some((pending, detail)) = super::shadow_parity::expire_pending_stop_settle_at(
                &mut self.pending_stop_settle, now_us, self.stop_settle_max_us,
            ) {
                self.push_divergence(super::shadow_parity::stop_settle_divergence_entry(pending, now_us, detail), atomics);
            }
        }
        drained
    }

    fn consume_verifiable_record(&mut self, rec: ShadowRecord, atomics: &ShadowOverflowAtomics) {
        #[cfg(any(test, feature = "testing"))]
        {
            self.last_record_provenance =
                Some((rec.enforced, rec.dispatch_attempt_id, rec.dispatch_attribution));
        }
        let ev_kind = ShadowEventKind::from_record(&rec);
        self.comparisons_by_kind.bump_event(ev_kind);
        self.last_state = ShadowLastState {
            drive_state: rec.post_drive_state, torque_intent: rec.post_intent,
            release_id: rec.release_id, now_us: rec.now_us,
        };

        // 1. Coverage gap accounting (preserve structured entry in recent_divergences).
        if let Some(gap) = rec.coverage_gap {
            self.taxonomy.coverage_gap += 1;
            self.coverage_gaps.bump(gap);
            self.comparisons_by_kind.bump_category(ev_kind, DivergenceCategory::CoverageGap);
            self.push_recent(ShadowDivergenceEntry {
                seq: rec.seq, release_id: rec.release_id, now_us: rec.now_us, owner: rec.owner,
                event_kind: Some(ev_kind), category: DivergenceCategory::CoverageGap,
                detail: format!("coverage gap: {gap:?}"), violation: None, coverage_gap: Some(gap), reviewed_pr2: None,
            });
        }

        // Check stop-settle deadline on EVERY ordered record FIRST (before recalibration cancel).
        if let Some((pending, detail)) = super::shadow_parity::step_pending_stop_settle_on_record(
            &mut self.pending_stop_settle, &rec, self.stop_settle_max_us,
        ) {
            self.push_divergence(super::shadow_parity::stop_settle_divergence_entry(pending, rec.now_us, detail), atomics);
        }
        // 2. Expire unresolved predicted disable obligations on release / transition-wake boundaries
        //    using the replayed reducer dispatch lifecycle and exact effective deadline (never
        //    prematurely dropping an active budget-paused dispatch that is still within deadline).
        if matches!(rec.event, Some(Event::Release { .. } | Event::TransitionWake { .. })) {
            if let Some(pending) = self.pending_disable {
                let dispatch_gone_in_reducer = self.state.as_ref().is_some_and(|st| {
                    st.groups[0].pending_disable_dispatch.is_none_or(|p| p.dispatch_id != pending.dispatch_id)
                });
                let past_deadline = pending.deadline_us > 0 && rec.now_us >= pending.deadline_us;
                let stale_after_gone = dispatch_gone_in_reducer
                    && rec.release_id > pending.last_progress_release_id.saturating_add(1);
                if !pending.remaining_recipients.is_empty() && (past_deadline || stale_after_gone) {
                    self.pending_disable = None;
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq, release_id: rec.release_id, now_us: rec.now_us, owner: pending.owner,
                            event_kind: Some(ev_kind), category: DivergenceCategory::ExtraAction,
                            detail: format!(
                                "predicted disable {:?} (dispatch_id={}, gen={}) unfulfilled for recipients {:#x} by release {}",
                                pending.kind, pending.dispatch_id, pending.generation, pending.remaining_recipients.raw(), rec.release_id
                            ),
                            violation: None, coverage_gap: None, reviewed_pr2: None,
                        },
                        atomics,
                    );
                }
            }
        }

        // 3. Replay off-thread reducer & run independent machine-checked invariants.
        match rec.kind {
            ShadowRecordKind::JointZeroRecalibrated => {
                if let Some(ref mut st) = self.state {
                    apply_joint_zero_recalibration(st);
                }
                self.pending_disable = None;
                self.pending_stop_settle = None;
                self.enable_deadline_unverified = false;
                return;
            }
            ShadowRecordKind::Step => {
                if let Some(ev) = rec.event {
                    let (violation_opt, off_summary) = if let (Some(st), Some(prev)) =
                        (self.state.as_mut(), self.prev_state.as_mut())
                    {
                        **prev = **st;
                        let off_actions = step(st, ev);
                        let v = check_invariants(st, prev, &ev, &off_actions).err();
                        (v, ActionSummary::from_action_set(&off_actions))
                    } else {
                        (None, ActionSummary::default())
                    };
                    if let Some(v) = violation_opt {
                        self.push_divergence(
                            ShadowDivergenceEntry {
                                seq: rec.seq, release_id: rec.release_id, now_us: rec.now_us, owner: rec.owner,
                                event_kind: Some(ev_kind), category: DivergenceCategory::InvariantViolation,
                                detail: format!("reducer invariant violation: {:?}", v.kind),
                                violation: Some(v), coverage_gap: None, reviewed_pr2: None,
                            },
                            atomics,
                        );
                    }
                    if rec.rt_actions != off_summary {
                        let cat = classify_rt_vs_off_mismatch(&rec.rt_actions, &off_summary);
                        self.push_divergence(
                            ShadowDivergenceEntry {
                                seq: rec.seq,
                                release_id: rec.release_id,
                                now_us: rec.now_us,
                                owner: rec.owner,
                                event_kind: Some(ev_kind),
                                category: cat,
                                detail: format!(
                                    "RT shadow action summary diverged from reference reducer (rt={:?}, ref={:?})",
                                    rec.rt_actions, off_summary
                                ),
                                violation: None,
                                coverage_gap: None,
                                reviewed_pr2: None,
                            },
                            atomics,
                        );
                    }
                }
            }
            ShadowRecordKind::CoverageGapOnly => {}
        }

        // Track new reducer disable predictions for receipt reconciliation (skip PR2-exempt ProcessExit).
        if let Some(dk) = rec.rt_actions.disable_kind {
            if !rec.rt_actions.disable_recipients.is_empty()
                && !matches!(
                    rec.reviewed_pr2,
                    Some(
                        ReviewedPr2Kind::FuPanicBaselineMismatch
                            | ReviewedPr2Kind::ProcessExitAlreadyDisabled
                    )
                )
            {
                if let Some(prev_pending) = self.pending_disable {
                    if prev_pending.dispatch_id != rec.rt_actions.disable_dispatch_id
                        && !prev_pending.remaining_recipients.is_empty()
                    {
                        self.push_divergence(
                            ShadowDivergenceEntry {
                                seq: rec.seq,
                                release_id: rec.release_id,
                                now_us: rec.now_us,
                                owner: prev_pending.owner,
                                event_kind: Some(ev_kind),
                                category: DivergenceCategory::ExtraAction,
                                detail: format!(
                                    "predicted disable {:?} (dispatch_id={}, gen={}) unfulfilled for recipients {:#x} before superseded by dispatch_id={}",
                                    prev_pending.kind,
                                    prev_pending.dispatch_id,
                                    prev_pending.generation,
                                    prev_pending.remaining_recipients.raw(),
                                    rec.rt_actions.disable_dispatch_id
                                ),
                                violation: None,
                                coverage_gap: None,
                                reviewed_pr2: None,
                            },
                            atomics,
                        );
                    }
                }
                self.pending_disable = Some(PendingDisableExpectation {
                    kind: dk,
                    generation: rec.join.generation,
                    dispatch_id: rec.rt_actions.disable_dispatch_id,
                    deadline_us: rec.rt_actions.disable_deadline_us,
                    last_progress_release_id: rec.release_id,
                    expected_recipients: rec.rt_actions.disable_recipients,
                    remaining_recipients: rec.rt_actions.disable_recipients,
                    owner: rec.owner,
                });
            }
        }

        // 4. Reviewed PR2-only classification (visible with structured detail, single comparison count).
        let mut comparison_counted = false;
        if let Some(pr2) = rec.reviewed_pr2 {
            self.taxonomy.reviewed_pr2_only += 1;
            self.comparisons_by_kind
                .bump_category(ev_kind, DivergenceCategory::ReviewedPr2Only);
            self.push_recent(ShadowDivergenceEntry {
                seq: rec.seq,
                release_id: rec.release_id,
                now_us: rec.now_us,
                owner: rec.owner,
                event_kind: Some(ev_kind),
                category: DivergenceCategory::ReviewedPr2Only,
                detail: format!("reviewed PR2 difference: {pr2:?}"),
                violation: None,
                coverage_gap: None,
                reviewed_pr2: Some(pr2),
            });
            if matches!(
                pr2,
                ReviewedPr2Kind::FuPanicBaselineMismatch
                    | ReviewedPr2Kind::ProcessExitAlreadyDisabled
                    | ReviewedPr2Kind::DriverPreflightVsAwaitRestGate
            ) {
                if rec.live.comparable {
                    self.comparisons_total += 1;
                    self.comparisons_by_kind.bump_comparison(ev_kind);
                }
                return;
            }
        }

        // Reconcile zero-sent all-deferred disable retirement before the comparability gate
        // (Feetech internal-gate deferral is non-comparable `RestGateUnobserved`, never `Agrees`).
        if let Some(Event::WriteResult(wr)) = rec.event {
            if matches!(wr.kind, WriteKind::DisableRequested | WriteKind::DisableProtective)
                && rec.live.live_disable_recipients.is_empty()
            {
                let all_deferred = wr.target_mask.iter().all(|c| {
                    matches!(
                        wr.outcomes[c as usize],
                        MotorWriteOutcome::Deferred
                            | MotorWriteOutcome::LockContended
                            | MotorWriteOutcome::NotTargeted
                    )
                });
                let reducer_retired = self.state.as_ref().is_some_and(|st| {
                    st.groups[0].pending_disable_dispatch.is_none_or(|p| p.dispatch_id != wr.dispatch_id)
                        && st.groups[0].torque_intent == TorqueIntent::On
                });
                if all_deferred
                    && reducer_retired
                    && self.pending_disable.is_some_and(|exp| {
                        exp.dispatch_id == wr.dispatch_id && exp.remaining_recipients == exp.expected_recipients
                    })
                {
                    self.pending_disable = None;
                }
            }
        }

        // 5. Compare reducer prediction against live decision when comparable (count once).
        if !rec.live.comparable {
            return;
        }
        if !comparison_counted {
            self.comparisons_total += 1;
            self.comparisons_by_kind.bump_comparison(ev_kind);
            comparison_counted = true;
        }
        let _ = comparison_counted;
        self.compare_live_vs_predicted(&rec, ev_kind, atomics);
    }

    fn compare_live_vs_predicted(
        &mut self,
        rec: &ShadowRecord,
        ev_kind: ShadowEventKind,
        atomics: &ShadowOverflowAtomics,
    ) {
        let pred = &rec.rt_actions;
        let live = &rec.live;

        if let Some(Event::EnableStart { enable_deadline_us, .. }) = rec.event {
            self.enable_deadline_unverified = enable_deadline_us.is_none();
        }
        // 5a. Unmatched live hardware write (live sent disable/enable with no reducer capability).
        if rec.join.unmatched_live_write {
            let unverified_en = self.enable_deadline_unverified
                && matches!(rec.event, Some(Event::WriteResult(wr)) if wr.kind == WriteKind::Enable);
            self.push_divergence(
                ShadowDivergenceEntry {
                    seq: rec.seq,
                    release_id: rec.release_id,
                    now_us: rec.now_us,
                    owner: rec.owner,
                    event_kind: Some(ev_kind),
                    category: if unverified_en { DivergenceCategory::CoverageGap } else { DivergenceCategory::MissingAction },
                    detail: super::shadow_parity::format_unmatched_write_detail(rec),
                    violation: None,
                    coverage_gap: unverified_en.then_some(CoverageGapKind::EnableDeadlineUnobserved),
                    reviewed_pr2: None,
                },
                atomics,
            );
            return;
        }

        // 5b. Zero-sent disable attempt already reconciled before the comparability gate.
        if let Some(Event::WriteResult(wr)) = rec.event {
            if matches!(wr.kind, WriteKind::DisableRequested | WriteKind::DisableProtective)
                && live.live_disable_recipients.is_empty()
            {
                return;
            }
        }
        if let (Some(Event::WriteResult(wr)), Some(lk)) = (rec.event, live.live_disable_kind) {
            if let Some(mut exp) = self.pending_disable {
                if lk != exp.kind || rec.join.generation != exp.generation {
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq,
                            release_id: rec.release_id,
                            now_us: rec.now_us,
                            owner: rec.owner,
                            event_kind: Some(ev_kind),
                            category: DivergenceCategory::AuthorityRecipientMismatch,
                            detail: format!(
                                "live disable write authority mismatch: pred=({:?}, gen={}) live=({lk:?}, gen={})",
                                exp.kind, exp.generation, rec.join.generation
                            ),
                            violation: None,
                            coverage_gap: None,
                            reviewed_pr2: None,
                        },
                        atomics,
                    );
                } else {
                    let unexpected = ChannelMask(
                        live.live_disable_recipients.raw() & !exp.expected_recipients.raw(),
                    );
                    if !unexpected.is_empty() {
                        self.push_divergence(
                            ShadowDivergenceEntry {
                                seq: rec.seq,
                                release_id: rec.release_id,
                                now_us: rec.now_us,
                                owner: rec.owner,
                                event_kind: Some(ev_kind),
                                category: DivergenceCategory::AuthorityRecipientMismatch,
                                detail: format!(
                                    "live disable targeted unexpected recipients {:#x} (expected subset of {:#x})",
                                    unexpected.raw(),
                                    exp.expected_recipients.raw()
                                ),
                                violation: None,
                                coverage_gap: None,
                                reviewed_pr2: None,
                            },
                            atomics,
                        );
                    }
                    // Mirror the reducer's single-repeat (`disable_repeats == 1`) retry rule:
                    // when >= 1 recipient has already been sent/ambiguous and other recipients
                    // reported `Deferred`/`LockContended`, keep those deferred recipients in
                    // `exp.remaining_recipients` so the driver's subsequent retry `Sent` reconciles
                    // cleanly against the same `dispatch_id`.
                    let single_repeat = self
                        .state
                        .as_ref()
                        .is_some_and(|st| st.config.groups[0].disable_repeats == 1);
                    let mut deferred_in_wr = ChannelMask::EMPTY;
                    let mut any_sent_or_ambiguous_in_wr = false;
                    for r in live.live_disable_recipients.iter() {
                        match wr.outcomes[r as usize] {
                            MotorWriteOutcome::Sent | MotorWriteOutcome::Ambiguous => {
                                any_sent_or_ambiguous_in_wr = true;
                            }
                            MotorWriteOutcome::Deferred | MotorWriteOutcome::LockContended => {
                                deferred_in_wr.insert(r);
                            }
                            _ => {}
                        }
                    }
                    let already_had_sent =
                        exp.remaining_recipients != exp.expected_recipients;
                    let settled_mask = if single_repeat
                        && (any_sent_or_ambiguous_in_wr || already_had_sent)
                    {
                        live.live_disable_recipients.difference(deferred_in_wr)
                    } else {
                        live.live_disable_recipients
                    };
                    let prev_remaining = exp.remaining_recipients;
                    exp.remaining_recipients = exp.remaining_recipients.difference(settled_mask);
                    if exp.remaining_recipients != prev_remaining {
                        exp.last_progress_release_id = rec.release_id;
                    }
                    self.pending_disable = if exp.remaining_recipients.is_empty() {
                        None
                    } else {
                        Some(exp)
                    };
                }
            }
            if pred.disable_completed && live.live_partial_disable != pred.disable_partial {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::OutcomeRefusalMismatch,
                        detail: format!(
                            "disable partiality mismatch: live_partial={} pred_partial={}",
                            live.live_partial_disable, pred.disable_partial
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
            return;
        }

        // 5c. Direct disable recipient/kind mismatch or extra disable on non-WriteResult records.
        if let (Some(pk), Some(lk)) = (pred.disable_kind, live.live_disable_kind) {
            if pk != lk || pred.disable_recipients != live.live_disable_recipients {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::AuthorityRecipientMismatch,
                        detail: format!(
                            "disable mismatch: pred=({pk:?}, {:#x}) live=({lk:?}, {:#x})",
                            pred.disable_recipients.raw(),
                            live.live_disable_recipients.raw()
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
        } else if pred.disable_kind.is_some()
            && live.live_disable_kind.is_none()
            && !matches!(
                rec.event,
                Some(Event::DisableRequest { .. } | Event::CausalSample(_))
            )
        {
            self.push_divergence(
                ShadowDivergenceEntry {
                    seq: rec.seq,
                    release_id: rec.release_id,
                    now_us: rec.now_us,
                    owner: rec.owner,
                    event_kind: Some(ev_kind),
                    category: DivergenceCategory::ExtraAction,
                    detail: format!(
                        "reducer predicted disable {:?} ({:#x}) with no live disable",
                        pred.disable_kind,
                        pred.disable_recipients.raw()
                    ),
                    violation: None,
                    coverage_gap: None,
                    reviewed_pr2: None,
                },
                atomics,
            );
        }

        // 5d. Refusal vs acceptance parity AND refusal-code equivalence.
        // Stop events can legitimately emit preemption refusals (`PreemptedByStop`/`EnableFailed`)
        // for an in-flight enable/disable while live reports those refusals on the preempted op.
        match (pred.refusal, live.live_refusal) {
            (Some(pr), Some(lr)) => {
                if !refusal_matches_live(pr, lr) {
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq,
                            release_id: rec.release_id,
                            now_us: rec.now_us,
                            owner: rec.owner,
                            event_kind: Some(ev_kind),
                            category: DivergenceCategory::OutcomeRefusalMismatch,
                            detail: format!(
                                "refusal code mismatch: pred={pr:?} live={lr:?} event={:?}",
                                rec.event
                            ),
                            violation: None,
                            coverage_gap: None,
                            reviewed_pr2: None,
                        },
                        atomics,
                    );
                }
            }
            (Some(pr), None)
                if matches!(rec.event, Some(Event::Stop { .. }))
                    && matches!(pr, RefusalCode::PreemptedByStop | RefusalCode::EnableFailed) => {}
            (Some(pr), None) => {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::OutcomeRefusalMismatch,
                        detail: format!(
                            "reducer refused ({pr:?}) while live accepted event={:?}",
                            rec.event
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
            (None, Some(LiveRefusalKind::EnableFailed))
                if matches!(rec.event, Some(Event::HandshakeResult { outcome: HandshakeOutcome::Failed | HandshakeOutcome::FaultReported { .. }, .. }))
                    && matches!(rec.post_drive_state, DriveState::FailedHold | DriveState::Fault) => {}
            (None, Some(lr)) => {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::OutcomeRefusalMismatch,
                        detail: format!(
                            "live refused ({lr:?}) while reducer accepted event={:?}",
                            rec.event
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
            (None, None) => {}
        }

        // 5e. EnableStart live vs reducer authorization parity.
        if matches!(rec.event, Some(Event::EnableStart { .. })) {
            let pred_started = !pred.enable_mask.is_empty();
            if pred_started != live.live_enable_started && pred.refusal.is_none() && live.live_refusal.is_none() {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: if pred_started {
                            DivergenceCategory::ExtraAction
                        } else {
                            DivergenceCategory::MissingAction
                        },
                        detail: format!(
                            "enable start mismatch: pred_started={pred_started} live_started={}",
                            live.live_enable_started
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
        }

        // 5f. MotionCommand live vs reducer authorization parity.
        if let Some(live_allowed) = live.live_motion_allowed {
            let pred_allowed = pred.motion_allowed.is_some_and(|m| !m.is_empty());
            if pred_allowed != live_allowed && pred.refusal.is_none() && live.live_refusal.is_none() {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::OutcomeRefusalMismatch,
                        detail: format!(
                            "motion admission mismatch: pred_allowed={pred_allowed} live_allowed={live_allowed}"
                        ),
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
        }

        // 5g. Stopped-hold contention escalation parity (only on `LockContended` hold checkpoints).
        if let Some(Event::WriteResult(wr)) = rec.event {
            if wr.kind == WriteKind::Hold
                && wr
                    .target_mask
                    .iter()
                    .any(|c| wr.outcomes[c as usize] == MotorWriteOutcome::LockContended)
            {
                let pred_escalated = !pred.contention_escalated.is_empty()
                    || self
                        .state
                        .as_ref()
                        .is_some_and(|st| st.devices[0].contention_escalated);
                if live.live_contention_escalated != pred_escalated {
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq,
                            release_id: rec.release_id,
                            now_us: rec.now_us,
                            owner: rec.owner,
                            event_kind: Some(ev_kind),
                            category: DivergenceCategory::OutcomeRefusalMismatch,
                            detail: format!(
                                "hold contention escalation mismatch: pred={pred_escalated} live={}",
                                live.live_contention_escalated
                            ),
                            violation: None,
                            coverage_gap: None,
                            reviewed_pr2: None,
                        },
                        atomics,
                    );
                }
            }
        }

        // 5h. Stopped hold mask comparison (LiveHoldCheckpoint — compares non-empty AND empty live masks).
        if matches!(rec.kind, ShadowRecordKind::CoverageGapOnly)
            && rec.event.is_none()
            && live.live_stopped
            && live.live_intent == TorqueIntent::On
        {
            let pred_hold = rec.predicted_hold_mask;
            let live_hold = live.live_hold_mask;
            if pred_hold != live_hold {
                let pred_only = pred_hold.difference(live_hold);
                let live_only = live_hold.difference(pred_hold);
                let all_live_only_verified_stale = pred_only.is_empty()
                    && !live_only.is_empty()
                    && live_only.is_subset_of(live.live_stale_held_mask)
                    && self.state.as_ref().is_some_and(|st| {
                        live_only.iter().all(|c| {
                            if c >= st.config.channel_count {
                                return false;
                            }
                            let ch_cfg = &st.config.channels[c as usize];
                            let rt = &st.joints[c as usize];
                            rt.had_valid_capture
                                && rt.last_sample_us.is_none_or(|ts| {
                                    !crate::torque::reducer::is_sample_fresh(
                                        ts,
                                        rec.now_us,
                                        ch_cfg.max_capture_age_us,
                                    )
                                })
                        })
                    });
                if all_live_only_verified_stale {
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq,
                            release_id: rec.release_id,
                            now_us: rec.now_us,
                            owner: rec.owner,
                            event_kind: Some(ev_kind),
                            category: DivergenceCategory::ReviewedPr2Only,
                            detail: format!(
                                "reviewed PR2 difference: live held stale target(s) {:#x} beyond capture age (pred={:#x} live={:#x})",
                                live_only.raw(),
                                pred_hold.raw(),
                                live_hold.raw()
                            ),
                            violation: None,
                            coverage_gap: None,
                            reviewed_pr2: Some(ReviewedPr2Kind::LiveHeldStaleTarget),
                        },
                        atomics,
                    );
                } else {
                    let cat = classify_mask_diff(pred_hold, live_hold);
                    self.push_divergence(
                        ShadowDivergenceEntry {
                            seq: rec.seq,
                            release_id: rec.release_id,
                            now_us: rec.now_us,
                            owner: rec.owner,
                            event_kind: Some(ev_kind),
                            category: cat,
                            detail: format!(
                                "hold mask mismatch: pred={:#x} live={:#x}",
                                pred_hold.raw(),
                                live_hold.raw()
                            ),
                            violation: None,
                            coverage_gap: None,
                            reviewed_pr2: None,
                        },
                        atomics,
                    );
                }
            }
        }
        if let Some(detail) =
            super::shadow_metrics::check_stop_and_grasp_parity(rec, self.state.as_deref())
        {
            if !super::shadow_parity::try_defer_stop_settle(
                &mut self.pending_stop_settle,
                rec,
                ev_kind,
            ) {
                self.push_divergence(
                    ShadowDivergenceEntry {
                        seq: rec.seq,
                        release_id: rec.release_id,
                        now_us: rec.now_us,
                        owner: rec.owner,
                        event_kind: Some(ev_kind),
                        category: DivergenceCategory::OutcomeRefusalMismatch,
                        detail,
                        violation: None,
                        coverage_gap: None,
                        reviewed_pr2: None,
                    },
                    atomics,
                );
            }
        }
        if let Some(mismatch) = super::shadow_parity::check_pr3_event_parity(
            rec, self.state.as_deref(), self.prev_state.as_deref(), self.enable_deadline_unverified,
        ) {
            self.push_divergence(
                ShadowDivergenceEntry {
                    seq: rec.seq, release_id: rec.release_id, now_us: rec.now_us, owner: rec.owner,
                    event_kind: Some(ev_kind), category: mismatch.category, detail: mismatch.detail,
                    violation: None, coverage_gap: mismatch.coverage_gap, reviewed_pr2: None,
                },
                atomics,
            );
        }
        if matches!(rec.event, Some(Event::HandshakeResult { outcome: HandshakeOutcome::Confirmed | HandshakeOutcome::Failed | HandshakeOutcome::FaultReported { .. }, .. })) {
            self.enable_deadline_unverified = false;
        }
    }

    fn snapshot(
        &self,
        atomics: &ShadowOverflowAtomics,
        active_owner: ShadowOwner,
        bb_written: u64,
        bb_dropped: u64,
    ) -> TorqueShadowDiagnostics {
        if !self.enabled {
            return TorqueShadowDiagnostics::disabled(active_owner);
        }
        let ring_dropped = atomics.ring_dropped_records.load(Ordering::Relaxed);
        let ring_ov = atomics.ring_overflow_events.load(Ordering::Relaxed);
        let staging_dropped = atomics.staging_dropped_records.load(Ordering::Relaxed);
        let staging_ov = atomics.staging_overflow_events.load(Ordering::Relaxed);
        let atomic_cutoff = Self::effective_atomic_cutoff(atomics);
        let first_unverifiable_seq = match (self.first_unverifiable_seq, atomic_cutoff) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
        let driver_staging_undrained_at_exit =
            atomics.driver_staging_undrained_at_exit.load(Ordering::Relaxed);
        let short_staging_drain_dropped =
            atomics.short_staging_drain_dropped.load(Ordering::Relaxed);
        let short_staging_drain_events =
            atomics.short_staging_drain_events.load(Ordering::Relaxed);
        let tail_unverifiable = atomics.tail_unverifiable.load(Ordering::Acquire);
        let interval_unverifiable = first_unverifiable_seq.is_some()
            || atomics.interval_unverifiable_mirror.load(Ordering::Acquire)
            || tail_unverifiable;

        TorqueShadowDiagnostics {
            enabled: true,
            owner: active_owner,
            events_processed: self.events_processed,
            comparisons_total: self.comparisons_total,
            unexplained_divergences_total: self.taxonomy.unexplained_total(),
            taxonomy: self.taxonomy,
            coverage_gaps_by_kind: self.coverage_gaps,
            comparisons_by_kind: self.comparisons_by_kind,
            ring: ShadowRingDiagnostics {
                capacity: SHADOW_RING_CAPACITY,
                ring_dropped_records: ring_dropped,
                ring_overflow_events: ring_ov,
                staging_dropped_records: staging_dropped,
                staging_overflow_events: staging_ov,
                first_unverifiable_seq,
                interval_unverifiable,
                driver_staging_undrained_at_exit,
                short_staging_drain_dropped,
                short_staging_drain_events,
                tail_unverifiable,
                blackbox_written: bb_written,
                blackbox_dropped: bb_dropped,
            },
            last_state: self.last_state,
            recent_divergences: self.recent_divergences.iter().cloned().collect(),
        }
    }
}

/// Set-difference mask divergence classifier:
/// - `pred` has bits missing in `live` AND `live` has extra bits not in `pred` -> `AuthorityRecipientMismatch`
/// - `pred` is a strict superset of `live` (`pred` predicted extra holds/actions) -> `ExtraAction`
/// - `live` is a strict superset of `pred` (`pred` missed actions live executed) -> `MissingAction`
#[inline]
fn classify_mask_diff(pred: ChannelMask, live: ChannelMask) -> DivergenceCategory {
    let pred_only = pred.raw() & !live.raw();
    let live_only = live.raw() & !pred.raw();
    if pred_only != 0 && live_only != 0 {
        DivergenceCategory::AuthorityRecipientMismatch
    } else if pred_only != 0 {
        DivergenceCategory::ExtraAction
    } else {
        DivergenceCategory::MissingAction
    }
}

#[inline]
fn refusal_matches_live(pred: RefusalCode, live: LiveRefusalKind) -> bool {
    matches!(
        (pred, live),
        (
            RefusalCode::TorqueOffWouldDrop
                | RefusalCode::RestGateTimeout
                | RefusalCode::RestEvidenceUnqualified
                | RefusalCode::HandReleaseNotAuthorized
                | RefusalCode::ReleaseEvidenceTimeout
                | RefusalCode::ActiveToolReleaseNotAuthorized,
            LiveRefusalKind::TorqueOffWouldDrop | LiveRefusalKind::ArmNotAtRestingPose,
        ) | (
            RefusalCode::EnableFailed | RefusalCode::ModeUnverified | RefusalCode::TimeoutMismatch,
            LiveRefusalKind::EnableFailed | LiveRefusalKind::Other,
        ) | (
            RefusalCode::DisableInProgress,
            LiveRefusalKind::DisableInProgress | LiveRefusalKind::BusyOrTransition,
        ) | (
            RefusalCode::FaultLatched
                | RefusalCode::ProtectiveLatched
                | RefusalCode::ThermalActive
                | RefusalCode::InternalFault
                | RefusalCode::ControlPanicSafeHold,
            LiveRefusalKind::FaultLatched | LiveRefusalKind::EStopActive,
        ) | (
            RefusalCode::PreemptedByStop | RefusalCode::PreemptedByProtective,
            LiveRefusalKind::EStopActive
                | LiveRefusalKind::FaultLatched
                | LiveRefusalKind::BusyOrTransition,
        ) | (
            RefusalCode::AlreadyEnabled | RefusalCode::NotEnabled | RefusalCode::ZeroWritesRefused,
            LiveRefusalKind::BusyOrTransition | LiveRefusalKind::Other,
        ) | (
            RefusalCode::RecipientMaskInvalid | RefusalCode::GroupOutOfRange,
            LiveRefusalKind::Unsupported | LiveRefusalKind::Other,
        )
    )
}

fn classify_rt_vs_off_mismatch(rt: &ActionSummary, reference: &ActionSummary) -> DivergenceCategory {
    if rt.disable_kind != reference.disable_kind {
        if rt.disable_kind.is_some() && reference.disable_kind.is_none() {
            DivergenceCategory::ExtraAction
        } else if rt.disable_kind.is_none() && reference.disable_kind.is_some() {
            DivergenceCategory::MissingAction
        } else {
            DivergenceCategory::AuthorityRecipientMismatch
        }
    } else if rt.disable_recipients != reference.disable_recipients {
        DivergenceCategory::AuthorityRecipientMismatch
    } else if rt.refusal != reference.refusal {
        DivergenceCategory::OutcomeRefusalMismatch
    } else if rt.hold_mask != reference.hold_mask {
        classify_mask_diff(rt.hold_mask, reference.hold_mask)
    } else {
        DivergenceCategory::CausalTimingOrder
    }
}

#[inline]
fn owner_to_u8(owner: ShadowOwner) -> u8 {
    match owner {
        ShadowOwner::Legacy => 0,
        ShadowOwner::Executor => 1,
    }
}

#[inline]
fn owner_from_u8(v: u8) -> ShadowOwner {
    match v {
        1 => ShadowOwner::Executor,
        _ => ShadowOwner::Legacy,
    }
}

/// Shared worker core separated from [`TorqueShadowHub`] so `"armd-torque-shadow"` holds only
/// `Arc<ShadowHubCore>` and NEVER keeps `TorqueShadowHub` alive via an `Arc` cycle.
struct ShadowHubCore {
    enabled: bool,
    active_owner: AtomicU8,
    overflow: Arc<ShadowOverflowAtomics>,
    bb_written: Arc<AtomicU64>,
    bb_dropped: Arc<AtomicU64>,
    consumer: Mutex<TorqueShadowConsumer>,
    published: Mutex<TorqueShadowDiagnostics>,
    wake_mu: Mutex<bool>,
    wake_cv: Condvar,
    stop: AtomicBool,
    retired_head: AtomicPtr<ShadowRuntimeInner>,
    retired_reclaimed: AtomicU64,
}

impl ShadowHubCore {
    #[inline]
    fn active_owner(&self) -> ShadowOwner {
        owner_from_u8(self.active_owner.load(Ordering::Acquire))
    }

    fn reclaim_retired(&self) {
        super::shadow_staging::reclaim_retired_driver_staging();
        let mut cur = self
            .retired_head
            .swap(std::ptr::null_mut(), Ordering::AcqRel);
        while !cur.is_null() {
            // SAFETY: each node was pushed once via `Box::into_raw` by `ShadowRuntime::drop`
            // and exclusively unlinked by the atomic `swap` above.
            let mut node = unsafe { Box::from_raw(cur) };
            cur = node.next_retired;
            if let Some(meta) = node.retired_tail.take() {
                let first_tail_seq = if meta.pending_len > 0 {
                    node.pending_inputs[meta.pending_head]
                        .map_or(meta.next_input_seq, |i| i.seq)
                } else {
                    meta.next_input_seq
                };
                if meta.driver_staging_undrained > 0 || meta.driver_staging_dropped > 0 {
                    self.overflow.record_driver_staging_exit_loss(
                        Some(first_tail_seq),
                        meta.driver_staging_undrained,
                        meta.driver_staging_dropped,
                    );
                } else if self.overflow.tail_unverifiable.load(Ordering::Acquire) {
                    self.overflow
                        .first_staging_loss_seq
                        .fetch_min(first_tail_seq, Ordering::Release);
                    self.overflow
                        .interval_unverifiable_mirror
                        .store(true, Ordering::Release);
                }
                let mut temp = ShadowRuntime {
                    enabled: true,
                    owner: meta.owner,
                    vendor: meta.vendor,
                    clock: ShadowClock { clock: None, origin: meta.clock_origin, last_now_us: meta.clock_last_now_us },
                    next_input_seq: meta.next_input_seq,
                    next_order_seq: meta.next_order_seq,
                    next_live_op_id: meta.next_live_op_id,
                    last_release_hold_mask: meta.last_release_hold_mask,
                    enable_binding: meta.enable_binding,
                    disable_binding: meta.disable_binding,
                    park_binding: meta.park_binding,
                    pending_head: meta.pending_head,
                    pending_len: meta.pending_len,
                    backlog: super::shadow_backlog::ShadowBacklogState::from_retired(meta.unresolved_losses),
                    inner: Some(node),
                    overflow: Arc::clone(&self.overflow),
                    hub: None,
                    deferred_mit_off_mask: ChannelMask::EMPTY,
                    tap_tracker: ShadowTapTracker::default(),
                    injected_fault: ShadowFaultInjection::None,
                };
                temp.flush_deferred_steps();
                drop(temp);
            } else {
                drop(node);
            }
            self.retired_reclaimed.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn drain_and_publish(&self) -> usize {
        self.reclaim_retired();
        if !self.enabled {
            return 0;
        }
        let mut c = self.consumer.lock().unwrap_or_else(|e| e.into_inner());
        let owner = self.active_owner();
        let n = c.drain(&self.overflow, owner);
        let snap = c.snapshot(
            &self.overflow,
            owner,
            self.bb_written.load(Ordering::Relaxed),
            self.bb_dropped.load(Ordering::Relaxed),
        );
        // Linearize publication strictly under the `consumer` lock so concurrent drains can never
        // overwrite a newer snapshot with an older one.
        *self.published.lock().unwrap_or_else(|e| e.into_inner()) = snap;
        n
    }

    /// Non-blocking drain variant for bounded shutdown paths: if a detached timed-out worker
    /// still holds `consumer`, returns immediately rather than blocking past the shutdown deadline.
    fn try_drain_and_publish(&self) -> usize {
        self.reclaim_retired();
        if !self.enabled {
            return 0;
        }
        let Ok(mut c) = self.consumer.try_lock() else {
            return 0;
        };
        let owner = self.active_owner();
        let n = c.drain(&self.overflow, owner);
        let snap = c.snapshot(
            &self.overflow,
            owner,
            self.bb_written.load(Ordering::Relaxed),
            self.bb_dropped.load(Ordering::Relaxed),
        );
        if let Ok(mut pub_snap) = self.published.try_lock() {
            *pub_snap = snap;
        }
        n
    }
}

impl Drop for ShadowHubCore {
    fn drop(&mut self) {
        self.reclaim_retired();
    }
}

/// Shared off-thread hub owned by `ArmSupervisor` (never locked on `armd-control`!).
///
/// Manages the dedicated `"armd-torque-shadow"` consumer thread, independently publishes
/// [`TorqueShadowDiagnostics`] for `GET /api/v1/diagnostics` without draining or touching disk,
/// and owns the decoupled `"armd-shadow-bb"` rotating writer channel.
pub struct TorqueShadowHub {
    core: Arc<ShadowHubCore>,
    worker: Mutex<Option<(JoinHandle<()>, Arc<(Mutex<bool>, Condvar)>)>>,
    /// Latched when `stop_and_flush_bounded` times out waiting for a worker so subsequent
    /// shutdown/Drop calls never mistake the empty worker slot for a completed worker.
    worker_timed_out: AtomicBool,
}

impl TorqueShadowHub {
    fn disabled(overflow: Arc<ShadowOverflowAtomics>) -> Self {
        Self {
            core: Arc::new(ShadowHubCore {
                enabled: false,
                active_owner: AtomicU8::new(owner_to_u8(ShadowOwner::Legacy)),
                overflow,
                bb_written: Arc::new(AtomicU64::new(0)),
                bb_dropped: Arc::new(AtomicU64::new(0)),
                consumer: Mutex::new(TorqueShadowConsumer::new_disabled()),
                published: Mutex::new(TorqueShadowDiagnostics::disabled(ShadowOwner::Legacy)),
                wake_mu: Mutex::new(false),
                wake_cv: Condvar::new(),
                stop: AtomicBool::new(false),
                retired_head: AtomicPtr::new(std::ptr::null_mut()),
                retired_reclaimed: AtomicU64::new(0),
            }),
            worker: Mutex::new(None),
            worker_timed_out: AtomicBool::new(false),
        }
    }

    fn enabled(
        rx: Consumer<ShadowRecord>,
        state: Box<TorqueState>,
        overflow: Arc<ShadowOverflowAtomics>,
        owner: ShadowOwner,
        clock_origin: Instant,
        consumer_clock: Option<Arc<dyn DriverClock>>,
        stop_settle_max_us: u64,
    ) -> Self {
        let consumer = TorqueShadowConsumer::new_enabled(rx, state, clock_origin, consumer_clock, stop_settle_max_us);
        let initial_snap = consumer.snapshot(&overflow, owner, 0, 0);
        Self {
            core: Arc::new(ShadowHubCore {
                enabled: true,
                active_owner: AtomicU8::new(owner_to_u8(owner)),
                overflow,
                bb_written: Arc::new(AtomicU64::new(0)),
                bb_dropped: Arc::new(AtomicU64::new(0)),
                consumer: Mutex::new(consumer),
                published: Mutex::new(initial_snap),
                wake_mu: Mutex::new(false),
                wake_cv: Condvar::new(),
                stop: AtomicBool::new(false),
                retired_head: AtomicPtr::new(std::ptr::null_mut()),
                retired_reclaimed: AtomicU64::new(0),
            }),
            worker: Mutex::new(None),
            worker_timed_out: AtomicBool::new(false),
        }
    }

    fn retire_runtime_inner(&self, boxed: Box<ShadowRuntimeInner>) {
        let raw = Box::into_raw(boxed);
        loop {
            let head = self.core.retired_head.load(Ordering::Acquire);
            // SAFETY: `raw` is uniquely owned here before publishing into the Treiber stack.
            unsafe {
                (*raw).next_retired = head;
            }
            if self
                .core
                .retired_head
                .compare_exchange_weak(head, raw, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                break;
            }
        }
        // Strictly lock-free: do NOT call `wake()` (which attempts `wake_mu.try_lock()`) from
        // `Drop` on `armd-control`. The off-thread worker reclaims on its next poll or shutdown.
    }
    /// Test-only counter of retired `ShadowRuntimeInner` allocations reclaimed off-thread.
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_retired_reclaimed_count(&self) -> u64 {
        self.core.retired_reclaimed.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.core.enabled
    }

    #[inline]
    pub fn overflow_atomics(&self) -> &Arc<ShadowOverflowAtomics> {
        &self.core.overflow
    }

    /// Lock-free staging-loss latch usable without holding `SupervisorInner` (e.g. when a
    /// post-panic helper thread cannot acquire `inner.try_write()` or finds `detached`).
    #[inline]
    pub fn record_contended_staging_loss(&self, dropped: u64) {
        if !self.core.enabled || dropped == 0 {
            return;
        }
        let cutoff = self
            .core
            .overflow
            .last_allocated_seq
            .load(Ordering::Acquire)
            .saturating_add(1);
        self.core.overflow.record_staging_loss(cutoff, dropped);
    }

    /// Rebind consumer SPSC endpoint and reducer `TorqueState` on driver mount/remount while
    /// preserving session-wide overflow latches, sequence continuity, counters, and blackbox sink.
    pub fn reinit_consumer_preserving_session(
        &self,
        rx: Consumer<ShadowRecord>,
        state: Box<TorqueState>,
        next_expected_seq: u64,
        clock_origin: Instant,
        consumer_clock: Option<Arc<dyn DriverClock>>,
    ) {
        if !self.core.enabled {
            return;
        }
        let mut c = self.core.consumer.lock().unwrap_or_else(|e| e.into_inner());
        let prev_state = state.clone();
        c.rx = Some(rx);
        c.state = Some(state);
        c.prev_state = Some(prev_state);
        c.expected_seq = next_expected_seq;
        c.pending_disable = None;
        c.pending_stop_settle = None;
        c.enable_deadline_unverified = false;
        c.clock_origin = clock_origin;
        c.consumer_clock = consumer_clock;
        let owner = self.core.active_owner();
        let snap = c.snapshot(
            &self.core.overflow,
            owner,
            self.core.bb_written.load(Ordering::Relaxed),
            self.core.bb_dropped.load(Ordering::Relaxed),
        );
        *self.core.published.lock().unwrap_or_else(|e| e.into_inner()) = snap;
    }

    /// Test-only consumer clock injection for idle stop-settle expiry verification.
    #[doc(hidden)]
    pub fn set_consumer_clock_for_test(
        &self,
        clock: Option<Arc<dyn DriverClock>>,
        origin_override: Option<Instant>,
    ) {
        if !self.core.enabled {
            return;
        }
        let mut c = self.core.consumer.lock().unwrap_or_else(|e| e.into_inner());
        c.consumer_clock = clock;
        if let Some(o) = origin_override {
            c.clock_origin = o;
        }
    }

    /// Lock-free active owner update (never acquires comparator mutex or waits on disk I/O).
    #[inline]
    pub fn set_owner(&self, owner: ShadowOwner) {
        self.core
            .active_owner
            .store(owner_to_u8(owner), Ordering::Release);
    }

    /// Attach a dedicated `bb_shadow.jsonl` file inside `dir` (opens the file inside the
    /// decoupled `"armd-shadow-bb"` thread so startup/primary `bb.jsonl` never waits on shadow disk I/O).
    pub fn attach_blackbox_dir(&self, dir: &Path, boot: u64, start: Instant) -> io::Result<()> {
        if !self.core.enabled {
            return Ok(());
        }
        let q = ShadowBbQueue::spawn_dir(
            dir.join(SHADOW_BB_FILE),
            boot,
            start,
            Arc::clone(&self.core.bb_written),
            Arc::clone(&self.core.bb_dropped),
        )?;
        let mut c = self.core.consumer.lock().unwrap_or_else(|e| e.into_inner());
        c.bb_queue = Some(q);
        Ok(())
    }

    /// Attach a custom [`ShadowBlackBoxSink`] behind the decoupled `"armd-shadow-bb"` writer thread.
    pub fn attach_blackbox_sink(
        &self,
        sink: Box<dyn ShadowBlackBoxSink>,
        boot: u64,
        start: Instant,
    ) {
        if !self.core.enabled {
            return;
        }
        if let Ok(q) = ShadowBbQueue::spawn(
            sink,
            boot,
            start,
            Arc::clone(&self.core.bb_written),
            Arc::clone(&self.core.bb_dropped),
        ) {
            let mut c = self.core.consumer.lock().unwrap_or_else(|e| e.into_inner());
            c.bb_queue = Some(q);
        }
    }

    /// Spawn the dedicated `"armd-torque-shadow"` off-thread consumer (idempotent; no-op when disabled).
    /// Holds only `Arc<ShadowHubCore>` so dropping `TorqueShadowHub` stops & joins cleanly.
    pub fn start_worker(self: &Arc<Self>) -> io::Result<()> {
        if !self.core.enabled {
            return Ok(());
        }
        let mut slot = self.worker.lock().unwrap_or_else(|e| e.into_inner());
        if slot.is_some() {
            return Ok(());
        }
        let core = Arc::clone(&self.core);
        let done = Arc::new((Mutex::new(false), Condvar::new()));
        let done_bg = Arc::clone(&done);
        let jh = thread::Builder::new()
            .name("armd-torque-shadow".into())
            .spawn(move || {
                while !core.stop.load(Ordering::Acquire) {
                    core.drain_and_publish();
                    let guard = core.wake_mu.lock().unwrap_or_else(|e| e.into_inner());
                    if !core.stop.load(Ordering::Acquire) {
                        let _ = core.wake_cv.wait_timeout(guard, Duration::from_millis(20));
                    }
                }
                core.drain_and_publish();
                let mut g = done_bg.0.lock().unwrap_or_else(|e| e.into_inner());
                *g = true;
                done_bg.1.notify_all();
            })?;
        *slot = Some((jh, done));
        self.worker_timed_out.store(false, Ordering::Release);
        Ok(())
    }

    /// True if the dedicated background consumer thread has been started.
    pub fn has_worker(&self) -> bool {
        self.worker
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .is_some()
    }

    /// Non-blocking wakeup signal for the dedicated consumer thread.
    pub fn wake(&self) {
        if !self.core.enabled {
            return;
        }
        if let Ok(mut flag) = self.core.wake_mu.try_lock() {
            *flag = true;
            self.core.wake_cv.notify_one();
        }
    }

    /// Drain all queued SPSC records and publish the updated [`TorqueShadowDiagnostics`] snapshot.
    /// Safe to call off the control thread (worker loop, shutdown drain, or tests); NEVER blocks on disk I/O.
    pub fn drain_now(&self) -> usize {
        self.core.drain_and_publish()
    }

    /// Read the latest published diagnostics snapshot WITHOUT acquiring the comparator lock,
    /// WITHOUT draining the ring on the caller thread, and WITHOUT performing disk I/O, while
    /// overlaying fresh lock-free atomic owner & overflow/loss watermarks.
    pub fn snapshot(&self) -> TorqueShadowDiagnostics {
        let active_owner = self.core.active_owner();
        if !self.core.enabled {
            return TorqueShadowDiagnostics::disabled(active_owner);
        }
        let mut snap = self
            .core
            .published
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        snap.owner = active_owner;

        let atomics = &self.core.overflow;
        snap.ring.ring_dropped_records = atomics.ring_dropped_records.load(Ordering::Relaxed);
        snap.ring.ring_overflow_events = atomics.ring_overflow_events.load(Ordering::Relaxed);
        snap.ring.staging_dropped_records = atomics.staging_dropped_records.load(Ordering::Relaxed);
        snap.ring.staging_overflow_events = atomics.staging_overflow_events.load(Ordering::Relaxed);
        snap.ring.driver_staging_undrained_at_exit =
            atomics.driver_staging_undrained_at_exit.load(Ordering::Relaxed);
        snap.ring.short_staging_drain_dropped =
            atomics.short_staging_drain_dropped.load(Ordering::Relaxed);
        snap.ring.short_staging_drain_events =
            atomics.short_staging_drain_events.load(Ordering::Relaxed);
        snap.ring.tail_unverifiable =
            snap.ring.tail_unverifiable || atomics.tail_unverifiable.load(Ordering::Acquire);
        snap.ring.blackbox_written = self.core.bb_written.load(Ordering::Relaxed);
        snap.ring.blackbox_dropped = self.core.bb_dropped.load(Ordering::Relaxed);
        let atomic_cutoff = TorqueShadowConsumer::effective_atomic_cutoff(atomics);
        snap.ring.first_unverifiable_seq = match (snap.ring.first_unverifiable_seq, atomic_cutoff) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
        snap.ring.interval_unverifiable = snap.ring.interval_unverifiable
            || snap.ring.tail_unverifiable
            || snap.ring.first_unverifiable_seq.is_some()
            || atomics.interval_unverifiable_mirror.load(Ordering::Acquire);
        snap
    }

    /// Test-only: return `(enforced, dispatch_attempt_id, dispatch_attribution)` from the last
    /// consumed verifiable `ShadowRecord`.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn test_last_record_provenance(
        &self,
    ) -> Option<(bool, u64, super::shadow_dispatch::DispatchAttribution)> {
        self.core
            .consumer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .last_record_provenance
    }

    /// Stop the consumer worker and flush queued shadow records + `bb_shadow.jsonl` under ONE
    /// single overall wall-clock deadline (`timeout`). Never blocks beyond `timeout` even if a
    /// comparator or disk sink is delayed.
    pub fn stop_and_flush_bounded(&self, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        self.core.stop.store(true, Ordering::Release);
        {
            let mut flag = self.core.wake_mu.lock().unwrap_or_else(|e| e.into_inner());
            *flag = true;
            self.core.wake_cv.notify_all();
        }
        let worker_entry = self
            .worker
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take();
        let mut worker_finished = true;
        if let Some((jh, worker_done)) = worker_entry {
            let mut g = worker_done.0.lock().unwrap_or_else(|e| e.into_inner());
            while !*g {
                let rem = deadline.saturating_duration_since(Instant::now());
                if rem.is_zero() {
                    break;
                }
                let (next, res) = worker_done
                    .1
                    .wait_timeout(g, rem)
                    .unwrap_or_else(|e| e.into_inner());
                g = next;
                if res.timed_out() {
                    break;
                }
            }
            worker_finished = *g;
            drop(g);
            if worker_finished {
                let _ = jh.join();
            } else {
                self.worker_timed_out.store(true, Ordering::Release);
            }
        }
        if worker_finished && !self.worker_timed_out.load(Ordering::Acquire) {
            self.core.try_drain_and_publish();
        }
        let done_opt = if let Ok(mut c) = self.core.consumer.try_lock() {
            c.write_bb_summary(&self.core.overflow, self.core.active_owner());
            c.bb_queue.take().map(|q| q.done)
        } else {
            None
        };
        if let Some(done) = done_opt {
            let mut g = done.0.lock().unwrap_or_else(|e| e.into_inner());
            while !*g {
                let rem = deadline.saturating_duration_since(Instant::now());
                if rem.is_zero() {
                    break;
                }
                let (next, res) = done
                    .1
                    .wait_timeout(g, rem)
                    .unwrap_or_else(|e| e.into_inner());
                g = next;
                if res.timed_out() {
                    break;
                }
            }
        }
    }

    /// Request bounded stop of the background worker (never blocks on a slow disk sink).
    pub fn stop_worker(&self) {
        self.stop_and_flush_bounded(Duration::ZERO);
    }
}

impl Drop for TorqueShadowHub {
    fn drop(&mut self) {
        self.stop_and_flush_bounded(Duration::ZERO);
    }
}

// =========================================================================
// Unit Tests
// =========================================================================

#[cfg(test)]
#[path = "shadow_tests.rs"]
mod tests;
