//! Real-time driver capabilities. The release owner grants allowances and drivers
//! enforce them at their I/O boundary.

use std::time::{Duration, Instant};

use super::{ArmDriver, ArmDriverError, JointTarget, TorqueOutcome, TorqueProgress, TxBatchOutcome};
use crate::model::JointState;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoUnit {
    CanFrame,
    SerialTransaction,
    UdpPacket,
}

pub(crate) const RECOVERY_DISARM_REQUIRED: &str = "FEETECH_POSITION_INHIBITED_DISARM_REQUIRED";
pub(crate) const RECOVERY_REST_REQUIRED: &str = "FEETECH_POSITION_INHIBITED_REST_REQUIRED";
pub(crate) const RECOVERY_UNCONFIRMED: &str = "FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED";

/// Owner authorization for a whole-arm measured preseed during inhibit recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecoveryPreseedAuthorization {
    pub inhibit_mask: u64,
    pub stop_generation: u64,
}

/// TX classes declared for release capacity analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum ExemptTxClass {
    WatchdogContinuity,
    RequestedDisable,
    ClientParkDisable,
    DisableProbe,
    ProtectiveDisable,
}

impl ExemptTxClass {
    pub const COUNT: usize = 5;
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ExemptTxBound {
    pub max_attempts: u16,
    /// Whether this class can exceed the owner's TX cutoff. Driver-local
    /// deadlines and authorization checks still apply.
    pub may_cross_cutoff: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct RtIoBounds {
    pub unit: IoUnit,
    pub max_tx_per_release: u16,
    pub max_rx_per_release: u16,
    pub worst_unit_time: Duration,
    pub axis_watchdog: Option<Duration>,
    pub stall_limit: Duration,
    pub evidence_reads_required: u8,
    /// Indexed by `ExemptTxClass`. These are capacity declarations based on
    /// the driver paths, for use when sizing a release. Zero means unavailable.
    pub exempt_tx: [ExemptTxBound; ExemptTxClass::COUNT],
}

/// Original 50 Hz owner grid point in the receiving clock domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReleaseSchedule {
    pub index: u64,
    pub scheduled_at: Instant,
    pub cutoff: Instant,
}

#[derive(Debug, Clone, Copy)]
pub struct ReleaseIo {
    pub release_seq: u64,
    /// Absolute cutoff in the driver's monotonic clock domain.
    pub tx_cutoff: Instant,
    pub rx_remaining: u16,
    pub tx_remaining: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReleaseIoUsed {
    pub rx: u16,
    pub tx: u16,
    /// Whether the driver observed an empty input queue.
    pub rx_drained: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TorqueReg {
    On,
    Off,
    Unknown,
}

/// A per-axis result from the pre-ready startup survey.
///
/// `Silent` is deliberately distinct from an answered query whose torque state
/// is unknown: the former has no attributable reply, while the latter has a
/// matched reply or identified passive observation with unknown torque.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AxisProbe {
    /// This adapter cannot survey the axis.
    Unknown,
    Silent,
    Answered {
        torque: TorqueReg,
        fault: Option<u8>,
        /// Driver-verified control mode, when the adapter has one.
        mode: Option<VerifiedMode>,
        position_fresh: bool,
        at: Instant,
    },
}

/// The mode value is adapter-defined, but must only be populated after a
/// verified mode readback. Keeping the wire value opaque avoids duplicating
/// mode tables across adapters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VerifiedMode {
    pub value: u8,
    /// Time of the readback that verified the value.
    pub verified_at: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProbeFailure {
    Deadline,
    Transport,
    Incomplete,
}

/// Bounded accounting for one startup survey. `complete == false` and
/// `failure.is_some()` describe probe failure/incomplete coverage; they are not
/// represented as per-axis silence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProbeReport {
    /// True if the survey attempted active status queries or observed the
    /// simulator state stream through the deadline to establish silence.
    pub queried: bool,
    /// Status transmission attempts, including failed submissions.
    pub tx: u16,
    pub rx: u16,
    pub complete: bool,
    pub failure: Option<ProbeFailure>,
    /// Attributable startup telemetry showed motion during this survey.
    pub measured_motion: bool,
    /// Axes (bit per axis) whose startup reads gave no valid reply: missing,
    /// malformed or a nonzero servo status. Their torque state is unproven.
    pub unanswered: u64,
}

impl ProbeReport {
    pub const PASSIVE: Self = Self {
        queried: false,
        tx: 0,
        rx: 0,
        complete: true,
        failure: None,
        measured_motion: false,
        unanswered: 0,
    };
}

/// Attributable post-TX torque-state observation. Sequence numbers share a
/// driver-local ordering. For requestless feedback, `request_seq` identifies
/// the causal observation or the acknowledged state transition. Equality with
/// the TX sequence is valid when the observation acknowledges applied state
/// with that sequence. A write receipt alone carries no evidence.
#[derive(Debug, Clone, Copy)]
pub struct TorqueEvidence {
    pub state: TorqueReg,
    pub request_seq: u64,
    pub last_torque_tx_seq: u64,
    pub at: Option<Instant>,
    pub reads: u8,
}

impl TorqueEvidence {
    pub const UNKNOWN: Self = Self {
        state: TorqueReg::Unknown,
        request_seq: 0,
        last_torque_tx_seq: 0,
        at: None,
        reads: 0,
    };
}

/// Per-adapter scheduled all-axis feedback round accounting (zero allocation).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FeedbackRoundStats {
    pub rounds_complete: u64,
    pub rounds_failed: u64,
    pub last_failure_at: Option<Instant>,
}

/// Bounded, zero-allocation driver snapshot of one position inhibit latch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisPositionInhibit {
    pub joint: u8,
    pub motor_id: u16,
    pub reason: crate::model::PositionInhibitReason,
    pub latched_status_bits: u8,
    pub live_status_bits: u8,
    pub last_attributable_torque: TorqueReg,
    pub last_torque_at: Option<Instant>,
    pub sample_source: crate::model::TorqueSampleSource,
    pub triggering_release: u64,
}

/// Bounded, zero-allocation driver snapshot of one isolated (silent) axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisIsolationState {
    pub joint: u8,
    pub motor_id: u16,
    pub consecutive_clean_misses: u8,
    pub last_sample_at: Option<Instant>,
}

/// Admission metrics reported by a real-time driver (e.g. Feetech goal-write closure overruns).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RtAdmissionMetrics {
    pub goal_write_overruns: u64,
    pub goal_write_overrun_limit: Option<u64>,
    pub max_goal_acceptance_us: Option<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopOutput {
    Sent { mask: u64 },
    Deferred { unsent_mask: u64 },
    Stalled { axis: u8 },
    /// The release owner services the axes in `external_mask` separately.
    /// The other fields describe the axes serviced by this stop call.
    External {
        external_mask: u64,
        sent_mask: u64,
        unsent_mask: u64,
        stalled_axis: Option<u8>,
    },
}

pub trait RtDriverExt {
    /// Minimum ordinary TX grant needed for continuous output and feedback.
    fn min_tx_per_release(&self) -> u32 {
        0
    }

    fn rt_io_bounds(&self) -> RtIoBounds;

    /// Starts a fresh release. The owner must call this once per owner release.
    /// Each TX started, including a failed attempt, and each
    /// RX unit processed or discarded consumes an allowance. A zero allowance
    /// permits no new budgeted I/O. Exempt classes follow existing driver arbitration.
    fn begin_release(&mut self, io: ReleaseIo);

    /// Whether this adapter consumes Feetech grid slots and reports the
    /// exact per-axis motion transmit mask for those slots.
    fn supports_feetech_release_schedule(&self) -> bool {
        false
    }

    /// Supplies the fixed owner grid point after opening the release.
    fn set_release_schedule(&mut self, _schedule: Option<ReleaseSchedule>) {}

    /// Last release schedule index staged on this adapter, if schedule mode is active.
    fn last_release_schedule_index(&self) -> Option<u64> {
        None
    }

    /// Services adapter work after the owner's last output call and before
    /// end_release, including an idle release. The owner stages a cutoff no
    /// later than the initial release cutoff through
    /// [`ArmDriver::set_tx_release_deadline`]. The adapter must apply the
    /// staged cutoff to both RX and TX in this hook. The owner tightens the
    /// remaining allowances for both, setting them to zero if it blocks I/O.
    /// Before each operation the adapter must independently check its live
    /// stop/authorization gates, cutoff and allowance at the I/O boundary.
    /// All I/O here is budgeted. No exempt operations are permitted.
    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        Ok(())
    }

    /// Reserve scheduled post-output slots for a rest-qualified ProcessExit.
    /// The cutoff is in the driver's clock domain. Admission performs no I/O.
    fn begin_scheduled_shutdown(&mut self, _deadline: Instant, _lease_gen: Option<u64>) -> bool {
        false
    }

    fn scheduled_shutdown_pending(&self) -> bool {
        false
    }

    fn cancel_scheduled_shutdown(&mut self) {}

    /// Metered service restricted to the owner's deferred shutdown request.
    fn service_scheduled_shutdown(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    /// Refreshes cached disarm evidence for a deferred shutdown commit under the same
    /// release-tail allowance and cutoff as `service_post_output`. Only read transactions
    /// are permitted, including when an E-stop is already latched.
    fn service_shutdown_disarm_reads(&mut self) -> Result<(), ArmDriverError> {
        Ok(())
    }

    /// Reports consumption and clears the TX cutoff.
    fn end_release(&mut self) -> ReleaseIoUsed;

    /// Cumulative release usage for adapters that own the meter.
    fn metered_release_usage(&self) -> Option<(u16, u16)> {
        None
    }

    /// Tightens the current release allowance. Returns true when handled by the adapter.
    fn tighten_release_allowance(&mut self, _rx_remaining: u16, _tx_remaining: u16) -> bool {
        false
    }

    /// Optional feedback operation specific to executor Step 2. The owner has
    /// synchronized the release allowance and translated the feedback deadline.
    fn read_executor_step2_feedback(
        &mut self,
        _out: &mut Vec<JointState>,
        _deadline: Instant,
    ) -> Option<Result<(u16, bool), ArmDriverError>> {
        None
    }

    /// Copies evidence for the axes that fit in the caller's buffer.
    /// This method performs no I/O and does not allocate.
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize;

    /// Scheduled all-axis feedback round accounting snapshot (zero allocation).
    /// Unscheduled polls and intentional subsets are neutral and do not update this.
    fn feedback_round_stats(&self) -> Option<FeedbackRoundStats> {
        None
    }

    /// If every axis has fresh attributable torque-off evidence received strictly
    /// after `since` (in the driver's monotonic clock domain), returns the
    /// earliest expiry (`min_axis(at + TORQUE_FRESH)`) in the driver's clock domain.
    fn startup_all_off_verified_since(&self, _since: Instant) -> Option<Instant> {
        None
    }

    /// Axes that meet any adapter-specific survey witness requirements for hold.
    fn startup_survey_hold_mask(&self) -> u64 {
        u64::MAX
    }

    /// Enters detached startup SAFE-HOLD after the read-only survey.
    fn begin_startup_hold_tracking(&mut self) {}

    /// Polls axes without hold output or a protected live witness this release.
    /// Only the eligible stale-survey subset may seed new hold evidence.
    /// Returns the mask of successfully dispatched polls in that subset.
    fn poll_startup_hold(&mut self, _unheld: u64, _eligible: u64, _cutoff: Instant) -> u64 {
        0
    }

    /// Axes with fresh On evidence after measured hold or an initial status poll.
    /// Never uses the startup survey or the normal torque request evidence.
    fn startup_hold_on_mask(&self) -> u64 {
        0
    }

    /// Whether this adapter relies on vendor documentation without hardware qualification.
    fn doc_based_unqualified(&self) -> bool { false }

    /// Performs a bounded, pre-ready startup survey into caller-owned storage.
    ///
    /// Call on the writer before readiness, outside an owner release and
    /// without a concurrent survey. Supply one output slot per configured axis.
    /// The default has no fresh startup evidence and performs no I/O.
    fn startup_probe(&mut self, _deadline: Instant, out: &mut [AxisProbe]) -> ProbeReport {
        out.fill(AxisProbe::Unknown);
        ProbeReport::PASSIVE
    }

    /// Services stop output subject to the release allowance and the final
    /// transport authorization check.
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError>;

    /// Static support for durable position inhibit latches, including when the mask is empty.
    fn supports_position_inhibits(&self) -> bool {
        false
    }

    /// Copies active per-axis position inhibit latches into `out` (no I/O, zero heap alloc).
    fn position_inhibits_into(&self, out: &mut [Option<AxisPositionInhibit>]) -> usize {
        out.fill(None);
        0
    }

    /// Bitmask of axes with an active durable position inhibit latch.
    fn position_inhibit_mask(&self) -> u64 {
        0
    }

    /// Copies isolated (silent) axes into `out` (no I/O, zero heap alloc).
    fn isolated_axes_into(&self, out: &mut [Option<AxisIsolationState>]) -> usize {
        out.fill(None);
        0
    }

    /// Bitmask of axes currently isolated due to consecutive clean silence.
    fn isolated_axis_mask(&self) -> u64 {
        0
    }

    /// Optional RT admission metrics (such as goal-write closure overrun counts).
    fn rt_admission_metrics(&self) -> Option<RtAdmissionMetrics> {
        None
    }

    /// Copies live motor status into bounded caller storage for inhibit reporting.
    fn position_status_into(&self, _out: &mut [u8]) -> usize {
        0
    }

    /// Begins an authorized recovery job. Implementations that defer preseed
    /// retain this authorization with the job through physical egress.
    fn begin_recovery_preseed(
        &mut self,
        _authorization: RecoveryPreseedAuthorization,
    ) -> Option<Result<TorqueProgress, ArmDriverError>> {
        None
    }

    /// Revalidates recovery prerequisites at preseed egress under the same owner authority.
    /// Returns `Ok(())` when whole-arm measured-position preseed may proceed.
    fn check_recovery_preseed_egress(&self) -> Result<(), &'static str> {
        Ok(())
    }

    /// Clears inhibited axes ONLY after owner-authorized whole-arm recovery confirmation
    /// (two distinct fresh attributable On samples per axis and no intervening adverse status).
    fn confirm_recovery_clear_inhibits(&mut self, _expected_mask: u64) -> bool {
        false
    }
}

impl dyn ArmDriver + '_ {
    pub(crate) fn release_budget_consumed(&self) -> (u16, u16) {
        self.rt_ext()
            .and_then(RtDriverExt::metered_release_usage)
            .unwrap_or_else(|| self.tx().release_budget_consumed())
    }

    pub(crate) fn sync_release_budget_limits(&mut self, rx_remaining: u16, tx_remaining: u16) {
        if !self.rt_ext_mut().is_some_and(|rt| {
            rt.tighten_release_allowance(rx_remaining, tx_remaining)
        }) {
            self.tx_mut().sync_release_budget_limits(rx_remaining, tx_remaining);
        }
    }
}

pub fn fault_for_tx(outcome: TxBatchOutcome, unit: IoUnit) -> Option<&'static str> {
    match (outcome, unit) {
        (TxBatchOutcome::Expired { .. }, IoUnit::CanFrame) => Some("CAN_TX_STALLED"),
        (TxBatchOutcome::Expired { .. }, _) => Some("DRIVER_WRITE_FAILED"),
        _ => None,
    }
}

#[cfg(any(test, feature = "testing"))]
pub mod testing;
