use std::sync::Arc;
use axum::{extract::State, Json};
use serde::Serialize;

use crate::supervisor::ArmSupervisor;

/// `RouteOwnership::LegacyOnly` endpoints published by `GET /api/v1/owner/status` directly from
/// the unified route registry so clients can gate legacy-only controls without hard-coding routes.
#[derive(Debug, Clone, Serialize)]
pub struct LegacyOnlyRoutes {
    pub rest: &'static [&'static str],
    pub ws: &'static [&'static str],
}

/// Ungated owner status returned by `GET /api/v1/owner/status`.
#[derive(Debug, Clone, Serialize)]
pub struct OwnerStatusResponse {
    pub feetech_qualification: bool,
    pub effective_owner: &'static str,
    pub owner_state: &'static str,
    pub owner_reason: &'static str,
    pub is_fallback: bool,
    pub detached_safe_hold: bool,
    pub alias_reason: Option<&'static str>,
    pub source_file: Option<std::path::PathBuf>,
    pub source_key: Option<&'static str>,
    pub start_state: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub startup_notice: Option<&'static str>,
    /// Recoverable startup condition, e.g. a torque-off joint away from the resting pose.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub startup_warning: Option<String>,
    pub safe_hold_state: &'static str,
    pub safe_hold_reason: Option<&'static str>,
    /// "available" or the current refusal code while SAFE-HOLD owns the driver.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub safe_hold_release: Option<&'static str>,
    pub hold_unconfirmed: bool,
    pub bus_loss_latched: bool,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub torque_unproven: bool,
    pub thermal_state: &'static str,
    pub unheld_axis_mask: u64,
    pub hung_worker: bool,
    pub writer_hung: bool,
    pub timeout_restore: Option<serde_json::Value>,
    pub legacy_only_routes: LegacyOnlyRoutes,
}

/// GET /api/v1/owner/status (read-only, never gated by `OWNER_FAILED`, `OWNER_TRANSFERRING`, or
/// `internal_fault_fenced()`).
pub async fn get_owner_status(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Json<OwnerStatusResponse> {
    let (effective, reason, endpoint) = supervisor.owner_routing_snapshot();
    let owner_str = effective.as_str();
    use crate::supervisor::WriterEndpoint;
    let startup = supervisor.legacy_safe_hold_control();
    let (hold, detached_endpoint) = match endpoint {
        WriterEndpoint::DetachedSafeHold { safe_hold, .. } => (safe_hold, true),
        WriterEndpoint::Executor(handle) => (handle.safe_hold_control(), false),
        WriterEndpoint::Legacy { safe_hold, .. } => (safe_hold, false),
        WriterEndpoint::Transferring => (startup.clone(), false),
    };
    let active = hold.is_active();
    let exited = hold.is_exited();
    let detached = !exited && (detached_endpoint || active);
    let source = startup.startup_owner_source.get();
    let restore = startup.startup_timeout_restore.get();
    use crate::rt_core::executor::start_state::StartState;
    use crate::rt_core::safe_hold::SafeHoldReason;
    let start_state = startup.start_state();
    let starting_writer = (effective == crate::model::EffectiveOwner::Transferring)
        .then(|| startup.starting_writer.load_full())
        .flatten();
    let writer_hung = hold.writer_hung()
        || starting_writer.as_ref().is_some_and(|progress| progress.hung());
    let hold_reason = match hold.reason() {
        SafeHoldReason::None => None,
        SafeHoldReason::ControlPanic => Some("control_panic"),
        SafeHoldReason::TeardownWhileEnergized => Some("teardown_while_energized"),
        SafeHoldReason::StartupTimeoutLoser => Some("startup_timeout"),
        SafeHoldReason::HandbackStalled => Some("handback_stalled"),
        SafeHoldReason::SessionUncertainState => Some("session_uncertain_state"),
        SafeHoldReason::StartupEnergized => Some("startup_energized"),
        SafeHoldReason::FeetechGoalMismatch => Some(crate::driver::FEETECH_GOAL_MISMATCH),
    };
    Json(OwnerStatusResponse {
        feetech_qualification: supervisor.feetech_qualification(),
        effective_owner: owner_str,
        owner_state: owner_str,
        owner_reason: reason.as_str(),
        is_fallback: reason.is_fallback() || effective == crate::model::EffectiveOwner::Failed,
        detached_safe_hold: detached,
        alias_reason: source.and_then(|source| source.alias_reason),
        source_file: source.and_then(|source| source.file.clone()),
        source_key: source.and_then(|source| source.key),
        start_state: if start_state != StartState::Unclassified {
            start_state.as_str()
        } else if restore.is_some_and(|report| report.disarmed_confirmed) {
            "disarmed_confirmed"
        } else {
            "unclassified"
        },
        startup_notice: startup.startup_notice(),
        startup_warning: startup.startup_warning.get().cloned(),
        safe_hold_state: if exited {
            "exited"
        } else if active {
            "active"
        } else if detached {
            "pending"
        } else {
            "inactive"
        },
        safe_hold_reason: if writer_hung { Some("writer_hung") } else { hold_reason },
        safe_hold_release: detached.then(|| {
            supervisor.safe_hold_release_unavailable().unwrap_or("available")
        }),
        hold_unconfirmed: writer_hung || hold.holding_unconfirmed()
            || starting_writer.as_ref().is_some_and(|progress| progress.hold_unconfirmed()),
        bus_loss_latched: hold.bus_loss_latched(),
        torque_unproven: hold.torque_unproven(),
        thermal_state: if hold.thermal_disable_confirmed() {
            "disable_confirmed"
        } else if hold.thermal_tripped() {
            "tripped"
        } else {
            "clear"
        },
        unheld_axis_mask: hold.unheld_axis_mask(),
        hung_worker: hold.startup_worker_hung() || writer_hung,
        writer_hung,
        timeout_restore: restore.map(|report| {
            let outcome = if !report.uncertain.is_empty() {
                "delivery_uncertain"
            } else if report.interrupted || !report.failed.is_empty() {
                "interrupted"
            } else if report.skipped_reason.is_some() {
                "skipped"
            } else if !report.disarmed_confirmed {
                "disarm_unconfirmed"
            } else if report.written.is_empty() {
                "already_matches"
            } else {
                "writes_submitted"
            };
            serde_json::json!({
                "outcome": outcome,
                "disarmed_confirmed": report.disarmed_confirmed,
                "skipped_reason": report.skipped_reason,
                "overwritten": report.overwritten,
                "uncertain": report.uncertain,
                "failed": report.failed,
                "written": report.written.iter().map(|write| serde_json::json!({
                    "joint": write.joint,
                    "joint_name": write.joint_name,
                    "motor_id": write.motor_id,
                    "counts": write.counts,
                    "before": write.before,
                    "ack": write.ack,
                    "readback": write.readback,
                })).collect::<Vec<_>>(),
            })
        }),
        legacy_only_routes: LegacyOnlyRoutes {
            rest: &[],
            ws: &[],
        },
    })
}

/// GET /api/v1/cell/status (read-only; returns `{"enabled": false}` when cell mode is off).
pub async fn get_cell_status(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Json<crate::cell::CellStatusResponse> {
    Json(supervisor.cell_status())
}
