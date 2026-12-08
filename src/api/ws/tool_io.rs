//! Unified WebSocket command handlers for external end-effector I/O (`/api/v1/tool/io` and
//! `/api/v1/tool/io/release`).
//!
//! - `/api/v1/tool/io`: lease-gated normal operations (`engage`, `release`, `emergency_cut`,
//!   `takeover`), fenced against `engage` during E-Stop / Fault.
//! - `/api/v1/tool/io/release`: lease-free, fault-allowed explicit vacuum-break override so
//!   operators can immediately vent a held workpiece during the 30 s E-Stop `BoundedRetention`
//!   window (matching the REST `POST /api/v1/tool/io/release` safety escape hatch).

use std::sync::Arc;

use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::Json;
use serde_json::{json, Value};

use crate::api::rest::ApiError;
use crate::api::routes::{FaultAvailability, RouteOwnership};
use crate::supervisor::ArmSupervisor;
use crate::tool_io::{
    ArmSafetyView, EndEffectorError, EndEffectorZone, ToolIoAdmission, ToolIoCommandError,
};

use super::dispatch::{
    AdmissionClass, AuthRequirement, CommandAsyncCtx, CommandAsyncFuture, DispatchEntry,
    DispatchHandler, DispatchKey, ExecutorWsRoute, LeaseRequirement, ReplyPolicy,
};

pub const PATH_TOOL_IO: &str = "/api/v1/tool/io";
pub const PATH_TOOL_IO_RELEASE: &str = "/api/v1/tool/io/release";

pub(super) const ENTRIES: &[DispatchEntry] = &[
    DispatchEntry {
        key: DispatchKey::command(PATH_TOOL_IO),
        handler: DispatchHandler::CommandAsync(handle_tool_io_ws),
        handler_name: "ws::tool_io::handle_tool_io_ws",
        admission: AdmissionClass::Ordinary,
        lease: LeaseRequirement::Required,
        auth: AuthRequirement::None,
        reply: ReplyPolicy::CommandImmediate,
        ownership: RouteOwnership::OwnerAgnostic,
        fault: FaultAvailability::Fenced,
        executor_route: ExecutorWsRoute::Unified,
    },
    DispatchEntry {
        key: DispatchKey::command(PATH_TOOL_IO_RELEASE),
        handler: DispatchHandler::CommandAsync(handle_tool_io_release_ws),
        handler_name: "ws::tool_io::handle_tool_io_release_ws",
        admission: AdmissionClass::Ordinary,
        lease: LeaseRequirement::None,
        auth: AuthRequirement::Operator(None),
        reply: ReplyPolicy::CommandImmediate,
        ownership: RouteOwnership::OwnerAgnostic,
        fault: FaultAvailability::Allowed,
        executor_route: ExecutorWsRoute::Unified,
    },
];

/// Parse optional `"zone"` (`"all"` | `1` | `2` | `"1"` | `"2"`), defaulting to `All`.
pub fn parse_zone_value(v: Option<&Value>) -> Result<EndEffectorZone, String> {
    let Some(val) = v else {
        return Ok(EndEffectorZone::All);
    };
    if val.is_null() {
        return Ok(EndEffectorZone::All);
    }
    if let Some(s) = val.as_str() {
        return EndEffectorZone::parse_str(s).map_err(|e| e.to_string());
    }
    if let Some(n) = val.as_u64() {
        if (1..=2).contains(&n) {
            return Ok(EndEffectorZone::Zone(n as u8));
        }
        return Err(format!("zone {n} out of range (expected 'all', 1, or 2)"));
    }
    Err("zone must be 'all', 1, or 2".into())
}

pub fn parse_opt_u32(v: Option<&Value>, field: &str) -> Result<Option<u32>, String> {
    let Some(val) = v else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    let n = val
        .as_u64()
        .ok_or_else(|| format!("{field} must be a non-negative integer"))?;
    u32::try_from(n)
        .map(Some)
        .map_err(|_| format!("{field} exceeds u32 range"))
}

pub fn map_ee_error(err: EndEffectorError) -> (u16, &'static str, String) {
    match err {
        EndEffectorError::NotReady => (503, "TOOL_IO_NOT_READY", err.to_string()),
        EndEffectorError::Preempted => (409, "TOOL_IO_PREEMPTED", err.to_string()),
        EndEffectorError::ControlBusy => (409, "TOOL_IO_CONTROL_BUSY", err.to_string()),
        EndEffectorError::ReadonlyRole => (403, "TOOL_IO_READONLY", err.to_string()),
        EndEffectorError::InvalidZone(_) => (400, "INVALID_COMMAND", err.to_string()),
        EndEffectorError::Protocol(_) => (502, "TOOL_IO_PROTOCOL", err.to_string()),
        EndEffectorError::Timeout => (504, "TOOL_IO_TIMEOUT", err.to_string()),
        EndEffectorError::Transport(_) => (503, "TOOL_IO_TRANSPORT", err.to_string()),
        EndEffectorError::Closed => (503, "TOOL_IO_CLOSED", err.to_string()),
    }
}

fn check_request_id(
    value: &Value,
    last_ordinary_request: &mut Option<u64>,
) -> Result<Value, Value> {
    let req_id_val = value.get("request_id").cloned().unwrap_or(Value::Null);
    let Some(req_id) = req_id_val.as_u64() else {
        return Err(json!({
            "type": "command_reject",
            "request_id": req_id_val,
            "status": 400,
            "code": "INVALID_COMMAND",
            "message": "request_id must be present and strictly increase",
            "error": "INVALID_COMMAND",
        }));
    };
    if last_ordinary_request.is_some_and(|last| req_id <= last) {
        return Err(json!({
            "type": "command_reject",
            "request_id": req_id_val,
            "status": 400,
            "code": "INVALID_COMMAND",
            "message": "request_id must be present and strictly increase",
            "error": "INVALID_COMMAND",
        }));
    }
    *last_ordinary_request = Some(req_id);
    Ok(req_id_val)
}

fn reject_json(req_id: &Value, epoch_id: u64, status: u16, code: &str, message: impl Into<String>) -> Value {
    let msg = message.into();
    json!({
        "type": "command_reject",
        "request_id": req_id,
        "epoch_id": epoch_id,
        "status": status,
        "code": code,
        "message": msg,
        "error": code,
    })
}

fn ack_json(req_id: &Value, epoch_id: u64, tool_io: &crate::model::ToolIoObservation) -> Value {
    json!({
        "type": "command_ack",
        "request_id": req_id,
        "epoch_id": epoch_id,
        "ok": true,
        "tool_io": tool_io,
    })
}

fn map_command_error_ws(req_id: &Value, fallback_epoch: u64, err: ToolIoCommandError) -> Value {
    match err {
        ToolIoCommandError::EStopOrFault { epoch, message } => {
            reject_json(req_id, epoch, 409, "ESTOP_OR_FAULT", message)
        }
        ToolIoCommandError::LeaseLost { epoch } => {
            super::lease::format_command_lease_lost(req_id, epoch)
        }
        ToolIoCommandError::EpochMismatch { epoch } => {
            super::lease::format_command_epoch_mismatch(req_id, epoch)
        }
        ToolIoCommandError::LeaseRequired { epoch, message } => {
            reject_json(req_id, epoch, 409, "LEASE_REQUIRED", message)
        }
        ToolIoCommandError::OperatorRequired { epoch, operation } => {
            super::lease::format_command_reject_api(
                req_id,
                ApiError::operator_required(operation),
                epoch,
            )
        }
        ToolIoCommandError::EndEffector(e) => {
            let (status, code, msg) = map_ee_error(e);
            reject_json(req_id, fallback_epoch, status, code, msg)
        }
    }
}

fn map_command_error_rest(err: ToolIoCommandError) -> ApiError {
    match err {
        ToolIoCommandError::EStopOrFault { message, .. } => {
            ApiError(StatusCode::CONFLICT, message.into(), "ESTOP_OR_FAULT".into())
        }
        ToolIoCommandError::LeaseLost { .. } => ApiError(
            StatusCode::CONFLICT,
            "This connection does not own an active lease".into(),
            "LEASE_LOST".into(),
        ),
        ToolIoCommandError::EpochMismatch { .. } => ApiError(
            StatusCode::CONFLICT,
            "Command epoch is no longer current".into(),
            "EPOCH_MISMATCH".into(),
        ),
        ToolIoCommandError::LeaseRequired { message, .. } => {
            ApiError(StatusCode::CONFLICT, message.into(), "LEASE_REQUIRED".into())
        }
        ToolIoCommandError::OperatorRequired { operation, .. } => {
            ApiError::operator_required(operation)
        }
        ToolIoCommandError::EndEffector(e) => {
            let (status, code, msg) = map_ee_error(e);
            ApiError(
                StatusCode::from_u16(status).unwrap_or(StatusCode::BAD_GATEWAY),
                msg,
                code.into(),
            )
        }
    }
}

/// REST `POST /api/v1/tool/io/release` implementation with admission capture + post-mutex recheck.
pub(crate) async fn handle_post_tool_io_release_rest(
    supervisor: Arc<ArmSupervisor>,
    auth: crate::auth::OperatorAuth,
    headers: axum::http::HeaderMap,
    body: Option<Json<Value>>,
) -> Result<Response, ApiError> {
    let Some(rt) = supervisor.tool_io() else {
        return Err(ApiError(
            StatusCode::BAD_REQUEST,
            "no external end-effector I/O is attached".into(),
            "UNSUPPORTED".into(),
        ));
    };
    let view = ArmSafetyView::sample_from(&supervisor);
    if !rt.allow_lease_free_release(view) {
        return Err(ApiError(
            StatusCode::CONFLICT,
            "lease-free vacuum release is only permitted during E-Stop/Fault, bounded retention, or when no lease is held and the arm is disarmed; use leased WS /api/v1/tool/io".into(),
            "LEASE_REQUIRED".into(),
        ));
    }
    let val = body.map(|Json(v)| v).unwrap_or(Value::Null);
    let zone = parse_zone_value(val.get("zone"))
        .map_err(|e| ApiError(StatusCode::BAD_REQUEST, e, "INVALID_COMMAND".into()))?;
    let vent_ms = parse_opt_u32(val.get("vent_ms"), "vent_ms")
        .map_err(|e| ApiError(StatusCode::BAD_REQUEST, e, "INVALID_COMMAND".into()))?;
    let admission = ToolIoAdmission {
        epoch: view.epoch,
        lease_generation: view.lease_generation,
    };
    let token = crate::auth::OperatorAuth::extract_token(&headers);
    rt.explicit_release_guarded(zone, vent_ms, admission, &supervisor, move || {
        if auth.is_enforced() && !auth.is_operator(token.as_deref()) {
            Err(PATH_TOOL_IO_RELEASE)
        } else {
            Ok(())
        }
    })
    .await
    .map_err(map_command_error_rest)?;
    Ok(Json(json!({
        "ok": true,
        "tool_io": rt.observation(),
    }))
    .into_response())
}

fn handle_tool_io_ws<'a>(ctx: CommandAsyncCtx<'a>) -> CommandAsyncFuture<'a> {
    Box::pin(async move {
        let req_id = match check_request_id(ctx.value, ctx.last_ordinary_request) {
            Ok(id) => id,
            Err(rej) => return rej,
        };
        let epoch_id = super::lease::current_reject_epoch(ctx.supervisor).await;

        let Some(rt) = ctx.supervisor.tool_io() else {
            return reject_json(
                &req_id,
                epoch_id,
                400,
                "UNSUPPORTED",
                "no external end-effector I/O is attached",
            );
        };

        let body = ctx.value.get("body").unwrap_or(&Value::Null);
        let action = body
            .get("action")
            .and_then(Value::as_str)
            .map(str::trim)
            .unwrap_or("");
        let zone = match parse_zone_value(body.get("zone")) {
            Ok(z) => z,
            Err(e) => return reject_json(&req_id, epoch_id, 400, "INVALID_COMMAND", e),
        };
        let hold_ms = match parse_opt_u32(body.get("hold_ms"), "hold_ms") {
            Ok(v) => v,
            Err(e) => return reject_json(&req_id, epoch_id, 400, "INVALID_COMMAND", e),
        };
        let vent_ms = match parse_opt_u32(body.get("vent_ms"), "vent_ms") {
            Ok(v) => v,
            Err(e) => return reject_json(&req_id, epoch_id, 400, "INVALID_COMMAND", e),
        };

        let view = ArmSafetyView::sample_from(ctx.supervisor);
        let admission_epoch = view.epoch;
        if let Some(supplied) = ctx.value.get("epoch_id").and_then(Value::as_u64) {
            if supplied != admission_epoch {
                return super::lease::format_command_epoch_mismatch(&req_id, admission_epoch);
            }
        }
        if !view.lease_active || view.lease_generation != ctx.local_generation {
            return super::lease::format_command_lease_lost(&req_id, admission_epoch);
        }
        let admission = ToolIoAdmission {
            epoch: admission_epoch,
            lease_generation: ctx.local_generation,
        };

        let res = match action {
            "engage" => {
                if view.is_estop_or_fault() {
                    return reject_json(
                        &req_id,
                        admission_epoch,
                        409,
                        "ESTOP_OR_FAULT",
                        "cannot engage suction while arm is in E-Stop or Fault",
                    );
                }
                rt.engage_guarded(zone, Some(hold_ms.unwrap_or(0)), admission, ctx.supervisor)
                    .await
            }
            "release" => {
                rt.release_guarded(zone, vent_ms, admission, ctx.supervisor)
                    .await
            }
            "emergency_cut" => rt.emergency_cut_guarded(admission, ctx.supervisor).await,
            "takeover" => rt.takeover_guarded(admission, ctx.supervisor).await,
            _ => {
                return reject_json(
                    &req_id,
                    admission_epoch,
                    400,
                    "INVALID_COMMAND",
                    "body.action must be one of 'engage', 'release', 'emergency_cut', 'takeover'",
                );
            }
        };

        match res {
            Ok(()) => ack_json(&req_id, admission_epoch, &rt.observation()),
            Err(e) => map_command_error_ws(&req_id, admission_epoch, e),
        }
    })
}

async fn check_ws_operator_auth(
    ctx: &CommandAsyncCtx<'_>,
    req_id: &Value,
    epoch_id: u64,
    default_path: &'static str,
) -> Result<bool, Value> {
    let owner_auth_enforced = ctx
        .supervisor
        .published_config()
        .await
        .map_or(true, |c| c.operator_auth_enforced);
    if let crate::rt_core::requests::lease::OwnerAuthPolicy::Operator(label) = ctx.auth_policy {
        if !ctx
            .operator
            .is_valid_at(std::time::Instant::now(), owner_auth_enforced)
        {
            return Err(super::lease::format_command_reject_api(
                req_id,
                ApiError::operator_required(label.unwrap_or(default_path)),
                epoch_id,
            ));
        }
    }
    Ok(owner_auth_enforced)
}

fn handle_tool_io_release_ws<'a>(ctx: CommandAsyncCtx<'a>) -> CommandAsyncFuture<'a> {
    Box::pin(async move {
        let req_id = match check_request_id(ctx.value, ctx.last_ordinary_request) {
            Ok(id) => id,
            Err(rej) => return rej,
        };
        let epoch_id = super::lease::current_reject_epoch(ctx.supervisor).await;
        let owner_auth_enforced = match check_ws_operator_auth(
            &ctx,
            &req_id,
            epoch_id,
            PATH_TOOL_IO_RELEASE,
        )
        .await
        {
            Ok(enforced) => enforced,
            Err(rej) => return rej,
        };

        let Some(rt) = ctx.supervisor.tool_io() else {
            return reject_json(
                &req_id,
                epoch_id,
                400,
                "UNSUPPORTED",
                "no external end-effector I/O is attached",
            );
        };
        let view = ArmSafetyView::sample_from(ctx.supervisor);
        let admission_epoch = view.epoch;
        if !rt.allow_lease_free_release(view) {
            return reject_json(
                &req_id,
                admission_epoch,
                409,
                "LEASE_REQUIRED",
                "lease-free vacuum release is only permitted during E-Stop/Fault, bounded retention, or when no lease is held and the arm is disarmed; use leased /api/v1/tool/io",
            );
        }

        let body = ctx.value.get("body").unwrap_or(&Value::Null);
        let zone = match parse_zone_value(body.get("zone")) {
            Ok(z) => z,
            Err(e) => return reject_json(&req_id, admission_epoch, 400, "INVALID_COMMAND", e),
        };
        let vent_ms = match parse_opt_u32(body.get("vent_ms"), "vent_ms") {
            Ok(v) => v,
            Err(e) => return reject_json(&req_id, admission_epoch, 400, "INVALID_COMMAND", e),
        };

        let admission = ToolIoAdmission {
            epoch: admission_epoch,
            lease_generation: view.lease_generation,
        };
        let auth_policy = ctx.auth_policy;
        let operator = ctx.operator;
        match rt
            .explicit_release_guarded(zone, vent_ms, admission, ctx.supervisor, move || {
                if let crate::rt_core::requests::lease::OwnerAuthPolicy::Operator(label) =
                    auth_policy
                {
                    if !operator.is_valid_at(std::time::Instant::now(), owner_auth_enforced) {
                        return Err(label.unwrap_or(PATH_TOOL_IO_RELEASE));
                    }
                }
                Ok(())
            })
            .await
        {
            Ok(()) => ack_json(&req_id, admission_epoch, &rt.observation()),
            Err(e) => map_command_error_ws(&req_id, admission_epoch, e),
        }
    })
}
