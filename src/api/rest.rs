use std::path::PathBuf;
use std::sync::Arc;
use axum::{
    extract::State,
    http::StatusCode,
    response::{IntoResponse, Response},
    Json,
};
use serde::{Deserialize, Serialize};

use crate::model::{ArmObservation, ObservationSchema};
use crate::safety::SafetyState;
use crate::supervisor::{ArmError, ArmSupervisor};

#[derive(Debug, Serialize, Deserialize)]
pub struct TorqueRequest {
    pub enable: bool,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct TorqueResponse {
    pub is_torqued: bool,
    pub safety_state: SafetyState,
    pub epoch_id: u64,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct JogRequest {
    pub target_positions: Vec<f32>,
    pub duration_secs: Option<f64>,
    pub epoch_id: Option<u64>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct HomeRequest {
    pub duration_secs: Option<f64>,
    pub epoch_id: Option<u64>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct HeartbeatRequest {
    pub client_id: String,
    pub epoch_id: u64,
    #[serde(default)]
    pub timestamp_ms: Option<u64>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct HeartbeatResponse {
    pub status: String,
    pub epoch_id: u64,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct ServoRequest {
    pub targets: Vec<f32>,
    pub epoch_id: Option<u64>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct MotionResponse {
    pub status: String,
    pub epoch_id: u64,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct SafetyResponse {
    pub safety_state: SafetyState,
    pub epoch_id: u64,
}

#[derive(Debug, Serialize, Deserialize, Default)]
pub struct StartRecordRequest {
    pub episode_id: Option<String>,
    pub output_path: Option<String>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct RecordActionResponse {
    pub status: String,
    pub path: Option<String>,
    pub frame_count: Option<usize>,
    /// Id of the episode (file stem in the episode directory).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub episode_id: Option<String>,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct ApiErrorResponse {
    pub error: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub epoch_id: Option<u64>,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub safety_state: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub code: Option<String>,
    /// Extra fields of a detailed rejection (`owner`, `sequences`, `step`, `reason`).
    #[serde(flatten, skip_serializing_if = "Option::is_none")]
    pub details: Option<serde_json::Map<String, serde_json::Value>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub constraint_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub violation_phase: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_revision: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retry_after_s: Option<u64>,
}

#[derive(Debug)]
pub struct ApiError {
    pub status: StatusCode,
    pub error: String,
    pub message: String,
    pub code: Option<String>,
    pub safety_state: Option<String>,
    /// Extra reply fields (an object) of [`ArmError::Detailed`].
    pub details: Option<Box<serde_json::Value>>,
    pub workspace_violation: Option<Box<crate::kinematics::WorkspaceViolationDetail>>,
    pub current_revision: Option<u64>,
    pub retry_after_s: Option<u64>,
}

#[allow(non_snake_case)]
pub fn ApiError(status: StatusCode, message: String, code: String) -> ApiError {
    ApiError {
        status,
        error: code.clone(),
        message,
        code: Some(code),
        safety_state: None,
        details: None,
        workspace_violation: None,
        current_revision: None,
        retry_after_s: None,
    }
}

impl ApiError {
    pub fn detailed(status: StatusCode, error: impl Into<String>, code: impl Into<String>, message: impl Into<String>, current_revision: Option<u64>) -> Self {
        Self {
            status,
            error: error.into(),
            message: message.into(),
            code: Some(code.into()),
            safety_state: None,
            workspace_violation: None,
            details: None,
            current_revision,
            retry_after_s: None,
        }
    }

    pub fn operator_required(op: &str) -> Self {
        Self::detailed(
            StatusCode::FORBIDDEN,
            "operator_required",
            "OPERATOR_REQUIRED",
            format!("Operator unlock is required for {op}"),
            None,
        )
    }

    pub fn invalid_pin() -> Self {
        Self::detailed(
            StatusCode::FORBIDDEN,
            "invalid_pin",
            "INVALID_PIN",
            "Invalid operator PIN",
            None,
        )
    }

    pub fn rate_limited(retry_after_s: u64) -> Self {
        let mut err = Self::detailed(
            StatusCode::TOO_MANY_REQUESTS,
            "rate_limited",
            "RATE_LIMITED",
            format!("Too many failed unlock attempts; retry after {retry_after_s}s"),
            None,
        );
        err.retry_after_s = Some(retry_after_s);
        err
    }

    pub fn policy_revision_mismatch(expected: u64, current: u64) -> Self {
        Self::detailed(
            StatusCode::CONFLICT,
            "policy_revision_mismatch",
            "POLICY_REVISION_MISMATCH",
            format!("Policy revision mismatch: expected {expected}, current {current}"),
            Some(current),
        )
    }

    pub fn persist_failed(message: impl Into<String>) -> Self {
        Self::detailed(
            StatusCode::INTERNAL_SERVER_ERROR,
            "persist_failed",
            "PERSIST_FAILED",
            message,
            None,
        )
    }

    /// Builds a `409 Conflict` `MOTOR_TIMEOUT_UNSET` reply (`safety_state: "Idle"`,
    /// details `{recovery_action, joints, expected, observed, repair}`) from formatted details.
    pub fn from_motor_timeout_unset_details(details: crate::driver::MotorTimeoutUnsetDetails) -> Self {
        let wire_details = details.to_wire_details();
        let mut err = ApiError(StatusCode::CONFLICT, details.message, "MOTOR_TIMEOUT_UNSET".to_string());
        err.safety_state = Some("Idle".to_string());
        err.details = Some(Box::new(wire_details));
        err
    }

    /// Builds a `409 Conflict` `MOTOR_TIMEOUT_UNSET` reply via [`crate::driver::MotorTimeoutUnsetDetails`].
    pub fn motor_timeout_unset(info: Option<crate::driver::MotorTimeoutUnsetInfo>, joint_names: &[String]) -> Self {
        Self::from_motor_timeout_unset_details(crate::driver::MotorTimeoutUnsetDetails::format(info, joint_names))
    }

    /// Attaches typed `details.ctrl_mode_readback_mismatch` without altering status/code/message.
    pub fn with_ctrl_mode_readback_mismatch(mut self, info: crate::driver::CtrlModeReadbackMismatchInfo) -> Self {
        let entry = info.to_wire_object();
        match self.details.as_deref_mut() {
            Some(serde_json::Value::Object(map)) => { map.insert("ctrl_mode_readback_mismatch".into(), entry); }
            _ => { self.details = Some(Box::new(serde_json::json!({ "ctrl_mode_readback_mismatch": entry }))); }
        }
        self
    }
}

impl ApiError {
    /// Typed motor refusals with EEPROM limits, timeout, missing reply, or J7 mode details are
    /// stamped with the request's epoch on REST and WS.
    pub fn is_typed_enable_refusal(&self) -> bool {
        matches!(self.code.as_deref(), Some(
            crate::model::FEETECH_POSITION_OUTSIDE_LIMITS | crate::driver::FEETECH_GOAL_MISMATCH
        )) || self.is_typed_motor_settings_refusal()
    }

    pub fn is_typed_motor_settings_refusal(&self) -> bool {
        match self.code.as_deref() {
            Some("MOTOR_TIMEOUT_UNSET" | "MOTOR_NO_REPLY") => true,
            Some("ENABLE_FAILED") => self
                .details
                .as_deref()
                .is_some_and(|d| d.get("ctrl_mode_readback_mismatch").is_some()),
            _ => false,
        }
    }
}

tokio::task_local! {
    pub(super) static REST_REQUEST_EPOCH: u64;
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        // Typed enable refusals carry the request's epoch so clients drop stale ones.
        let epoch_id = if self.code.as_deref() == Some("ARM_NOT_AT_RESTING_POSE")
            || self.is_typed_enable_refusal()
        {
            REST_REQUEST_EPOCH.try_with(|epoch| *epoch).ok()
        } else {
            None
        };
        let (constraint_id, geometry_id, violation_phase, reason) = match self.workspace_violation {
            Some(d) => (d.constraint_id, d.geometry_id, d.violation_phase, d.reason),
            None => (None, None, None, None),
        };
        let retry_after_s = self.retry_after_s;
        let body = Json(ApiErrorResponse {
            error: self.error,
            epoch_id,
            message: self.message,
            safety_state: self.safety_state,
            code: self.code,
            details: match self.details.map(|d| *d) { Some(serde_json::Value::Object(m)) => Some(m), _ => None },
            constraint_id,
            geometry_id,
            violation_phase,
            reason,
            current_revision: self.current_revision,
            retry_after_s,
        });
        let mut resp = (self.status, body).into_response();
        if let Some(s) = retry_after_s {
            if let Ok(hv) = axum::http::HeaderValue::from_str(&s.to_string()) {
                resp.headers_mut().insert(axum::http::header::RETRY_AFTER, hv);
            }
        }
        resp
    }
}

impl From<ArmError> for ApiError {
    fn from(err: ArmError) -> Self {
        match err {
            ArmError::Safety(safety_err) => match safety_err {
                crate::safety::SafetyError::HandoverSettling => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "HANDOVER_SETTLING".to_string(),
                    message: safety_err.to_string(),
                    code: Some("HANDOVER_SETTLING".to_string()),
                    safety_state: None,
                    details: None,
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::ArmNotAtRestingPose { ref reason, .. } => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "ArmNotAtRestingPose".to_string(),
                    message: safety_err.to_string(),
                    code: Some("ARM_NOT_AT_RESTING_POSE".to_string()),
                    safety_state: Some("Armed".to_string()),
                    details: reason.as_ref().map(|r| Box::new(serde_json::json!({ "reason": r }))),
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::MotionForbiddenInFaultState(msg) => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "MotionForbiddenInFaultState".to_string(),
                    message: msg,
                    code: Some("MOTION_FORBIDDEN_IN_FAULT_STATE".to_string()),
                    safety_state: Some("Fault".to_string()),
                    details: None,
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::TorqueOffWouldDrop {
                    ref joint,
                    position,
                    rest,
                    tolerance,
                    ref reason,
                    ref message,
                } => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "TORQUE_OFF_WOULD_DROP".to_string(),
                    message: message.clone(),
                    code: Some("TORQUE_OFF_WOULD_DROP".to_string()),
                    safety_state: None,
                    details: match (joint, position, rest) {
                        (Some(j), Some(pos), Some(r)) => Some(Box::new(serde_json::json!({
                            "reason": reason.as_deref().unwrap_or("outside_rest_pose"),
                            "joint": j,
                            "position": pos,
                            "rest": r,
                            "tolerance": tolerance,
                        }))),
                        _ => reason
                            .as_deref()
                            .map(|r| Box::new(serde_json::json!({ "reason": r }))),
                    },
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::ClearFaultRejected(msg) => {
                    super::commissioning::map_clear_fault_rejected(msg)
                }
                crate::safety::SafetyError::EStopActive => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "ESTOP_ACTIVE".to_string(),
                    message: safety_err.to_string(),
                    code: Some("ESTOP_ACTIVE".to_string()),
                    safety_state: Some("EStop".to_string()),
                    details: None,
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::CollisionHold(_) => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "COLLISION_HOLD".to_string())
                }
                crate::safety::SafetyError::CommissioningRequired(_) => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "COMMISSIONING_REQUIRED".to_string())
                }
                crate::safety::SafetyError::MotionBusy => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "MOTION_BUSY".to_string())
                }
                crate::safety::SafetyError::WorkspaceViolation { ref detail, .. } => {
                    let mut api = ApiError(StatusCode::UNPROCESSABLE_ENTITY, safety_err.to_string(), "WORKSPACE_VIOLATION".to_string());
                    api.workspace_violation = Some(detail.clone());
                    api
                }
                crate::safety::SafetyError::StaticLoadLimit => {
                    ApiError(StatusCode::UNPROCESSABLE_ENTITY, safety_err.to_string(), "STATIC_LOAD_LIMIT".to_string())
                }
                crate::safety::SafetyError::EpochMismatch { .. } => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "EPOCH_MISMATCH".to_string())
                }
                crate::safety::SafetyError::SoftLimitExceeded { .. } => {
                    ApiError(StatusCode::BAD_REQUEST, safety_err.to_string(), "SOFT_LIMIT_EXCEEDED".to_string())
                }
                crate::safety::SafetyError::FaultActive(_) => ApiError {
                    status: StatusCode::CONFLICT,
                    error: "FAULT_ACTIVE".to_string(),
                    message: safety_err.to_string(),
                    code: Some("FAULT_ACTIVE".to_string()),
                    safety_state: Some("Fault".to_string()),
                    details: None,
                    workspace_violation: None,
                    current_revision: None,
                    retry_after_s: None,
                },
                crate::safety::SafetyError::NotArmed(_) => {
                    ApiError(StatusCode::PRECONDITION_FAILED, safety_err.to_string(), "NOT_ARMED".to_string())
                }
                crate::safety::SafetyError::OwnerTransferred => {
                    ApiError(StatusCode::SERVICE_UNAVAILABLE, safety_err.to_string(), "OWNER_TRANSFERRED".to_string())
                }
                crate::safety::SafetyError::Stopped => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "STOPPED".to_string())
                }
                crate::safety::SafetyError::LeaseLost => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "LEASE_LOST".to_string())
                }
                crate::safety::SafetyError::TerminalsBusy => {
                    ApiError(StatusCode::SERVICE_UNAVAILABLE, safety_err.to_string(), "TERMINALS_BUSY".to_string())
                }
                crate::safety::SafetyError::StampAlreadyConsumed => {
                    ApiError(StatusCode::CONFLICT, safety_err.to_string(), "STAMP_REUSED".to_string())
                }
                crate::safety::SafetyError::MotorTimeoutUnset(details) => {
                    ApiError::from_motor_timeout_unset_details(*details)
                }
                _ => ApiError(StatusCode::BAD_REQUEST, safety_err.to_string(), "SAFETY_ERROR".to_string()),
            },
            ArmError::Trajectory(traj_err) => {
                ApiError(StatusCode::BAD_REQUEST, traj_err.to_string(), "TRAJECTORY_ERROR".to_string())
            }
            ArmError::Recording(rec_err) => {
                ApiError(StatusCode::BAD_REQUEST, rec_err.to_string(), "RECORDING_ERROR".to_string())
            }
            ArmError::Motion(motion_err) => {
                use crate::motion::MotionError as M;
                let status = match motion_err {
                    M::MotionBusy(_) | M::PlanStale(_) => StatusCode::CONFLICT,
                    M::InvalidCommand(_) => StatusCode::BAD_REQUEST,
                    _ => StatusCode::UNPROCESSABLE_ENTITY,
                };
                let mut api = ApiError(status, motion_err.to_string(), motion_err.code().to_string());
                if let M::WorkspaceViolation { detail, .. } = motion_err {
                    api.workspace_violation = Some(detail);
                }
                api
            }
            ArmError::Unsupported(msg) => {
                ApiError(StatusCode::UNPROCESSABLE_ENTITY, msg, "UNSUPPORTED".to_string())
            }
            ArmError::Rejected { status, code, message } => {
                if code == "PERSIST_FAILED" {
                    ApiError::persist_failed(message)
                } else {
                    ApiError(StatusCode::from_u16(status).unwrap_or(StatusCode::CONFLICT), message, code)
                }
            }
            ArmError::RejectedStatic { status, code, message } => {
                ApiError(
                    StatusCode::from_u16(status).unwrap_or(StatusCode::CONFLICT),
                    message.to_string(),
                    code.to_string(),
                )
            }
            ArmError::Detailed { status, code, message, details } => {
                let mut e = ApiError(StatusCode::from_u16(status).unwrap_or(StatusCode::CONFLICT), message, code);
                e.details = Some(details);
                e
            }
            ArmError::WorkspaceRejected { message, detail } => {
                let mut api = ApiError(StatusCode::UNPROCESSABLE_ENTITY, message, "WORKSPACE_VIOLATION".to_string());
                api.workspace_violation = Some(detail);
                api
            }
            ArmError::PolicyRevisionMismatch { expected, current } => {
                ApiError::policy_revision_mismatch(expected, current)
            }
            ArmError::Internal(msg) => {
                ApiError(StatusCode::INTERNAL_SERVER_ERROR, msg, "INTERNAL_ERROR".to_string())
            }
        }
    }
}

/// GET /api/v1/observation
pub async fn get_observation(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<ArmObservation>, ApiError> {
    let mut obs = supervisor.observation().await?;
    // a cached sample keeps its token only while it is still the exposed one
    supervisor.hub().kin_model().filter_sampled(
        &mut obs.model_rev,
        supervisor.owner_mode() == crate::supervisor::OWNER_EXECUTOR,
    );
    Ok(Json(obs))
}

/// GET /api/v1/observation/schema
/// `capabilities.vision` carries the provider's modes and current mode when it reports them.
/// `GET /api/v1/kinematics/model`: the WASM jog's kinematic snapshot with its `model_rev`
/// (wasm-jog-spec §2), `Cache-Control: no-store`. 503 `MODEL_UNAVAILABLE` without a model.
/// Operator-only: it carries the calibrated geometry, the camera mount and the keep-out boxes.
pub async fn get_kinematics_model(State(supervisor): State<Arc<ArmSupervisor>>) -> axum::response::Response {
    use axum::response::IntoResponse;
    let (model, cap) = supervisor.kin_model_and_capability();
    let headers = [(axum::http::header::CACHE_CONTROL, "no-store")];
    let Some(m) = model else {
        let body = serde_json::json!({"code": "MODEL_UNAVAILABLE", "message": "no kinematic model is published", "wasm_jog": cap});
        return (axum::http::StatusCode::SERVICE_UNAVAILABLE, headers, Json(body)).into_response();
    };
    let snapshot: serde_json::Value = serde_json::from_str(&m.snapshot_json).unwrap_or_default();
    let body = serde_json::json!({
        "snapshot": snapshot,
        "model_rev": m.model_rev,
        "build_id": crate::wasm_api::jog::BUILD_ID,
        "kin_abi": crate::jog::KIN_ABI,
        "sha256": m.sha256,
        "self_test": match &m.self_test { Ok(()) => serde_json::json!({"ok": true}), Err(f) => serde_json::json!({"ok": false, "check": f.check, "detail": f.detail}) },
        "wasm_jog": cap,
    });
    (headers, Json(body)).into_response()
}

/// `GET /api/v1/kinematics/jog.wasm`: the embedded jog WASM module (404 when armd was built
/// without `ARMD_JOG_WASM`). Serves pre-gzipped bytes when the client accepts gzip; the digest
/// (`ARMD_JOG_WASM_SHA256`) always refers to the uncompressed module.
pub async fn get_jog_wasm(headers: axum::http::HeaderMap) -> axum::response::Response {
    use axum::response::IntoResponse;
    use crate::rt_core::publish::kin_model::artifact;
    match (
        artifact::JOG_WASM,
        artifact::JOG_WASM_GZ,
        artifact::JOG_WASM_ETAG_PLAIN,
        artifact::JOG_WASM_ETAG_GZIP,
    ) {
        (Some(plain), Some(gzip), Some(etag_plain), Some(etag_gzip)) => {
            let asset = crate::api::assets::PrecompressedAsset {
                content_type: "application/wasm",
                cache_control: "no-store",
                plain,
                gzip,
                etag_plain,
                etag_gzip,
            };
            crate::api::assets::serve_precompressed(&headers, &asset)
        }
        _ => (
            axum::http::StatusCode::NOT_FOUND,
            Json(serde_json::json!({"code": "NOT_FOUND", "message": "armd was built without the jog WASM module"})),
        )
            .into_response(),
    }
}

pub async fn get_observation_schema(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(up): axum::Extension<crate::api::proxy::DetectorUpstream>,
    axum::Extension(vision): axum::Extension<crate::api::proxy::VisionCache>,
) -> Result<Json<ObservationSchema>, ApiError> {
    let mut schema = supervisor.schema().await?;
    if let Some(v) = vision.status(&up).await {
        crate::api::proxy::apply_vision_status(&mut schema.capabilities.vision, &v);
    }
    Ok(Json(schema))
}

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


// Actuator authority is bound to the WebSocket that acquired the lease. REST
// cannot prove that identity using a caller-supplied client id or generation.
async fn actuator_requires_connection_lease(supervisor: &ArmSupervisor) -> ApiError {
    match supervisor.lease_active_checked().await {
        Ok(active) => {
            let code = if active { "LEASE_ACTIVE" } else { "LEASE_REQUIRED" };
            ApiError(
                StatusCode::CONFLICT,
                "Use actuator commands on the WebSocket connection holding the control lease".into(),
                code.into(),
            )
        }
        Err(err) => err.into(),
    }
}

/// POST /api/v1/torque
pub async fn set_torque(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(_payload): Json<TorqueRequest>,
) -> Result<Json<TorqueResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

pub fn try_sync_system_time(timestamp_ms: Option<u64>) {
    static SYNC_FAILED_REPORTED: std::sync::atomic::AtomicBool =
        std::sync::atomic::AtomicBool::new(false);

    if let Some(ts_ms) = timestamp_ms {
        let ts_sec = ts_ms / 1000;
        // Bounded valid window: 2024-01-01 to 2035-01-01
        if (1_704_067_200..=2_051_222_400).contains(&ts_sec) {
            let now_sec = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs());
            if now_sec < 1_704_067_200 {
                #[cfg(target_os = "linux")]
                unsafe {
                    let ts = libc::timespec {
                        tv_sec: ts_sec as libc::time_t,
                        tv_nsec: ((ts_ms % 1000) * 1_000_000) as libc::c_long,
                    };
                    if libc::clock_settime(libc::CLOCK_REALTIME, &ts) == 0 {
                        SYNC_FAILED_REPORTED.store(false, std::sync::atomic::Ordering::Relaxed);
                        tracing::info!(
                            "System time synchronized from client: {} (was epoch {})",
                            ts_sec,
                            now_sec
                        );
                    } else if !SYNC_FAILED_REPORTED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                        tracing::warn!(
                            "Passive clock synchronization failed (errno: {})",
                            std::io::Error::last_os_error()
                        );
                    }
                }
            }
        }
    }
}

/// POST /api/v1/heartbeat
pub async fn heartbeat(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(_payload): Json<HeartbeatRequest>,
) -> Result<Json<HeartbeatResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/motion/servo
pub async fn motion_servo(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(_payload): Json<ServoRequest>,
) -> Result<Json<MotionResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/motion/jog
pub async fn motion_jog(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(_payload): Json<JogRequest>,
) -> Result<Json<MotionResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/motion/home
pub async fn motion_home(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(_payload): Json<HomeRequest>,
) -> Result<Json<MotionResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/motion/unload
pub async fn motion_unload(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<serde_json::Value>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/action/{move_to,move_relative,gripper}: actions run only on the
/// WebSocket that holds the lease (`docs/agent_action_api.md`).
/// Grasp dry run (`dry_run: true`) is allowed without a lease and returns 200 OK with reachability.
pub async fn action_requires_lease(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
    uri: axum::http::Uri,
    body: axum::body::Bytes,
) -> Result<Json<serde_json::Value>, ApiError> {
    let token = crate::auth::OperatorAuth::extract_token(&headers);
    if auth.is_enforced() && !auth.is_operator(token.as_deref()) {
        if uri.path() == "/api/v1/mode/gravity_comp" || uri.path() == crate::measure_multiview::PATH {
            return Err(ApiError::operator_required(uri.path()));
        }
        #[cfg(feature = "policy-runtime")]
        if uri.path() == "/api/v1/action/policy/start" && !supervisor.policy_live_allowed_off_lock().await {
            return Err(ApiError::operator_required("policy/start (real arm)"));
        }
        if uri.path() == "/api/v1/action/gripper_zero_check" {
            if let Ok(val) = serde_json::from_slice::<serde_json::Value>(&body) {
                if val.get("store_offset").and_then(serde_json::Value::as_bool) == Some(true) {
                    return Err(ApiError::operator_required("gripper_zero_check (store_offset=true)"));
                }
            }
        }
    }
    if uri.path() == "/api/v1/action/grasp" {
        if let Ok(val) = serde_json::from_slice::<serde_json::Value>(&body) {
            if val.get("dry_run").and_then(serde_json::Value::as_bool) == Some(true) {
                let dry = crate::grasp::dry_run_task(&supervisor, deps.source.as_ref(), &val).await;
                return Ok(Json(serde_json::Value::Object(dry.fields())));
            }
        }
    }
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/safety/e_stop
pub async fn safety_e_stop(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Response, ApiError> {
    let ticket = supervisor.begin_e_stop_checked();
    let ack = supervisor.finish_e_stop_checked_with_source(ticket).await?;
    if ack.is_software_only() {
        let receipt = Json(serde_json::json!({
            "safety_state": ack.state,
            "epoch_id": ack.epoch,
            "latched": true,
            "hardware_confirmed": false,
        }));
        return Ok((StatusCode::ACCEPTED, receipt).into_response());
    }
    Ok(Json(SafetyResponse {
        safety_state: ack.state,
        epoch_id: ack.epoch,
    })
    .into_response())
}

/// POST /api/v1/safety/safe_hold_release
pub async fn safety_safe_hold_release(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
) -> Result<StatusCode, ApiError> {
    let token = crate::auth::OperatorAuth::extract_token(&headers);
    let grant = auth.operator_grant(token.as_deref());
    if !grant.is_valid_at(std::time::Instant::now(), true) {
        return Err(ApiError::operator_required("/api/v1/safety/safe_hold_release"));
    }
    supervisor.safe_hold_release(grant).await?;
    Ok(StatusCode::NO_CONTENT)
}

/// POST /api/v1/safety/clear_fault
pub async fn safety_clear_fault(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<SafetyResponse>, ApiError> {
    Err(actuator_requires_connection_lease(&supervisor).await)
}

/// POST /api/v1/dataset/record/start
pub async fn dataset_record_start(
    State(supervisor): State<Arc<ArmSupervisor>>,
    Json(payload): Json<StartRecordRequest>,
) -> Result<Json<RecordActionResponse>, ApiError> {
    let path = payload.output_path.map(PathBuf::from);
    let (id, out_path) = supervisor
        .start_recording_with_path(payload.episode_id, path)
        .await?;
    Ok(Json(RecordActionResponse {
        status: "recording_started".to_string(),
        path: Some(out_path.to_string_lossy().to_string()),
        frame_count: Some(0),
        episode_id: Some(id),
    }))
}

/// POST /api/v1/dataset/record/save
pub async fn dataset_record_save(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<RecordActionResponse>, ApiError> {
    let saved = supervisor
        .stop_recording_as(
            crate::teach::Stopper::Owner(crate::teach::RecorderOwner::LegacyRest),
            true,
            None,
            None,
        )
        .await?;
    match saved {
        crate::teach::Stopped::Saved { sidecar, path } => Ok(Json(RecordActionResponse {
            status: "saved".to_string(),
            path: Some(path.to_string_lossy().to_string()),
            frame_count: Some(sidecar.frames),
            episode_id: Some(sidecar.id),
        })),
        crate::teach::Stopped::Discarded => Err(ArmError::Internal("recording was discarded".into()).into()),
    }
}

/// POST /api/v1/dataset/record/discard
pub async fn dataset_record_discard(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<RecordActionResponse>, ApiError> {
    supervisor.discard_recording().await?;
    Ok(Json(RecordActionResponse {
        status: "discarded".to_string(),
        path: None,
        frame_count: Some(0),
        episode_id: None,
    }))
}

/// `GET /api/v1/dataset/episodes`: saved episodes, newest first (no lease; legacy listing of
/// the episode store).
pub async fn dataset_episodes(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<crate::recording::EpisodeList>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let svc = supervisor
        .read_services(crate::rt_core::publish::ReadRequirements::identity())
        .await?;
    let store = supervisor.try_episode_store().await?;
    let offsets = svc.identity.joint_zero_offsets.clone();
    let list = tokio::task::spawn_blocking(move || store.list_with(&offsets)).await
        .map_err(|e| ArmError::Internal(format!("episode listing failed: {e}")))?
        .map_err(ArmError::from)?;
    Ok(Json(list))
}

/// `DELETE /api/v1/dataset/episodes/{id}`: remove a saved episode. Like the other
/// `/api/v1/dataset/*` routes it needs no lease (it moves nothing); the same-origin rule
/// for browser requests applies. IN_USE when a sequence references it.
pub async fn dataset_episode_delete(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::extract::Path(id): axum::extract::Path<String>,
) -> Result<Json<serde_json::Value>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let store = supervisor.try_episode_store().await?;
    store.path_of(&id).map_err(ArmError::from)?;
    let claim = supervisor.take_episode_for_delete_claim(&id).await?;
    let id2 = id.clone();
    tokio::task::spawn_blocking(move || match claim {
        Some(guard) => store.delete_files_with_claim_guard(&id2, guard),
        None => store.delete_files(&id2),
    })
    .await
    .map_err(|e| ArmError::Internal(format!("episode delete failed: {e}")))?
    .map_err(ArmError::from)?;
    Ok(Json(serde_json::json!({"status": "deleted", "episode_id": id})))
}

#[derive(Debug, Deserialize, Default)]
pub struct EpisodesQuery {
    pub dataset: Option<String>,
    pub limit: Option<usize>,
    pub before: Option<String>,
}

/// `GET /api/v1/episodes?dataset=&limit=&before=`: `{enabled, episodes: [sidecar + stale + bytes], recording}`, newest first.
pub async fn get_episodes(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::extract::Query(q): axum::extract::Query<EpisodesQuery>,
) -> Result<Json<serde_json::Value>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let svc = supervisor
        .read_services(crate::rt_core::publish::ReadRequirements::identity())
        .await?;
    let store = supervisor.try_episode_store().await?;
    let episodes = store.list_episodes(
        q.dataset.as_deref(),
        q.limit,
        q.before.as_deref(),
        &svc.identity.joint_zero_offsets,
    );
    let recording = supervisor.recording_status().await;
    Ok(Json(serde_json::json!({"enabled": store.enabled(), "episodes": episodes, "recording": recording})))
}

/// `GET /api/v1/episodes/{id}`: the sidecar + `stale` + `bytes`.
pub async fn get_episode(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::extract::Path(id): axum::extract::Path<String>,
) -> Result<Json<crate::recording::EpisodeView>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let svc = supervisor
        .read_services(crate::rt_core::publish::ReadRequirements::identity())
        .await?;
    let store = supervisor.try_episode_store().await?;
    store.view(&id, &svc.identity.joint_zero_offsets).map(Json)
        .ok_or_else(|| ArmError::from(crate::recording::StoreError::NotFound(id)).into())
}

/// `GET /api/v1/episodes/{id}/data`: the episode's parquet file.
pub async fn get_episode_data(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::extract::Path(id): axum::extract::Path<String>,
) -> Result<Response, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let store = supervisor.try_episode_store().await?;
    if !store.contains(&id) { return Err(ArmError::from(crate::recording::StoreError::NotFound(id)).into()); }
    let path = store.path_of(&id).map_err(ArmError::from)?;
    let bytes = tokio::task::spawn_blocking(move || std::fs::read(path)).await
        .map_err(|e| ArmError::Internal(format!("episode read failed: {e}")))?
        .map_err(|e| ArmError::from(crate::recording::StoreError::Io(e)))?;
    Ok((
        [
            (axum::http::header::CONTENT_TYPE, "application/vnd.apache.parquet".to_string()),
            (axum::http::header::CONTENT_DISPOSITION, format!("attachment; filename=\"{id}.parquet\"")),
        ],
        bytes,
    ).into_response())
}

fn import_invalid(reason: &str, message: impl Into<String>) -> ApiError {
    ArmError::detailed(422, "IMPORT_INVALID", message, serde_json::json!({"reason": reason})).into()
}

/// `POST /api/v1/episodes/import` (multipart: `parquet` = the episode file, `sidecar` = its
/// JSON): checked against this arm (`crate::recording::import`), stored as a new episode
/// (`source: import`). -> `{id, stale, episode}` | IMPORT_INVALID `{reason}`. No lease.
pub async fn episodes_import(
    State(supervisor): State<Arc<ArmSupervisor>>,
    mut multipart: axum::extract::Multipart,
) -> Result<Json<serde_json::Value>, ApiError> {
    static NEXT_IMPORT_TOKEN: std::sync::atomic::AtomicU64 =
        std::sync::atomic::AtomicU64::new(1 << 62);
    supervisor.ensure_episodes_loaded().await?;
    let (mut parquet, mut sidecar) = (None, None);
    while let Some(field) = multipart.next_field().await.map_err(|e| import_invalid("multipart", e.to_string()))? {
        let name = field.name().unwrap_or("").to_string();
        let data = field.bytes().await.map_err(|e| import_invalid("multipart", e.to_string()))?;
        match name.as_str() {
            "parquet" => parquet = Some(data),
            "sidecar" => sidecar = Some(data),
            _ => {}
        }
    }
    let parquet = parquet.ok_or_else(|| import_invalid("multipart", "part 'parquet' is missing"))?;
    let sidecar: serde_json::Value = serde_json::from_slice(&sidecar.ok_or_else(|| import_invalid("multipart", "part 'sidecar' is missing"))?)
        .map_err(|e| import_invalid("sidecar", format!("sidecar is not JSON: {e}")))?;
    let svc = supervisor
        .read_services(crate::rt_core::publish::ReadRequirements::identity())
        .await?;
    let store = supervisor.try_episode_store().await?;
    let ctx = crate::recording::import::ImportContext {
        joint_names: svc.identity.joint_names.clone(),
        limits: svc.identity.limits.clone(),
        profile_id: svc.identity.profile_id.clone(),
        arm_dof: svc.identity.arm_dof,
        gripper_joint: svc.identity.gripper_joint,
        zero_offsets: svc.identity.joint_zero_offsets.clone(),
        fps: f64::from(svc.identity.control_frequency_hz),
    };
    if !store.enabled() { return Err(ArmError::from(crate::recording::StoreError::Disabled).into()); }
    let import_token = NEXT_IMPORT_TOKEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let result = tokio::task::spawn_blocking(move || -> Result<(crate::recording::EpisodeSidecar, bool), ApiError> {
        let parquet_kv = crate::recording::read_parquet_kv_from_bytes(parquet.clone())
            .map_err(|e| import_invalid("schema", format!("parquet: {e}")))?;
        let frames = crate::recording::read_frames_from_bytes(parquet).map_err(|e| import_invalid("schema", format!("parquet: {e}")))?;
        let checked = crate::recording::import::check_with_provenance(&ctx, &sidecar, &frames, Some(&parquet_kv))
            .map_err(|e| import_invalid(e.reason, e.message))?;
        let mut sc = checked.sidecar;
        sc.id = crate::recording::new_ulid();
        let mut cap_slot = store.reserve_capacity_slot().map_err(ArmError::from)?;
        store.check_free_for_start().map_err(ArmError::from)?;
        let _dataset_pin = store.ensure_and_pin_dataset(&sc.dataset).map_err(ArmError::from)?;
        if let Err(first_err) = store.publish_complete_episode_with_slot(
            &sc,
            &frames,
            None,
            Some(import_token),
            false,
            Some(&mut cap_slot),
        ) {
            if store.path_of(&sc.id).is_ok_and(|p| p.is_file()) {
                store
                    .publish_complete_episode(&sc, &frames, None, Some(import_token), false)
                    .map_err(ArmError::from)?;
            } else {
                return Err(ArmError::from(first_err).into());
            }
        }
        Ok((sc, checked.stale))
    }).await.map_err(|e| ArmError::Internal(format!("import failed: {e}")))?;
    let (sc, stale) = result?;
    tracing::info!("Episode {} imported ({} frames, dataset '{}'{})", sc.id, sc.frames, sc.dataset, if stale { ", stale" } else { "" });
    Ok(Json(serde_json::json!({"id": sc.id, "stale": stale, "episode": sc})))
}

/// `GET /api/v1/sequences`: `{sequences: [sequence + stale_steps + missing_steps + running]}`.
pub async fn get_sequences(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Json<serde_json::Value>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let pub_cfg = supervisor.published_config().await?;
    let list: Vec<_> = pub_cfg.sequences.file.sequences.iter().map(|s| pub_cfg.sequence_view(s)).collect();
    Ok(Json(serde_json::json!({"sequences": list, "revision": pub_cfg.sequences.revision})))
}

/// `GET /api/v1/sequences/{id}`.
pub async fn get_sequence(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::extract::Path(id): axum::extract::Path<String>,
) -> Result<Json<serde_json::Value>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let pub_cfg = supervisor.published_config().await?;
    let s = pub_cfg.sequences.get(&id)
        .ok_or_else(|| ApiError(StatusCode::NOT_FOUND, format!("No sequence with id '{id}'"), "SEQUENCE_NOT_FOUND".into()))?;
    Ok(Json(pub_cfg.sequence_view(s)))
}

/// `GET /api/v1/datasets`: `{datasets: [{name, episodes, duration_s, bytes, created_at, description}]}`.
pub async fn get_datasets(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Json<serde_json::Value>, ApiError> {
    supervisor.ensure_episodes_loaded().await?;
    let store = supervisor.try_episode_store().await?;
    Ok(Json(serde_json::json!({"enabled": store.enabled(), "datasets": store.datasets()})))
}

/// GET /api/v1/grasp/setup: the runtime grasp setup (change it with the WS command
/// `/api/v1/grasp/setup`). `camera_down` says whether a grasp on the current mount acquires
/// camera-down (`crate::grasp::camera_down_mode`; then `grip_pixel_norm` is not the centring
/// aim); null with `camera_down_error` when the setting cannot be served. `width_check` compares
/// `max_grasp_width_m` with the jaw curve (`crate::grasp::grasp_width_check_json`).
pub async fn get_grasp_setup(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    let setup = pub_cfg.grasp_setup();
    let camera_down = setup.as_ref().map(|s| crate::grasp::camera_down_mode(s, &pub_cfg.config.camera_mount));
    let width_check = setup.as_ref().map(|s| crate::grasp::grasp_width_check_json_from_published(&pub_cfg, s.max_grasp_width_m));
    let revision = pub_cfg.grasp_setup_revision;
    let path = deps.setup_path.as_ref().map(|p| p.display().to_string());
    Ok(match setup {
        Some(s) => {
            let mut v = serde_json::json!({"supported": true, "setup": s, "path": path, "revision": revision,
                "width_check": width_check});
            let invalid_tasks = s.invalid_tasks();
            if !invalid_tasks.is_empty() {
                v["invalid_tasks"] = serde_json::json!(invalid_tasks);
            }
            match camera_down {
                Some(Ok(b)) => { v["camera_down"] = serde_json::json!(b); }
                Some(Err(e)) => { v["camera_down"] = serde_json::Value::Null; v["camera_down_error"] = serde_json::json!(e); }
                None => {}
            }
            Json(v).into_response()
        }
        None => Json(serde_json::json!({"supported": false, "setup": null, "path": path, "revision": revision})).into_response(),
    })
}

/// `POST /api/v1/grasp/measure`: one depth measurement at the current pose, no lease and no
/// motion (`crate::depth_measure`).
pub async fn post_grasp_measure(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
    body: axum::body::Bytes,
) -> Result<Json<serde_json::Value>, ApiError> {
    let body: serde_json::Value = if body.is_empty() { serde_json::Value::Null } else {
        serde_json::from_slice(&body).map_err(|e| ApiError(StatusCode::BAD_REQUEST, format!("Body is not JSON: {e}"), "INVALID_COMMAND".into()))?
    };
    Ok(Json(crate::depth_measure::measure(&supervisor, deps.source.as_ref(), &body).await?))
}

/// `POST /api/v1/vision/detector` (operator): switch the detector to the default model of a
/// detection kind (`crate::vision_detector`).
pub async fn post_vision_detector(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
    body: axum::body::Bytes,
) -> Result<Json<serde_json::Value>, ApiError> {
    let body: serde_json::Value = serde_json::from_slice(&body).map_err(|e| ApiError(StatusCode::BAD_REQUEST, format!("Body is not JSON ({e}): send {{\"kind\": \"detect\" | \"segment\"}}"), "INVALID_COMMAND".into()))?;
    Ok(Json(crate::vision_detector::switch(&supervisor, deps.source.as_ref(), &body).await?))
}

/// `POST /api/v1/vision/models` (operator): switch the detector variant and/or depth model slot
/// from the provider's catalogue (`crate::vision_detector::switch_models`).
pub async fn post_vision_models(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
    body: axum::body::Bytes,
) -> Result<Json<serde_json::Value>, ApiError> {
    let body: serde_json::Value = serde_json::from_slice(&body).map_err(|e| {
        ApiError(
            StatusCode::BAD_REQUEST,
            format!("Body is not JSON ({e}): send {{\"detector\"?: name|null, \"depth\"?: name|null}}"),
            "INVALID_COMMAND".into(),
        )
    })?;
    Ok(Json(crate::vision_detector::switch_models(&supervisor, deps.source.as_ref(), &body).await?))
}

/// `GET /api/v1/calibration`: the camera calibration in effect, the live mount and grasp
/// fields, and the backups (`crate::calibration`).
pub async fn get_calibration(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(deps): axum::Extension<crate::calibration::CalibrationDeps>,
) -> Result<Response, ApiError> {
    Ok(Json(crate::calibration::status_result(&supervisor, &deps).await?).into_response())
}

/// `GET /api/v1/workspace/keepout`: effective keep-out boxes and their source.
pub async fn get_keepout(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    Ok(Json(pub_cfg.keepout_state()).into_response())
}

/// `GET /api/v1/poses`: stored named poses (no lease).
pub async fn get_poses(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    Ok(Json(pub_cfg.poses_response()).into_response())
}

/// `GET /api/v1/safety/collision`: effective collision guard config (scaled thresholds).
pub async fn get_collision(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    let live_active = if !pub_cfg.collision_enabled {
        Some(false)
    } else {
        supervisor.hub().latest().and_then(|s| {
            s.obs
                .collision
                .filter(|c| c.config_revision == pub_cfg.collision_revision)
                .map(|c| c.active)
        })
    };
    Ok(Json(pub_cfg.collision_config(live_active)).into_response())
}

/// `GET /api/v1/safety/describe`: limits, stops and faults of this armd (no lease).
pub async fn get_safety_describe(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    let mut val = crate::safety_describe::build_safety_describe(&pub_cfg);
    if let Some(hw) = val.get_mut("hardware").and_then(serde_json::Value::as_object_mut) {
        hw.insert("operator_auth_enforced".into(), serde_json::json!(auth.is_enforced()));
    }
    Ok(Json(val).into_response())
}

/// `GET /api/v1/gripper/calibration`: current gripper calibration and effective policy (no lease).
pub async fn get_gripper_calibration(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    Ok(Json(pub_cfg.gripper_calibration_response()).into_response())
}

/// GET /api/v1/tool/commissioning
pub async fn get_tool_commissioning(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let pub_cfg = supervisor.published_config().await?;
    Ok(Json(pub_cfg.tool_commissioning_response()).into_response())
}

/// POST /api/v1/tool/commissioning/confirm
pub async fn post_tool_commissioning_confirm(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
    payload: Result<Json<serde_json::Value>, axum::extract::rejection::JsonRejection>,
) -> Result<Response, ApiError> {
    use crate::model::HolderLabel;
    use crate::rt_core::config_iface::ConfigDomain;
    use crate::rt_core::requests::config::{
        capture_config_admission, run_config_commit, ConfigAuthContext, ConfigCandidate,
        ConfigCommitPlan, ReservePrecheck,
    };
    let Json(body) = payload.map_err(|e| {
        ApiError(
            StatusCode::BAD_REQUEST,
            format!("Invalid commissioning confirm body: {e}"),
            "INVALID_COMMAND".into(),
        )
    })?;
    let token = crate::auth::OperatorAuth::extract_token(&headers);
    let admission = capture_config_admission(&supervisor, 0, 0, None);
    let pub_cfg = supervisor.published_config().await?;
    let mut prepared = crate::tool::prepare_commissioning_confirm_off_thread(
        &pub_cfg,
        &body,
        auth.is_enforced(),
    )
    .await?;
    let mut active_tool = pub_cfg.config.active_tool.clone();
    active_tool.commissioning_required = false;
    let write = prepared.write.take();
    let confirmed_at_pub = prepared.confirmed_at.clone();
    let ingress_deadline = std::time::Instant::now() + crate::supervisor::config::CONFIG_PROPOSAL_BUDGET;
    let write_op = crate::rt_core::requests::config::ConfigWriteOp::from(write);
    let proposal = crate::rt_core::requests::config::build_config_proposal_with_deadline(
        &supervisor,
        ConfigDomain::ToolCommissioning,
        prepared.base_revision,
        admission,
        0,
        pub_cfg.workspace_revision,
        ingress_deadline,
    );
    let plan = ConfigCommitPlan {
        proposal,
        auth: ConfigAuthContext {
            admission,
            lease_holder: None,
        },
        precheck: ReservePrecheck::ToolCommissioning {
            tool_id: HolderLabel::new(&prepared.tool_id),
            tool_config_digest: HolderLabel::new(&prepared.tool_config_digest),
        },
        candidate: ConfigCandidate::ToolCommissioning {
            tool_id: HolderLabel::new(&prepared.tool_id),
            tool_config_digest: HolderLabel::new(&prepared.tool_config_digest),
            confirmed_at: prepared.confirmed_at,
        },
        write: write_op,
        expected_workspace_revision: None,
        expected_poses_revision: None,
    };
    let outcome = run_config_commit(
        &supervisor,
        plan,
        move || {
            if auth.is_enforced() && !auth.is_operator(token.as_deref()) {
                Err((
                    "OPERATOR_REQUIRED",
                    crate::supervisor::ArmError::Rejected {
                        status: 403,
                        code: "OPERATOR_REQUIRED".into(),
                        message: "Operator session expired or locked before tool commissioning persisted".into(),
                    },
                ))
            } else {
                Ok(())
            }
        },
        move |cfg, act| {
            cfg.config.active_tool.commissioning_required = false;
            cfg.tool_commissioning_confirmed_at = Some(confirmed_at_pub);
            cfg.tool_commissioning_revision = act.revision;
        },
    )
    .await?;
    let mut resp = serde_json::json!({
        "active_tool": active_tool,
        "commissioning_required": active_tool.commissioning_required,
        "revision": outcome.activated.revision,
        "durability_confirmed": outcome.durability_confirmed,
    });
    if let Some(w) = outcome.durability_warning {
        resp["durability_warning"] = serde_json::json!(w);
    }
    Ok(Json(resp).into_response())
}

/// `GET /api/v1/tool/io`: read-only state of the attached external end-effector (no lease).
pub async fn get_tool_io(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Response, ApiError> {
    match supervisor.tool_io() {
        Some(rt) => Ok(Json(serde_json::json!({
            "attached": true,
            "tool_io": rt.observation(),
        }))
        .into_response()),
        None => Ok(Json(serde_json::json!({
            "attached": false,
            "tool_io": serde_json::Value::Null,
        }))
        .into_response()),
    }
}

/// `POST /api/v1/tool/io/release`: safety escape hatch for explicit vacuum-break release.
///
/// Permitted ONLY during E-Stop / Fault, active `BoundedRetention`, or when no motion lease is
/// held. Refused with `409 LEASE_REQUIRED` during normal leased operation so bystanders cannot
/// drop a held workpiece mid-air.
pub async fn post_tool_io_release(
    State(supervisor): State<Arc<ArmSupervisor>>,
    body: Option<Json<serde_json::Value>>,
) -> Result<Response, ApiError> {
    let Some(rt) = supervisor.tool_io() else {
        return Err(ApiError(
            StatusCode::BAD_REQUEST,
            "no external end-effector I/O is attached".into(),
            "UNSUPPORTED".into(),
        ));
    };
    let view = crate::tool_io::ArmSafetyView::sample_from(&supervisor);
    if !rt.allow_lease_free_release(view) {
        return Err(ApiError(
            StatusCode::CONFLICT,
            "lease-free vacuum release is only permitted during E-Stop/Fault, bounded retention, or when no lease is held and the arm is disarmed; use leased WS /api/v1/tool/io".into(),
            "LEASE_REQUIRED".into(),
        ));
    }
    let val = body.map(|Json(v)| v).unwrap_or(serde_json::Value::Null);
    let zone = super::ws::tool_io::parse_zone_value(val.get("zone")).map_err(|e| {
        ApiError(StatusCode::BAD_REQUEST, e, "INVALID_COMMAND".into())
    })?;
    let vent_ms = super::ws::tool_io::parse_opt_u32(val.get("vent_ms"), "vent_ms").map_err(|e| {
        ApiError(StatusCode::BAD_REQUEST, e, "INVALID_COMMAND".into())
    })?;
    rt.explicit_release(zone, vent_ms).await.map_err(|e| {
        let (status, code, msg) = super::ws::tool_io::map_ee_error(e);
        ApiError(
            StatusCode::from_u16(status).unwrap_or(StatusCode::BAD_GATEWAY),
            msg,
            code.into(),
        )
    })?;
    Ok(Json(serde_json::json!({
        "ok": true,
        "tool_io": rt.observation(),
    }))
    .into_response())
}

#[derive(Debug, Deserialize)]
pub struct UnlockRequest {
    pub pin: String,
    #[serde(default)]
    pub set_cookie: Option<bool>,
}

/// `GET /api/v1/auth/status`: current operator auth status (no lease).
pub async fn auth_status(
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
) -> Json<crate::auth::AuthStatus> {
    let token = crate::auth::OperatorAuth::extract_token(&headers);
    Json(auth.status(token.as_deref()))
}

/// `POST /api/v1/auth/unlock`: validate operator PIN, issue session token + optional HttpOnly cookie.
pub async fn auth_unlock(
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
    payload: Result<Json<UnlockRequest>, axum::extract::rejection::JsonRejection>,
) -> Result<Response, ApiError> {
    let Json(req) = payload.map_err(|e| ApiError(StatusCode::BAD_REQUEST, format!("Invalid unlock request: {e}"), "INVALID_COMMAND".into()))?;
    if !auth.is_enforced() {
        return Ok(Json(serde_json::json!({
            "role": "operator",
            "token": null,
            "expires_in_s": null,
        })).into_response());
    }
    let (token, expires_in_s) = auth.unlock(&req.pin).map_err(|e| match e {
        crate::auth::UnlockError::InvalidPin => ApiError::invalid_pin(),
        crate::auth::UnlockError::RateLimited { retry_after_s } => ApiError::rate_limited(retry_after_s),
        crate::auth::UnlockError::SessionsFull => ApiError(
            StatusCode::SERVICE_UNAVAILABLE,
            "Maximum active operator sessions reached".into(),
            "OPERATOR_SESSIONS_FULL".into(),
        ),
        crate::auth::UnlockError::RngFailed => ApiError(
            StatusCode::INTERNAL_SERVER_ERROR,
            "Failed to generate session token".into(),
            "INTERNAL_ERROR".into(),
        ),
    })?;
    let mut resp = Json(serde_json::json!({
        "role": "operator",
        "token": token,
        "expires_in_s": expires_in_s,
    })).into_response();
    if req.set_cookie != Some(false) {
        let secure = if auth.should_set_secure_cookie(&headers) { "; Secure" } else { "" };
        let cookie = format!(
            "{}={token}; HttpOnly; SameSite=Strict; Path=/; Max-Age={expires_in_s}{secure}",
            crate::auth::SESSION_COOKIE_NAME
        );
        if let Ok(val) = axum::http::HeaderValue::from_str(&cookie) {
            resp.headers_mut().insert(axum::http::header::SET_COOKIE, val);
        }
    }
    Ok(resp)
}

/// `POST /api/v1/auth/lock`: revoke Bearer session (no cookie clearing) or Cockpit Cookie session (clears cookie).
pub async fn auth_lock(
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
) -> Response {
    match crate::auth::OperatorAuth::extract_credential(&headers) {
        crate::auth::AuthCredential::Bearer(tok) => {
            auth.lock(tok.as_deref());
            Json(serde_json::json!({"role": "program"})).into_response()
        }
        crate::auth::AuthCredential::Cookie(tok) => {
            auth.lock(Some(&tok));
            lock_response_clearing_cookie(&auth, &headers)
        }
        crate::auth::AuthCredential::None => lock_response_clearing_cookie(&auth, &headers),
    }
}

fn lock_response_clearing_cookie(auth: &crate::auth::OperatorAuth, headers: &axum::http::HeaderMap) -> Response {
    let secure = if auth.should_set_secure_cookie(headers) { "; Secure" } else { "" };
    let clear_cookie = format!(
        "{}=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0{secure}",
        crate::auth::SESSION_COOKIE_NAME
    );
    let mut resp = Json(serde_json::json!({"role": "program"})).into_response();
    if let Ok(val) = axum::http::HeaderValue::from_str(&clear_cookie) {
        resp.headers_mut().insert(axum::http::header::SET_COOKIE, val);
    }
    resp
}
