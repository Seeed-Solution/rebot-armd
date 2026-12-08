use std::sync::Arc;
use axum::{extract::State, http::StatusCode, Json};

use crate::supervisor::ArmSupervisor;
use super::{
    ApiError, HeartbeatRequest, HeartbeatResponse, HomeRequest, JogRequest, MotionResponse,
    ServoRequest, TorqueRequest, TorqueResponse,
};

// Actuator authority is bound to the WebSocket that acquired the lease. REST
// cannot prove that identity using a caller-supplied client id or generation.
pub(super) async fn actuator_requires_connection_lease(supervisor: &ArmSupervisor) -> ApiError {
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
