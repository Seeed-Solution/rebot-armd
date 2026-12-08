use std::sync::Arc;
use axum::{extract::State, http::StatusCode, response::{IntoResponse, Response}, Json};

use crate::supervisor::ArmSupervisor;
use super::ApiError;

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
