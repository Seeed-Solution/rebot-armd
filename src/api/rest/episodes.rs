use std::path::PathBuf;
use std::sync::Arc;
use axum::{extract::State, http::StatusCode, response::{IntoResponse, Response}, Json};
use serde::Deserialize;

use crate::supervisor::{ArmError, ArmSupervisor};
use super::{ApiError, RecordActionResponse, StartRecordRequest};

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
