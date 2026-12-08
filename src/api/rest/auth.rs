use axum::{http::StatusCode, response::{IntoResponse, Response}, Json};
use serde::Deserialize;

use super::ApiError;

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
