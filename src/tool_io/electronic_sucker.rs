//! Electronic-Sucker v3.1.x WebSocket adapter (`ws://<ip>/ws?role=control`).
//!
//! Encapsulates all Electronic-Sucker protocol v1.1 rules:
//! - Exclusive `role=control` handshake (`{"ev":"welcome","role":"control"}` + initial `state`);
//! - Flat integer-only JSON framing (<= 255 bytes, no floats);
//! - Safe handling of firmware responses that omit `"id"` (`invalid_json`, `status`);
//! - Non-preemptive handling of `{"ev":"control_preempted"}` (never ping-pongs `&force=1`);
//! - Controlled single-shot `&force=1` recovery after unintentional network drop while holding;
//! - Watchdog keepalive (`ping` every 2 s ONLY when `Ready`, keepalive enabled, and pump active);
//! - Out-of-band raw `TcpStream` HTTP/1.1 `POST /api/v1/stop` fallback (no `reqwest` dependency);
//! - Explicit error guidance when `.local` mDNS resolution fails on `musl` builds.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, oneshot, watch};
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message as TungMessage;
use tracing::{debug, info, warn};

use super::{
    BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState,
    EndEffectorZone,
};

/// Maximum single-frame JSON payload length accepted by Electronic-Sucker firmware.
pub const MAX_WIRE_FRAME_BYTES: usize = 255;
/// Default watchdog keepalive interval when holding continuously (`ms: 0`).
pub const DEFAULT_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(2);
/// Default command acknowledgement timeout.
pub const DEFAULT_CMD_TIMEOUT: Duration = Duration::from_secs(3);
/// Default connect / handshake timeout.
pub const DEFAULT_CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// Default reconnect backoff bounds.
pub const DEFAULT_RECONNECT_INITIAL: Duration = Duration::from_millis(500);
pub const DEFAULT_RECONNECT_MAX: Duration = Duration::from_secs(5);
/// Default non-intrusive retry interval when connect hits `control_busy` (zombie slot / other client).
pub const DEFAULT_BUSY_RETRY_INTERVAL: Duration = Duration::from_secs(3);
/// Validity window for a single-shot `&force=1` recovery token after an unintentional drop while
/// holding (exceeds firmware's ~14 s TCP keepalive zombie-slot reclamation window).
pub const DEFAULT_RECLAIM_FORCE_TTL: Duration = Duration::from_secs(15);
/// Default out-of-band HTTP `/api/v1/stop` timeout.
pub const DEFAULT_OOB_HTTP_TIMEOUT: Duration = Duration::from_secs(2);
/// Electronic-Sucker hardware zone count.
const MAX_SUCKER_ZONE: u8 = 2;

/// Parsed connection configuration for [`ElectronicSuckerWsAdapter`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ElectronicSuckerConfig {
    pub host: String,
    pub port: u16,
    pub ws_path: String,
    pub default_zone: EndEffectorZone,
    pub default_drop_ms: u32,
    pub keepalive_interval: Duration,
    pub cmd_timeout: Duration,
    pub connect_timeout: Duration,
    pub reconnect_initial: Duration,
    pub reconnect_max: Duration,
    pub busy_retry_interval: Duration,
    pub reclaim_force_ttl: Duration,
    pub oob_http_timeout: Duration,
}

impl ElectronicSuckerConfig {
    /// Parse a user-provided Electronic-Sucker endpoint such as:
    /// - `10.8.0.137`
    /// - `10.8.0.137:80`
    /// - `ws://10.8.0.137/ws`
    /// - `ws://10.8.0.137:80/ws?role=control`
    /// - `ws://127.0.0.1:18080/ws`
    ///
    /// Bare `<host>[:port]` values default to `ws://<host>[:port]/ws`.
    /// Normalizes the path and strips query parameters so the adapter always controls
    /// `?role=control` and `&force=1` explicitly.
    pub fn from_url(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': missing host"));
        }
        let rest = if let Some(idx) = trimmed.find("://") {
            let scheme = &trimmed[..idx];
            if !scheme.eq_ignore_ascii_case("ws") {
                return Err(format!(
                    "invalid Electronic-Sucker URL '{raw}': unsupported scheme '{scheme}://' (expected an IP like 10.8.0.137 or ws://<host>[:port]/ws)"
                ));
            }
            &trimmed[idx + 3..]
        } else {
            trimmed
        };
        if rest.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': missing host"));
        }

        // Split authority from path/query
        let (authority, path_and_query) = match rest.find(['/', '?']) {
            Some(idx) => (&rest[..idx], &rest[idx..]),
            None => (rest, "/ws"),
        };

        let (host, port) = parse_authority(authority, raw)?;

        if path_and_query
            .chars()
            .any(|c| c.is_whitespace() || c.is_control())
        {
            return Err(format!(
                "invalid Electronic-Sucker URL '{raw}': whitespace or control characters are not allowed in path"
            ));
        }

        let path_only = match path_and_query.find('?') {
            Some(idx) => &path_and_query[..idx],
            None => path_and_query,
        };
        let ws_path = if path_only.is_empty() || path_only == "/" {
            "/ws".to_string()
        } else {
            path_only.to_string()
        };

        Ok(Self {
            host,
            port,
            ws_path,
            default_zone: EndEffectorZone::All,
            default_drop_ms: 800,
            keepalive_interval: DEFAULT_KEEPALIVE_INTERVAL,
            cmd_timeout: DEFAULT_CMD_TIMEOUT,
            connect_timeout: DEFAULT_CONNECT_TIMEOUT,
            reconnect_initial: DEFAULT_RECONNECT_INITIAL,
            reconnect_max: DEFAULT_RECONNECT_MAX,
            busy_retry_interval: DEFAULT_BUSY_RETRY_INTERVAL,
            reclaim_force_ttl: DEFAULT_RECLAIM_FORCE_TTL,
            oob_http_timeout: DEFAULT_OOB_HTTP_TIMEOUT,
        })
    }

    /// Build the WebSocket URI with explicit `role=control` and optional `force=1`.
    pub fn control_ws_url(&self, force: bool) -> String {
        let host_fmt = if self.host.contains(':') {
            format!("[{}]", self.host)
        } else {
            self.host.clone()
        };
        let force_q = if force { "&force=1" } else { "" };
        if self.port == 80 {
            format!("ws://{host_fmt}{}?role=control{force_q}", self.ws_path)
        } else {
            format!(
                "ws://{host_fmt}:{}{}?role=control{force_q}",
                self.port, self.ws_path
            )
        }
    }

    /// Host:port address for out-of-band HTTP `POST /api/v1/stop`.
    pub fn http_addr(&self) -> String {
        if self.host.contains(':') {
            format!("[{}]:{}", self.host, self.port)
        } else {
            format!("{}:{}", self.host, self.port)
        }
    }

    /// HTTP `Host` header value.
    pub fn http_host_header(&self) -> String {
        let host_fmt = if self.host.contains(':') {
            format!("[{}]", self.host)
        } else {
            self.host.clone()
        };
        if self.port == 80 {
            host_fmt
        } else {
            format!("{host_fmt}:{}", self.port)
        }
    }

    /// True if the configured host looks like an mDNS `.local` hostname.
    pub fn is_mdns_host(&self) -> bool {
        self.host.to_ascii_lowercase().ends_with(".local")
    }
}

fn parse_authority(authority: &str, raw: &str) -> Result<(String, u16), String> {
    if authority.is_empty() {
        return Err(format!("invalid Electronic-Sucker URL '{raw}': empty host"));
    }
    if authority.chars().any(char::is_whitespace) {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': whitespace is not allowed in host"
        ));
    }
    if authority.chars().any(char::is_control) {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': control characters are not allowed in host"
        ));
    }
    if authority.contains('@') {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': userinfo is not supported"
        ));
    }
    if let Some(after_open) = authority.strip_prefix('[') {
        let close = after_open
            .find(']')
            .ok_or_else(|| format!("invalid Electronic-Sucker URL '{raw}': unclosed IPv6 host"))?;
        let host = after_open[..close].to_string();
        if host.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': empty host"));
        }
        let tail = &after_open[close + 1..];
        let port = if tail.is_empty() {
            80
        } else if let Some(p) = tail.strip_prefix(':') {
            let parsed = p
                .parse::<u16>()
                .map_err(|_| format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"))?;
            if parsed == 0 {
                return Err(format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"));
            }
            parsed
        } else {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': bad authority"));
        };
        return Ok((host, port));
    }

    if authority.contains('[') || authority.contains(']') {
        return Err(format!("invalid Electronic-Sucker URL '{raw}': malformed brackets in host"));
    }

    match authority.rsplit_once(':') {
        Some((h, p)) if !h.is_empty() => {
            if h.contains(':') {
                return Err(format!(
                    "invalid Electronic-Sucker URL '{raw}': bracket IPv6 hosts as [<addr>] and avoid multiple ':'"
                ));
            }
            let port = p
                .parse::<u16>()
                .map_err(|_| format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"))?;
            if port == 0 {
                return Err(format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"));
            }
            Ok((h.to_string(), port))
        }
        Some((_, _)) => Err(format!("invalid Electronic-Sucker URL '{raw}': empty host")),
        None => Ok((authority.to_string(), 80)),
    }
}

fn validate_zone(zone: EndEffectorZone) -> Result<(), EndEffectorError> {
    match zone {
        EndEffectorZone::All => Ok(()),
        EndEffectorZone::Zone(z) if (1..=MAX_SUCKER_ZONE).contains(&z) => Ok(()),
        EndEffectorZone::Zone(z) => Err(EndEffectorError::InvalidZone(format!(
            "zone {z} out of range 1..={MAX_SUCKER_ZONE}"
        ))),
    }
}

/// Format a flat integer-only `pick` JSON frame (<= 255 bytes, no floats).
pub fn encode_pick_frame(
    id: u64,
    zone: EndEffectorZone,
    hold_ms: Option<u32>,
) -> Result<String, EndEffectorError> {
    validate_zone(zone)?;
    let ch_part = match zone {
        EndEffectorZone::All => "\"ch\":\"all\"".to_string(),
        EndEffectorZone::Zone(z) => format!("\"ch\":{z}"),
    };
    let frame = match hold_ms {
        Some(ms) => format!("{{\"id\":{id},\"cmd\":\"pick\",{ch_part},\"ms\":{ms}}}"),
        None => format!("{{\"id\":{id},\"cmd\":\"pick\",{ch_part}}}"),
    };
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `drop` JSON frame (<= 255 bytes, no floats).
pub fn encode_drop_frame(
    id: u64,
    zone: EndEffectorZone,
    vent_ms: Option<u32>,
) -> Result<String, EndEffectorError> {
    validate_zone(zone)?;
    let ch_part = match zone {
        EndEffectorZone::All => "\"ch\":\"all\"".to_string(),
        EndEffectorZone::Zone(z) => format!("\"ch\":{z}"),
    };
    let frame = match vent_ms {
        Some(ms) => {
            let clamped = ms.max(1);
            format!("{{\"id\":{id},\"cmd\":\"drop\",{ch_part},\"ms\":{clamped}}}")
        }
        None => format!("{{\"id\":{id},\"cmd\":\"drop\",{ch_part}}}"),
    };
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `stop` JSON frame.
pub fn encode_stop_frame(id: u64) -> Result<String, EndEffectorError> {
    let frame = format!("{{\"id\":{id},\"cmd\":\"stop\"}}");
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `ping` JSON frame.
pub fn encode_ping_frame(id: u64) -> Result<String, EndEffectorError> {
    let frame = format!("{{\"id\":{id},\"cmd\":\"ping\"}}");
    check_frame_len(&frame)?;
    Ok(frame)
}

fn check_frame_len(frame: &str) -> Result<(), EndEffectorError> {
    if frame.len() > MAX_WIRE_FRAME_BYTES {
        return Err(EndEffectorError::Protocol(format!(
            "wire frame length {} exceeds firmware limit {}",
            frame.len(),
            MAX_WIRE_FRAME_BYTES
        )));
    }
    Ok(())
}

/// Send an out-of-band HTTP/1.1 `POST /api/v1/stop` using raw `TcpStream` (no `reqwest` dep).
///
/// Electronic-Sucker v3.1 guarantees `POST /api/v1/stop` is ALWAYS allowed even when another
/// WebSocket `control` client is connected.
pub async fn send_oob_http_stop(cfg: &ElectronicSuckerConfig) -> Result<(), EndEffectorError> {
    let addr = cfg.http_addr();
    let req = format!(
        "POST /api/v1/stop HTTP/1.1\r\nHost: {}\r\nContent-Type: application/json\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{{}}",
        cfg.http_host_header()
    );
    let io_future = async {
        let mut stream = TcpStream::connect(&addr)
            .await
            .map_err(|e| format_connect_error(cfg, &e.to_string()))?;
        stream
            .write_all(req.as_bytes())
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop write: {e}")))?;
        stream
            .flush()
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop flush: {e}")))?;

        let mut buf = [0u8; 512];
        let n = stream
            .read(&mut buf)
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop read: {e}")))?;
        if n == 0 {
            return Err(EndEffectorError::Transport(
                "oob http stop: empty HTTP response".into(),
            ));
        }
        let resp = String::from_utf8_lossy(&buf[..n]);
        let status_line = resp.lines().next().unwrap_or("");
        if status_line.contains(" 200 ") || status_line.ends_with(" 200") {
            Ok(())
        } else {
            Err(EndEffectorError::Protocol(format!(
                "oob http stop unexpected status: {status_line}"
            )))
        }
    };

    tokio::time::timeout(cfg.oob_http_timeout, io_future)
        .await
        .map_err(|_| EndEffectorError::Timeout)?
}

fn format_connect_error(cfg: &ElectronicSuckerConfig, detail: &str) -> EndEffectorError {
    if cfg.is_mdns_host() {
        EndEffectorError::Transport(format!(
            "failed to connect to {} ({detail}); note: musl static builds cannot resolve '.local' mDNS hostnames — use a static IP such as ws://10.8.0.137/ws or configure local DNS",
            cfg.http_addr()
        ))
    } else {
        EndEffectorError::Transport(format!("failed to connect to {}: {detail}", cfg.http_addr()))
    }
}

enum AdapterCmd {
    Engage {
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Release {
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    EmergencyCut {
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Takeover {
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Shutdown {
        reply: oneshot::Sender<()>,
    },
}

fn zone_to_mask(zone: EndEffectorZone) -> u32 {
    match zone {
        EndEffectorZone::All => 0b11,
        EndEffectorZone::Zone(z) if (1..=MAX_SUCKER_ZONE).contains(&z) => 1u32 << (z - 1),
        EndEffectorZone::Zone(_) => 0,
    }
}

enum PendingOp {
    Engage(u32),
    Release(u32),
    EmergencyCut,
}

struct PendingReply {
    id: u64,
    op: PendingOp,
    reply: oneshot::Sender<Result<(), EndEffectorError>>,
}

/// Async WebSocket adapter for Electronic-Sucker v3.1.x.
pub struct ElectronicSuckerWsAdapter {
    cfg: ElectronicSuckerConfig,
    cmd_tx: mpsc::Sender<AdapterCmd>,
    state_tx: Arc<watch::Sender<EndEffectorIoState>>,
    state_rx: watch::Receiver<EndEffectorIoState>,
    keepalive_enabled: Arc<AtomicBool>,
}

impl ElectronicSuckerWsAdapter {
    /// Spawn the background Tokio task that manages the `ws://<ip>/ws?role=control` session.
    pub fn spawn(cfg: ElectronicSuckerConfig) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel(32);
        let (state_tx, state_rx) = watch::channel(EndEffectorIoState::disconnected("suction"));
        let state_tx = Arc::new(state_tx);
        let keepalive_enabled = Arc::new(AtomicBool::new(true));

        let task_cfg = cfg.clone();
        let task_state_tx = state_tx.clone();
        let task_keepalive = keepalive_enabled.clone();
        tokio::spawn(async move {
            run_adapter_loop(task_cfg, cmd_rx, task_state_tx, task_keepalive).await;
        });

        Self {
            cfg,
            cmd_tx,
            state_tx,
            state_rx,
            keepalive_enabled,
        }
    }

    pub fn config(&self) -> &ElectronicSuckerConfig {
        &self.cfg
    }
}

impl EndEffectorIo for ElectronicSuckerWsAdapter {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_rx.clone()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            validate_zone(zone)?;
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Engage {
                    zone,
                    hold_ms,
                    reply: tx,
                })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            validate_zone(zone)?;
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Release {
                    zone,
                    vent_ms,
                    reply: tx,
                })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let ws_res = async {
                let (tx, rx) = oneshot::channel();
                self.cmd_tx
                    .send(AdapterCmd::EmergencyCut { reply: tx })
                    .await
                    .map_err(|_| EndEffectorError::Closed)?;
                tokio::time::timeout(self.cfg.cmd_timeout, rx)
                    .await
                    .map_err(|_| EndEffectorError::Timeout)?
                    .map_err(|_| EndEffectorError::Closed)?
            }
            .await;

            match ws_res {
                Ok(()) => Ok(()),
                Err(ws_err) => {
                    warn!(
                        "Electronic-Sucker WS emergency_cut failed ({ws_err}); falling back to out-of-band HTTP POST /api/v1/stop"
                    );
                    let res = send_oob_http_stop(&self.cfg).await;
                    if res.is_ok() {
                        self.state_tx.send_modify(|s| {
                            s.vacuum = false;
                            s.actuating_mask = 0;
                            s.venting_mask = 0;
                            s.engaged_mask = 0;
                            s.vacuum_engaged = None;
                        });
                    }
                    res
                }
            }
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Takeover { reply: tx })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.connect_timeout + self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive_enabled.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async move {
            let (tx, rx) = oneshot::channel();
            if self.cmd_tx.send(AdapterCmd::Shutdown { reply: tx }).await.is_ok() {
                let _ = tokio::time::timeout(Duration::from_secs(2), rx).await;
            }
        })
    }
}

enum SessionExit {
    Shutdown(oneshot::Sender<()>),
    Preempted(String),
    Disconnected {
        reason: String,
        was_holding: bool,
    },
}

async fn run_adapter_loop(
    cfg: ElectronicSuckerConfig,
    mut cmd_rx: mpsc::Receiver<AdapterCmd>,
    state_tx: Arc<watch::Sender<EndEffectorIoState>>,
    keepalive_enabled: Arc<AtomicBool>,
) {
    let mut next_id: u64 = 1;
    let mut backoff = cfg.reconnect_initial;
    // Force-reclaim token with TTL: ONLY consumed after TCP/WS connect succeeds and enters
    // handshake so transient connect timeouts never silently discard the reclaim token.
    let mut reclaim_force_until: Option<tokio::time::Instant> = None;
    let mut explicit_force = false;
    let mut pending_takeover_reply: Option<oneshot::Sender<Result<(), EndEffectorError>>> = None;

    loop {
        let now = tokio::time::Instant::now();
        if reclaim_force_until.is_some_and(|deadline| now >= deadline) {
            reclaim_force_until = None;
        }
        let force_now = explicit_force || reclaim_force_until.is_some();
        update_link_state(&state_tx, EndEffectorLinkState::Connecting, None);

        let url = cfg.control_ws_url(force_now);
        debug!("Connecting to Electronic-Sucker control WS: {url}");

        let connect_res = tokio::time::timeout(cfg.connect_timeout, connect_async(&url)).await;
        let ws_stream = match connect_res {
            Ok(Ok((stream, _))) => stream,
            Ok(Err(e)) => {
                let err = format_connect_error(&cfg, &e.to_string());
                warn!("{err}");
                if let Some(reply) = pending_takeover_reply.take() {
                    explicit_force = false;
                    let _ = reply.send(Err(err.clone()));
                }
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
            Err(_) => {
                let err = format_connect_error(&cfg, "connect timeout");
                warn!("{err}");
                if let Some(reply) = pending_takeover_reply.take() {
                    explicit_force = false;
                    let _ = reply.send(Err(err.clone()));
                }
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
        };

        // TCP + WS upgrade succeeded: consume the single-shot force tokens now.
        explicit_force = false;
        reclaim_force_until = None;

        let (mut ws_tx, mut ws_rx) = ws_stream.split();

        // Handshake: wait for `welcome(role=control)` + initial `state` (or control_busy error).
        match complete_handshake(&cfg, &mut ws_rx, &state_tx).await {
            Ok(()) => {
                info!("Electronic-Sucker control WS ready at {}", cfg.control_ws_url(false));
                backoff = cfg.reconnect_initial;
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Ok(()));
                }
            }
            Err(EndEffectorError::ControlBusy) => {
                // Control slot busy on connect (either our own 14 s TCP keepalive zombie slot
                // after an idle Wi-Fi blip, or another client): DO NOT permanently park in
                // Preempted, and DO NOT force-steal; retry slowly WITHOUT force=1 so we self-heal
                // once the slot clears, while still honoring explicit takeover().
                let msg = "control slot busy on Electronic-Sucker; retrying without force=1 (call takeover to force reclaim)".to_string();
                warn!("{msg}");
                update_link_state(&state_tx, EndEffectorLinkState::ControlBusy, Some(msg));
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Err(EndEffectorError::ControlBusy));
                }
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    cfg.busy_retry_interval,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                continue;
            }
            Err(err) => {
                warn!("Electronic-Sucker handshake failed: {err}");
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Err(err));
                }
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
        }

        // Active session loop.
        match run_active_session(
            &cfg,
            &mut ws_tx,
            &mut ws_rx,
            &mut cmd_rx,
            &state_tx,
            &keepalive_enabled,
            &mut next_id,
        )
        .await
        {
            SessionExit::Shutdown(reply) => {
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, None);
                let _ = reply.send(());
                return;
            }
            SessionExit::Preempted(msg) => {
                warn!("Electronic-Sucker control preempted: {msg}");
                reclaim_force_until = None;
                update_link_state(&state_tx, EndEffectorLinkState::Preempted, Some(msg));
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                // Strictly DO NOT auto-reconnect with force=1; wait for explicit takeover().
                if !wait_while_preempted(&mut cmd_rx, &mut explicit_force, &mut pending_takeover_reply).await {
                    return;
                }
            }
            SessionExit::Disconnected { reason, was_holding } => {
                warn!("Electronic-Sucker WS disconnected ({reason}); scheduling reconnect");
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(reason));
                // Controlled single-shot force=1 ONLY when recovering our own dropped holding
                // session so we don't stall behind the 14 s TCP Keepalive zombie slot, with a TTL
                // that survives transient connect_async timeouts.
                reclaim_force_until = was_holding.then(|| tokio::time::Instant::now() + cfg.reclaim_force_ttl);
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
            }
        }
    }
}

async fn complete_handshake<S>(
    cfg: &ElectronicSuckerConfig,
    ws_rx: &mut S,
    state_tx: &watch::Sender<EndEffectorIoState>,
) -> Result<(), EndEffectorError>
where
    S: StreamExt<Item = Result<TungMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let handshake_future = async {
        let mut got_welcome = false;
        let mut got_state = false;
        while !(got_welcome && got_state) {
            let Some(frame) = ws_rx.next().await else {
                return Err(EndEffectorError::Transport("closed during handshake".into()));
            };
            let msg = frame.map_err(|e| EndEffectorError::Transport(e.to_string()))?;
            let text = match msg {
                TungMessage::Text(t) => t,
                TungMessage::Ping(_) | TungMessage::Pong(_) => continue,
                TungMessage::Close(_) => {
                    return Err(EndEffectorError::Transport("peer closed during handshake".into()));
                }
                _ => continue,
            };
            let val: serde_json::Value = serde_json::from_str(text.as_str())
                .map_err(|e| EndEffectorError::Protocol(format!("invalid JSON in handshake: {e}")))?;

            if let Some(err_code) = val.get("err").and_then(|v| v.as_str()) {
                return Err(map_firmware_error(err_code, val.get("detail").and_then(|v| v.as_str())));
            }

            match val.get("ev").and_then(|v| v.as_str()) {
                Some("welcome") => {
                    let role = val.get("role").and_then(|v| v.as_str()).unwrap_or("");
                    if role != "control" {
                        return Err(EndEffectorError::ReadonlyRole);
                    }
                    got_welcome = true;
                }
                Some("state") => {
                    apply_state_event(state_tx, &val, EndEffectorLinkState::Ready);
                    got_state = true;
                }
                _ => {}
            }
        }
        Ok(())
    };

    tokio::time::timeout(cfg.connect_timeout, handshake_future)
        .await
        .map_err(|_| EndEffectorError::Timeout)?
}

async fn run_active_session<Tx, Rx>(
    cfg: &ElectronicSuckerConfig,
    ws_tx: &mut Tx,
    ws_rx: &mut Rx,
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    state_tx: &watch::Sender<EndEffectorIoState>,
    keepalive_enabled: &Arc<AtomicBool>,
    next_id: &mut u64,
) -> SessionExit
where
    Tx: SinkExt<TungMessage, Error = tokio_tungstenite::tungstenite::Error> + Unpin,
    Rx: StreamExt<Item = Result<TungMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let mut pending: VecDeque<PendingReply> = VecDeque::new();
    let mut keepalive_tick = tokio::time::interval(cfg.keepalive_interval);
    keepalive_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    // Consume immediate first tick so we don't fire ping at t=0.
    keepalive_tick.tick().await;

    loop {
        tokio::select! {
            _ = keepalive_tick.tick() => {
                let st = state_tx.borrow().clone();
                if st.link == EndEffectorLinkState::Ready
                    && keepalive_enabled.load(Ordering::Acquire)
                    && st.is_holding_output()
                {
                    let id = alloc_id(next_id);
                    if let Ok(frame) = encode_ping_frame(id) {
                        if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                            fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                            return SessionExit::Disconnected {
                                reason: format!("ping send error: {e}"),
                                was_holding: st.is_holding_output(),
                            };
                        }
                    }
                }
            }
            maybe_cmd = cmd_rx.recv() => {
                let Some(cmd) = maybe_cmd else {
                    fail_all_pending(&mut pending, EndEffectorError::Closed);
                    return SessionExit::Disconnected {
                        reason: "command channel closed".into(),
                        was_holding: false,
                    };
                };
                match cmd {
                    AdapterCmd::Engage { zone, hold_ms, reply } => {
                        let id = alloc_id(next_id);
                        match encode_pick_frame(id, zone, hold_ms) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("pick send error: {e}"),
                                        was_holding: state_tx.borrow().is_holding_output(),
                                    };
                                }
                                pending.push_back(PendingReply {
                                    id,
                                    op: PendingOp::Engage(zone_to_mask(zone)),
                                    reply,
                                });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::Release { zone, vent_ms, reply } => {
                        let id = alloc_id(next_id);
                        match encode_drop_frame(id, zone, vent_ms) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("drop send error: {e}"),
                                        was_holding: state_tx.borrow().is_holding_output(),
                                    };
                                }
                                pending.push_back(PendingReply {
                                    id,
                                    op: PendingOp::Release(zone_to_mask(zone)),
                                    reply,
                                });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::EmergencyCut { reply } => {
                        let id = alloc_id(next_id);
                        match encode_stop_frame(id) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("stop send error: {e}"),
                                        was_holding: false,
                                    };
                                }
                                pending.push_back(PendingReply {
                                    id,
                                    op: PendingOp::EmergencyCut,
                                    reply,
                                });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::Takeover { reply } => {
                        // Already holding control; confirm immediately.
                        let _ = reply.send(Ok(()));
                    }
                    AdapterCmd::Shutdown { reply } => {
                        fail_all_pending(&mut pending, EndEffectorError::Closed);
                        return SessionExit::Shutdown(reply);
                    }
                }
            }
            maybe_msg = ws_rx.next() => {
                let Some(frame) = maybe_msg else {
                    let was_holding = state_tx.borrow().is_holding_output();
                    fail_all_pending(&mut pending, EndEffectorError::Transport("ws closed".into()));
                    return SessionExit::Disconnected {
                        reason: "peer closed stream".into(),
                        was_holding,
                    };
                };
                match frame {
                    Ok(TungMessage::Text(text)) => {
                        let Ok(val) = serde_json::from_str::<serde_json::Value>(text.as_str()) else {
                            warn!("Ignoring malformed JSON from Electronic-Sucker: {}", text.as_str());
                            continue;
                        };
                        if let Some(ev) = val.get("ev").and_then(|v| v.as_str()) {
                            match ev {
                                "state" => {
                                    apply_state_event(state_tx, &val, EndEffectorLinkState::Ready);
                                }
                                "control_preempted" => {
                                    fail_all_pending(&mut pending, EndEffectorError::Preempted);
                                    return SessionExit::Preempted(
                                        "preempted by another ?role=control&force=1 client".into(),
                                    );
                                }
                                "watchdog" => {
                                    warn!("Electronic-Sucker firmware watchdog tripped (outputs cut)");
                                    state_tx.send_modify(|s| {
                                        s.last_error = Some("firmware watchdog tripped".into());
                                    });
                                }
                                "wifi_reset" => {
                                    warn!("Electronic-Sucker reported wifi_reset");
                                    state_tx.send_modify(|s| {
                                        s.last_error = Some("device wifi_reset".into());
                                    });
                                }
                                _ => {}
                            }
                            continue;
                        }

                        // Command reply: `{"id": N, "ok": ...}` or `{"id"?: N, "err": ...}`
                        let resp_id = val.get("id").and_then(|v| v.as_u64());
                        if let Some(err_code) = val.get("err").and_then(|v| v.as_str()) {
                            let err = map_firmware_error(
                                err_code,
                                val.get("detail").and_then(|v| v.as_str()),
                            );
                            resolve_pending(&mut pending, resp_id, Err(err.clone()));
                            state_tx.send_modify(|s| {
                                s.last_error = Some(err.to_string());
                            });
                            if matches!(err, EndEffectorError::ReadonlyRole) {
                                fail_all_pending(&mut pending, EndEffectorError::Preempted);
                                return SessionExit::Preempted("role degraded to readonly".into());
                            }
                            continue;
                        }
                        if val.get("ok").is_some() {
                            if let Some(op) = resolve_pending(&mut pending, resp_id, Ok(())) {
                                state_tx.send_modify(|s| match op {
                                    PendingOp::Engage(mask) => {
                                        s.actuating_mask |= mask;
                                        s.vacuum = s.actuating_mask != 0;
                                    }
                                    PendingOp::Release(mask) => {
                                        s.actuating_mask &= !mask;
                                        s.vacuum = s.actuating_mask != 0;
                                    }
                                    PendingOp::EmergencyCut => {
                                        s.actuating_mask = 0;
                                        s.vacuum = false;
                                        s.venting_mask = 0;
                                    }
                                });
                            }
                        }
                    }
                    Ok(TungMessage::Ping(p)) => {
                        let _ = ws_tx.send(TungMessage::Pong(p)).await;
                    }
                    Ok(TungMessage::Pong(_)) => {}
                    Ok(TungMessage::Close(_)) => {
                        let was_holding = state_tx.borrow().is_holding_output();
                        fail_all_pending(&mut pending, EndEffectorError::Transport("ws close frame".into()));
                        return SessionExit::Disconnected {
                            reason: "received close frame".into(),
                            was_holding,
                        };
                    }
                    Ok(_) => {}
                    Err(e) => {
                        let was_holding = state_tx.borrow().is_holding_output();
                        fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                        return SessionExit::Disconnected {
                            reason: format!("ws read error: {e}"),
                            was_holding,
                        };
                    }
                }
            }
        }
    }
}

/// Wait during reconnect backoff while still servicing Shutdown / Takeover / immediate rejections.
/// Returns `false` when shutdown was requested.
async fn wait_during_backoff(
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    state_tx: &watch::Sender<EndEffectorIoState>,
    delay: Duration,
    next_force: &mut bool,
    pending_takeover_reply: &mut Option<oneshot::Sender<Result<(), EndEffectorError>>>,
) -> bool {
    let sleep = tokio::time::sleep(delay);
    tokio::pin!(sleep);
    loop {
        tokio::select! {
            _ = &mut sleep => return true,
            maybe_cmd = cmd_rx.recv() => {
                let Some(cmd) = maybe_cmd else { return false; };
                match cmd {
                    AdapterCmd::Engage { reply, .. }
                    | AdapterCmd::Release { reply, .. }
                    | AdapterCmd::EmergencyCut { reply } => {
                        let err = if state_tx.borrow().link == EndEffectorLinkState::ControlBusy {
                            EndEffectorError::ControlBusy
                        } else {
                            EndEffectorError::NotReady
                        };
                        let _ = reply.send(Err(err));
                    }
                    AdapterCmd::Takeover { reply } => {
                        *next_force = true;
                        *pending_takeover_reply = Some(reply);
                        return true;
                    }
                    AdapterCmd::Shutdown { reply } => {
                        update_link_state(state_tx, EndEffectorLinkState::Disconnected, None);
                        let _ = reply.send(());
                        return false;
                    }
                }
            }
        }
    }
}

/// Park the adapter in `Preempted` state without reconnecting until explicit `takeover()` or
/// `shutdown()`. Returns `false` on shutdown.
async fn wait_while_preempted(
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    next_force: &mut bool,
    pending_takeover_reply: &mut Option<oneshot::Sender<Result<(), EndEffectorError>>>,
) -> bool {
    while let Some(cmd) = cmd_rx.recv().await {
        match cmd {
            AdapterCmd::Engage { reply, .. }
            | AdapterCmd::Release { reply, .. }
            | AdapterCmd::EmergencyCut { reply } => {
                let _ = reply.send(Err(EndEffectorError::Preempted));
            }
            AdapterCmd::Takeover { reply } => {
                *next_force = true;
                *pending_takeover_reply = Some(reply);
                return true;
            }
            AdapterCmd::Shutdown { reply } => {
                let _ = reply.send(());
                return false;
            }
        }
    }
    false
}

fn alloc_id(next_id: &mut u64) -> u64 {
    let id = *next_id;
    *next_id = next_id.wrapping_add(1).max(1);
    id
}

fn resolve_pending(
    pending: &mut VecDeque<PendingReply>,
    resp_id: Option<u64>,
    result: Result<(), EndEffectorError>,
) -> Option<PendingOp> {
    match resp_id {
        Some(id) => {
            if let Some(pos) = pending.iter().position(|p| p.id == id) {
                if let Some(entry) = pending.remove(pos) {
                    let _ = entry.reply.send(result);
                    return Some(entry.op);
                }
            }
            None
        }
        None => {
            // Firmware omits `"id"` on `invalid_json` errors and `status` replies.
            // Fail/resolve the oldest in-flight request instead of hanging until timeout.
            if let Some(entry) = pending.pop_front() {
                let _ = entry.reply.send(result);
                return Some(entry.op);
            }
            None
        }
    }
}

fn fail_all_pending(pending: &mut VecDeque<PendingReply>, err: EndEffectorError) {
    while let Some(entry) = pending.pop_front() {
        let _ = entry.reply.send(Err(err.clone()));
    }
}

fn update_link_state(
    state_tx: &watch::Sender<EndEffectorIoState>,
    link: EndEffectorLinkState,
    last_error: Option<String>,
) {
    state_tx.send_modify(|s| {
        s.link = link;
        if link != EndEffectorLinkState::Ready {
            // Preserve last commanded/observed actuation (`actuating_mask` / `vacuum`) as
            // unknown/holding across link drops so safety interlocks never misclassify a
            // disconnect as idle, latch Released, or fire an out-of-band HTTP stop.
            s.vacuum = s.actuating_mask != 0;
            s.venting_mask = 0;
            s.engaged_mask = 0;
            s.vacuum_engaged = None;
        }
        if last_error.is_some() {
            s.last_error = last_error;
        } else if link == EndEffectorLinkState::Ready {
            s.last_error = None;
        }
    });
}

fn apply_state_event(
    state_tx: &watch::Sender<EndEffectorIoState>,
    val: &serde_json::Value,
    link: EndEffectorLinkState,
) {
    let actuating_mask = parse_zone_mask(val.get("pump"));
    let venting_mask = parse_zone_mask(val.get("valve"));
    let sensor = val.get("sensor");
    let sensor_present = sensor
        .and_then(|s| s.get("present"))
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let vacuum_engaged = if sensor_present {
        sensor.and_then(|s| s.get("gripped")).and_then(|v| v.as_bool())
    } else {
        None
    };
    let engaged_mask = if vacuum_engaged == Some(true) {
        actuating_mask
    } else {
        0
    };

    state_tx.send_modify(|s| {
        s.link = link;
        s.actuating_mask = actuating_mask;
        s.venting_mask = venting_mask;
        s.vacuum = actuating_mask != 0;
        s.vacuum_engaged = vacuum_engaged;
        s.engaged_mask = engaged_mask;
        s.vendor_diag = val.clone();
    });
}

fn parse_zone_mask(arr: Option<&serde_json::Value>) -> u32 {
    let Some(items) = arr.and_then(|v| v.as_array()) else {
        return 0;
    };
    let mut mask = 0u32;
    for (idx, item) in items.iter().take(32).enumerate() {
        let on = item
            .as_u64()
            .map(|n| n != 0)
            .or_else(|| item.as_bool())
            .unwrap_or(false);
        if on {
            mask |= 1u32 << idx;
        }
    }
    mask
}

fn map_firmware_error(code: &str, detail: Option<&str>) -> EndEffectorError {
    match code {
        "control_busy" => EndEffectorError::ControlBusy,
        "readonly_role" => EndEffectorError::ReadonlyRole,
        "invalid_channel" => {
            EndEffectorError::InvalidZone(detail.unwrap_or("invalid_channel").into())
        }
        "timeout" => EndEffectorError::Timeout,
        other => match detail {
            Some(d) if !d.is_empty() => EndEffectorError::Protocol(format!("{other}: {d}")),
            _ => EndEffectorError::Protocol(other.to_string()),
        },
    }
}

#[cfg(test)]
#[path = "electronic_sucker_tests.rs"]
mod tests;
