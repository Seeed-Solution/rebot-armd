//! Off-RT MuJoCo simulator I/O adapter (`--tool-url sim://127.0.0.1:8090`).
//!
//! Bridges [`EndEffectorIo`] semantic operations (`engage`, `release`, `emergency_cut`)
//! to `rebot-sim`'s HTTP `/sim/io` route (`{"vacuum": true|false}` / `{"io": {"vacuum", "vacuum_engaged"}}`),
//! allowing `armd --follower sim` to run the exact same `ToolIoRuntime`, `Step::ToolIo` sequences,
//! SAFE-HOLD retention/release rules, and cockpit suction UI against live MuJoCo physics.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

use serde_json::json;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::{watch, Mutex, Notify};
use tokio::task::JoinHandle;
use tracing::{debug, warn};

use super::{
    BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState,
    EndEffectorZone, DEFAULT_VENT_MS,
};

const DEFAULT_SIM_IO_PORT: u16 = 8090;
const SIM_IO_POLL_INTERVAL: Duration = Duration::from_millis(100);
const SIM_IO_HTTP_TIMEOUT: Duration = Duration::from_millis(1500);
const MAX_SIM_IO_RESPONSE_BYTES: usize = 64 * 1024;
const ALL_ZONES_MASK: u32 = 0b11;

/// Configuration for [`SimIoAdapter`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimIoConfig {
    /// Target `host:port` TCP address (e.g. `127.0.0.1:8090`).
    pub addr: String,
    /// HTTP request path (default `/sim/io`).
    pub path: String,
    /// Full HTTP endpoint URL (e.g. `http://127.0.0.1:8090/sim/io`).
    pub io_url: String,
    /// Poll interval for syncing live `vacuum_engaged` weld state from MuJoCo.
    pub poll_interval: Duration,
}

impl SimIoConfig {
    /// Parse a `sim://` tool URL (`sim://127.0.0.1:8090` or `sim://127.0.0.1:8090/sim/io`).
    pub fn from_url(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        let rest = trimmed
            .strip_prefix("sim://")
            .or_else(|| trimmed.strip_prefix("SIM://"))
            .ok_or_else(|| format!("sim tool URL must start with sim://, got '{trimmed}'"))?;
        if rest.is_empty() || rest.contains(char::is_whitespace) {
            return Err(format!("invalid sim tool URL '{trimmed}'"));
        }
        let (authority, path) = match rest.find('/') {
            Some(idx) => (&rest[..idx], &rest[idx..]),
            None => (rest, "/sim/io"),
        };
        if authority.is_empty() {
            return Err(format!("missing host in sim tool URL '{trimmed}'"));
        }
        let addr = if authority.contains(':') {
            authority.to_string()
        } else {
            format!("{authority}:{DEFAULT_SIM_IO_PORT}")
        };
        let path = if path.is_empty() || path == "/" {
            "/sim/io".to_string()
        } else {
            path.to_string()
        };
        let io_url = format!("http://{addr}{path}");
        Ok(Self {
            addr,
            path,
            io_url,
            poll_interval: SIM_IO_POLL_INTERVAL,
        })
    }
}

fn zone_to_mask(zone: EndEffectorZone) -> Result<u32, EndEffectorError> {
    match zone {
        EndEffectorZone::All => Ok(ALL_ZONES_MASK),
        EndEffectorZone::Zone(1) => Ok(0b01),
        EndEffectorZone::Zone(2) => Ok(0b10),
        EndEffectorZone::Zone(n) => Err(EndEffectorError::InvalidZone(format!(
            "sim suction supports zones 1..=2, got {n}"
        ))),
    }
}

/// Minimal zero-dependency HTTP/1.1 JSON client over `tokio::net::TcpStream` (`Connection: close`).
async fn http_json_request(
    cfg: &SimIoConfig,
    method: &str,
    body: Option<&serde_json::Value>,
) -> Result<(u16, serde_json::Value), String> {
    let payload = body
        .map(|v| serde_json::to_string(v).map_err(|e| format!("encode JSON: {e}")))
        .transpose()?;
    let mut req = format!(
        "{method} {} HTTP/1.1\r\nHost: {}\r\nConnection: close\r\nAccept: application/json\r\n",
        cfg.path, cfg.addr
    );
    if let Some(ref json_body) = payload {
        req.push_str(&format!(
            "Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
            json_body.len(),
            json_body
        ));
    } else {
        req.push_str("\r\n");
    }

    let raw = tokio::time::timeout(SIM_IO_HTTP_TIMEOUT, async {
        let mut stream = TcpStream::connect(&cfg.addr)
            .await
            .map_err(|e| format!("connect {}: {e}", cfg.addr))?;
        stream
            .write_all(req.as_bytes())
            .await
            .map_err(|e| format!("write request: {e}"))?;
        let mut buf = Vec::with_capacity(512);
        let mut chunk = [0u8; 2048];
        loop {
            let n = stream
                .read(&mut chunk)
                .await
                .map_err(|e| format!("read response: {e}"))?;
            if n == 0 {
                break;
            }
            buf.extend_from_slice(&chunk[..n]);
            if buf.len() > MAX_SIM_IO_RESPONSE_BYTES {
                return Err("sim/io HTTP response exceeded 64 KiB".into());
            }
        }
        Ok::<Vec<u8>, String>(buf)
    })
    .await
    .map_err(|_| format!("HTTP {method} {} timed out", cfg.io_url))??;

    let header_end = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "malformed HTTP response (missing header separator)".to_string())?;
    let header_text = std::str::from_utf8(&raw[..header_end])
        .map_err(|e| format!("non-UTF8 HTTP headers: {e}"))?;
    let status_line = header_text
        .lines()
        .next()
        .ok_or_else(|| "empty HTTP status line".to_string())?;
    let status: u16 = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .ok_or_else(|| format!("invalid HTTP status line '{status_line}'"))?;
    let body_bytes = &raw[header_end + 4..];
    let parsed: serde_json::Value = serde_json::from_slice(body_bytes)
        .map_err(|e| format!("decode /sim/io JSON: {e}"))?;
    Ok((status, parsed))
}

struct SimIoInner {
    cfg: SimIoConfig,
    state_tx: watch::Sender<EndEffectorIoState>,
    active_zone_mask: AtomicU32,
    venting_mask: AtomicU32,
    shutdown_flag: AtomicBool,
    shutdown_notify: Notify,
    task: Mutex<Option<JoinHandle<()>>>,
}

/// Off-RT adapter bridging [`EndEffectorIo`] to `rebot-sim` HTTP `/sim/io`.
pub struct SimIoAdapter {
    inner: Arc<SimIoInner>,
}

impl SimIoAdapter {
    /// Spawn the background `/sim/io` poller and return the adapter.
    pub fn spawn(cfg: SimIoConfig) -> Self {
        let mut init = EndEffectorIoState::disconnected("suction");
        init.link = EndEffectorLinkState::Connecting;
        init.vendor_diag = json!({
            "transport": "mujoco_sim_io",
            "url": cfg.io_url,
        });
        let (state_tx, _) = watch::channel(init);
        let inner = Arc::new(SimIoInner {
            cfg,
            state_tx,
            active_zone_mask: AtomicU32::new(ALL_ZONES_MASK),
            venting_mask: AtomicU32::new(0),
            shutdown_flag: AtomicBool::new(false),
            shutdown_notify: Notify::new(),
            task: Mutex::new(None),
        });
        let inner_bg = inner.clone();
        let handle = tokio::spawn(async move {
            poll_loop(inner_bg).await;
        });
        if let Ok(mut guard) = inner.task.try_lock() {
            *guard = Some(handle);
        }
        Self { inner }
    }

    async fn post_vacuum(&self, vacuum: bool) -> Result<(), EndEffectorError> {
        let (status, body) = http_json_request(
            &self.inner.cfg,
            "POST",
            Some(&json!({ "vacuum": vacuum })),
        )
        .await
        .map_err(EndEffectorError::Transport)?;
        if !(200..300).contains(&status) {
            let msg = body
                .get("error")
                .and_then(serde_json::Value::as_str)
                .unwrap_or("sim io rejected command");
            return Err(EndEffectorError::Protocol(format!("HTTP {status}: {msg}")));
        }
        apply_sim_io_payload(&self.inner, &body);
        Ok(())
    }
}

fn apply_sim_io_payload(inner: &SimIoInner, body: &serde_json::Value) {
    let io = body.get("io").unwrap_or(body);
    let vacuum = io
        .get("vacuum")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let engaged = io
        .get("vacuum_engaged")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let zmask = inner.active_zone_mask.load(Ordering::Relaxed);
    let vmask = inner.venting_mask.load(Ordering::Relaxed);
    let next = EndEffectorIoState {
        kind: "suction".into(),
        link: EndEffectorLinkState::Ready,
        vacuum,
        vacuum_engaged: Some(engaged),
        actuating_mask: if vacuum { zmask } else { 0 },
        venting_mask: if vacuum { 0 } else { vmask },
        engaged_mask: if engaged { zmask } else { 0 },
        retention_active: false,
        last_error: None,
        vendor_diag: json!({
            "transport": "mujoco_sim_io",
            "url": inner.cfg.io_url,
            "io": io,
        }),
    };
    inner.state_tx.send_if_modified(|cur| {
        if *cur == next {
            false
        } else {
            *cur = next;
            true
        }
    });
}

fn mark_disconnected(inner: &SimIoInner, err: String) {
    inner.state_tx.send_if_modified(|cur| {
        let changed = cur.link != EndEffectorLinkState::Disconnected
            || cur.last_error.as_deref() != Some(err.as_str());
        if changed {
            cur.link = EndEffectorLinkState::Disconnected;
            cur.last_error = Some(err);
        }
        changed
    });
}

async fn poll_once(inner: &SimIoInner) -> Result<(), String> {
    let (status, body) = http_json_request(&inner.cfg, "GET", None).await?;
    if !(200..300).contains(&status) {
        return Err(format!("GET /sim/io returned HTTP {status}"));
    }
    apply_sim_io_payload(inner, &body);
    Ok(())
}

async fn poll_loop(inner: Arc<SimIoInner>) {
    let mut logged_err = false;
    loop {
        if inner.shutdown_flag.load(Ordering::Relaxed) {
            break;
        }
        match poll_once(&inner).await {
            Ok(()) => {
                if logged_err {
                    debug!("SimIoAdapter reconnected to {}", inner.cfg.io_url);
                    logged_err = false;
                }
            }
            Err(e) => {
                if !logged_err {
                    warn!("SimIoAdapter waiting for {}: {e}", inner.cfg.io_url);
                    logged_err = true;
                }
                mark_disconnected(&inner, e);
            }
        }
        tokio::select! {
            _ = inner.shutdown_notify.notified() => break,
            _ = tokio::time::sleep(inner.cfg.poll_interval) => {}
        }
    }
}

impl EndEffectorIo for SimIoAdapter {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.inner.state_tx.subscribe()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        _hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let mask = zone_to_mask(zone)?;
            if self.state().link != EndEffectorLinkState::Ready {
                poll_once(&self.inner)
                    .await
                    .map_err(|_| EndEffectorError::NotReady)?;
            }
            self.inner.active_zone_mask.store(mask, Ordering::Relaxed);
            self.inner.venting_mask.store(0, Ordering::Relaxed);
            self.post_vacuum(true).await
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let mask = zone_to_mask(zone)?;
            let vent_dur =
                Duration::from_millis(u64::from(vent_ms.unwrap_or(DEFAULT_VENT_MS).max(1)));
            self.inner.venting_mask.store(mask, Ordering::Relaxed);
            let res = self.post_vacuum(false).await;
            if res.is_ok() {
                let inner = self.inner.clone();
                tokio::spawn(async move {
                    tokio::time::sleep(vent_dur).await;
                    let prev = inner.venting_mask.fetch_and(!mask, Ordering::Relaxed);
                    if prev != 0 {
                        inner.state_tx.send_modify(|s| {
                            s.venting_mask &= !mask;
                        });
                    }
                });
            } else {
                self.inner.venting_mask.store(0, Ordering::Relaxed);
            }
            res
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.inner.venting_mask.store(0, Ordering::Relaxed);
            self.post_vacuum(false).await
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            poll_once(&self.inner)
                .await
                .map_err(EndEffectorError::Transport)
        })
    }

    fn set_keepalive_enabled(&self, _enabled: bool) {}

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async move {
            self.inner.shutdown_flag.store(true, Ordering::Relaxed);
            self.inner.shutdown_notify.notify_waiters();
            let handle = self.inner.task.lock().await.take();
            if let Some(h) = handle {
                let _ = h.await;
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_sim_io_urls() {
        assert_eq!(
            SimIoConfig::from_url("sim://127.0.0.1:8090").unwrap().io_url,
            "http://127.0.0.1:8090/sim/io"
        );
        assert_eq!(
            SimIoConfig::from_url("sim://127.0.0.1").unwrap().io_url,
            "http://127.0.0.1:8090/sim/io"
        );
        assert_eq!(
            SimIoConfig::from_url("sim://127.0.0.1:9000/sim/io")
                .unwrap()
                .io_url,
            "http://127.0.0.1:9000/sim/io"
        );
        assert!(SimIoConfig::from_url("http://127.0.0.1:8090").is_err());
        assert!(SimIoConfig::from_url("sim://").is_err());
    }
}
