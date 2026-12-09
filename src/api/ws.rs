use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock, Mutex};
use std::time::{Duration, Instant};
use axum::{extract::{ws::{CloseFrame, Message, WebSocket, WebSocketUpgrade}, State}, response::IntoResponse};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::sync::mpsc;
use crate::supervisor::{ArmError, ArmSupervisor, SupervisorInner};
use crate::motion::PlanInput;
use crate::safety::SafetyError;
use crate::api::rest::ApiError;
use axum::http::StatusCode;

// ws leaf modules (armd 1.6 RT-core foundation)
mod boot;
mod lease;
mod wire_epoch;
use wire_epoch::enforce_monotonic_epoch;
#[doc(hidden)]
pub mod refusal_log;
#[allow(unused_imports)] use lease::*;
mod motion;
mod park_continuation;
#[allow(unused_imports)]
use motion::*;
mod actions;
#[allow(unused_imports)]
use actions::*;
mod policy;
#[allow(unused_imports)]
use policy::*;
mod calibration;
#[allow(unused_imports)]
use calibration::*;
mod config;
#[allow(unused_imports)]
use config::*;
mod servo;
#[allow(unused_imports)]
use servo::*;
mod reject;
#[allow(unused_imports)]
use reject::*;
pub(crate) mod dispatch;
mod urgent_stop;
#[cfg(test)]
mod urgent_estop_tests;
use urgent_stop::{CancelSignal, InFlightStopState};
mod writer;
#[allow(unused_imports)]
use writer::InFlightUrgentGuard;
use writer::{
    channel_depth, extract_lease_loss_gen, extract_lease_loss_gen_value,
    flush_urgent_then_fatal_and_close, value_frame_kind, write_ws_frame_bounded, BoundedWriteErr,
    FatalClose, WsWriterHandle,
};
use dispatch::{
    AdmissionClass, AuthRequirement, DispatchHandler, ExecutorWsRoute, FrameKind, LeaseFreeCtx,
    LeaseRequirement, UrgentEStopCtx, UrgentStopCtx,
};

/// Initialises the WS dispatch tables ahead of the first connection (see
/// `dispatch::prewarm_tables`).
pub fn prewarm_dispatch_tables() {
    dispatch::prewarm_tables();
}

pub type ConnectionRegistry = Arc<Mutex<HashMap<String, mpsc::Sender<Message>>>>;

static CONNECTION_REGISTRY: LazyLock<ConnectionRegistry> =
    LazyLock::new(|| Arc::new(Mutex::new(HashMap::new())));

type FatalCloserEntry = (mpsc::Sender<FatalClose>, Arc<AtomicBool>, Arc<tokio::sync::Notify>);

static CONNECTION_CLOSERS: LazyLock<Mutex<HashMap<String, FatalCloserEntry>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));

pub fn connection_registry() -> ConnectionRegistry {
    CONNECTION_REGISTRY.clone()
}

/// Delivers a post-publication `lease_lost(reason: "preempted")` notice to an evicted WS socket
/// (called by `armd-dispatch` in executor mode and by `worker_task` in legacy mode).
pub(crate) fn notify_evicted_connection(evicted_conn: &str, evicted_gen: u64) {
    lease::notify_evicted(evicted_conn, evicted_gen);
}

#[cfg(any(test, feature = "testing"))]
mod test_hooks;
#[cfg(any(test, feature = "testing"))]
use test_hooks::*;
#[cfg(any(test, feature = "testing"))]
pub use test_hooks::{
    TEST_ACK_STAMP_DELAY_MS,
    TEST_LEASE_GRANTED_DELAY_MS,
    TEST_DEFERRED_ACK_DELAY_MS,
    test_ws_connection_id_for_supervisor,
    set_test_ws_blocking_plan_paused,
    test_ws_blocking_plan_blocked_count,
    set_test_ws_worker_before_lock_paused,
    test_ws_worker_before_lock_blocked_count,
    set_test_ws_write_stall_once,
    enable_test_ws_write_trace,
    take_test_ws_write_trace,
    set_test_ws_write_paused,
    set_test_ws_write_timeout,
    test_ws_writer_blocked_count,
    run_test_managed_park_worker,
};

fn ws_write_timeout(_connection_id: &str) -> Duration {
    #[cfg(any(test, feature = "testing"))]
    if TEST_WS_WRITE_HOOKS_ACTIVE.load(Ordering::Acquire) {
        if let Some(dur) = TEST_WS_WRITE_TIMEOUT_CONNS
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(_connection_id)
            .copied()
        {
            return dur;
        }
    }
    WS_WRITE_TIMEOUT
}

/// `?obs_hz=N`: send at most N observations per second on this connection (clamped to
/// 1..control_frequency_hz). Absent: every tick. Control replies are never decimated.
pub async fn ws_handler(ws: WebSocketUpgrade, State(supervisor): State<Arc<ArmSupervisor>>,
                        axum::extract::Query(query): axum::extract::Query<HashMap<String, String>>,
                        headers: axum::http::HeaderMap,
                        axum::Extension(deps): axum::Extension<crate::grasp::GraspDeps>,
                        axum::Extension(calib): axum::Extension<crate::calibration::CalibrationDeps>,
                        axum::Extension(sandbox): axum::Extension<Arc<crate::api::sandbox::SandboxState>>,
                        axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>) -> axum::response::Response {
    let obs_rate = match query.get("obs_hz") {
        None => None,
        Some(v) => {
            let control_hz = match supervisor.control_frequency_hz_checked().await {
                Ok(hz) => hz.max(1),
                Err(err) => return ApiError::from(err).into_response(),
            };
            match v.trim().parse::<u64>() {
                Ok(n) => Some(ObsRate { hz: n.clamp(1, u64::from(control_hz)) as f64, control_hz: f64::from(control_hz) }),
                Err(_) => return (StatusCode::BAD_REQUEST, "obs_hz must be an integer >= 0 (0 and 1 mean 1 Hz; values above control_frequency_hz are clamped)").into_response(),
            }
        }
    };
    let explicit_auth = query
        .get("auth")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("explicit"));
    let ws_token = if explicit_auth {
        None
    } else {
        crate::auth::OperatorAuth::extract_token(&headers)
    };
    ws.on_upgrade(move |socket| handle_socket(socket, supervisor, deps, calib, sandbox, obs_rate, auth, ws_token, explicit_auth)).into_response()
}

/// Per-connection observation rate limit.
#[derive(Debug, Clone, Copy)]
struct ObsRate { hz: f64, control_hz: f64 }

impl ObsRate {
    /// Whether an observation stamped `timestamp` is sent, given the last one sent.
    /// Half a control period of tolerance keeps tick jitter from skipping a slot.
    fn due(&self, last_sent: Option<f64>, timestamp: f64) -> bool {
        last_sent.is_none_or(|t| timestamp - t >= 1.0 / self.hz - 0.5 / self.control_hz)
    }
}

fn invalid_command(message: &str) -> ApiError {
    ApiError(StatusCode::BAD_REQUEST, message.into(), "INVALID_COMMAND".into())
}

fn rejection(error: ApiError, kind: &str, epoch: u64) -> Value {
    let mut v = json!({"type":kind, "status":error.status.as_u16(), "code":error.code,
        "error":error.error, "message":error.message, "safety_state":error.safety_state, "epoch_id":epoch});
    if let Some(rev) = error.current_revision {
        v["current_revision"] = json!(rev);
    }
    if let Some(d) = error.workspace_violation {
        if let Some(c) = d.constraint_id { v["constraint_id"] = json!(c); }
        if let Some(g) = d.geometry_id { v["geometry_id"] = json!(g); }
        if let Some(p) = d.violation_phase { v["violation_phase"] = json!(p); }
        if let Some(r) = d.reason { v["reason"] = json!(r); }
    }
    if let Some(Value::Object(m)) = error.details.map(|d| *d) { for (k, val) in m { v[k] = val; } }
    v
}

fn positions(value: Option<&Value>) -> Result<Vec<f32>, ApiError> {
    let values = value.and_then(Value::as_array).ok_or_else(|| invalid_command("Malformed positions array"))?;
    values.iter().map(|v| v.as_f64().map(|n| n as f32).filter(|n| n.is_finite())
        .ok_or_else(|| ApiError::from(ArmError::Safety(SafetyError::InvalidValue)))).collect()
}

/// Action started by a command: (action id, expected duration in s).
type Started = Option<(u64, f64)>;

/// Bounded inbound ordinary message queue capacity per WS connection.
const ORDINARY_IN_CAPACITY: usize = 64;
/// Bounded outbound ordinary control reply queue capacity per WS connection.
const ORDINARY_OUT_CAPACITY: usize = 64;
/// Bounded urgent outbound capacity for E-stop and Stop replies (reserved at admission).
const URGENT_OUT_CAPACITY: usize = 64;
/// Bounded revocation/preemption notice capacity per WS connection.
const REVOCATION_OUT_CAPACITY: usize = 8;
/// Bounded reserved outbound capacity for `auth_ack` replies (isolated from ordinary backlog).
const AUTH_OUT_CAPACITY: usize = 16;
/// Default bounded per-write timeout on a WS socket; on timeout, the connection closes.
const WS_WRITE_TIMEOUT: Duration = Duration::from_secs(5);
/// Maximum bounded grace (<= 1 s) to let the writer flush an explicit fatal error + Close frame.
const WS_FATAL_FLUSH_TIMEOUT: Duration = Duration::from_secs(1);
/// Maximum bounded grace to join connection-scoped child tasks before aborting and joining them.
const WS_TEARDOWN_JOIN_TIMEOUT: Duration = Duration::from_millis(250);

/// Handled by the ordinary worker while a [`MacroCheck`] runs; motion commands stay queued in
/// order within the bounded ordinary queue. (E-stop, `/api/v1/motion/stop`, `auth`, and
/// `heartbeat` never enter the ordinary queue.)
fn runs_during_macro_check(value: &Value) -> bool {
    dispatch::classify(value)
        .1
        .is_some_and(|e| e.admission == AdmissionClass::OrdinarySession)
}

pub(super) fn validate_command_body_common(body: &Value) -> Result<(), &'static str> {
    if !body.is_object() { return Err("Command body must be an object"); }
    if body.get("duration_secs").filter(|v| !v.is_null()).is_some_and(|d| d.as_f64().is_none()) {
        return Err("duration_secs must be numeric");
    }
    Ok(())
}

#[cfg(test)]
mod routing_tests;

/// Per-connection RAII gate pausing `subscribe_action_terminals` delivery for this connection
/// while `worker_task` executes an immediate owner command and enqueues its reply on `ordinary_tx`.
/// Returning `false` from the subscriber callback keeps pending terminals at the head of
/// `TerminalBroadcaster`'s bounded FIFO (preserving capacity accounting and holding back newer
/// telemetry broadcasts) until this guard drops and wakes `armd-dispatch`.
pub(super) struct CommandReplyGateGuard {
    active: Arc<AtomicBool>,
    hub: Arc<crate::rt_core::publish::StateHub>,
    ack_tracker: Option<Arc<crate::rt_core::reply_router::WsWireAckTracker>>,
}

impl CommandReplyGateGuard {
    /// Enters both `command_reply_pending` and the per-socket `WsWireAckTracker` ACK barrier so
    /// neither the router sink nor telemetry/lag-resync frames can emit a newly-started action's
    /// terminal before `command_ack` is enqueued onto `ordinary_out_tx`.
    pub(super) fn enter_with_tracker(
        active: &Arc<AtomicBool>,
        hub: &Arc<crate::rt_core::publish::StateHub>,
        tracker: &Arc<crate::rt_core::reply_router::WsWireAckTracker>,
    ) -> Self {
        let floor_id = hub
            .latest()
            .map(|s| {
                let a = s.obs.action.as_ref().map_or(0, |a| a.id);
                let p = s.obs.previous_action.as_ref().map_or(0, |a| a.id);
                a.max(p)
            })
            .unwrap_or(0);
        tracker.enter_ack_barrier(floor_id);
        active.store(true, Ordering::Release);
        Self {
            active: Arc::clone(active),
            hub: Arc::clone(hub),
            ack_tracker: Some(Arc::clone(tracker)),
        }
    }
}

impl Drop for CommandReplyGateGuard {
    fn drop(&mut self) {
        self.active.store(false, Ordering::Release);
        if let Some(t) = self.ack_tracker.as_ref() {
            t.leave_ack_barrier();
        }
        self.hub.wake();
    }
}

/// Dedicated latest-wins heartbeat handoff isolated from the bounded ordinary queue and slow worker tasks.
#[derive(Clone, Default)]
struct HeartbeatSlot {
    latest: Arc<Mutex<(Option<Value>, bool)>>,
    notify: Arc<tokio::sync::Notify>,
}

impl HeartbeatSlot {
    fn push_latest(&self, value: Value) {
        {
            let mut g = self.latest.lock().unwrap_or_else(|e| e.into_inner());
            if g.1 { return; }
            g.0 = Some(value);
        }
        self.notify.notify_one();
    }

    async fn pop(&self) -> Option<Value> {
        loop {
            let notified = self.notify.notified();
            {
                let mut g = self.latest.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(v) = g.0.take() {
                    return Some(v);
                }
                if g.1 {
                    return None;
                }
            }
            notified.await;
        }
    }

    fn close(&self) {
        {
            let mut g = self.latest.lock().unwrap_or_else(|e| e.into_inner());
            g.1 = true;
        }
        self.notify.notify_waiters();
    }
}

struct ConnectionTasksInner {
    handles: Vec<tokio::task::JoinHandle<()>>,
    closed: bool,
}

/// Tracks every spawned child task belonging to one WS connection so teardown waits with a
/// bounded timeout, aborts any remaining tasks, and joins every handle before returning.
#[derive(Clone)]
struct ConnectionTasks {
    inner: Arc<Mutex<ConnectionTasksInner>>,
}

impl ConnectionTasks {
    fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(ConnectionTasksInner {
                handles: Vec::new(),
                closed: false,
            })),
        }
    }

    fn spawn<F>(&self, fut: F)
    where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        let _ = self.spawn_abortable(fut);
    }

    fn spawn_abortable<F>(&self, fut: F) -> tokio::task::AbortHandle
    where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        let handle = tokio::spawn(fut);
        let abort = handle.abort_handle();
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed {
            abort.abort();
            g.handles.push(handle);
            return abort;
        }
        g.handles.retain(|h| !h.is_finished());
        g.handles.push(handle);
        abort
    }

    async fn shutdown_and_join(&self, grace: Duration) {
        let mut handles = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.closed = true;
            std::mem::take(&mut g.handles)
        };
        let deadline = tokio::time::Instant::now() + grace;
        for h in &mut handles {
            if h.is_finished() {
                let _ = h.await;
                continue;
            }
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            if remaining.is_zero() || tokio::time::timeout(remaining, &mut *h).await.is_err() {
                h.abort();
                let _ = h.await;
            }
        }
        // Drain any task registered concurrently right before `closed = true` was observed.
        loop {
            let extra = {
                let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
                std::mem::take(&mut g.handles)
            };
            if extra.is_empty() {
                break;
            }
            for h in extra {
                h.abort();
                let _ = h.await;
            }
        }
    }
}

struct QueuedOrdinary {
    value: Value,
    stamp: crate::supervisor::AdmissionStamp,
    received_at: Instant,
    jog_reply_tag: Option<servo::JogReplyTag>,
}

struct OrdinaryQueueInner {
    items: VecDeque<QueuedOrdinary>,
    closed: bool,
}

#[derive(Clone)]
struct OrdinaryQueue {
    inner: Arc<Mutex<OrdinaryQueueInner>>,
    notify: Arc<tokio::sync::Notify>,
}

impl OrdinaryQueue {
    fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(OrdinaryQueueInner {
                items: VecDeque::with_capacity(ORDINARY_IN_CAPACITY),
                closed: false,
            })),
            notify: Arc::new(tokio::sync::Notify::new()),
        }
    }

    fn try_push(
        &self,
        value: Value,
        stamp: crate::supervisor::AdmissionStamp,
        received_at: Instant,
        jog_reply_tag: Option<servo::JogReplyTag>,
    ) -> Result<(), Value> {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed || g.items.len() >= ORDINARY_IN_CAPACITY { return Err(value); }
        g.items.push_back(QueuedOrdinary { value, stamp, received_at, jog_reply_tag });
        drop(g);
        self.notify.notify_one();
        Ok(())
    }

    async fn pop(&self, macro_active: bool) -> Option<QueuedOrdinary> {
        loop {
            let notified = self.notify.notified();
            {
                let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
                let idx = if !macro_active {
                    (!g.items.is_empty()).then_some(0)
                } else {
                    g.items.iter().position(|item| runs_during_macro_check(&item.value))
                };
                if let Some(i) = idx {
                    return g.items.remove(i);
                }
                if g.closed {
                    return None;
                }
            }
            notified.await;
        }
    }

    /// Drains cancellable motion/RPC items (`command`, `preset`, `servo`) while preserving
    /// non-cancellable session/lease frames (`acquire_lease`, `release_lease`, `auth`, `heartbeat`).
    /// Preserves the legacy cancellation predicate (`command` | `preset` | `servo::is_servo_frame`)
    /// so mixed-field frames retain exact baseline cancellation parity.
    /// Builds JSON cancellation payloads outside the sync lock so the reader critical section stays O(1).
    fn drain_cancellable(&self, code: &'static str, epoch: Option<u64>) -> Vec<Value> {
        let mut to_cancel = Vec::new();
        {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            let n = g.items.len();
            for _ in 0..n {
                if let Some(item) = g.items.pop_front() {
                    let raw_kind = item.value.get("type").and_then(Value::as_str).unwrap_or("");
                    let (_, entry) = dispatch::classify(&item.value);
                    let exempt_disable = code == "STOPPED"
                        && entry.is_some_and(|e| e.admission == AdmissionClass::OrdinaryTorqueOrStopExempt)
                        && lease::is_torque_disable_command(&item.value);
                    let cancellable = !exempt_disable
                        && (matches!(raw_kind, "command" | "preset")
                            || servo::is_servo_frame(raw_kind, &item.value));
                    if cancellable {
                        to_cancel.push((item.value, item.jog_reply_tag));
                    } else {
                        g.items.push_back(item);
                    }
                }
            }
        }
        to_cancel
            .into_iter()
            .filter_map(|(v, tag)| cancelled_reply(&v, tag, code, epoch))
            .collect()
    }

    #[cfg(test)]
    fn len(&self) -> usize {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).items.len()
    }

    fn close(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.closed = true;
        drop(g);
        self.notify.notify_waiters();
    }
}

pub(super) struct AckSnapshot {
    pub(super) epoch_id: u64,
    pub(super) safety_state: crate::safety::SafetyState,
    pub(super) is_torqued: bool,
    pub(super) control_mode: &'static str,
}

pub(super) fn command_ack_from_snap(snap: &AckSnapshot, request_id: &Value, started: Started) -> Value {
    let mut ack = json!({
        "type": "command_ack",
        "request_id": request_id,
        "status": "accepted",
        "epoch_id": snap.epoch_id,
        "safety_state": &snap.safety_state,
        "is_torqued": snap.is_torqued,
        "control_mode": snap.control_mode,
    });
    if let Some((id, duration)) = started {
        ack["action_id"] = json!(id);
        ack["expected_duration_s"] = json!(duration);
    }
    ack
}

struct WsAuthState {
    auth: crate::auth::OperatorAuth,
    token: Option<String>,
    explicit_auth: bool,
    explicit_authed: bool,
}

#[derive(Clone)]
struct WsAuth(Arc<std::sync::RwLock<WsAuthState>>);

impl WsAuth {
    fn new(auth: crate::auth::OperatorAuth, token: Option<String>, explicit_auth: bool) -> Self {
        Self(Arc::new(std::sync::RwLock::new(WsAuthState {
            auth,
            token,
            explicit_auth,
            explicit_authed: false,
        })))
    }

    fn is_operator(&self) -> bool {
        let s = self.0.read().unwrap_or_else(|e| e.into_inner());
        if s.explicit_auth && !s.explicit_authed {
            return false;
        }
        !s.auth.is_enforced() || s.auth.is_operator(s.token.as_deref())
    }

    fn operator_grant(&self) -> crate::auth::OperatorGrant {
        let s = self.0.read().unwrap_or_else(|e| e.into_inner());
        if s.explicit_auth && !s.explicit_authed {
            return crate::auth::OperatorGrant::DENIED;
        }
        s.auth.operator_grant(s.token.as_deref())
    }

    fn is_enforced(&self) -> bool {
        self.0.read().unwrap_or_else(|e| e.into_inner()).auth.is_enforced()
    }

    fn auth_and_token(&self) -> (crate::auth::OperatorAuth, Option<String>) {
        let s = self.0.read().unwrap_or_else(|e| e.into_inner());
        (s.auth.clone(), s.token.clone())
    }

    fn update_token(&self, token: Option<String>) -> crate::auth::AuthStatus {
        let mut s = self.0.write().unwrap_or_else(|e| e.into_inner());
        s.token = token;
        let status = s.auth.status(s.token.as_deref());
        if s.explicit_auth {
            s.explicit_authed = !s.auth.is_enforced() || status.role == crate::auth::Role::Operator;
        }
        status
    }
}

/// Bound `auth` lane handler executed off-reader by `auth_task` via `DISPATCH_TABLE`.
fn handle_auth_frame(ws_auth: &WsAuth, value: &Value) -> Value {
    let next_token = value
        .get("token")
        .and_then(Value::as_str)
        .filter(|t| !t.is_empty())
        .map(str::to_string);
    let status = ws_auth.update_token(next_token);
    json!({
        "type": "auth_ack",
        "seq": value.get("seq"),
        "auth_enforced": status.auth_enforced,
        "role": status.role,
        "expires_in_s": status.expires_in_s
    })
}

/// Bound urgent E-stop reader transition handler (`estop` / `e_stop`).
/// Reserves urgent reply capacity before latching, always latches in O(1) via lock-free atomics,
/// and returns `true` iff the writer estop channel is already closed.
fn handle_urgent_estop_frame(ctx: &mut UrgentEStopCtx<'_>) -> bool {
    ctx.reader_writer.mark_estop_admitted();
    let estop_guard = ctx.reader_writer.enter_in_flight_estop();
    let reserved = ctx.reader_writer.try_reserve_estop();
    let closed = matches!(reserved, Err(mpsc::error::TrySendError::Closed(())));
    let ticket = ctx.reader_supervisor.begin_e_stop_checked();
    let req_id = ctx.value.get("request_id").cloned();
    let sup = ctx.reader_supervisor.clone();
    let cancel_tx = ctx.reader_cancel_tx.clone();
    let writer_c = ctx.reader_writer.clone();
    ctx.reader_tasks.spawn(async move {
        let _estop_guard = estop_guard;
        let (reply, cancel_epoch) = match sup.finish_e_stop_checked_with_source(ticket).await {
            Ok(ack) => {
                let mut reply = json!({"type":"epoch_sync", "epoch_id":ack.epoch, "safety_state":ack.state});
                let software_only = ack.is_software_only();
                if software_only {
                    reply["latched"] = json!(true);
                    reply["hardware_confirmed"] = json!(false);
                }
                if let Some(id) = req_id.filter(|_| software_only || ack.is_from_safe_hold_sample()) {
                    reply["request_id"] = id;
                }
                (reply, Some(ack.epoch))
            }
            Err(err) => {
                let api: ApiError = err.into();
                let mut reply = json!({"type":"estop_reject", "status":api.status.as_u16(), "code":api.code, "error":api.error, "message":api.message, "latched":true});
                if let Some(id) = req_id {
                    reply["request_id"] = id;
                }
                (reply, sup.hub().latest().map(|s| s.obs.epoch_id))
            }
        };
        match reserved {
            Ok(permit) => {
                permit.send(reply);
            }
            Err(mpsc::error::TrySendError::Full(())) => {
                let _ = writer_c.send_estop_blocking(reply).await;
            }
            Err(mpsc::error::TrySendError::Closed(())) => {}
        }
        let _ = cancel_tx.send(Some(CancelSignal {
            gen: sup.stop_generation(),
            code: "ESTOP_ACTIVE",
            epoch: cancel_epoch,
            safe_hold: false,
        }));
    });
    closed
}

/// `command_ack` carrying the fields of `reply`.
fn fields_ack(request_id: &Value, reply: Value) -> Value {
    let mut ack = json!({"type":"command_ack", "request_id":request_id, "status":"accepted"});
    match reply {
        Value::Object(fields) => for (k, v) in fields { ack[k] = v; },
        other => ack["result"] = other,
    }
    ack
}

pub(super) fn command_reject_at(epoch_id: u64, request_id: &Value, error: ApiError) -> Value {
    let mut reply = rejection(error, "command_reject", epoch_id);
    reply["request_id"] = request_id.clone();
    reply
}

async fn handle_socket(socket: WebSocket, supervisor: Arc<ArmSupervisor>, deps: crate::grasp::GraspDeps, calib: crate::calibration::CalibrationDeps, sandbox: Arc<crate::api::sandbox::SandboxState>, obs_rate: Option<ObsRate>, auth: crate::auth::OperatorAuth, ws_token: Option<String>, explicit_auth: bool) {
    #[cfg(not(feature = "policy-runtime"))]
    let _ = &sandbox;
    let (mut sender, mut receiver) = socket.split();
    let mut telemetry = match supervisor.subscribe_telemetry() {
        Ok(rx) => rx,
        Err(e) => {
            tracing::error!("WebSocket refused: {e}");
            let _ = sender.close().await;
            return;
        }
    };

    // Two-tier writer queues:
    // - Urgent: revocation/preemption notices, E-stop replies, urgent Stop replies (reserved at admission),
    //   plus dedicated reserved `auth_ack` capacity isolated from ordinary backlog.
    // - Ordinary: control replies + action terminals (never dropped silently; overflow closes connection with error)
    //   and latest-wins non-terminal telemetry.
    let (revocation_tx, mut revocation_rx) = mpsc::channel::<Message>(REVOCATION_OUT_CAPACITY);
    let (estop_out_tx, mut estop_out_rx) = mpsc::channel::<Value>(URGENT_OUT_CAPACITY);
    let (stop_out_tx, mut stop_out_rx) = mpsc::channel::<Value>(URGENT_OUT_CAPACITY);
    let (auth_out_tx, mut auth_out_rx) = mpsc::channel::<Value>(AUTH_OUT_CAPACITY);
    let (auth_in_tx, mut auth_in_rx) = mpsc::channel::<Value>(AUTH_OUT_CAPACITY);
    let (ordinary_out_tx, mut ordinary_out_rx) = mpsc::channel::<Value>(ORDINARY_OUT_CAPACITY);
    let (fatal_tx, mut fatal_rx) = mpsc::channel::<FatalClose>(1);
    let fatal_triggered = Arc::new(AtomicBool::new(false));
    let fatal_notify = Arc::new(tokio::sync::Notify::new());
    let estop_admitted_count = Arc::new(AtomicU64::new(0));
    let in_flight_estops = Arc::new(AtomicUsize::new(0));
    let in_flight_stops = Arc::new(AtomicUsize::new(0));
    let urgent_done_notify = Arc::new(tokio::sync::Notify::new());
    let writer = WsWriterHandle {
        estop_tx: estop_out_tx,
        stop_tx: stop_out_tx,
        auth_tx: auth_out_tx,
        ordinary_tx: ordinary_out_tx,
        fatal_tx: fatal_tx.clone(),
        fatal_triggered: fatal_triggered.clone(),
        fatal_notify: fatal_notify.clone(),
        estop_admitted_count: estop_admitted_count.clone(),
        in_flight_estops: in_flight_estops.clone(),
        in_flight_stops: in_flight_stops.clone(),
        urgent_done_notify: urgent_done_notify.clone(),
    };

    // Reserve one off-thread WS connection slot (`<= MAX_LIVE_CONNECTIONS = 64`) and allocate a
    // strictly monotonic connection ID WITHOUT awaiting the RT executor:
    // - Rejected upgrades never consume an ID (no permanent holes in `ClosedConnections`).
    // - The cap applies uniformly to every retained socket, including degraded E-stop sockets.
    // - `reader_task` starts immediately so urgent E-stop can latch even if the executor is stalled.
    let conn_handle = match supervisor.try_claim_ws_slot() {
        Ok(h) => h,
        Err(err) => {
            let api = ApiError::from(err);
            let err_frame = json!({
                "type": "error",
                "status": api.status.as_u16(),
                "code": api.code,
                "error": api.error,
                "message": api.message,
            });
            let close = CloseFrame {
                code: 1013,
                reason: api
                    .code
                    .as_deref()
                    .unwrap_or("CONNECTION_REJECTED")
                    .to_owned()
                    .into(),
            };
            let _ = tokio::time::timeout(Duration::from_millis(100), async {
                let _ = sender.send(Message::Text(err_frame.to_string().into())).await;
                let _ = sender.send(Message::Close(Some(close))).await;
                let _ = sender.flush().await;
                let _ = sender.close().await;
            })
            .await;
            return;
        }
    };
    let conn_id = conn_handle.id();
    let connection = conn_handle.as_str().to_owned();
    #[cfg(any(test, feature = "testing"))]
    TEST_WS_CONN_BY_SUP.lock().unwrap_or_else(|e| e.into_inner()).insert(Arc::as_ptr(&supervisor) as usize, connection.clone());
    let connection_generation = Arc::new(AtomicU64::new(0));

    struct WsSlotGuard {
        supervisor: Arc<ArmSupervisor>,
        conn: crate::rt_core::requests::lease::ConnectionHandle,
        generation: Arc<AtomicU64>,
        disarmed: bool,
    }
    impl Drop for WsSlotGuard {
        fn drop(&mut self) {
            #[cfg(any(test, feature = "testing"))]
            {
                let mut by_sup = TEST_WS_CONN_BY_SUP.lock().unwrap_or_else(|e| e.into_inner());
                if by_sup.get(&(Arc::as_ptr(&self.supervisor) as usize)).is_some_and(|c| c == self.conn.as_str()) {
                    by_sup.remove(&(Arc::as_ptr(&self.supervisor) as usize));
                }
                drop(by_sup);
            }
            if !self.disarmed {
                let closing_gen = self.generation.swap(0, Ordering::SeqCst);
                self.supervisor.fence_ws_connection_immediate(self.conn, closing_gen);
                self.supervisor.finish_ws_connection_detached(self.conn);
            }
        }
    }
    let mut ws_slot_guard = WsSlotGuard {
        supervisor: supervisor.clone(),
        conn: conn_handle,
        generation: connection_generation.clone(),
        disarmed: false,
    };

    // Per-socket wire-ACK visibility & routing tracker (shared across worker, broker reply sink,
    // observer terminal subscription, and writer telemetry/lag resync) + per-connection broker
    // reply sink attached BEFORE owner registration so both live executor open and
    // Legacy->Executor handover bind identically.
    let command_reply_pending = Arc::new(AtomicBool::new(false));
    let wire_ack_tracker = Arc::new(crate::rt_core::reply_router::WsWireAckTracker::new());
    {
        let sink_sup = supervisor.clone();
        let sink_writer = writer.clone();
        let sink_pending = Arc::clone(&command_reply_pending);
        let sink_tracker = Arc::clone(&wire_ack_tracker);
        let _ = supervisor.attach_ws_reply_sink(
            conn_id,
            Arc::new(move |client: crate::rt_core::broker::ClientId, reply: crate::rt_core::broker::Reply| {
                use crate::rt_core::broker::{DeliveryDecision, Outcome, Reply};
                if client.0 != conn_id || sink_tracker.is_socket_closed() {
                    return DeliveryDecision::Abandoned;
                }
                if sink_pending.load(Ordering::Acquire) || sink_tracker.is_ack_barrier_active() {
                    // Hold router credit until `command_ack` is enqueued and `CommandReplyGateGuard` drops.
                    return DeliveryDecision::Backpressured;
                }
                match reply {
                    Reply::Terminal {
                        action, outcome, ..
                    } => {
                        // P-F1 session terminals (ModeSwitch / Commissioning) use the
                        // SESSION_REQUEST_ID_BIT namespace so non-WS router consumers receive
                        // them directly; WS clients observe service state via `read_services`
                        // and must never receive a synthetic `obs.action` frame for them.
                        if (action.0 & crate::rt_core::reply_router::SESSION_REQUEST_ID_BIT) != 0 {
                            return DeliveryDecision::Delivered;
                        }
                        if sink_tracker.is_abandoned(action.0) {
                            return DeliveryDecision::Abandoned;
                        }
                        let latest_snap = sink_sup.hub().latest();
                        let base_seq = latest_snap.as_ref().map_or(0, |s| s.meta.seq);
                        // Respect the single authoritative `TerminalCaptureChannel` + `publish_seq`
                        // barrier. Read `terminal_capture_has_inflight()` (Acquire) STRICTLY BEFORE
                        // `lookup_finished_entry()` — the exact inverse of `drain_into`'s write
                        // order (`record_finished_with_seq` -> `inflight.fetch_sub(Release)`) so a
                        // concurrent handoff can never observe `(None, inflight == 0)`.
                        let has_inflight = sink_sup.terminal_capture_has_inflight();
                        let captured_entry = sink_sup.lookup_finished_entry(action.0);
                        if let Some(entry) = captured_entry.as_ref() {
                            if entry.obs_override.is_none()
                                && (latest_snap.is_none()
                                    || entry
                                        .required_publish_seq
                                        .is_some_and(|req_seq| base_seq < req_seq))
                            {
                                return DeliveryDecision::Backpressured;
                            }
                        } else if has_inflight || latest_snap.is_none() {
                            return DeliveryDecision::Backpressured;
                        }
                        // Preserve exact chronological order on this socket: flush any queued
                        // observer terminals with `id < action.0` (respecting `base_seq`) onto
                        // `ordinary_out_tx` BEFORE enqueuing this owner-routed terminal.
                        if !sink_sup.flush_observer_terminals_before(action.0, base_seq) {
                            return DeliveryDecision::Backpressured;
                        }
                        let (mut obs, status) = match captured_entry {
                            Some(entry) => {
                                let base = match entry.obs_override {
                                    Some(captured) => captured,
                                    None => match latest_snap {
                                        Some(snap) => snap.obs.clone(),
                                        None => return DeliveryDecision::Backpressured,
                                    },
                                };
                                (base, entry.action)
                            }
                            None => {
                                let Some(snap) = latest_snap else {
                                    return DeliveryDecision::Backpressured;
                                };
                                let base = snap.obs.clone();
                                let status = base
                                    .action
                                    .as_ref()
                                    .filter(|a| a.id == action.0 && !a.is_running())
                                    .cloned()
                                    .or_else(|| {
                                        base.previous_action
                                            .as_ref()
                                            .filter(|a| a.id == action.0 && !a.is_running())
                                            .cloned()
                                    })
                                    .unwrap_or_else(|| {
                                        let mut s = crate::motion::ActionStatus::blank();
                                        s.id = action.0;
                                        s.state = crate::model::HolderLabel::new(match outcome {
                                            Outcome::Completed => "done",
                                            Outcome::Cancelled(_)
                                            | Outcome::Superseded
                                            | Outcome::Stopped => "cancelled",
                                            Outcome::Failed(_) => "failed",
                                        });
                                        s.code = match outcome {
                                            Outcome::Completed => None,
                                            Outcome::Cancelled(code) | Outcome::Failed(code) => {
                                                Some(crate::model::HolderLabel::new(code))
                                            }
                                            Outcome::Superseded => {
                                                Some(crate::model::HolderLabel::new("SUPERSEDED"))
                                            }
                                            Outcome::Stopped => {
                                                Some(crate::model::HolderLabel::new("STOPPED"))
                                            }
                                        };
                                        s.progress = if matches!(outcome, Outcome::Completed) {
                                            1.0
                                        } else {
                                            0.0
                                        };
                                        s.finished_at = Some(base.timestamp);
                                        s
                                    });
                                (base, status)
                            }
                        };
                        obs.action = Some(status);
                        obs.previous_action = None;
                        let Ok(val) = serde_json::to_value(&obs) else {
                            return DeliveryDecision::Abandoned;
                        };
                        match sink_writer.try_send_ordinary_control_result(val) {
                            Ok(()) => DeliveryDecision::Delivered,
                            Err(mpsc::error::TrySendError::Full(())) => {
                                DeliveryDecision::Backpressured
                            }
                            Err(mpsc::error::TrySendError::Closed(())) => {
                                sink_tracker.mark_socket_closed();
                                DeliveryDecision::Abandoned
                            }
                        }
                    }
                    Reply::Refused { .. } | Reply::Ack { .. } | Reply::Lease { .. } => {
                        DeliveryDecision::Delivered
                    }
                }
            }),
        );
    }

    // Register this admitted slot with the active owner concurrently so `reader_task` is live
    // immediately for urgent E-stop while `worker_task` and `heartbeat_task` gate ordinary/lease
    // traffic until owner registration settles (`Some(true)` registered, `Some(false)` stopped/degraded).
    let (reg_tx, reg_rx) = tokio::sync::watch::channel::<Option<bool>>(None);
    let reg_supervisor = supervisor.clone();
    let startup_silent = supervisor.startup_bus_silent();
    let mut reg_task = tokio::spawn(async move {
        // A socket opened during SilentWait can serve E-stop immediately.
        // Keep its owner registration pending until commissioning resolves.
        while startup_silent && reg_supervisor.owner_mode() == crate::supervisor::OWNER_TRANSFERRING {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        let ok = reg_supervisor
            .register_ws_connection_for_slot(conn_id)
            .await
            .is_ok();
        let _ = reg_tx.send(Some(ok));
    });

    let client_label: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    // Urgent Stop request_id ordering is tracked independently of ordinary RPCs so an urgent Stop
    // overtaking queued ordinary requests never causes earlier ordinary IDs to fail INVALID_COMMAND.
    let last_urgent_stop_request: Arc<Mutex<Option<u64>>> = Arc::new(Mutex::new(None));
    let in_flight_stop = Arc::new(Mutex::new(InFlightStopState::default()));
    let ordinary_queue = OrdinaryQueue::new();
    let heartbeat_slot = HeartbeatSlot::default();
    let ws_auth = WsAuth::new(auth, ws_token, explicit_auth);
    let tasks = ConnectionTasks::new();
    let connection_closing = Arc::new(AtomicBool::new(false));
    let (cancel_tx, mut cancel_rx) = tokio::sync::watch::channel::<Option<CancelSignal>>(None);

    #[cfg(feature = "policy-runtime")]
    let ws_closed = Arc::new(AtomicBool::new(false));
    #[cfg(feature = "policy-runtime")]
    struct WsClosedGuard(Arc<AtomicBool>);
    #[cfg(feature = "policy-runtime")]
    impl Drop for WsClosedGuard {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst);
        }
    }
    #[cfg(feature = "policy-runtime")]
    let _ws_closed_guard = WsClosedGuard(ws_closed.clone());

    {
        let mut reg = CONNECTION_REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
        reg.insert(connection.clone(), revocation_tx);
    }
    {
        let mut closers = CONNECTION_CLOSERS.lock().unwrap_or_else(|e| e.into_inner());
        closers.insert(connection.clone(), (fatal_tx, fatal_triggered.clone(), fatal_notify.clone()));
    }

    struct ConnectionGuard(String);
    impl Drop for ConnectionGuard {
        fn drop(&mut self) {
            let mut reg = CONNECTION_REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
            reg.remove(&self.0);
            let mut closers = CONNECTION_CLOSERS.lock().unwrap_or_else(|e| e.into_inner());
            closers.remove(&self.0);
        }
    }
    let _conn_guard = ConnectionGuard(connection.clone());

    // Route unseen observer/legacy action terminals into this connection's lossless ordinary
    // control queue (never dropped by telemetry broadcast lag; overflow closes the connection with
    // an error). Actions submitted by THIS socket over `OWNER_EXECUTOR` are marked router-owned in
    // `wire_ack_tracker` and delivered exclusively by `ActionReplyRouter -> ws_reply_sink` so they
    // are skipped here without duplicate frames.
    let term_writer = writer.clone();
    let term_pending = Arc::clone(&command_reply_pending);
    let term_ack_tracker = Arc::clone(&wire_ack_tracker);
    let _terminal_sub = supervisor.subscribe_action_terminals(move |obs| {
        if term_ack_tracker.is_socket_closed() {
            return true;
        }
        if obs.action.as_ref().is_some_and(|a| {
            !a.is_running()
                && (term_ack_tracker.is_abandoned(a.id)
                    || term_ack_tracker.is_owned_by_router(a.id))
        }) {
            return true;
        }
        if term_pending.load(Ordering::Acquire) {
            return false;
        }
        let Ok(val) = serde_json::to_value(obs) else { return true; };
        term_writer.try_send_ordinary_control(val)
    });

    // Task 3: Writer task with urgent-first priority, unified grant-before-loss deferral across
    // ALL lease_lost sources (revocation + heartbeat + worker), monotonic wire epoch guard,
    // lossless action-terminal delivery via `ordinary_out_rx`, telemetry resync on broadcast lag,
    // explicit error close on control queue saturation (<= 1 s grace, flushing queued urgent
    // replies BEFORE fatal error + Close), and bounded write timeout.
    let writer_connection = connection.clone();
    let writer_supervisor = supervisor.clone();
    let writer_client_label = client_label.clone();
    let writer_generation = connection_generation.clone();
    let writer_fatal_triggered = fatal_triggered.clone();
    let writer_fatal_notify = fatal_notify.clone();
    let writer_estop_admitted = estop_admitted_count.clone();
    let writer_in_flight_estops = in_flight_estops.clone();
    let writer_in_flight_stops = in_flight_stops.clone();
    let writer_urgent_notify = urgent_done_notify.clone();
    let writer_ack_tracker = Arc::clone(&wire_ack_tracker);
    let mut writer_task = tokio::spawn(async move {
        let mut refusal_log = refusal_log::RefusalLog::default();
        let mut last_sent: Option<f64> = None;
        let mut last_wire_epoch: Option<(u64, Option<Value>)> = None;
        let mut max_granted_gen: u64 = 0;
        let mut estop_replies_delivered: u64 = 0;
        let mut deferred_losses: VecDeque<(u64, Message)> = VecDeque::new();
        let mut hold_updates = tokio::time::interval(writer_supervisor.safe_hold_poll_period());
        hold_updates.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let mut pending_latest_telemetry: Option<crate::model::ArmObservation> = None;
        let (mut rev_closed, mut estop_closed, mut stop_closed, mut auth_closed, mut ord_closed) =
            (false, false, false, false, false);
        macro_rules! flush_fatal {
            ($fatal:expr) => {{
                let client_id = writer_client_label
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .clone();
                let lease_generation = match writer_generation.load(Ordering::SeqCst) {
                    0 => None,
                    g => Some(g),
                };
                flush_urgent_then_fatal_and_close(
                    &writer_connection,
                    &mut sender,
                    $fatal,
                    client_id.as_deref(),
                    lease_generation,
                    &writer_fatal_triggered,
                    &writer_fatal_notify,
                    &mut last_wire_epoch,
                    &mut estop_out_rx,
                    &mut stop_out_rx,
                    &writer_estop_admitted,
                    &mut estop_replies_delivered,
                    &writer_in_flight_estops,
                    &writer_in_flight_stops,
                    &writer_urgent_notify,
                    &mut refusal_log,
                )
                .await;
            }};
        }
        loop {
            if rev_closed && estop_closed && stop_closed && auth_closed && ord_closed {
                break;
            }
            tokio::select! {
                biased;
                msg = revocation_rx.recv(), if !rev_closed => match msg {
                    Some(msg) => {
                        if let Some(loss_gen) = extract_lease_loss_gen(&msg).filter(|&g| g > max_granted_gen) {
                            // Causal order: hold any lease_lost until its lease_granted is written.
                            if deferred_losses.len() >= ORDINARY_OUT_CAPACITY {
                                let fatal = FatalClose::outbound_queue_full_for_message(
                                    deferred_losses.len(),
                                    "lease_lost",
                                    &msg,
                                );
                                flush_fatal!(&fatal);
                                break;
                            }
                            deferred_losses.push_back((loss_gen, msg));
                        } else if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, msg, "lease_lost", ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                            if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                flush_fatal!(&fatal);
                            }
                            break;
                        }
                    }
                    None => { rev_closed = true; }
                },
                reply = estop_out_rx.recv(), if !estop_closed => match reply {
                    Some(mut val) => {
                        enforce_monotonic_epoch(&mut last_wire_epoch, &mut val);
                        refusal_log.note(&writer_connection, &val);
                        let kind = value_frame_kind(&val);
                        match write_ws_frame_bounded(&writer_connection, &mut sender, Message::Text(val.to_string().into()), kind.as_ref(), ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                            Ok(()) => { estop_replies_delivered += 1; }
                            Err(e) => {
                                if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                    let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                    flush_fatal!(&fatal);
                                }
                                break;
                            }
                        }
                    }
                    None => { estop_closed = true; }
                },
                reply = stop_out_rx.recv(), if !stop_closed => match reply {
                    Some(mut val) => {
                        enforce_monotonic_epoch(&mut last_wire_epoch, &mut val);
                        refusal_log.note(&writer_connection, &val);
                        let kind = value_frame_kind(&val);
                        if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, Message::Text(val.to_string().into()), kind.as_ref(), ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                            if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                flush_fatal!(&fatal);
                            }
                            break;
                        }
                    }
                    None => { stop_closed = true; }
                },
                fatal = fatal_rx.recv() => match fatal {
                    Some(fatal) => {
                        flush_fatal!(&fatal);
                        break;
                    }
                    None => break,
                },
                reply = auth_out_rx.recv(), if !auth_closed => match reply {
                    Some(val) => {
                        let kind = value_frame_kind(&val);
                        if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, Message::Text(val.to_string().into()), kind.as_ref(), ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                            if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                flush_fatal!(&fatal);
                            }
                            break;
                        }
                    }
                    None => { auth_closed = true; }
                },
                reply = ordinary_out_rx.recv(), if !ord_closed => match reply {
                    Some(mut val) => {
                        // Unified grant-before-loss deferral: losses from heartbeat_task or
                        // worker_task follow the exact same causal rule as revocation_rx.
                        if let Some(loss_gen) = extract_lease_loss_gen_value(&val).filter(|&g| g > max_granted_gen) {
                            if deferred_losses.len() >= ORDINARY_OUT_CAPACITY {
                                let fatal = FatalClose::outbound_queue_full_for_value(
                                    deferred_losses.len(),
                                    &val,
                                );
                                flush_fatal!(&fatal);
                                break;
                            }
                            deferred_losses.push_back((loss_gen, Message::Text(val.to_string().into())));
                            continue;
                        }
                        let is_control_msg = boot::stamp(&mut val);
                        let acked_action_id = if val.get("type").and_then(Value::as_str) == Some("command_ack") {
                            val.get("action_id").and_then(Value::as_u64)
                        } else {
                            None
                        };
                        let granted_gen = if val.get("type").and_then(Value::as_str) == Some("lease_granted") {
                            val.get("generation").and_then(Value::as_u64)
                        } else {
                            None
                        };
                        if is_control_msg {
                            enforce_monotonic_epoch(&mut last_wire_epoch, &mut val);
                            refusal_log.note(&writer_connection, &val);
                        }
                        let kind = value_frame_kind(&val);
                        if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, Message::Text(val.to_string().into()), kind.as_ref(), ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                            if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                flush_fatal!(&fatal);
                            }
                            break;
                        }
                        if let Some(aid) = acked_action_id {
                            // Wire ACK write has succeeded: release telemetry/lag-resync visibility for `aid`.
                            writer_ack_tracker.mark_wire_ack_written(aid);
                        }
                        if let Some(g) = granted_gen {
                            max_granted_gen = max_granted_gen.max(g);
                            let mut write_failed = None;
                            let n = deferred_losses.len();
                            for _ in 0..n {
                                if let Some((lg, lmsg)) = deferred_losses.pop_front() {
                                    if lg <= max_granted_gen {
                                        if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, lmsg, "lease_lost", ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                                            write_failed = Some(e);
                                            break;
                                        }
                                    } else {
                                        deferred_losses.push_back((lg, lmsg));
                                    }
                                }
                            }
                            if let Some(e) = write_failed {
                                if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                    let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                    flush_fatal!(&fatal);
                                }
                                break;
                            }
                        }
                    }
                    None => { ord_closed = true; }
                },
                _ = std::future::ready(()), if pending_latest_telemetry.is_some() => {
                    if let Some(mut obs) = pending_latest_telemetry.take() {
                        if obs.safe_hold.is_none() && writer_supervisor.safety_route().is_some() {
                            continue;
                        }
                        if !writer_supervisor.motor_settings_telemetry_is_current(&obs) {
                            continue;
                        }
                        // Suppress any buffered or lag-resynced `running` snapshot whose action
                        // already terminated via a synthetic post-publish terminal frame.
                        if obs.action.as_ref().is_some_and(|a| {
                            a.is_running()
                                && writer_supervisor.is_action_synthetically_terminated(a.id)
                        }) {
                            continue;
                        }
                        if let Some(rate) = obs_rate {
                            let stamp = if obs.safe_hold.is_some() {
                                writer_supervisor.observation_elapsed()
                            } else {
                                obs.timestamp
                            };
                            if !rate.due(last_sent, stamp) { continue; }
                            last_sent = Some(stamp);
                        }
                        writer_ack_tracker.redact_obs(&mut obs);
                        writer_supervisor.stamp_motor_settings_publish_age(&mut obs);
                        writer_supervisor.hub().kin_model().filter_sampled(
                            &mut obs.model_rev,
                            writer_supervisor.owner_mode() == crate::supervisor::OWNER_EXECUTOR,
                        );
                        if let Some(text) = boot::observation_text(&obs) {
                            if let Err(e) = write_ws_frame_bounded(&writer_connection, &mut sender, Message::Text(text.into()), "observation", ws_write_timeout(&writer_connection), &writer_fatal_triggered, &writer_fatal_notify).await {
                                if let BoundedWriteErr::Timeout { frame_kind, bytes, elapsed_ms } = e {
                                    let fatal = fatal_rx.try_recv().unwrap_or_else(|_| FatalClose::write_timeout_with(frame_kind, bytes, elapsed_ms));
                                    flush_fatal!(&fatal);
                                }
                                break;
                            }
                        }
                    }
                },
                _ = hold_updates.tick() => {
                    if let Some(obs) = writer_supervisor.safe_hold_observation() {
                        pending_latest_telemetry = Some(obs);
                    }
                },
                observation = telemetry.recv() => match observation {
                    Ok(first) => {
                        pending_latest_telemetry = Some(first);
                        loop {
                            match telemetry.try_recv() {
                                Ok(newer) => pending_latest_telemetry = Some(newer),
                                Err(tokio::sync::broadcast::error::TryRecvError::Lagged(_)) => {
                                    if let Some(s) = writer_supervisor.hub().latest() {
                                        pending_latest_telemetry = Some(s.obs.clone());
                                    }
                                }
                                Err(_) => break,
                            }
                        }
                    }
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                        // Action terminals already went through `ordinary_out_rx`; resync
                        // latest telemetry snapshot from the supervisor hub.
                        if let Some(s) = writer_supervisor.hub().latest() {
                            pending_latest_telemetry = Some(s.obs.clone());
                        }
                    }
                    Err(_) => break,
                }
            }
        }
    });

    // Dedicated off-reader auth verification task so `OperatorAuth::status` session-table
    // pruning never stalls urgent E-stop/Stop frame classification in `reader_task`.
    let auth_ws_auth = ws_auth.clone();
    let auth_writer = writer.clone();
    let auth_task = tokio::spawn(async move {
        let Some(DispatchHandler::Auth(auth_handler)) =
            dispatch::lookup(FrameKind::Auth, None).map(|e| e.handler)
        else {
            unreachable!("FrameKind::Auth must bind DispatchHandler::Auth");
        };
        while let Some(value) = auth_in_rx.recv().await {
            let reply = auth_handler(&auth_ws_auth, &value);
            if !auth_writer.send_auth(reply).await {
                break;
            }
        }
    });

    // Dedicated latest-wins heartbeat processor isolated from ordinary backlog and slow worker IO.
    let hb_supervisor = supervisor.clone();
    let hb_conn_handle = conn_handle;
    let hb_generation = connection_generation.clone();
    let hb_client_label = client_label.clone();
    let hb_slot = heartbeat_slot.clone();
    let hb_writer = writer.clone();
    let mut hb_reg_rx = reg_rx.clone();
    let heartbeat_task = tokio::spawn(async move {
        let Some(DispatchHandler::Heartbeat(hb_handler)) =
            dispatch::lookup(FrameKind::Heartbeat, None).map(|e| e.handler)
        else {
            unreachable!("FrameKind::Heartbeat must bind DispatchHandler::Heartbeat");
        };
        while let Some(value) = hb_slot.pop().await {
            if hb_supervisor.safety_route().is_some() {
                continue;
            }
            if hb_reg_rx.borrow().is_none() {
                let _ = hb_reg_rx.wait_for(|v| v.is_some()).await;
            }
            let reply = hb_handler(
                &hb_supervisor,
                &value,
                hb_conn_handle,
                &hb_generation,
                &hb_client_label,
            )
            .await;
            if let Some(reply) = reply {
                if !hb_writer.send_ordinary_control(reply).await {
                    break;
                }
            }
        }
    });

    // Task 1: Reader task. Only reads frames and classifies them; never awaits planning, IO,
    // detector, supervisor lock, or channel capacity.
    let reader_supervisor = supervisor.clone();
    let reader_conn_id = conn_id;
    let reader_connection = connection.clone();
    let reader_generation = connection_generation.clone();
    let reader_client_label = client_label.clone();
    let reader_last_request = last_urgent_stop_request.clone();
    let reader_in_flight_stop = in_flight_stop.clone();
    let reader_ordinary_queue = ordinary_queue.clone();
    let reader_heartbeat_slot = heartbeat_slot.clone();
    let reader_ws_auth = ws_auth.clone();
    let reader_auth_in_tx = auth_in_tx;
    let reader_tasks = tasks.clone();
    let reader_cancel_tx = cancel_tx.clone();
    let reader_writer = writer.clone();
    let mut reader_task = tokio::spawn(async move {
        loop {
            let Some(Ok(message)) = receiver.next().await else { break; };
            let Message::Text(text) = message else {
                if matches!(message, Message::Close(_)) { break; }
                continue;
            };
            let Ok(value) = serde_json::from_str::<Value>(&text) else { continue; };
            let jog_reply_tag = servo::parse_jog_reply_tag(&value);
            let (_, entry) = dispatch::classify(&value);
            let admission = entry.map_or(AdmissionClass::Ordinary, |e| e.admission);

            let is_estop = admission == AdmissionClass::UrgentEStop;
            let is_stop = admission == AdmissionClass::UrgentStop;

            // When fatal close is already in progress, keep draining inbound bytes so closing the
            // TCP fd does not emit RST over unread flood traffic; still latch urgent E-stop and
            // coalesce/apply urgent Stop until the writer finishes its bounded close.
            if reader_writer.is_fatal() && !is_estop && !is_stop {
                continue;
            }

            // `auth` is classified in O(1) on the reader and verified off-reader by `auth_task`
            // so `OperatorAuth::sessions` table scans never stall urgent E-stop/Stop intake.
            if admission == AdmissionClass::Auth {
                match reader_auth_in_tx.try_send(value) {
                    Ok(()) => {}
                    Err(mpsc::error::TrySendError::Full(value)) => {
                        reader_writer.trigger_fatal(FatalClose::outbound_queue_full_for_value(
                            channel_depth(&reader_auth_in_tx),
                            &value,
                        ));
                    }
                    Err(mpsc::error::TrySendError::Closed(_)) => {
                        // Never exit reader just because auth_task stopped on reply-queue capacity;
                        // only exit if writer_task itself has already closed.
                        if reader_writer.is_writer_closed() {
                            break;
                        }
                    }
                }
                continue;
            }

            // `heartbeat` uses its own latest-wins slot so an ordinary backlog or slow worker
            // task never drops lease renewals.
            if admission == AdmissionClass::Heartbeat {
                reader_heartbeat_slot.push_latest(value);
                continue;
            }

            // Urgent E-stop (both aliases): dispatched through bound table handler.
            if let Some(DispatchHandler::UrgentEStop(handler)) = entry.map(|e| e.handler) {
                let mut ctx = UrgentEStopCtx {
                    value: &value,
                    reader_supervisor: &reader_supervisor,
                    reader_cancel_tx: &reader_cancel_tx,
                    reader_writer: &reader_writer,
                    reader_tasks: &reader_tasks,
                };
                if handler(&mut ctx) {
                    break;
                }
                continue;
            }

            // Urgent Stop (`/api/v1/motion/stop`): dispatched through bound table handler.
            if let Some(DispatchHandler::UrgentStop(handler)) = entry.map(|e| e.handler) {
                let mut ctx = UrgentStopCtx {
                    value: &value,
                    jog_reply_tag,
                    reader_supervisor: &reader_supervisor,
                    reader_ws_auth: &reader_ws_auth,
                    reader_conn_id,
                    reader_connection: &reader_connection,
                    reader_generation: &reader_generation,
                    reader_client_label: &reader_client_label,
                    reader_last_request: &reader_last_request,
                    reader_in_flight_stop: &reader_in_flight_stop,
                    reader_ordinary_queue: &reader_ordinary_queue,
                    reader_cancel_tx: &reader_cancel_tx,
                    reader_writer: &reader_writer,
                    reader_tasks: &reader_tasks,
                };
                if handler(&mut ctx) {
                    break;
                }
                continue;
            }

            // Reject ordinary frames during SilentWait and the rest of
            // commissioning before they can wait for owner registration.
            let arm_silent = reader_supervisor.startup_bus_silent();
            let waiting_for_owner =
                startup_silent && reader_supervisor.owner_mode() == crate::supervisor::OWNER_TRANSFERRING;
            if arm_silent || waiting_for_owner {
                let reply = if arm_silent {
                    arm_silent_routing_reject(&value)
                } else {
                    executor_routing_reject(&value, crate::supervisor::OWNER_TRANSFERRING)
                };
                if let Some(mut reply) = reply {
                    servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                    reader_writer.try_send_ordinary_control(reply);
                }
                continue;
            }

            // Capture AdmissionStamp and ingress timestamp ONCE in the reader before queuing
            // (never re-sampled downstream).
            let received_at = Instant::now();
            let stamp = crate::supervisor::AdmissionStamp {
                stop_gen: reader_supervisor.current_stop_gen(),
                estop_epoch: value
                    .get("epoch_id")
                    .and_then(Value::as_u64)
                    .unwrap_or_else(|| reader_supervisor.estop_epoch()),
                lease_gen: value
                    .get("generation")
                    .and_then(Value::as_u64)
                    .unwrap_or_else(|| reader_generation.load(Ordering::SeqCst)),
                connection_id: reader_conn_id,
                request_id: crate::supervisor::next_admission_request_id(),
            };
            // Every other frame goes onto the connection's bounded ordinary queue (non-blocking).
            if let Err(value) = reader_ordinary_queue.try_push(value, stamp, received_at, jog_reply_tag) {
                if let Some(mut reply) = backlog_full_reject(&value) {
                    servo::apply_ws_jog_reject_for_frame(
                        &reader_supervisor, &value, &reader_generation, &reader_client_label,
                        jog_reply_tag, crate::rt_core::jog_fence::OffRtAbortClass::BacklogFull, &mut reply,
                    );
                    reader_writer.try_send_ordinary_control(reply);
                    if reader_writer.is_writer_closed() {
                        break;
                    }
                }
            }
        }
    });

    // Task 2: Ordinary worker task. Processes ordinary commands one at a time, in order, and
    // may await planning, replay, dry-run, and the detector without blocking reader/urgent paths.
    let recv_supervisor = supervisor.clone();
    let recv_conn_id = conn_id;
    let recv_conn_handle = conn_handle;
    let recv_connection = connection.clone();
    let recv_generation = connection_generation.clone();
    let recv_client_label = client_label.clone();
    let worker_ordinary_queue = ordinary_queue.clone();
    let worker_writer = writer.clone();
    let worker_command_reply_pending = Arc::clone(&command_reply_pending);
    let worker_ack_tracker = Arc::clone(&wire_ack_tracker);
    let worker_tasks = tasks.clone();
    let worker_closing = connection_closing.clone();
    let recv_deps = deps;
    let recv_calib = calib;
    #[cfg(feature = "policy-runtime")]
    let recv_sandbox = sandbox;
    #[cfg(feature = "policy-runtime")]
    let worker_ws_closed = ws_closed.clone();
    let worker_ws_auth = ws_auth.clone();
    let mut worker_reg_rx = reg_rx;
    let worker_task = tokio::spawn(async move {
        // the operator session of this connection: from the upgrade request, updated by `auth` messages in reader
        let ws_auth = worker_ws_auth;
        let mut last_sequence: Option<u64> = None;
        let mut streaming_servo = crate::supervisor::targets::ServoStream::new();
        let mut cmd_servo = crate::supervisor::targets::ServoStream::new();
        let servo_reply_sink: Arc<dyn Fn(Value) + Send + Sync> = {
            let w = worker_writer.clone();
            Arc::new(move |reply| {
                let _ = w.try_send_ordinary_control(reply);
            })
        };
        let mut last_ordinary_request: Option<u64> = None;
        // Delayed acks (sent after a state-file write) come back here and are stamped with
        // the current epoch and enqueued; the writer task enforces wire epoch monotonicity.
        let (ack_tx, mut ack_rx) = mpsc::channel::<Value>(64);
        #[cfg(feature = "policy-runtime")]
        let pending_policy_loads = Arc::new(AtomicUsize::new(0));
        let mut macro_check: Option<MacroCheck> = None;
        loop {
            let macro_active = macro_check.is_some();
            let queued = tokio::select! {
                biased;
                Ok(()) = cancel_rx.changed() => {
                    let sig = *cancel_rx.borrow_and_update();
                    if let Some(sig) = sig {
                        if macro_check.as_ref().is_some_and(|c| sig.safe_hold || sig.code == "ESTOP_ACTIVE" || sig.gen > c.stamp.stop_gen) {
                            let check = macro_check.take().expect("checked above");
                            check.abort.0.abort();
                            let mut r = json!({"type":"command_reject", "request_id":check.request_id, "status":409, "code":sig.code, "error":sig.code, "message":"Stopped before the action began"});
                            if let Some(ep) = sig.epoch { r["epoch_id"] = json!(ep); }
                            if !worker_writer.send_ordinary_control(r).await { break; }
                            let mut failed = false;
                            for queued_reply in worker_ordinary_queue.drain_cancellable(sig.code, sig.epoch) {
                                if !worker_writer.send_ordinary_control(queued_reply).await {
                                    failed = true;
                                    break;
                                }
                            }
                            if failed { break; }
                        }
                    }
                    continue;
                }
                Some(mut reply) = ack_rx.recv() => {
                    if let Ok(s) = recv_supervisor.fresh_snapshot(None).await {
                        reply["epoch_id"] = json!(s.obs.epoch_id);
                        reply["safety_state"] = json!(s.obs.safety_state);
                        reply["is_torqued"] = json!(s.obs.is_torqued);
                    }
                    #[cfg(any(test, feature = "testing"))]
                    test_ack_stamp_delay().await;
                    if !worker_writer.send_ordinary_control(reply).await { break; }
                    continue;
                }
                joined = async { (&mut macro_check.as_mut().expect("guarded by the precondition").rx).await }, if macro_active => {
                    let MacroCheck { request_id, generation, stamp, .. } = macro_check.take().expect("checked above");
                    let Some((reply, macro_gate, macro_ack_guard)) = actions::complete_macro_check(
                        request_id,
                        generation,
                        stamp,
                        joined,
                        &recv_supervisor,
                        &recv_generation,
                        &recv_deps,
                        &worker_closing,
                        &worker_command_reply_pending,
                        &worker_ack_tracker,
                    ).await else { break; };
                    if reply.get("type").and_then(Value::as_str) == Some("command_ack") {
                        if let Some(aid) = reply.get("action_id").and_then(Value::as_u64) {
                            worker_ack_tracker.mark_ack_queued_for_wire(aid);
                        }
                        #[cfg(any(test, feature = "testing"))]
                        {
                            let delay_ms = TEST_DEFERRED_ACK_DELAY_MS.load(Ordering::Relaxed);
                            if delay_ms > 0 {
                                tokio::time::sleep(Duration::from_millis(delay_ms)).await;
                            }
                        }
                    }
                    let sent = worker_writer.send_ordinary_control(reply).await;
                    if sent {
                        if let Some(ag) = macro_ack_guard {
                            if ag.confirm_enqueued() {
                                if let Some(h) = recv_supervisor.executor_handle() {
                                    h.pump_broker_replies();
                                }
                            }
                        }
                        drop(macro_gate);
                    } else {
                        if let Some(ag) = macro_ack_guard {
                            ag.abandon_closed();
                        } else {
                            worker_ack_tracker.mark_socket_closed();
                        }
                        drop(macro_gate);
                        break;
                    }
                    continue;
                }
                item = worker_ordinary_queue.pop(macro_active) => match item {
                    Some(q) => q,
                    None => break,
                }
            };
            let QueuedOrdinary { value, stamp, received_at, jog_reply_tag } = queued;
            if worker_reg_rx.borrow().is_none() {
                let _ = worker_reg_rx.wait_for(|v| v.is_some()).await;
            }
            let raw_kind = value.get("type").and_then(Value::as_str).unwrap_or("");
            let (frame_kind, entry) = dispatch::classify(&value);
            let fault_avail = entry.map_or(crate::api::routes::FaultAvailability::Fenced, |e| e.fault);
            let safe_hold_fenced = recv_supervisor.safety_route().is_some()
                && entry.is_none_or(|e| e.safe_hold() == crate::api::routes::SafeHoldAvailability::Fenced);
            if safe_hold_fenced || (recv_supervisor.internal_fault_fenced()
                && fault_avail == crate::api::routes::FaultAvailability::Fenced)
            {
                let mut reply = json!({
                    "type": "command_reject",
                    "status": 503,
                    "code": "INTERNAL_FAULT",
                    "error": "INTERNAL_FAULT",
                    "message": "Internal fault or SAFE-HOLD active; commands and rearm are fenced"
                });
                if let Some(rid) = value.get("request_id").cloned() {
                    reply["request_id"] = rid;
                }
                servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                if !worker_writer.send_ordinary_control(reply).await {
                    break;
                }
                continue;
            }
            // Unified table-bound async session handlers (`acquire_lease`, `release_lease`)
            // dispatched strictly through `entry.handler` (single authority in `dispatch.rs`).
            let owner_mode = recv_supervisor.owner_mode();
            if owner_mode == crate::supervisor::OWNER_LEGACY
                && servo::has_legacy_model_rev(entry, &value)
            {
                let mut reply = json!({
                    "type": "servo_reject",
                    "reason": "not_rt_executor",
                });
                servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                if !worker_writer.send_ordinary_control(reply).await {
                    break;
                }
                continue;
            }
            if let Some(DispatchHandler::SessionAsync(handler)) = entry.map(|e| e.handler) {
                if matches!(
                    owner_mode,
                    crate::supervisor::OWNER_LEGACY | crate::supervisor::OWNER_EXECUTOR
                ) {
                    #[cfg(any(test, feature = "testing"))]
                    maybe_pause_worker_before_lock(&recv_connection).await;
                    let (response, evicted_notify) = handler(dispatch::SessionDispatchCtx {
                        supervisor: &recv_supervisor,
                        value: &value,
                        conn_handle: recv_conn_handle,
                        recv_generation: &recv_generation,
                        recv_client_label: &recv_client_label,
                        worker_closing: &worker_closing,
                        ws_auth: &ws_auth,
                        last_sequence: &mut last_sequence,
                    })
                    .await;
                    if let Some((evicted_conn, evicted_gen)) = evicted_notify {
                        lease::notify_evicted(&evicted_conn, evicted_gen);
                    }
                    if let Some(mut response) = response {
                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut response);
                        if response.get("type").and_then(Value::as_str) == Some("lease_granted") {
                            if let Some(g) = response.get("generation").and_then(Value::as_u64) {
                                streaming_servo.lease_granted(g);
                                cmd_servo.lease_granted(g);
                            }
                            #[cfg(any(test, feature = "testing"))]
                            {
                                let delay_ms = TEST_LEASE_GRANTED_DELAY_MS.load(Ordering::Relaxed);
                                if delay_ms > 0 {
                                    tokio::time::sleep(Duration::from_millis(delay_ms)).await;
                                }
                            }
                        }
                        if !worker_writer.send_ordinary_control(response).await {
                            break;
                        }
                    }
                    continue;
                }
            }
            // Unified table-bound async command handlers (`/api/v1/torque`, `/api/v1/arm`,
            // `/api/v1/safety/clear_fault`, `/api/v1/mode/gravity_comp`) routed identically across
            // legacy and RT executor. `entry.lease` is enforced by `ws.rs`, while `entry.auth`
            // (`OwnerAuthPolicy`) is forwarded to the async handler/owner (where `GravityCompEnter`
            // enforces operator privilege on `enable: true` only and keeps `enable: false` unblocked).
            if let Some((lease_req, auth_req, DispatchHandler::CommandAsync(handler))) =
                entry.map(|e| (e.lease, e.auth, e.handler))
            {
                if matches!(
                    owner_mode,
                    crate::supervisor::OWNER_LEGACY | crate::supervisor::OWNER_EXECUTOR
                ) {
                    let local_generation = match lease_req {
                        LeaseRequirement::Required => {
                            let Some(gen) = lease::check_local_command_lease(
                                &value,
                                &recv_generation,
                                &recv_client_label,
                            ) else {
                                let req_id_val = value.get("request_id").unwrap_or(&Value::Null);
                                let epoch_id = lease::current_reject_epoch(&recv_supervisor).await;
                                let mut response =
                                    lease::format_command_lease_lost(req_id_val, epoch_id);
                                servo::tag_ws_reject_if_needed(jog_reply_tag, &mut response);
                                if !worker_writer.send_ordinary_control(response).await {
                                    break;
                                }
                                continue;
                            };
                            gen
                        }
                        LeaseRequirement::None => 0,
                        _ => unreachable!("validate_entry restricts CommandAsync lease policy"),
                    };
                    let auth_policy = auth_req
                        .owner_auth_policy()
                        .expect("validate_entry restricts CommandAsync auth policy");
                    let operator = ws_auth.operator_grant();
                    #[cfg(any(test, feature = "testing"))]
                    maybe_pause_worker_before_lock(&recv_connection).await;
                    let mut response = handler(dispatch::CommandAsyncCtx {
                        supervisor: &recv_supervisor,
                        value: &value,
                        stamp,
                        conn_handle: recv_conn_handle,
                        local_generation,
                        auth_policy,
                        operator,
                        last_ordinary_request: &mut last_ordinary_request,
                    })
                    .await;
                    servo::tag_ws_reject_if_needed(jog_reply_tag, &mut response);
                    if !worker_writer.send_ordinary_control(response).await {
                        break;
                    }
                    continue;
                }
            }
            // Unified table-bound lease-free off-RT commands (depth measurement, teach episode /
            // recorder store): single request-ID ordering, operator auth, and dispatch path across
            // all owners permitted by the route registry's `ownership` classification.
            if let Some((auth_req, DispatchHandler::LeaseFree(handler))) =
                entry.map(|e| (e.auth, e.handler))
            {
                let allowed = owner_mode == crate::supervisor::OWNER_LEGACY
                    || owner_mode == crate::supervisor::OWNER_EXECUTOR;
                if allowed {
                    let request_id = value.get("request_id").and_then(Value::as_u64);
                    if request_id.is_none()
                        || last_ordinary_request.is_some_and(|last| request_id.unwrap() <= last)
                    {
                        let mut reply = json!({"type":"command_reject", "request_id":value.get("request_id"), "status":400, "code":"INVALID_COMMAND", "message":"request_id must be present and strictly increase", "error":"INVALID_COMMAND"});
                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                        if !worker_writer.send_ordinary_control(reply).await {
                            break;
                        }
                        continue;
                    }
                    last_ordinary_request = request_id;
                    let path = value.get("path").and_then(Value::as_str).unwrap_or("");
                    if let Some(error) = auth_req.check_lease_free(&ws_auth, path, &value["body"]) {
                        let reject_epoch = recv_supervisor
                            .fresh_snapshot(None)
                            .await
                            .map_or_else(|_| recv_supervisor.estop_epoch(), |s| s.obs.epoch_id);
                        let mut reply = rejection(error, "command_reject", reject_epoch);
                        reply["request_id"] = value["request_id"].clone();
                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                        if !worker_writer.send_ordinary_control(reply).await {
                            break;
                        }
                        continue;
                    }
                    handler(LeaseFreeCtx {
                        value,
                        recv_supervisor: &recv_supervisor,
                        recv_deps: &recv_deps,
                        recv_connection: &recv_connection,
                        recv_client_label: &recv_client_label,
                        ack_tx: &ack_tx,
                        worker_tasks: &worker_tasks,
                    });
                    continue;
                }
            }
            // Registry-driven executor dispatch (no sequential owner probing; unknown / LegacyOnly
            // fail closed before any legacy lock/reader path whenever `ArmCore` is not legacy-owned).
            if owner_mode != crate::supervisor::OWNER_LEGACY {
                if owner_mode == crate::supervisor::OWNER_EXECUTOR {
                    if let Some(exec_route) = entry.map(|e| e.executor_route) {
                        match exec_route {
                            ExecutorWsRoute::Unified => {}
                            ExecutorWsRoute::Servo => {
                                if let Some(opt_reply) = servo::handle_executor_ws_servo(
                                    frame_kind,
                                    &value,
                                    stamp,
                                    received_at,
                                    jog_reply_tag,
                                    recv_conn_id,
                                    &recv_connection,
                                    &recv_generation,
                                    &recv_client_label,
                                    &mut streaming_servo,
                                    &mut cmd_servo,
                                    &mut last_sequence,
                                    &mut last_ordinary_request,
                                    &recv_supervisor,
                                    &servo_reply_sink,
                                )
                                .await
                                {
                                    if let Some(reply) = opt_reply {
                                        if !worker_writer.send_ordinary_control(reply).await {
                                            break;
                                        }
                                    }
                                    continue;
                                }
                            }
                            ExecutorWsRoute::ConfigOrCalib => {
                                if let Some(opt_reply) = config::handle_executor_ws_command(
                                    frame_kind,
                                    entry,
                                    &value,
                                    stamp,
                                    recv_conn_id,
                                    &recv_connection,
                                    &recv_generation,
                                    &recv_client_label,
                                    &mut last_ordinary_request,
                                    &ws_auth,
                                    &recv_supervisor,
                                    &recv_deps,
                                    &recv_calib,
                                    &ack_tx,
                                    &worker_tasks,
                                )
                                .await
                                {
                                    if let Some(mut reply) = opt_reply {
                                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                                        if !worker_writer.send_ordinary_control(reply).await {
                                            break;
                                        }
                                    }
                                    continue;
                                }
                            }
                            ExecutorWsRoute::Motion | ExecutorWsRoute::Action => {
                                let motion_or_action = match exec_route {
                                    ExecutorWsRoute::Motion => {
                                        motion::handle_executor_ws_motion(
                                            frame_kind,
                                            entry,
                                            &value,
                                            stamp,
                                            recv_conn_id,
                                            &recv_connection,
                                            &recv_generation,
                                            &recv_client_label,
                                            &mut last_ordinary_request,
                                            &recv_supervisor,
                                            &worker_closing,
                                            &worker_command_reply_pending,
                                            &worker_ack_tracker,
                                            &worker_tasks,
                                        )
                                        .await
                                    }
                                    ExecutorWsRoute::Action => {
                                        actions::handle_executor_ws_action(
                                            frame_kind,
                                            entry,
                                            &value,
                                            stamp,
                                            recv_conn_id,
                                            &recv_connection,
                                            &recv_generation,
                                            &recv_client_label,
                                            &mut last_ordinary_request,
                                            &ws_auth,
                                            &recv_supervisor,
                                            &recv_deps,
                                            &recv_calib,
                                            &worker_closing,
                                            &worker_command_reply_pending,
                                            &worker_ack_tracker,
                                            &worker_tasks,
                                        )
                                        .await
                                    }
                                    _ => unreachable!(),
                                };
                                if let Some(action_disp) = motion_or_action {
                                    match action_disp {
                                        actions::ExecutorActionDispatch::Reply {
                                            mut reply,
                                            gate,
                                            ack_guard,
                                        } => {
                                            servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                                            if matches!(
                                                reply.get("type").and_then(Value::as_str),
                                                Some("command_ack" | "preset_ack")
                                            ) {
                                                if let Some(aid) =
                                                    reply.get("action_id").and_then(Value::as_u64)
                                                {
                                                    worker_ack_tracker.mark_ack_queued_for_wire(aid);
                                                }
                                                if gate.is_some() {
                                                    #[cfg(any(test, feature = "testing"))]
                                                    {
                                                        let delay_ms = TEST_DEFERRED_ACK_DELAY_MS
                                                            .load(Ordering::Relaxed);
                                                        if delay_ms > 0 {
                                                            tokio::time::sleep(Duration::from_millis(
                                                                delay_ms,
                                                            ))
                                                            .await;
                                                        }
                                                    }
                                                }
                                            }
                                            let sent =
                                                worker_writer.send_ordinary_control(reply).await;
                                            if sent {
                                                if let Some(ag) = ack_guard {
                                                    if ag.confirm_enqueued() {
                                                        if let Some(h) =
                                                            recv_supervisor.executor_handle()
                                                        {
                                                            h.pump_broker_replies();
                                                        }
                                                    }
                                                }
                                                drop(gate);
                                            } else {
                                                if let Some(ag) = ack_guard {
                                                    ag.abandon_closed();
                                                } else {
                                                    worker_ack_tracker.mark_socket_closed();
                                                }
                                                drop(gate);
                                                break;
                                            }
                                        }
                                        actions::ExecutorActionDispatch::Macro(check) => {
                                            macro_check = Some(check);
                                        }
                                        actions::ExecutorActionDispatch::Closed => {
                                            break;
                                        }
                                    }
                                    continue;
                                }
                            }
                            #[cfg(feature = "policy-runtime")]
                            ExecutorWsRoute::Policy => {
                                if let Some(opt_reply) = policy::handle_executor_ws_policy(
                                    frame_kind,
                                    entry,
                                    &value,
                                    stamp,
                                    recv_conn_id,
                                    &recv_connection,
                                    &recv_generation,
                                    &recv_client_label,
                                    &mut last_ordinary_request,
                                    &ws_auth,
                                    &recv_supervisor,
                                    &recv_sandbox,
                                    &recv_deps,
                                    &ack_tx,
                                    &worker_ws_closed,
                                    &pending_policy_loads,
                                    &worker_tasks,
                                )
                                .await
                                {
                                    if let Some(mut reply) = opt_reply {
                                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                                        if !worker_writer.send_ordinary_control(reply).await {
                                            break;
                                        }
                                    }
                                    continue;
                                }
                            }
                            ExecutorWsRoute::LeaseFree => {
                                if let Some((auth_req, DispatchHandler::LeaseFree(handler))) =
                                    entry.map(|e| (e.auth, e.handler))
                                {
                                    let request_id =
                                        value.get("request_id").and_then(Value::as_u64);
                                    if request_id.is_none()
                                        || last_ordinary_request
                                            .is_some_and(|last| request_id.unwrap() <= last)
                                    {
                                        let mut reply = json!({"type":"command_reject", "request_id":value.get("request_id"), "status":400, "code":"INVALID_COMMAND", "message":"request_id must be present and strictly increase", "error":"INVALID_COMMAND"});
                                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                                        if !worker_writer.send_ordinary_control(reply).await {
                                            break;
                                        }
                                        continue;
                                    }
                                    last_ordinary_request = request_id;
                                    let path = value.get("path").and_then(Value::as_str).unwrap_or("");
                                    if let Some(error) =
                                        auth_req.check_lease_free(&ws_auth, path, &value["body"])
                                    {
                                        let reject_epoch = recv_supervisor
                                            .fresh_snapshot(None)
                                            .await
                                            .map_or_else(
                                                |_| recv_supervisor.estop_epoch(),
                                                |s| s.obs.epoch_id,
                                            );
                                        let mut reply =
                                            rejection(error, "command_reject", reject_epoch);
                                        reply["request_id"] = value["request_id"].clone();
                                        servo::tag_ws_reject_if_needed(jog_reply_tag, &mut reply);
                                        if !worker_writer.send_ordinary_control(reply).await {
                                            break;
                                        }
                                        continue;
                                    }
                                    handler(LeaseFreeCtx {
                                        value,
                                        recv_supervisor: &recv_supervisor,
                                        recv_deps: &recv_deps,
                                        recv_connection: &recv_connection,
                                        recv_client_label: &recv_client_label,
                                        ack_tx: &ack_tx,
                                        worker_tasks: &worker_tasks,
                                    });
                                    continue;
                                }
                            }
                        }
                    }
                }
                if let Some(reply) = reject::owner_routing_reject(
                    &value, jog_reply_tag, &recv_supervisor, &recv_connection,
                    recv_generation.load(Ordering::SeqCst),
                ) {
                    if !worker_writer.send_ordinary_control(reply).await {
                        break;
                    }
                }
                continue;
            }
            #[cfg(any(test, feature = "testing"))]
            maybe_pause_worker_before_lock(&recv_connection).await;
            let command_label: &'static str = entry
                .and_then(|e| e.key.path)
                .unwrap_or_else(|| frame_kind.as_static_str());
            let lock1_reply: Option<dispatch::OwnerReply> = {
                let mut inner = recv_supervisor.inner().write().await;
                inner.set_command(command_label);
                if inner.detached {
                    drop(inner);
                    if let Some(reply) = reject::owner_routing_reject(
                        &value, jog_reply_tag, &recv_supervisor, &recv_connection,
                        recv_generation.load(Ordering::SeqCst),
                    ) {
                        if !worker_writer.send_ordinary_control(reply).await { break; }
                    }
                    continue;
                }
                let (local_generation, authorized) = lease::check_lease_authority(
                    &mut inner,
                    raw_kind,
                    &value,
                    &recv_connection,
                    &recv_generation,
                    &recv_client_label,
                );
                let is_dry_run = entry.is_some_and(|e| e.lease == LeaseRequirement::RequiredExceptDryRun)
                    && value.get("body").and_then(|b| b.get("dry_run")).and_then(Value::as_bool) == Some(true);
                let missing_gen = (entry.is_some_and(|e| e.lease == LeaseRequirement::RequiredExplicitGeneration)
                    && value.get("generation").and_then(Value::as_u64).is_none())
                    || servo::is_missing_generation(raw_kind, &value);
                if missing_gen {
                    Some(dispatch::OwnerReply::ServoRejectReason("missing_generation"))
                } else if !authorized && !is_dry_run {
                    let reason = if raw_kind != "command" && raw_kind != "release_lease" && local_generation != 0 {
                        Some(inner.lease_loss_reason(&recv_connection, local_generation))
                    } else {
                        None
                    };
                    Some(dispatch::OwnerReply::LeaseLost {
                        epoch: inner.safety.epoch_id(),
                        local_generation,
                        reason,
                    })
                } else {
                    inner.consume_pending_estop();
                    let epoch = inner.safety.epoch_id();
                    if !is_dry_run && value.get("epoch_id").and_then(Value::as_u64) != Some(epoch) {
                        Some(dispatch::OwnerReply::EpochMismatch {
                            epoch,
                            safety_state: inner.safety.state().clone(),
                        })
                    } else if frame_kind == FrameKind::Command {
                        let request_id = value.get("request_id").and_then(Value::as_u64);
                        if request_id.is_none() || last_ordinary_request.is_some_and(|last| request_id.unwrap() <= last) {
                            Some(dispatch::OwnerReply::InvalidRequestId)
                        } else {
                            last_ordinary_request = request_id;
                            let path = value.get("path").and_then(Value::as_str).unwrap_or("");
                            let auth_req = entry.map_or(AuthRequirement::None, |e| e.auth);
                            if let Some(auth_err) = auth_req.check_owner(&ws_auth, &mut inner, path, &value["body"], epoch) {
                                Some(dispatch::OwnerReply::CommandReject {
                                    epoch: inner.safety.epoch_id(),
                                    error: auth_err,
                                })
                            } else if entry.is_some_and(|e| matches!(e.handler, DispatchHandler::ExecutorOnly)) {
                                Some(dispatch::OwnerReply::CommandReject {
                                    epoch: inner.safety.epoch_id(),
                                    error: ApiError(
                                        StatusCode::SERVICE_UNAVAILABLE,
                                        "RT executor ownership is required for this command".into(),
                                        "EXECUTOR_UNAVAILABLE".into(),
                                    ),
                                })
                            } else {
                                let error = dispatch::unknown_command_error(value.get("path").and_then(Value::as_str), &value["body"]);
                                Some(dispatch::OwnerReply::CommandReject {
                                    epoch: inner.safety.epoch_id(),
                                    error,
                                })
                            }
                        }
                    } else if entry.is_some_and(|e| matches!(e.handler, DispatchHandler::ExecutorOnly)) {
                        match frame_kind {
                            FrameKind::Servo | FrameKind::ImplicitServo => {
                                Some(dispatch::OwnerReply::ServoRejectReason("not_rt_executor"))
                            }
                            FrameKind::Preset => Some(dispatch::OwnerReply::PresetReject {
                                epoch: inner.safety.epoch_id(),
                                name: value.get("name").and_then(Value::as_str).unwrap_or("").to_string(),
                                error: ApiError(
                                    StatusCode::SERVICE_UNAVAILABLE,
                                    "RT executor ownership is required for this command".into(),
                                    "EXECUTOR_UNAVAILABLE".into(),
                                ),
                            }),
                            _ => None,
                        }
                    } else {
                        None
                    }
                }
            };
            // Write guard is now released; format every fail-closed fallback reply strictly off-lock.
            if let Some(mut response) = lock1_reply.map(|r| r.into_value(raw_kind, frame_kind, &value)) {
                servo::tag_ws_reject_if_needed(jog_reply_tag, &mut response);
                if !worker_writer.send_ordinary_control(response).await {
                    break;
                }
            }
        }
    });
    // Only the writer (fatal close after urgent flush, or socket error) and reader (client
    // EOF / Close frame) drive connection teardown. A helper task (`worker_task`,
    // `heartbeat_task`, `auth_task`) exiting on reply-queue overflow signals `trigger_fatal`
    // and NEVER aborts `reader_task` or triggers early teardown.
    enum FirstExit { Writer, Reader }
    let first_exit = tokio::select! {
        res = &mut writer_task => {
            if let Err(je) = res {
                if je.is_panic() {
                    tracing::error!("WS writer_task panicked on connection {conn_id}: {je}");
                }
            }
            FirstExit::Writer
        }
        res = &mut reader_task => {
            if let Err(je) = res {
                if je.is_panic() {
                    tracing::error!("WS reader_task panicked on connection {conn_id}: {je}");
                }
            }
            FirstExit::Reader
        }
    };
    // M1: The VERY FIRST action on socket close is a non-blocking owner-side fence of this
    // connection's lease generation BEFORE any task abort, join, or cleanup, so zero bus output
    // from that generation can escape while teardown runs.
    let closing_gen = connection_generation.swap(0, Ordering::SeqCst);
    supervisor.fence_ws_connection_immediate(conn_handle, closing_gen);

    connection_closing.store(true, Ordering::SeqCst);
    wire_ack_tracker.mark_socket_closed();
    #[cfg(feature = "policy-runtime")]
    ws_closed.store(true, Ordering::SeqCst);
    ordinary_queue.close();
    heartbeat_slot.close();
    reg_task.abort();
    let _ = (&mut reg_task).await;

    // Stop and JOIN all primary tasks so none outlives teardown; give writer <= 1 s grace on fatal overflow.
    worker_task.abort();
    if let Err(je) = worker_task.await {
        if je.is_panic() {
            tracing::error!("WS worker_task panicked on connection {conn_id}: {je}");
        }
    }
    if let Some(handle) = supervisor.executor_handle() {
        let _ = handle.try_unregister_servo_connection(conn_id);
    }
    heartbeat_task.abort();
    let _ = heartbeat_task.await;
    auth_task.abort();
    let _ = auth_task.await;
    let fatal_close = fatal_triggered.load(Ordering::Acquire);
    tracing::info!(
        conn_id, first_exit = match first_exit { FirstExit::Writer => "writer", FirstExit::Reader => "reader" },
        closing_gen, fatal = fatal_close, "WebSocket disconnected"
    );
    if !fatal_close && !matches!(first_exit, FirstExit::Reader) {
        reader_task.abort();
        let _ = (&mut reader_task).await;
    }
    if !matches!(first_exit, FirstExit::Writer) {
        if fatal_close {
            let grace = ws_write_timeout(&connection).min(WS_FATAL_FLUSH_TIMEOUT)
                + Duration::from_millis(250);
            if tokio::time::timeout(grace, &mut writer_task).await.is_err() {
                writer_task.abort();
                let _ = writer_task.await;
            }
        } else {
            writer_task.abort();
            let _ = writer_task.await;
        }
    }
    if fatal_close && !matches!(first_exit, FirstExit::Reader) {
        // Keep draining unread inbound bytes briefly after sending Close+FIN so TCP close does
        // not emit RST over flooded client buffers and wipe the flushed urgent/fatal frames.
        if tokio::time::timeout(Duration::from_millis(50), &mut reader_task).await.is_err() {
            reader_task.abort();
            let _ = reader_task.await;
        }
    }
    // Wait up to bounded grace for tracked child tasks (urgent E-stop/Stop, macro preflight, etc.),
    // then abort any remaining and join EVERY handle before releasing the owner lease.
    tasks.shutdown_and_join(WS_TEARDOWN_JOIN_TIMEOUT).await;

    supervisor.recorder_connection_closed(&connection).await;
    if !ws_slot_guard.disarmed {
        supervisor.finish_ws_connection(conn_handle).await;
        ws_slot_guard.disarmed = true;
    }
    connection_generation.store(0, Ordering::SeqCst);
}

#[cfg(test)]
#[path = "ws/workspace_recovery_tests.rs"]
mod workspace_recovery_tests;
