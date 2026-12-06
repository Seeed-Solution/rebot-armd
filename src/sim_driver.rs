//! `--follower sim`: an [`ArmDriver`] backed by a physics simulator over UDP
//! (`sim/mujoco`, `rebot-sim`). See docs/simulation.md for the wire protocol.
//!
//! The driver is called inside the control tick under the supervisor write lock, so no
//! call blocks on the network: a background thread receives state datagrams into a cache
//! that `read_joint_states` copies. Only `set_torque` waits, bounded like the Damiao
//! enable handshake (80 ms enable, 25 ms disable), for the simulator to confirm.
//!
//! Wire protocol (version 2), one JSON object per UDP datagram:
//! - armd -> sim `hello` with `hello_timestamp_ns` (Unix nanoseconds) and `seq` (random tiebreak).
//!   The state reply echoes `seq` as `hello_nonce` and includes a peer-assigned nonzero `writer_id`.
//! - armd -> sim `{"v":2,"type":"cmd","session":u64,"writer_id":u64,"seq":N,"enable":bool|null,"targets":[...]|null}`;
//!   a target is `{"mode":"pos_vel","q":rad,"vlim":rad/s}` or
//!   `{"mode":"mit","q":rad,"dq":rad/s,"kp":Nm/rad,"kd":Nm·s/rad,"tau":Nm}`.
//!   `enable` is explicit (`true`/`false`) only on enable/disable commands (`targets: null`);
//!   target packets omit `enable` so they preserve the simulator's current torque state and can
//!   never energize a disabled or restarted peer under E-stop.
//! - sim -> armd `{"v":2,"type":"state","session":u64,"writer_id":u64,"seq":N,"applied_seq":N,"enabled":bool,
//!   "q":[..],"dq":[..],"tau":[..],"temp":[..],"t":s}` with one entry per joint.
//!   `enable_seq` and per-axis `mode_seq` attribute applied state to the commands that set it.
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Serialize;

use crate::driver::common::{feedback, stop};
use crate::driver::handshake::Deadline;
use crate::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointMode, JointTarget, MotorZeroSupport, TorqueOutcome, TorqueProgress};
use crate::model::JointState;

/// Default simulator address for `--follower sim` without `--follower-port`.
pub const DEFAULT_SIM_ADDR: &str = "127.0.0.1:47600";
/// Feedback older than this is not valid (`is_feedback_valid` false, enable state
/// Unknown); the supervisor's own BUS_LOSS bound then applies to the ages.
pub const SIM_FEEDBACK_STALE: Duration = Duration::from_millis(200);
/// Consecutive transient misses (RT RX-lock contention or late feedback sample) required before
/// `SimArmDriver::enable_state()` drops a previously confirmed torque state to `Unknown`.
/// Real drivers are untouched; peer identity / `enable_seq` mismatches and strict RT evidence
/// (`torque_evidence_into`, `acked`) still fail closed immediately on a single miss.
const SIM_TORQUE_PROOF_MISS_THRESHOLD: u8 = 3;
/// Feedback poll interval. Polling never assigns or transfers a writer.
const KEEPALIVE: Duration = Duration::from_millis(20);
const ENABLE_CONFIRM_TIMEOUT: Duration = Duration::from_millis(80);
const DISABLE_CONFIRM_TIMEOUT: Duration = Duration::from_millis(25);
/// Velocity limit sent with POS_VEL targets, as the Damiao driver's default VLIM.
const POS_VEL_VLIM: f32 = 2.0;
mod rt_adapter;
mod joint_modes;
mod commissioning;
mod startup_probe;
mod writer;
use rt_adapter::Release;
use crate::torque::MotorWriteOutcome;
use writer::Writer;

use crate::driver::RtWriterState;

mod connect;
mod protocol;
pub use protocol::{SimCommand, SimMode, SimState, SimTarget, parse_state};
use protocol::{connect_state, PROTOCOL_VERSION, StateError, StateStamp, UPDATE_PEER, decode_state};

#[derive(Debug)]
struct Shared {
    latest: Option<SimState>,
    received_at: Option<Instant>,
    enable_ack_at: Option<Instant>,
    continuity_epoch: u64,
    incompatible: bool,
}

impl Shared {
    fn replace_state(&mut self, state: SimState, received_at: Instant) -> Option<SimState> {
        // Repeated broadcasts of the applied enable command retain its first receipt time.
        if self.latest.as_ref().is_none_or(|prev| {
            (prev.session, prev.writer_id, prev.enable_seq, prev.enabled)
                != (state.session, state.writer_id, state.enable_seq, state.enabled)
        }) {
            self.enable_ack_at = Some(received_at);
        }
        self.received_at = Some(received_at);
        self.latest.replace(state)
    }
}

/// Opaque test handle allowing another thread to hold `SimArmDriver`'s internal RX mutex
/// to verify that RT releases never block behind `armd-sim-rx`.
#[doc(hidden)]
#[cfg(any(test, feature = "testing"))]
pub struct SimRxLockHandle(Arc<Mutex<Shared>>);

#[doc(hidden)]
#[cfg(any(test, feature = "testing"))]
impl SimRxLockHandle {
    pub fn lock(&self) -> impl Drop + '_ {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// Opaque test guard simulating `armd-sim-rx` paused inside its keepalive send window,
/// verifying a non-blocking handoff while an RX send is in flight.
#[doc(hidden)]
#[cfg(any(test, feature = "testing"))]
pub struct SimRxKeepaliveGuard(Arc<Writer>);

#[cfg(any(test, feature = "testing"))]
impl Drop for SimRxKeepaliveGuard {
    fn drop(&mut self) {
        self.0.end_rx_write();
    }
}

/// Datagrams not sent because the socket buffer was full (non-blocking send).
static SEND_DROPS: AtomicU64 = AtomicU64::new(0);

/// Send without blocking the control tick (the socket itself stays blocking for the
/// receiver thread, which shares it): a full buffer drops the datagram and counts it, like a
/// lost CAN frame. Other errors are ignored for the same reason.
#[cfg(not(target_arch = "wasm32"))]
fn send_nonblocking(socket: &UdpSocket, bytes: &[u8]) -> crate::torque::MotorWriteOutcome {
    use std::os::fd::AsRawFd;
    // SAFETY: valid fd and buffer for the duration of the call.
    let n = unsafe { libc::send(socket.as_raw_fd(), bytes.as_ptr().cast(), bytes.len(), libc::MSG_DONTWAIT) };
    if n >= 0 {
        crate::torque::MotorWriteOutcome::Sent
    } else if std::io::Error::last_os_error().kind() == std::io::ErrorKind::WouldBlock {
        SEND_DROPS.fetch_add(1, Ordering::Relaxed);
        crate::torque::MotorWriteOutcome::Deferred
    } else {
        crate::torque::MotorWriteOutcome::Failed
    }
}

#[cfg(target_arch = "wasm32")]
fn send_nonblocking(socket: &UdpSocket, bytes: &[u8]) {
    use std::os::fd::AsRawFd;
    let n = unsafe { libc::send(socket.as_raw_fd(), bytes.as_ptr().cast(), bytes.len(), libc::MSG_DONTWAIT) };
    if n < 0 && std::io::Error::last_os_error().kind() == std::io::ErrorKind::WouldBlock {
        SEND_DROPS.fetch_add(1, Ordering::Relaxed);
    }
}

#[derive(Serialize)]
struct SimCommandRef<'a> {
    v: u32,
    #[serde(rename = "type")]
    kind: &'static str,
    session: u64,
    writer_id: u64,
    seq: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    enable: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    targets: Option<&'a [SimTarget]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    hold_targets: Option<&'a [Option<SimTarget>]>,
}

#[derive(Clone, Copy)]
enum TorqueProofStatus {
    Confirmed(StateStamp, Instant),
    /// Transient miss: RT `try_lock()` contended or the confirmed peer's latest sample is late.
    TransientMiss,
    /// Hard mismatch: missing state, `enable_seq == 0`, peer session/writer/enable_seq mismatch,
    /// or handshake ack past deadline. Always fails closed immediately.
    Mismatch,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SendGate {
    /// Target write: inhibited while an unapplied urgent E-stop is pending (an applied E-stop
    /// still holds position with active torque).
    Target,
    /// Enable command: inhibited whenever E-stop is latched or pending.
    Enable,
    /// Requested disable command: unconditionally subject to the rest-pose gate and 1 s request
    /// lifetime in every safety state (operational and stopped alike).
    DisableRequested { started_at: Instant },
    /// Protective disable command (`Thermal`, `ProcessExit`): never refused.
    DisableProtective { reason: crate::driver::DisableProtectiveReason },
}

pub struct SimArmDriver {
    socket: UdpSocket,
    dof: usize,
    shared: Arc<Mutex<Shared>>,
    rejected: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    writer: Arc<Writer>,
    rx_keepalives_sent: Arc<AtomicU64>,
    owner_keepalives_sent: u64,
    last_send_ms: Arc<AtomicU64>,
    epoch: Instant,
    thread: Option<std::thread::JoinHandle<()>>,
    seq: u64,
    enable_requested: bool,
    /// Seq of the last enable / disable command; enable state is Unknown until acked.
    enable_seq: u64,
    /// Incremented once per `read_joint_states_into` poll so multiple `enable_state()` reads in
    /// the same control tick count as at most one transient torque-proof miss.
    rx_poll_epoch: u64,
    /// Sim-only transient miss grace state for `enable_state()` (lock-free, zero-alloc).
    last_confirmed_torque_seq: AtomicU64,
    last_confirmed_torque_enabled: AtomicBool,
    torque_proof_misses: AtomicU8,
    torque_proof_miss_epoch: AtomicU64,
    writer_session: u64,
    writer_id: u64,
    modes: Vec<JointMode>,
    modes_uncertain: bool,
    cached: Vec<JointState>,
    cached_loads: Vec<f32>,
    cached_torques: Vec<f32>,
    /// Owner-local coherent metadata updated from non-blocking `try_lock()` in RT mode.
    cached_ack: u64,
    cached_enabled: bool,
    cached_received_at: Option<Instant>,
    cached_continuity_epoch: u64,
    cached_stamp: Option<StateStamp>,
    cached_incompatible: bool,
    /// Preallocated outbound target scratch, sparse hold scratch, JSON serialization buffer, and RT poll keepalive (0 alloc).
    cmd_targets: Vec<SimTarget>,
    cmd_hold_targets: Vec<Option<SimTarget>>,
    tx_buf: Vec<u8>,
    keepalive_bytes: Vec<u8>,
    load_only_feedback: bool,
    /// Simulated encoder zero (raw simulator angle of each joint's zero); None = the
    /// simulator's own zero. Set by `set_zero_position`, lost when armd restarts.
    zero_offsets: Option<Vec<f32>>,
    /// Pending torque transition: requested state and the deadline of its acknowledgement.
    torque_hs: Option<(bool, Deadline)>,
    /// Physical E-stop latch inhibiting any new enable command.
    abort_flag: Option<Arc<AtomicBool>>,
    /// Authoritative packed E-stop state (`ArmDriver::set_estop_state`).
    estop_state: Option<Arc<crate::rt_core::urgent::EstopState>>,
    /// Pending-E-stop gate checked immediately before target and enable sends.
    estop_gate: Option<crate::rt_core::urgent::EstopGate>,
    /// Supervisor-injected stopped-disable gate enforced at send time for `DisableRequested`.
    stopped_disable_gate: Option<crate::driver::StoppedDisableGate>,
    /// Optional RT release cutoff deadline enforced right before UDP submission.
    tx_release_deadline: Option<Instant>,
    release: Option<Release>,
    safe_hold_release_affected: u64,
    startup_hold_modes: [Option<JointMode>; crate::rt_core::mailbox::MAX_DOF],
    startup_hold_tx: Option<startup_probe::HoldTx>,
    startup_hold_tracking: bool,
    control_release_seq: Option<u64>,
    release_tx_attempts: u16,
    release_tx_limit: Option<u16>,
    stop_unsent_since: [Option<Instant>; crate::rt_core::mailbox::MAX_DOF],
    #[cfg(any(test, feature = "testing"))]
    test_next_datagram_outcome: Option<MotorWriteOutcome>,
    #[cfg(feature = "testing")]
    test_owner_send_attempts: usize,
    /// Deterministic test hook invoked inside `send_ref` strictly after JSON serialization and
    /// immediately before the final E-stop send gate and socket transmit.
    before_send_hook: Option<Arc<dyn Fn() + Send + Sync>>,
    #[cfg(test)]
    test_clock: Option<Arc<dyn crate::rt_core::executor::ExecutorClock>>,
    #[cfg(test)]
    at_socket_send_hook: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Last `(session, seq)` staged into shadow observations to avoid duplicate samples on re-reads.
    last_shadow_sample: Option<(u64, u64)>,
    #[cfg(not(target_arch = "wasm32"))]
    shadow_staging: crate::torque::shadow::ShadowDriverStaging,
    _startup_lock: Option<std::fs::File>,
}

impl SimArmDriver {
    pub fn with_load_only_feedback(mut self, enabled: bool) -> Self {
        self.load_only_feedback = enabled;
        self
    }

    /// Installs a deterministic test hook invoked inside `send_ref` right after serialization and
    /// immediately before the final E-stop send gate + `send_nonblocking`.
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn set_before_send_hook(&mut self, hook: Option<Arc<dyn Fn() + Send + Sync>>) {
        self.before_send_hook = hook;
    }

    /// Count of keepalive polls transmitted by the background `armd-sim-rx` thread (must remain
    /// constant after RT ownership transfer via `set_rt_mode(true)`).
    pub fn rx_keepalives_sent(&self) -> u64 { self.rx_keepalives_sent.load(Ordering::Acquire) }

    /// Shared handle to the `armd-sim-rx` keepalive counter for external single-writer audits.
    pub fn rx_keepalives_counter(&self) -> Arc<AtomicU64> { Arc::clone(&self.rx_keepalives_sent) }

    /// Count of keepalive polls transmitted by the RT owner thread.
    pub fn owner_keepalives_sent(&self) -> u64 { self.owner_keepalives_sent }

    #[doc(hidden)]
    #[cfg(feature = "testing")]
    pub fn test_defer_next_datagram(&mut self) {
        self.test_next_datagram_outcome = Some(MotorWriteOutcome::Deferred);
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_fail_next_datagram(&mut self) {
        self.test_next_datagram_outcome = Some(MotorWriteOutcome::Failed);
    }

    #[doc(hidden)]
    #[cfg(feature = "testing")]
    pub fn test_owner_send_attempts(&self) -> usize { self.test_owner_send_attempts }

    /// Test helper: cloneable handle to the internal RX shared mutex so another thread can hold
    /// it while RT releases execute (proving strictly non-blocking RT reads).
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_rx_lock_handle(&self) -> SimRxLockHandle {
        SimRxLockHandle(Arc::clone(&self.shared))
    }

    /// Test helper: hold an RX send in flight until the guard drops.
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_hold_rx_keepalive(&self) -> SimRxKeepaliveGuard {
        while !self.writer.begin_rx_write() {
            std::thread::yield_now();
        }
        SimRxKeepaliveGuard(Arc::clone(&self.writer))
    }

    /// Datagrams dropped as malformed, out of order or for the wrong joint count (lock-free).
    pub fn rejected_datagrams(&self) -> u64 { self.rejected.load(Ordering::Relaxed) }

    /// Commands dropped because the send buffer was full (all sim drivers of the process).
    pub fn dropped_sends() -> u64 { SEND_DROPS.load(Ordering::Relaxed) }

    /// Return measured joint torques for all joints (raw simulator tau).
    pub fn joint_torques(&self) -> Vec<f32> {
        self.cached_torques.clone()
    }

    /// Return normalized load fractions in `[-1.0, 1.0]` when supported (load_only_feedback).
    pub fn joint_loads(&self) -> Option<Vec<f32>> {
        if self.load_only_feedback {
            Some(self.cached_loads.clone())
        } else {
            None
        }
    }

    /// Err([`ArmDriverError::EstopInhibited`]) while an E-stop request is pending and not yet
    /// applied by the release (once applied, E-stop holds position with active torque).
    fn estop_check(&self) -> Result<(), ArmDriverError> {
        if self.estop_gate.as_ref().is_some_and(|g| g.pending()) {
            return Err(ArmDriverError::EstopInhibited);
        }
        Ok(())
    }

    /// Aborts an enable attempt if E-stop is latched or an urgent stop is pending.
    fn enable_estop_inhibited(&mut self) -> Result<(), ArmDriverError> {
        let latched = self.estop_state.as_ref().is_some_and(|s| s.is_latched())
            || self.abort_flag.as_ref().is_some_and(|f| f.load(Ordering::SeqCst));
        let pending = self.estop_gate.as_ref().is_some_and(|g| g.pending());
        if latched || pending {
            if matches!(self.torque_hs, Some((true, _))) {
                self.torque_hs = None;
            }
            self.enable_requested = false;
            return Err(ArmDriverError::EstopInhibited);
        }
        Ok(())
    }

    /// Enforces the rest-pose gate and single 1 s request lifetime at send time for EVERY
    /// `DisableRequested` in every safety state (operational and stopped alike), reading
    /// timestamp & positions from the same coherent simulator feedback packet. Zero heap allocations.
    fn check_stopped_disable_requested(
        &self,
        rx: &Shared,
        started_at: Instant,
    ) -> Result<(), ArmDriverError> {
        if Instant::now().saturating_duration_since(started_at)
            >= crate::driver::STOPPED_DISABLE_REQUEST_LIFETIME
        {
            return Err(ArmDriverError::DisableRequestExpired);
        }
        let Some(ref gate) = self.stopped_disable_gate else {
            return Err(ArmDriverError::TorqueOffWouldDrop);
        };
        let arm_joints = gate.arm_joint_indices();
        let mut arm_positions = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        if rx.latest.as_ref().is_none_or(|state| {
            state.session != self.writer_session || state.writer_id != self.writer_id
        }) || !self.fresh_positions_from_rx(
            rx,
            arm_joints,
            crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE,
            &mut arm_positions[..arm_joints.len()],
        ) {
            return Err(ArmDriverError::TorqueOffWouldDrop);
        }
        if !gate.check_positions(&arm_positions[..arm_joints.len()]) {
            return Err(ArmDriverError::TorqueOffWouldDrop);
        }
        Ok(())
    }

    fn fresh_positions_from_rx(
        &self,
        s: &Shared,
        joints: &[usize],
        max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        if joints.is_empty() || out.len() < joints.len() || joints.iter().any(|&i| i >= self.dof) {
            return false;
        }
        let caps = self.capabilities();
        if !s.received_at.is_some_and(|t| t.elapsed() <= max_age) {
            return false;
        }
        let Some(ref state) = s.latest else {
            return false;
        };
        let off = self.zero_offsets.as_deref();
        for (slot, &i) in out.iter_mut().zip(joints.iter()) {
            let (Some(&raw_q), Some(&dq), Some(&tau), Some(&temp)) = (
                state.q.get(i),
                state.dq.get(i),
                state.tau.get(i),
                state.temp.get(i),
            ) else {
                return false;
            };
            let js = JointState {
                position: off.map_or(raw_q, |o| raw_q - o[i]),
                velocity: dq,
                torque: if self.load_only_feedback { 0.0 } else { tau },
                temperature: temp,
            };
            if !crate::driver::joint_state_valid(&js, caps) {
                return false;
            }
            if caps.load_feedback {
                let load_ok = match state.loads.as_ref() {
                    Some(loads) if loads.len() == self.dof => loads.get(i).is_some_and(|l| l.is_finite()),
                    _ => tau.is_finite(),
                };
                if !load_ok {
                    return false;
                }
            }
            *slot = js.position;
        }
        true
    }

    #[inline]
    fn current_stop_stamp(&self) -> (u64, u64) {
        self.estop_gate
            .as_ref()
            .map_or((0, 0), crate::rt_core::urgent::EstopGate::generations)
    }

    fn send_ref(
        &mut self,
        with_targets: bool,
        with_hold_targets: bool,
        enable: Option<bool>,
        gate: SendGate,
        expected_stamp: Option<(u64, u64)>,
        release: Option<&crate::rt_core::urgent::SafeHoldReleasePermit<'_>>,
    ) -> Result<(u64, MotorWriteOutcome), ArmDriverError> {
        let (stamp, _, incompatible) = self.rx_metadata();
        if incompatible {
            return Err(ArmDriverError::ProtocolStatic(UPDATE_PEER));
        }
        let stamp = stamp.filter(|state| {
            state.session == self.writer_session && state.writer_id == self.writer_id
        }).ok_or(
            ArmDriverError::ProtocolStatic("simulator writer changed; reconnect armd to rebot-sim"),
        )?;
        let session = stamp.session;
        let next_seq = self.seq.max(stamp.applied_seq)
            .checked_add(1)
            .ok_or(ArmDriverError::ProtocolStatic("simulator command sequence exhausted"))?;
        let cmd = SimCommandRef {
            v: PROTOCOL_VERSION,
            kind: "cmd",
            session,
            writer_id: self.writer_id,
            seq: next_seq,
            enable,
            targets: with_targets.then_some(self.cmd_targets.as_slice()),
            hold_targets: with_hold_targets.then_some(self.cmd_hold_targets.as_slice()),
        };
        self.tx_buf.clear();
        serde_json::to_writer(&mut self.tx_buf, &cmd)
            .map_err(|_| ArmDriverError::ProtocolStatic("failed to encode simulator command"))?;
        if let Some(hook) = self.before_send_hook.as_ref() {
            hook();
        }
        // Final stop-generation stamp. The socket boundary enforces release cutoffs and Rule A′.
        match gate {
            SendGate::Target => {
                self.estop_check()?;
                stop::check_stop(|| false, expected_stamp, || self.current_stop_stamp())?;
            }
            SendGate::Enable => {
                self.enable_estop_inhibited()?;
                stop::check_stop(|| false, expected_stamp, || self.current_stop_stamp())?;
            }
            SendGate::DisableRequested { .. } | SendGate::DisableProtective { .. } => {}
        }
        let hold_sent_at = (with_hold_targets && self.startup_hold_tracking).then(|| {
            self.startup_hold_tx = None;
            Instant::now()
        });
        let send_outcome = self.submit_owner_datagram(gate, None, release)?;
        if let Some(at) = hold_sent_at {
            self.startup_hold_tx = (send_outcome == MotorWriteOutcome::Sent).then(|| {
                startup_probe::HoldTx::new(next_seq, at, &self.cmd_hold_targets)
            });
        }
        self.seq = next_seq;
        // Any UDP attempt invalidates the previous evidence. The owner publishes the new
        // stamp before it can read evidence again, and RX only updates its separate snapshot.
        if enable.is_some() {
            self.enable_seq = next_seq;
            self.last_confirmed_torque_seq.store(0, Ordering::Relaxed);
            self.torque_proof_misses.store(0, Ordering::Relaxed);
            self.torque_proof_miss_epoch.store(u64::MAX, Ordering::Relaxed);
        }
        #[cfg(not(target_arch = "wasm32"))]
        if self.shadow_staging.is_enabled() {
            let now = Instant::now();
            let write_kind = match (enable, with_hold_targets, with_targets, gate) {
                (Some(true), _, _, _) => Some(crate::torque::WriteKind::Enable),
                (Some(false), _, _, SendGate::DisableRequested { .. }) => {
                    Some(crate::torque::WriteKind::DisableRequested)
                }
                (Some(false), _, _, SendGate::DisableProtective { .. }) => {
                    Some(crate::torque::WriteKind::DisableProtective)
                }
                (None, true, _, _) => Some(crate::torque::WriteKind::Hold),
                (None, false, true, _) => Some(crate::torque::WriteKind::Motion),
                _ => None,
            };
            if let Some(kind) = write_kind {
                let mut mask = crate::torque::ChannelMask::EMPTY;
                let mut outcomes = [crate::torque::MotorWriteOutcome::NotTargeted;
                    crate::torque::MAX_CHANNELS];
                let n = self.dof.min(crate::torque::MAX_CHANNELS);
                for (i, slot) in outcomes.iter_mut().take(n).enumerate() {
                    let include = !with_hold_targets
                        || self.cmd_hold_targets.get(i).is_some_and(Option::is_some);
                    if include {
                        mask.insert(i as u8);
                        *slot = send_outcome;
                    }
                }
                if !mask.is_empty() {
                    self.shadow_staging.push(
                        crate::torque::shadow::ShadowDriverObs::WriteResult {
                            device: 0,
                            kind,
                            write_done: now,
                            now,
                            target_mask: mask,
                            outcomes,
                            ambiguous_gap: false,
                        },
                    );
                }
            }
        }
        Ok((next_seq, send_outcome))
    }

    fn send_measured_hold(
        &mut self,
        hold_mask: u64,
        targets: &[JointTarget],
    ) -> Result<(crate::driver::HoldPassReport, u64), ArmDriverError> {
        use crate::driver::{HoldPassReport, JointHoldStatus};
        if self.torque_hs.is_some() {
            return Err(ArmDriverError::Protocol("torque transition pending: no hold before its confirmation".into()));
        }
        if targets.len() != self.dof {
            return Err(ArmDriverError::JointCountMismatch { expected: self.dof, actual: targets.len() });
        }
        let dof = self.dof.min(crate::rt_core::mailbox::MAX_DOF);
        let mut report = HoldPassReport::empty(dof);
        let mut held_mask = 0u64;
        let mut stale_mask = 0u64;
        let mut hold_pos = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        for (i, target) in targets.iter().enumerate().take(dof) {
            let fresh = self.fresh_measured_position_for(i, crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            if (hold_mask & (1u64 << i)) == 0 {
                report.joint_status[i] = if fresh.is_none() {
                    JointHoldStatus::UnheldNoFreshFeedback
                } else {
                    JointHoldStatus::SkippedOff
                };
                continue;
            }
            if target.position.is_finite() {
                hold_pos[i] = target.position;
            } else if let Some(fresh_p) = fresh {
                hold_pos[i] = fresh_p;
            } else {
                report.joint_status[i] = JointHoldStatus::UnheldNoFreshFeedback;
                continue;
            }
            if fresh.is_none() {
                stale_mask |= 1u64 << i;
                report.joint_status[i] = JointHoldStatus::HeldStaleTarget;
            } else {
                report.joint_status[i] = JointHoldStatus::Queued;
            }
            held_mask |= 1u64 << i;
        }
        if held_mask == 0 {
            return Ok((report, 0));
        }
        let start_stamp = self.current_stop_stamp();
        self.estop_check()?;
        let off = self.zero_offsets.as_deref();
        self.cmd_hold_targets.clear();
        self.cmd_hold_targets.extend(targets.iter().zip(&self.modes).enumerate().map(|(i, (t, mode))| {
            if i >= dof || (held_mask & (1u64 << i)) == 0 {
                return None;
            }
            let q_joint = hold_pos[i];
            let q = off.map_or(q_joint, |o| q_joint + o[i]);
            Some(match mode {
                JointMode::Position => SimTarget::PosVel { q, vlim: POS_VEL_VLIM },
                JointMode::Mit => SimTarget::Mit {
                    q,
                    dq: 0.0,
                    kp: t.kp.unwrap_or(0.0),
                    kd: t.kd.unwrap_or(0.0),
                    tau: t.torque.filter(|v| v.is_finite()).unwrap_or(0.0),
                },
            })
        }));
        let outcome = match self.send_ref(false, true, None, SendGate::Target, Some(start_stamp), None) {
            Ok((_, outcome)) => outcome,
            Err(ArmDriverError::TxDeferred { .. }) => MotorWriteOutcome::Deferred,
            Err(err) => return Err(err),
        };
        report.sent_any = outcome == MotorWriteOutcome::Sent;
        report.outcome = datagram_batch_outcome(outcome);
        for i in 0..dof {
            if (held_mask & (1u64 << i)) != 0 {
                report.joint_status[i] = if outcome == MotorWriteOutcome::Deferred {
                    JointHoldStatus::Queued
                } else if !report.sent_any {
                    JointHoldStatus::UnheldTxFailed
                } else if (stale_mask & (1u64 << i)) != 0 {
                    JointHoldStatus::HeldStaleTarget
                } else {
                    JointHoldStatus::Held
                };
            }
        }
        Ok((report, if report.sent_any { held_mask } else { 0 }))
    }

    fn send_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(u64, MotorWriteOutcome), ArmDriverError> {
        if self.torque_hs.is_some() {
            return Err(ArmDriverError::Protocol("torque transition pending: no target before its confirmation".into()));
        }
        if targets.len() != self.dof {
            return Err(ArmDriverError::JointCountMismatch { expected: self.dof, actual: targets.len() });
        }
        let start_stamp = self.current_stop_stamp();
        self.estop_check()?;
        let off = self.zero_offsets.as_deref();
        self.cmd_targets.clear();
        self.cmd_targets.extend(targets.iter().zip(&self.modes).enumerate().map(|(i, (t, mode))| match mode {
            JointMode::Position => SimTarget::PosVel { q: off.map_or(t.position, |o| t.position + o[i]), vlim: POS_VEL_VLIM },
            JointMode::Mit => SimTarget::Mit {
                q: off.map_or(t.position, |o| t.position + o[i]),
                dq: t.velocity.unwrap_or(0.0),
                kp: t.kp.unwrap_or(0.0),
                kd: t.kd.unwrap_or(0.0),
                tau: t.torque.filter(|v| v.is_finite()).unwrap_or(0.0),
            },
        }));
        // Target packets omit `enable` so they preserve the peer's torque state; torque changes
        // go exclusively through explicit enable/disable commands (`begin_torque`).
        self.send_ref(true, false, None, SendGate::Target, Some(start_stamp), None)
    }

    /// Refreshes the owner-local coherent snapshot from the receiver cache. In RT mode uses
    /// strictly non-blocking `try_lock()`, retaining the last coherent snapshot if contended.
    fn refresh_from_rx(&mut self) {
        let guard = if self.writer.is_rt() {
            self.shared.try_lock().ok()
        } else {
            self.shared.lock().ok()
        };
        let mut fresh_shadow: Option<(u64, u64, bool, Option<Instant>)> = None;
        if let Some(s) = guard {
            self.cached_incompatible = s.incompatible;
            if let Some(ref state) = s.latest {
                fresh_shadow = Some((state.session, state.seq, state.enabled, s.received_at));
                self.cached_ack = state.applied_seq;
                self.cached_enabled = state.enabled;
                self.cached_received_at = s.received_at;
                self.cached_continuity_epoch = s.continuity_epoch;
                self.cached_stamp = Some(StateStamp::from(state));
                self.cached_torques.clear();
                self.cached_torques.extend_from_slice(&state.tau);
                if self.load_only_feedback {
                    self.cached_loads.clear();
                    if let Some(ref loads) = state.loads {
                        if loads.len() == self.dof {
                            self.cached_loads.extend(loads.iter().map(|&l| l.clamp(-1.0, 1.0)));
                        } else {
                            self.cached_loads.extend(state.tau.iter().map(|&t| (t.abs() / 2.94).clamp(0.0, 1.0)));
                        }
                    } else {
                        self.cached_loads.extend(state.tau.iter().map(|&t| (t.abs() / 2.94).clamp(0.0, 1.0)));
                    }
                }
                let off = self.zero_offsets.as_deref();
                for (i, js) in self.cached.iter_mut().enumerate() {
                    *js = JointState {
                        position: off.map_or(state.q[i], |o| state.q[i] - o[i]),
                        velocity: state.dq[i],
                        torque: if self.load_only_feedback { 0.0 } else { state.tau[i] },
                        temperature: state.temp[i],
                    };
                }
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some((session, seq, enabled, rx_at_opt)) = fresh_shadow {
            if self.shadow_staging.is_enabled() && self.last_shadow_sample != Some((session, seq)) {
                self.last_shadow_sample = Some((session, seq));
                let decode_now = Instant::now();
                let stamp = match rx_at_opt {
                    Some(rx_at) if rx_at > decode_now => crate::torque::shadow::RxStampKind::Future,
                    Some(rx_at) => crate::torque::shadow::RxStampKind::Valid {
                        rx_at,
                        drift_ns: 0,
                        live_post_settle: true,
                    },
                    None => crate::torque::shadow::RxStampKind::Missing { reset_window: false },
                };
                let n = self.cached.len().min(crate::torque::MAX_CHANNELS);
                for (i, js) in self.cached.iter().take(n).enumerate() {
                    let sample_id = self.shadow_staging.next_sample_id();
                    self.shadow_staging.push(
                        crate::torque::shadow::ShadowDriverObs::CausalSample {
                            channel: i as u8,
                            sample_id,
                            stamp,
                            decode_now,
                            position_rad: js.position,
                            velocity_rad_s: Some(js.velocity),
                            temperature_c: Some(js.temperature),
                            reported_enabled: Some(enabled),
                            correlated_after_write_done: None,
                            poll_issued: None,
                            provenance: crate::torque::shadow::EvidenceProvenance::SimDriver,
                        },
                    );
                }
            }
        }
    }

    /// In RT mode, use only metadata from the last coherent owner snapshot.
    fn rx_metadata(&self) -> (Option<StateStamp>, Option<Instant>, bool) {
        if self.writer.is_rt() {
            return (self.cached_stamp, self.cached_received_at, self.cached_incompatible);
        }
        let Ok(s) = self.shared.lock() else { return (None, None, false); };
        (s.latest.as_ref().map(StateStamp::from), s.received_at, s.incompatible)
    }

    fn confirmed_torque(&self) -> Option<(StateStamp, Instant)> {
        self.torque_proof(None)
    }

    fn torque_proof_status(&self, ack_deadline: Option<Instant>) -> TorqueProofStatus {
        if self.enable_seq == 0 {
            return TorqueProofStatus::Mismatch;
        }
        // An owner-local snapshot can outlive a peer restart or writer handoff.
        // Read the proof and current RX identity under the same guard.
        let rx = if self.writer.is_rt() {
            match self.shared.try_lock() {
                Ok(guard) => guard,
                Err(std::sync::TryLockError::WouldBlock) => return TorqueProofStatus::TransientMiss,
                Err(std::sync::TryLockError::Poisoned(_)) => return TorqueProofStatus::Mismatch,
            }
        } else {
            match self.shared.lock() {
                Ok(guard) => guard,
                Err(_) => return TorqueProofStatus::Mismatch,
            }
        };
        let Some(latest) = rx.latest.as_ref() else {
            return TorqueProofStatus::Mismatch;
        };
        let Some(received_at) = rx.received_at else {
            return TorqueProofStatus::Mismatch;
        };
        let state = StateStamp::from(latest);
        if state.session != self.writer_session
            || state.writer_id != self.writer_id
            || state.enable_seq != self.enable_seq
            || !ack_deadline.is_none_or(|deadline| rx.enable_ack_at.is_some_and(|at| at <= deadline))
        {
            return TorqueProofStatus::Mismatch;
        }
        if received_at.elapsed() > SIM_FEEDBACK_STALE {
            return TorqueProofStatus::TransientMiss;
        }
        TorqueProofStatus::Confirmed(state, received_at)
    }

    fn torque_proof(&self, ack_deadline: Option<Instant>) -> Option<(StateStamp, Instant)> {
        match self.torque_proof_status(ack_deadline) {
            TorqueProofStatus::Confirmed(state, received_at) => Some((state, received_at)),
            TorqueProofStatus::TransientMiss | TorqueProofStatus::Mismatch => None,
        }
    }

    /// Sim-only torque-proof check for `enable_state()`: tolerates up to
    /// `SIM_TORQUE_PROOF_MISS_THRESHOLD - 1` consecutive transient misses (a single late sample
    /// under host load or RT `try_lock()` contention against `armd-sim-rx`) once the current
    /// `enable_seq` has been confirmed. Hard identity / sequence mismatches fail closed at once.
    fn confirmed_torque_for_enable_state(&self) -> Option<bool> {
        match self.torque_proof_status(None) {
            TorqueProofStatus::Confirmed(state, _) => {
                self.last_confirmed_torque_seq.store(self.enable_seq, Ordering::Relaxed);
                self.last_confirmed_torque_enabled.store(state.enabled, Ordering::Relaxed);
                self.torque_proof_misses.store(0, Ordering::Relaxed);
                self.torque_proof_miss_epoch.store(u64::MAX, Ordering::Relaxed);
                Some(state.enabled)
            }
            TorqueProofStatus::TransientMiss => {
                if self.last_confirmed_torque_seq.load(Ordering::Relaxed) != self.enable_seq {
                    return None;
                }
                let epoch = self.rx_poll_epoch;
                let misses = if self.torque_proof_miss_epoch.swap(epoch, Ordering::Relaxed) != epoch {
                    self.torque_proof_misses.fetch_add(1, Ordering::Relaxed).saturating_add(1)
                } else {
                    self.torque_proof_misses.load(Ordering::Relaxed)
                };
                (misses < SIM_TORQUE_PROOF_MISS_THRESHOLD)
                    .then(|| self.last_confirmed_torque_enabled.load(Ordering::Relaxed))
            }
            TorqueProofStatus::Mismatch => {
                self.last_confirmed_torque_seq.store(0, Ordering::Relaxed);
                self.torque_proof_misses.store(0, Ordering::Relaxed);
                self.torque_proof_miss_epoch.store(u64::MAX, Ordering::Relaxed);
                None
            }
        }
    }

    fn snapshot(&self) -> (Option<SimState>, Option<Duration>) {
        self.shared.lock().map_or((None, None), |s| (s.latest.clone(), s.received_at.map(|t| t.elapsed())))
    }

    /// The simulator applied command `seq` and reports `enabled` in fresh feedback (no allocation,
    /// no blocking lock in RT mode).
    fn acked(&self, enabled: bool, deadline: Deadline) -> bool {
        self.torque_proof(Some(deadline.at))
            .is_some_and(|(state, _)| state.enabled == enabled)
    }
}

impl Drop for SimArmDriver {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() { let _ = thread.join(); }
    }
}

fn resolve(addr: &str) -> std::io::Result<SocketAddr> {
    let host = addr.strip_prefix("udp://").unwrap_or(addr);
    host.to_socket_addrs()?.next()
        .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidInput, format!("cannot resolve {addr}")))
}

#[allow(clippy::too_many_arguments)]
fn receiver_loop(
    socket: UdpSocket,
    dof: usize,
    shared: Arc<Mutex<Shared>>,
    rejected: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    writer: Arc<Writer>,
    rx_keepalives_sent: Arc<AtomicU64>,
    last_send_ms: Arc<AtomicU64>,
    epoch: Instant,
    keepalive: Vec<u8>,
) {
    let mut buf = [0u8; 4096];
    let mut v1_rejected = 0u64;
    let mut retired_sessions = std::collections::HashSet::new();
    while !stop.load(Ordering::SeqCst) {
        let now_ms = epoch.elapsed().as_millis() as u64;
        if now_ms.saturating_sub(last_send_ms.load(Ordering::Relaxed)) >= KEEPALIVE.as_millis() as u64
            && writer.begin_rx_write()
        {
            if send_nonblocking(&socket, &keepalive) == MotorWriteOutcome::Sent {
                rx_keepalives_sent.fetch_add(1, Ordering::Relaxed);
            }
            last_send_ms.store(now_ms, Ordering::Relaxed);
            writer.end_rx_write();
        }
        let n = match socket.recv(&mut buf) {
            Ok(n) => n,
            // Timeout, or ECONNREFUSED while no simulator listens: keep polling.
            Err(_) => continue,
        };
        let received_at = Instant::now();
        // Parse and drop replaced heap state strictly outside the lock; the lock only guards the swap.
        let parsed = decode_state(&buf[..n], dof);
        if matches!(parsed, Err(StateError::V1)) {
            if v1_rejected == 0 {
                tracing::warn!("{UPDATE_PEER}");
            }
            v1_rejected += 1;
        }
        let decoded_session = parsed.as_ref().ok().map(|state| state.session);
        let displaced = {
            let Ok(mut s) = shared.lock() else { return };
            match parsed {
                // Same session: drop duplicates and reordered datagrams. A new session
                // (simulator restart) starts a new sequence.
                Ok(state) if !retired_sessions.contains(&state.session)
                    && s.latest.as_ref().is_none_or(|l| l.session != state.session || state.seq > l.seq) => {
                    let gap_broken = s.latest.as_ref().is_some_and(|l| l.session != state.session)
                        || s.received_at.is_none_or(|prev| {
                            received_at.saturating_duration_since(prev) > crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE
                        });
                    if gap_broken {
                        s.continuity_epoch = s.continuity_epoch.wrapping_add(1);
                    }
                    s.incompatible = false;
                    s.replace_state(state, received_at)
                }
                other => {
                    if matches!(other, Err(StateError::V1)) && s.latest.is_none() {
                        s.incompatible = true;
                    }
                    rejected.fetch_add(1, Ordering::Relaxed);
                    None
                }
            }
        };
        if let Some(last) = displaced.as_ref().filter(|last| Some(last.session) != decoded_session) {
            retired_sessions.insert(last.session);
        }
        drop(displaced);
    }
}

impl ArmDriver for SimArmDriver {
    fn capabilities(&self) -> DriverCapabilities {
        if self.load_only_feedback {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: true,
            }
        } else {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                // Same as the Damiao driver in its POS_VEL base mode: feed-forward only
                // through the per-joint MIT switch used by gravity compensation.
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
    }

    fn enable_state(&self) -> EnableState {
        let observed = if self.enable_seq == 0 {
            // Initial telemetry is useful to legacy callers, but is never torque evidence.
            let (state, rx, _) = self.rx_metadata();
            state
                .filter(|_| rx.is_some_and(|rx| rx.elapsed() <= SIM_FEEDBACK_STALE))
                .map(|state| state.enabled)
        } else {
            self.confirmed_torque_for_enable_state()
        };
        match observed {
            Some(true) => EnableState::Enabled,
            Some(false) => EnableState::Disabled,
            None => EnableState::Unknown,
        }
    }

    fn has_driver_fresh_position_api(&self) -> bool { true }

    fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
        let mut pos = [0.0f32; 1];
        self.fresh_joint_positions_into(&[joint], max_age, &mut pos)
            .then_some(pos[0])
    }

    fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
        let pos = self.fresh_measured_position_for(joint, max_age)?;
        let epoch = if self.writer.is_rt() {
            self.cached_continuity_epoch
        } else {
            self.shared.lock().map_or(self.cached_continuity_epoch, |s| s.continuity_epoch)
        };
        Some((pos, epoch))
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let age = feedback::age(self.rx_metadata().1, |at| at.elapsed());
        vec![age; self.dof]
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        if dof != self.dof { return false; }
        feedback::age(self.rx_metadata().1, |at| at.elapsed()).is_some_and(|age| age <= max_age)
    }

    fn feedback_joints_within(&self, joints: &[usize], max_age: Duration) -> bool {
        if joints.iter().any(|&i| i >= self.dof) { return false; }
        feedback::age(self.rx_metadata().1, |at| at.elapsed()).is_some_and(|age| age <= max_age)
    }

    fn fresh_joint_positions_into(
        &self,
        joints: &[usize],
        max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        // Always read BOTH timestamp and joint states from the receiver's latest coherent packet
        // so the send gate never acts on a superseded owner-local pose when `armd-sim-rx` already
        // holds a newer (e.g. raised) pose. In RT mode use strictly non-blocking `try_lock()` and
        // fail closed if contended (zero allocation, zero blocking).
        let s = if self.writer.is_rt() {
            match self.shared.try_lock() {
                Ok(g) => g,
                Err(_) => return false,
            }
        } else {
            match self.shared.lock() {
                Ok(g) => g,
                Err(_) => return false,
            }
        };
        self.fresh_positions_from_rx(&s, joints, max_age, out)
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let age = feedback::age(self.rx_metadata().1, |at| at.elapsed());
        out.clear();
        out.resize(self.dof, age);
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let age_ms = feedback::age(self.rx_metadata().1, |at| at.elapsed()).map(feedback::whole_ms);
        out.clear();
        out.resize(self.dof, age_ms);
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let rx = self.rx_metadata().1;
        out.clear();
        out.resize(self.dof, rx);
    }

    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        let rx = self.rx_metadata().1;
        vec![rx; self.dof]
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let rx = self.rx_metadata().1;
        out.clear();
        out.resize(self.dof, rx);
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
    }

    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
    }

    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool {
        out.clear();
        if self.load_only_feedback {
            out.extend_from_slice(&self.cached_loads);
            true
        } else {
            false
        }
    }

    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool {
        out.clear();
        match self.enable_state() {
            EnableState::Enabled => {
                out.resize(self.dof, 1);
                true
            }
            EnableState::Disabled => {
                out.resize(self.dof, 0);
                true
            }
            EnableState::Unknown => false,
        }
    }

    fn max_command_velocity(&self, joint: usize) -> Option<f32> {
        (joint < self.dof && self.modes[joint] == JointMode::Position).then_some(POS_VEL_VLIM)
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(self.dof);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }

    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        self.rx_poll_epoch = self.rx_poll_epoch.wrapping_add(1);
        self.refresh_from_rx();
        out.clear();
        out.extend_from_slice(&self.cached);
        Ok(())
    }

    fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, deadline: Instant, _max_rx_frames: u16) -> Result<(u16, bool), ArmDriverError> {
        self.maybe_send_keepalive(rt_adapter::FeedbackPoll::Budgeted(deadline));
        self.read_joint_states_into(out)?;
        Ok((0, false))
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend_from_slice(&self.cached);
        Some(())
    }

    fn clear_fault_budgeted(&mut self, _deadline: Instant) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn joint_loads(&self) -> Option<Vec<f32>> {
        if self.load_only_feedback {
            Some(self.cached_loads.clone())
        } else {
            None
        }
    }

    fn write_estop_hold(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let n = self.dof.min(64);
        let mask = if n >= 64 { u64::MAX } else { (1u64 << n) - 1 };
        self.write_measured_hold_masked(mask, targets).map(|_| ())
    }

    fn write_estop_hold_bounded(&mut self, targets: &[JointTarget]) -> Result<crate::driver::TxBatchOutcome, ArmDriverError> {
        let n = self.dof.min(64);
        let mask = if n >= 64 { u64::MAX } else { (1u64 << n) - 1 };
        self.write_measured_hold_masked(mask, targets).map(|r| r.outcome)
    }

    fn write_measured_hold_masked(
        &mut self,
        hold_mask: u64,
        targets: &[JointTarget],
    ) -> Result<crate::driver::HoldPassReport, ArmDriverError> {
        self.send_measured_hold(hold_mask, targets).map(|(report, _)| report)
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.send_joint_targets(targets).map(|_| ())
    }

    fn write_joint_targets_bounded(&mut self, targets: &[JointTarget]) -> Result<crate::driver::TxBatchOutcome, ArmDriverError> {
        use crate::driver::TxBatchOutcome;
        match self.send_joint_targets(targets) {
            Ok((_, outcome)) => Ok(datagram_batch_outcome(outcome)),
            Err(ArmDriverError::TxDeferred { .. }) => Ok(TxBatchOutcome::Deferred { pending: 1 }),
            Err(err) => Err(err),
        }
    }

    /// Blocking: [`ArmDriver::begin_torque`], then served every 1 ms until it finishes. An
    /// unacknowledged disable returns Ok (the caller checks the enable state).
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        if enabled {
            let mut progress = self.begin_torque(true)?;
            loop {
                match progress {
                    TorqueProgress::Done(TorqueOutcome::Unconfirmed) => {
                        return Err(ArmDriverError::HardwareFault(format!(
                            "Simulator did not confirm enable within {} ms", ENABLE_CONFIRM_TIMEOUT.as_millis()
                        )));
                    }
                    TorqueProgress::Done(_) => return Ok(()),
                    TorqueProgress::Pending { .. } => {}
                }
                progress = self.poll_torque(Instant::now())?;
                if matches!(progress, TorqueProgress::Pending { .. }) { std::thread::sleep(Duration::from_millis(1)); }
            }
        } else {
            self.disable_torque(crate::driver::DisableKind::DisableRequested {
                started_at: Instant::now(),
            })
        }
    }

    fn disable_torque(&mut self, kind: crate::driver::DisableKind) -> Result<(), ArmDriverError> {
        let mut progress = self.begin_disable_torque(kind)?;
        loop {
            match progress {
                TorqueProgress::Done(_) => return Ok(()),
                TorqueProgress::Pending { .. } => {}
            }
            progress = self.poll_torque(Instant::now())?;
            if matches!(progress, TorqueProgress::Pending { .. }) {
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }

    /// The enable / disable command goes out at once; its acknowledgement (fresh state datagram
    /// with a matching session and `enable_seq`, and the requested `enabled`) is awaited until the deadline. A disable
    /// replaces a pending enable.
    fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
        if enabled {
            if self.torque_hs.is_some() {
                return Err(ArmDriverError::Protocol("a torque transition is pending".into()));
            }
            let start_stamp = self.current_stop_stamp();
            self.enable_estop_inhibited()?;
            let (_, outcome) = self.send_ref(false, false, Some(true), SendGate::Enable, Some(start_stamp), None)?;
            require_torque_send(outcome)?;
            self.enable_requested = true;
            let now = self.clock_now();
            self.torque_hs = Some((true, Deadline::after(now, ENABLE_CONFIRM_TIMEOUT)));
            Ok(TorqueProgress::Pending { wake: now })
        } else {
            self.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
                started_at: Instant::now(),
            })
        }
    }

    fn begin_disable_torque(&mut self, kind: crate::driver::DisableKind) -> Result<TorqueProgress, ArmDriverError> {
        let gate = match kind {
            crate::driver::DisableKind::DisableRequested { started_at } => {
                SendGate::DisableRequested { started_at }
            }
            crate::driver::DisableKind::DisableProtective { reason } => {
                SendGate::DisableProtective { reason }
            }
        };
        let (_, outcome) = self.send_ref(false, false, Some(false), gate, None, None)?;
        self.enable_requested = false;
        self.torque_hs = None;
        require_torque_send(outcome)?;
        let now = self.clock_now();
        self.torque_hs = Some((false, Deadline::after(now, DISABLE_CONFIRM_TIMEOUT)));
        Ok(TorqueProgress::Pending { wake: now })
    }

    fn safe_hold_release_affected_mask(&self) -> u64 { self.safe_hold_release_affected }

    fn begin_safe_hold_release(
        &mut self,
        estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        started_at: Instant,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.service_safe_hold_release(estop, started_at, deadline)
    }

    fn begin_disable_torque_budgeted(
        &mut self,
        kind: crate::driver::DisableKind,
        _max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_disable_torque(kind)
    }

    /// No receive pass (the receiver thread fills the cache): `_deadline` bounds nothing.
    fn poll_torque(&mut self, _deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
        let Some((enabled, deadline)) = self.torque_hs else {
            return Err(ArmDriverError::Protocol("no torque transition pending".into()));
        };
        if enabled {
            self.enable_estop_inhibited()?;
        }
        self.maybe_send_keepalive(rt_adapter::FeedbackPoll::TorqueTransition);
        self.refresh_from_rx();
        if enabled {
            self.enable_estop_inhibited()?;
        }
        // An ACK received by the deadline may be serviced later, while feedback is fresh.
        let outcome = if self.acked(enabled, deadline) {
            TorqueOutcome::Confirmed
        } else if deadline.passed(self.clock_now()) {
            TorqueOutcome::Unconfirmed
        } else {
            return Ok(TorqueProgress::Pending { wake: deadline.at });
        };
        self.torque_hs = None;
        if !enabled { self.modes.fill(JointMode::Position); }
        Ok(TorqueProgress::Done(outcome))
    }

    fn torque_transition_pending(&self) -> bool { self.torque_hs.is_some() }
    fn disable_frames_dispatched(&self) -> bool { matches!(self.torque_hs, Some((false, _))) }

    fn abort_enable(&mut self) {
        if matches!(self.torque_hs, Some((true, _))) {
            self.torque_hs = None;
            self.enable_requested = false;
        }
    }

    #[cfg(test)]
    fn clock_now(&self) -> Instant {
        self.test_clock.as_ref().map_or_else(Instant::now, |clock| clock.now())
    }

    fn rt_ext(&self) -> Option<&dyn crate::driver::rt_contract::RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn crate::driver::rt_contract::RtDriverExt> { Some(self) }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn set_rt_mode(&mut self, rt: bool) {
        self.writer.set_rt(rt);
        if rt {
            self.refresh_from_rx();
        }
    }

    fn rt_writer_state(&self) -> RtWriterState {
        if self.writer.owner_ready() {
            RtWriterState::Confirmed
        } else {
            RtWriterState::Unconfirmed
        }
    }

    fn is_feedback_valid(&self) -> bool {
        self.rx_metadata()
            .1
            .is_some_and(|rx| rx.elapsed() <= SIM_FEEDBACK_STALE)
    }

    fn is_enabled(&self) -> bool {
        self.enable_requested && self.enable_state() == EnableState::Enabled
    }

    fn motor_status(&self) -> Option<Vec<u8>> {
        match self.enable_state() {
            EnableState::Enabled => Some(vec![1; self.dof]),
            EnableState::Disabled => Some(vec![0; self.dof]),
            EnableState::Unknown => None,
        }
    }

    fn set_torque_flag(&mut self, enabled: bool) { self.enable_requested = enabled; }

    fn set_abort_flag(&mut self, flag: Arc<AtomicBool>) { self.abort_flag = Some(flag); }

    fn set_estop_state(&mut self, state: Arc<crate::rt_core::urgent::EstopState>) { self.estop_state = Some(state); }

    fn set_estop_gate(&mut self, gate: crate::rt_core::urgent::EstopGate) { self.estop_gate = Some(gate); }

    fn set_stopped_disable_gate(&mut self, gate: crate::driver::StoppedDisableGate) {
        self.stopped_disable_gate = Some(gate);
    }

    fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
        self.tx_release_deadline = deadline;
    }

    fn begin_control_release(&mut self, release_seq: u64) {
        if self.control_release_seq != Some(release_seq) {
            self.control_release_seq = Some(release_seq);
            self.release_tx_attempts = 0;
            self.release_tx_limit = None;
        }
    }

    fn motor_zero_support(&self) -> MotorZeroSupport {
        MotorZeroSupport::set_current("simulator", true, vec!["the new zero is an offset in armd's simulated encoder; it is lost when armd restarts".into()])
    }
    fn commissioning_ext(&self) -> Option<&dyn crate::driver::CommissioningExt> { Some(self) }
    fn commissioning_ext_mut(&mut self) -> Option<&mut dyn crate::driver::CommissioningExt> { Some(self) }
    fn joint_mode_ext(&self) -> Option<&dyn crate::driver::JointModeExt> { Some(self) }
    fn joint_mode_ext_mut(&mut self) -> Option<&mut dyn crate::driver::JointModeExt> { Some(self) }
    #[cfg(not(target_arch = "wasm32"))]
    fn shadow_ext(&self) -> Option<&dyn crate::driver::ShadowExt> { Some(self) }
    #[cfg(not(target_arch = "wasm32"))]
    fn shadow_ext_mut(&mut self) -> Option<&mut dyn crate::driver::ShadowExt> { Some(self) }
}

fn datagram_batch_outcome(outcome: MotorWriteOutcome) -> crate::driver::TxBatchOutcome {
    use crate::driver::TxBatchOutcome;
    match outcome {
        MotorWriteOutcome::Sent => TxBatchOutcome::Complete,
        MotorWriteOutcome::Deferred => TxBatchOutcome::Deferred { pending: 1 },
        _ => TxBatchOutcome::Expired { dropped: 1, pending: 0 },
    }
}

fn require_torque_send(outcome: MotorWriteOutcome) -> Result<(), ArmDriverError> {
    match outcome {
        MotorWriteOutcome::Sent => Ok(()),
        MotorWriteOutcome::Deferred => Err(ArmDriverError::TxDeferred { pending: 1 }),
        // Keep the RT error path allocation-free. The send boundary has already
        // classified this as a hard I/O failure.
        _ => Err(crate::transport::TransportError::Io(std::io::Error::from_raw_os_error(libc::EIO)).into()),
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl crate::driver::ShadowExt for SimArmDriver {
    fn shadow_vendor_kind(&self) -> crate::torque::VendorKind {
        if self.load_only_feedback {
            crate::torque::VendorKind::Feetech
        } else {
            crate::torque::VendorKind::Damiao
        }
    }

    fn set_shadow_enabled(&mut self, enabled: bool) {
        self.shadow_staging.set_enabled(enabled);
    }

    fn attach_shadow_overflow(
        &mut self,
        overflow: Option<std::sync::Arc<crate::torque::shadow::ShadowOverflowAtomics>>,
    ) {
        self.shadow_staging.attach_overflow(overflow);
    }

    fn drain_shadow_observations(
        &mut self,
        out: &mut [Option<crate::torque::shadow::ShadowDriverObs>],
    ) -> crate::torque::shadow::ShadowStagingDrain {
        self.shadow_staging.drain_into(out)
    }
    fn discard_shadow_observations(&mut self) -> (u64, u64) { self.shadow_staging.discard() }
    fn staged_shadow_len(&self) -> usize { self.shadow_staging.len() }
    fn has_staged_shadow_work(&self) -> bool { self.shadow_staging.has_pending_or_dropped() }

    fn stages_own_write_results(&self) -> bool {
        true
    }

    fn enable_dispatch_attribution(&self) -> crate::torque::shadow_dispatch::DispatchAttribution {
        crate::torque::shadow_dispatch::DispatchAttribution::Batch
    }
}

#[cfg(test)]
mod tests;
