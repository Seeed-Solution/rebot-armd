//! Lossless safety interlock for external end-effectors (`BoundedRetention` + `watchdog_park`).
//!
//! Driven by level-triggered reads of [`crate::rt_core::publish::StateHub::latest`] and atomic
//! `estop_state` (NEVER the lossy `telemetry_tx` broadcast channel), implementing:
//! - `ActiveToolSafeOutput::BoundedRetention { max_retention_us: 30_000_000 }` on E-Stop / Fault
//!   while holding (prevents mid-air payload drops; explicit operator vent always overrides);
//! - Retention during `watchdog_park` / lease timeout while the arm is still torqued/moving,
//!   followed by active `release(All, 800ms)` vacuum-break once disarmed/settled (never followed
//!   by `emergency_cut`, which would shut the vent valve prematurely);
//! - Immediate `emergency_cut()` when entering E-Stop / Fault while NOT holding.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::sync::Notify;
use tracing::{info, warn};

use crate::model::ToolIoObservation;
use crate::safety::SafetyState;
use crate::supervisor::ArmSupervisor;

use super::{
    release_and_wait_vent, EndEffectorError, EndEffectorHandle, EndEffectorLinkState,
    EndEffectorZone, DEFAULT_VENT_MS,
};

/// Default E-Stop / Fault bounded retention window (30 s), matching
/// `ActiveToolSafeOutput::BoundedRetention { max_retention_us: 30_000_000 }`.
pub const DEFAULT_ESTOP_RETENTION: Duration = Duration::from_secs(30);
/// Upper bound for holding vacuum while waiting for `watchdog_park` to settle and disarm.
pub const DEFAULT_PARK_RETENTION_MAX: Duration = Duration::from_secs(60);
/// Level-triggered safety interlock poll period (20 Hz, off-RT).
const INTERLOCK_POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Coherent off-RT view of the arm safety & lease state read from `StateHub` + `estop_state`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ArmSafetyView {
    pub e_stop_latched: bool,
    pub is_fault: bool,
    /// Arm is held by the 1.6.3 SAFE-HOLD route (e.g. `StartupEnergized` or detached SAFE-HOLD).
    pub in_safe_hold: bool,
    pub lease_active: bool,
    /// Active lease generation (`0` when no lease is held or lease has expired).
    pub lease_generation: u64,
    /// Monotonic safety/E-stop epoch observed at sampling time.
    pub epoch: u64,
    pub is_torqued: bool,
    /// Arm joints are within the resting-pose position tolerances (position only).
    pub at_rest: bool,
}

impl ArmSafetyView {
    /// Read a lossless snapshot from `ArmSupervisor` (never uses lossy `telemetry_tx`).
    pub fn sample_from(supervisor: &ArmSupervisor) -> Self {
        let e_stop_latched = supervisor
            .e_stop_latched
            .load(std::sync::atomic::Ordering::Acquire);
        let route_safe_hold = supervisor.safety_route().is_some();
        let mirror_gen = supervisor.lease_generation();
        let atomic_epoch = supervisor.estop_epoch();
        if let Some(snap) = supervisor.hub().latest() {
            let now = Instant::now();
            let is_fault = matches!(snap.obs.safety_state, SafetyState::Fault(_));
            let obs_safe_hold = snap
                .obs
                .safe_hold
                .as_ref()
                .is_some_and(|sh| sh.reason != crate::model::SafeHoldReason::None);
            // Use `is_lease_active_at(now)` so expired leases drop immediately, while also
            // noticing a freshly-acquired lease (`mirror_gen > snap.owner.lease_generation`)
            // or freshly-released lease (`mirror_gen == 0`) before the next tick publishes.
            let lease_active = if mirror_gen == 0 {
                false
            } else if mirror_gen > snap.owner.lease_generation {
                true
            } else {
                snap.owner.is_lease_active_at(now) && mirror_gen == snap.owner.lease_generation
            };
            let lease_generation = if lease_active { mirror_gen } else { 0 };
            let epoch = atomic_epoch.max(snap.owner.epoch);
            Self {
                e_stop_latched: e_stop_latched || snap.owner.e_stop_latched,
                is_fault,
                in_safe_hold: route_safe_hold || obs_safe_hold,
                lease_active,
                lease_generation,
                epoch,
                is_torqued: snap.owner.is_torqued,
                at_rest: supervisor.is_at_rest_position_from(&snap),
            }
        } else {
            let (legacy_fault, legacy_epoch, legacy_torqued) =
                if supervisor.owner_mode() == crate::supervisor::OWNER_LEGACY {
                    supervisor
                        .inner()
                        .try_read()
                        .ok()
                        .filter(|inner| !inner.detached)
                        .map_or((false, atomic_epoch, false), |inner| {
                            (
                                matches!(inner.safety.state(), SafetyState::Fault(_)),
                                atomic_epoch.max(inner.safety.epoch_id()),
                                inner.is_torqued,
                            )
                        })
                } else {
                    (false, atomic_epoch, false)
                };
            Self {
                e_stop_latched,
                is_fault: legacy_fault,
                in_safe_hold: route_safe_hold,
                lease_active: mirror_gen != 0,
                lease_generation: mirror_gen,
                epoch: legacy_epoch,
                is_torqued: legacy_torqued,
                at_rest: false,
            }
        }
    }

    #[inline]
    pub fn is_estop_or_fault(self) -> bool {
        self.e_stop_latched || self.is_fault || self.in_safe_hold
    }
}

/// Admission-time safety epoch and lease generation captured before awaiting `ToolIoRuntime::commands`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToolIoAdmission {
    pub epoch: u64,
    pub lease_generation: u64,
}

/// Typed refusal returned by admission-guarded [`ToolIoRuntime`] commands after acquiring `commands`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ToolIoCommandError {
    EStopOrFault { epoch: u64, message: &'static str },
    LeaseLost { epoch: u64 },
    EpochMismatch { epoch: u64 },
    LeaseRequired { epoch: u64, message: &'static str },
    OperatorRequired { epoch: u64, operation: &'static str },
    EndEffector(EndEffectorError),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SafetyMode {
    Normal,
    EStopRetention { deadline: Instant },
    ParkRetention { deadline: Instant },
    Released,
}

const ALL_ZONES_MASK: u32 = 0b11;

fn zone_mask(zone: EndEffectorZone) -> u32 {
    match zone {
        EndEffectorZone::All => ALL_ZONES_MASK,
        EndEffectorZone::Zone(z) if (1..=32).contains(&z) => 1u32 << (z - 1),
        EndEffectorZone::Zone(_) => 0,
    }
}

fn mask_to_zone(mask: u32) -> EndEffectorZone {
    match mask {
        0b01 => EndEffectorZone::Zone(1),
        0b10 => EndEffectorZone::Zone(2),
        _ => EndEffectorZone::All,
    }
}

#[derive(Debug)]
struct SafetyInner {
    mode: SafetyMode,
    /// Zones commanded ON and not explicitly released; preserved across link drops as
    /// unknown/holding so disconnects never collapse into idle or latch Released.
    commanded_mask: u32,
    /// Zones explicitly released during the current safety episode so releasing one zone
    /// leaves other holding zones under retention + keepalive (B6).
    released_mask: u32,
    idle_estop_cut_sent: bool,
    /// Tracks previous `view.is_torqued` to detect the `true -> false` falling edge when an
    /// operator clicks Unload / Park while keeping the browser tab (and lease) open.
    was_torqued: bool,
}

impl Default for SafetyInner {
    fn default() -> Self {
        Self {
            mode: SafetyMode::Normal,
            commanded_mask: 0,
            released_mask: 0,
            idle_estop_cut_sent: false,
            was_torqued: false,
        }
    }
}

/// Configuration for [`ToolIoRuntime`] safety interlock windows.
#[derive(Debug, Clone, Copy)]
pub struct ToolIoSafetyConfig {
    pub estop_retention: Duration,
    pub park_retention_max: Duration,
    pub vent_ms: u32,
}

impl Default for ToolIoSafetyConfig {
    fn default() -> Self {
        Self {
            estop_retention: DEFAULT_ESTOP_RETENTION,
            park_retention_max: DEFAULT_PARK_RETENTION_MAX,
            vent_ms: DEFAULT_VENT_MS,
        }
    }
}

/// Action decided by pure state-machine step, executed off-lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InterlockAction {
    None,
    /// Stop pump immediately (only when NOT holding on E-Stop/Fault).
    EmergencyCutIdle,
    /// Release vacuum with vent pulse and wait `vent_ms` (park settled or retention expired).
    ReleaseAndWaitVent {
        zone: EndEffectorZone,
        vent_ms: u32,
        reason: &'static str,
    },
}

/// Runtime owner wrapping an [`EndEffectorHandle`] together with its safety retention state.
pub struct ToolIoRuntime {
    ee: EndEffectorHandle,
    cfg: ToolIoSafetyConfig,
    safety: Mutex<SafetyInner>,
    stop_notify: Notify,
    // Serialize decisions with commands so an already-decided idle cut cannot follow a vent.
    commands: tokio::sync::Mutex<()>,
}

impl ToolIoRuntime {
    pub fn new(ee: EndEffectorHandle, cfg: ToolIoSafetyConfig) -> Arc<Self> {
        Arc::new(Self {
            ee,
            cfg,
            safety: Mutex::new(SafetyInner::default()),
            stop_notify: Notify::new(),
            commands: tokio::sync::Mutex::new(()),
        })
    }

    pub fn handle(&self) -> &EndEffectorHandle {
        &self.ee
    }

    pub fn config(&self) -> ToolIoSafetyConfig {
        self.cfg
    }

    /// True while safety interlock is holding vacuum under `EStopRetention` or `ParkRetention`.
    pub fn is_retention_active(&self) -> bool {
        let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
        matches!(
            guard.mode,
            SafetyMode::EStopRetention { .. } | SafetyMode::ParkRetention { .. }
        )
    }

    /// Gate for the lease-free `/api/v1/tool/io/release` escape hatch (operator-auth on REST).
    ///
    /// Permitted during E-Stop/Fault, during bounded (disarmed / E-Stop) retention, or when no
    /// lease is held AND the arm is disarmed. Refused while the arm is still torqued without a
    /// lease (e.g. `watchdog_park` carrying the payload under `ParkRetention`) and during normal
    /// leased operation, so a workpiece is never dropped mid-move by a lease-free request.
    pub fn allow_lease_free_release(&self, view: ArmSafetyView) -> bool {
        if view.is_estop_or_fault() {
            return true;
        }
        let estop_retention = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            matches!(guard.mode, SafetyMode::EStopRetention { .. })
        };
        estop_retention || (!view.lease_active && !view.is_torqued)
    }

    /// Spawn the off-RT level-triggered safety interlock task linked to `supervisor`.
    pub fn spawn_interlock(self: &Arc<Self>, supervisor: Arc<ArmSupervisor>) {
        let rt = Arc::clone(self);
        tokio::spawn(async move {
            let mut ticker = tokio::time::interval(INTERLOCK_POLL_INTERVAL);
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                tokio::select! {
                    _ = rt.stop_notify.notified() => break,
                    _ = ticker.tick() => {
                        rt.step_interlock_from(&supervisor).await;
                    }
                }
            }
        });
    }

    /// Project the current adapter + safety retention state into [`ToolIoObservation`].
    pub fn observation(&self) -> ToolIoObservation {
        let st = self.ee.state();
        let now = Instant::now();
        let (retention_active, retention_remaining_s) = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            match guard.mode {
                SafetyMode::EStopRetention { deadline } => {
                    let rem = deadline.saturating_duration_since(now).as_secs_f64();
                    (true, Some((rem * 10.0).round() / 10.0))
                }
                SafetyMode::ParkRetention { .. } => (true, None),
                SafetyMode::Normal | SafetyMode::Released => (false, None),
            }
        };

        let link = match st.link {
            EndEffectorLinkState::Disconnected => "disconnected",
            EndEffectorLinkState::Connecting => "connecting",
            EndEffectorLinkState::Ready => "ready",
            EndEffectorLinkState::ControlBusy => "control_busy",
            EndEffectorLinkState::Preempted => "preempted",
        };

        ToolIoObservation {
            kind: st.kind,
            link: link.to_string(),
            vacuum: st.vacuum,
            vacuum_engaged: st.vacuum_engaged,
            actuating_mask: st.actuating_mask,
            venting_mask: st.venting_mask,
            engaged_mask: st.engaged_mask,
            retention_active,
            retention_remaining_s,
            last_error: st.last_error,
            vendor_diag: st.vendor_diag,
        }
    }

    fn verify_leased_admission(
        live: ArmSafetyView,
        admission: ToolIoAdmission,
        forbid_estop_or_fault: bool,
    ) -> Result<(), ToolIoCommandError> {
        if forbid_estop_or_fault && live.is_estop_or_fault() {
            return Err(ToolIoCommandError::EStopOrFault {
                epoch: live.epoch,
                message: "cannot engage suction while arm is in E-Stop or Fault",
            });
        }
        if live.epoch != admission.epoch {
            return Err(ToolIoCommandError::EpochMismatch { epoch: live.epoch });
        }
        if !live.lease_active || live.lease_generation != admission.lease_generation {
            return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
        }
        Ok(())
    }

    /// Engage suction (normal lease-gated operation). Resets any previous `Released` latch and
    /// enables watchdog keepalive.
    pub async fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.engage_locked(zone, hold_ms).await
    }

    /// Admission-guarded engage: rechecks safety state, epoch, and lease generation AFTER
    /// acquiring `commands` and immediately before sending to the effector.
    pub async fn engage_guarded(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
        admission: ToolIoAdmission,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        Self::verify_leased_admission(live, admission, true)?;
        self.engage_locked(zone, hold_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn engage_locked(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let mask = zone_mask(zone);
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Normal;
            guard.released_mask &= !mask;
            guard.idle_estop_cut_sent = false;
        }
        self.ee.set_keepalive_enabled(true);
        let res = self.ee.engage(zone, hold_ms).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask |= mask;
        }
        res
    }

    /// Standard release (vent pulse). Does NOT follow with `emergency_cut`.
    pub async fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.release_locked(zone, vent_ms).await
    }

    /// Admission-guarded standard release: rechecks epoch and lease generation after locking.
    pub async fn release_guarded(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        admission: ToolIoAdmission,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        Self::verify_leased_admission(live, admission, false)?;
        self.release_locked(zone, vent_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn release_locked(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let ms = vent_ms.unwrap_or(self.cfg.vent_ms).max(1);
        let res = self.ee.release(zone, Some(ms)).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zone_mask(zone);
        }
        res
    }

    /// Explicit operator vacuum-break override (allowed during `EStop`, `Fault`, `BoundedRetention`,
    /// or without a motion lease). Clears any active retention window, disables keepalive, and
    /// sends `drop` (falling back to `emergency_cut` ONLY if `release` itself fails).
    pub async fn explicit_release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.explicit_release_locked(zone, vent_ms).await
    }

    /// Admission-guarded explicit release escape hatch: after acquiring `commands`, rechecks
    /// operator authorization, `allow_lease_free_release`, safety epoch, and absence of a newly
    /// acquired lease before sending.
    pub async fn explicit_release_guarded<F>(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        admission: ToolIoAdmission,
        supervisor: &ArmSupervisor,
        recheck_auth: F,
    ) -> Result<(), ToolIoCommandError>
    where
        F: FnOnce() -> Result<(), &'static str>,
    {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        if let Err(operation) = recheck_auth() {
            return Err(ToolIoCommandError::OperatorRequired {
                epoch: live.epoch,
                operation,
            });
        }
        if !self.allow_lease_free_release(live) {
            return Err(ToolIoCommandError::LeaseRequired {
                epoch: live.epoch,
                message: "lease-free vacuum release is only permitted during E-Stop/Fault, bounded retention, or when no lease is held and the arm is disarmed; use leased /api/v1/tool/io",
            });
        }
        if live.epoch != admission.epoch {
            return Err(ToolIoCommandError::EpochMismatch { epoch: live.epoch });
        }
        if live.lease_generation != 0 && live.lease_generation != admission.lease_generation {
            return Err(ToolIoCommandError::LeaseRequired {
                epoch: live.epoch,
                message: "lease ownership changed while awaiting release; retry with current state",
            });
        }
        self.explicit_release_locked(zone, vent_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn explicit_release_locked(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let zmask = zone_mask(zone);
        let ms = vent_ms.unwrap_or(self.cfg.vent_ms).max(1);
        if zone == EndEffectorZone::All {
            {
                let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
                guard.mode = SafetyMode::Released;
                guard.commanded_mask = 0;
                guard.released_mask = ALL_ZONES_MASK;
            }
            self.ee.set_keepalive_enabled(false);
            return match self.ee.release(EndEffectorZone::All, Some(ms)).await {
                Ok(()) => Ok(()),
                Err(e) => {
                    warn!("Explicit suction release failed ({e}); issuing emergency_cut fallback");
                    self.ee.emergency_cut().await
                }
            };
        }

        // Single-zone escape release (B6): never fall back to whole-tool emergency_cut on failure,
        // and only latch whole-tool Released / disable keepalive once no other zone remains holding.
        self.ee.release(zone, Some(ms)).await?;
        let state = self.ee.state();
        let remaining_mask = {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zmask;
            guard.released_mask |= zmask;
            let live_mask = if state.link == EndEffectorLinkState::Ready {
                state.actuating_mask
            } else {
                state.actuating_mask | guard.commanded_mask
            };
            let remaining = live_mask & !guard.released_mask;
            if remaining == 0 {
                guard.mode = SafetyMode::Released;
            }
            remaining
        };
        self.ee.set_keepalive_enabled(remaining_mask != 0);
        Ok(())
    }

    /// Failure cleanup samples current safety state synchronously: the 20 Hz task may
    /// not yet have entered retention when a grasp aborts on Fault or SAFE-HOLD.
    pub async fn cleanup_after_failure(&self, supervisor: &ArmSupervisor, vent_ms: u32) {
        let _command = self.commands.lock().await;
        let view = ArmSafetyView::sample_from(supervisor);
        if view.is_estop_or_fault() {
            self.apply_interlock(view, Instant::now()).await;
            return;
        }
        if self.is_retention_active() { return; }
        if let Err(e) = self.release_all_and_wait_vent_locked(vent_ms).await {
            warn!("Suction failure cleanup release failed: {e}");
        }
    }

    /// Complete a whole-tool vent before retreat/shutdown, serialized with safety decisions.
    pub async fn release_all_and_wait_vent(&self, vent_ms: u32) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.release_all_and_wait_vent_locked(vent_ms).await
    }

    /// Release `zone` with a physical vent pulse and wait the full `vent_ms`, serialized with
    /// safety decisions. Whole-tool (`All`) release marks `SafetyMode::Released` and disables
    /// keepalive; single-zone release preserves keepalive for the remaining zone.
    pub async fn release_zone_and_wait_vent(
        &self,
        zone: EndEffectorZone,
        vent_ms: u32,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        if zone == EndEffectorZone::All {
            return self.release_all_and_wait_vent_locked(vent_ms).await;
        }
        let res = release_and_wait_vent(self.ee.as_ref(), zone, vent_ms.max(1)).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zone_mask(zone);
        }
        res
    }

    async fn release_all_and_wait_vent_locked(&self, vent_ms: u32) -> Result<(), EndEffectorError> {
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Released;
            guard.commanded_mask = 0;
            guard.released_mask = ALL_ZONES_MASK;
        }
        self.ee.set_keepalive_enabled(false);
        release_and_wait_vent(self.ee.as_ref(), EndEffectorZone::All, vent_ms.max(1)).await
    }

    /// Immediate pump cut (no vent pulse).
    pub async fn emergency_cut(&self) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.emergency_cut_locked().await
    }

    /// Admission-guarded immediate pump cut: rechecks epoch and lease generation after locking.
    pub async fn emergency_cut_guarded(
        &self,
        admission: ToolIoAdmission,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        Self::verify_leased_admission(live, admission, false)?;
        self.emergency_cut_locked()
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn emergency_cut_locked(&self) -> Result<(), EndEffectorError> {
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Released;
            guard.commanded_mask = 0;
            guard.released_mask = ALL_ZONES_MASK;
        }
        self.ee.set_keepalive_enabled(false);
        self.ee.emergency_cut().await
    }

    /// Explicitly reclaim control authority (`&force=1`) after `Preempted` or `ControlBusy`.
    pub async fn takeover(&self) -> Result<(), EndEffectorError> {
        self.ee.takeover().await
    }

    /// Admission-guarded takeover: rechecks epoch and lease generation after locking.
    pub async fn takeover_guarded(
        &self,
        admission: ToolIoAdmission,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        Self::verify_leased_admission(live, admission, false)?;
        self.ee
            .takeover()
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    /// Stop the background safety interlock task and cleanly shut down the underlying adapter.
    pub async fn shutdown(&self) {
        self.stop_notify.notify_waiters();
        self.ee.shutdown().await;
    }

    /// Sample live safety state AFTER acquiring the command mutex so interlock actions never run
    /// on a pre-wait stale snapshot.
    pub async fn step_interlock_from(&self, supervisor: &ArmSupervisor) {
        let _command = self.commands.lock().await;
        let view = ArmSafetyView::sample_from(supervisor);
        self.apply_interlock(view, Instant::now()).await;
    }

    /// Execute one deterministic interlock transition step (used by unit tests with synthetic views).
    pub async fn step_interlock(&self, view: ArmSafetyView, now: Instant) {
        let _command = self.commands.lock().await;
        self.apply_interlock(view, now).await;
    }

    async fn apply_interlock(&self, view: ArmSafetyView, now: Instant) {
        let state = self.ee.state();
        let link_ready = state.link == EndEffectorLinkState::Ready;
        let (commanded_mask, released_mask) = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            (guard.commanded_mask, guard.released_mask)
        };
        let raw_mask = if link_ready {
            state.actuating_mask
        } else {
            state.actuating_mask | commanded_mask
        };
        let active_holding_mask = raw_mask & !released_mask;
        let holding = active_holding_mask != 0 || (state.vacuum && released_mask == 0);
        // An acknowledged drop may still be venting. Leave its physical pulse intact,
        // including a normal release immediately followed by a safety stop.
        if !holding && state.venting_mask != 0 { return; }
        let (action, keepalive_target) =
            self.evaluate_transition(view, holding, active_holding_mask, link_ready, now);
        self.ee.set_keepalive_enabled(keepalive_target);

        match action {
            InterlockAction::None => {}
            InterlockAction::EmergencyCutIdle => {
                if let Err(e) = self.ee.emergency_cut().await {
                    warn!("Tool I/O idle E-Stop emergency_cut failed: {e}");
                }
            }
            InterlockAction::ReleaseAndWaitVent { zone, vent_ms, reason } => {
                info!("Tool I/O safety interlock releasing vacuum ({reason}, zone={zone:?}, vent={vent_ms} ms)");
                {
                    let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
                    guard.commanded_mask = 0;
                    guard.released_mask = ALL_ZONES_MASK;
                }
                if let Err(e) = release_and_wait_vent(self.ee.as_ref(), zone, vent_ms).await {
                    warn!("Tool I/O safety release failed ({reason}: {e}); falling back to emergency_cut");
                    let _ = self.ee.emergency_cut().await;
                }
            }
        }
    }

    fn evaluate_transition(
        &self,
        view: ArmSafetyView,
        holding: bool,
        active_holding_mask: u32,
        link_ready: bool,
        now: Instant,
    ) -> (InterlockAction, bool) {
        let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
        let prev_torqued = guard.was_torqued;
        guard.was_torqued = view.is_torqued;
        let release_zone = mask_to_zone(active_holding_mask);

        if view.is_estop_or_fault() {
            // Released already guarantees pump-off (or a pending release). Do not close
            // its vent on the next poll; a fresh engage resets this latch.
            if guard.mode == SafetyMode::Released {
                return (InterlockAction::None, false);
            }
            if !holding {
                // Never latch Released or fire an OOB HTTP stop solely because the link dropped.
                if !link_ready {
                    return (InterlockAction::None, true);
                }
                guard.mode = SafetyMode::Released;
                let action = if !guard.idle_estop_cut_sent {
                    guard.idle_estop_cut_sent = true;
                    InterlockAction::EmergencyCutIdle
                } else {
                    InterlockAction::None
                };
                return (action, false);
            }

            // Holding while in E-Stop / Fault -> BoundedRetention (default 30 s).
            guard.idle_estop_cut_sent = false;
            match guard.mode {
                SafetyMode::EStopRetention { deadline } => {
                    if now >= deadline {
                        guard.mode = SafetyMode::Released;
                        (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason: "estop_bounded_retention_expired",
                            },
                            false,
                        )
                    } else {
                        (InterlockAction::None, true)
                    }
                }
                SafetyMode::Released => (InterlockAction::None, false),
                SafetyMode::Normal | SafetyMode::ParkRetention { .. } => {
                    let deadline = now + self.cfg.estop_retention;
                    guard.mode = SafetyMode::EStopRetention { deadline };
                    info!(
                        "Entering BoundedRetention ({:.1} s) for active suction during E-Stop/Fault",
                        self.cfg.estop_retention.as_secs_f64()
                    );
                    (InterlockAction::None, true)
                }
            }
        } else {
            // Clear of E-Stop and Fault.
            guard.idle_estop_cut_sent = false;

            // Arm disarmed while holding. Vent only once the arm sits at the rest pose (controlled
            // Unload / Park stow). A torque-off away from rest (protective disable or enable
            // rollback without a latched Fault) enters BoundedRetention instead of dropping the
            // payload immediately. Disarmed bench testing with a lease (no falling edge, not in
            // retention) is unaffected.
            if !view.is_torqued && holding && guard.mode != SafetyMode::Released {
                let in_hold = matches!(guard.mode, SafetyMode::EStopRetention { .. });
                if prev_torqued || in_hold || !view.lease_active {
                    let reason = if view.lease_active { "unload_disarmed_release" } else { "park_disarmed_release" };
                    if view.at_rest {
                        guard.mode = SafetyMode::Released;
                        return (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason,
                            },
                            false,
                        );
                    }
                    return match guard.mode {
                        SafetyMode::EStopRetention { deadline } if now >= deadline => {
                            guard.mode = SafetyMode::Released;
                            (
                                InterlockAction::ReleaseAndWaitVent {
                                    zone: release_zone,
                                    vent_ms: self.cfg.vent_ms,
                                    reason: "disarmed_off_rest_retention_expired",
                                },
                                false,
                            )
                        }
                        SafetyMode::EStopRetention { .. } => (InterlockAction::None, true),
                        _ => {
                            guard.mode = SafetyMode::EStopRetention { deadline: now + self.cfg.estop_retention };
                            warn!(
                                "Arm disarmed away from rest while holding suction; BoundedRetention ({:.1} s)",
                                self.cfg.estop_retention.as_secs_f64()
                            );
                            (InterlockAction::None, true)
                        }
                    };
                }
            }

            if view.lease_active {
                if !holding || guard.mode != SafetyMode::Released {
                    guard.mode = SafetyMode::Normal;
                    if !holding {
                        guard.released_mask = 0;
                    }
                }
                return (InterlockAction::None, guard.mode != SafetyMode::Released);
            }

            // No active lease (browser closed / lease timeout / watchdog_park / unload).
            if !holding {
                guard.mode = SafetyMode::Normal;
                guard.released_mask = 0;
                return (InterlockAction::None, true);
            }

            if !view.is_torqued {
                // Disarmed + holding was handled above; only `Released` reaches here.
                return (InterlockAction::None, false);
            }

            // Arm is still torqued (e.g. moving during watchdog_park): retain vacuum so payload
            // is NOT dropped mid-air, bounded by `park_retention_max`.
            match guard.mode {
                SafetyMode::ParkRetention { deadline } => {
                    if now >= deadline {
                        guard.mode = SafetyMode::Released;
                        (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason: "park_retention_max_expired",
                            },
                            false,
                        )
                    } else {
                        (InterlockAction::None, true)
                    }
                }
                SafetyMode::Released => (InterlockAction::None, false),
                SafetyMode::Normal | SafetyMode::EStopRetention { .. } => {
                    guard.mode = SafetyMode::ParkRetention {
                        deadline: now + self.cfg.park_retention_max,
                    };
                    (InterlockAction::None, true)
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tool_io::{BoxFuture, EndEffectorIo, EndEffectorIoState};
    use std::sync::atomic::{AtomicBool, Ordering};
    use tokio::sync::watch;

    struct MockEndEffector {
        state_tx: watch::Sender<EndEffectorIoState>,
        keepalive: AtomicBool,
        fail_next_release: AtomicBool,
        calls: Mutex<Vec<String>>,
    }

    impl MockEndEffector {
        fn new(holding: bool) -> Arc<Self> {
            let mut st = EndEffectorIoState::disconnected("suction");
            st.link = EndEffectorLinkState::Ready;
            if holding {
                st.vacuum = true;
                st.actuating_mask = 0b11;
            }
            let (state_tx, _) = watch::channel(st);
            Arc::new(Self {
                state_tx,
                keepalive: AtomicBool::new(true),
                fail_next_release: AtomicBool::new(false),
                calls: Mutex::new(Vec::new()),
            })
        }

        fn calls(&self) -> Vec<String> {
            self.calls.lock().unwrap().clone()
        }

        fn keepalive(&self) -> bool {
            self.keepalive.load(Ordering::Acquire)
        }
    }

    impl EndEffectorIo for MockEndEffector {
        fn kind(&self) -> &'static str {
            "suction"
        }

        fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
            self.state_tx.subscribe()
        }

        fn engage(
            &self,
            zone: EndEffectorZone,
            hold_ms: Option<u32>,
        ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push(format!("engage:{zone:?}:{hold_ms:?}"));
                let mask = zone_mask(zone);
                self.state_tx.send_modify(|s| {
                    s.actuating_mask |= mask;
                    s.venting_mask &= !mask;
                    s.vacuum = s.actuating_mask != 0;
                });
                Ok(())
            })
        }

        fn release(
            &self,
            zone: EndEffectorZone,
            vent_ms: Option<u32>,
        ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push(format!("release:{zone:?}:{vent_ms:?}"));
                if self.fail_next_release.swap(false, Ordering::AcqRel) {
                    return Err(EndEffectorError::Transport("simulated vent failure".into()));
                }
                let mask = zone_mask(zone);
                self.state_tx.send_modify(|s| {
                    s.actuating_mask &= !mask;
                    s.venting_mask |= mask;
                    s.vacuum = s.actuating_mask != 0;
                });
                Ok(())
            })
        }

        fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
            Box::pin(async move {
                self.calls.lock().unwrap().push("emergency_cut".into());
                self.state_tx.send_modify(|s| {
                    s.vacuum = false;
                    s.actuating_mask = 0;
                    s.venting_mask = 0;
                });
                Ok(())
            })
        }

        fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
            Box::pin(async { Ok(()) })
        }

        fn set_keepalive_enabled(&self, enabled: bool) {
            self.keepalive.store(enabled, Ordering::Release);
        }

        fn shutdown(&self) -> BoxFuture<'_, ()> {
            Box::pin(async {})
        }
    }

    #[tokio::test]
    async fn estop_while_holding_retains_for_30s_then_releases_without_emergency_cut() {
        let mock = MockEndEffector::new(true);
        let cfg = ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 10,
        };
        let rt = ToolIoRuntime::new(mock.clone(), cfg);
        let t0 = Instant::now();
        let estop_view = ArmSafetyView {
            e_stop_latched: true,
            lease_active: true,
            is_torqued: true,
            at_rest: true,
            ..Default::default()
        };

        // At t0: enters BoundedRetention, keeps pumping & keepalive ON, does NOT drop payload
        rt.step_interlock(estop_view, t0).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());
        let obs = rt.observation();
        assert!(obs.retention_active);
        assert!(obs.retention_remaining_s.unwrap() > 25.0);

        // At t0 + 15 s: still retaining
        rt.step_interlock(estop_view, t0 + Duration::from_secs(15)).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());

        // At t0 + 30 s: retention expires -> issues `release` (vent pulse), NEVER followed by emergency_cut
        rt.step_interlock(estop_view, t0 + Duration::from_secs(30)).await;
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
        assert!(!rt.observation().retention_active);
    }

    #[tokio::test]
    async fn explicit_release_overrides_estop_bounded_retention_immediately() {
        let mock = MockEndEffector::new(true);
        let cfg = ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 10,
        };
        let rt = ToolIoRuntime::new(mock.clone(), cfg);
        let t0 = Instant::now();
        let estop_view = ArmSafetyView {
            e_stop_latched: true,
            is_torqued: true,
            at_rest: true,
            ..Default::default()
        };

        rt.step_interlock(estop_view, t0).await;
        assert!(rt.observation().retention_active);

        rt.explicit_release(EndEffectorZone::All, Some(800)).await.unwrap();
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["release:All:Some(800)"]);
        assert!(!rt.observation().retention_active);
    }

    #[tokio::test]
    async fn explicit_vent_survives_following_safety_polls() {
        for view in [
            ArmSafetyView { e_stop_latched: true, ..Default::default() },
            ArmSafetyView { is_fault: true, ..Default::default() },
            ArmSafetyView { in_safe_hold: true, ..Default::default() },
        ] {
            let mock = MockEndEffector::new(true);
            let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
            let t0 = Instant::now();
            rt.step_interlock(view, t0).await;
            rt.explicit_release(EndEffectorZone::All, Some(800)).await.unwrap();
            for ms in [50, 100, 400, 799] {
                rt.step_interlock(view, t0 + Duration::from_millis(ms)).await;
            }
            mock.state_tx.send_modify(|s| s.venting_mask = 0);
            rt.step_interlock(view, t0 + Duration::from_millis(850)).await;
            assert_eq!(mock.calls(), vec!["release:All:Some(800)"], "vent must not be cut by safety polls");
        }
    }

    #[tokio::test]
    async fn estop_while_idle_issues_immediate_emergency_cut_once() {
        let mock = MockEndEffector::new(false);
        let rt = ToolIoRuntime::new(mock.clone(), ToolIoSafetyConfig::default());
        let t0 = Instant::now();
        let estop_view = ArmSafetyView {
            e_stop_latched: true,
            at_rest: true,
            ..Default::default()
        };

        rt.step_interlock(estop_view, t0).await;
        rt.step_interlock(estop_view, t0 + Duration::from_millis(50)).await;
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["emergency_cut"]);
    }

    #[tokio::test]
    async fn lease_timeout_retains_during_watchdog_park_then_releases_after_disarm() {
        let mock = MockEndEffector::new(true);
        let cfg = ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 10,
        };
        let rt = ToolIoRuntime::new(mock.clone(), cfg);
        let t0 = Instant::now();

        // Lease expired, arm still torqued and executing watchdog_park back to rest pose:
        let parking_view = ArmSafetyView {
            is_torqued: true,
            at_rest: true,
            ..Default::default()
        };
        rt.step_interlock(parking_view, t0).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());
        assert!(rt.observation().retention_active);

        // Arm reaches rest pose and disarms (`is_torqued = false`) -> breaks vacuum via `release`!
        let disarmed_view = ArmSafetyView {
            at_rest: true,
            ..Default::default()
        };
        rt.step_interlock(disarmed_view, t0 + Duration::from_secs(3)).await;
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
        assert!(!rt.observation().retention_active);
    }

    #[tokio::test]
    async fn unload_disarm_falling_edge_with_active_lease_releases_vacuum_while_disarmed_bench_test_stays_on() {
        let mock = MockEndEffector::new(true);
        let cfg = ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 10,
        };
        let rt = ToolIoRuntime::new(mock.clone(), cfg);
        let t0 = Instant::now();

        // 1. Bench testing while arm was NEVER torqued (prev_torqued=false, is_torqued=false):
        // suction stays on and keepalive stays active.
        let disarmed_leased = ArmSafetyView {
            lease_active: true,
            at_rest: true,
            ..Default::default()
        };
        rt.step_interlock(disarmed_leased, t0).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());

        // 2. Arm is torqued while holding workpiece with browser tab open (lease_active=true).
        let torqued_leased = ArmSafetyView {
            lease_active: true,
            is_torqued: true,
            at_rest: true,
            ..Default::default()
        };
        rt.step_interlock(torqued_leased, t0 + Duration::from_millis(50)).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());

        // 3. Operator clicks Unload/Park while keeping browser open -> torque drops (true -> false):
        // interlock automatically breaks vacuum via release!
        rt.step_interlock(disarmed_leased, t0 + Duration::from_secs(2)).await;
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    }

    fn view(lease_active: bool, is_torqued: bool, at_rest: bool) -> ArmSafetyView {
        ArmSafetyView {
            e_stop_latched: false,
            is_fault: false,
            in_safe_hold: false,
            lease_active,
            lease_generation: u64::from(lease_active),
            epoch: 0,
            is_torqued,
            at_rest,
        }
    }

    fn test_cfg() -> ToolIoSafetyConfig {
        ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 10,
        }
    }

    #[tokio::test]
    async fn protective_torque_off_away_from_rest_retains_then_vents_after_bounded_window() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();

        rt.step_interlock(view(true, true, false), t0).await;
        // Protective disable mid-air without a latched Fault: must NOT vent immediately.
        rt.step_interlock(view(true, false, false), t0 + Duration::from_millis(50)).await;
        assert!(mock.calls().is_empty());
        assert!(mock.keepalive());
        assert!(rt.observation().retention_active);

        // Lease still active: retention must survive later ticks.
        rt.step_interlock(view(true, false, false), t0 + Duration::from_secs(10)).await;
        assert!(mock.calls().is_empty());
        assert!(rt.observation().retention_active);

        rt.step_interlock(view(true, false, false), t0 + Duration::from_secs(31)).await;
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
        assert!(!rt.observation().retention_active);
    }

    #[tokio::test]
    async fn disarmed_off_rest_hold_vents_once_arm_reaches_rest() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        rt.step_interlock(view(true, true, false), t0).await;
        rt.step_interlock(view(true, false, false), t0 + Duration::from_millis(50)).await;
        assert!(mock.calls().is_empty());
        rt.step_interlock(view(true, false, true), t0 + Duration::from_secs(2)).await;
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    }

    #[tokio::test]
    async fn lease_free_release_refused_while_watchdog_park_still_torqued() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        let parking = view(false, true, false);
        rt.step_interlock(parking, t0).await;
        assert!(rt.observation().retention_active, "ParkRetention active");
        assert!(!rt.allow_lease_free_release(parking));
        // Leased normal operation also refused.
        assert!(!rt.allow_lease_free_release(view(true, true, false)));
        // E-Stop / Fault always allowed.
        let estop = ArmSafetyView { e_stop_latched: true, ..parking };
        assert!(rt.allow_lease_free_release(estop));
        // No lease and disarmed: allowed.
        assert!(rt.allow_lease_free_release(view(false, false, true)));
    }

    #[tokio::test]
    async fn lease_free_release_allowed_during_disarmed_off_rest_retention() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        rt.step_interlock(view(true, true, false), t0).await;
        let disarmed = view(true, false, false);
        rt.step_interlock(disarmed, t0 + Duration::from_millis(50)).await;
        assert!(rt.allow_lease_free_release(disarmed));
    }

    #[tokio::test]
    async fn safe_hold_enters_bounded_retention_and_allows_lease_free_release() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        let safe_hold = ArmSafetyView {
            in_safe_hold: true,
            is_torqued: true,
            ..Default::default()
        };

        // Entering SAFE-HOLD while holding a payload retains vacuum instead of dropping it,
        // while allowing operators to vent via the lease-free escape hatch.
        rt.step_interlock(safe_hold, t0).await;
        assert!(mock.keepalive());
        assert!(mock.calls().is_empty());
        assert!(rt.observation().retention_active);
        assert!(rt.allow_lease_free_release(safe_hold));

        // Retention expires cleanly with a vent pulse.
        rt.step_interlock(safe_hold, t0 + Duration::from_secs(30)).await;
        assert!(!mock.keepalive());
        assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    }

    #[tokio::test]
    async fn single_zone_escape_release_preserves_other_zone_keepalive_and_never_cuts_both_on_failure() {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        let estop = ArmSafetyView {
            e_stop_latched: true,
            is_torqued: true,
            ..Default::default()
        };

        // Enter E-Stop bounded retention while both zones (1 & 2) are holding.
        rt.step_interlock(estop, t0).await;
        assert!(rt.observation().retention_active);
        assert!(mock.keepalive());

        // 1. Failed single-zone vent of Zone 1 MUST NOT trigger a both-zone emergency_cut,
        //    and MUST keep keepalive + retention active for Zone 2.
        mock.fail_next_release.store(true, Ordering::Release);
        let err = rt.explicit_release(EndEffectorZone::Zone(1), Some(800)).await;
        assert!(err.is_err(), "failed single-zone release must return error");
        assert_eq!(
            mock.calls(),
            vec!["release:Zone(1):Some(800)"],
            "failed vent of Zone 1 must NOT trigger emergency_cut"
        );
        assert!(mock.keepalive(), "keepalive must stay enabled after failed Zone 1 vent");
        assert!(rt.observation().retention_active, "retention must stay active after failed Zone 1 vent");

        // 2. Successful single-zone vent of Zone 1 while Zone 2 still holds:
        //    Zone 2 MUST keep keepalive and remain in retention across subsequent safety polls.
        rt.explicit_release(EndEffectorZone::Zone(1), Some(800)).await.unwrap();
        assert!(mock.keepalive(), "Zone 2 must keep keepalive after Zone 1 explicit release");
        assert!(rt.observation().retention_active, "retention must stay active for Zone 2");

        rt.step_interlock(estop, t0 + Duration::from_secs(5)).await;
        assert!(mock.keepalive(), "Zone 2 keepalive must survive safety polls");
        assert!(rt.observation().retention_active);

        // 3. When retention expires at 30 s, only remaining Zone 2 is vented, then keepalive stops.
        rt.step_interlock(estop, t0 + Duration::from_secs(30)).await;
        assert!(!mock.keepalive(), "keepalive must stop once last holding zone expires");
        assert!(!rt.observation().retention_active);
        assert_eq!(
            mock.calls(),
            vec![
                "release:Zone(1):Some(800)",
                "release:Zone(1):Some(800)",
                "release:Zone(2):Some(10)",
            ]
        );
    }
}
