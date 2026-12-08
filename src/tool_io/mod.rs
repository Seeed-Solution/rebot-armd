//! Deep-module end-effector I/O abstraction for non-joint tools (vacuum suction, screwdrivers,
//! external serial/network effectors).
//!
//! Upper layers (`ArmSupervisor`, REST/WS API, `grasp`, `place`, cockpit) interact only with
//! semantic operations (`engage`, `release`, `emergency_cut`, `takeover`) and a uniform
//! [`EndEffectorIoState`] aligned with `ToolManifest.io` (`vacuum`, `vacuum_engaged`), while each
//! transport adapter encapsulates vendor wire protocol, framing limits, role handshakes,
//! watchdog keepalive, and reconnect policy.

pub mod electronic_sucker;
pub mod safety;
pub mod sim_io;

use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use thiserror::Error;
use tokio::sync::watch;

pub use electronic_sucker::{ElectronicSuckerConfig, ElectronicSuckerWsAdapter};
pub use safety::{
    ArmSafetyView, ToolIoAdmission, ToolIoCommandError, ToolIoRuntime, ToolIoSafetyConfig,
    DEFAULT_ESTOP_RETENTION, DEFAULT_PARK_RETENTION_MAX,
};
pub use sim_io::{SimIoAdapter, SimIoConfig};

/// Boxed `Send` future matching the style used by `grasp::DetectionSource`.
pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// Target actuation zone on a multi-zone end-effector (e.g. dual vacuum cups).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EndEffectorZone {
    /// Actuate all zones together (default for dual suction to maximize holding force).
    #[default]
    All,
    /// Actuate a single 1-based zone index (`1..=2` on Electronic-Sucker).
    Zone(u8),
}

impl EndEffectorZone {
    /// Parse a zone specification from CLI/API strings (`"all"`, `"1"`, `"2"`).
    pub fn parse_str(raw: &str) -> Result<Self, EndEffectorError> {
        let s = raw.trim().to_ascii_lowercase();
        if s.is_empty() || s == "all" {
            return Ok(Self::All);
        }
        let n: u8 = s
            .parse()
            .map_err(|_| EndEffectorError::InvalidZone(format!("invalid zone '{raw}'")))?;
        if n == 0 {
            return Err(EndEffectorError::InvalidZone("zone index must be >= 1".into()));
        }
        Ok(Self::Zone(n))
    }
}

/// High-level link/control authority state of an external end-effector.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EndEffectorLinkState {
    /// Not connected to the hardware controller.
    #[default]
    Disconnected,
    /// Establishing transport or completing initial role/state handshake.
    Connecting,
    /// Connected and holding exclusive control authority.
    Ready,
    /// Control slot was busy on connect (e.g. own 14 s TCP keepalive zombie slot or another
    /// client); adapter retries slowly WITHOUT `force=1` and self-heals once the slot clears.
    ControlBusy,
    /// Control authority was actively preempted mid-session by another client;
    /// background reconnect will NOT automatically force-steal control back until `takeover()`.
    Preempted,
}

/// Uniform observable state published to telemetry, observation, and future recording hooks.
///
/// `vacuum` and `vacuum_engaged` align directly with `ToolManifest.io` channel semantics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EndEffectorIoState {
    pub kind: String,
    pub link: EndEffectorLinkState,
    /// Commanded/active suction output (true when any pump zone is active).
    /// Note: without a vacuum sensor this is open-loop output state, not physical grasp proof.
    pub vacuum: bool,
    /// Physical grasp confirmation from a vacuum/pressure sensor when present (`None` when
    /// no sensor is installed — never fabricated from open-loop pump output).
    pub vacuum_engaged: Option<bool>,
    /// Bitmask of zones actively engaging (bit 0 = Zone 1, bit 1 = Zone 2).
    pub actuating_mask: u32,
    /// Bitmask of zones actively venting/releasing (bit 0 = Zone 1, bit 1 = Zone 2).
    pub venting_mask: u32,
    /// Bitmask of zones with verified physical engagement (0 when open-loop / no sensor).
    pub engaged_mask: u32,
    /// True when the daemon is holding retention under `ActiveToolSafeOutput::BoundedRetention`.
    pub retention_active: bool,
    /// Last transport, protocol, or authority error observed by the adapter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
    /// Adapter-specific diagnostic payload (`device_id`, `fw`, `board`, `sensor`, `net`, etc.).
    #[serde(default, skip_serializing_if = "serde_json::Value::is_null")]
    pub vendor_diag: serde_json::Value,
}

impl EndEffectorIoState {
    pub fn disconnected(kind: impl Into<String>) -> Self {
        Self {
            kind: kind.into(),
            link: EndEffectorLinkState::Disconnected,
            vacuum: false,
            vacuum_engaged: None,
            actuating_mask: 0,
            venting_mask: 0,
            engaged_mask: 0,
            retention_active: false,
            last_error: None,
            vendor_diag: serde_json::Value::Null,
        }
    }

    /// True when the effector is driving (or was last commanded to drive before a link drop)
    /// an active holding output (e.g. vacuum pump on).
    #[inline]
    pub fn is_holding_output(&self) -> bool {
        self.actuating_mask != 0 || self.vacuum
    }
}

/// Errors returned by [`EndEffectorIo`] operations.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum EndEffectorError {
    #[error("end-effector is not ready (disconnected or handshaking)")]
    NotReady,
    #[error("end-effector control was preempted by another controller; call takeover to reclaim")]
    Preempted,
    #[error("end-effector control channel is busy (held by another controller)")]
    ControlBusy,
    #[error("end-effector rejected write on read-only channel")]
    ReadonlyRole,
    #[error("invalid end-effector zone: {0}")]
    InvalidZone(String),
    #[error("end-effector protocol error: {0}")]
    Protocol(String),
    #[error("end-effector command timed out")]
    Timeout,
    #[error("end-effector transport error: {0}")]
    Transport(String),
    #[error("end-effector backend shut down")]
    Closed,
}

/// Deep-module trait implemented by external end-effector adapters.
///
/// All methods are off-RT async/non-blocking and MUST NEVER be called from `armd-control`.
pub trait EndEffectorIo: Send + Sync {
    /// Tool kind handled by this adapter (e.g. `"suction"`).
    fn kind(&self) -> &'static str;

    /// Subscribe to lossless state updates from the adapter.
    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState>;

    /// Snapshot of the latest observed state.
    fn state(&self) -> EndEffectorIoState {
        self.state_watch().borrow().clone()
    }

    /// Engage the effector (e.g. close vent valve and start vacuum pump).
    ///
    /// `hold_ms`:
    /// - `Some(0)`: hold continuously until [`Self::release`] or [`Self::emergency_cut`];
    /// - `Some(n)` (`n > 0`): timed actuation for `n` ms;
    /// - `None`: use adapter/firmware default.
    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>>;

    /// Actively release the workpiece (e.g. stop pump and pulse vent valve to break vacuum).
    ///
    /// Resolves as soon as the controller acknowledges the command (~2 ms on Electronic-Sucker);
    /// physical venting continues asynchronously for `vent_ms` and the firmware automatically
    /// closes the vent valve when the pulse completes. Callers that must wait for physical
    /// vacuum release before retreating or powering off SHOULD use [`release_and_wait_vent`]
    /// and MUST NOT follow a successful `release` with [`Self::emergency_cut`] (which would
    /// shut the vent valve early and abort vacuum break).
    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>>;

    /// Immediately de-energize actuators (e.g. pump off, valve closed).
    ///
    /// Adapters SHOULD fall back to an out-of-band emergency transport (such as HTTP
    /// `POST /api/v1/stop`) if the primary control channel is unavailable.
    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>>;

    /// Explicitly reclaim exclusive control authority after [`EndEffectorLinkState::Preempted`].
    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>>;

    /// Enable or disable background watchdog keepalive (`ping`) while holding.
    ///
    /// Upper-layer safety interlocks (Stage 2) use this to maintain `BoundedRetention` during
    /// `watchdog_park` or E-stop retention windows, and to stop feeding the firmware watchdog
    /// once the retention window expires.
    fn set_keepalive_enabled(&self, enabled: bool);

    /// Cleanly stop the background task and close transport connections.
    fn shutdown(&self) -> BoxFuture<'_, ()>;
}

/// Default physical vent pulse duration (ms) when releasing vacuum.
pub const DEFAULT_VENT_MS: u32 = 800;

/// Shared handle to an active external end-effector adapter.
pub type EndEffectorHandle = Arc<dyn EndEffectorIo>;

/// Send `release(zone, Some(vent_ms))` and wait for the physical vent pulse duration to complete.
///
/// Never follows a successful `release` with `emergency_cut` (which would close the vent valve
/// prematurely and leave residual vacuum).
pub async fn release_and_wait_vent(
    ee: &dyn EndEffectorIo,
    zone: EndEffectorZone,
    vent_ms: u32,
) -> Result<(), EndEffectorError> {
    let clamped_ms = vent_ms.max(1);
    ee.release(zone, Some(clamped_ms)).await?;
    tokio::time::sleep(std::time::Duration::from_millis(u64::from(clamped_ms))).await;
    Ok(())
}
