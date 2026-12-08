//! External tool I/O step support (`Step::ToolIo`) for `sequences`.
//!
//! Separated from `src/sequences.rs` to keep the core sequence planner concise and below
//! source-line limits.

use serde::{Deserialize, Serialize};

use crate::macro_action::{MacroCtx, Stop};
use crate::supervisor::ArmSupervisor;

use super::{fail, PinnedStep};

/// External tool I/O action inside a sequence step (e.g. Electronic-Sucker vacuum engage/release).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolIoAction {
    Engage,
    Release,
    EmergencyCut,
}

/// Target zone for a `Step::ToolIo` step (`"all"`, `"1"`, `"2"`, or integer `1` / `2`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ToolIoZoneSpec {
    #[default]
    All,
    Zone1,
    Zone2,
}

impl ToolIoZoneSpec {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::All => "all",
            Self::Zone1 => "1",
            Self::Zone2 => "2",
        }
    }

    pub const fn into_ee_zone(self) -> crate::tool_io::EndEffectorZone {
        match self {
            Self::All => crate::tool_io::EndEffectorZone::All,
            Self::Zone1 => crate::tool_io::EndEffectorZone::Zone(1),
            Self::Zone2 => crate::tool_io::EndEffectorZone::Zone(2),
        }
    }
}

impl Serialize for ToolIoZoneSpec {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(self.as_str())
    }
}

impl<'de> Deserialize<'de> for ToolIoZoneSpec {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct ZoneVisitor;
        impl serde::de::Visitor<'_> for ZoneVisitor {
            type Value = ToolIoZoneSpec;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("'all', '1', '2', 1, or 2")
            }
            fn visit_str<E: serde::de::Error>(self, v: &str) -> Result<Self::Value, E> {
                match v.trim().to_ascii_lowercase().as_str() {
                    "" | "all" => Ok(ToolIoZoneSpec::All),
                    "1" => Ok(ToolIoZoneSpec::Zone1),
                    "2" => Ok(ToolIoZoneSpec::Zone2),
                    _ => Err(E::invalid_value(serde::de::Unexpected::Str(v), &self)),
                }
            }
            fn visit_u64<E: serde::de::Error>(self, v: u64) -> Result<Self::Value, E> {
                match v {
                    1 => Ok(ToolIoZoneSpec::Zone1),
                    2 => Ok(ToolIoZoneSpec::Zone2),
                    _ => Err(E::invalid_value(serde::de::Unexpected::Unsigned(v), &self)),
                }
            }
        }
        deserializer.deserialize_any(ZoneVisitor)
    }
}

pub const MAX_TOOL_IO_HOLD_MS: u32 = 60_000;
pub const MAX_TOOL_IO_VENT_MS: u32 = 60_000;

/// Shared validation for `Step::ToolIo` across legacy (`check_steps`) and executor
/// (`check_sequence_steps_published`) save paths.
pub fn validate_tool_io_step(
    active_tool_kind: &str,
    action: ToolIoAction,
    zone: ToolIoZoneSpec,
    hold_ms: Option<u32>,
    vent_ms: Option<u32>,
) -> Result<(), String> {
    if active_tool_kind != "suction" {
        return Err(format!(
            "tool_io step requires an active suction tool (active kind='{active_tool_kind}')"
        ));
    }
    match action {
        ToolIoAction::Engage => {
            if vent_ms.is_some() {
                return Err("vent_ms is only valid for release".into());
            }
            if let Some(ms) = hold_ms {
                if ms > MAX_TOOL_IO_HOLD_MS {
                    return Err(format!("hold_ms must be <= {MAX_TOOL_IO_HOLD_MS}"));
                }
            }
        }
        ToolIoAction::Release => {
            if hold_ms.is_some() {
                return Err("hold_ms is only valid for engage".into());
            }
            if let Some(ms) = vent_ms {
                if ms == 0 || ms > MAX_TOOL_IO_VENT_MS {
                    return Err(format!("vent_ms must be in [1, {MAX_TOOL_IO_VENT_MS}]"));
                }
            }
        }
        ToolIoAction::EmergencyCut => {
            if hold_ms.is_some() || vent_ms.is_some() {
                return Err("emergency_cut does not accept hold_ms or vent_ms".into());
            }
            if zone != ToolIoZoneSpec::All {
                return Err("emergency_cut only supports zone 'all'".into());
            }
        }
    }
    Ok(())
}

/// Conservative duration estimate used to bound `SEQUENCE_TIMEOUT`.
pub(super) fn step_duration_s(action: ToolIoAction, vent_ms: Option<u32>) -> f64 {
    match action {
        ToolIoAction::Engage | ToolIoAction::EmergencyCut => 1.0,
        ToolIoAction::Release => {
            1.0 + f64::from(vent_ms.unwrap_or(crate::tool_io::DEFAULT_VENT_MS)) / 1000.0
        }
    }
}

/// Fail closed at admission before starting an action or moving the arm when a sequence contains
/// `Step::ToolIo` and external tool I/O is not attached / disabled in this release.
pub(super) fn check_attached_for_run(
    sup: &ArmSupervisor,
    steps: &[(usize, PinnedStep)],
) -> Result<(), crate::supervisor::ArmError> {
    if sup.tool_io().is_none() {
        if let Some((idx, _)) = steps
            .iter()
            .find(|(_, s)| matches!(s, PinnedStep::ToolIo { .. }))
        {
            return Err(crate::supervisor::ArmError::detailed(
                400,
                "UNSUPPORTED",
                format!(
                    "step {idx}: external tool I/O is unavailable (disabled in this release or not attached)"
                ),
                serde_json::json!({"step": idx}),
            ));
        }
    }
    Ok(())
}

/// Fail closed before step 0 if the plan uses `Step::ToolIo` and the adapter is unattached or not ready.
pub(super) fn check_ready_for_run(
    sup: &ArmSupervisor,
    steps: &[(usize, PinnedStep)],
) -> Option<(usize, Stop)> {
    let (first_io_idx, _) = steps
        .iter()
        .find(|(_, s)| matches!(s, PinnedStep::ToolIo { .. }))?;
    let ready = sup
        .tool_io()
        .is_some_and(|rt| rt.handle().state().link == crate::tool_io::EndEffectorLinkState::Ready);
    if ready {
        None
    } else {
        Some((
            *first_io_idx,
            fail(
                "TOOL_IO_NOT_READY",
                "External suction controller is not attached or not ready",
            ),
        ))
    }
}

/// Execute one `PinnedStep::ToolIo` step off-RT, waiting the full `vent_ms` on `Release`.
pub(super) async fn execute_step(
    ctx: &MacroCtx,
    action: ToolIoAction,
    zone: ToolIoZoneSpec,
    hold_ms: Option<u32>,
    vent_ms: Option<u32>,
) -> Result<(), Stop> {
    let rt = ctx.sup.tool_io().ok_or_else(|| {
        fail(
            "TOOL_IO_NOT_READY",
            "External suction controller is not attached",
        )
    })?;
    let map_err = |e: crate::tool_io::EndEffectorError| {
        let (_, code, msg) = crate::api::ws::tool_io::map_ee_error(e);
        fail(code, msg)
    };
    match action {
        ToolIoAction::Engage => {
            if rt.handle().state().link != crate::tool_io::EndEffectorLinkState::Ready {
                return Err(fail(
                    "TOOL_IO_NOT_READY",
                    "External suction controller is not ready",
                ));
            }
            rt.engage(zone.into_ee_zone(), hold_ms)
                .await
                .map_err(map_err)?;
            ctx.check().await
        }
        ToolIoAction::Release => {
            let ms = vent_ms.unwrap_or_else(|| rt.config().vent_ms).max(1);
            rt.release_zone_and_wait_vent(zone.into_ee_zone(), ms)
                .await
                .map_err(map_err)?;
            ctx.check().await
        }
        ToolIoAction::EmergencyCut => {
            rt.emergency_cut().await.map_err(map_err)?;
            ctx.check().await
        }
    }
}

/// Clean up held vacuum when a sequence that engaged suction aborts or cancels:
/// vents on normal cancellation, or defers to `BoundedRetention` on E-Stop/Fault/SAFE-HOLD.
pub(super) async fn cleanup_after_error(ctx: &MacroCtx) {
    if let Some(rt) = ctx.sup.tool_io() {
        if rt.handle().state().is_holding_output() {
            rt.cleanup_after_failure(&ctx.sup, rt.config().vent_ms)
                .await;
        }
    }
}
