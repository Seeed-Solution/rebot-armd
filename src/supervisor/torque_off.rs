//! Torque-off while stopped (E-stop or Fault) decision logic (Rule A′).
//!
//! Single authoritative check shared by both owners (legacy and RT executor) and
//! every torque-disable entry point (WS `/api/v1/torque`, `/api/v1/arm`,
//! SDK-facing commands, RT `TransitionOp::TorqueOff` / `ImmediateOp::TorqueOff`,
//! and the cockpit):
//! - Hardware (`driver.is_some()`) requires a calibrated `resting_pose` profile policy.
//! - Allowed only when arm-joint feedback (excluding the gripper) is fresh (`<= feedback_max_age`,
//!   capped at 100 ms) and satisfies the canonical `resting_pose` envelope (per-joint
//!   `position_tolerances`, aggregate `max_total_deviation`, per-joint `max_velocity`,
//!   `support_torque_limits` / `support_load_limits`, capability fail-closed, and K=3 causal
//!   driver gate).
//! - Refused otherwise with `TORQUE_OFF_WOULD_DROP`. There is NO override.
//! - Zero heap allocations on the decision itself (on CAN/non-load-limit profiles) so the RT
//!   control thread can call it directly on both allowed and refused paths.

use std::time::Duration;

use super::SupervisorInner;
use crate::driver::{DriverCapabilities, RestEnvelopeViolation, RestPoseEnvelope};
use crate::model::JointState;
use crate::safety::SafetyError;

/// Maximum feedback age accepted for proving the arm is at the rest pose while stopped.
pub const STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE: Duration =
    crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE;

/// Zero-allocation refusal reason from [`SupervisorInner::may_disable_torque_while_stopped`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StoppedTorqueOffRefusal {
    /// Hardware profile has no calibrated `resting_pose` policy configured.
    NoRestingPoseConfigured,
    /// Arm-joint feedback is missing, numerically invalid, or older than 100 ms (counts as not at rest).
    StaleOrMissingFeedback,
    /// First arm joint (excluding the gripper) outside its `resting_pose.position_tolerances` limit.
    JointOutsideRest {
        joint_index: usize,
        position: f32,
        rest: f32,
        tolerance: f32,
    },
    /// Sum of arm-joint deviations exceeded `resting_pose.max_total_deviation`.
    TotalDeviationExceeded {
        total: f32,
        max_total: f32,
    },
    /// An arm joint exceeded its `resting_pose` stationary velocity limit.
    JointMoving {
        joint_index: usize,
        velocity: f32,
        max_velocity: f32,
    },
    /// An arm joint exceeded its `resting_pose.support_torque_limits` ceiling.
    SupportTorqueExceeded {
        joint_index: usize,
        torque: f32,
        max_torque: f32,
    },
    /// An arm joint exceeded its `resting_pose.support_load_limits` ceiling.
    SupportLoadExceeded {
        joint_index: usize,
        load: f32,
        max_load: f32,
    },
    /// Driver lacks a telemetry capability required by `resting_pose` (fail closed).
    MissingFeedbackCapability(&'static str),
}

impl StoppedTorqueOffRefusal {
    pub const fn from_envelope_violation(v: RestEnvelopeViolation) -> Self {
        match v {
            RestEnvelopeViolation::NoRestingPoseConfigured => Self::NoRestingPoseConfigured,
            RestEnvelopeViolation::InvalidOrMissingFeedback => Self::StaleOrMissingFeedback,
            RestEnvelopeViolation::MissingVelocityFeedback => {
                Self::MissingFeedbackCapability("velocity_feedback")
            }
            RestEnvelopeViolation::MissingTorqueFeedback => {
                Self::MissingFeedbackCapability("torque_feedback")
            }
            RestEnvelopeViolation::MissingLoadFeedback => {
                Self::MissingFeedbackCapability("load_feedback")
            }
            RestEnvelopeViolation::JointOutsideTolerance {
                joint,
                position,
                rest,
                tolerance,
            } => Self::JointOutsideRest {
                joint_index: joint,
                position,
                rest,
                tolerance,
            },
            RestEnvelopeViolation::TotalDeviationExceeded { total, max_total } => {
                Self::TotalDeviationExceeded { total, max_total }
            }
            RestEnvelopeViolation::JointMoving {
                joint,
                velocity,
                max_velocity,
            } => Self::JointMoving {
                joint_index: joint,
                velocity,
                max_velocity,
            },
            RestEnvelopeViolation::SupportTorqueExceeded {
                joint,
                torque,
                max_torque,
            } => Self::SupportTorqueExceeded {
                joint_index: joint,
                torque,
                max_torque,
            },
            RestEnvelopeViolation::SupportLoadExceeded {
                joint,
                load,
                max_load,
            } => Self::SupportLoadExceeded {
                joint_index: joint,
                load,
                max_load,
            },
        }
    }

    /// Machine-readable refusal sub-reason for localized client formatting.
    pub const fn reason_code(self) -> &'static str {
        match self {
            Self::NoRestingPoseConfigured => "no_resting_pose",
            Self::StaleOrMissingFeedback => "stale_feedback",
            Self::JointOutsideRest { .. } => "outside_rest_pose",
            Self::TotalDeviationExceeded { .. } => "total_deviation_exceeded",
            Self::JointMoving { .. } => "joint_moving",
            Self::SupportTorqueExceeded { .. } => "support_torque_exceeded",
            Self::SupportLoadExceeded { .. } => "support_load_exceeded",
            Self::MissingFeedbackCapability(_) => "missing_feedback_capability",
        }
    }

    /// Zero-allocation conversion into [`crate::safety::ClearFaultError::TorqueOffWouldDrop`]
    /// for RT executor clear paths whose hardware reset transmits torque-off.
    pub const fn into_clear_fault_error(self) -> crate::safety::ClearFaultError {
        let reason = self.reason_code();
        match self {
            Self::NoRestingPoseConfigured
            | Self::StaleOrMissingFeedback
            | Self::TotalDeviationExceeded { .. }
            | Self::MissingFeedbackCapability(_) => {
                crate::safety::ClearFaultError::TorqueOffWouldDrop {
                    joint_index: None,
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                }
            }
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => crate::safety::ClearFaultError::TorqueOffWouldDrop {
                joint_index: Some(joint_index),
                position: Some(position),
                rest: Some(rest),
                tolerance: Some(tolerance),
                reason,
            },
            Self::JointMoving { joint_index, .. }
            | Self::SupportTorqueExceeded { joint_index, .. }
            | Self::SupportLoadExceeded { joint_index, .. } => {
                crate::safety::ClearFaultError::TorqueOffWouldDrop {
                    joint_index: Some(joint_index),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                }
            }
        }
    }

    /// Convert into the protocol-facing [`SafetyError::TorqueOffWouldDrop`] naming the first
    /// offending joint or envelope violation and warning that the arm would drop.
    pub fn into_safety_error(self, joint_names: &[String]) -> SafetyError {
        let reason = Some(self.reason_code().to_string());
        let name_of = |idx: usize| {
            joint_names
                .get(idx)
                .cloned()
                .unwrap_or_else(|| format!("J{}", idx + 1))
        };
        match self {
            Self::NoRestingPoseConfigured => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: "Torque stays on: profile has no calibrated resting_pose configured; the arm would drop. Clear the fault and park, or cut power.".into(),
            },
            Self::StaleOrMissingFeedback => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: "Torque stays on: feedback is missing or older than 100 ms, so the rest pose cannot be verified; the arm would drop. Wait for fresh feedback, clear the fault and park, or cut power.".into(),
            },
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => {
                let joint = name_of(joint_index);
                let deviation = (position - rest).abs();
                let message = format!(
                    "Torque stays on: {joint} is {deviation:.3} rad from the resting pose (limit {tolerance:.3} rad; at {position:.3} rad, rest {rest:.3} rad); the arm would drop. Clear the fault and park, or cut power."
                );
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint),
                    position: Some(position),
                    rest: Some(rest),
                    tolerance: Some(tolerance),
                    reason,
                    message,
                }
            }
            Self::TotalDeviationExceeded { total, max_total } => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: format!(
                    "Torque stays on: total arm deviation {total:.3} rad exceeds resting_pose max_total_deviation {max_total:.3} rad; the arm would drop. Clear the fault and park, or cut power."
                ),
            },
            Self::JointMoving {
                joint_index,
                velocity,
                max_velocity,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} velocity {velocity:.4} rad/s exceeds resting_pose limit {max_velocity:.4} rad/s; the arm would drop. Wait until stationary, clear the fault and park, or cut power."
                    ),
                }
            }
            Self::SupportTorqueExceeded {
                joint_index,
                torque,
                max_torque,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} support torque {torque:.3} N·m exceeds resting_pose limit {max_torque:.3} N·m; the arm would drop. Clear the fault and park, or cut power."
                    ),
                }
            }
            Self::SupportLoadExceeded {
                joint_index,
                load,
                max_load,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} support load {load:.3} exceeds resting_pose limit {max_load:.3}; the arm would drop. Clear the fault and park, or cut power."
                    ),
                }
            }
            Self::MissingFeedbackCapability(cap) => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: format!(
                    "Torque stays on: driver lacks required resting_pose telemetry capability ({cap}); the arm would drop. Clear the fault and park, or cut power."
                ),
            },
        }
    }

    /// Short zero-allocation refusal text naming one vetoing axis, one quantity, and its limit.
    pub fn write_short_message<W: core::fmt::Write>(self, joint_names: &[String], out: &mut W) {
        self.write_short_message_with_name_cap(joint_names, usize::MAX, out);
    }

    fn write_short_message_with_name_cap<W: core::fmt::Write>(
        self,
        joint_names: &[String],
        max_name_len: usize,
        out: &mut W,
    ) {
        let write_axis = |idx: usize, w: &mut W| {
            if let Some(name) = joint_names
                .get(idx)
                .filter(|s| !s.is_empty() && s.len() <= max_name_len)
            {
                let _ = w.write_str(name);
            } else {
                let _ = write!(w, "J{}", idx + 1);
            }
        };
        match self {
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => {
                write_axis(joint_index, out);
                let err = (position - rest).abs();
                let _ = write!(out, " position error {err:.3} rad > {tolerance:.3} rad");
            }
            Self::JointMoving {
                joint_index,
                velocity,
                max_velocity,
            } => {
                write_axis(joint_index, out);
                let v = velocity.abs();
                let _ = write!(out, " velocity {v:.3} rad/s > {max_velocity:.3} rad/s");
            }
            Self::SupportLoadExceeded {
                joint_index,
                load,
                max_load,
            } => {
                write_axis(joint_index, out);
                let l = load.abs();
                let _ = write!(out, " load {l:.3} > {max_load:.3}");
            }
            Self::SupportTorqueExceeded {
                joint_index,
                torque,
                max_torque,
            } => {
                write_axis(joint_index, out);
                let t = torque.abs();
                let _ = write!(out, " torque {t:.3} Nm > {max_torque:.3} Nm");
            }
            Self::TotalDeviationExceeded { total, max_total } => {
                let _ = write!(out, "arm total deviation {total:.3} rad > {max_total:.3} rad");
            }
            Self::NoRestingPoseConfigured => {
                let _ = out.write_str("missing resting_pose envelope");
            }
            Self::StaleOrMissingFeedback => {
                let _ = out.write_str("rest feedback stale or missing");
            }
            Self::MissingFeedbackCapability(cap) => {
                let _ = write!(out, "missing {cap} for resting_pose envelope");
            }
        }
    }

    /// Zero-allocation bounded writer into a preallocated `String` (`action_msg_spares`): never
    /// grows or reallocates past `dst.capacity()`. Formats the numeric suffix first on the stack
    /// so an oversized joint name falls back to `Jn` without truncating the quantity or limit.
    pub fn write_short_message_bounded(self, joint_names: &[String], dst: &mut String) {
        use core::fmt::Write;
        struct BoundedStringWriter<'a>(&'a mut String);
        impl core::fmt::Write for BoundedStringWriter<'_> {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                let rem = self.0.capacity().saturating_sub(self.0.len());
                if rem == 0 {
                    return Ok(());
                }
                let take = if s.len() <= rem {
                    s.len()
                } else {
                    let mut end = rem;
                    while end > 0 && !s.is_char_boundary(end) {
                        end -= 1;
                    }
                    end
                };
                self.0.push_str(&s[..take]);
                Ok(())
            }
        }
        let mut suffix = crate::safety::BoundedText::<128>::empty();
        let axis_idx = match self {
            Self::JointOutsideRest { joint_index, position, rest, tolerance } => {
                let err = (position - rest).abs();
                let _ = write!(&mut suffix, " position error {err:.3} rad > {tolerance:.3} rad");
                Some(joint_index)
            }
            Self::JointMoving { joint_index, velocity, max_velocity } => {
                let v = velocity.abs();
                let _ = write!(&mut suffix, " velocity {v:.3} rad/s > {max_velocity:.3} rad/s");
                Some(joint_index)
            }
            Self::SupportLoadExceeded { joint_index, load, max_load } => {
                let l = load.abs();
                let _ = write!(&mut suffix, " load {l:.3} > {max_load:.3}");
                Some(joint_index)
            }
            Self::SupportTorqueExceeded { joint_index, torque, max_torque } => {
                let t = torque.abs();
                let _ = write!(&mut suffix, " torque {t:.3} Nm > {max_torque:.3} Nm");
                Some(joint_index)
            }
            _ => None,
        };
        let mut w = BoundedStringWriter(dst);
        if let Some(idx) = axis_idx {
            let rem = w.0.capacity().saturating_sub(w.0.len());
            let max_name_len = rem.saturating_sub(suffix.as_str().len());
            if let Some(name) = joint_names
                .get(idx)
                .filter(|s| !s.is_empty() && s.len() <= max_name_len)
            {
                let _ = w.write_str(name);
            } else {
                let _ = write!(&mut w, "J{}", idx + 1);
            }
            let _ = w.write_str(suffix.as_str());
        } else {
            self.write_short_message_with_name_cap(joint_names, usize::MAX, &mut w);
        }
    }

    /// Off-RT wire `ApiError` with a short message (one axis, one number, the limit) and extra
    /// diagnostic context in `details`.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn into_api_error(
        self,
        joint_names: &[String],
        safety_state_hint: Option<&crate::safety::SafetyState>,
    ) -> crate::api::rest::ApiError {
        let name_of = |idx: usize| {
            joint_names
                .get(idx)
                .filter(|s| !s.is_empty())
                .cloned()
                .unwrap_or_else(|| format!("J{}", idx + 1))
        };
        let mut short = String::with_capacity(96);
        self.write_short_message(joint_names, &mut short);
        let message = format!("Torque stays on (would drop): {short}");
        let details = match self {
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => serde_json::json!({
                "reason": self.reason_code(),
                "joint": name_of(joint_index),
                "joint_index": joint_index,
                "deviation": (position - rest).abs(),
                "position": position,
                "rest": rest,
                "tolerance": tolerance,
            }),
            Self::JointMoving {
                joint_index,
                velocity,
                max_velocity,
            } => serde_json::json!({
                "reason": self.reason_code(),
                "joint": name_of(joint_index),
                "joint_index": joint_index,
                "velocity": velocity,
                "max_velocity": max_velocity,
            }),
            Self::SupportLoadExceeded {
                joint_index,
                load,
                max_load,
            } => serde_json::json!({
                "reason": self.reason_code(),
                "joint": name_of(joint_index),
                "joint_index": joint_index,
                "load": load,
                "max_load": max_load,
            }),
            Self::SupportTorqueExceeded {
                joint_index,
                torque,
                max_torque,
            } => serde_json::json!({
                "reason": self.reason_code(),
                "joint": name_of(joint_index),
                "joint_index": joint_index,
                "torque": torque,
                "max_torque": max_torque,
            }),
            Self::TotalDeviationExceeded { total, max_total } => serde_json::json!({
                "reason": self.reason_code(),
                "total": total,
                "max_total": max_total,
            }),
            Self::MissingFeedbackCapability(cap) => serde_json::json!({
                "reason": self.reason_code(),
                "capability": cap,
            }),
            Self::NoRestingPoseConfigured | Self::StaleOrMissingFeedback => serde_json::json!({
                "reason": self.reason_code(),
            }),
        };
        crate::api::rest::ApiError {
            status: axum::http::StatusCode::CONFLICT,
            error: "TORQUE_OFF_WOULD_DROP".to_string(),
            message,
            code: Some("TORQUE_OFF_WOULD_DROP".to_string()),
            safety_state: safety_state_hint.map(|s| format!("{s:?}")),
            details: Some(Box::new(details)),
            workspace_violation: None,
            current_revision: None,
            retry_after_s: None,
        }
    }
}

impl SupervisorInner {
    /// Last zero-allocation refusal recorded by the stopped torque-off decision (cleared on
    /// an allowed stopped disable), available for off-thread reply formatters.
    pub fn last_stopped_torque_off_refusal(&self) -> Option<StoppedTorqueOffRefusal> {
        self.last_stopped_torque_off_refusal
    }

    /// Rest-pose gate check against an already-locked hardware driver enforcing the canonical
    /// `resting_pose` envelope (`RestPoseEnvelope`) and K=3 driver confirmation.
    pub(crate) fn check_stopped_torque_off_with_driver(
        config: &crate::model::ArmConfig,
        drv: &dyn crate::driver::ArmDriver,
    ) -> Result<(), StoppedTorqueOffRefusal> {
        Self::check_stopped_torque_off_with_driver_scratch(config, drv, None, None)
    }

    fn check_stopped_torque_off_with_driver_scratch(
        config: &crate::model::ArmConfig,
        drv: &dyn crate::driver::ArmDriver,
        scratch: Option<&mut Vec<JointState>>,
        loads_scratch: Option<&mut Vec<f32>>,
    ) -> Result<(), StoppedTorqueOffRefusal> {
        let env = RestPoseEnvelope::from_config(config);
        let caps = drv.capabilities();
        env.check_capabilities(caps)
            .map_err(StoppedTorqueOffRefusal::from_envelope_violation)?;
        let arm_joints = env.arm_joint_indices();
        let n = arm_joints.len();
        let mut arm_states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
        let fresh = match scratch {
            Some(buf) => drv.fresh_joint_states_with_scratch(
                arm_joints,
                env.feedback_max_age,
                buf,
                &mut arm_states[..n],
            ),
            None => drv.fresh_joint_states_into(arm_joints, env.feedback_max_age, &mut arm_states[..n]),
        };
        let status = drv.rest_pose_gate_status();
        if status == crate::driver::RestPoseGateStatus::RefusedNonRest {
            if let Some(violation) = drv.rest_pose_gate_violation() {
                return Err(StoppedTorqueOffRefusal::from_envelope_violation(violation));
            }
        }
        if !fresh {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        let mut arm_loads_buf = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let mut owned_loads = Vec::new();
        let arm_loads: Option<&[f32]> = if env.has_support_load_limits {
            let all_loads = loads_scratch.unwrap_or(&mut owned_loads);
            if !drv.joint_loads_into(all_loads) {
                return Err(StoppedTorqueOffRefusal::MissingFeedbackCapability("load_feedback"));
            }
            for (k, &j) in arm_joints.iter().enumerate() {
                let Some(&ld) = all_loads.get(j) else {
                    return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
                };
                arm_loads_buf[k] = ld;
            }
            Some(&arm_loads_buf[..n])
        } else {
            None
        };
        env.check_arm_sample(&arm_states[..n], caps, arm_loads)
            .map_err(StoppedTorqueOffRefusal::from_envelope_violation)?;
        if status != crate::driver::RestPoseGateStatus::Confirmed {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        Ok(())
    }

    /// Non-blocking stopped torque-off evaluation for `armd-control` (M4): zero-lock direct
    /// borrow in `DriverSlot::Exclusive`, non-blocking `try_lock` in `DriverSlot::Legacy`
    /// returning `Err(())` on mutex contention (`DriverTryError::WouldBlock`) instead of blocking.
    pub(crate) fn may_disable_torque_while_stopped_nonblocking(
        &mut self,
    ) -> Result<Result<(), StoppedTorqueOffRefusal>, ()> {
        if let Some(d) = self.driver.as_ref() {
            let mut states_buf = std::mem::take(&mut self.scratch.states);
            let mut loads_buf = std::mem::take(&mut self.scratch.loads);
            let res = d.try_with_ref(|drv| {
                Self::check_stopped_torque_off_with_driver_scratch(
                    &self.config,
                    drv,
                    Some(&mut states_buf),
                    Some(&mut loads_buf),
                )
            });
            self.scratch.states = states_buf;
            self.scratch.loads = loads_buf;
            return match res {
                Ok(r) => Ok(r),
                Err(crate::supervisor_lock::DriverTryError::WouldBlock) => Err(()),
                Err(crate::supervisor_lock::DriverTryError::Poisoned) => {
                    Ok(Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback))
                }
            };
        }
        Ok(self.may_disable_torque_while_stopped_driverless())
    }

    pub fn may_disable_torque_while_stopped(&self) -> Result<(), StoppedTorqueOffRefusal> {
        if let Some(d) = self.driver.as_ref() {
            if self.rt_executor_owned {
                return match d.try_with_ref(|drv| Self::check_stopped_torque_off_with_driver(&self.config, drv)) {
                    Ok(res) => res,
                    Err(_) => Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
                };
            }
            return match d.with_ref(|drv| Self::check_stopped_torque_off_with_driver(&self.config, drv)) {
                Some(res) => res,
                None => Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
            };
        }
        self.may_disable_torque_while_stopped_driverless()
    }

    fn may_disable_torque_while_stopped_driverless(&self) -> Result<(), StoppedTorqueOffRefusal> {
        if self.config.resting_pose.is_some() {
            let env = RestPoseEnvelope::from_config(&self.config);
            let arm_joints = env.arm_joint_indices();
            let n = arm_joints.len();
            if !self.feedback_numeric_valid
                || self.measured_positions.len() < self.config.dof
                || !self
                    .last_can_feedback_instant
                    .is_none_or(|t| t.elapsed() <= env.feedback_max_age)
            {
                return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
            }
            let mut arm_states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
            let mut arm_loads = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
            for (k, &j) in arm_joints.iter().enumerate() {
                arm_states[k] = JointState {
                    position: self.measured_positions[j],
                    velocity: self.measured_velocities.get(j).copied().unwrap_or(0.0),
                    // Driverless synthetic mode has no motor torque/load sensors (matches resting_thermal.rs).
                    torque: 0.0,
                    temperature: self.temperatures.get(j).copied().unwrap_or(25.0),
                };
                arm_loads[k] = 0.0;
            }
            let synthetic_caps = DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: true,
            };
            return env
                .check_arm_sample(&arm_states[..n], synthetic_caps, Some(&arm_loads[..n]))
                .map_err(StoppedTorqueOffRefusal::from_envelope_violation);
        }
        let tol = self.config.rest_pose_tolerance_rad;
        if !tol.is_finite() || tol <= 0.0 {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        let rest = self.config.resting_positions();
        let gripper = self.config.gripper_index();
        let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
        let mut arm_len = 0usize;
        for j in 0..self.config.dof {
            if gripper == Some(j) {
                continue;
            }
            if arm_len < arm_joints.len() {
                arm_joints[arm_len] = j;
                arm_len += 1;
            }
        }
        if arm_len == 0 || rest.len() < self.config.dof {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        if !self.feedback_numeric_valid
            || self.measured_positions.len() < self.config.dof
            || !self
                .last_can_feedback_instant
                .is_none_or(|t| t.elapsed() <= STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE)
        {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        for &i in &arm_joints[..arm_len] {
            let pos = self.measured_positions[i];
            let rest_pos = rest[i];
            if !pos.is_finite() || !rest_pos.is_finite() {
                return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
            }
            if (pos - rest_pos).abs() > tol {
                return Err(StoppedTorqueOffRefusal::JointOutsideRest {
                    joint_index: i,
                    position: pos,
                    rest: rest_pos,
                    tolerance: tol,
                });
            }
        }
        Ok(())
    }

    /// Zero-allocation rest-pose gate shared by WS `mit_timeout` and `motor_zero` commissioning:
    /// - `mit_timeout` (`is_zero == false`) enforces the driver's canonical `RestPoseEnvelope`
    ///   K=3 gate (`rest_pose_gate_status`).
    /// - `motor_zero` (`is_zero == true`) uses the scalar `rest_pose_tolerance_rad` (default
    ///   `0.05` rad) K=3 gate (`scalar_rest_pose_gate_status`) ONLY, never requiring the canonical
    ///   `resting_pose` envelope (Addendum 1 / decision item 2 / R1-M3).
    pub(crate) fn verify_commissioning_rest_pose_evidence(
        &self,
        drv: &dyn crate::driver::ArmDriver,
        is_zero: bool,
        can_gather: bool,
    ) -> Result<(), (u16, &'static str, &'static str)> {
        let gate_status = if is_zero {
            drv.scalar_rest_pose_gate_status()
        } else {
            drv.rest_pose_gate_status()
        };
        let rest_ok = if can_gather {
            gate_status != crate::driver::RestPoseGateStatus::RefusedNonRest
        } else {
            gate_status == crate::driver::RestPoseGateStatus::Confirmed
        };
        if !rest_ok {
            return Err(if is_zero {
                (
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires fresh confirmed rest-pose evidence",
                )
            } else {
                (
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "TIMEOUT commissioning requires fresh confirmed rest-pose evidence",
                )
            });
        }
        if is_zero && self.config.resting_pose.is_some() {
            let tol = self.config.rest_pose_tolerance_rad;
            let rest = self.config.resting_positions();
            let gripper = self.config.gripper_index();
            let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
            let mut arm_len = 0usize;
            for j in 0..self.config.dof {
                if gripper == Some(j) {
                    continue;
                }
                if arm_len < arm_joints.len() {
                    arm_joints[arm_len] = j;
                    arm_len += 1;
                }
            }
            let mut arm_pos = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
            if !tol.is_finite()
                || tol <= 0.0
                || arm_len == 0
                || rest.len() < self.config.dof
            {
                return Err((
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires valid rest-pose tolerance configuration",
                ));
            }
            let fresh = drv.fresh_joint_positions_into(
                &arm_joints[..arm_len],
                STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE,
                &mut arm_pos[..arm_len],
            );
            if fresh {
                for (&j, &pos) in arm_joints[..arm_len].iter().zip(arm_pos[..arm_len].iter()) {
                    let r = rest[j];
                    if !pos.is_finite() || !r.is_finite() || (pos - r).abs() > tol {
                        return Err((
                            409,
                            "ARM_NOT_AT_RESTING_POSE",
                            "hardware motor zero requires arm within rest_pose_tolerance_rad of resting pose",
                        ));
                    }
                }
            } else if !can_gather {
                return Err((
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires fresh confirmed rest-pose evidence",
                ));
            }
        }
        Ok(())
    }

    /// Evaluates [`Self::may_disable_torque_while_stopped`] once and records any refusal in
    /// `last_stopped_torque_off_refusal` (zero heap allocations).
    pub(crate) fn eval_stopped_torque_off(&mut self) -> Result<(), StoppedTorqueOffRefusal> {
        match self.may_disable_torque_while_stopped() {
            Ok(()) => {
                self.last_stopped_torque_off_refusal = None;
                Ok(())
            }
            Err(r) => {
                self.last_stopped_torque_off_refusal = Some(r);
                Err(r)
            }
        }
    }

    /// Non-blocking [`Self::eval_stopped_torque_off`] using `driver.try_lock()`: never stalls on a
    /// contended driver mutex; preserves prior `last_stopped_torque_off_refusal` on `Err(())`.
    pub(crate) fn eval_stopped_torque_off_nonblocking(
        &mut self,
    ) -> Result<Result<(), StoppedTorqueOffRefusal>, ()> {
        match self.may_disable_torque_while_stopped_nonblocking()? {
            Ok(()) => {
                self.last_stopped_torque_off_refusal = None;
                Ok(Ok(()))
            }
            Err(r) => {
                self.last_stopped_torque_off_refusal = Some(r);
                Ok(Err(r))
            }
        }
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod refusal_diag_tests {
    use super::*;
    use crate::driver::RestEnvelopeViolation;

    #[test]
    fn torque_off_would_drop_short_message_and_details_cover_rest_violations() {
        let names = vec![
            "shoulder_pan".into(),
            "shoulder_lift".into(),
            "elbow_flex".into(),
        ];

        // 1. Position error vs tolerance
        let pos = StoppedTorqueOffRefusal::from_envelope_violation(
            RestEnvelopeViolation::JointOutsideTolerance {
                joint: 1,
                position: -1.60,
                rest: -1.94,
                tolerance: 0.15,
            },
        );
        let mut buf = String::with_capacity(256);
        let cap = buf.capacity();
        pos.write_short_message_bounded(&names, &mut buf);
        assert_eq!(buf.capacity(), cap, "bounded write must not reallocate");
        assert_eq!(buf, "shoulder_lift position error 0.340 rad > 0.150 rad");
        let api = pos.into_api_error(&names, None);
        assert_eq!(api.code.as_deref(), Some("TORQUE_OFF_WOULD_DROP"));
        assert!(api.message.contains("shoulder_lift position error 0.340 rad > 0.150 rad"));
        let details = api.details.expect("position details");
        assert_eq!(details["reason"], "outside_rest_pose");
        assert_eq!(details["joint"], "shoulder_lift");
        assert!((details["tolerance"].as_f64().unwrap() - 0.15).abs() < 1e-4);

        // 2. Velocity
        let vel = StoppedTorqueOffRefusal::from_envelope_violation(
            RestEnvelopeViolation::JointMoving {
                joint: 2,
                velocity: -0.077,
                max_velocity: 0.05,
            },
        );
        buf.clear();
        vel.write_short_message_bounded(&names, &mut buf);
        assert_eq!(buf, "elbow_flex velocity 0.077 rad/s > 0.050 rad/s");
        let details = vel.into_api_error(&names, None).details.unwrap();
        assert_eq!(details["reason"], "joint_moving");
        assert_eq!(details["joint"], "elbow_flex");
        assert!((details["max_velocity"].as_f64().unwrap() - 0.05).abs() < 1e-4);

        // 3. Support load
        let load = StoppedTorqueOffRefusal::from_envelope_violation(
            RestEnvelopeViolation::SupportLoadExceeded {
                joint: 1,
                load: -0.34,
                max_load: 0.25,
            },
        );
        buf.clear();
        load.write_short_message_bounded(&names, &mut buf);
        assert_eq!(buf, "shoulder_lift load 0.340 > 0.250");
        let details = load.into_api_error(&names, None).details.unwrap();
        assert_eq!(details["reason"], "support_load_exceeded");
        assert_eq!(details["joint"], "shoulder_lift");
        assert!((details["max_load"].as_f64().unwrap() - 0.25).abs() < 1e-4);

        // 4. Missing envelope
        let missing = StoppedTorqueOffRefusal::from_envelope_violation(
            RestEnvelopeViolation::NoRestingPoseConfigured,
        );
        buf.clear();
        missing.write_short_message_bounded(&names, &mut buf);
        assert_eq!(buf, "missing resting_pose envelope");
        let details = missing.into_api_error(&names, None).details.unwrap();
        assert_eq!(details["reason"], "no_resting_pose");

        // 5. Oversized joint name or extreme value falls back to Jn so quantity + limit fit.
        let long_names = vec!["x".repeat(48), "y".repeat(48)];
        let mut small = String::with_capacity(96);
        let extreme = StoppedTorqueOffRefusal::from_envelope_violation(
            RestEnvelopeViolation::JointMoving {
                joint: 1,
                velocity: f32::MAX,
                max_velocity: 0.1,
            },
        );
        extreme.write_short_message_bounded(&long_names, &mut small);
        assert_eq!(small.capacity(), 96, "bounded write must not reallocate");
        assert!(
            small.starts_with("J2 velocity ") && small.ends_with("> 0.100 rad/s"),
            "fallback must keep full limit: {small:?}"
        );
    }
}
