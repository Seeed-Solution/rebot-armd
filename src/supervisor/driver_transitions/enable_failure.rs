//! Enable failure / rejection code mapping, failed-hold entry, zero-frame `MOTOR_TIMEOUT_UNSET`
//! refusal, and typed `CtrlModeReadbackMismatch` witness projection (0 allocs on RT).

#[allow(unused_imports)]
use super::*;
#[allow(unused_imports)]
use super::super::*;

/// RT terminal code for a driver error during enable without moving the error (zero alloc).
pub(super) fn enable_driver_err_code(e: &crate::driver::ArmDriverError) -> &'static str {
    use crate::driver::ArmDriverError as E;
    if crate::driver::is_estop_inhibited(e) {
        "ESTOP_ACTIVE"
    } else {
        match e {
            E::TorqueOffWouldDrop | E::DisableRequestExpired => "TORQUE_OFF_WOULD_DROP",
            E::TimeoutReadbackMismatch { .. } => "MOTOR_TIMEOUT_UNSET",
            E::FeetechGoalMismatch(_) => crate::driver::FEETECH_GOAL_MISMATCH,
            E::LeaseFenced | E::EnableAuthorityExpired => "LEASE_LOST",
            E::Transport(_) => "DRIVER_WRITE_FAILED",
            _ => "ENABLE_FAILED",
        }
    }
}

/// Static protocol code for an admission refusal on RT torque paths (zero allocations).
pub(super) fn torque_admission_error_code(e: &SafetyError) -> &'static str {
    match e {
        SafetyError::EStopActive => "ESTOP_ACTIVE",
        SafetyError::Stopped => "STOPPED",
        SafetyError::LeaseLost => "LEASE_LOST",
        SafetyError::EpochMismatch { .. } => "EPOCH_MISMATCH",
        SafetyError::StampAlreadyConsumed => "STAMP_REUSED",
        SafetyError::OwnerTransferred => "OWNER_TRANSFERRED",
        SafetyError::FaultActive(_) => "FAULT_ACTIVE",
        _ => "REJECTED",
    }
}

/// The terminal code of a refused or failed enable / disable step.
#[allow(dead_code)]
pub(super) fn torque_error_code(e: &SafetyError) -> &'static str {
    match e {
        SafetyError::EStopActive => "ESTOP_ACTIVE",
        SafetyError::FeedbackUnavailable => "FEEDBACK_UNAVAILABLE",
        SafetyError::FaultActive(_) => "FAULT_ACTIVE",
        SafetyError::NotArmed(_) => "NOT_ARMED",
        SafetyError::TorqueOffWouldDrop { .. } => "TORQUE_OFF_WOULD_DROP",
        SafetyError::ClearFaultRejected(msg) => {
            if let Some(code) = crate::driver::UnqualifiedScanStatus::match_refusal_prefix(msg) {
                code
            } else if msg.starts_with("WATCHDOG_BUDGET_INSUFFICIENT") {
                "WATCHDOG_BUDGET_INSUFFICIENT"
            } else if msg.starts_with("ADAPTER_UNQUALIFIED") {
                "ADAPTER_UNQUALIFIED"
            } else {
                "ENABLE_FAILED"
            }
        }
        _ => "ENABLE_FAILED",
    }
}

impl SupervisorInner {
    /// Single unified failure transition of the enable reducer (shared by begin errors, poll
    /// errors, interruption, and post-enable validation failures; zero heap allocations on RT):
    /// 1. Preserves any unapplied pending E-stop latch before snapshotting holds.
    /// 2. Cancels queued enable work on the driver (`abort_enable`) without sending any rollback
    ///    disable frame at any pose.
    /// 3. Evaluates per-motor torque evidence and per-joint measured-position holds independently
    ///    (`snapshot_measured_hold`) and drops queued driver holds outside the eligible hold mask.
    /// 4. Transitions `enable_lifecycle` to [`EnableLifecycle::FailedHold`], keeps `torque_intent = On`
    ///    and `is_torqued = true` (every joint held), and latches non-recoverable
    ///    [`FaultCode::EnableFailed`] carrying per-joint hold status while preserving
    ///    any existing E-stop or thermal latch.
    pub(super) fn enter_failed_hold(
        &mut self,
        _was_torqued: bool,
        write_cause: impl FnOnce(&mut crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>),
    ) -> crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }> {
        // Clear any stale typed enable witness before recording this failure.
        self.measured_hold.pending_motor_no_reply = None;
        self.measured_hold.pending_feetech_limit_refusal = None;
        self.measured_hold.pending_feetech_survey_expired = None;
        self.measured_hold.pending_feetech_goal_mismatch = None;
        self.measured_hold.pending_ctrl_mode_mismatch = None;
        #[cfg(not(target_arch = "wasm32"))]
        let _ = self.safety.take_timeout_unset();
        // 1. Preserve any pending E-stop before snapshotting holds (consume_pending_estop clears
        //    the previous hold snapshot via apply_stop_policy).
        if self.estop_request_unapplied() {
            self.consume_pending_estop();
        }
        // 2 & 3. Cancel queued enable work (NEVER send automatic rollback disable frames),
        // refresh owner-held driver snapshot in the SAME single borrow, capture per-joint holds from
        // owner data (no extra driver lock), and drop queued driver holds outside `hold_mask`.
        // Zero-lock on `DriverSlot::Exclusive`; on `DriverSlot::Legacy` mutex contention
        // (`WouldBlock`), retain `DetachedCancel` so a subsequent control tick drains
        // `drv.abort_enable()` with zero enable TX and unblocks measured-hold writes.
        let mut cancel_contended = false;
        if let Some(mut d) = self.driver.take() {
            match d.try_with_mut(|drv| {
                drv.abort_enable();
                self.refresh_owner_driver_snapshot_from_ref(&*drv);
                let (hold_mask, _) = self.capture_measured_hold_from_owner();
                drv.tx_mut().drop_pending_holds_outside_mask(hold_mask);
                #[cfg(not(target_arch = "wasm32"))]
                self.torque_shadow.drain_from_driver(drv);
            }) {
                Ok(()) => {}
                Err(crate::supervisor_lock::DriverTryError::WouldBlock) => {
                    cancel_contended = true;
                    self.owner_driver_snapshot.invalidate();
                    let _ = self.capture_measured_hold_from_owner();
                }
                Err(crate::supervisor_lock::DriverTryError::Poisoned) => {
                    self.owner_driver_snapshot.invalidate();
                    let _ = self.capture_measured_hold_from_owner();
                }
            }
            self.driver = Some(d);
        } else {
            let _ = self.snapshot_measured_hold();
        }
        if cancel_contended {
            self.detached_cancel_restore_intent = None;
            self.retain_detached_enable_cancel_if_clear(_was_torqued);
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow
            .enqueue(crate::torque::shadow::ShadowInputKind::HandshakeResult {
                live_op_id: self.shadow_enable_op_id,
                confirmed_mask: crate::torque::ChannelMask::EMPTY,
                outcome: crate::torque::HandshakeOutcome::Failed,
                live_intent: self.shadow_live_intent(),
                live_is_torqued: self.is_torqued,
                live_stopped: self.safety.state().is_stopped(),
            });
        // 4. Record captured measured positions and enter FailedHold (no cached-command fallback).
        let dof = self.config.dof.min(crate::rt_core::mailbox::MAX_DOF);
        for j in 0..dof {
            if let Some(pos) = self.measured_hold.captured_positions[j] {
                if j < self.measured_positions.len() {
                    self.measured_positions[j] = pos;
                }
                if j < self.commanded_positions.len() {
                    self.commanded_positions[j] = pos;
                }
                if j < self.target_positions.len() {
                    self.target_positions[j] = pos;
                }
            }
        }
        self.commanded_velocities.fill(0.0);
        self.commanded_accelerations.fill(0.0);
        self.enable_lifecycle = EnableLifecycle::FailedHold;
        self.torque_intent = TorqueIntent::On;
        self.is_torqued = true;
        self.pending_rearm = true;
        self.disable_pending = false;
        self.active_disable_kind = None;
        self.requested_disable.clear();
        self.last_disable_attempt = None;

        // 5. Store cause and latch non-recoverable ENABLE_FAILED with per-joint torque & hold
        //    status first so the joint report is never truncated by a verbose driver error string.
        let mut cause = crate::safety::BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
        write_cause(&mut cause);
        self.measured_hold.enable_failed_cause = cause;
        let mut msg = crate::safety::BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
        self.measured_hold.write_fault_message(&mut msg);
        let msg_copy = msg;
        self.safety.latch(
            crate::safety::FaultKind::Other,
            crate::safety::FaultDetail::formatted(FaultCode::EnableFailed, |buf| {
                buf.push_str(msg_copy.as_str());
            }),
        );
        self.record_applied_qualifying_fault_stop();
        msg
    }

    /// Driver-error entry into [`Self::enter_failed_hold`] that also projects any typed
    /// `ArmDriverError::CtrlModeReadbackMismatch` witness when `rt_code == "ENABLE_FAILED"` and
    /// E-stop did not supersede the failure (zero allocs on RT).
    pub(super) fn enter_enable_driver_error_failed_hold(
        &mut self,
        was_torqued: bool,
        e: &crate::driver::ArmDriverError,
        rt_code: &'static str,
        estop_interrupted: bool,
    ) -> crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }> {
        let mismatch = (!estop_interrupted && rt_code == "ENABLE_FAILED")
            .then(|| e.ctrl_mode_readback_mismatch())
            .flatten();
        let message = self.enter_failed_hold(was_torqued, |buf| {
            e.write_bounded(buf);
        });
        self.measured_hold.pending_ctrl_mode_mismatch = mismatch;
        if let crate::driver::ArmDriverError::FeetechGoalMismatch(info) = e {
            self.measured_hold.pending_feetech_goal_mismatch = Some(*info);
        }
        message
    }

    /// Consumes the pending typed enable witness for the RT `CoreOps` adapter.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn take_pending_enable_witness(
        &mut self,
    ) -> Option<crate::rt_core::enable_witness::EnableWitness> {
        if let Some(info) = self.safety.take_timeout_unset() {
            self.measured_hold.pending_motor_no_reply = None;
            self.measured_hold.pending_ctrl_mode_mismatch = None;
            return Some(crate::rt_core::enable_witness::EnableWitness::TimeoutUnset(info));
        }
        if let Some(info) = self.measured_hold.pending_feetech_goal_mismatch.take() {
            return Some(crate::rt_core::enable_witness::EnableWitness::FeetechGoalMismatch(info));
        }
        if let Some(info) = self.measured_hold.pending_feetech_limit_refusal.take() {
            return Some(crate::rt_core::enable_witness::EnableWitness::FeetechLimits(info));
        }
        if let Some(info) = self.measured_hold.pending_feetech_survey_expired.take() {
            return Some(crate::rt_core::enable_witness::EnableWitness::FeetechSurveyExpired(info));
        }
        if let Some(mask) = self.measured_hold.pending_motor_no_reply.take() {
            return Some(crate::rt_core::enable_witness::EnableWitness::MotorNoReply(mask));
        }
        if let Some(info) = self.measured_hold.pending_ctrl_mode_mismatch.take() {
            return Some(crate::rt_core::enable_witness::EnableWitness::CtrlModeReadbackMismatch(info));
        }
        self.measured_hold
            .pending_torque_off_refusal
            .take()
            .map(crate::rt_core::enable_witness::EnableWitness::TorqueOffWouldDrop)
    }

    /// Zero-frame `MOTOR_TIMEOUT_UNSET` refusal path (W1-SAFE item 1, zero heap allocations on RT):
    /// refuses enable cleanly (`Idle + Disarmed`, `is_torqued = false`, `torque_intent = Off`,
    /// zero fault latch, zero `FailedHold`) ONLY when live E-stop/fault is inactive AND the driver
    /// proves zero energizing frames were dispatched (`!enable_frames_dispatched()`) AND all axes
    /// have fresh causal disabled confirmation (`is_hardware_disarmed_confirmed()`).
    /// Fails closed into [`Self::enter_failed_hold`] otherwise.
    pub(super) fn enter_zero_frame_timeout_unset_refusal(
        &mut self,
        joint: usize,
        expected: u32,
        observed: u32,
        was_torqued: bool,
        nonblocking_lock: bool,
    ) -> (
        bool,
        crate::driver::MotorTimeoutUnsetInfo,
        crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>,
    ) {
        self.measured_hold.pending_ctrl_mode_mismatch = None;
        let mut info = crate::driver::MotorTimeoutUnsetInfo::empty();
        info.record(joint, expected, observed);
        let clean = self.try_disarmed_enable_refusal(nonblocking_lock, |drv| {
            if let Some(full) = drv.last_timeout_unset().filter(|i| !i.is_empty()) {
                info = full;
            }
        });
        let message = if clean {
            #[cfg(not(target_arch = "wasm32"))]
            self.safety.record_timeout_unset(info);
            self.record_motor_settings_refusal(info);
            let mut message = crate::safety::BoundedText::empty();
            let _ = info.write_summary(&mut message);
            message
        } else {
            self.enter_failed_hold(was_torqued, |buf| {
                let _ = info.write_summary(buf);
            })
        };
        (clean, info, message)
    }

    /// A Feetech position refusal proves that this Enable never dispatched preseed.
    /// Restore the pre-request software state and keep all live hardware evidence.
    pub(super) fn try_feetech_preseed_refusal(
        &mut self,
        error: &crate::driver::ArmDriverError,
        reducer: EnableReducer,
    ) -> Option<EnableStepOutcome> {
        let (limit_refusal, survey_expired) = match error {
            crate::driver::ArmDriverError::FeetechPositionOutsideLimits(info) => (Some(*info), None),
            crate::driver::ArmDriverError::FeetechEnableSurveyExpired(info) => (None, Some(*info)),
            _ => return None,
        };
        if self.current_stop_gen() != reducer.start_stop_gen
            || self.urgent_stop_unapplied()
            || self.estop_pending()
            || self.safety.state().is_stopped()
            || self.is_protective_disable_active()
            || self.internal_fault_lane.is_fenced()
            || self.shutdown_committed
            || reducer.authority.is_some_and(|authority| {
                self.enable_authority_revoked(authority, Instant::now()).is_some()
            })
        {
            return None;
        }
        (self.enable_lifecycle, self.torque_intent) = reducer.before_enable;
        if reducer.origin == EnableOrigin::BrokerTransition {
            self.measured_hold.pending_feetech_limit_refusal = limit_refusal;
            self.measured_hold.pending_feetech_survey_expired = survey_expired;
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow.enqueue(
            crate::torque::shadow::ShadowInputKind::EnableCancelledPreTx {
                live_op_id: self.shadow_enable_op_id,
                live_intent: self.shadow_live_intent(),
                live_is_torqued: self.is_torqued,
                live_stopped: self.safety.state().is_stopped(),
            },
        );
        let mut message = crate::safety::BoundedText::empty();
        error.write_bounded(&mut message);
        Some(EnableStepOutcome::Failed {
            rt_code: crate::model::FEETECH_POSITION_OUTSIDE_LIMITS,
            message,
            feedback_unavailable: false,
            estop_interrupted: false,
            timeout_unset: None,
        })
    }

    pub(super) fn try_disarmed_register_refusal(
        &mut self,
        error: &crate::driver::ArmDriverError,
        nonblocking_lock: bool,
    ) -> Option<EnableStepOutcome> {
        use crate::driver::ArmDriverError::{EnableRegisterPreflight, MotorNoReply, RangeCheckMismatch};
        let code = match error {
            MotorNoReply { .. } => "MOTOR_NO_REPLY",
            RangeCheckMismatch => "MOTOR_RANGE_MISMATCH",
            EnableRegisterPreflight(_) => "MOTOR_PREFLIGHT_FAILED",
            _ => return None,
        };
        if self.is_torqued
            || self.safety.state() != &SafetyState::Idle
            || self.urgent_stop_unapplied()
            || !self.try_disarmed_enable_refusal(nonblocking_lock, |_| {})
        {
            return None;
        }
        if let MotorNoReply { joint_mask } = error {
            self.measured_hold.pending_motor_no_reply = Some(*joint_mask);
        }
        let mut message = crate::safety::BoundedText::empty();
        use std::fmt::Write as _;
        let _ = write!(message, "{error}");
        Some(EnableStepOutcome::Failed {
            rt_code: code,
            message,
            feedback_unavailable: false,
            estop_interrupted: false,
            timeout_unset: None,
        })
    }

    fn try_disarmed_enable_refusal(
        &mut self,
        nonblocking_lock: bool,
        collect: impl FnOnce(&mut dyn crate::driver::ArmDriver),
    ) -> bool {
        if self.estop_pending()
            || self.e_stop_latched.load(Ordering::SeqCst)
            || self.safety.state().is_stopped()
        {
            return false;
        }
        let Some(mut driver) = self.driver.take() else {
            return false;
        };
        let check = |drv: &mut dyn crate::driver::ArmDriver| {
            collect(drv);
            let confirmed = !drv.enable_frames_dispatched() && drv.is_hardware_disarmed_confirmed();
            if confirmed {
                drv.abort_enable();
                self.refresh_owner_driver_snapshot_from_ref(&*drv);
                #[cfg(not(target_arch = "wasm32"))]
                self.torque_shadow.drain_from_driver(drv);
            }
            confirmed
        };
        let confirmed = if nonblocking_lock {
            driver.try_with_mut(check).unwrap_or(false)
        } else {
            driver.with_mut(check).unwrap_or(false)
        };
        self.driver = Some(driver);
        if !confirmed {
            return false;
        }
        self.enable_lifecycle = EnableLifecycle::Disarmed;
        self.is_torqued = false;
        self.torque_intent = TorqueIntent::Off;
        self.pending_rearm = false;
        self.measured_hold.clear();
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow.enqueue(
            crate::torque::shadow::ShadowInputKind::EnableCancelledPreTx {
                live_op_id: self.shadow_enable_op_id,
                live_intent: self.shadow_live_intent(),
                live_is_torqued: self.is_torqued,
                live_stopped: self.safety.state().is_stopped(),
            },
        );
        true
    }

    pub(super) fn classify_legacy_enable_failure(
        &mut self,
        rt_code: &'static str,
        detail: crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>,
        feedback_unavailable: bool,
        estop_interrupted: bool,
        timeout_unset: Option<crate::driver::MotorTimeoutUnsetInfo>,
    ) -> LegacyTorqueFailure {
        let ctrl_mode_mismatch = self.measured_hold.pending_ctrl_mode_mismatch.take();
        if let Some(info) = timeout_unset {
            LegacyTorqueFailure::MotorTimeoutUnset(info)
        } else if feedback_unavailable {
            LegacyTorqueFailure::FeedbackUnavailable
        } else if estop_interrupted || rt_code == "ESTOP_ACTIVE" {
            LegacyTorqueFailure::EStopActive
        } else if matches!(rt_code, "LEASE_LOST" | "NO_LEASE" | "DISCONNECTED") {
            LegacyTorqueFailure::LeaseLost
        } else if rt_code == "EPOCH_MISMATCH" {
            LegacyTorqueFailure::EpochMismatch
        } else if rt_code == "STOPPED" {
            LegacyTorqueFailure::Stopped
        } else if rt_code == "DEADLINE_EXPIRED" {
            LegacyTorqueFailure::StaticCode("DEADLINE_EXPIRED")
        } else {
            LegacyTorqueFailure::EnableFailed {
                detail,
                feedback_unavailable,
                estop_interrupted,
                ctrl_mode_mismatch: (rt_code == "ENABLE_FAILED")
                    .then_some(ctrl_mode_mismatch)
                    .flatten(),
            }
        }
    }
}

#[cfg(test)]
mod feetech_preseed_tests {
    use super::*;

    #[test]
    fn feetech_refusal_restores_prior_armed_intent_and_respects_new_stop() {
        let mut core = SupervisorInner::new(crate::model::ArmConfig::default());
        core.safety.set_torque(true).unwrap();
        core.is_torqued = true;
        core.torque_intent = TorqueIntent::On;
        core.enable_lifecycle = EnableLifecycle::Enabling;
        let reducer = EnableReducer {
            origin: EnableOrigin::BrokerTransition,
            phase: EnableReducerPhase::Enable,
            was_torqued: true,
            prev_gripper_cmd: None,
            before_enable: (EnableLifecycle::Armed, TorqueIntent::On),
            start_stop_gen: core.current_stop_gen(),
            authority: None,
            budgeted: true,
            mit_qualified: false,
            recovery_inhibit_mask: 0,
        };
        let error = crate::driver::ArmDriverError::FeetechPositionOutsideLimits(
            crate::model::FeetechLimitRefusal {
                setting_mismatch: None,
                unreadable_mask: 0,
                joints: [None; crate::rt_core::mailbox::MAX_DOF],
            },
        );
        assert!(matches!(
            core.try_feetech_preseed_refusal(&error, reducer),
            Some(EnableStepOutcome::Failed {
                rt_code: crate::model::FEETECH_POSITION_OUTSIDE_LIMITS, ..
            })
        ));
        assert_eq!(core.safety.state(), &SafetyState::Armed);
        assert_eq!(core.enable_lifecycle, EnableLifecycle::Armed);
        assert_eq!(core.torque_intent, TorqueIntent::On);
        assert!(core.is_torqued);

        core.measured_hold.pending_feetech_limit_refusal = None;
        core.stop_gen.fetch_add(1, Ordering::SeqCst);
        core.enable_lifecycle = EnableLifecycle::Enabling;
        assert!(core.try_feetech_preseed_refusal(&error, reducer).is_none());
        assert_eq!(core.enable_lifecycle, EnableLifecycle::Enabling);
        assert!(core.measured_hold.pending_feetech_limit_refusal.is_none());
    }
}
