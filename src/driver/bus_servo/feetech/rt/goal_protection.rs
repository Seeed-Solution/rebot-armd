//! Protective torque-off after Enable goal or position proof fails.

use super::*;

const MAX_ENABLE_DRIFT_RAD: f32 = 0.3;

pub(super) fn goal_mismatch(
    id: u8,
    expected: u16,
    observed: Option<i32>,
    register: &'static str,
) -> ArmDriverError {
    ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
        servo_id: id,
        register,
        observed,
        expected,
        expiry_diag: None,
    })
}

pub(super) fn goal_mismatch_with_expiry(
    id: u8,
    expected: u16,
    expiry_diag: FeetechEnableExpiryDiag,
) -> ArmDriverError {
    ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
        servo_id: id,
        register: "Enable proof expired",
        observed: None,
        expected,
        expiry_diag: Some(expiry_diag),
    })
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn rt_claim_enable_cutoff(&mut self) -> Option<Instant> {
        let cutoff = self.line.active_release_cutoff()?;
        if self.rt.schedule.enabled() {
            let slot = self
                .rt
                .schedule
                .claim(self.clock_now(), super::super::schedule::Lane::Transition)?;
            return Some(cutoff.min(slot.cutoff));
        }
        Some(cutoff)
    }

    pub(super) fn rt_fail_goal_readback(&mut self, error: ArmDriverError) {
        self.rt_start_goal_protection();
        self.rt.finished = Some(Err(error));
    }

    pub(super) fn rt_start_goal_protection(&mut self) {
        self.rt_cancel_read();
        self.rt.enable_survey = None;
        self.rt.goal_monitor_until = None;
        self.rt.goal_protection_disarm_confirmed = false;
        self.feetech_limits_verified_for_goals = false;
        self.line.set_hold_owed(false);
        self.rt.hold_wait_since = None;
        self.rt.disable_keys.retire();
        self.rt.transition = Some(Transition {
            disable: Some(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::FeetechEnableVerification,
            }),
            phase: Phase::Actuate,
            expires: self.clock_now() + TORQUE_WINDOW,
            fence: TxFence::NONE,
            park: None,
            mask: self.axis_mask(),
            retry_after: None,
            requested_ctx: None,
            recovery: None,
        });
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_goal_protection_pending(&self) -> bool {
        self.rt.transition.is_some_and(|job| {
            matches!(
                job.disable,
                Some(DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::FeetechEnableVerification
                })
            )
        })
    }

    pub(in crate::driver::bus_servo) fn rt_protective_enable_disarm_confirmed(&self) -> bool {
        self.rt.active
            && self.rt.goal_protection_disarm_confirmed
            && self.rt.transition.is_none()
            && !self.rt.enable_dispatched
            && !self.torque_enable_commanded
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_attempt_goal_protection(
        &mut self,
        deadline: Instant,
    ) {
        if let Err(error) = self.rt_protective(deadline) {
            // Keep the protective job live and preserve the triggering diagnostic.
            tracing::warn!(%error, "Feetech protective torque-off attempt failed");
        }
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_service_goal_protection(
        &mut self,
    ) -> Result<(), ArmDriverError> {
        if self.rt_goal_protection_pending() {
            // Protective TX has its own one-attempt release allowance. An
            // E-stop can close ordinary I/O without revoking this allowance.
            if let Some(io) = self.line.release {
                let _probe_prot_guard = crate::rt_core::probe::urgent_tx_guard!(protection);
                self.rt_attempt_goal_protection(io.tx_cutoff);
            }
        }
        self.rt.goal_drift.take().map_or(Ok(()), Err)
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_enable_monitor_active(
        &self,
        at: Instant,
    ) -> bool {
        self.rt.goal_monitor_until.is_some_and(|until| at < until)
    }

    pub(super) fn rt_trip_enable_monitor(&mut self, error: ArmDriverError) {
        self.rt_start_goal_protection();
        self.rt.goal_drift = Some(error);
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_check_enable_drift(
        &mut self,
        axis: usize,
        present: i32,
        requested_at: Option<Instant>,
        observed_at: Instant,
    ) {
        let Some(until) = self.rt.goal_monitor_until else {
            return;
        };
        let Some(at) = requested_at else { return };
        if at >= until
            || at > observed_at
            || self.last_motion_write_at[axis].is_none_or(|write| write > at)
        {
            return;
        }
        let Some(expected) = self.rt.last_goal_steps[axis] else {
            return;
        };
        let Some(calib) = self.config.joints.get(axis) else {
            return;
        };
        let difference = calib.steps_to_rad(present) - calib.steps_to_rad(i32::from(expected));
        if difference.abs() > MAX_ENABLE_DRIFT_RAD {
            let error = goal_mismatch(
                self.servo_ids[axis],
                expected,
                Some(present),
                "present position",
            );
            self.rt_trip_enable_monitor(error);
        }
    }
}
