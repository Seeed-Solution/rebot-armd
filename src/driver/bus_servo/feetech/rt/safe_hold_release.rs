//! Scheduled SAFE-HOLD feedback intake and verified-rest operator release for Feetech RT.

use std::time::Instant;

use crate::driver::rt_contract::TorqueReg;
use crate::driver::{
    ArmDriverError, RestPoseGateStatus, TorqueOutcome, TorqueProgress,
    STOPPED_DISABLE_REQUEST_LIFETIME,
};
use crate::model::JointState;
use crate::transport::Transport;

use super::super::line_types::{FenceSources, Tx, TxClass, TxFence, TxRefusal};
use super::super::schedule::{disable_packet, Goal, Lane};
use super::*;

impl<T: Transport> FeetechArmDriver<T> {
    /// Bounded SAFE-HOLD feedback intake for RT Feetech.
    ///
    /// On a scheduled driver that is still energized and not servicing an active transition or
    /// operator release, odd slots execute a full-arm rest round (`rt_scheduled_rest_round`) so
    /// every axis advances `feedback_seq`, telemetry, and K=3 whole-arm rest evidence while even
    /// slots remain available for hold output or operator-release disable dispatch.
    pub(in crate::driver::bus_servo) fn rt_receive_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        if !self.rt.schedule.enabled() {
            return self.rt_receive_until(out, deadline, max_rx);
        }
        if out.capacity() < self.cached_states.len() {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_FEEDBACK_BUFFER_TOO_SMALL",
            ));
        }
        let before = self.line.usage().0;
        let drained = if max_rx == 0 {
            false
        } else if self.rt.safe_hold_release_affected != 0 || self.rt.pending() {
            // Preserve every slot for release verification or pending transition work.
            !self.line.has_exchange() && !self.line.is_quarantined()
        } else if self.torque_enable_commanded {
            self.line.tighten_rx(max_rx);
            if self
                .rt
                .schedule
                .staged_index()
                .is_some_and(|index| index % 2 == 1)
            {
                let now = self.clock_now();
                if let Some(slot) = self.rt.schedule.claim(now, Lane::Transition) {
                    let fence = self.rt_scheduled_fence(false);
                    self.rt_scheduled_rest_round(&slot, &fence, None, true);
                }
            }
            self.rt_expire_authority();
            !self.line.has_exchange() && !self.line.is_quarantined()
        } else {
            self.rt_intake()?
        };
        out.clear();
        out.extend_from_slice(&self.cached_states);
        Ok((self.line.usage().0.saturating_sub(before), !drained))
    }

    /// Bounded verified-rest operator release on the sole SAFE-HOLD writer.
    pub(in crate::driver::bus_servo) fn rt_service_safe_hold_release(
        &mut self,
        estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        started_at: Instant,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !self.rt.active || !self.rt_available() {
            return Err(ArmDriverError::ProtocolStatic("FEETECH_RT_LINE_UNAVAILABLE"));
        }
        let mask = self.axis_mask();
        if mask == 0 {
            return Err(ArmDriverError::ProtocolStatic("FEETECH_NO_AXES"));
        }
        let now = self.clock_now();
        let off_deadline = estop.off_evidence_deadline();
        if off_deadline.is_some_and(|exp| now >= exp) {
            return Err(ArmDriverError::ProtocolStatic("FEETECH_OFF_EVIDENCE_EXPIRED"));
        }
        let request_expires = started_at + STOPPED_DISABLE_REQUEST_LIFETIME;

        if self.rt.safe_hold_release_affected != 0 {
            return self.rt_poll_safe_hold_release_verify(mask, request_expires, deadline);
        }

        if now >= request_expires {
            return Err(ArmDriverError::DisableRequestExpired);
        }
        let tx = if self.rt.schedule.enabled() {
            let Some(slot) = self.rt.schedule.claim(now, Lane::Transition) else {
                return Ok(TorqueProgress::Pending { wake: now });
            };
            let rest_cutoff = deadline.min(request_expires).min(slot.cutoff);
            if matches!(
                self.evaluate_rest_pose_gate(),
                RestPoseGateStatus::PendingDrainOrWindow | RestPoseGateStatus::StaleOrMissing
            ) {
                let rest_fence = TxFence {
                    authority_deadline: Some(rest_cutoff),
                    ..self.rt_scheduled_fence(false)
                };
                self.rt_scheduled_rest_round(&slot, &rest_fence, None, false);
            }
            let rest_expiry = match self.rest_gate_result() {
                (RestPoseGateStatus::Confirmed, _, Some(expiry)) => expiry,
                (RestPoseGateStatus::RefusedNonRest, violation, _) => {
                    self.rt.last_rest_refusal_violation = violation;
                    return Err(ArmDriverError::TorqueOffWouldDrop);
                }
                _ => return Ok(TorqueProgress::Pending { wake: self.clock_now() }),
            };
            let write_deadline = off_deadline.map_or(rest_cutoff.min(rest_expiry), |off| {
                rest_cutoff.min(rest_expiry).min(off)
            });
            if self.clock_now() >= write_deadline {
                if off_deadline.is_some_and(|off| self.clock_now() >= off) {
                    return Err(ArmDriverError::ProtocolStatic("FEETECH_OFF_EVIDENCE_EXPIRED"));
                }
                return Ok(TorqueProgress::Pending { wake: self.clock_now() });
            }
            let (packet, len) = disable_packet(&self.servo_ids, mask);
            let fence = TxFence {
                authority_deadline: Some(write_deadline),
                ..TxFence::NONE
            };
            let sources = FenceSources {
                abort_flag: self.abort_flag.as_deref(),
                estop_state: self.estop_state.as_deref(),
                estop_gate: self.estop_gate.as_ref(),
                ..FenceSources::default()
            };
            if !slot.intake(&mut self.line, &sources, &fence) {
                return Ok(TorqueProgress::Pending { wake: self.clock_now() });
            }
            let goal = Goal {
                class: TxClass::TorqueOffRequested,
                packet: &packet[..len],
                fence,
            };
            let write = crate::driver::release_submission::submit(
                estop,
                || slot.write(&mut self.line, goal, write_deadline, &sources),
                |res| {
                    !res.as_ref().is_some_and(|w| {
                        matches!(w.tx.tx, Tx::Proven { .. } | Tx::Unproven { .. })
                    })
                },
            )?;
            write.map_or(Tx::NotSent(TxRefusal::NoBudget), |w| w.tx.tx)
        } else {
            let rest_expiry = match self.rest_gate_result() {
                (RestPoseGateStatus::Confirmed, _, Some(expiry)) => expiry,
                (RestPoseGateStatus::RefusedNonRest, violation, _) => {
                    self.rt.last_rest_refusal_violation = violation;
                    return Err(ArmDriverError::TorqueOffWouldDrop);
                }
                _ => return Ok(TorqueProgress::Pending { wake: now }),
            };
            let write_deadline = off_deadline.map_or(deadline.min(request_expires).min(rest_expiry), |off| {
                deadline.min(request_expires).min(rest_expiry).min(off)
            });
            if now >= write_deadline {
                if off_deadline.is_some_and(|off| now >= off) {
                    return Err(ArmDriverError::ProtocolStatic("FEETECH_OFF_EVIDENCE_EXPIRED"));
                }
                return Ok(TorqueProgress::Pending { wake: now });
            }
            if !self.rt_intake()? || self.line.has_exchange() {
                return Ok(TorqueProgress::Pending { wake: self.clock_now() });
            }
            let (packet, len) = disable_packet(&self.servo_ids, mask);
            let fence = TxFence {
                authority_deadline: Some(write_deadline),
                ..TxFence::NONE
            };
            let sources = FenceSources {
                abort_flag: self.abort_flag.as_deref(),
                estop_state: self.estop_state.as_deref(),
                estop_gate: self.estop_gate.as_ref(),
                ..FenceSources::default()
            };
            crate::driver::release_submission::submit(
                estop,
                || {
                    self.line.tx_rt(
                        TxClass::TorqueOffRequested,
                        &packet[..len],
                        &fence,
                        &sources,
                        Some(write_deadline),
                        false,
                    )
                },
                |tx| !matches!(tx, Tx::Proven { .. } | Tx::Unproven { .. }),
            )?
        };

        match tx {
            Tx::Proven { at } | Tx::Unproven { at } => {
                self.rt.safe_hold_release_affected |= mask;
                self.disable_dispatched_mask |= mask;
                self.rt.sequence.invalidate(mask);
                for axis in 0..self.servo_ids.len() {
                    if mask & (1 << axis) != 0 {
                        self.reported_enable[axis] = None;
                        self.last_enable_confirmed[axis] = None;
                        self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Unverified;
                    }
                }
                Ok(TorqueProgress::Pending { wake: at })
            }
            Tx::NotSent(TxRefusal::Fence) => Err(ArmDriverError::EstopInhibited),
            Tx::NotSent(reason) => {
                ignore_deferral(reason).map(|()| TorqueProgress::Pending { wake: self.clock_now() })
            }
        }
    }

    fn rt_poll_safe_hold_release_verify(
        &mut self,
        mask: u64,
        request_expires: Instant,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let now = self.clock_now();
        if now >= request_expires {
            return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
        }
        if self.rt_all_axes_verified_off(now) {
            self.rt_finish_safe_hold_release_disarmed();
            return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        let cutoff = deadline.min(request_expires);
        if now >= cutoff {
            return Ok(TorqueProgress::Pending { wake: now });
        }
        let mut remaining = 0u64;
        for axis in 0..self.servo_ids.len() {
            if mask & (1 << axis) != 0 && !self.rt_torque_verified(axis, TorqueReg::Off, now) {
                remaining |= 1 << axis;
            }
        }
        let fence = TxFence {
            authority_deadline: Some(cutoff),
            ..TxFence::NONE
        };
        if self.rt.schedule.enabled() {
            if let Some(slot) = self.rt.schedule.claim(now, Lane::Transition) {
                let _ = self.rt_grouped_verify(&slot, remaining, &fence, None)?;
            }
        } else {
            if self.line.has_exchange() {
                let _ = self.rt_pump(true)?;
            }
            if !self.line.has_exchange() {
                if let Some(len) = self.rt.sequence.next_len(self.clock_now()) {
                    self.rt_query(feetech::REG_TORQUE_ENABLE, len, remaining)?;
                    if self.line.has_exchange() {
                        let _ = self.rt_pump(true)?;
                    }
                }
            }
        }
        let now = self.clock_now();
        if self.rt_all_axes_verified_off(now) {
            self.rt_finish_safe_hold_release_disarmed();
            return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        Ok(TorqueProgress::Pending { wake: now })
    }

    fn rt_all_axes_verified_off(&self, now: Instant) -> bool {
        !self.servo_ids.is_empty()
            && (0..self.servo_ids.len())
                .all(|axis| self.rt_torque_verified(axis, TorqueReg::Off, now))
    }

    pub(super) fn rt_all_off_verified_since(&self, since: Instant) -> Option<Instant> {
        let now = self.clock_now();
        if !self.rt.active
            || self.rt.enable_dispatched
            || self.torque_enable_commanded
            || self.servo_ids.is_empty()
        {
            return None;
        }
        let mut earliest_expiry: Option<Instant> = None;
        for axis in 0..self.servo_ids.len() {
            if !self.rt_torque_verified(axis, TorqueReg::Off, now) {
                return None;
            }
            let at = self.rt.sequence.evidence(axis).at?;
            if at <= since {
                return None;
            }
            let exp = at + TORQUE_FRESH;
            earliest_expiry = Some(earliest_expiry.map_or(exp, |cur| cur.min(exp)));
        }
        earliest_expiry
    }

    fn rt_finish_safe_hold_release_disarmed(&mut self) {
        self.torque_enable_commanded = false;
        self.rt.enable_dispatched = false;
        self.disable_dispatched_mask = 0;
        self.rt.legacy_goal_proof.fill(LegacyGoalProof::Unverified);
    }
}
