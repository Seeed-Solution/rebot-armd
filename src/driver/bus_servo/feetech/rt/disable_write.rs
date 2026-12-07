use super::super::disable_key::ERR_CTX_MISSING;
use super::super::schedule::{Goal, Lane, Slot};
use super::*;

impl<T: Transport> FeetechArmDriver<T> {
    pub(in crate::driver::bus_servo::feetech) fn rt_begin_scheduled_disable(
        &mut self,
        mut fence: TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
        staged: Option<(Option<Instant>, Option<u64>)>,
    ) -> Option<RequestedDisableContext> {
        if self.rt.transition.is_some() {
            return None;
        }
        let ctx = self.rt.disable_keys.require_installed().ok()?;
        self.rt_validate_staged_disable_authority(ctx, self.current_stop_stamp(), staged)
            .ok()?;
        self.rt_validate_requested_disable_fence(ctx, &fence, park)
            .ok()?;
        let started_at = ctx.attempt_started_at;
        let expires = started_at + STOPPED_DISABLE_REQUEST_LIFETIME;
        let deadline = fence.authority_deadline?.min(expires);
        let deadline = staged
            .and_then(|(at, _)| at)
            .map_or(deadline, |at| at.min(deadline));
        if self.clock_now() >= deadline {
            return None;
        }
        let decision = self
            .rt
            .disable_keys
            .evaluate_begin(ctx, started_at, park, None)
            .ok()?;
        let BeginKeyDecision::StartNew(ctx) = decision else {
            return None;
        };
        fence.authority_deadline = Some(deadline);
        self.rt_cancel_read();
        self.rt.finished = None;
        self.rt.last_rest_refusal_violation = None;
        self.rt.disable_keys.commit_started(ctx);
        self.rt.transition = Some(Transition {
            disable: Some(DisableKind::DisableRequested { started_at }),
            phase: Phase::ScheduledRest,
            expires,
            fence,
            park,
            mask: self.axis_mask(),
            retry_after: None,
            requested_ctx: Some(ctx),
            recovery: None,
        });
        Some(ctx)
    }

    fn rt_scheduled_disable_job(&self, ctx: RequestedDisableContext) -> Option<Transition> {
        self.rt.transition.filter(|job| {
            matches!(job.phase, Phase::ScheduledRest) && job.requested_ctx == Some(ctx)
        })
    }

    pub(super) fn rt_check_scheduled_disable_scope(&mut self) -> Result<(), ArmDriverError> {
        let Some(job) = self
            .rt
            .transition
            .filter(|job| matches!(job.phase, Phase::ScheduledRest))
        else {
            return Ok(());
        };
        let Some(ctx) = job.requested_ctx else {
            return Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISSING));
        };
        if job
            .fence
            .authority_deadline
            .is_none_or(|at| self.clock_now() >= at)
        {
            self.rt_cancel_scheduled_disable(ctx);
            return Ok(());
        }
        let result = self
            .rt
            .disable_keys
            .validate_active_scope(ctx)
            .and_then(|()| self.rt_validate_disable_authority(ctx, self.current_stop_stamp()));
        if result.is_err() {
            self.rt_cancel_scheduled_disable(ctx);
        }
        result
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_scheduled_disable_request(
        &mut self,
        ctx: RequestedDisableContext,
    ) -> Option<(TxFence, Option<(Option<u64>, Option<u64>)>)> {
        self.rt_scheduled_disable_job(ctx)?;
        self.rt_check_scheduled_disable_scope().ok()?;
        let job = self.rt_scheduled_disable_job(ctx)?;
        Some((job.fence, job.park))
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_commit_scheduled_disable(
        &mut self,
        ctx: RequestedDisableContext,
        at: Instant,
        tx: Tx,
    ) {
        if let Some(job) = self.rt_scheduled_disable_job(ctx) {
            self.rt_record_disable_dispatch(job, job.mask, at, tx);
        }
    }

    pub(in crate::driver::bus_servo::feetech) fn rt_cancel_scheduled_disable(
        &mut self,
        ctx: RequestedDisableContext,
    ) {
        if self.rt_scheduled_disable_job(ctx).is_some() {
            self.rt_finish_unconfirmed_disable(ctx);
        }
    }

    fn rt_finish_unconfirmed_disable(&mut self, ctx: RequestedDisableContext) {
        self.rt_cancel_read();
        self.rt.transition = None;
        self.rt
            .disable_keys
            .record_terminal(ctx, TorqueOutcome::Unconfirmed);
    }

    pub(super) fn rt_retire_revoked_disable(&mut self, stop: (u64, u64)) {
        let Some(ctx) = self.rt.transition.and_then(|job| job.requested_ctx) else {
            return;
        };
        if !self.rt_disable_live(ctx, stop) {
            self.rt_finish_unconfirmed_disable(ctx);
        }
    }

    pub(super) fn rt_check_disable_or_retire(
        &mut self,
        ctx: RequestedDisableContext,
    ) -> Result<(), ArmDriverError> {
        let stop = self.current_stop_stamp();
        let result = self.rt_validate_disable_authority(ctx, stop);
        if result.is_err() {
            self.rt_retire_revoked_disable(stop);
        }
        result
    }

    pub(super) fn rt_service_scheduled_requested_disable(
        &mut self,
        job: Transition,
    ) -> Result<(), ArmDriverError> {
        let Some(slot) = self.rt.schedule.claim(self.clock_now(), Lane::Transition) else {
            return Ok(());
        };
        let cutoff = job.fence.authority_deadline.map_or(job.expires, |at| at.min(job.expires));
        let fence = TxFence { authority_deadline: Some(cutoff), ..job.fence };
        if matches!(
            self.evaluate_rest_pose_gate(),
            RestPoseGateStatus::PendingDrainOrWindow | RestPoseGateStatus::StaleOrMissing
        ) {
            self.rt_scheduled_rest_round(&slot, &fence, job.park, false);
        }
        self.rt_write_torque(job, job.mask, Some(slot.cutoff), Some(&slot))
    }

    pub(super) fn rt_write_torque(
        &mut self,
        job: Transition,
        mask: u64,
        deadline: Option<Instant>,
        slot: Option<&Slot>,
    ) -> Result<(), ArmDriverError> {
        let (packet, len) = super::super::schedule::disable_packet(&self.servo_ids, mask);
        let mut deadline = deadline.map_or(job.expires, |d| d.min(job.expires));
        if !job.protective() {
            match self.rest_gate_result() {
                (RestPoseGateStatus::Confirmed, _, Some(expiry)) => deadline = deadline.min(expiry),
                (RestPoseGateStatus::RefusedNonRest, violation, _) => {
                    self.rt.last_rest_refusal_violation = violation;
                    return Err(ArmDriverError::TorqueOffWouldDrop);
                }
                _ => return Ok(()),
            }
        }
        let tx = if job.protective() {
            self.rt_submit(
                TxClass::TorqueOffProtective,
                &packet[..len],
                job.fence,
                job.park,
                Some(deadline),
                false,
            )
        } else {
            let ctx = job
                .requested_ctx
                .ok_or(ArmDriverError::ProtocolStatic(ERR_CTX_MISSING))?;
            self.rt_requested_disable_egress(ctx, &job.fence, job.park, |line, fence, sources| {
                if let Some(slot) = slot {
                    let deadline = fence.authority_deadline.map_or(deadline, |at| at.min(deadline));
                    let goal = Goal {
                        class: TxClass::TorqueOffRequested,
                        packet: &packet[..len],
                        fence: TxFence { authority_deadline: Some(deadline), ..*fence },
                    };
                    return slot.write(line, goal, deadline, sources)
                        .map_or(Tx::NotSent(TxRefusal::NoBudget), |write| write.tx.tx);
                }
                line.tx_rt(
                    TxClass::TorqueOffRequested,
                    &packet[..len],
                    fence,
                    sources,
                    Some(deadline),
                    false,
                )
            })?
        };
        match tx {
            Tx::Proven { at } | Tx::Unproven { at } => {
                self.rt_record_disable_dispatch(job, mask, at, tx);
                Ok(())
            }
            Tx::NotSent(reason) => ignore_deferral(reason),
        }
    }

    pub(super) fn rt_record_disable_dispatch(
        &mut self,
        job: Transition,
        mask: u64,
        at: Instant,
        tx: Tx,
    ) {
        #[cfg(target_arch = "wasm32")]
        let _ = tx;
        // Repeated protective writes keep the first Off read while the second is awaited.
        let kept = if job.protective() { self.disable_dispatched_mask & mask } else { 0 };
        self.rt.sequence.invalidate(mask & !kept);
        for axis in 0..self.servo_ids.len() {
            if mask & (1 << axis) != 0 {
                self.reported_enable[axis] = None;
                self.last_enable_confirmed[axis] = None;
                self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Unverified;
            }
        }
        self.disable_dispatched_mask |= mask;
        #[cfg(not(target_arch = "wasm32"))]
        if self.shadow_staging.is_enabled() {
            #[cfg(any(test, feature = "testing"))]
            crate::torque::shadow_tap::shadow_work_counters::inc_history_write();
            let seq = self.rt.disable_dispatch_seq.wrapping_add(1).max(1);
            self.rt.disable_dispatch_seq = seq;
            let slot = (seq.wrapping_sub(1) as usize) & 7;
            self.rt.disable_dispatch_history[slot] = Some(crate::driver::ShadowDisableDispatch {
                kind: if job.protective() {
                    crate::torque::WriteKind::DisableProtective
                } else {
                    crate::torque::WriteKind::DisableRequested
                },
                mask,
                at,
                seq,
                proven: matches!(tx, Tx::Proven { .. }),
            });
        }
        self.rt.transition = Some(Transition {
            phase: if job.shutdown_rest() { Phase::ShutdownVerify } else { Phase::Verify },
            retry_after: (!job.shutdown_rest()).then_some(at + FIRST_PROOF_WINDOW),
            ..job
        });
    }
}
