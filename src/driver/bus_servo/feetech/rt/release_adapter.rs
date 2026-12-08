use super::*;

impl<T: Transport> RtDriverExt for FeetechArmDriver<T> {
    fn startup_probe(&mut self, deadline: Instant, out: &mut [rt_contract::AxisProbe]) -> rt_contract::ProbeReport {
        self.qualification_startup_probe(deadline, out)
    }

    fn startup_survey_hold_mask(&self) -> u64 {
        if self.feetech_qualification
            && (!self.feetech_startup_probe_complete
                || !self.feetech_limits[..self.servo_ids.len()]
                    .iter()
                    .all(|limits| limits.is_some_and(|limits| limits.mode == 0)))
        {
            return 0;
        }
        u64::MAX
    }

    fn min_tx_per_release(&self) -> u32 {
        u32::from(MAX_TX)
    }

    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        exempt_tx[ExemptTxClass::ProtectiveDisable as usize] = ExemptTxBound {
            max_attempts: 1,
            may_cross_cutoff: true,
        };
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: MAX_TX,
            max_rx_per_release: MAX_RX,
            worst_unit_time: if self.rt.schedule.enabled() { super::super::schedule::READ_WINDOW } else { UNIT },
            axis_watchdog: None,
            stall_limit: STALL,
            evidence_reads_required: 2,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        self.rt_set_mode(true);
        self.rt_expire_authority();
        self.line.set_echo_mode(EchoMode::from_option(self.tx_echo));
        self.rt.release_stamp = self.current_stop_stamp();
        self.rt.torque_status.fill(0);
        self.rt.target_sent = 0;
        self.begin_control_release(io.release_seq);
        self.tx_release_deadline = None;
        io.tx_remaining = io.tx_remaining.min(MAX_TX);
        io.rx_remaining = io.rx_remaining.min(MAX_RX);
        self.line.begin_release(io);
    }

    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        if self.scheduled_shutdown_pending() {
            return Ok(());
        }
        self.rt_check_scheduled_disable_scope()?;
        if let Some(ctx) = self.rt.transition
            .filter(|job| !matches!(job.phase, Phase::ScheduledRest))
            .and_then(|job| job.requested_ctx)
        {
            self.rt.disable_keys.validate_active_scope(ctx)?;
            self.rt_check_disable_or_retire(ctx)?;
        }
        self.rt_finalize();
        self.rt_service_goal_protection()?;
        if self.rt.schedule.enabled() && self.rt.transition.is_none()
            && self.torque_enable_commanded && self.relock_mask == 0
        {
            self.rt_scheduled_background()?;
            return self.rt_service_goal_protection();
        }
        if !self.rt_qualification_read_pending()
            && (!self.rt_pump(true)? || self.line.has_exchange())
        {
            return Ok(());
        }
        self.rt_finalize();
        if let Some(job) = self.rt.transition {
            match job.phase {
                Phase::ScheduledRest | Phase::ShutdownRest { .. } | Phase::ShutdownVerify => return Ok(()),
                Phase::Preseed if self.relock_mask != 0 => {}
                Phase::Preseed => {
                    let result = self.rt_preseed(job);
                    if let Err(ArmDriverError::FeetechPositionOutsideLimits(info)) = result {
                        self.rt_cancel_read();
                        self.rt.transition = None;
                        self.rt.enable_survey = None;
                        self.rt.finished = Some(Err(ArmDriverError::FeetechPositionOutsideLimits(info)));
                        return Ok(());
                    }
                    if result.is_err() {
                        self.rt_cancel_read();
                        self.rt.transition = None;
                        self.rt.enable_survey = None;
                        self.rt.finished = Some(Ok(TorqueOutcome::Unconfirmed));
                    }
                    return result;
                }
                Phase::GoalReadback => {
                    if let Some(cutoff) = self.rt_claim_enable_cutoff() {
                        match self.qualification_goal_readback(job, cutoff) {
                            Ok(true) => self.rt.transition = Some(Transition { phase: Phase::Verify, ..job }),
                            Ok(false) => {}
                            Err(error) => self.rt_fail_goal_readback(error),
                        }
                    } else if let Some(survey) = &mut self.rt.enable_survey {
                        survey.note_release_deferral();
                    }
                    return self.rt_service_goal_protection();
                }
                Phase::Actuate if !job.protective() => {
                    let result = if self.rt.schedule.enabled() {
                        self.rt_service_scheduled_requested_disable(job)
                    } else {
                        self.rt_write_torque(job, job.mask, None, None)
                    };
                    if let Err(err) = result {
                        self.rt.transition = None;
                        if matches!(err, ArmDriverError::TorqueOffWouldDrop)
                            && self.disable_dispatched_mask == 0
                        {
                            self.rt_cancel_read();
                            if let Some(ctx) = job.requested_ctx {
                                self.rt.disable_keys.record_terminal_refusal(
                                    ctx,
                                    self.rt.last_rest_refusal_violation,
                                );
                            } else {
                                self.rt.finished = Some(Err(ArmDriverError::TorqueOffWouldDrop));
                            }
                            return Ok(());
                        }
                        if let Some(ctx) = job.requested_ctx {
                            self.rt
                                .disable_keys
                                .record_terminal(ctx, TorqueOutcome::Unconfirmed);
                        } else {
                            self.rt.finished = Some(Ok(TorqueOutcome::Unconfirmed));
                        }
                        return Err(err);
                    }
                    if self.rt.schedule.enabled() {
                        return Ok(());
                    }
                    if self
                        .rt
                        .transition
                        .is_some_and(|j| matches!(j.phase, Phase::Verify))
                    {
                        return Ok(());
                    }
                }
                Phase::Verify => {
                    if self.rt.schedule.enabled() {
                        let mut fence = job.fence;
                        fence.authority_deadline = Some(fence.authority_deadline.map_or(job.expires, |at| at.min(job.expires)));
                        if !self.rt_scheduled_verify(job.mask, fence, job.park)? {
                            if let Some(survey) = &mut self.rt.enable_survey {
                                survey.note_release_deferral();
                            }
                        }
                        self.rt_finalize();
                        return Ok(());
                    }
                    let now = self.clock_now();
                    if let Some(len) = self.rt.sequence.next_len(now) {
                        let mut mask = job.mask;
                        for axis in 0..self.servo_ids.len() {
                            if self.rt_torque_verified(axis, job.target(), now) {
                                mask &= !(1 << axis);
                            }
                        }
                        if mask == 0 {
                            return Ok(());
                        }
                        self.rt_query(feetech::REG_TORQUE_ENABLE, len, mask)?;
                        if self.line.has_exchange() {
                            self.rt_pump(true)?;
                            self.rt_finalize();
                        }
                        return Ok(());
                    } else if let Some(survey) = &mut self.rt.enable_survey {
                        survey.note_release_deferral();
                    }
                }
                Phase::Actuate => {}
            }
        }
        if self.rt.schedule.enabled() {
            self.rt_scheduled_background()?;
        } else {
            self.rt_background()?;
        }
        self.rt_service_goal_protection()
    }

    fn begin_scheduled_shutdown(&mut self, deadline: Instant, lease_gen: Option<u64>) -> bool {
        self.rt_begin_shutdown_rest(deadline, lease_gen)
    }

    fn scheduled_shutdown_pending(&self) -> bool {
        self.rt.transition.is_some_and(Transition::shutdown_rest)
    }

    fn cancel_scheduled_shutdown(&mut self) {
        self.rt_cancel_shutdown_rest();
    }

    fn service_scheduled_shutdown(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        self.rt_service_shutdown_rest()
    }

    fn service_shutdown_disarm_reads(&mut self) -> Result<(), ArmDriverError> {
        if self.rt.schedule.enabled()
            && !self.rt.pending()
            && !self.torque_enable_commanded
            && self.relock_mask == 0
            && self.rt_pump(true)?
            && !self.line.has_exchange()
        {
            return self.rt_scheduled_idle_reads();
        }
        Ok(())
    }

    fn read_executor_step2_feedback(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
    ) -> Option<Result<(u16, bool), ArmDriverError>> {
        Some(self.rt_receive_until(out, deadline, MAX_RX))
    }

    fn supports_feetech_release_schedule(&self) -> bool {
        true
    }

    fn set_release_schedule(&mut self, schedule: Option<ReleaseSchedule>) {
        if schedule.is_some() && !self.rt.schedule.enabled() {
            self.line.set_hold_owed(false);
            self.rt_seed_ancillary_ages();
        }
        self.rt.schedule.stage(schedule);
        self.rt_expire_authority();
    }

    fn last_release_schedule_index(&self) -> Option<u64> {
        self.rt.schedule.last_index()
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.rt.schedule.stage(None);
        self.tx_release_deadline = None;
        self.rt.disable_keys.clear_installed();
        self.line.end_release()
    }

    fn metered_release_usage(&self) -> Option<(u16, u16)> {
        Some(self.line.usage())
    }

    fn tighten_release_allowance(&mut self, rx_remaining: u16, tx_remaining: u16) -> bool {
        self.line.tighten(rx_remaining, tx_remaining);
        true
    }
    fn supports_position_inhibits(&self) -> bool { true }
    fn position_inhibit_mask(&self) -> u64 {
        let mask = self.rt.authority.inhibit_mask();
        #[cfg(test)]
        let mask = mask | self.rt.recovery_test_inhibit_mask;
        mask
    }

    fn position_inhibits_into(&self, out: &mut [Option<AxisPositionInhibit>]) -> usize {
        self.rt.authority.inhibits(&self.motor_status, out)
    }

    fn isolated_axis_mask(&self) -> u64 {
        self.rt.authority.isolation_mask()
    }

    fn isolated_axes_into(&self, out: &mut [Option<AxisIsolationState>]) -> usize {
        self.rt.authority.isolations(&self.servo_ids, out)
    }

    fn rt_admission_metrics(&self) -> Option<RtAdmissionMetrics> {
        self.rt.schedule.enabled().then(|| self.rt.authority.metrics())
    }

    fn position_status_into(&self, out: &mut [u8]) -> usize {
        let n = out.len().min(self.motor_status.len());
        out[..n].copy_from_slice(&self.motor_status[..n]);
        n
    }

    fn begin_recovery_preseed(
        &mut self,
        authorization: RecoveryPreseedAuthorization,
    ) -> Option<Result<TorqueProgress, ArmDriverError>> {
        Some(self.rt_start_torque_inner(None, None, Some(authorization)))
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let count = out.len().min(self.servo_ids.len());
        for (axis, entry) in out.iter_mut().take(count).enumerate() {
            *entry = self.rt.sequence.evidence(axis);
        }
        count
    }

    fn feedback_round_stats(&self) -> Option<rt_contract::FeedbackRoundStats> {
        Some(self.rt.feedback_rounds)
    }

    fn startup_all_off_verified_since(&self, since: Instant) -> Option<Instant> {
        self.rt_all_off_verified_since(since)
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = self.axis_mask();
        let report = self.rt_output(mask, hold, true)?;
        let unsent = report.joint_status[..report.dof].iter().enumerate().fold(
            0u64,
            |bits, (axis, status)| match status {
                JointHoldStatus::SkippedOff
                | JointHoldStatus::Held
                | JointHoldStatus::HeldStaleTarget => bits,
                _ => bits | 1 << axis,
            },
        );
        Ok(match report.outcome {
            TxBatchOutcome::Expired { .. } => StopOutput::Stalled {
                axis: report.joint_status[..report.dof].iter()
                    .position(|&status| status == JointHoldStatus::UnheldTxFailed)
                    .or_else(|| report.joint_status[..report.dof].iter().position(|&status| status == JointHoldStatus::Queued))
                    .map_or(unsent.trailing_zeros() as u8, |axis| axis as u8),
            },
            _ if unsent != 0 => StopOutput::Deferred {
                unsent_mask: unsent,
            },
            _ => StopOutput::Sent {
                mask: report.joint_status[..report.dof].iter().enumerate().fold(
                    0u64,
                    |bits, (axis, state)| {
                        if matches!(
                            state,
                            JointHoldStatus::Held | JointHoldStatus::HeldStaleTarget
                        ) {
                            bits | 1 << axis
                        } else {
                            bits
                        }
                    },
                ),
            },
        })
    }
}

impl<T: Transport> BoundedTxExt for FeetechArmDriver<T> {
    fn set_enable_authority(&mut self, deadline: Option<Instant>, lease: Option<u64>) {
        self.rt.enable_authority = (deadline, lease);
    }

    fn set_disable_authority(&mut self, deadline: Option<Instant>, lease: Option<u64>) {
        self.rt.disable_authority = Some((deadline, lease));
    }

    fn set_requested_disable_context(&mut self, ctx: Option<RequestedDisableContext>) {
        self.rt.disable_keys.set_installed(ctx);
    }

    fn set_output_lease_gen(&mut self, lease: u64) {
        self.rt.output_lease = (lease != 0).then_some(lease);
    }

    fn last_target_tx_sent_mask(&self) -> u64 {
        self.rt.target_sent
    }

    fn discard_pending_tx(&mut self) {
        self.line.set_hold_owed(false);
        self.rt.hold_wait_since = None;
        self.rt.motion_wait_since = None;
    }
}

