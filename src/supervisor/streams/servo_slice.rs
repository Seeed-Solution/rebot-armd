//! Servo hold transitions, servo slice intake (off-RT & zero-allocation RT), and servo fault latching.

#[allow(unused_imports)]
use super::*;
#[allow(unused_imports)]
use super::super::*;

impl SupervisorInner {
    pub(in crate::supervisor) fn clear_blocked_hold(&mut self) {
        self.servo_blocked_hold = false;
        if self.motion_limit.as_ref().is_some_and(|l| l.reason == MotionLimitReason::Blocked) {
            self.motion_limit = None;
        }
    }

    /// Servo streaming found joint `joint` blocked: end the stream and hold the measured
    /// pose with torque on, without a Fault. The gripper keeps its command so that a held
    /// object is not released. A tracking error that persists in this hold latches the
    /// usual tracking Fault (the stream is no longer active).
    pub(in crate::supervisor) fn enter_servo_blocked_hold(&mut self, joint: usize, why: &str) {
        if !self.rt_executor_owned {
            tracing::warn!(
                "Joint {} blocked during servo streaming ({why}; cmd {:.3} meas {:.3} rad): stream stopped, holding position",
                joint + 1, self.commanded_positions[joint], self.measured_positions[joint]);
        }
        #[cfg(feature = "policy-runtime")]
        if self.policy_run.is_some() {
            if self.rt_executor_owned {
                self.terminate_policy_run_static(
                    "BLOCKED_HOLD",
                    "cancelled",
                    Some("BLOCKED_HOLD"),
                    Some("Joint blocked during policy streaming"),
                );
            } else {
                self.terminate_policy_run(
                    "BLOCKED_HOLD",
                    "cancelled",
                    Some("BLOCKED_HOLD"),
                    Some(format!("Joint {} blocked during policy streaming: {why}", joint + 1)),
                );
            }
        }
        self.jog_rt.pending_release_cause = Some("BLOCKED_HOLD");
        self.servo_hold(MotionLimitReason::Blocked, Some(joint));
    }

    /// Zero-allocation RT workspace refusal hold for `armd-control`: static codes & preallocated
    /// `WorkspaceViolationDetail` text (zero heap allocations, zero frees).
    pub(in crate::supervisor) fn enter_servo_keepout_hold_rt(&mut self, f: crate::chain::WorkspaceFailureRt) {
        #[cfg(feature = "policy-runtime")]
        if self.policy_run.is_some() {
            if self.rt_executor_owned {
                self.terminate_policy_run_static(
                    "WORKSPACE_HOLD",
                    "cancelled",
                    Some("WORKSPACE_HOLD"),
                    Some("Policy step violated workspace"),
                );
            } else {
                self.terminate_policy_run(
                    "WORKSPACE_HOLD",
                    "cancelled",
                    Some("WORKSPACE_HOLD"),
                    Some("Policy step violated workspace".to_string()),
                );
            }
        }
        self.jog_rt.pending_release_cause = Some("KEEPOUT_HOLD");
        self.servo_hold(MotionLimitReason::Workspace, None);
        if self.motion_limit.as_ref().is_some_and(|m| m.reason == MotionLimitReason::Workspace) {
            let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
            let mut detail_slot = self
                .workspace_violation
                .take()
                .or_else(|| self.workspace_violation_spare.take());
            if let Some(detail) = Self::ws_detail_mut_for_write(self.rt_executor_owned, &mut detail_slot) {
                if let Some((ws, cam)) = self.workspace_policy() {
                    if !self.rt_executor_owned
                        || bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false)
                    {
                        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp_in(
                            &self.config.arm_model,
                            ws,
                            cam,
                            self.config.tcp_offset,
                            &mut bufs,
                        );
                        eval.write_failure_detail_rt(&f, detail);
                        eval.recycle(&mut bufs);
                    } else {
                        crate::chain::WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f, detail);
                    }
                }
            }
            self.ws_eval_bufs = bufs;
            self.workspace_violation = detail_slot;
        }
    }

    /// Zero-allocation RT static-load refusal hold for `armd-control`: keeps the last accepted
    /// reference pose without committing a worsening intermediate step, drops any active servo
    /// target, and ends a live policy stream with `STATIC_LOAD_LIMIT`.
    pub(in crate::supervisor) fn enter_servo_static_load_hold_rt(&mut self) {
        #[cfg(feature = "policy-runtime")]
        if self.policy_run.is_some() {
            self.terminate_policy_run_static(
                "STATIC_LOAD_LIMIT",
                "failed",
                Some("STATIC_LOAD_LIMIT"),
                Some(crate::power::STATIC_LOAD_LIMIT_MSG),
            );
        }
        self.jog_rt.pending_release_cause = Some("STATIC_LOAD_HOLD");
        self.release_servo_target();
        self.servo_settled_ticks.fill(0);
        self.commanded_velocities.fill(0.0);
        copy_into(&mut self.target_positions, &self.commanded_positions);
        self.safety.mark_motion_finished();
        self.note_motion_limit(MotionLimitReason::Power, None);
    }

    /// Ensure a refused static-load update never leaves an active servo target worsening the load.
    pub(super) fn drop_worsening_servo_target_on_static_refusal(&mut self) {
        if self.servo_target.is_some() || self.has_tagged_servo_intent() {
            self.jog_rt.pending_release_cause = Some("STATIC_LOAD_HOLD");
            self.release_servo_target();
            self.servo_settled_ticks.fill(0);
            copy_into(&mut self.target_positions, &self.commanded_positions);
        }
    }

    pub(super) fn servo_hold(&mut self, reason: MotionLimitReason, joint: Option<usize>) {
        self.hold_measured_pose();
        self.note_motion_limit(reason, joint);
        self.servo_blocked_hold = true;
    }

    /// [`Self::servo`] from a slice: no allocation once the servo buffers hold a target
    /// (the latest-target path consumes through it).
    pub fn servo_slice(admitted: Admitted<'_>, targets_in: &[f32], epoch_id: u64) -> Result<(), SafetyError> {
        let prev_j7_stamp = admitted.inner.j7_admitted_stamp;
        let (this, proof) = admitted.consume()?;
        // Restore prior J7 stamp until validation succeeds AND the frame moves J7 while J7 is fresh.
        this.j7_admitted_stamp = prev_j7_stamp;
        let j7_gate = this.sample_pos_force_j7_gate();
        this.servo_slice_inner(targets_in, epoch_id, j7_gate, proof.stamp())
    }

    pub(super) fn servo_slice_inner(
        &mut self,
        targets_in: &[f32],
        epoch_id: u64,
        j7_gate: crate::supervisor::J7PosForceGate,
        stamp: crate::supervisor::AdmissionStamp,
    ) -> Result<(), SafetyError> {
        if self.is_doc_based_unqualified() {
            return Err(SafetyError::ClearFaultRejected(format!(
                "{}: {}",
                crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_CODE,
                crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_MESSAGE
            )));
        }
        if targets_in.len() > crate::model::MAX_MOTION_DOF { return self.servo_slice_oversized(targets_in.to_vec(), epoch_id); }
        let mut buf = [0.0f32; crate::model::MAX_MOTION_DOF];
        let targets = &mut buf[..targets_in.len()];
        targets.copy_from_slice(targets_in);
        #[cfg(feature = "policy-runtime")]
        if self.policy_run.is_some() || self.policy_loading {
            return Err(SafetyError::MotionBusy);
        }
        if self.mit_motion_blocked() { return Err(SafetyError::MotionBusy); }
        let (prev_cmd_j7, prev_tgt_j7) = self
            .config
            .gripper_index()
            .map(|g| {
                (
                    self.commanded_positions.get(g).copied().unwrap_or(0.0),
                    self.target_positions.get(g).copied().unwrap_or(0.0),
                )
            })
            .unwrap_or((0.0, 0.0));
        self.validate_and_filter_servo_targets_with_gate(targets, epoch_id, j7_gate)?;
        if self.servo_blocked_hold { self.clear_blocked_hold(); }

        // Only renew lease and motion frame timestamp AFTER command validation succeeds
        let now = Instant::now();
        if let Some(lease) = self.touch_active_lease_at(now) {
            lease.last_valid_motion_instant = Some(now);
        }
        self.last_motion_frame = now;

        // Gripper stall release check on reverse command (reusing the same single J7 freshness sample)
        self.release_gripper_stall_on_reverse_with_gate(targets, j7_gate);
        if !j7_gate.stale && self.frame_moves_j7(targets, prev_cmd_j7, prev_tgt_j7) {
            self.j7_admitted_stamp = Some(crate::driver::PosForceIntentStamp {
                stop_gen: stamp.stop_gen,
                estop_epoch: stamp.estop_epoch,
                lease_gen: stamp.lease_gen,
            });
        }

        let _ = self.safety.mark_motion_started();

        // 2. Store servo target for tick(dt) to step with actual dt and velocity limits
        copy_into(&mut self.target_positions, targets);
        self.set_servo_target(targets, 0);
        self.servo_stream_active = true;
        self.servo_settled_ticks.fill(0);

        Ok(())
    }

    /// Zero-allocation RT servo target intake (used by [`Self::consume_target_frame`]).
    /// Never allocates on either acceptance or refusal, samples J7 freshness at most once from
    /// Step 2's snapshot, and updates `j7_admitted_stamp` only when a fresh accepted frame moves J7.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn servo_slice_rt(
        admitted: Admitted<'_>,
        targets_in: &[f32],
        epoch_id: u64,
        kin_hash: u64,
        jog_armed: u64,
        jog_seq: u32,
        lease_generation: u64,
        frame_deadline: Instant,
    ) -> Result<(), crate::rt_core::mailbox::Refusal> {
        use crate::rt_core::mailbox::Refusal;
        let prev_j7_stamp = admitted.inner.j7_admitted_stamp;
        let (this, proof) = admitted
            .consume()
            .map_err(|e| Refusal::code(targets::safety_code(&e)))?;
        this.j7_admitted_stamp = prev_j7_stamp;
        if this.is_doc_based_unqualified() {
            return Err(Refusal::code(crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_CODE));
        }
        if targets_in.len() > crate::rt_core::mailbox::MAX_DOF {
            return Err(Refusal::code("SAFETY_ERROR"));
        }
        let mut buf = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let targets = &mut buf[..targets_in.len()];
        targets.copy_from_slice(targets_in);
        #[cfg(feature = "policy-runtime")]
        if this.policy_run.is_some() || this.policy_loading {
            return Err(Refusal::code("MOTION_BUSY"));
        }
        if this.mit_motion_blocked() {
            return Err(Refusal::code("MOTION_BUSY"));
        }
        let (prev_cmd_j7, prev_tgt_j7) = this
            .config
            .gripper_index()
            .map(|g| {
                (
                    this.commanded_positions.get(g).copied().unwrap_or(0.0),
                    this.target_positions.get(g).copied().unwrap_or(0.0),
                )
            })
            .unwrap_or((0.0, 0.0));
        let j7_gate = this.sample_pos_force_j7_gate();
        this.validate_and_filter_servo_targets_rt(targets, epoch_id, j7_gate)?;
        if this.servo_blocked_hold {
            this.clear_blocked_hold();
        }
        let now = Instant::now();
        if let Some(lease) = this.touch_active_lease_at(now) {
            lease.last_valid_motion_instant = Some(now);
        }
        this.last_motion_frame = now;
        this.release_gripper_stall_on_reverse_with_gate(targets, j7_gate);
        if !j7_gate.stale && this.frame_moves_j7(targets, prev_cmd_j7, prev_tgt_j7) {
            let stamp = proof.stamp();
            this.j7_admitted_stamp = Some(crate::driver::PosForceIntentStamp {
                stop_gen: stamp.stop_gen,
                estop_epoch: stamp.estop_epoch,
                lease_gen: stamp.lease_gen,
            });
        }
        let _ = this.safety.mark_motion_started();
        copy_into(&mut this.target_positions, targets);
        let inactivity_deadline = (jog_armed != 0)
            .then(|| (now + this.motion_frame_timeout).min(frame_deadline + this.motion_frame_timeout));
        this.set_servo_target_with_jog(
            targets,
            kin_hash,
            jog_armed,
            jog_seq,
            lease_generation,
            inactivity_deadline,
        );
        this.servo_stream_active = true;
        this.servo_settled_ticks.fill(0);
        Ok(())
    }

    /// More joints than a target frame carries: the same checks refuse it (dimension).
    pub(super) fn servo_slice_oversized(&mut self, mut targets: Vec<f32>, epoch_id: u64) -> Result<(), SafetyError> {
        #[cfg(feature = "policy-runtime")]
        if self.policy_run.is_some() || self.policy_loading {
            return Err(SafetyError::MotionBusy);
        }
        if self.mit_motion_blocked() { return Err(SafetyError::MotionBusy); }
        self.validate_and_filter_servo_targets(&mut targets, epoch_id)?;
        Err(SafetyError::DimensionMismatch { expected: self.config.dof, received: targets.len() })
    }

    /// An already infeasible state cannot satisfy both acceleration and joint
    /// limits. Latch a fault and retain holding torque; normal smoothing does
    /// not apply to this exceptional safety interruption.
    pub(in crate::supervisor) fn latch_servo_fault(&mut self, joint_idx: usize) {
        if self.rt_executor_owned {
            self.fail_live_policy_from_control_static(
                "SERVO_INFEASIBLE",
                "Joint has an infeasible servo braking state",
            );
        } else {
            self.fail_live_policy_from_control("SERVO_INFEASIBLE",
                format!("Joint {} has an infeasible servo braking state", joint_idx + 1));
        }
        let limit = &self.config.limits[joint_idx];
        let q = self.commanded_positions[joint_idx];
        let v = self.commanded_velocities[joint_idx];
        let detail = crate::safety::FaultDetail::formatted(FaultCode::ServoNoBrake, |buf| {
            let min = limit.min_position;
            let max = limit.max_position;
            let _ = if v.abs() <= 1e-3 && (q < min || q > max) {
                core::fmt::write(buf, format_args!(
                    "Joint '{}' reads {q:.3} rad, outside its profile limits [{min:.3}, {max:.3}] while the arm is still. Check the servo calibration (homing) or the profile limits, then restart armd.",
                    limit.name,
                ))
            } else {
                core::fmt::write(buf, format_args!(
                    "Joint '{}' has an invalid or infeasible servo braking state (q={q}, v={v}, limits=[{}, {}], vmax={}, amax={})",
                    limit.name, limit.min_position, limit.max_position, limit.max_velocity, limit.max_acceleration,
                ))
            };
        });
        self.release_servo_target();
        self.servo_settled_ticks.fill(0);
        self.clear_servo_ws_min_depths_rt();
        self.servo_stream_active = false;
        self.tracking.invalidate();
        self.active_trajectory = None;
        self.commanded_velocities.fill(0.0);
        crate::rt_core::scratch::copy_into(&mut self.target_positions, &self.commanded_positions);
        self.safety.latch(crate::safety::FaultKind::Other, detail);
    }
}
