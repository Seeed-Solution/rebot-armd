//! Owner-side transaction for one scheduled Feetech trajectory increment.

use super::*;
use crate::driver::rt_contract::ReleaseSchedule;
use crate::motion::{GripperStepState, PathStepState};
use crate::replay::accepted_step_state::ReplayStepState;

pub(in crate::supervisor) const SERVED_INTERVAL: f64 = 0.040;

pub(in crate::supervisor) struct MotionBaseline {
    positions: [f32; crate::model::MAX_MOTION_DOF],
    velocities: [f32; crate::model::MAX_MOTION_DOF],
}

impl MotionBaseline {
    fn from_owner(owner: &SupervisorInner) -> Self {
        let mut baseline = Self {
            positions: [0.0; crate::model::MAX_MOTION_DOF],
            velocities: [0.0; crate::model::MAX_MOTION_DOF],
        };
        let n = owner.config.dof;
        baseline.positions[..n].copy_from_slice(&owner.commanded_positions);
        baseline.velocities[..n].copy_from_slice(&owner.commanded_velocities);
        baseline
    }
}

#[allow(clippy::large_enum_variant)] // The checkpoints are bounded inline; the owner never boxes them.
enum Cursor {
    Quintic(f64),
    Path(PathStepState),
    Replay(ReplayStepState),
    Gripper(GripperStepState),
}

impl Cursor {
    fn capture(reference: &Reference) -> Option<Self> {
        Some(match reference {
            Reference::Quintic(traj) => Self::Quintic(traj.elapsed),
            Reference::Path(traj) => Self::Path(traj.step_state()),
            Reference::Replay(traj) => Self::Replay(traj.step_state()?),
            Reference::Gripper(traj) => Self::Gripper(traj.step_state()),
        })
    }

    fn install(self, reference: &mut Reference) {
        match (self, reference) {
            (Self::Quintic(elapsed), Reference::Quintic(q)) => q.elapsed = elapsed,
            (Self::Path(state), Reference::Path(path)) => path.set_step_state(state),
            (Self::Replay(state), Reference::Replay(replay)) => replay.set_step_state(state),
            (Self::Gripper(state), Reference::Gripper(gripper)) => gripper.set_step_state(state),
            _ => unreachable!("reference kind changed during accepted-step transaction"),
        }
    }

    fn same_kind(&self, reference: &Reference) -> bool {
        matches!(
            (self, reference),
            (Self::Quintic(_), Reference::Quintic(_))
                | (Self::Path(_), Reference::Path(_))
                | (Self::Replay(_), Reference::Replay(_))
                | (Self::Gripper(_), Reference::Gripper(_))
        )
    }
}

impl Stepped {
    fn action_step(&mut self) -> Option<&mut StepOut> {
        match self {
            Self::Action(out) | Self::Arm(out) | Self::Replay(out, ..) => Some(out),
            Self::Quintic(..) => None,
        }
    }

    fn commands<'a>(&'a self, point: &'a TrajectoryPoint) -> (&'a [f32], &'a [f32]) {
        match self {
            Self::Action(out) | Self::Arm(out) | Self::Replay(out, ..) => (&out.positions, &out.velocities),
            Self::Quintic(..) => (&point.positions, &point.velocities),
        }
    }
}

pub(in crate::supervisor) struct AcceptedStep {
    action_id: Option<u64>,
    seq: u64,
    stop: u64,
    lease: u64,
    cursor: Cursor,
    submitted: bool,
    sample: Stepped,
    point: TrajectoryPoint,
    gripper_hold: Option<(f32, f32)>,
    park_contact: bool,
}

impl AcceptedStep {
    fn still_authorized(&self, owner: &SupervisorInner) -> bool {
        owner.control_release_seq == self.seq
            && owner.current_stop_gen() == self.stop
            && owner.current_active_lease_gen() == self.lease
            && owner.safety.state().is_operational()
            && !owner.urgent_stop_unapplied()
            && !owner.disconnect_fence_blocks_output()
            && owner
                .active_trajectory
                .as_ref()
                .is_some_and(|active| active.action_id == self.action_id && self.cursor.same_kind(&active.reference))
    }
}

impl SupervisorInner {
    pub(in crate::supervisor) fn begin_feetech_motion_release(&mut self, schedule: Option<ReleaseSchedule>) {
        if !self.is_torqued || self.torque_transition.is_some() || self.disable_pending || !self.rt_executor_owned {
            self.feetech_motion_baseline = None;
        }
        if schedule.is_some() && self.feetech_motion_baseline.is_none() {
            self.feetech_motion_baseline = Some(MotionBaseline::from_owner(self));
        }
    }

    pub(in crate::supervisor) fn tick_reference_for_release(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        servo_dt: f64,
        dt: f64,
        feedback_fresh: bool,
        done: &mut Option<DeferredActionDone>,
    ) -> (RefStep, Option<AcceptedStep>) {
        self.jog_rt.stream_output_attempted = false;
        if schedule.is_none() && self.feetech_motion_baseline.is_none() {
            return (self.tick_step_reference(servo_dt, dt, feedback_fresh, done), None);
        }
        self.retire_feetech_inhibited_motion();
        let Some(schedule) = schedule else {
            let reference_stepped = self.active_trajectory.is_some();
            return (RefStep { reference_stepped, time_scale: self.motion_time_scale() }, None);
        };
        if self.active_trajectory.is_none() {
            return (self.tick_step_reference(servo_dt, dt, feedback_fresh, done), None);
        }
        if self.pending_normal_unload {
            self.last_heartbeat = Instant::now();
        } else {
            self.park_gripper_contact = false;
            self.park_release = None;
        }
        #[cfg(feature = "policy-runtime")]
        self.recheck_live_policy_authorization_rt();

        let native_ok = self.active_trajectory.as_ref().is_none_or(|a| match &a.reference {
            Reference::Gripper(grip) => self.read_driver_for_tick().is_some_and(|drv| {
                drv.fresh_joint_states_into(
                    &[grip.gripper_index],
                    Duration::from_millis(100),
                    &mut [crate::model::JointState::default(); 1],
                )
            }),
            Reference::Path(path) if path.settle.is_some() => self.feetech_native_fresh(Duration::from_millis(100)),
            Reference::Replay(replay) if replay.phase_name() == "settle" => {
                self.feetech_native_fresh(Duration::from_millis(100))
            }
            _ => true,
        });
        self.observe_feetech_contact(servo_dt, feedback_fresh && native_ok);
        let time_scale = self.motion_time_scale();
        let eligible = self.last_clock_now.is_some_and(|now| schedule.scheduled_at <= now && now < schedule.cutoff)
            && schedule.index % 2 == 0;
        let candidate = if eligible && native_ok && self.safety.state().is_operational() {
            self.stage_feetech_step(time_scale, feedback_fresh, done)
        } else {
            None
        };
        (RefStep { reference_stepped: true, time_scale }, candidate)
    }

    fn observe_feetech_contact(&mut self, dt: f64, feedback_fresh: bool) {
        let Some(Reference::Gripper(gripper)) = self.active_trajectory.as_mut().map(|a| &mut a.reference) else {
            return;
        };
        gripper.observe_step_contact(&StepCtx {
            dt,
            time_scale: 1.0,
            measured: &self.measured_positions,
            measured_velocities: &self.measured_velocities,
            commanded: &self.commanded_positions,
            commanded_velocities: &self.commanded_velocities,
            torques: &self.torques,
            loads: &self.loads,
            feedback_fresh,
            torque_feedback: self.driver_has_torque_feedback,
            load_feedback: self.driver_has_load_feedback,
            gripper_stalled: self.gripper_stalled,
            gripper_stall_sign: self.gripper_stall_sign,
            gripper_force_capped: self.gripper_stalled && self.gripper_force_capped,
        });
        self.gripper_last_contact = gripper.last_contact.or(self.gripper_last_contact);
    }

    fn stage_feetech_step(
        &mut self,
        time_scale: f64,
        feedback_fresh: bool,
        done: &mut Option<DeferredActionDone>,
    ) -> Option<AcceptedStep> {
        let active = self.active_trajectory.as_mut()?;
        let Some(before) = Cursor::capture(&active.reference) else {
            self.stop_motion();
            return None;
        };
        if let Reference::Gripper(gripper) = &mut active.reference {
            gripper.stage_learning();
        }
        let mut point = std::mem::take(&mut self.scratch.point);
        let mut step_buf = std::mem::take(&mut self.scratch.step_out);
        let (action_id, mut sample) = self.sample_timed_reference(
            SERVED_INTERVAL,
            SERVED_INTERVAL,
            time_scale,
            feedback_fresh,
            self.reference_j7_gate(),
            true,
            &mut point,
            &mut step_buf,
        )?;
        self.scratch.step_out = step_buf;
        let active = self.active_trajectory.as_mut().expect("sampler retains reference");
        let cursor = Cursor::capture(&active.reference).expect("sampled cursor remains bounded");
        before.install(&mut active.reference);

        if let Some(out) = sample.action_step().filter(|o| matches!(o.status, StepStatus::Failed { .. })) {
            let tracking_stall = matches!(out.status, StepStatus::Failed { code: "TRACKING_STALL", .. });
            // Failed safety checks retire on this owner tick, without presenting a new target.
            copy_into(&mut out.positions, &self.commanded_positions);
            out.velocities.fill(0.0);
            self.apply_timed_reference(Some((action_id, sample)), None, &mut point, true, done);
            if tracking_stall {
                // Subsequent scheduled Holds must preserve the measured stop set by failure handling.
                self.feetech_motion_baseline = Some(MotionBaseline::from_owner(self));
            }
            self.scratch.point = point;
            return None;
        }

        let previous_hold = self.gripper_motion_hold;
        let previous_contact = self.park_gripper_contact;
        match &mut sample {
            Stepped::Quintic(..) => self.gripper_hold_filter(&mut point.positions, &mut point.velocities),
            Stepped::Arm(out) | Stepped::Replay(out, ..) => {
                self.gripper_hold_filter(&mut out.positions, &mut out.velocities);
            }
            Stepped::Action(_) => {}
        }
        let gripper_hold = std::mem::replace(&mut self.gripper_motion_hold, previous_hold);
        let park_contact = std::mem::replace(&mut self.park_gripper_contact, previous_contact);
        let (q, dq) = match &mut sample {
            Stepped::Quintic(..) => (&mut point.positions, &mut point.velocities),
            Stepped::Action(out) | Stepped::Arm(out) | Stepped::Replay(out, ..) => {
                (&mut out.positions, &mut out.velocities)
            }
        };
        self.gripper_lead_cap_into(q, dq);
        let ceiling = self.power.static_ceiling_a;
        let valid = self.feetech_step_within_limits(q, dq, false) && self.check_static_load_admission(q).is_ok();
        self.power.static_ceiling_a = ceiling;
        if !valid {
            if let Some(out) = sample.action_step() {
                self.scratch.step_out = std::mem::take(out);
            }
            self.scratch.point = point;
            self.stop_motion();
            return None;
        }
        Some(AcceptedStep {
            action_id,
            seq: self.control_release_seq,
            stop: self.current_stop_gen(),
            lease: self.current_active_lease_gen(),
            cursor,
            submitted: false,
            sample,
            point,
            gripper_hold,
            park_contact,
        })
    }

    fn feetech_step_within_limits(&self, q: &[f32], v: &[f32], streaming: bool) -> bool {
        let Some(accepted) = self.feetech_motion_baseline.as_ref() else {
            return false;
        };
        let dof = self.config.dof;
        let dt = SERVED_INTERVAL as f32;
        q.len() == dof
            && v.len() == dof
            && self.config.limits.iter().enumerate().all(|(i, lim)| {
                let (q, v) = (q[i], v[i]);
                let prev_q = accepted.positions[i];
                let prev_v = accepted.velocities[i];
                let spread = lim.max_acceleration * dt + 2.5e-4;
                let mut max_velocity = lim.max_velocity;
                if streaming {
                    max_velocity = max_velocity.min(2.0);
                    if Some(i) != self.config.gripper_index() {
                        if let Some(cap) =
                            self.config.servo_max_velocity.as_ref().and_then(|caps| caps.get(i).copied().flatten())
                        {
                            max_velocity = max_velocity.min(cap);
                        }
                    }
                }
                let implied_v = (q - prev_q) / dt;
                q.is_finite()
                    && v.is_finite()
                    && (lim.min_position..=lim.max_position).contains(&q)
                    && v.abs().max(implied_v.abs()) <= max_velocity + 2.5e-4
                    && (v - prev_v).abs().max((implied_v - prev_v).abs()) <= spread
            })
    }

    fn restore_feetech_anchor(&mut self) {
        self.jog_rt.working_tag = None;
        if let Some(accepted) = &self.feetech_motion_baseline {
            self.commanded_positions.copy_from_slice(&accepted.positions[..self.config.dof]);
            copy_into(&mut self.target_positions, &self.commanded_positions);
        }
        self.commanded_velocities.fill(0.0);
        self.commanded_accelerations.fill(0.0);
    }

    fn restore_feetech_stream(&mut self) {
        self.restore_feetech_anchor();
        if let Some(accepted) = &self.feetech_motion_baseline {
            self.commanded_velocities.copy_from_slice(&accepted.velocities[..self.config.dof]);
        }
        copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
        self.servo_settled_ticks.fill(0);
    }

    pub(in crate::supervisor) fn retire_feetech_inhibited_motion(&mut self) {
        let has_motion = self.active_trajectory.is_some()
            || self.servo_stream_active
            || self.servo_target.is_some()
            || self.gripper_stream_target.is_some()
            || self.pending_normal_unload;
        if !has_motion {
            return;
        }
        let causal_loss = self.read_driver_for_tick().and_then(|drv| {
            let ext = drv.rt_ext()?;
            (ext.position_inhibit_mask() != 0).then_some(drv.reported_torque_loss_sample_seq())
        });
        if let Some(seq) = causal_loss {
            self.reported_torque_loss_from_motion |=
                seq.is_some_and(|seq| seq != 0 && Some(seq) != self.reported_torque_loss_last_sample_seq);
            self.stop_motion();
            self.commanded_velocities.fill(0.0);
            self.commanded_accelerations.fill(0.0);
            self.tracking.invalidate();
            self.safety.mark_motion_finished();
        }
    }

    pub(in crate::supervisor) fn service_feetech_isolated_hold(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        dt: f64,
        gravity_output_enabled: bool,
    ) -> Option<TickOutput> {
        let slot = schedule?;
        if !self.stopped_hold_eligible() {
            return None;
        }
        let isolated = self.read_driver_for_tick()?.rt_ext()?.isolated_axis_mask();
        if isolated == 0 {
            return None;
        }
        if slot.index % 2 != 0 {
            return Some(TickOutput::None);
        }
        let moving = self.active_trajectory.is_some()
            || self.servo_target.is_some()
            || self.servo_stream_active
            || self.gripper_stream_target.is_some();
        Some(self.service_measured_hold(dt, gravity_output_enabled, false, isolated, !moving))
    }

    pub(in crate::supervisor) fn write_untracked_output(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        candidate: Option<&mut AcceptedStep>,
        servo_dt: f64,
        gravity_output_enabled: bool,
    ) -> TickOutput {
        if schedule.is_none() && self.feetech_motion_baseline.is_some() {
            return TickOutput::None;
        }
        if let Some(schedule) = schedule {
            if schedule.index % 2 != 0 {
                return TickOutput::None;
            }
            if candidate.is_none() {
                if self.active_trajectory.is_some() {
                    return TickOutput::None;
                }
                if self.servo_target.is_none() && !self.servo_stream_active && self.gripper_stream_target.is_none() {
                    self.restore_feetech_anchor();
                    let output = self.service_measured_hold(servo_dt, gravity_output_enabled, true, 0, false);
                    if matches!(&output, TickOutput::Complete { is_hold: true, .. })
                        && self.measured_hold.owner_hold_mask == (1u64 << self.config.dof) - 1
                    {
                        if let Some(accepted) = self.feetech_motion_baseline.as_mut() {
                            accepted.velocities.fill(0.0);
                        }
                    }
                    return output;
                }
                if !self.feetech_step_within_limits(&self.commanded_positions, &self.commanded_velocities, true) {
                    self.restore_feetech_stream();
                    return TickOutput::None;
                }
            }
        }
        if candidate.as_ref().is_some_and(|step| !step.still_authorized(self)) {
            return TickOutput::None;
        }
        let served = candidate.is_some();
        let mut targets = std::mem::take(&mut self.scratch.targets);
        targets.clear();
        let (q, v) = candidate.map_or((&self.commanded_positions[..], &self.commanded_velocities[..]), |step| {
            step.submitted = true;
            step.sample.commands(&step.point)
        });
        targets.extend(q.iter().zip(v).enumerate().map(|(i, (&position, &velocity))| JointTarget {
            position,
            velocity: Some(velocity),
            torque: if gravity_output_enabled { self.gravity_torques_ramped.get(i).copied() } else { Some(0.0) },
            kp: None,
            kd: None,
        }));
        self.scratch.targets = targets;
        let mut output = self.write_output_scratch(if served { SERVED_INTERVAL } else { servo_dt });
        if schedule.is_some() {
            if let TickOutput::Complete { is_hold: false, sent_mask, .. } = &mut output {
                *sent_mask = self.read_driver_for_tick().map_or(0, |drv| drv.tx().last_target_tx_sent_mask());
                let full_mask = self.full_dof_mask();
                if (*sent_mask & full_mask) == full_mask {
                    if let Some(accepted) = self.feetech_motion_baseline.as_mut() {
                        for (i, target) in self.scratch.targets.iter().enumerate() {
                            accepted.positions[i] = target.position;
                            accepted.velocities[i] = target.velocity.unwrap_or(0.0);
                        }
                    }
                    if !served {
                        self.record_jog_echo_from_targets();
                    }
                }
            }
        }
        output
    }

    pub(in crate::supervisor) fn reconcile_feetech_step(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        candidate: Option<AcceptedStep>,
        output: &TickOutput,
        done: &mut Option<DeferredActionDone>,
    ) {
        if schedule.is_some() {
            self.retire_feetech_inhibited_motion();
        }
        if candidate.is_none()
            && schedule.is_some_and(|release| release.index % 2 == 0)
            && self.safety.state().is_operational()
            && (self.servo_target.is_some() || self.gripper_stream_target.is_some() || self.servo_stream_active)
        {
            let paid = matches!(output, TickOutput::Complete { is_hold: false, sent_mask, .. }
                if *sent_mask == (1u64 << self.config.dof) - 1);
            if !paid {
                self.restore_feetech_stream();
            } else if self.servo_target.is_some() && self.servo_settled_ticks.iter().all(|&ticks| ticks >= 2) {
                self.finish_servo_reference();
            }
        }
        let Some(candidate) = candidate else { return };
        let mask = (1u64 << self.config.dof) - 1;
        let accepted = candidate.submitted
            && candidate.still_authorized(self)
            && matches!(output, TickOutput::Complete { is_hold: false, sent_mask, .. } if *sent_mask == mask);
        let AcceptedStep { action_id, cursor, mut sample, mut point, gripper_hold, park_contact, .. } = candidate;
        if accepted {
            let q = sample.commands(&point).0;
            let _ = self.check_static_load_admission_commit(q);
            copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
            self.gripper_motion_hold = gripper_hold;
            self.park_gripper_contact = park_contact;
            self.gripper_ref_prev = self.gripper_reference_active();
            self.gripper_ref_done = false;
            self.gripper_ref_holding = false;
            let active = self.active_trajectory.as_mut().expect("accepted reference remains installed");
            cursor.install(&mut active.reference);
            if let Reference::Gripper(gripper) = &mut active.reference {
                gripper.commit_learning_step();
            }
            let next_leg_started = active.first_leg_ended() && active.start_then();
            if next_leg_started {
                if let Stepped::Quintic(finished, _) = &mut sample {
                    *finished = false;
                }
            }
            let approach_started = next_leg_started.then_some(action_id).flatten();
            let learned = self.take_reference_gripper_effects(true);
            self.publish_reference_gripper_learning(learned);
            self.apply_timed_reference(Some((action_id, sample)), approach_started, &mut point, true, done);
            copy_into(&mut self.target_positions, &self.commanded_positions);
            for i in 0..self.config.dof {
                self.commanded_accelerations[i] =
                    (self.commanded_velocities[i] - self.last_commanded_velocities[i]) / SERVED_INTERVAL as f32;
            }
            copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
        } else if let Some(out) = sample.action_step() {
            self.scratch.step_out = std::mem::take(out);
        }
        self.scratch.point = point;
    }
}

#[cfg(feature = "testing")]
impl SupervisorInner {
    /// Runs a managed owner release on a fake clock without changing production driver admission.
    #[doc(hidden)]
    pub fn testing_tick_feetech_release(
        &mut self,
        schedule: ReleaseSchedule,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> f64 {
        use crate::rt_core::executor::{driver_release, ControlThreadGuard};
        assert!(
            self.rt_executor_owned
                && self.config.feetech.is_some()
                && self.driver.as_ref().is_some_and(|drv| drv.is_exclusive())
        );
        let _thread = ControlThreadGuard::enter();
        let release_deadline = schedule.scheduled_at + Duration::from_millis(20);
        let mut budget = crate::rt_core::budget::ReleaseBudget::new(
            self.control_release_seq.wrapping_add(1).max(1),
            schedule.scheduled_at,
            release_deadline,
            crate::rt_core::ops::RX_FRAME_BUDGET,
            self.release_tx_budget_limit(),
        );
        budget.schedule = Some(schedule);
        self.poll_hardware_with_budget_and_clock(&mut budget, now_fn);
        let timestamp = self.tick_control_with_clock(0.020, now_fn, release_deadline);
        if let Some(mut release) = self.core.adapter_release.take() {
            let drv = self.driver.as_mut().and_then(|slot| slot.as_exclusive_mut()).expect("exclusive release driver");
            let cutoff = drv.clock_now() + schedule.cutoff.saturating_duration_since(now_fn());
            let _ = driver_release::service_post_output(
                drv,
                &mut release,
                (budget.rx_remaining(), budget.tx_remaining()),
                Some(cutoff),
            );
            driver_release::end_driver_release(drv);
            self.reconcile_protective_enable_disarm();
        }
        timestamp
    }
}
