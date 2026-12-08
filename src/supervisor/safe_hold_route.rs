use super::*;
use super::shutdown::CheckedEstopAck;
use crate::model::{ArmObservation, EnableState, SafeHoldObservation, SafeHoldTorqueEvidence};
use crate::rt_core::publish::{SampleMeta, Snapshot};
use crate::rt_core::safe_hold::{SafeHoldControl, SafeHoldSample};
use crate::rt_core::urgent::{UrgentStop, UrgentStopOutcome};

#[derive(Clone)]
pub(crate) struct SafeHoldRoute {
    control: Arc<SafeHoldControl>,
    owner: crate::model::EffectiveOwner,
    owner_reason: crate::model::OwnerReason,
}

/// Non-RT ownership code publishes the control and metadata together under
/// the writer mutex. The API reads a single cached Arc.
pub(super) struct SafeHoldRouting {
    route: Option<SafeHoldRoute>,
    detached: bool,
}

impl SafeHoldRouting {
    pub(super) fn legacy(control: Arc<SafeHoldControl>) -> Self {
        Self {
            route: Some(SafeHoldRoute {
                control,
                owner: crate::model::EffectiveOwner::Legacy,
                owner_reason: crate::model::OwnerReason::Default,
            }),
            detached: false,
        }
    }
}

pub(super) struct SafeHoldRoutingUpdate<'a> {
    supervisor: &'a ArmSupervisor,
    writer: std::sync::MutexGuard<'a, WriterEndpoint>,
}

impl std::ops::Deref for SafeHoldRoutingUpdate<'_> {
    type Target = WriterEndpoint;

    fn deref(&self) -> &WriterEndpoint {
        &self.writer
    }
}

impl std::ops::DerefMut for SafeHoldRoutingUpdate<'_> {
    fn deref_mut(&mut self) -> &mut WriterEndpoint {
        &mut self.writer
    }
}

impl Drop for SafeHoldRoutingUpdate<'_> {
    fn drop(&mut self) {
        let owner = self.supervisor.effective_owner();
        let owner_reason = self.supervisor.owner_reason();
        let (control, detached) = match &*self.writer {
            WriterEndpoint::DetachedSafeHold { safe_hold, .. } => (Some(safe_hold.clone()), true),
            WriterEndpoint::Executor(handle) => (Some(handle.safe_hold_control()), false),
            WriterEndpoint::Legacy { safe_hold, .. } => (Some(safe_hold.clone()), false),
            WriterEndpoint::Transferring => (None, false),
        };
        self.supervisor.safe_hold_routing.store(Arc::new(SafeHoldRouting {
            route: control.map(|control| SafeHoldRoute { control, owner, owner_reason }),
            detached,
        }));
    }
}

/// At most one unacknowledged SAFE-HOLD Stop receipt per connection.
#[derive(Default)]
pub(crate) struct SafeHoldStopReceipts {
    pending: std::sync::Mutex<Option<(std::sync::Weak<SafeHoldControl>, u64)>>,
}

impl SafeHoldStopReceipts {
    pub(crate) fn request(&self, control: &Arc<SafeHoldControl>) -> u64 {
        let mut pending = self.pending.lock().unwrap_or_else(|e| e.into_inner());
        let endpoint = Arc::downgrade(control);
        if let Some((previous, sequence)) = pending.as_ref() {
            if previous.ptr_eq(&endpoint)
                && control.endpoint.latest().is_none_or(|s| s.stop_applied < *sequence)
            {
                return *sequence;
            }
        }
        let sequence = control.endpoint.stops.request();
        *pending = Some((endpoint, sequence));
        sequence
    }
}

pub(super) const WRITER_EXITED: &str =
    "The SAFE-HOLD writer exited. Support the arm before restarting armd.";

impl ArmSupervisor {
    pub(super) fn writer_marked_exited(&self) -> bool {
        self.safe_hold_routing
            .load()
            .route
            .as_ref()
            .is_some_and(|route| route.control.is_exited())
    }

    pub(super) fn detached_writer_exited(&self) -> bool {
        let routing = self.safe_hold_routing.load();
        routing.route.as_ref().is_some_and(|route| {
            route.control.is_exited() && (routing.detached || route.control.is_active())
        })
    }

    pub(super) fn update_safe_hold_routing(&self) -> SafeHoldRoutingUpdate<'_> {
        SafeHoldRoutingUpdate {
            supervisor: self,
            writer: self.active_writer.lock().unwrap_or_else(|e| e.into_inner()),
        }
    }

    pub(crate) fn safety_route(&self) -> Option<SafeHoldRoute> {
        use crate::model::EffectiveOwner;

        let routing = self.safe_hold_routing.load();
        let route = routing.route.as_ref()?;
        let owner = self.effective_owner();
        if owner == EffectiveOwner::Transferring || route.control.is_exited() {
            return None;
        }
        // Legacy detaches using the same preallocated control even if its
        // release cannot publish a new routing snapshot.
        let legacy_detached = owner == EffectiveOwner::Failed
            && route.owner == EffectiveOwner::Legacy
            && route.control.is_active();
        if legacy_detached || (owner == route.owner && (routing.detached || route.control.is_active())) {
            Some(SafeHoldRoute { owner, ..route.clone() })
        } else {
            None
        }
    }

    fn render_hold_observation(
        &self,
        route: &SafeHoldRoute,
        sample: Option<SafeHoldSample>,
        now: Instant,
    ) -> ArmObservation {
        let hold = &route.control;
        let sample_valid = sample.is_some_and(|s| now <= s.at + s.period * 2);
        let mut obs = self.blank_observation();
        obs.timestamp = sample
            .map_or(now, |s| s.at)
            .saturating_duration_since(self.hub.boot_instant())
            .as_secs_f64();
        obs.safety_state = SafetyState::EStop;
        obs.epoch_id = self.estop_epoch();
        obs.is_torqued = sample.is_none_or(|s| !sample_valid || s.is_torqued_at(now));
        obs.effective_owner = route.owner;
        obs.owner_reason = route.owner_reason;
        let mut diag = SafeHoldObservation {
            reason: hold.reason(),
            writer_sequence: sample.map_or(0, |s| s.tick),
            sample_age_ms: sample.map(|s| millis(now.saturating_duration_since(s.at))),
            sample_valid,
            unheld_axis_mask: self.hub.service_identity().map_or(0, |id| {
                (1u64 << id.dof.min(crate::rt_core::mailbox::MAX_DOF)) - 1
            }),
            stop_requested: hold.endpoint.stops.current(),
            estop_requested: self.estop_state.requested_count(),
            torque_unproven: hold.torque_unproven(),
            ..SafeHoldObservation::default()
        };
        if let Some(sample) = sample {
            let env = self.hub.prep_env();
            let joint_names = env.as_ref().map(|e| e.config.joint_names.as_slice()).unwrap_or(&[]);
            let gripper_index = env.as_ref().and_then(|e| e.config.gripper_index());
            Self::apply_hold_sample(&mut obs, &mut diag, sample, now, joint_names, gripper_index);
        }
        let (fault_code, repair_text) = safe_hold_fault(diag.reason);
        obs.fault = Some(crate::safety::FaultInfo {
            code: fault_code,
            message: crate::safety::BoundedText::new(repair_text),
            recoverable: false,
        });
        obs.faults.push_unique(fault_code);
        if diag.thermal_tripped {
            obs.faults.push_unique(crate::safety::FaultCode::ThermalTrip);
        }
        if diag.bus_loss {
            obs.faults.push_unique(crate::safety::FaultCode::BusLoss);
        }
        obs.safe_hold = Some(diag);
        obs
    }

    pub(super) fn safe_hold_snapshot(&self, route: &SafeHoldRoute) -> Arc<Snapshot> {
        let sample = route.control.endpoint.latest();
        let now = Instant::now();
        let at = sample.map_or(now, |s| s.at);
        let valid_until = sample.map_or(at, |s| s.at + s.period * 2);
        let obs = self.render_hold_observation(route, sample, now);
        let epoch = obs.epoch_id;
        let tick = sample.map_or(0, |s| s.tick);
        let mut previous = self.hub.latest().as_deref().cloned();
        let mut rt = previous
            .as_mut()
            .map_or_else(Default::default, |s| std::mem::take(&mut s.rt));
        rt.owner.control_release_seq = tick;
        rt.owner.feedback_valid = obs.feedback_valid;
        rt.owner.is_torqued = obs.is_torqued;
        rt.owner.motion_active = false;
        rt.owner.gravity_comp_active = false;
        rt.owner.policy_busy = false;
        rt.owner.calibration_busy = false;
        rt.owner.handover_settling = false;
        rt.owner.zero_check_persisting = false;
        rt.owner.held = None;
        rt.owner.macro_state = Default::default();
        #[cfg(not(target_arch = "wasm32"))]
        {
            // Mode-switch waiters still need the published terminal outcome
            // after an ambiguous handover. Only a running flag is stale.
            rt.owner.mode_switch = rt.owner.mode_switch.filter(|mode| !mode.running);
        }
        rt.owner.collision_hold = false;
        rt.owner.pending_rearm = false;
        rt.owner.pending_normal_unload = false;
        rt.owner.watchdog_park_active = false;
        rt.calibration_busy = false;
        rt.holding_after_clear = false;
        rt.watchdog_park_pending_gen = 0;
        rt.watchdog_park_pending_attempt = 0;
        rt.commanded_positions.clear();
        rt.commanded_velocities.clear();
        rt.owner.active_lease_present = false;
        rt.owner.authority.epoch = epoch;
        rt.owner.authority.lease_generation = 0;
        rt.lease_generation = 0;
        rt.positions.clone_from(&obs.positions);
        rt.velocities.clone_from(&obs.velocities);
        rt.feedback_instants.clear();
        rt.feedback_seqs.clear();
        rt.feedback_queue_bounds.clear();
        rt.stop_generation = rt.stop_generation
            .max(self.stop_generation())
            .max(previous.as_ref().map_or(0, |s| s.owner.stop_generation));
        rt.owner.authority.stop_generation = rt.stop_generation;
        if let Some(s) = sample {
            rt.feedback_instants.extend(
                s.ages[..s.dof]
                    .iter()
                    .map(|age| age.and_then(|age| s.at.checked_sub(age))),
            );
            rt.feedback_seqs.extend_from_slice(&s.sequences[..s.dof]);
        }
        if let Some(identity) = self.hub.service_identity() {
            rt.owner.arm = identity.arm;
            rt.owner.boot = identity.boot;
            rt.boot_id = identity.boot;
            rt.owner.tool_digest_hash = identity.tool_digest_hash;
            rt.owner.calibration_revision = identity.calibration_revision;
        }
        let mut owner = previous.as_ref().map_or_else(Default::default, |s| s.owner);
        owner.control_frequency_hz = self.control_frequency_hz;
        owner.epoch = epoch;
        owner.is_torqued = obs.is_torqued;
        owner.motion_active = false;
        owner.disable_pending = false;
        owner.torque_transition_pending = false;
        owner.handover_settling = false;
        owner.calibration_busy = false;
        owner.gravity_comp_active = false;
        owner.commanded_positions.fill(0.0);
        owner.residual_torques = None;
        owner.e_stop_latched = true;
        owner.safety_stopped = true;
        owner.safety_recoverable = false;
        owner.lease_generation = 0;
        owner.lease_owner = None;
        owner.lease_owner_conn_id = 0;
        owner.lease_label = None;
        owner.lease_expires_at = None;
        owner.stop_generation = rt.stop_generation;
        Arc::new(Snapshot {
            meta: SampleMeta {
                seq: tick,
                generation: previous.as_ref().map_or(0, |s| s.meta.generation),
                sampled_at: at,
                valid_until,
            },
            obs,
            owner,
            rt,
            policy_diag_seq: 0,
            action_diag_seq: 0,
        })
    }

    fn apply_hold_sample(
        obs: &mut ArmObservation,
        diag: &mut SafeHoldObservation,
        sample: SafeHoldSample,
        now: Instant,
        joint_names: &[String],
        gripper_index: Option<usize>,
    ) {
        use crate::driver::{rt_contract::TorqueReg, STOPPED_DISABLE_FEEDBACK_MAX_AGE};
        obs.driver_capabilities = sample.capabilities;
        obs.can = if diag.sample_valid { sample.can } else { None };
        obs.loads = sample.loads.map(|loads| loads[..sample.dof].to_vec());
        for (i, s) in sample.states[..sample.dof].iter().enumerate() {
            obs.positions.push(s.position);
            obs.velocities.push(s.velocity);
            obs.torques.push(s.torque);
            obs.temperatures.push(s.temperature);
            let instant = sample.ages[i].and_then(|age| sample.at.checked_sub(age));
            obs.feedback_age_ms
                .push(instant.map(|at| millis(now.saturating_duration_since(at))));
            let axis = sample.torque[i];
            diag.torque_evidence.push(SafeHoldTorqueEvidence {
                state: match axis.state {
                    TorqueReg::On => EnableState::Enabled,
                    TorqueReg::Off => EnableState::Disabled,
                    TorqueReg::Unknown => EnableState::Unknown,
                },
                age_ms: axis.at.map(|at| millis(now.saturating_duration_since(at))),
                request_sequence: axis.request_seq,
                last_torque_tx_sequence: axis.last_torque_tx_seq,
                reads: axis.reads,
            });
        }
        diag.feedback_sequences
            .extend_from_slice(&sample.sequences[..sample.dof]);
        diag.held_axis_mask = sample.held_mask;
        diag.unheld_axis_mask = ((1u64 << sample.dof) - 1) & !sample.held_mask;
        diag.thermal_tripped = sample.thermal;
        diag.thermal_disable_confirmed = sample.thermal_disable_confirmed;
        diag.bus_loss = sample.bus_loss;
        diag.torque_unproven = sample.torque_unproven;
        diag.stop_applied = sample.stop_applied;
        diag.estop_applied = sample.estop_applied;
        diag.inhibited_axis_mask = sample.inhibited_mask;
        diag.isolated_axis_mask = sample.isolated_mask;
        diag.holding_unconfirmed = sample.holding_unconfirmed;
        crate::supervisor::position_inhibit::populate_safe_hold_inhibit_fields(
            obs,
            &sample,
            now,
            joint_names,
            gripper_index,
        );
        obs.feedback_valid = diag.sample_valid
            && sample.feedback_valid
            && sample.ages[..sample.dof].iter().all(|age| {
                age.is_some_and(|age| {
                    age.saturating_add(now.saturating_duration_since(sample.at))
                        <= STOPPED_DISABLE_FEEDBACK_MAX_AGE
                })
            });
        obs.enable_state = if diag
            .torque_evidence
            .iter()
            .any(|a| a.state == EnableState::Enabled)
        {
            EnableState::Enabled
        } else if obs.is_torqued {
            EnableState::Unknown
        } else {
            EnableState::Disabled
        };
        if !diag.sample_valid {
            obs.enable_state = EnableState::Unknown;
        }
    }

    pub(crate) fn observation_elapsed(&self) -> f64 {
        self.hub.boot_instant().elapsed().as_secs_f64()
    }

    pub(crate) fn safe_hold_poll_period(&self) -> Duration {
        (self.wait_bound() / 2).max(Duration::from_millis(1))
    }

    pub(crate) fn safe_hold_observation(&self) -> Option<ArmObservation> {
        let route = self.safety_route()?;
        let sample = route.control.endpoint.latest();
        Some(self.render_hold_observation(&route, sample, Instant::now()))
    }

    pub(super) async fn wait_safe_hold_estop(
        &self,
        route: SafeHoldRoute,
        req: u64,
    ) -> Result<CheckedEstopAck, ArmError> {
        // Executor acknowledgements already pinned before the handover retain
        // their original epoch. Pending requests follow the SAFE-HOLD writer.
        let prior = self
            .estop_reg
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .handoff_to_safe_hold(req);
        if let Some(result) = prior {
            return result.map(CheckedEstopAck::from_owner);
        }
        let bound = self.hold_ack_bound(&route);
        self.wait_hold_sample(&route, bound, |s| s.estop_applied >= req).await
            .map(|_| CheckedEstopAck::from_safe_hold_sample(self.estop_epoch()))
            .ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "ESTOP_UNCONFIRMED".into(),
                message: if route.control.is_exited() {
                    WRITER_EXITED.into()
                } else { format!(
                    "E-stop is latched. SAFE-HOLD did not confirm a hold within {} ms. The writer may have stalled or lost bus communication. Support the arm and cut arm power.",
                    millis(bound)
                ) },
            })
    }

    #[cfg(test)]
    pub(crate) async fn stop_in_safe_hold(
        &self,
        route: SafeHoldRoute,
        stop: UrgentStop,
        authenticated: bool,
    ) -> Result<UrgentStopOutcome, ArmError> {
        self.stop_in_safe_hold_with_receipts(route, stop, authenticated, &SafeHoldStopReceipts::default(), |_, _, _| {}).await
    }

    pub(crate) async fn stop_in_safe_hold_with_receipts(
        &self,
        route: SafeHoldRoute,
        stop: UrgentStop,
        authenticated: bool,
        receipts: &SafeHoldStopReceipts,
        on_applied: impl FnOnce(u64, u64, bool),
    ) -> Result<UrgentStopOutcome, ArmError> {
        if !authenticated {
            return Err(ArmError::Rejected {
                status: 403,
                code: "AUTH_REQUIRED".into(),
                message: "Authentication required for Stop in SAFE-HOLD".into(),
            });
        }
        if !stop.request_id_valid {
            return Ok(UrgentStopOutcome::InvalidRequestId);
        }
        let epoch = self.estop_epoch();
        if let Some(message) = stop.body_error {
            return Ok(UrgentStopOutcome::InvalidBody { message, epoch });
        }
        let generation = receipts.request(&route.control);
        on_applied(epoch, self.stop_generation(), true);
        let sample = self
            .wait_hold_sample(&route, self.hold_ack_bound(&route), |s| {
                s.stop_applied >= generation
            })
            .await
            .ok_or_else(|| ArmError::Rejected {
                status: 503,
                code: "STOP_UNCONFIRMED".into(),
                message: if route.control.is_exited() {
                    WRITER_EXITED
                } else {
                    "The SAFE-HOLD writer did not acknowledge Stop. Check writer and bus status. If holding cannot be confirmed, support the arm and cut arm power."
                }.into(),
            })?;
        Ok(UrgentStopOutcome::Applied {
            stop_generation: generation,
            applied_to_motion: false,
            epoch,
            safety_state: Arc::new(SafetyState::EStop),
            is_torqued: sample.is_torqued_at(Instant::now()),
            control_mode_gravity_comp: false,
        })
    }

    fn hold_ack_bound(&self, route: &SafeHoldRoute) -> Duration {
        let sample = route.control.endpoint.latest();
        let tick_bound = sample.map_or_else(|| self.wait_bound(), |s| s.period * 2);
        // Include the observed hold/output finalization high-water mark. Before a
        // measurement, reserve one period for TX and scheduling. The actual
        // end-to-end bound on SG2002 still needs measurement.
        let tail = sample.map_or(Duration::ZERO, |s| s.hold_tail_max);
        tick_bound + crate::rt_core::ops::RX_TIME_BUDGET + tail.max(tick_bound / 2)
    }

    async fn wait_hold_sample(
        &self,
        route: &SafeHoldRoute,
        bound: Duration,
        applied: impl Fn(crate::rt_core::safe_hold::SafeHoldSample) -> bool,
    ) -> Option<crate::rt_core::safe_hold::SafeHoldSample> {
        let deadline = tokio::time::Instant::now() + bound;
        loop {
            if let Some(sample) = route.control.endpoint.latest().filter(|s| applied(*s)) {
                return Some(sample);
            }
            if route.control.is_exited() || tokio::time::Instant::now() >= deadline {
                return None;
            }
            tokio::time::sleep_until(
                deadline.min(tokio::time::Instant::now() + Duration::from_millis(1)),
            )
            .await;
        }
    }
}

fn millis(duration: Duration) -> u64 {
    duration.as_millis().try_into().unwrap_or(u64::MAX)
}

fn safe_hold_fault(
    reason: crate::model::SafeHoldReason,
) -> (crate::safety::FaultCode, &'static str) {
    use crate::model::SafeHoldReason::*;
    use crate::safety::FaultCode;
    match reason {
        FeetechGoalMismatch => (
            FaultCode::HardwareFault,
            "SAFE-HOLD (FEETECH_GOAL_MISMATCH): Feetech servo goal or position verification failed. Inspect the servo goal and mode, use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        SessionUncertainState => (
            FaultCode::DriverWriteFailed,
            "SAFE-HOLD (session_uncertain_state): session write state is uncertain. Inspect the servo goal and mode, use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        ControlPanic => (
            FaultCode::Other,
            "SAFE-HOLD (control_panic): control writer panicked while energized. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        TeardownWhileEnergized => (
            FaultCode::DriverWriteFailed,
            "SAFE-HOLD (teardown_while_energized): control stopped or driver tail failed while energized. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        StartupTimeoutLoser => (
            FaultCode::EnableFailed,
            "SAFE-HOLD (startup_timeout_loser): startup probe timed out while energized. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        HandbackStalled => (
            FaultCode::Other,
            "SAFE-HOLD (handback_stalled): driver handback stalled while energized. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        StartupEnergized => (
            FaultCode::EnableFailed,
            "SAFE-HOLD (startup_energized): arm was found energized at startup. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
        None => (
            FaultCode::Estop,
            "SAFE-HOLD active: arm is held in E-stop. Use cockpit SAFE-HOLD Release with the arm at rest, then restart the armd service.",
        ),
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod executor_entry_tests;

impl ArmSupervisor {
    pub(crate) fn safe_hold_release_unavailable(&self) -> Option<&'static str> {
        let Some(route) = self.safety_route() else {
            return Some("unavailable");
        };
        route.control.operator_release_refusal(&self.estop_state, Instant::now())
            .map(|status| status.refusal())
    }

    pub(crate) async fn safe_hold_release(
        &self,
        grant: crate::auth::OperatorGrant,
    ) -> Result<(), ArmError> {
        use crate::rt_core::safe_hold::OperatorReleaseStatus;
        let now = Instant::now();
        if !grant.is_valid_at(now, true) {
            return Err(release_refusal("auth_required"));
        }
        let route = self.safety_route().ok_or_else(|| release_refusal("unavailable"))?;
        let ctrl = &route.control;
        let submitter = ctrl.try_lock_operator_release().ok_or_else(|| release_refusal("busy"))?;
        if let Some(status) = ctrl.operator_release_refusal(&self.estop_state, now) {
            return Err(release_refusal(status.refusal()));
        }
        ctrl.submit_operator_release(grant, &submitter);
        let deadline = now + crate::driver::STOPPED_DISABLE_REQUEST_LIFETIME * 2
            + crate::supervisor::PANIC_DISABLE_TIMEOUT;
        loop {
            let status = ctrl.operator_release_status();
            if status == OperatorReleaseStatus::Pending {
                let interruption = if ctrl.progress.hung() {
                    Some("writer_hung")
                } else if ctrl.bus_loss_latched() {
                    Some("bus_loss")
                } else if ctrl.is_exited() {
                    Some("unavailable")
                } else {
                    None
                };
                // Once disable could have reached the bus, await the owner's result
                // up to the existing deadline. A refusal here would imply no dispatch.
                if let Some(code) = interruption.filter(|_| !self.estop_state.release_dispatching()) {
                    return Err(release_refusal(code));
                }
            }
            match status {
                OperatorReleaseStatus::Closed => return Ok(()),
                OperatorReleaseStatus::Confirmed if Instant::now() >= deadline => {
                    return Err(release_refusal("close_unconfirmed"));
                }
                OperatorReleaseStatus::Pending if Instant::now() >= deadline => {
                    return Err(release_refusal("disable_unconfirmed"));
                }
                OperatorReleaseStatus::Pending | OperatorReleaseStatus::Confirmed => {}
                status => return Err(release_refusal(status.refusal())),
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    #[doc(hidden)]
    pub async fn wait_for_safe_hold_release_close(&self) {
        loop {
            if self.active_safe_hold_control().operator_release_closed() {
                return;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }
}

fn release_refusal(code: &'static str) -> ArmError {
    let (status, message) = match code {
        "fashionstar_hold_cadence" => (409, "Release from SAFE-HOLD is not available for FashionStar arms in this armd version: rest cannot be confirmed while the arm is held. Support the arm first. If the writer is unresponsive or holding cannot be confirmed, cut arm power. With a responsive writer in detached SAFE-HOLD, a deliberate second shutdown signal requests torque-off in any pose. Keep the arm supported until the armd log confirms torque-off or arm power is cut."),
        "off_rest" => (409, "SAFE-HOLD Release requires verified rest. Support the arm first. If the writer is unresponsive or holding cannot be confirmed, cut arm power. With a responsive writer in detached SAFE-HOLD, a deliberate second shutdown signal requests torque-off in any pose. Keep the arm supported until the armd log confirms torque-off or arm power is cut."),
        "stale_feedback" => (409, "Fresh feedback from every axis is required. Check the motor bus and wait for fresh feedback before retrying."),
        "bus_loss" => (503, "SAFE-HOLD detected bus loss and could not confirm holding. Support the arm and cut arm power."),
        "writer_hung" => (503, "The SAFE-HOLD writer stopped making progress. Support the arm and cut power."),
        "estop_latched" => (409, "SAFE-HOLD Release is blocked by a latched E-stop cause. Support the arm first. If the writer is unresponsive or holding cannot be confirmed, cut arm power. With a responsive writer in detached SAFE-HOLD, a deliberate second shutdown signal requests torque-off in any pose. Keep the arm supported until the armd log confirms torque-off or arm power is cut."),
        "auth_required" => (403, "Release requires an active operator PIN session. Sign in and retry."),
        "close_unconfirmed" => (503, "Torque-off completed but the transport did not close in time. Support the arm and check the armd status."),
        "disable_unconfirmed" => (503, "SAFE-HOLD Release could not confirm torque-off on every axis. Keep the arm supported and cut arm power if torque-off cannot be confirmed."),
        "busy" => (409, "A SAFE-HOLD release is in progress. Wait for its result."),
        _ => (409, "Release is unavailable. Check SAFE-HOLD status before retrying."),
    };
    ArmError::Rejected { status, code: code.into(), message: message.into() }
}
