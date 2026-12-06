//! Budgeted Step-2 hardware polling and RX drain helpers.

#[allow(unused_imports)]
use super::*;
use crate::model::JointState;

#[cfg(not(target_arch = "wasm32"))]
use crate::rt_core::executor::driver_release::{
    begin_legacy_release_if_needed, begin_step2_adapter_release,
};

impl SupervisorInner {
    pub(in crate::supervisor) fn scheduled_feetech(&self) -> bool {
        self.feetech_motion_baseline.is_some() || self.pending_rx_poll.feetech_schedule.is_some()
    }

    pub(crate) fn supports_scheduled_feetech(&self) -> bool {
        self.config.feetech.is_some()
            && !self.config.joint_tracking.as_ref().is_some_and(|tracking| tracking.enabled)
            && self.driver.as_ref()
                .and_then(|slot| slot.as_exclusive_ref())
                .and_then(ArmDriver::rt_ext)
                .is_some_and(|rt| rt.supports_feetech_release_schedule())
    }

    pub(in crate::supervisor) fn feetech_native_fresh_with(&self, driver: &dyn ArmDriver, age: Duration) -> bool {
        if !self.scheduled_feetech() { return true; }
        Self::driver_native_fresh(driver, self.config.dof, age)
    }

    fn driver_native_fresh(driver: &dyn ArmDriver, dof: usize, age: Duration) -> bool {
        let joints = core::array::from_fn::<_, { crate::model::MAX_MOTION_DOF }, _>(|i| i);
        driver.fresh_joint_states_into(&joints[..dof], age, &mut [crate::model::JointState::default(); crate::model::MAX_MOTION_DOF])
    }

    pub(in crate::supervisor) fn feetech_native_fresh(&self, age: Duration) -> bool {
        !self.scheduled_feetech() || self.read_driver_for_tick().is_some_and(|d| self.feetech_native_fresh_with(d.as_ref(), age))
    }


    /// Shared Step-2 hardware poll implementation for [`crate::rt_core::ops::CoreOps::poll_hardware`]
    /// and [`crate::rt_core::ops::CoreOps::poll_hardware_for_release`].
    pub(crate) fn poll_hardware_with_release_deadline(
        &mut self,
        budget: &crate::rt_core::ops::ServiceBudget,
        release_deadline: Option<Instant>,
    ) -> crate::rt_core::ops::HardwarePoll {
        let entry_wall = Instant::now();
        let mut live_now = || budget.now + Instant::now().saturating_duration_since(entry_wall);
        self.poll_hardware_with_release_deadline_with_clock(budget, release_deadline, &mut live_now)
    }

    pub(crate) fn poll_hardware_with_release_deadline_with_clock(
        &mut self,
        budget: &crate::rt_core::ops::ServiceBudget,
        release_deadline: Option<Instant>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        let mut ledger = crate::rt_core::budget::ReleaseBudget::new(
            self.control_release_seq.wrapping_add(1).max(1),
            budget.now,
            release_deadline.unwrap_or(budget.deadline),
            budget.max_rx_frames,
            self.release_tx_budget_limit(),
        );
        self.poll_hardware_with_budget_inner(&mut ledger, Some(budget.deadline), release_deadline.is_some(), now_fn)
    }

    /// Ledger-threaded Step-2 hardware poll owned by [`crate::rt_core::ops::ReleaseEngine`].
    pub(crate) fn poll_hardware_with_budget_and_clock(
        &mut self,
        budget: &mut crate::rt_core::budget::ReleaseBudget,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        self.poll_hardware_with_budget_inner(budget, None, true, now_fn)
    }

    pub(super) fn poll_hardware_with_budget_inner(
        &mut self,
        budget: &mut crate::rt_core::budget::ReleaseBudget,
        rx_deadline_override: Option<Instant>,
        install_tx_cap: bool,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        self.control_release_seq = self.control_release_seq.wrapping_add(1).max(1);
        self.control_release_seq_atomic
            .store(self.control_release_seq, Ordering::Release);
        // Notify the driver of the new control release BEFORE transition polling so Step 2
        // transition polls, Step 2 RX recovery/refresh, Step 3 commits, and Step 5 output all
        // share a single per-release TX budget and per-motor control-frame coalescing mask.
        #[cfg(target_arch = "wasm32")]
        let adapter_release = false;
        #[cfg(not(target_arch = "wasm32"))]
        let adapter_release = install_tx_cap
            && self.rt_executor_owned
            && crate::rt_core::executor::on_rt_control_thread();
        // Tracking owns target generation and does not submit staged reference candidates.
        // Filter the shared owner/driver grid before either side enters scheduled mode.
        if budget.schedule.is_some() && !(adapter_release && self.supports_scheduled_feetech()) {
            budget.schedule = None;
        }
        self.pending_rx_poll.feetech_schedule = budget.schedule;
        self.update_jog_served_period(budget.schedule.is_some());
        if let Some(d) = self.driver.as_mut() {
            let seq = self.control_release_seq;
            #[cfg(not(target_arch = "wasm32"))]
            let adapter_release = adapter_release && d.is_exclusive();
            let _ = d.try_with_mut(|drv| {
                #[cfg(not(target_arch = "wasm32"))]
                if adapter_release {
                    begin_legacy_release_if_needed(drv, seq);
                    return;
                }
                drv.begin_control_release(seq);
            });
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow
            .enqueue_at(
                now_fn(),
                crate::torque::shadow::ShadowInputKind::Release {
                    release_seq: self.control_release_seq,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: !matches!(self.safety.state(), SafetyState::Moving),
                },
            );
        let was_thermal_active = self.thermal_protection_active();
        // Install the release publish-margin TX cap BEFORE enable-transition polling, background
        // disable polling, and RX feedback intake so every TX in Step 2 obeys the same cutoff.
        // If the release cutoff has already expired, stage ZERO driver deadline and skip budgeted
        // Step-2 TX/poll work cleanly (`budget_exhausted = true`).
        let cap_outcome = if install_tx_cap {
            #[cfg(not(target_arch = "wasm32"))]
            let adapter_cap = adapter_release
                .then(|| begin_step2_adapter_release(self, budget, now_fn))
                .flatten();
            #[cfg(target_arch = "wasm32")]
            let adapter_cap = None;
            adapter_cap.unwrap_or_else(|| {
                self.install_driver_tx_release_cap_with_clock(budget.deadline(), now_fn)
            })
        } else {
            DriverTxCapOutcome::NotInstalled
        };
        let applied_step2_tx_cap = cap_outcome == DriverTxCapOutcome::Installed;
        let release_cap_expired = cap_outcome == DriverTxCapOutcome::Expired;
        let mut park_wake = None;
        let mut park_state_changed = false;
        let make_sb = |b: &crate::rt_core::budget::ReleaseBudget, now: Instant| {
            let mut sb = b.poll_service_budget(now);
            if let Some(dl) = rx_deadline_override {
                sb.deadline = sb.deadline.min(dl);
            }
            sb
        };
        let step_now = now_fn();
        let (rx_frames, rx_exhausted) = if release_cap_expired {
            // Release TX cutoff already expired: skip budgeted Step-2 TX transitions without
            // staging an expired driver deadline, and still read RX feedback so `bus_feedback_fresh`
            // remains accurate.
            let before_rx = self.sync_driver_budget_before(budget);
            let mut sb = make_sb(budget, step_now);
            if before_rx.is_none() {
                sb.max_rx_frames = 0;
            }
            let mut rx = self.poll_hardware_rx_inner(Some(&sb), None, None, adapter_release, now_fn);
            rx.budget_exhausted = true;
            self.charge_driver_budget_after(budget, before_rx, rx.rx_frames, true, 0);
            rx.rx_frames = budget.rx_used();
            let rx_frames = rx.rx_frames;
            self.pending_rx_poll = rx;
            (rx_frames, true)
        } else {
            let mut sb_t = make_sb(budget, step_now);
            let rx_zero_before_t = sb_t.max_rx_frames == 0;
            if rx_zero_before_t {
                budget.mark_rx_exhausted();
            }
            let transition_rx = if sb_t.now > sb_t.deadline {
                if self.torque_transition.is_some() || self.disable_pending {
                    Some((0, true))
                } else {
                    None
                }
            } else {
                // Zero remaining RX skips reading inside the driver (`max_rx_frames == 0`),
                // but MUST still run TX-capable transition work (inline watchdog holds and
                // protective disable retries).
                let before_t = self.sync_driver_budget_before(budget);
                if before_t.is_none() {
                    sb_t.max_rx_frames = 0;
                }
                self.arm_conservative_cap_if_contended(before_t);
                let trans = self.service_torque_transition_with_clock(&sb_t, now_fn);
                let t_rx = if let Some(tp) = trans {
                    if tp.broker_owned {
                        self.core.begin_transition(tp.progress);
                    } else {
                        match tp.progress {
                            Ok(crate::rt_core::ops::TorqueProgress::Pending { wake }) => park_wake = Some(wake),
                            Ok(crate::rt_core::ops::TorqueProgress::Done) | Err(_) => park_state_changed = true,
                        }
                    }
                    tp.rx
                } else {
                    self.service_background_disable_with_clock(&sb_t, now_fn)
                };
                let (cons_rx, cons_tx) = self.take_conservative_step_deltas();
                if let Some((tf, tex)) = t_rx {
                    self.charge_driver_budget_after(
                        budget,
                        before_t,
                        tf.max(cons_rx),
                        tex || rx_zero_before_t,
                        cons_tx,
                    );
                } else {
                    self.charge_driver_budget_after(
                        budget,
                        before_t,
                        cons_rx,
                        rx_zero_before_t,
                        cons_tx,
                    );
                }
                if rx_zero_before_t && (self.torque_transition.is_some() || self.disable_pending || t_rx.is_some()) {
                    Some((t_rx.map_or(0, |(f, _)| f), true))
                } else {
                    t_rx
                }
            };
            let before_rx = self.sync_driver_budget_before(budget);
            let mut sb_rx = make_sb(budget, now_fn());
            if let Some(slot) = self.pending_rx_poll.feetech_schedule.filter(|slot| slot.index % 2 != 0) {
                // Ancillary RX owns the odd slot, including its full attribution window.
                let cutoff = budget.deadline().checked_sub(self.tx_release_publish_margin()).unwrap_or(sb_rx.now);
                sb_rx.deadline = slot.cutoff.min(cutoff);
            }
            if before_rx.is_none() {
                sb_rx.max_rx_frames = 0;
            }
            // `sb_rx.max_rx_frames` already reflects `budget.rx_remaining()` after Phase 2a,
            // so pass `(0, exhausted)` to avoid double-subtracting transition RX frames.
            let rx_marker = transition_rx.map(|(_, ex)| (0u16, ex));
            let mut rx = self.poll_hardware_rx_inner(Some(&sb_rx), rx_marker, None, adapter_release, now_fn);
            if applied_step2_tx_cap {
                self.clear_driver_tx_release_cap();
            }
            self.charge_driver_budget_after(budget, before_rx, rx.rx_frames, rx.budget_exhausted, 0);
            rx.rx_frames = budget.rx_used();
            rx.budget_exhausted |= budget.rx_exhausted();
            let rx_frames = rx.rx_frames;
            let rx_exhausted = rx.budget_exhausted;
            self.pending_rx_poll = rx;
            (rx_frames, rx_exhausted)
        };
        // Run thermal protection BEFORE consuming background disable confirmation and before
        // Step 2b maintenance (`ClearFault`/`RequestShutdown`) or Step 3 command admission so an
        // over-temperature sample arriving on the same poll as confirmed disable or enabling
        // cannot suppress `ThermalTrip`.
        self.check_thermal_protection_inner(was_thermal_active, true);
        let _ = self.confirm_background_disable_if_ready();
        let budget_exhausted =
            release_cap_expired || budget.deadline_exceeded(step_now) || rx_exhausted || budget.rx_exhausted();
        let Some(driver) = self.driver.as_ref() else {
            self.rt_j7_pf_gate = None;
            return crate::rt_core::ops::HardwarePoll {
                driverless: true,
                rx_frames,
                budget_exhausted,
                torque: self.core.poll_transition(),
                park_wake,
                park_state_changed,
                ..crate::rt_core::ops::HardwarePoll::default()
            };
        };
        let is_pf = self
            .config
            .damiao_gripper
            .as_ref()
            .is_some_and(|g| g.mode == crate::model::DamiaoGripperMode::PosForce);
        let (poll, pf_gate) = driver
            .try_with_ref_recover(|d| {
                d.feedback_ages_into(&mut self.scratch.ages);
                let oldest = self
                    .scratch
                    .ages
                    .iter()
                    .copied()
                    .try_fold(Duration::ZERO, |m, a| a.map(|a| m.max(a)));
                let gate = if is_pf {
                    let stale = !d.pos_force().pos_force_feedback_fresh();
                    let freeze_pos = self.config.gripper_index().and_then(|g| {
                        let raw = d
                            .pos_force().pos_force_last_fresh_position()
                            .or_else(|| self.measured_positions.get(g).copied().filter(|p| p.is_finite()))
                            .or_else(|| self.commanded_positions.get(g).copied().filter(|p| p.is_finite()))?;
                        Some(
                            self.config
                                .limits
                                .get(g)
                                .map_or(raw, |l| raw.clamp(l.min_position, l.max_position)),
                        )
                    });
                    J7PosForceGate { stale, freeze_pos }
                } else {
                    J7PosForceGate::default()
                };
                let torque_poll = self.core.poll_transition();
                let urgent_wake = if torque_poll.is_some() || park_wake.is_some() {
                    let owner_now = now_fn();
                    let drv_now = d.clock_now();
                    d.tx().next_watchdog_hold_wake()
                        .map(|w| owner_now + w.saturating_duration_since(drv_now))
                } else {
                    None
                };
                let poll = crate::rt_core::ops::HardwarePoll {
                    driverless: false,
                    feedback_valid: d.is_feedback_valid(),
                    enable_state: Some(d.enable_state()),
                    oldest_feedback_age: oldest,
                    rx_frames,
                    budget_exhausted,
                    torque: torque_poll,
                    park_wake,
                    park_state_changed,
                    urgent_wake,
                };
                (poll, gate)
            })
            .unwrap_or_else(|| {
                let gate = if is_pf {
                    let freeze_pos = self.config.gripper_index().and_then(|g| {
                        let raw = self
                            .measured_positions
                            .get(g)
                            .copied()
                            .filter(|p| p.is_finite())
                            .or_else(|| self.commanded_positions.get(g).copied().filter(|p| p.is_finite()))?;
                        Some(
                            self.config
                                .limits
                                .get(g)
                                .map_or(raw, |l| raw.clamp(l.min_position, l.max_position)),
                        )
                    });
                    J7PosForceGate { stale: true, freeze_pos }
                } else {
                    J7PosForceGate::default()
                };
                let poll = crate::rt_core::ops::HardwarePoll {
                    driverless: false,
                    feedback_valid: false,
                    enable_state: Some(EnableState::Unknown),
                    oldest_feedback_age: None,
                    rx_frames,
                    budget_exhausted,
                    torque: self.core.poll_transition(),
                    park_wake,
                    park_state_changed,
                    urgent_wake: None,
                };
                (poll, gate)
            });
        self.rt_j7_pf_gate = Some(pf_gate);
        poll
    }

    /// Single-pass hardware receive + feedback intake.
    ///
    /// Called at Step 2 (`CoreOps::poll_hardware`) with `budget: Some(...)` so Step 3 commits
    /// and Step 4 targets see fresh feedback and Step 5 `tick_control` does not re-read the bus.
    /// Legacy callers invoking `tick_control` directly without a prior `poll_hardware` call this
    /// with `budget: None`.
    #[cfg(test)]
    pub(crate) fn poll_hardware_rx(
        &mut self,
        budget: Option<&crate::rt_core::ops::ServiceBudget>,
        transition_rx: Option<(u16, bool)>,
        release_deadline: Option<Instant>,
    ) -> PendingRxPoll {
        let entry_wall = Instant::now();
        let base = budget.map_or(entry_wall, |b| b.now);
        let mut live_now = || base + Instant::now().saturating_duration_since(entry_wall);
        self.poll_hardware_rx_with_clock(budget, transition_rx, release_deadline, &mut live_now)
    }

    pub(crate) fn poll_hardware_rx_with_clock(
        &mut self,
        budget: Option<&crate::rt_core::ops::ServiceBudget>,
        transition_rx: Option<(u16, bool)>,
        release_deadline: Option<Instant>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> PendingRxPoll {
        self.poll_hardware_rx_inner(budget, transition_rx, release_deadline, false, now_fn)
    }

    #[inline(never)]
    fn poll_hardware_rx_inner(
        &mut self,
        budget: Option<&crate::rt_core::ops::ServiceBudget>,
        transition_rx: Option<(u16, bool)>,
        release_deadline: Option<Instant>,
        executor_step2: bool,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> PendingRxPoll {
        let mut out = PendingRxPoll {
            active: true, feetech_schedule: self.pending_rx_poll.feetech_schedule, ..PendingRxPoll::default()
        };
        let mut new_motor_errors = None;
        let mut startup_gripper_disarm = None;
        let mut sc = std::mem::take(&mut self.scratch);
        sc.recovered.clear();
        let margin = self.tx_release_publish_margin();
        let use_try = self.rt_executor_owned || self.nonblocking_driver_release || budget.is_some();
        if let Some(d) = self.driver.as_mut() {
            let read_budgeted = |driver: &mut dyn ArmDriver, states: &mut Vec<JointState>, deadline, remaining| {
                if executor_step2 {
                    if let Some(result) = driver.rt_ext_mut().and_then(|rt| rt.read_executor_step2_feedback(states, deadline)) {
                        return result;
                    }
                }
                driver.read_joint_states_budgeted(states, deadline, remaining)
            };
            let run_poll = |driver: &mut dyn ArmDriver| {
                self.feedback_numeric_valid = false;
                if self.control_release_seq > 0 {
                    driver.begin_control_release(self.control_release_seq);
                }
                let applied_step2_tx_cap =
                    if let (Some(_), Some(rd)) = (budget, release_deadline) {
                        match rd.checked_sub(margin) {
                            Some(owner_cap) => {
                                match translate_driver_cutoff_conservative(driver, owner_cap, now_fn) {
                                    Ok((_, _, cap)) => {
                                        driver.set_tx_release_deadline(Some(cap));
                                        true
                                    }
                                    Err(_) => false,
                                }
                            }
                            None => false,
                        }
                    } else {
                        false
                    };
                let mut states_written = true;
                let read_res = match (budget, transition_rx) {
                    (Some(b), Some((frames, exhausted))) => {
                        if driver.read_cached_joint_states_into(&mut sc.states).is_some() {
                            if !exhausted
                                && self.enable_lifecycle
                                    == driver_transitions::EnableLifecycle::FailedHold
                            {
                                // Refresh can update driver counters after the
                                // cached positions were copied.
                                states_written = false;
                                driver
                                    .bus_recovery_mut().service_pending_refresh()
                                    .map(|()| (frames, exhausted))
                            } else {
                                Ok((frames, exhausted))
                            }
                        } else {
                            let remaining = b.max_rx_frames.saturating_sub(frames);
                            if remaining == 0 {
                                states_written = false;
                                Ok((frames, true))
                            } else {
                                match translate_driver_cutoff_conservative(driver, b.deadline, now_fn) {
                                    Ok((_, _, drv_deadline)) => read_budgeted(driver, &mut sc.states, drv_deadline, remaining)
                                        .map(|(f2, ex2)| (frames.saturating_add(f2), exhausted || ex2)),
                                    Err(_) => {
                                        states_written = driver.read_cached_joint_states_into(&mut sc.states).is_some();
                                        Ok((frames, true))
                                    }
                                }
                            }
                        }
                    }
                    (Some(b), None) => {
                        if b.max_rx_frames == 0 {
                            states_written = driver.read_cached_joint_states_into(&mut sc.states).is_some();
                            Ok((0, true))
                        } else {
                            match translate_driver_cutoff_conservative(driver, b.deadline, now_fn) {
                                Ok((_, _, drv_deadline)) => {
                                    read_budgeted(driver, &mut sc.states, drv_deadline, b.max_rx_frames)
                                }
                                Err(_) => {
                                    states_written = driver.read_cached_joint_states_into(&mut sc.states).is_some();
                                    Ok((0, true))
                                }
                            }
                        }
                    }
                    (None, _) => driver.read_joint_states_into(&mut sc.states).map(|()| (0, false)),
                };
                if applied_step2_tx_cap {
                    driver.set_tx_release_deadline(None);
                }
                match read_res {
                    Ok((frames, exhausted)) => {
                        out.rx_frames = frames;
                        out.budget_exhausted = exhausted;
                        driver.joint_mode_mut().take_recovery_writes_into(&mut sc.recovered);
                        let has_loads = driver.joint_loads_into(&mut sc.loads);
                        self.feedback_numeric_valid = Self::states_valid(
                            &sc.states,
                            driver.capabilities(),
                            self.config.dof,
                            has_loads.then_some(sc.loads.as_slice()),
                        );
                        out.invalid_feedback = !self.feedback_numeric_valid;
                        let poll_before = self.driver_clock.as_ref().map_or_else(Instant::now, |c| c.now());
                        driver.feedback_ages_into(&mut sc.ages);
                        if !sc.recovered.is_empty() || self.tracking.recovery_suspended {
                            out.recovery_ages = true;
                        }
                        let driver_valid = driver.is_feedback_valid();
                        self.driver_feedback_confirmed_cached = driver_valid;
                        let all_ages = sc.ages.len() == self.config.dof && sc.ages.iter().all(Option::is_some);
                        let caps = driver.capabilities();
                        let enable_state = driver.enable_state();
                        self.driver_caps = caps;
                        self.last_poll_enable_state = enable_state;
                        self.last_poll_partial_enable = driver.has_known_partial_enable();
                        self.last_poll_feedback_valid = driver_valid;
                        self.last_poll_oldest_age = if all_ages {
                            sc.ages.iter().flatten().copied().max()
                        } else {
                            None
                        };
                        let mut cap_cache = terminal_capture::CaptureDriverCache {
                            enable_state,
                            driver_caps: caps,
                            supports_position_inhibits: driver.rt_ext().is_some_and(|ext| ext.supports_position_inhibits()),
                            feedback_valid: driver_valid && self.feedback_numeric_valid,
                            ..terminal_capture::CaptureDriverCache::default()
                        };
                        if self.feedback_numeric_valid {
                            cap_cache.copy_ages_from(&sc.ages, self.config.dof, poll_before);
                        }
                        self.capture_driver_cache = cap_cache;
                        let all_fresh_age = sc.ages.len() == self.config.dof
                            && sc.ages.iter().all(|a| a.is_some_and(|age| age <= Duration::from_millis(250)));
                        driver.feedback_receive_instants_into(&mut sc.rx);
                        let rx_dof = self.config.dof.min(crate::model::MAX_MOTION_DOF);
                        for i in 0..rx_dof {
                            let st_ok = sc
                                .states
                                .get(i)
                                .is_some_and(|st| crate::driver::joint_state_valid(st, caps))
                                && (!caps.load_feedback
                                    || (has_loads && sc.loads.get(i).is_some_and(|l| l.is_finite())));
                            if !st_ok {
                                continue;
                            }
                            let ts = sc
                                .rx
                                .get(i)
                                .copied()
                                .flatten()
                                .or_else(|| {
                                    sc.rx
                                        .is_empty()
                                        .then(|| {
                                            sc.ages
                                                .get(i)
                                                .copied()
                                                .flatten()
                                                .filter(|&age| age <= BUS_LOSS_TIMEOUT)
                                                .and_then(|age| poll_before.checked_sub(age))
                                        })
                                        .flatten()
                                });
                            if let Some(ts) = ts {
                                self.last_valid_motor_rx[i] = Some(match self.last_valid_motor_rx[i] {
                                    Some(prev) => prev.max(ts),
                                    None => ts,
                                });
                            }
                        }
                        if self.feedback_numeric_valid && sc.ages.len() == self.config.dof && driver_valid {
                            let oldest = sc.ages.iter().try_fold(Duration::ZERO, |m, a| a.map(|a| m.max(a)));
                            self.last_can_feedback_instant = oldest
                                .filter(|_| !sc.ages.is_empty())
                                .and_then(|age| Instant::now().checked_sub(age));
                        } else {
                            self.last_can_feedback_instant = None;
                        }
                        if self.feedback_numeric_valid {
                            self.core.poll_feedback(
                                &mut self.joint_feedback_queue_bounds,
                                self.config.dof,
                                driver,
                                &mut sc.fb,
                            );
                            Self::apply_feedback(
                                &mut self.measured_positions,
                                &mut self.measured_velocities,
                                &mut self.torques,
                                &mut self.temperatures,
                                &mut self.loads,
                                self.config.dof,
                                &sc.states,
                                has_loads.then_some(sc.loads.as_slice()),
                            );
                            if driver_valid && states_written {
                                crate::rt_core::requests::park_continuation::qualify_feedback(
                                    &mut self.park_continuation,
                                    self.control_release_seq,
                                    self.core.next_publish_seq(),
                                    self.config.dof,
                                    &sc.fb.seqs,
                                    &sc.rx,
                                    sc.park_feedback_watermark.as_ref(),
                                );
                            }
                        }
                        if self.feedback_numeric_valid && all_fresh_age && driver_valid {
                            if self.startup_gripper_feedback_pending && states_written {
                                startup_gripper_disarm = Some(driver.is_hardware_disarmed_confirmed());
                            }
                            if sc.rx.len() == self.config.dof && sc.rx.iter().all(Option::is_some) {
                                sc.rx_vals.clear();
                                sc.rx_vals.extend(sc.rx.iter().map(|t| t.unwrap()));
                                out.hw_rx = true;
                            }
                            let threshold = self.config.max_temperature - THERMAL_CLEAR_MARGIN_C;
                            let thermal_below = caps.temperature_feedback
                                && (out.feetech_schedule.is_none() || Self::driver_native_fresh(driver, self.config.dof, THERMAL_FEEDBACK_FRESHNESS_LIMIT))
                                && !self.temperatures.is_empty()
                                && self.temperatures.iter().all(|t| t.is_finite() && *t <= threshold);
                            self.thermal_cooldown = Self::evaluate_thermal_cooldown_fields(
                                self.config.dof,
                                self.thermal_cooldown,
                                driver,
                                &sc.ages,
                                thermal_below,
                                &mut sc.rx,
                            );
                        } else {
                            // Stale or invalid temperature feedback resets thermal cooldown.
                            self.thermal_cooldown.reset();
                        }
                    }
                    Err(_) => {
                        self.driver_feedback_confirmed_cached = false;
                        self.last_can_feedback_instant = None;
                        self.last_poll_feedback_valid = false;
                        self.last_poll_oldest_age = None;
                        self.capture_driver_cache.enable_state = driver.enable_state();
                        self.capture_driver_cache.feedback_valid = false;
                        self.capture_driver_cache.clear_ages();
                        self.thermal_cooldown.reset();
                        out.reset_stillness_on_read_err = true;
                    }
                }
                out.bus_feedback_fresh = self.feedback_numeric_valid
                    && driver.feedback_all_within(self.config.dof, BUS_LOSS_TIMEOUT);
                if driver.motor_status_into(&mut sc.status) {
                    let rt_owned = self.rt_executor_owned;
                    let changed = sc.status.len() != self.motor_errors.len()
                        || sc.status.iter().zip(&self.motor_errors).any(|(&code, e)| {
                            let decoded = e.as_ref().map(|e| e.code);
                            let has_name = driver.decode_motor_error_static(code).is_some()
                                || (!rt_owned && driver.decode_motor_error(code).is_some());
                            decoded != Some(code) && !(decoded.is_none() && !has_name)
                        });
                    if changed {
                        if rt_owned {
                            // Zero-alloc in-place update on `armd-control` using pre-reserved
                            // `self.motor_errors` capacity and static fault names.
                            self.motor_errors.resize_with(sc.status.len(), || None);
                            for (slot, &code) in self.motor_errors.iter_mut().zip(sc.status.iter()) {
                                *slot = driver.decode_motor_error_static(code).map(|name| {
                                    crate::model::MotorError {
                                        code,
                                        name: std::borrow::Cow::Borrowed(name),
                                    }
                                });
                            }
                        } else {
                            new_motor_errors = Some(
                                sc.status
                                    .iter()
                                    .map(|&code| {
                                        driver
                                            .decode_motor_error_static(code)
                                            .map(std::borrow::Cow::Borrowed)
                                            .or_else(|| {
                                                driver
                                                    .decode_motor_error(code)
                                                    .map(std::borrow::Cow::Owned)
                                            })
                                            .map(|name| crate::model::MotorError { code, name })
                                    })
                                    .collect(),
                            );
                        }
                    }
                }
                if self.pending_driver_bus_loss_notify {
                    driver.bus_recovery_mut().notify_bus_loss();
                    self.pending_driver_bus_loss_notify = false;
                }
                if self.is_torqued
                    && !self.disable_pending
                    && self.gravity_comp.is_none()
                    && self.safety.state().is_operational()
                    && driver.capabilities().enable_feedback
                    && driver.is_feedback_valid()
                {
                    if driver.enable_state() == EnableState::Enabled {
                        out.driver_enable_confirmed_ok = true;
                    } else if !(self.pending_rearm && driver.has_known_partial_enable()) {
                        out.driver_torque_lost = true;
                        out.driver_torque_loss_sample_seq =
                            driver.reported_torque_loss_sample_seq();
                    }
                }
                // R1/B2: Sync MIT ownership loss before capturing hold-mode verification so
                // MIT-configured joints in verified `PosVel` fall back to position-mode holds
                // while joints still in `Mit` mode enter L2's 200 ms readback -> fault bound.
                driver.mit_mut().set_mit_ownership_lost(self.mit.owner == crate::mit::MitOwner::Lost);
                // R1: Refresh the owner-held driver snapshot while already holding the driver
                // so stopped-hold capture and MIT stopped-hold preparation never lock
                // `self.driver` or allocate.
                self.owner_driver_snapshot =
                    driver_transitions::OwnerDriverSnapshot::capture_from_driver(
                        &*driver,
                        self.config.dof,
                        self.feedback_numeric_valid,
                        &self.measured_positions,
                        &mut sc.ages,
                        &mut sc.fb.bounds,
                    );
                let torqued_or_stopped = self.is_torqued
                    || (self.torque_intent == TorqueIntent::On
                        && (self.safety.state().is_stopped()
                            || matches!(
                                self.enable_lifecycle,
                                EnableLifecycle::FailedHold | EnableLifecycle::Armed
                            )));
                Self::enforce_unverified_mode_readback_parts(
                    &mut self.measured_hold,
                    &mut self.safety,
                    &self.owner_driver_snapshot,
                    self.torque_transition.is_some(),
                    torqued_or_stopped,
                    self.config.dof,
                    driver,
                );
                #[cfg(not(target_arch = "wasm32"))]
                self.torque_shadow
                    .tap_driver_read_post_call(driver, &sc.states, self.config.dof);
            };
            let poll_res = if use_try {
                d.try_with_mut(run_poll)
            } else {
                d.with_mut(run_poll)
                    .ok_or(crate::supervisor_lock::DriverTryError::Poisoned)
            };
            match poll_res {
                Ok(()) => {
                    if let Some(disarm_confirmed) = startup_gripper_disarm {
                        if self.latch_wrapped_gripper_position() && disarm_confirmed {
                            self.torque_intent = TorqueIntent::Off;
                        }
                    }
                    self.reconcile_protective_enable_disarm();
                }
                Err(crate::supervisor_lock::DriverTryError::WouldBlock) => {
                    // M4: Never block on a contended legacy driver mutex during Step-2 RX poll.
                    self.driver_feedback_confirmed_cached = false;
                    self.capture_driver_cache.feedback_valid = false;
                    self.capture_driver_cache.clear_ages();
                }
                Err(crate::supervisor_lock::DriverTryError::Poisoned) => {
                    self.feedback_numeric_valid = false;
                    self.driver_feedback_confirmed_cached = false;
                    self.last_can_feedback_instant = None;
                    self.capture_driver_cache.enable_state = EnableState::Unknown;
                    self.capture_driver_cache.feedback_valid = false;
                    self.capture_driver_cache.clear_ages();
                    self.thermal_cooldown.reset();
                    self.owner_driver_snapshot.invalidate();
                    out.reset_stillness_on_read_err = true;
                }
            }
        } else {
            // Driverless simulation mode: follow hardware poll-before-push ordering. When a mock
            // servo model is installed, step it here against the previous tick's released command
            // before Step 3 computes this tick's command, and emit exact per-axis refresh events.
            self.driver_feedback_confirmed_cached = false;
            let sim_now = Instant::now();
            if let Some(model) = self.mock_servo.as_mut() {
                let default_dt = 1.0 / f64::from(self.config.control_frequency_hz.max(1));
                let step_dt = model.next_step_dt(default_dt);
                model.step(
                    &self.commanded_positions,
                    &self.commanded_velocities,
                    step_dt,
                    self.is_torqued,
                    &mut self.measured_positions,
                    &mut self.measured_velocities,
                );
                let mask = model.last_refreshed_mask();
                self.core
                    .simulate_feedback_masked(self.config.dof, sim_now, mask);
            } else {
                self.core.simulate_feedback(self.config.dof, sim_now);
            }
            if self.feedback_numeric_valid {
                crate::rt_core::requests::park_continuation::qualify_feedback(
                    &mut self.park_continuation,
                    self.control_release_seq,
                    self.core.next_publish_seq(),
                    self.config.dof,
                    self.core.feedback().seqs(),
                    self.core.feedback().instants(),
                    sc.park_feedback_watermark.as_ref(),
                );
            }
            #[cfg(not(target_arch = "wasm32"))]
            if self.torque_shadow.is_enabled() {
                let n = self.config.dof.min(crate::torque::MAX_CHANNELS);
                for ch in 0..n {
                    let pos = self.measured_positions.get(ch).copied().unwrap_or(0.0);
                    let vel = self.measured_velocities.get(ch).copied();
                    let temp = self.temperatures.get(ch).copied();
                    self.torque_shadow.enqueue_at(
                        sim_now,
                        crate::torque::shadow::ShadowInputKind::DriverObs(
                            crate::torque::shadow::ShadowDriverObs::CausalSample {
                                channel: ch as u8,
                                sample_id: self.control_release_seq.saturating_mul(64).saturating_add(ch as u64 + 1),
                                stamp: crate::torque::shadow::RxStampKind::Valid {
                                    rx_at: sim_now,
                                    drift_ns: 0,
                                    live_post_settle: true,
                                },
                                decode_now: sim_now,
                                position_rad: pos,
                                velocity_rad_s: vel,
                                temperature_c: temp,
                                reported_enabled: Some(self.is_torqued),
                                correlated_after_write_done: None,
                                poll_issued: None,
                                provenance: crate::torque::shadow::EvidenceProvenance::MockSynthetic,
                            },
                        ),
                    );
                }
            }
            self.joint_feedback_queue_bounds.clear();
            out.bus_feedback_fresh = true;
        }
        self.scratch = sc;
        if let Some(errors) = new_motor_errors {
            self.update_motor_errors(errors);
        }
        if out.reset_stillness_on_read_err {
            self.reset_table_stillness();
        }
        self.tick_phase(0);
        out
    }
}
