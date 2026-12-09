//! Gripper stall protection and stream contact regulator stage of `tick_control_inner`.

#[allow(unused_imports)]
use super::super::*;

impl SupervisorInner {
    pub(in crate::supervisor) fn tick_gripper_stall(&mut self, dt: f64) {
        if self.active_trajectory.is_some() || self.macro_run.is_some() || self.pending_normal_unload
            || self.gravity_comp.is_some() || self.last_motion_frame.elapsed() > self.motion_frame_timeout {
            // stream end: no further advance, the last command stays (it may hold a grip)
            self.clear_gripper_stream_target();
        }
        // E-stop, fault, torque off or the stream's lease gone (lost, released, preempted)
        let stream_lease_gone = self.lease_enabled
            && self.active_lease.as_ref().map(|l| l.generation) != self.gripper_stream_lease;
        if (self.gripper_stream_target.is_some() || self.gripper_stream_contact.is_some())
            && (!self.safety.state().is_operational() || !self.is_torqued || stream_lease_gone) {
            self.end_gripper_stream();
        }
        if let Some(g_idx) = self.config.gripper_index() {
            let (is_bus_fresh, has_torque_feedback, has_load_feedback, pos_force_info) = if self.driver.is_some() {
                if let Some(driver) = self.read_driver_for_tick() {
                    let can_fresh_budget = Duration::from_millis(self.config.resolved_tx_frame_max_age_ms().max(50));
                    let fresh = self.feedback_numeric_valid
                        && self.last_can_feedback_instant.is_some_and(|t| t.elapsed() < can_fresh_budget)
                        && driver.is_feedback_valid()
                        && (!self.scheduled_feetech() || driver.fresh_joint_states_into(
                            &[g_idx], Duration::from_millis(100), &mut [crate::model::JointState::default(); 1],
                        ));
                    let caps = driver.capabilities();
                    let pf = driver.pos_force().gripper_pos_force_info().filter(|info| info.joint == g_idx);
                    (fresh, caps.torque_feedback, caps.load_feedback, pf)
                } else {
                    (false, false, false, None)
                }
            } else {
                (true, true, false, None) // In simulation without a physical driver
            };

            let tau_g = self.torques.get(g_idx).copied().unwrap_or(0.0);
            let load_g = self.loads.get(g_idx).copied().unwrap_or(0.0);
            let p_cmd = self.commanded_positions.get(g_idx).copied().unwrap_or(0.0);
            let p_meas = self.measured_positions.get(g_idx).copied().unwrap_or(0.0);
            let gap = p_cmd - p_meas;

            let gripper_hw_overload = is_bus_fresh
                && self
                    .motor_errors
                    .get(g_idx)
                    .and_then(|e| e.as_ref())
                    .is_some_and(|e| (e.code & 0x20) != 0);

            let hw_overload_rising = is_bus_fresh && gripper_hw_overload && !self.gripper_prev_hw_overload;
            if is_bus_fresh {
                self.gripper_prev_hw_overload = gripper_hw_overload;
            }

            if !gripper_hw_overload && !self.gripper_stalled {
                self.gripper_stall_sign = 0.0;
            }

            let desired_g = self.servo_target.as_ref().and_then(|st| st.get(g_idx).copied())
                .or_else(|| self.target_positions.get(g_idx).copied())
                .unwrap_or(p_cmd);
            let close_dir = self.config.gripper_policy.as_ref()
                .map(|p| if p.closed_rad < p.open_rad { -1.0_f32 } else { 1.0_f32 })
                .unwrap_or(1.0_f32);
            let pushing_into_stall = self.gripper_stall_sign != 0.0
                && ((desired_g - p_cmd) * self.gripper_stall_sign > 1e-4
                    || (desired_g - p_meas) * self.gripper_stall_sign > 1e-2);
            let escaping_known_stall = self.gripper_stall_sign != 0.0
                && (desired_g - p_cmd) * self.gripper_stall_sign < -1e-4;
            let should_latch_hw_overload = if hw_overload_rising {
                !escaping_known_stall
            } else {
                self.gripper_stall_sign == 0.0 || pushing_into_stall
            };

            // Learned free-motion torque (crate::gripper_baseline) in the direction the jaw is
            // driven: the stall threshold and the stream contact threshold are at least that + margin.
            // Only closing is raised, and by at most GRIPPER_STALL_BASELINE_RAISE_MAX_NM.
            let driven = if (desired_g - p_meas).abs() > 1e-3 { desired_g - p_meas } else { gap };
            let driven_closing = driven * close_dir > 0.0;
            let learned_close_nm = self.gripper_baseline_threshold(p_meas, true, crate::gripper_baseline::SLOW_BAND_MAX_RAD_S * 0.5);
            let stall_nm = match learned_close_nm.filter(|_| driven_closing) {
                Some(t) => t.clamp(GRIPPER_STALL_LATCH_NM, GRIPPER_STALL_LATCH_NM + GRIPPER_STALL_BASELINE_RAISE_MAX_NM),
                None => GRIPPER_STALL_LATCH_NM,
            };
            // Stream contact regulator (gripper_policy.stream_contact_speed_rad_s): uses the same
            // shared `GripperContactDetector` (net-progress watermark window, moving torque floors,
            // sustained tick counts; no single-sample or instantaneous-velocity shortcuts). From
            // contact the closing command creeps at the contact speed while |τ| < target_nm and
            // its lead over the jaw is scaled by target_nm / |τ| above it, so the grip settles
            // near target_nm whatever the stiffness.
            // A learned baseline moves the contact detection to baseline + margin; the regulated
            // grip torque stays contact_torque_nm, raised by at most GRIPPER_STREAM_TARGET_RAISE_MAX_NM.
            let v_cmd = self.commanded_velocities.get(g_idx).copied().unwrap_or(0.0);
            let profile_cap = self.config.gripper_policy.as_ref().and_then(|p| p.max_close_torque_nm);
            let contact_torque_nm = self.config.gripper_policy.as_ref().and_then(|p| p.contact_torque_nm);
            let stream_detect_nm = crate::gripper_baseline::closing_contact_threshold(self.gripper_baseline.as_ref(), p_meas,
                crate::gripper_baseline::SLOW_BAND_MAX_RAD_S * 0.5,
                contact_torque_nm, profile_cap).map(|t| t.0);
            let regulator = self.config.gripper_policy.as_ref()
                .and_then(|p| Some((p.contact_torque_nm?, p.stream_contact_speed_rad_s?)))
                .map(|(c, speed)| {
                    let d = stream_detect_nm.unwrap_or(c);
                    (d.clamp(c, c + GRIPPER_STREAM_TARGET_RAISE_MAX_NM), speed)
                })
                .filter(|_| has_torque_feedback && self.is_torqued);
            let ceiling_est_nm = pos_force_info
                .and_then(|info| info.ceiling_torque_estimate_nm)
                .filter(|v| v.is_finite() && *v > 0.0);
            let stream_window_speed = {
                let v = f64::from(v_cmd.abs());
                if v > 1e-4 {
                    Some(v)
                } else {
                    pos_force_info
                        .map(|info| f64::from(info.close_speed_rad_s))
                        .filter(|v| v.is_finite() && *v > 0.0)
                }
            };
            match (regulator, self.gripper_stream_target) {
                (Some((target_nm, speed)), Some(stream_g)) if is_bus_fresh && p_meas.is_finite() && p_cmd.is_finite() => {
                    let tau = tau_g.abs();
                    self.gripper_stream_contact = match self.gripper_stream_contact {
                        None => {
                            let pushing = (p_cmd - p_meas) * close_dir > 1e-3 || (stream_g - p_meas) * close_dir > 1e-3;
                            if !pushing {
                                self.gripper_stream_contact_detector.reset();
                                None
                            } else {
                                let eval = self.gripper_stream_contact_detector.step(&crate::motion::GripperContactInput {
                                    baseline: self.gripper_baseline.as_ref(),
                                    contact_torque_nm,
                                    max_close_torque_nm: profile_cap,
                                    ceiling_torque_estimate_nm: ceiling_est_nm,
                                    stopped_stall_nm: Some(stall_nm),
                                    measured_pos: p_meas,
                                    dir: close_dir,
                                    baseline_speed: crate::gripper_baseline::SLOW_BAND_MAX_RAD_S * 0.5,
                                    window_speed: stream_window_speed,
                                    tau_abs: tau,
                                    dt,
                                    torque_feedback: has_torque_feedback,
                                    active: pushing,
                                });
                                eval.triggered.then(|| {
                                    self.gripper_stream_contact_detector.reset();
                                    let lead = ((p_cmd - p_meas) * close_dir).max(0.0);
                                    let scale = if tau > target_nm { target_nm / tau } else { 1.0 };
                                    GripperStreamContact { at_rad: p_meas, limit_rad: p_meas + close_dir * lead * scale }
                                })
                            }
                        }
                        // the jaw opened past the contact point, or closed on with little torque
                        Some(c) if (p_meas - c.at_rad) * close_dir <= -GRIPPER_FORCE_RELEASE_MARGIN_RAD => {
                            self.gripper_stream_contact_detector.reset();
                            None
                        }
                        Some(c) if tau < 0.5 * target_nm && (p_meas - c.at_rad) * close_dir > GRIPPER_STREAM_CONTACT_LOST_RAD => {
                            self.gripper_stream_contact_detector.reset();
                            None
                        }
                        Some(mut c) => {
                            self.gripper_stream_contact_detector.reset();
                            if tau >= target_nm {
                                let lead = ((c.limit_rad - p_meas) * close_dir).max(0.0);
                                c.limit_rad = p_meas + close_dir * lead * (target_nm / tau);
                            } else {
                                // at most one step ahead of what was written last tick
                                let base = if (c.limit_rad - p_cmd) * close_dir > 0.0 { p_cmd } else { c.limit_rad };
                                c.limit_rad = base + close_dir * speed * dt as f32;
                            }
                            Some(c)
                        }
                    };
                }
                (Some(_), Some(_)) => {
                    // late feedback: keep an engaged limit (gripper_lead_cap needs fresh feedback),
                    // but do not carry unlatched contact ticks across stale gaps.
                    if self.gripper_stream_contact.is_none() {
                        self.gripper_stream_contact_detector.reset();
                    }
                }
                _ => {
                    self.gripper_stream_contact = None;
                    self.gripper_stream_contact_detector.reset();
                }
            }

            // Torque cap: |τ| above max_close_torque_nm while the jaw is driven closed latches
            // the stall whatever the jaw speed (a deforming object or a flexing finger keeps
            // the jaw moving, so the stall rule below never sees it still; 2026-11-20 a finger
            // broke at 5 N·m). Every mode reads gripper_stalled: macro gripper moves, servo
            // streams (teleop, policies) and whole-arm references (gripper_hold_filter).
            if !self.gripper_stalled { self.gripper_force_capped = false; }
            if !(self.gripper_stalled && self.gripper_force_capped) { self.gripper_cap_ramp = None; }
            let closing = (p_cmd - p_meas) * close_dir > 1e-3 || (desired_g - p_meas) * close_dir > 1e-3 || v_cmd * close_dir > 1e-3;
            let opening = !closing
                && ((p_cmd - p_meas) * close_dir < -1e-3 || (desired_g - p_meas) * close_dir < -1e-3 || v_cmd * close_dir < -1e-3);
            let active_gripper_motion = self.active_trajectory.as_ref().and_then(|a| match &a.reference {
                crate::motion::Reference::Gripper(gm) if gm.gripper_index == g_idx => Some(gm),
                _ => None,
            });
            let motion_cap = active_gripper_motion.and_then(|gm| gm.policy.max_close_torque_nm);
            let force_cap = match (profile_cap, motion_cap) {
                (Some(profile), Some(motion)) => Some(profile.min(motion)),
                _ => profile_cap.or(motion_cap),
            };
            // closing: |τ| over the cap; opening: the torque pushing open over the cap (signed, so
            // releasing a squeezed object, whose torque still pushes closed, does not trip it)
            let over_cap = is_bus_fresh && has_torque_feedback && force_cap.is_some_and(|cap|
                (closing && tau_g.abs() > cap) || (opening && -tau_g * close_dir > cap));
            let cap_dir = if opening { -close_dir } else { close_dir };
            self.gripper_force_ticks = if over_cap { self.gripper_force_ticks.saturating_add(1) } else { 0 };
            let new_over_cap = over_cap && !self.gripper_over_cap_prev;
            self.gripper_over_cap_prev = over_cap;

            if force_cap.is_some() && closing && self.is_torqued && (!is_bus_fresh || !has_torque_feedback) {
                if !(self.gripper_stalled && self.gripper_force_capped) {
                    if self.rt_executor_owned {
                        crate::rt_core::ops::gripper_force_diag()
                            .record_feedback_unavailable(is_bus_fresh, has_torque_feedback);
                    } else {
                        tracing::warn!(
                            "Gripper close stopped: feedback_fresh={is_bus_fresh} torque_feedback={has_torque_feedback} while max_close_torque_nm is active; holding"
                        );
                    }
                }
                self.gripper_stalled = true;
                self.gripper_force_capped = true;
                self.gripper_force_ticks = 0;
                self.gripper_stall_sign = close_dir;
                self.gripper_high_torque_ticks = 0;
                self.gripper_low_torque_ticks = 0;
                self.gripper_stall_window.reset();
                self.clear_gripper_stream_target();
                self.gripper_stream_contact = None;
                self.gripper_stream_contact_detector.reset();
                let hold_q = if p_meas.is_finite() {
                    if let Some(lim) = self.config.limits.get(g_idx) {
                        p_meas.clamp(lim.min_position, lim.max_position)
                    } else {
                        p_meas
                    }
                } else {
                    p_cmd
                };
                if g_idx < self.commanded_positions.len() { self.commanded_positions[g_idx] = hold_q; }
                if g_idx < self.commanded_velocities.len() { self.commanded_velocities[g_idx] = 0.0; }
                if g_idx < self.target_positions.len() { self.target_positions[g_idx] = hold_q; }
                if let Some(ref mut st) = self.servo_target {
                    if st.len() > g_idx { st[g_idx] = hold_q; }
                }
                self.gripper_motion_hold = Some((hold_q, close_dir));
                self.note_motion_limit(MotionLimitReason::GripperForce, Some(g_idx));
            } else if !is_bus_fresh {
                self.gripper_high_torque_ticks = 0;
                self.gripper_low_torque_ticks = 0;
                self.gripper_stall_window.reset();
            } else if self.gripper_force_ticks >= GRIPPER_FORCE_CAP_TICKS {
                // latch, or refresh a latch that still presses, at the measured position; every
                // new over-cap episode counts a trip (also one that refreshes a latch)
                if new_over_cap {
                    self.gripper_force_trips += 1;
                    let lead = ((p_cmd - p_meas) * cap_dir).max(0.0);
                    match self.gripper_cap_ramp.as_mut().filter(|_| self.gripper_stalled && self.gripper_force_capped) {
                        Some(r) => r.trip(tau_g.abs(), lead),
                        None => self.gripper_cap_ramp = Some(crate::motion::CapRamp::from_trip(tau_g.abs(), lead)),
                    }
                    let trips = self.gripper_cap_ramp.map_or(1, |r| r.trips);
                    if self.rt_executor_owned {
                        crate::rt_core::ops::gripper_force_diag().record_cap_trip(
                            tau_g.abs(),
                            force_cap.unwrap_or(0.0),
                            p_meas,
                            trips,
                        );
                    } else {
                        tracing::warn!("Gripper torque cap: |tau| {:.2} N·m above {:.2} N·m at {p_meas:.3} rad (trip {trips} on this contact); holding",
                            tau_g.abs(), force_cap.unwrap_or(0.0));
                    }
                }
                self.gripper_stalled = true;
                self.gripper_force_capped = true;
                self.gripper_force_ticks = 0;
                self.gripper_stall_sign = cap_dir;
                self.gripper_high_torque_ticks = 0;
                self.gripper_low_torque_ticks = 0;
                self.gripper_stall_window.reset();
                self.gripper_stream_contact_detector.reset();
                if p_meas.is_finite() {
                    if g_idx < self.commanded_positions.len() { self.commanded_positions[g_idx] = p_meas; }
                    if g_idx < self.commanded_velocities.len() { self.commanded_velocities[g_idx] = 0.0; }
                    if g_idx < self.target_positions.len() { self.target_positions[g_idx] = p_meas; }
                    if let Some(ref mut st) = self.servo_target {
                        if st.len() > g_idx { st[g_idx] = p_meas; }
                    }
                    if let Some(h) = self.gripper_motion_hold.as_mut() { *h = (p_meas, cap_dir); }
                }
                self.note_motion_limit(MotionLimitReason::GripperForce, Some(g_idx));
                // a stream that keeps tripping the cap on one contact is stopped
                if new_over_cap && self.gripper_stream_target.is_some()
                    && self.gripper_cap_ramp.is_some_and(|r| r.exhausted()) {
                    if self.rt_executor_owned {
                        crate::rt_core::ops::gripper_force_diag()
                            .record_stream_stopped(crate::motion::CAP_RAMP_MAX_TRIPS);
                    } else {
                        tracing::warn!("Gripper torque cap tripped {} times on one contact under a stream; stopping the stream", crate::motion::CAP_RAMP_MAX_TRIPS);
                    }
                    self.stop_motion();
                }
            } else if !self.gripper_stalled && gripper_hw_overload && should_latch_hw_overload {
                self.gripper_stalled = true;
                let dir = if gap.abs() > 1e-3 {
                    gap
                } else if (desired_g - p_meas).abs() > 1e-3 {
                    desired_g - p_meas
                } else if has_torque_feedback && tau_g.abs() > 1e-3 {
                    tau_g
                } else if has_load_feedback && load_g.abs() > 1e-3 {
                    load_g
                } else if self.gripper_stall_sign != 0.0 {
                    self.gripper_stall_sign
                } else {
                    close_dir
                };
                self.gripper_stall_sign = if dir >= 0.0 { 1.0 } else { -1.0 };
                self.gripper_low_torque_ticks = 0;
                self.gripper_high_torque_ticks = 0;
                self.gripper_stall_window.reset();
                self.gripper_stream_contact_detector.reset();
                if let Some(&hold) = self.measured_positions.get(g_idx) {
                    if g_idx < self.commanded_positions.len() {
                        self.commanded_positions[g_idx] = hold;
                    }
                    if g_idx < self.target_positions.len() {
                        self.target_positions[g_idx] = hold;
                    }
                    if let Some(ref mut st) = self.servo_target {
                        if st.len() > g_idx {
                            st[g_idx] = hold;
                        }
                    }
                }
            } else if !self.gripper_stalled && !gripper_hw_overload {
                // When driven open, only torque pushing in the opening direction (`-close_dir`)
                // counts as stall effort — residual closing preload from a closed stop or squeeze
                // (`tau_g * close_dir > 0`) must not falsely latch an opening stall while the
                // command unwinds (same signed opening rule as `over_cap` above). Closing and idle
                // keep unsigned `|tau_g| >= stall_nm`.
                let opening_drive = active_gripper_motion
                    .is_some_and(|gm| (gm.target - gm.start) * close_dir < -1e-6)
                    || (active_gripper_motion.is_none() && opening);
                let high_effort = if has_torque_feedback {
                    // the stream contact regulator holds the grip instead of the stall hold at
                    // the measured jaw (which reads ~0 N·m on a rigid object and re-squeezes);
                    // the threshold is raised to the learned free-motion torque + margin where
                    // the jaw needs more than GRIPPER_STALL_LATCH_NM to move
                    // during a calibration stroke the command must also lead the jaw: a free jaw
                    // settling onto its target reads its friction torque at low speed with the
                    // command next to it, and every stall fails the calibration
                    let torque_high = if opening_drive {
                        -tau_g * close_dir >= stall_nm
                    } else {
                        tau_g.abs() >= stall_nm
                    };
                    self.gripper_stream_contact.is_none()
                        && torque_high
                        && (gap.abs() > GRIPPER_STALL_MIN_LEAD_RAD
                            || (self.gripper_calibration.is_none()
                                && !self.macro_run.as_ref().is_some_and(|run| run.calibration.is_some())))
                } else {
                    let stall_load_thresh = self.config.gripper_policy.as_ref()
                        .filter(|p| p.holding_mode == crate::model::HoldingMode::LoadAndGap)
                        .and_then(|p| p.holding_load_fraction)
                        .map(|frac| (frac * 1.25).clamp(0.18, 0.35))
                        .unwrap_or(0.35);
                    let load_condition = if has_load_feedback { load_g.abs() > stall_load_thresh } else { true };
                    gap.abs() > 0.08 && load_condition
                };
                let active_gripper_speed = active_gripper_motion
                    .map(|gm| gm.planned_speed)
                    .or(stream_window_speed)
                    .filter(|v| v.is_finite() && *v > 0.0);
                let travel_dir = active_gripper_motion
                    .and_then(|gm| {
                        let d = gm.target - gm.start;
                        (d.abs() > 1e-6).then_some(d.signum())
                    })
                    .or_else(|| (gap.abs() > 1e-3).then_some(gap.signum()))
                    .or_else(|| ((desired_g - p_meas).abs() > 1e-3).then_some((desired_g - p_meas).signum()))
                    .or_else(|| (v_cmd.abs() > 1e-4).then_some(v_cmd.signum()))
                    .or_else(|| (tau_g.abs() > 1e-3).then_some(tau_g.signum()))
                    .unwrap_or(close_dir);
                let base_window_s: f64 = if has_torque_feedback { 0.10 } else { 0.18 };
                let stall_window_s = crate::motion::gripper_progress_window_s(active_gripper_speed, base_window_s);

                if self.gripper_stall_window.step_sustained(
                    high_effort,
                    p_meas,
                    travel_dir,
                    dt,
                    stall_window_s,
                    &mut self.gripper_high_torque_ticks,
                    crate::motion::GRIPPER_CONTACT_TICKS,
                ) {
                    self.gripper_stalled = true;
                    self.gripper_stall_window.reset();
                    self.gripper_stream_contact_detector.reset();
                    let dir = if gap.abs() > 1e-3 { gap } else { tau_g };
                    self.gripper_stall_sign = if dir >= 0.0 { 1.0 } else { -1.0 };
                    self.gripper_low_torque_ticks = 0;
                    if let Some(&hold) = self.measured_positions.get(g_idx) {
                        if g_idx < self.commanded_positions.len() { self.commanded_positions[g_idx] = hold; }
                        if g_idx < self.target_positions.len() { self.target_positions[g_idx] = hold; }
                        if let Some(ref mut st) = self.servo_target {
                            if st.len() > g_idx {
                                st[g_idx] = hold;
                            }
                        }
                    }
                }
            } else if self.gripper_stalled && self.gripper_force_capped && self.gripper_stream_target.is_some() {
                // torque-cap latch under a stream: held until the stream opens (intake) or ends.
                // While the stream still asks to close, the grip ramps back in from the measured
                // jaw (crate::motion::CapRamp, at most GRIPPER_STREAM_CAP_RAMP_RAD_S) until |τ| reaches
                // GRIPPER_STREAM_CAP_HOLD_FRACTION of the cap, then holds; a sample over the cap
                // latches at the measured jaw again (branch above).
                self.gripper_high_torque_ticks = 0;
                self.gripper_low_torque_ticks = 0;
                self.gripper_stall_window.reset();
                let stream_g = self.gripper_stream_target.unwrap_or(p_cmd);
                let want = (stream_g - p_cmd) * close_dir;
                let hold_nm = force_cap.map(|c| GRIPPER_STREAM_CAP_HOLD_FRACTION * c);
                if let Some(hold_nm) = hold_nm.filter(|_| has_torque_feedback && self.is_torqued && want > 1e-4 && p_cmd.is_finite()
                    && self.safety.state().is_operational()) {
                    let ramp = self.gripper_cap_ramp.get_or_insert_with(crate::motion::CapRamp::unknown);
                    let step = ramp.step(tau_g.abs(), hold_nm, (GRIPPER_STREAM_CAP_RAMP_RAD_S * dt as f32).min(want));
                    if step > 0.0 {
                        let mut next = p_cmd + close_dir * step;
                        if let Some(lead) = self.config.gripper_policy.as_ref().and_then(|p| p.max_lead_rad) {
                            if p_meas.is_finite() && (next - p_meas) * close_dir > lead { next = p_meas + close_dir * lead; }
                        }
                        if let Some(lim) = self.config.limits.get(g_idx) { next = next.clamp(lim.min_position, lim.max_position); }
                        if g_idx < self.commanded_positions.len() { self.commanded_positions[g_idx] = next; }
                        if g_idx < self.commanded_velocities.len() { self.commanded_velocities[g_idx] = 0.0; }
                        if g_idx < self.target_positions.len() { self.target_positions[g_idx] = next; }
                        if let Some(h) = self.gripper_motion_hold.as_mut() { h.0 = next; }
                    }
                }
            } else if self.gripper_stalled {
                self.gripper_high_torque_ticks = 0;
                self.gripper_stall_window.reset();
                let is_released = if has_torque_feedback {
                    tau_g.abs() < GRIPPER_STALL_RELEASE_NM
                } else {
                    gap * self.gripper_stall_sign < -0.005
                };
                if is_released {
                    self.gripper_low_torque_ticks += 1;
                    if self.gripper_low_torque_ticks >= 6 {
                        self.gripper_stalled = false;
                        self.gripper_low_torque_ticks = 0;
                    }
                } else {
                    self.gripper_low_torque_ticks = 0;
                }
            } else {
                self.gripper_high_torque_ticks = 0;
                self.gripper_low_torque_ticks = 0;
                self.gripper_stall_window.reset();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_gripper_stall_latches_at_active_motion_cap_below_profile_cap() {
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
        let g = inner.config.gripper_index().unwrap();
        let mut policy = inner.config.gripper_policy.clone().unwrap();
        assert_eq!(policy.max_close_torque_nm, Some(1.0));
        let request = GripperRequest {
            command: GripperCommand::Close, fraction: None, grasp: true, speed: 0.3, timeout_s: None, tag: None,
        };
        inner.apply_child_close_torque(&request, &mut policy, g, Some(0.4));
        let motion = GripperMotion::new(request, policy, inner.config.limits[g].clone(), -2.0, g);
        inner.target_positions[g] = motion.target;
        inner.active_trajectory = Some(ActiveTrajectory::new(Some(1), Reference::Gripper(Box::new(motion))));
        inner.is_torqued = true;
        inner.measured_positions[g] = -2.0;
        inner.commanded_positions[g] = -1.95;
        inner.torques[g] = 0.39;
        inner.tick_gripper_stall(0.02);
        assert!(!inner.gripper_stalled);

        inner.torques[g] = 0.45;
        inner.tick_gripper_stall(0.02);
        assert!(inner.gripper_stalled && inner.gripper_force_capped);
        assert_eq!(inner.commanded_positions[g], inner.measured_positions[g]);
        assert_eq!(inner.gripper_cap_ramp.unwrap().trips, 1);
    }
}
