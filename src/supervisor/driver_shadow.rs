//! Driver installation, unload settle, retired queue drains, and torque-shadow helpers.

#[allow(unused_imports)]
use super::*;

impl SupervisorInner {
    /// Zero-allocation monotonic bump of [`Self::motion_generation`] on motion lifecycle changes.
    #[inline]
    pub(crate) fn bump_motion_generation(&mut self) {
        self.motion_generation = self.motion_generation.wrapping_add(1).max(1);
    }

    #[inline]
    pub(super) fn motion_state_fingerprint(&self) -> u64 {
        let mut h = 0xcbf29ce484222325u64;
        let mut mix = |v: u64| {
            h ^= v;
            h = h.wrapping_mul(0x100000001b3);
        };
        let traj_tag = self
            .active_trajectory
            .as_ref()
            .map_or(0u64, |t| t.action_id.unwrap_or(u64::MAX));
        mix(traj_tag);
        mix(u64::from(self.servo_target.is_some()));
        mix(u64::from(self.servo_stream_active));
        let gc_tag = match self.gravity_comp.as_ref().map(|g| &g.phase) {
            None => 0u64,
            Some(crate::gravity_comp::GravityCompPhase::RampIn) => 1,
            Some(crate::gravity_comp::GravityCompPhase::Active) => 2,
            Some(crate::gravity_comp::GravityCompPhase::Exiting { .. }) => 3,
            Some(crate::gravity_comp::GravityCompPhase::ExitFailed { .. }) => 4,
        };
        mix(gc_tag);
        #[cfg(feature = "policy-runtime")]
        let policy_tag = self.policy_run.as_ref().map_or(0u64, |p| p.action_id.max(1));
        #[cfg(not(feature = "policy-runtime"))]
        let policy_tag = 0u64;
        mix(policy_tag);
        mix(self.applied_stop_gen());
        mix(self.safety.epoch_id());
        h.max(1)
    }

    #[inline]
    pub(super) fn sync_motion_generation_for_publish(&mut self) {
        let fp = self.motion_state_fingerprint();
        if self.last_published_motion_fp != 0 && self.last_published_motion_fp != fp {
            self.bump_motion_generation();
        }
        self.last_published_motion_fp = fp;
    }

    /// Pop one retired `ActiveTrajectory` for off-thread drop (0 alloc, 0 drop).
    pub fn pop_retired_trajectory(&mut self) -> Option<ActiveTrajectory> {
        self.retired_trajectories.pop_front()
    }

    /// True when the supervisor has guaranteed off-thread retirement capacity for a new `MacroRun`
    /// so retiring it on `armd-control` can never fall back to freeing heap strings on the RT
    /// thread. Always `true` in Legacy mode (off-RT).
    pub fn can_admit_macro_run(&self) -> bool {
        !self.rt_executor_owned
            || self.retired_macro_runs.len() + usize::from(self.macro_run.is_some())
                < self.retired_macro_runs.capacity()
    }

    /// Queue a replaced `MacroRun` for off-thread drop when owned by the RT executor
    /// (prevents dropping heap-backed `phase` / `SubState::Failed` strings on `armd-control`).
    pub(crate) fn retire_macro_run(&mut self, mut run: crate::macro_action::MacroRun) {
        if self.move_samples_spares.len() < crate::gripper_calib::executor::MOVE_SAMPLES_SPARE_LIMIT {
            if let Some(stroke) = run.calibration.as_mut().and_then(|cal| cal.stroke.take()) {
                self.recycle_move_samples_rt(stroke.record.samples);
            }
        }
        if self.rt_executor_owned
            && self.retired_macro_runs.len() < self.retired_macro_runs.capacity()
        {
            self.retired_macro_runs.push_back(run);
        }
    }

    /// Number of retired `MacroRun` instances currently queued for off-thread drop.
    pub fn retired_macro_runs_len(&self) -> usize {
        self.retired_macro_runs.len()
    }

    /// Pop one retired `MacroRun` for off-thread drop (0 alloc, 0 drop).
    pub fn pop_retired_macro_run(&mut self) -> Option<crate::macro_action::MacroRun> {
        self.retired_macro_runs.pop_front()
    }

    /// True when the supervisor has guaranteed off-thread retirement capacity (or unconditional
    /// RT spare recycling) for a new `PolicyRun` so ending it on `armd-control` never frees heap
    /// fields on the RT thread.
    #[cfg(feature = "policy-runtime")]
    pub fn can_admit_policy_run(&self) -> bool {
        if self.rt_executor_owned {
            self.policy_run.is_none() && self.policy_run_spare.is_some()
        } else {
            true
        }
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn record_pending_policy_close(&mut self, action_id: u64) {
        if action_id > self.pending_policy_close_max {
            self.pending_policy_close_max = action_id;
        }
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn has_pending_policy_close(&self) -> bool {
        self.pending_policy_close_max != 0
    }

    /// Flushes any pending post-publication policy stream close into the durable atomic watermark
    /// (zero allocations, zero drop risk). Returns the flushed high-water mark (0 if none).
    #[cfg(feature = "policy-runtime")]
    pub(crate) fn flush_pending_policy_close_watermark(&mut self) -> u64 {
        let max_id = std::mem::replace(&mut self.pending_policy_close_max, 0);
        if max_id != 0 {
            self.atomic_closed_policy_action_id
                .fetch_max(max_id, Ordering::Release);
        }
        max_id
    }

    /// Test-only helper: initializes RT executor mode, preallocated `PolicyRun` spare, and
    /// triple-buffer observation prewarm on a standalone `SupervisorInner` for counting-allocator
    /// tests (`tests/test_target_consume_alloc/main.rs`).
    #[doc(hidden)]
    #[cfg(feature = "policy-runtime")]
    #[cfg(any(test, feature = "testing"))]
    pub fn init_rt_policy_spare_for_test(
        &mut self,
        boot: crate::rt_core::broker::BootId,
    ) -> crate::policy_runtime::PolicyAuthorization {
        self.rt_executor_owned = true;
        self.boot_id = boot;
        self.policy_run_spare = Some(crate::policy_runtime::PolicyRun::preallocated_rt_spare(
            self.rt_policy_auth.clone(),
        ));
        self.prewarm_rt_buffers();
        self.rt_policy_auth.clone()
    }

    /// Queue a finished `PolicyRun` for off-thread drop when owned by the RT executor
    /// (prevents dropping heap strings/vectors on `armd-control`).
    #[cfg(feature = "policy-runtime")]
    pub(crate) fn retire_policy_run(&mut self, run: crate::policy_runtime::PolicyRun) {
        if self.rt_executor_owned
            && self.retired_policy_runs.len() < self.retired_policy_runs.capacity()
        {
            self.retired_policy_runs.push_back(run);
        }
    }

    /// Number of retired `PolicyRun` instances currently queued for off-thread drop.
    #[cfg(feature = "policy-runtime")]
    pub fn retired_policy_runs_len(&self) -> usize {
        self.retired_policy_runs.len()
    }

    /// Pop one retired `PolicyRun` for off-thread drop (0 alloc, 0 drop).
    #[cfg(feature = "policy-runtime")]
    pub fn pop_retired_policy_run(&mut self) -> Option<crate::policy_runtime::PolicyRun> {
        self.retired_policy_runs.pop_front()
    }

    /// Current exact count of suppressed `"Stopped hold output failed"` log events pending the
    /// next 1/s log window (or deferred-ring retry).
    pub fn hold_tx_error_suppressed(&self) -> u64 {
        self.hold_tx_error_suppressed
    }

    /// Per-`(joint, slot)` (`index = joint * 2 + slot`) consecutive stopped-hold ticks without
    /// reaching the transport.
    pub fn hold_tx_no_progress_ticks(&self) -> &[u32] {
        &self.hold_tx_no_progress_ticks
    }

    /// Return an `UnloadSettle` buffer to `unload_settle_spare` (resetting its logical state
    /// without freeing its preallocated sample ring; any overflow is retired off-thread on RT).
    pub(crate) fn clear_unload_settle(&mut self) {
        if let Some(mut settle) = self.unload_settle.take() {
            settle.pending_s = 0.0;
            settle.held_s = 0.0;
            settle.held_since_s = None;
            settle.samples.clear();
            settle.last_report_s = None;
            if self.unload_settle_spare.is_none() {
                self.unload_settle_spare = Some(settle);
            } else {
                self.push_retired_stop(crate::rt_core::urgent::RetiredStopPayloads {
                    unload_settle: Some(settle),
                    ..Default::default()
                });
            }
        }
    }

    /// One control tick of the unload settle: the static resting-pose conditions must hold
    /// continuously for [`UNLOAD_SETTLE_HOLD`] and the arm must be stationary over that
    /// window ([`Self::unload_still_violation`]); then torque is cut. A settle pending past
    /// the hold logs which condition blocks it, at most once per second.
    pub(super) fn step_unload_settle(&mut self, dt: f64) {
        let cap = ((UNLOAD_SETTLE_HOLD.as_secs_f64() * f64::from(self.config.control_frequency_hz.max(1)))
            .ceil() as usize
            + 16)
            .max(64);
        let settle_opt = self
            .unload_settle
            .take()
            .or_else(|| self.unload_settle_spare.take())
            .or_else(|| (!self.rt_executor_owned).then(|| UnloadSettle::with_capacity(cap)));
        let Some(mut settle) = settle_opt else {
            // Fail-closed on RT without allocating if spare was ever exhausted: hold resting pose.
            let g_idx = self.config.gripper_index();
            let saved_gripper = g_idx.and_then(|g| self.commanded_positions.get(g).copied());
            copy_into(&mut self.commanded_positions, self.config.resting_positions());
            if let (Some(g), Some(pos)) = (g_idx, saved_gripper) {
                if let Some(slot) = self.commanded_positions.get_mut(g) { *slot = pos; }
            }
            copy_into(&mut self.target_positions, &self.commanded_positions);
            self.commanded_velocities.fill(0.0);
            return;
        };
        settle.pending_s += dt;
        let rt_mode = self.rt_executor_owned;
        let static_ok = if rt_mode {
            match self.check_resting_pose_rt(true) {
                RtRestingCheck::AtRest => true,
                RtRestingCheck::OffRest => false,
                RtRestingCheck::LockContended => {
                    self.record_disable_lock_contention();
                    false
                }
            }
        } else {
            self.is_resting_pose_static_ok()
        };
        if static_ok {
            let since = *settle.held_since_s.get_or_insert(settle.pending_s);
            settle.held_s = settle.pending_s - since;
            let oldest = settle.pending_s - UNLOAD_SETTLE_HOLD.as_secs_f64() - 1e-6;
            while settle.samples.front().is_some_and(|s| s.t < oldest) { settle.samples.pop_front(); }
            if settle.samples.capacity() > 0 && settle.samples.len() == settle.samples.capacity() {
                settle.samples.pop_front();
            }
            settle.samples.push_back(UnloadSettleSample::from_slices(
                settle.pending_s,
                &self.measured_positions,
                &self.measured_velocities,
            ));
        } else {
            settle.held_s = 0.0;
            settle.held_since_s = None;
            settle.samples.clear();
        }
        let settled_ok = static_ok
            && if rt_mode {
                self.unload_still_ok_rt(&settle)
            } else {
                self.is_unload_still_ok(&settle)
            };
        if settled_ok {
            let pending_s = settle.pending_s;
            // Always recycle `settle` into `unload_settle_spare` (zero drop on RT).
            self.unload_settle = Some(settle);
            self.clear_unload_settle();
            self.pending_normal_unload = false;
            if !rt_mode {
                tracing::info!(
                    "Arm settled cleanly at home position for {} ms after {:.2} s; safely cutting torque to Standby/Idle.",
                    UNLOAD_SETTLE_HOLD.as_millis(), pending_s
                );
            }
            let watchdog_park = self.watchdog_park.take().is_some();
            let park_action_id = self
                .last_action
                .as_ref()
                .filter(|a| a.is_running() && a.kind == "park")
                .map(|a| a.id);
            self.begin_park_disable_transition(watchdog_park, park_action_id);
            return;
        }
        if !rt_mode {
            let report_after = UNLOAD_SETTLE_HOLD.as_secs_f64() + UNLOAD_SETTLE_REPORT_AFTER_S;
            if settle.pending_s >= report_after && settle.last_report_s.is_none_or(|t| settle.pending_s - t >= 1.0) {
                let blocker = self
                    .resting_pose_static_violation()
                    .or_else(|| self.unload_still_violation(&settle))
                    .unwrap_or_else(|| "settle pending".into());
                tracing::warn!("Unload settle pending for {:.1} s: {blocker}", settle.pending_s);
                settle.last_report_s = Some(settle.pending_s);
            }
        }
        // Not yet stably at rest: hold the home target in place (0 alloc). Gripper keeps its
        // command: driving it to the home value would squeeze anything still in the jaw.
        let g_idx = self.config.gripper_index();
        let saved_gripper = g_idx.and_then(|g| self.commanded_positions.get(g).copied());
        copy_into(&mut self.commanded_positions, self.config.resting_positions());
        if let (Some(g), Some(pos)) = (g_idx, saved_gripper) {
            if let Some(slot) = self.commanded_positions.get_mut(g) {
                *slot = pos;
            }
        }
        copy_into(&mut self.target_positions, &self.commanded_positions);
        self.commanded_velocities.fill(0.0);
        self.unload_settle = Some(settle);
    }

    /// Blocker of a pending unload settle, for watchdog reporting.
    pub(super) fn unload_settle_blocker(&self) -> Option<String> {
        if self.active_trajectory.is_some() { return Some("park trajectory still running".into()); }
        self.resting_pose_static_violation()
            .or_else(|| self.unload_settle.as_ref().and_then(|s| self.unload_still_violation(s)))
    }

    /// Whether stopped-hold TX stalling is allowed to install `CAN_TX_STALLED`.
    /// Never overwrites `EStop`, `ThermalTrip`, `MitOwner::Lost`, an already-latched
    /// `CanTxStalled`, or a saturated off-thread reclamation queue.
    pub(super) fn can_escalate_to_can_tx_stalled(&self) -> bool {
        if self.hold_tx_stalled_latched || self.e_stop_latched.load(Ordering::SeqCst) {
            return false;
        }
        if self.safety.has_latched_fault_kind(crate::safety::FaultKind::Estop)
            || self.safety.has_latched_fault_kind(crate::safety::FaultKind::ThermalTrip)
            || self.safety.has_latched_fault_kind(crate::safety::FaultKind::CanTxStalled)
        {
            return false;
        }
        if matches!(
            self.safety.state(),
            SafetyState::EStop
                | SafetyState::Fault(FaultReason::ThermalTrip { .. } | FaultReason::CanTxStalled)
        ) {
            return false;
        }
        if self.mit.owner == crate::mit::MitOwner::Lost {
            return false;
        }
        self.safety.can_accept_fault_transition()
    }

    /// Attach a driver, bind tick-epilogue ownership of the single J7 `PosForce` emitter, wire
    /// the stopped-disable gate, cache its lock-free clock, gripper capabilities, and
    /// terminal-capture-only initial snapshot (without mutating hardware park/torque-off
    /// interlock `last_poll_*` fields before the first poll), capture the owner driver snapshot,
    /// and initialize owner torque intent to `On` (R10 hold-by-default).
    pub(crate) fn install_driver(&mut self, mut driver: Box<dyn ArmDriver>) {
        // Non-mock drivers never use the mock servo model.
        self.mock_servo = None;
        driver.set_estop_gate(self.estop_gate());
        driver.pos_force_mut().set_external_pos_force_emitter(true);
        driver.set_stopped_disable_gate(self.stopped_disable_gate());
        driver.set_rest_envelope(self.rest_pose_envelope());
        self.motor_settings_driver_generation += 1;
        self.driver_clock = driver.driver_clock();
        self.last_valid_motor_rx = [None; crate::model::MAX_MOTION_DOF];
        self.pending_driver_bus_loss_notify = false;
        let caps = driver.capabilities();
        self.driver_has_torque_feedback = caps.torque_feedback;
        self.driver_has_load_feedback = caps.load_feedback;
        if let Some(pf) = self
            .config
            .gripper_index()
            .and_then(|g| driver.pos_force().gripper_pos_force_info().filter(|info| info.joint == g))
        {
            self.driver_gripper_close_speed_limit =
                (pf.close_speed_rad_s.is_finite() && pf.close_speed_rad_s > 0.0)
                    .then_some(pf.close_speed_rad_s);
            self.driver_gripper_ceiling_torque_estimate = pf
                .ceiling_torque_estimate_nm
                .filter(|v| v.is_finite() && *v > 0.0);
        }
        let driver_valid = driver.is_feedback_valid();
        self.driver_feedback_confirmed_cached = driver_valid;
        let poll_before = self.cached_driver_clock_now();
        let mut ages = Vec::with_capacity(self.config.dof);
        driver.feedback_ages_into(&mut ages);
        let mut cache = terminal_capture::CaptureDriverCache {
            enable_state: EnableState::Unknown,
            driver_caps: caps,
            supports_position_inhibits: driver.rt_ext().is_some_and(|ext| ext.supports_position_inhibits()),
            feedback_valid: driver_valid,
            ..terminal_capture::CaptureDriverCache::default()
        };
        cache.copy_ages_from(&ages, self.config.dof, poll_before);
        self.capture_driver_cache = cache;
        self.refresh_owner_driver_snapshot_from_ref(driver.as_ref());
        let dof = self.config.dof;
        if self.motor_errors.capacity() < dof {
            self.motor_errors.reserve(dof - self.motor_errors.len());
        }
        if driver.has_hardware_fault() {
            let mut status = Vec::with_capacity(dof);
            if driver.motor_status_into(&mut status) {
                self.motor_errors.resize_with(status.len(), || None);
                for (slot, &code) in self.motor_errors.iter_mut().zip(status.iter()) {
                    *slot = driver
                        .decode_motor_error_static(code)
                        .map(std::borrow::Cow::Borrowed)
                        .or_else(|| driver.decode_motor_error(code).map(std::borrow::Cow::Owned))
                        .map(|name| crate::model::MotorError { code, name });
                }
            }
        }
        self.torque_intent = crate::supervisor::TorqueIntent::On;
        #[cfg(not(target_arch = "wasm32"))]
        {
            let sh_on = self.torque_shadow.is_enabled();
            if sh_on {
                if let Some(prev) = self.driver.as_mut() {
                    let shadow_rt = &mut self.torque_shadow;
                    let _ = prev.with_mut(|old_drv| {
                        shadow_rt.drain_from_driver(old_drv);
                    });
                }
            }
            driver.shadow_mut().set_shadow_enabled(sh_on);
            driver.shadow_mut().attach_shadow_overflow(
                sh_on.then(|| Arc::clone(self.torque_shadow.overflow_atomics())),
            );
            let boot_sync = crate::torque::shadow::LiveBootSync {
                live_is_torqued: self.is_torqued,
                live_stopped: self.safety.state().is_stopped(),
                estop_latched: self.e_stop_latched.load(Ordering::SeqCst)
                    || matches!(self.safety.state(), SafetyState::EStop),
                has_fault: matches!(self.safety.state(), SafetyState::Fault(_)),
                failed_hold: self.enable_lifecycle
                    == driver_transitions::EnableLifecycle::FailedHold,
            };
            self.torque_shadow.reinit_for_driver_synced(
                &self.config,
                driver.shadow().shadow_vendor_kind(),
                driver.driver_clock(),
                boot_sync,
            );
            let default_force = driver
                .pos_force()
                .motor_current_cap()
                .and_then(|cap| cap.current_raw)
                .or_else(|| {
                    self.config
                        .damiao_gripper
                        .as_ref()
                        .filter(|g| g.mode == crate::model::DamiaoGripperMode::PosForce)
                        .map(|g| g.current_ceiling_raw)
                });
            let tracker = self.torque_shadow.tap_tracker_mut();
            tracker.default_gripper_force_raw = default_force;
            tracker.reset_faults(self.safety.latched_fault_kinds());
            tracker.reset_stop_and_lease_dedup();
            tracker.clear_grasp_dedup();
            self.torque_shadow.finish_pending_insertion();
            self.torque_shadow.drain_from_driver(&mut *driver);
            self.torque_shadow.flush_deferred_steps();
        }
        self.core
            .set_doc_based_unqualified(driver.is_doc_based_unqualified());
        self.core
            .set_unqualified_scan_status(crate::driver::UnqualifiedScanStatus::NotScanned);
        self.driver = Some(crate::supervisor_lock::DriverSlot::legacy_with_counter(
            driver,
            Arc::clone(&self.driver_lock_attempts),
        ));
    }

    /// True when any joint currently reports a decoded motor hardware error in `self.motor_errors`.
    /// Lock-free and zero-allocation; safe to call on RT authority checks and under driver locks.
    #[inline]
    pub(crate) fn has_reported_motor_errors(&self) -> bool {
        self.motor_errors.iter().any(Option::is_some)
    }

    /// Flush all pending shadow reducer steps and emit compact SPSC records (outer post-write boundary only).
    #[inline]
    pub(crate) fn flush_torque_shadow(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.torque_shadow.finish_pending_insertion();
            self.sync_shadow_fault_latches();
            self.torque_shadow.flush_deferred_steps();
        }
    }

    /// Bounded control-thread shadow flush:
    /// - On the stopped/urgent path (`urgent == true`), performs NO flush and NO fault-latch scan
    ///   (defers to the next normal release).
    /// - Checks release time budget margin FIRST; skips both fault-latch scan and flush if past margin.
    /// - Runs `sync_shadow_fault_latches()` AFTER the budget check passes.
    /// - Flushes at most `SHADOW_RT_FLUSH_MAX_INPUTS` (64) pending inputs, stopping as soon as the
    ///   release time budget margin is reached. Returns number of inputs flushed.
    #[inline]
    #[doc(hidden)]
    pub fn flush_torque_shadow_if_budget_with_clock(
        &mut self,
        urgent: bool,
        mut now_fn: impl FnMut() -> Instant,
        release_deadline: Instant,
        margin: Duration,
    ) -> usize {
        #[cfg(not(target_arch = "wasm32"))]
        {
            if urgent || !self.torque_shadow.is_enabled() {
                return 0;
            }
            let Some(stop_at) = release_deadline.checked_sub(margin) else {
                return 0;
            };
            if now_fn() > stop_at {
                crate::rt_core::probe::mark!(budget_expired);
                return 0;
            }
            self.sync_shadow_fault_latches();
            if !self.torque_shadow.has_pending_steps() {
                return 0;
            }
            self.torque_shadow.flush_deferred_steps_bounded(
                crate::torque::shadow::SHADOW_RT_FLUSH_MAX_INPUTS,
                Some(stop_at),
                now_fn,
            )
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = (urgent, now_fn, release_deadline, margin);
            0
        }
    }

    /// Convenience wrapper over [`Self::flush_torque_shadow_if_budget_with_clock`] returning `true`
    /// when at least one pending shadow input was flushed within budget.
    #[inline]
    #[doc(hidden)]
    pub fn flush_torque_shadow_if_budget(
        &mut self,
        urgent: bool,
        now: Instant,
        release_deadline: Instant,
        margin: Duration,
    ) -> bool {
        self.flush_torque_shadow_if_budget_with_clock(urgent, || now, release_deadline, margin) > 0
    }

    /// Synchronize any newly latched `SafetyManager` fault bits into the shadow stream (single
    /// zero-alloc, lock-free convergence point across executor and legacy fault sites).
    #[inline]
    pub(crate) fn sync_shadow_fault_latches(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            if !self.torque_shadow.is_enabled() {
                return;
            }
            let _probe_latch_t0 = crate::rt_core::probe::phase_start!();
            let cur = self.safety.latched_fault_kinds();
            if cur == 0 {
                self.torque_shadow.tap_tracker_mut().reset_faults(0);
                crate::rt_core::probe::mark!(latch_scan, _probe_latch_t0, 0);
                return;
            }
            let newly = cur & !self.torque_shadow.tap_tracker().observed_fault_kinds;
            if newly == 0 {
                crate::rt_core::probe::mark!(latch_scan, _probe_latch_t0, 0);
                return;
            }
            self.torque_shadow.tap_tracker_mut().mark_fault_bit(newly);
            self.torque_shadow.tap_tracker_mut().clear_grasp_dedup();
            let live_intent = self.shadow_live_intent();
            let live_is_torqued = self.is_torqued;
            let lease_gen = self.shadow_current_lease_gen();
            for idx in 0..=8u8 {
                let Some(kind) = crate::safety::FaultKind::from_bit_index(idx) else {
                    continue;
                };
                if (newly & kind.bit()) == 0 {
                    continue;
                }
                match kind {
                    crate::safety::FaultKind::Estop => {
                        if !self
                            .torque_shadow
                            .tap_tracker_mut()
                            .should_emit_stop(crate::torque::shadow::ShadowStopCause::EStop, lease_gen)
                        {
                            continue;
                        }
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::EStop,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::WatchdogTimeout => {
                        if !self.torque_shadow.tap_tracker_mut().should_emit_stop(
                            crate::torque::shadow::ShadowStopCause::Watchdog,
                            lease_gen,
                        ) {
                            continue;
                        }
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::Watchdog,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::BusLoss => {
                        let multi_device_gap = self
                            .torque_shadow
                            .state()
                            .is_some_and(|s| s.config.device_count > 1);
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::BusLoss {
                                device: 0,
                                multi_device_gap,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::ThermalTrip => {
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::Fault(
                                    crate::torque::TorqueFaultKind::ThermalTrip,
                                ),
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::CanTxStalled => {
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::Fault(
                                    crate::torque::TorqueFaultKind::DriverWriteFailed,
                                ),
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::JointLimit
                    | crate::safety::FaultKind::CollisionLatched
                    | crate::safety::FaultKind::J7FeedbackStale => {
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: crate::torque::StopKind::Fault(
                                    crate::torque::TorqueFaultKind::Other,
                                ),
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                    crate::safety::FaultKind::Other => {
                        let code = self
                            .safety
                            .latched_fault_detail(crate::safety::FaultKind::Other)
                            .map(|d| d.code);
                        if matches!(code, Some(FaultCode::EnableFailed))
                            && self.enable_lifecycle == driver_transitions::EnableLifecycle::FailedHold
                        {
                            continue;
                        }
                        let stop_kind = match code {
                            Some(FaultCode::HardwareFault) => crate::torque::StopKind::Fault(
                                crate::torque::TorqueFaultKind::HardwareFault,
                            ),
                            Some(FaultCode::DriverWriteFailed | FaultCode::CanTxStalled) => {
                                crate::torque::StopKind::Fault(
                                    crate::torque::TorqueFaultKind::DriverWriteFailed,
                                )
                            }
                            Some(FaultCode::BusLoss) => crate::torque::StopKind::Fault(
                                crate::torque::TorqueFaultKind::BusLoss,
                            ),
                            Some(FaultCode::WatchdogTimeout) => crate::torque::StopKind::Watchdog,
                            Some(FaultCode::ThermalTrip) => crate::torque::StopKind::Fault(
                                crate::torque::TorqueFaultKind::ThermalTrip,
                            ),
                            Some(FaultCode::Estop) => crate::torque::StopKind::EStop,
                            Some(FaultCode::EnableFailed) => crate::torque::StopKind::Fault(
                                crate::torque::TorqueFaultKind::EnableFailed,
                            ),
                            _ => crate::torque::StopKind::Fault(
                                crate::torque::TorqueFaultKind::Other,
                            ),
                        };
                        self.torque_shadow
                            .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                                kind: stop_kind,
                                live_intent,
                                live_is_torqued,
                                live_stopped: true,
                            });
                    }
                }
            }
            crate::rt_core::probe::mark!(latch_scan, _probe_latch_t0, newly.count_ones());
        }
    }

    /// Current lease generation used strictly for `(cause, lease_gen)` Stop/LeaseLoss dedupe.
    #[inline]
    pub(crate) fn shadow_current_lease_gen(&self) -> u64 {
        self.active_lease
            .as_ref()
            .map(|a| a.generation)
            .unwrap_or(self.fenced_lease_generation)
    }

    #[inline]
    pub(crate) fn shadow_record_user_stop(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let lease_gen = self.shadow_current_lease_gen();
            self.shadow_record_user_stop_for(
                crate::torque::shadow::ShadowStopCause::UserStop,
                lease_gen,
            );
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn shadow_record_user_stop_for(
        &mut self,
        cause: crate::torque::shadow::ShadowStopCause,
        lease_gen: u64,
    ) {
        crate::rt_core::probe::mark!(urgent_accepted, Stop);
        if self.torque_shadow.is_enabled() {
            self.sync_shadow_fault_latches();
            if !self
                .torque_shadow
                .tap_tracker_mut()
                .should_emit_stop(cause, lease_gen)
            {
                return;
            }
            let live_stopped = !matches!(self.safety.state(), SafetyState::Moving);
            self.torque_shadow.tap_tracker_mut().clear_grasp_dedup();
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                    kind: crate::torque::StopKind::Stop,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped,
                });
        }
    }

    #[inline]
    pub(crate) fn shadow_record_estop(&mut self) {
        crate::rt_core::probe::mark!(urgent_accepted, Estop);
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            let lease_gen = self.shadow_current_lease_gen();
            let tracker = self.torque_shadow.tap_tracker_mut();
            if !tracker.should_emit_stop(crate::torque::shadow::ShadowStopCause::EStop, lease_gen) {
                return;
            }
            tracker.mark_fault_bit(crate::safety::FaultKind::Estop.bit());
            tracker.clear_grasp_dedup();
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                    kind: crate::torque::StopKind::EStop,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: true,
                });
        }
    }

    #[inline]
    pub(crate) fn shadow_record_watchdog(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            let lease_gen = self.shadow_current_lease_gen();
            let tracker = self.torque_shadow.tap_tracker_mut();
            if !tracker.should_emit_stop(crate::torque::shadow::ShadowStopCause::Watchdog, lease_gen)
            {
                return;
            }
            tracker.mark_fault_bit(crate::safety::FaultKind::WatchdogTimeout.bit());
            tracker.clear_grasp_dedup();
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                    kind: crate::torque::StopKind::Watchdog,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: true,
                });
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn shadow_record_lease_loss_for(
        &mut self,
        cause: crate::torque::shadow::ShadowLeaseLossCause,
        lease_gen: u64,
    ) {
        crate::rt_core::probe::mark!(urgent_accepted, StopLeaseLoss);
        if self.torque_shadow.is_enabled() {
            self.sync_shadow_fault_latches();
            if !self
                .torque_shadow
                .tap_tracker_mut()
                .should_emit_lease_loss(cause, lease_gen)
            {
                return;
            }
            let live_stopped = !matches!(self.safety.state(), SafetyState::Moving);
            self.torque_shadow.tap_tracker_mut().clear_grasp_dedup();
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::Stop {
                    kind: crate::torque::StopKind::LeaseLoss,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped,
                });
        }
    }

    #[inline]
    pub(crate) fn shadow_record_thermal(&mut self, joint_idx: usize, temperature: f32) {
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            let tracker = self.torque_shadow.tap_tracker_mut();
            tracker.mark_fault_bit(crate::safety::FaultKind::ThermalTrip.bit());
            tracker.clear_grasp_dedup();
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::Thermal {
                    channel: (joint_idx.min(crate::torque::MAX_CHANNELS - 1)) as u8,
                    temperature_c: temperature,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: true,
                });
        }
        #[cfg(target_arch = "wasm32")]
        let _ = (joint_idx, temperature);
    }

    #[inline]
    pub(crate) fn shadow_record_bus_loss(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            let tracker = self.torque_shadow.tap_tracker_mut();
            tracker.mark_fault_bit(crate::safety::FaultKind::BusLoss.bit());
            tracker.clear_grasp_dedup();
            let multi_device_gap = self
                .torque_shadow
                .state()
                .is_some_and(|s| s.config.device_count > 1);
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::BusLoss {
                    device: 0,
                    multi_device_gap,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: true,
                });
        }
    }

    #[inline]
    pub(crate) fn shadow_record_fault_clear(&mut self, live_refusal: Option<u8>) {
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            self.sync_shadow_fault_latches();
            let refusal = match live_refusal {
                Some(1) => Some(crate::torque::shadow::LiveRefusalKind::DisableInProgress),
                Some(_) => Some(crate::torque::shadow::LiveRefusalKind::Other),
                None => None,
            };
            self.torque_shadow
                .enqueue(crate::torque::shadow::ShadowInputKind::FaultClear {
                    live_refusal: refusal,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: self.safety.state().is_stopped(),
                });
            if refusal.is_none() {
                let latched = self.safety.latched_fault_kinds();
                let tracker = self.torque_shadow.tap_tracker_mut();
                tracker.reset_faults(latched);
                tracker.clear_grasp_dedup();
            }
            if !self.rt_executor_owned {
                self.flush_torque_shadow();
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = live_refusal;
    }

    /// Post-call executor tap for arm motion / isolated-hold outputs returned by `tick_arm_output`
    /// (for non-Damiao drivers with zero in-driver RT staging).
    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn shadow_tap_tick_output(&mut self, tick_output: &TickOutput) {
        if !self.torque_shadow.is_enabled() {
            return;
        }
        let (kind, sent_mask, unsent, now) = match *tick_output {
            TickOutput::Complete { is_hold: false, now, sent_mask, .. } => (
                crate::torque::WriteKind::Motion,
                sent_mask,
                crate::torque::MotorWriteOutcome::Sent,
                now,
            ),
            TickOutput::Deferred { is_hold: false, now, sent_mask, .. } => (
                crate::torque::WriteKind::Motion,
                sent_mask,
                crate::torque::MotorWriteOutcome::Deferred,
                now,
            ),
            TickOutput::Expired { is_hold: false, now, sent_mask, .. } => (
                crate::torque::WriteKind::Motion,
                sent_mask,
                crate::torque::MotorWriteOutcome::Deferred,
                now,
            ),
            TickOutput::Error { is_hold: false, now, sent_mask, .. } => (
                crate::torque::WriteKind::Motion,
                sent_mask,
                crate::torque::MotorWriteOutcome::Failed,
                now,
            ),
            _ => return,
        };
        let dof = self.config.dof.min(crate::torque::MAX_CHANNELS);
        let full_mask = if dof >= 64 { u64::MAX } else { (1u64 << dof) - 1 };
        let shadow_rt = &mut self.torque_shadow;
        let is_deferred_motion = matches!(*tick_output, TickOutput::Deferred { is_hold: false, .. });
        if let Some(d) = self.driver.as_mut() {
            let _ = d.try_with_mut(|drv| {
                if drv.shadow().uses_post_call_write_tap() {
                    let effective_sent = if is_deferred_motion && drv.tx_ext().is_none() {
                        0
                    } else {
                        sent_mask
                    };
                    shadow_rt.tap_driver_write_post_call(
                        drv,
                        kind,
                        full_mask,
                        effective_sent,
                        unsent,
                        now,
                    );
                }
            });
        }
    }

    #[inline]
    pub(crate) fn shadow_record_grasp_outcome(
        &mut self,
        intent: crate::driver::PosForceIntent,
        live_sent_accepted: bool,
    ) {
        #[cfg(not(target_arch = "wasm32"))]
        if self.torque_shadow.is_enabled() {
            let Some(g_idx) = self.config.gripper_index() else {
                return;
            };
            if g_idx >= crate::torque::MAX_CHANNELS {
                return;
            }
            let (setpoint_rad, explicit_cap) = match intent.kind {
                crate::driver::PosForceIntentKind::Target {
                    position,
                    current_raw,
                    ..
                } => (position, current_raw),
                crate::driver::PosForceIntentKind::Hold
                | crate::driver::PosForceIntentKind::Stop => return,
            };
            let default_cap = self
                .torque_shadow
                .tap_tracker()
                .default_gripper_force_raw
                .or_else(|| {
                    self.config
                        .damiao_gripper
                        .as_ref()
                        .filter(|g| g.mode == crate::model::DamiaoGripperMode::PosForce)
                        .map(|g| g.current_ceiling_raw)
                });
            let force_limit_raw = match (explicit_cap, default_cap) {
                (Some(c), Some(d)) => Some(c.min(d)),
                (Some(c), None) => Some(c),
                (None, d) => d,
            };
            if self.torque_shadow.tap_tracker_mut().should_emit_grasp(
                g_idx as u8,
                setpoint_rad,
                force_limit_raw,
                live_sent_accepted,
            ) {
                self.torque_shadow.enqueue(
                    crate::torque::shadow::ShadowInputKind::GraspStateUpdate {
                        channel: g_idx as u8,
                        setpoint_rad,
                        force_limit_raw,
                        live_sent_accepted,
                    },
                );
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = (intent, live_sent_accepted);
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn shadow_live_intent(&self) -> crate::torque::TorqueIntent {
        match self.torque_intent {
            crate::supervisor::TorqueIntent::On => crate::torque::TorqueIntent::On,
            crate::supervisor::TorqueIntent::Off => crate::torque::TorqueIntent::Off,
        }
    }

    /// Test-only shadow fault injection setter on `SupervisorInner` (never exposed via HTTP/WS/CLI/env/JSON).
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_set_torque_shadow_fault(&mut self, fault: crate::torque::shadow::ShadowFaultInjection) {
        self.torque_shadow.set_injected_fault(fault);
    }

    /// Test-only synchronous flush + drain on `SupervisorInner`.
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_flush_and_drain_torque_shadow(&mut self) {
        self.torque_shadow.flush_and_drain_sync();
    }

    /// Test-only flush of pending shadow steps without blocking on the off-thread consumer.
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn torque_shadow_flush_for_test(&mut self) {
        self.flush_torque_shadow();
    }

    /// Test-only entrypoint invoking `record_post_panic_disable_shadow` directly (for hard-RT
    /// alloc/lock proofs on `armd-control`).
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_record_post_panic_disable_shadow(
        &mut self,
        is_caught_panic: bool,
        outcome: &crate::supervisor::PanicDisableOutcome,
    ) {
        self.record_post_panic_disable_shadow(is_caught_panic, outcome);
    }

    /// Test-only conversion of `SupervisorInner`'s mounted `DriverSlot::Legacy` into
    /// `DriverSlot::Exclusive` (for hard-RT teardown proofs without spawning the executor thread).
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_into_exclusive_driver(&mut self) -> Result<(), &'static str> {
        if let Some(slot) = self.driver.take() {
            match slot.into_exclusive() {
                Ok(ex) => {
                    self.driver = Some(ex);
                    Ok(())
                }
                Err((orig, reason)) => {
                    self.driver = Some(orig);
                    Err(reason)
                }
            }
        } else {
            Ok(())
        }
    }

    /// Test-only read of the `DriverSlot` mutex lock-attempt counter on `SupervisorInner`.
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_driver_lock_attempts(&self) -> u64 {
        self.driver_lock_attempts.load(Ordering::Acquire)
    }

    /// Test-only setter for torque shadow owner attribution (mirrors `handoff_to_executor`).
    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_set_torque_shadow_owner(&mut self, owner: crate::torque::shadow::ShadowOwner) {
        self.flush_torque_shadow();
        self.torque_shadow.set_owner(owner);
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_fence_displaced_lease_generation(&mut self, displaced_gen: u64, stop_active_motion: bool) {
        self.fence_displaced_lease_generation(displaced_gen, stop_active_motion);
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_latch_watchdog_fault(&mut self) {
        self.latch_watchdog_fault();
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_record_grasp_intent(&mut self, intent: crate::driver::PosForceIntent) {
        self.shadow_record_grasp_outcome(intent, true);
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_record_grasp_outcome(
        &mut self,
        intent: crate::driver::PosForceIntent,
        live_sent_accepted: bool,
    ) {
        self.shadow_record_grasp_outcome(intent, live_sent_accepted);
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_shadow_pending_len(&self) -> usize {
        self.torque_shadow.pending_len()
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_sync_nonblocking_disconnect_fence(&mut self, now: Instant) -> bool {
        self.sync_nonblocking_disconnect_fence(now)
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_set_pending_disconnect_hold(&mut self, val: u64) {
        self.pending_disconnect_hold.store(val, Ordering::SeqCst);
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn test_record_user_stop_for(
        &mut self,
        cause: crate::torque::shadow::ShadowStopCause,
        gen: u64,
    ) {
        self.shadow_record_user_stop_for(cause, gen);
    }

    /// Read current torque shadow diagnostics from `SupervisorInner`'s paired hub.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn torque_shadow_diagnostics(&self) -> crate::torque::shadow::TorqueShadowDiagnostics {
        self.torque_shadow.hub().map_or_else(
            || crate::torque::shadow::TorqueShadowDiagnostics::disabled(self.torque_shadow.owner()),
            |h| h.snapshot(),
        )
    }

    /// Lock-free Step-2 cached hardware feedback confirmation (`false` when driverless, lock failed,
    /// or last Step-2 poll failed — fail-closed without taking the driver mutex in Step 3/4).
    #[cfg(feature = "policy-runtime")]
    #[inline]
    pub(crate) fn rt_driver_feedback_confirmed(&self) -> bool {
        self.driver_feedback_confirmed_cached
    }

    /// Pushes an immutable owner terminal outcome for an executor-owned policy run into the
    /// lock-free `rtrb` ring consumed off-thread by `PolicyQualificationCoordinator` (0 RT allocs).
    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    #[inline]
    pub(crate) fn push_rt_policy_terminal(
        &mut self,
        action_id: u64,
        steps: u64,
        stop_reason: &str,
        action_state: &str,
        stats: crate::motion::PolicyStats,
    ) {
        if let Some(tx) = self.policy_terminal_tx.as_mut() {
            tx.push(crate::rt_core::requests::policy::PolicyTerminalOutcome {
                action_id,
                steps,
                stop_reason: crate::model::HolderLabel::new(stop_reason),
                action_state: crate::model::HolderLabel::new(action_state),
                stats,
            });
        }
    }

    /// Lock-free read of the driver clock for RT off-thread forwarding timestamps, falling back
    /// to a non-blocking driver try-lock or `fallback` when no lock-free driver clock is attached.
    pub(crate) fn driver_clock_now_or(&self, fallback: Instant) -> Instant {
        self.driver_clock
            .as_ref()
            .map(|c| c.now())
            .or_else(|| {
                self.driver
                    .as_ref()
                    .and_then(|d| d.try_with_ref(|drv| drv.clock_now()).ok())
            })
            .unwrap_or(fallback)
    }

    /// Consumes any pending `"Stopped hold output failed"` aggregate retained due to a full
    /// `safety_log_tx` ring so RT executor teardown can deliver it off-thread without losing count.
    pub(crate) fn take_pending_hold_tx_error_for_shutdown(
        &mut self,
    ) -> Option<crate::safety::SafetyLogEvent> {
        if self.hold_tx_error_suppressed == 0 {
            return None;
        }
        let (partial, message, logged_at) = self.pending_hold_tx_error_retry.take()?;
        let suppressed = self.hold_tx_error_suppressed - 1;
        self.hold_tx_error_suppressed = 0;
        Some(crate::safety::SafetyLogEvent::StoppedHoldOutputFailed {
            partial,
            suppressed,
            message,
            logged_at,
        })
    }

    /// Rate-limit stopped-hold backlog stall diagnostics to at most once per second on the driver
    /// clock (independent of `"Stopped hold output failed"` throttling).
    pub(super) fn should_log_hold_tx_stall(&mut self, now: Instant) -> bool {
        let should = self
            .last_hold_tx_stall_log
            .is_none_or(|last| now.saturating_duration_since(last) >= Duration::from_secs(1));
        if should {
            self.last_hold_tx_stall_log = Some(now);
        }
        should
    }

    /// Rate-limit `"Stopped hold output failed"` logs to at most 1/s on the driver clock across
    /// both Legacy (direct tracing) and RT Executor (zero-alloc deferred safety log) paths,
    /// maintaining an exact suppressed-event counter even under inline or downstream ring
    /// saturation (rolling back the throttle window if downstream `safety_log_tx` rejects).
    pub(crate) fn log_stopped_hold_output_failed_throttled(&mut self, now: Instant, partial: bool, message: &str) {
        if self
            .last_hold_tx_error_log
            .is_some_and(|last| now.saturating_duration_since(last) < Duration::from_secs(1))
        {
            self.hold_tx_error_suppressed = self.hold_tx_error_suppressed.saturating_add(1);
            return;
        }
        let mut msg = crate::safety::BoundedText::<160>::empty();
        msg.push_str(message);
        if self
            .safety
            .log_stopped_hold_output_failed(partial, self.hold_tx_error_suppressed, msg, now)
        {
            self.hold_tx_error_suppressed = 0;
            self.pending_hold_tx_error_retry = None;
            self.last_hold_tx_error_log = Some(now);
            if !self.safety.deferred_logging() {
                self.last_hold_tx_error_delivered = Some(now);
            }
        } else {
            // Deferred safety-log ring is full of unrelated events: retain this occurrence so no
            // count is lost, and leave `last_hold_tx_error_log` unchanged for immediate retry.
            self.hold_tx_error_suppressed = self.hold_tx_error_suppressed.saturating_add(1);
            self.pending_hold_tx_error_retry = Some((partial, msg, now));
        }
    }

    /// Reset all per-joint non-stopped TX lack-of-progress counters and timestamps.
    pub(crate) fn reset_tx_joint_progress(&mut self) {
        self.tx_joint_no_progress_ticks.fill(0);
        self.tx_joint_no_progress_since.fill(None);
    }

    /// Reset all per-`(joint, slot)` stopped-hold TX lack-of-progress counters and timestamps.
    pub(crate) fn reset_hold_tx_joint_progress(&mut self) {
        self.hold_tx_no_progress_ticks.fill(0);
        self.hold_tx_no_progress_since.fill(None);
    }

    /// True when an active position-force gripper (`damiao_gripper.mode == PosForce`) currently
    /// has stale (`> 100 ms`) or missing feedback. Uses non-blocking `try_lock()` so callers on
    /// `armd-control` never block on a mutex (falling back to `self.j7_stale_since.is_some()` on
    /// contention).
    pub(crate) fn is_pos_force_j7_stale(&self) -> bool {
        if !self.config.damiao_gripper.as_ref().is_some_and(|g| g.mode == crate::model::DamiaoGripperMode::PosForce) {
            return false;
        }
        let Some(d) = self.driver.as_ref() else {
            return false;
        };
        d.try_with_ref_recover(|drv| !drv.pos_force().pos_force_feedback_fresh())
            .unwrap_or_else(|| self.j7_stale_since.is_some())
    }

    /// Last provably fresh (`<= 100 ms`) J7 position reported by the driver (in user coordinates),
    /// falling back to finite `measured_positions[g]` or `commanded_positions[g]`. Zero-lock in
    /// `DriverSlot::Exclusive`, non-blocking `try_lock` in `DriverSlot::Legacy`.
    pub(crate) fn pos_force_j7_freeze_position(&self) -> Option<f32> {
        let g = self.config.gripper_index()?;
        let raw = self
            .driver
            .as_ref()
            .and_then(|d| d.try_with_ref_recover(|drv| drv.pos_force().pos_force_last_fresh_position()).flatten())
            .or_else(|| self.measured_positions.get(g).copied().filter(|p| p.is_finite()))
            .or_else(|| self.commanded_positions.get(g).copied().filter(|p| p.is_finite()))?;
        Some(self.config.limits.get(g).map_or(raw, |l| raw.clamp(l.min_position, l.max_position)))
    }

    /// True when the active trajectory drives the gripper (`Reference::Gripper`, or
    /// `Reference::Replay` with `gripper == true` and a configured gripper joint).
    pub(crate) fn active_reference_drives_gripper(&self) -> bool {
        match self.active_trajectory.as_ref().map(|a| &a.reference) {
            Some(Reference::Gripper(_)) => true,
            Some(Reference::Replay(r)) => r.gripper && r.gripper_idx.is_some(),
            _ => false,
        }
    }

    /// Zero-allocation admission check refusing new gripper targets while active `PosForce` J7
    /// feedback is stale (`> 100 ms`). Single source of truth wrapped by
    /// [`Self::check_pos_force_gripper_fresh`].
    pub(crate) fn check_pos_force_gripper_fresh_static(&self) -> Result<(), &'static str> {
        if let Some(gate) = self.rt_j7_pf_gate {
            return if gate.stale { Err("J7_FEEDBACK_STALE") } else { Ok(()) };
        }
        if self.is_pos_force_j7_stale() {
            return Err("J7_FEEDBACK_STALE");
        }
        Ok(())
    }
}
