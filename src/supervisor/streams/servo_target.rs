use std::sync::atomic::Ordering;
use std::time::Instant;

use super::{copy_into, set_vec, SupervisorInner};

/// RT-local authority tuple defining one `jog_gen` gesture epoch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct JogKey {
    pub(crate) stop: u64,
    pub(crate) epoch: u64,
    pub(crate) lease: u64,
    pub(crate) rt_owned: bool,
    pub(crate) torqued: bool,
}

/// Provenance of the working reference (`commanded_positions`), carried through scheduled Feetech
/// odd slots and invalidated on rollback, rebase, or gesture end. Kept separate from `echo`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct JogStepTag {
    pub(crate) lease_generation: u64,
    pub(crate) armed: u64,
    pub(crate) seq: u32,
}

/// Owner-side RT state for `jog_gen`, retained jog targets, gesture inactivity timeout, and echo.
#[derive(Debug, Clone, Copy)]
pub(crate) struct JogTargetState {
    pub(crate) gen: u64,
    pub(crate) cause: &'static str,
    pub(crate) seen: JogKey,
    pub(crate) exhausted: bool,
    pub(crate) pending_release_cause: Option<&'static str>,
    pub(crate) target_armed: u64,
    pub(crate) target_seq: u32,
    pub(crate) installed_seq: u32,
    pub(crate) target_lease_gen: u64,
    pub(crate) gripper_armed: u64,
    /// Gesture-level inactivity deadline `(armed, deadline)` that survives single-target settle.
    pub(crate) active_inactivity: Option<(u64, Instant)>,
    pub(crate) working_tag: Option<JogStepTag>,
    pub(crate) stream_output_attempted: bool,
    pub(crate) echo: Option<crate::model::JogEcho>,
    /// In test builds, records the `active_lease.generation` that was observed zeroed (expired or
    /// fenced) during the most recent `jog_gen_now_with_lease(0)` reconciliation, so the RT oracle
    /// can distinguish an already-reconciled expired lease from an unreconciled `0 -> N` grant.
    #[cfg(any(test, feature = "testing"))]
    pub(crate) last_zeroed_lease_gen: u64,
    #[cfg(any(test, feature = "testing"))]
    pub(crate) servo_target_writes: u64,
    #[cfg(any(test, feature = "testing"))]
    pub(crate) last_servo_target_written: [f32; crate::model::MAX_MOTION_DOF],
    #[cfg(any(test, feature = "testing"))]
    pub(crate) last_servo_target_written_len: usize,
    #[cfg(any(test, feature = "testing"))]
    pub(crate) pre_teardown_servo_target: [f32; crate::model::MAX_MOTION_DOF],
    #[cfg(any(test, feature = "testing"))]
    pub(crate) pre_teardown_servo_target_len: usize,
    #[cfg(any(test, feature = "testing"))]
    pub(crate) pre_teardown_servo_target_present: bool,
}

impl Default for JogTargetState {
    fn default() -> Self {
        Self {
            gen: 1,
            cause: "INIT",
            seen: JogKey::default(),
            exhausted: false,
            pending_release_cause: None,
            target_armed: 0,
            target_seq: 0,
            installed_seq: 0,
            target_lease_gen: 0,
            gripper_armed: 0,
            active_inactivity: None,
            working_tag: None,
            stream_output_attempted: false,
            echo: None,
            #[cfg(any(test, feature = "testing"))]
            last_zeroed_lease_gen: 0,
            #[cfg(any(test, feature = "testing"))]
            servo_target_writes: 0,
            #[cfg(any(test, feature = "testing"))]
            last_servo_target_written: [0.0; crate::model::MAX_MOTION_DOF],
            #[cfg(any(test, feature = "testing"))]
            last_servo_target_written_len: 0,
            #[cfg(any(test, feature = "testing"))]
            pre_teardown_servo_target: [0.0; crate::model::MAX_MOTION_DOF],
            #[cfg(any(test, feature = "testing"))]
            pre_teardown_servo_target_len: 0,
            #[cfg(any(test, feature = "testing"))]
            pre_teardown_servo_target_present: false,
        }
    }
}

impl SupervisorInner {
    pub(crate) fn applied_stop_gen(&self) -> u64 {
        self.stop_gen.load(Ordering::Acquire)
    }

    pub(crate) fn current_jog_key_with_lease(&self, lease: u64) -> JogKey {
        JogKey {
            stop: self.applied_stop_gen(),
            epoch: self.safety.epoch_id(),
            lease,
            rt_owned: self.rt_executor_owned,
            torqued: self.is_torqued,
        }
    }

    pub(crate) fn current_jog_key_at(&self, now: Instant) -> JogKey {
        self.current_jog_key_with_lease(self.active_lease_gen_at(now))
    }

    /// Single RT writer advancing `jog_gen` by 1 (checked; exhausts cleanly at `u64::MAX`)
    /// and releasing any now-stale retained jog intent without re-bumping.
    pub(crate) fn bump_jog_gen_rt(&mut self, cause: &'static str) -> u64 {
        match self.jog_rt.gen.checked_add(1) {
            Some(next) => {
                self.jog_rt.gen = next;
                self.jog_rt.cause = cause;
                #[cfg(not(target_arch = "wasm32"))]
                self.core.hub().jog_fence().publish_rt(next, self.jog_rt.seen.lease);
            }
            None => {
                self.jog_rt.exhausted = true;
                self.jog_rt.cause = "JOG_GEN_EXHAUSTED";
                self.active_kin_hash = 0;
                #[cfg(not(target_arch = "wasm32"))]
                {
                    self.core.hub().kin_model().set_jog_gen_exhausted();
                    self.core.hub().kin_model().publish_active_kin_hash(0);
                    self.core.hub().jog_fence().publish_rt(u64::MAX, self.jog_rt.seen.lease);
                }
            }
        }
        self.jog_rt.installed_seq = 0;
        self.clear_jog_echo_rt();
        self.release_stale_jog_intent_rt();
        self.jog_rt.gen
    }

    /// Clears the published jog echo and unpublished working-reference provenance (0 alloc, 0 lock).
    pub(crate) fn clear_jog_echo_rt(&mut self) {
        self.jog_rt.echo = None;
        self.jog_rt.working_tag = None;
    }

    pub(in crate::supervisor) fn full_dof_mask(&self) -> u64 {
        if self.config.dof >= 64 {
            u64::MAX
        } else {
            (1u64 << self.config.dof) - 1
        }
    }

    /// Publishes `jog_rt.echo` inline from `scratch.targets[..dof]` (submitted joint-space goals
    /// before device encoding) and consumes `working_tag`. No-op if not a tagged jog submission.
    pub(in crate::supervisor) fn record_jog_echo_from_targets(&mut self) {
        let Some(tag) = self.jog_rt.working_tag.take() else {
            return;
        };
        if self.jog_rt.exhausted
            || tag.armed == 0
            || tag.armed != self.jog_rt.gen
            || !self.is_torqued
            || !self.rt_executor_owned
        {
            return;
        }
        let dof = self.config.dof.min(crate::model::MAX_MOTION_DOF);
        if self.scratch.targets.len() < dof {
            return;
        }
        let mut positions = [0.0f32; crate::model::MAX_MOTION_DOF];
        for (dst, target) in positions[..dof].iter_mut().zip(&self.scratch.targets[..dof]) {
            *dst = target.position;
        }
        self.jog_rt.echo = Some(crate::model::JogEcho::new(
            tag.lease_generation,
            tag.armed,
            tag.seq,
            &positions[..dof],
        ));
    }

    /// Driverless equivalent of [`Self::record_jog_echo_from_targets`] reading `commanded_positions`.
    pub(in crate::supervisor) fn record_jog_echo_from_commanded(&mut self) {
        let Some(tag) = self.jog_rt.working_tag.take() else {
            return;
        };
        if self.jog_rt.exhausted
            || tag.armed == 0
            || tag.armed != self.jog_rt.gen
            || !self.is_torqued
            || !self.rt_executor_owned
        {
            return;
        }
        let dof = self.config.dof.min(crate::model::MAX_MOTION_DOF);
        if self.commanded_positions.len() < dof {
            return;
        }
        self.jog_rt.echo = Some(crate::model::JogEcho::new(
            tag.lease_generation,
            tag.armed,
            tag.seq,
            &self.commanded_positions[..dof],
        ));
    }

    /// Releases any retained jog arm/jaw target or inactivity window whose `armed` no longer
    /// matches `jog_rt.gen` (or whenever `jog_rt.exhausted`), without calling `release_servo_target`
    /// or re-bumping `jog_gen` (0 alloc, 0 lock).
    pub(crate) fn release_stale_jog_intent_rt(&mut self) {
        let cur = self.jog_rt.gen;
        let exhausted = self.jog_rt.exhausted;
        if self
            .jog_rt
            .active_inactivity
            .is_some_and(|(a, _)| exhausted || a != cur)
        {
            self.jog_rt.active_inactivity = None;
        }
        if self.jog_rt.working_tag.is_some_and(|t| exhausted || t.armed != cur) {
            self.jog_rt.working_tag = None;
        }
        if self.jog_rt.target_armed != 0 && (exhausted || self.jog_rt.target_armed != cur) {
            self.release_servo_arm_target();
            if self.gripper_stream_kin_hash != 0 || self.jog_rt.gripper_armed != 0 {
                self.release_tagged_jaw();
            }
            self.servo_settled_ticks.fill(0);
        } else if self.jog_rt.gripper_armed != 0 && (exhausted || self.jog_rt.gripper_armed != cur) {
            self.release_tagged_jaw();
        }
    }

    /// Reconciles `jog_rt.gen` against `JogKey { stop, epoch, lease, rt_owned, torqued }` using a
    /// pre-sampled `lease` generation and any matching off-RT abort intent, releasing stale jog
    /// intents before returning `jog_gen`.
    pub(crate) fn jog_gen_now_with_lease(&mut self, lease: u64) -> u64 {
        #[cfg(any(test, feature = "testing"))]
        {
            self.jog_rt.last_zeroed_lease_gen = if lease == 0 {
                self.active_lease.as_ref().map_or(0, |a| a.generation)
            } else {
                0
            };
        }
        let key = self.current_jog_key_with_lease(lease);
        if key.torqued != self.jog_rt.seen.torqued || !key.torqued || !key.rt_owned {
            self.clear_jog_echo_rt();
        }
        if key != self.jog_rt.seen {
            let cause = if key.stop != self.jog_rt.seen.stop {
                Some("STOPPED")
            } else if key.epoch != self.jog_rt.seen.epoch {
                Some("EPOCH_CHANGE")
            } else if key.lease != self.jog_rt.seen.lease {
                Some("LEASE_CHANGE")
            } else if key.rt_owned != self.jog_rt.seen.rt_owned {
                Some("OWNER_CHANGE")
            } else if self.jog_rt.seen.torqued && !key.torqued {
                Some("TORQUE_OFF")
            } else {
                None
            };
            self.jog_rt.seen = key;
            if let Some(cause) = cause {
                self.bump_jog_gen_rt(cause);
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        if !self.jog_rt.exhausted {
            if let Some(class) = self.core.hub().jog_fence().matching_abort_class_rt(self.jog_rt.gen)
            {
                self.bump_jog_gen_rt(class.as_str());
            }
        }
        self.release_stale_jog_intent_rt();
        self.jog_rt.gen
    }

    /// Reconciles `jog_rt.gen` against `JogKey { stop, epoch, lease, rt_owned, torqued }` at `now`
    /// and any matching off-RT abort intent, releasing stale jog intents before returning `jog_gen`.
    pub(crate) fn jog_gen_now_at(&mut self, now: Instant) -> u64 {
        self.jog_gen_now_with_lease(self.active_lease_gen_at(now))
    }

    pub(crate) fn jog_gen_now(&mut self) -> u64 {
        self.jog_gen_now_at(Instant::now())
    }

    /// Unified RT admission boundary for jog-tagged frames: enforces current `jog_gen`,
    /// equality with the applied stop generation, and strict `jog_seq` monotonicity above
    /// `jog_rt.installed_seq` (0 alloc, 0 lock).
    pub(crate) fn jog_admit(
        &mut self,
        frame: &crate::rt_core::mailbox::TargetFrame,
        ctx: &crate::rt_core::ops::CommitCtx,
    ) -> Result<(), crate::rt_core::mailbox::Refusal> {
        if frame.jog_armed == 0 {
            return Ok(());
        }
        let cur = self.jog_gen_now_at(ctx.now);
        if self.jog_rt.exhausted || frame.jog_armed != cur {
            return Err(crate::rt_core::mailbox::Refusal::code("JOG_ENDED"));
        }
        let applied_stop = self.applied_stop_gen();
        if frame.authority.stop_generation != applied_stop || ctx.stop_generation != applied_stop {
            return Err(crate::rt_core::mailbox::Refusal::code("STOPPED"));
        }
        if frame.jog_seq == 0 || frame.jog_seq <= self.jog_rt.installed_seq {
            return Err(crate::rt_core::mailbox::Refusal::code("INVALID_JOG"));
        }
        Ok(())
    }

    /// Ends the current jog gesture iff `armed` matches the live `jog_gen` and `lease_gen`
    /// matches the live lease authority at `now` (full 64-bit identity).
    pub(crate) fn jog_end_if(&mut self, armed: u64, lease_gen: u64, cause: &'static str, now: Instant) {
        let active_lease = self.active_lease_gen_at(now);
        let cur = self.jog_gen_now_with_lease(active_lease);
        if armed != 0
            && !self.jog_rt.exhausted
            && armed == cur
            && ((!self.lease_enabled && lease_gen == 0)
                || (lease_gen != 0 && lease_gen == active_lease))
        {
            self.bump_jog_gen_rt(cause);
        }
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn set_jog_gen_for_test(&mut self, gen: u64) {
        self.jog_rt.gen = gen;
        self.jog_rt.exhausted = false;
        #[cfg(not(target_arch = "wasm32"))]
        self.core.hub().jog_fence().publish_rt(gen, self.jog_rt.seen.lease);
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn clear_retained_target_kin_hash_for_test(&mut self) {
        self.servo_target_kin_hash = 0;
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn set_zero_hash_jog_jaw_for_test(&mut self, target: f32, armed: u64) {
        self.gripper_stream_target = Some(target);
        self.gripper_stream_kin_hash = 0;
        self.jog_rt.gripper_armed = armed;
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn fence_stale_model_target_for_test(&mut self) {
        self.fence_stale_model_target();
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn jog_rt_exhausted(&self) -> bool {
        self.jog_rt.exhausted
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn assert_jog_key_synced_with_lease(&self, lease: u64) {
        assert_eq!(
            self.jog_rt.seen,
            self.current_jog_key_with_lease(lease),
            "jog_rt.seen out of sync with current_jog_key_with_lease(lease)"
        );
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn assert_jog_key_synced_rt(&self) {
        self.assert_jog_key_synced_with_lease(self.jog_rt.seen.lease);
        if self.jog_rt.seen.lease != 0 {
            assert!(
                self.active_lease.as_ref().is_some_and(|a| {
                    a.generation == self.jog_rt.seen.lease
                        && a.generation > self.fenced_lease_generation
                }),
                "jog_rt.seen.lease ({}) out of sync with RT-owned active_lease / fenced_lease_generation ({})",
                self.jog_rt.seen.lease,
                self.fenced_lease_generation,
            );
        } else {
            assert!(
                self.active_lease.as_ref().is_none_or(|a| {
                    a.generation <= self.fenced_lease_generation
                        || a.generation == self.jog_rt.last_zeroed_lease_gen
                }),
                "jog_rt.seen.lease is 0 while active_lease {:?} was neither fenced ({}) nor observed zeroed ({})",
                self.active_lease.as_ref().map(|a| a.generation),
                self.fenced_lease_generation,
                self.jog_rt.last_zeroed_lease_gen,
            );
        }
    }

    /// End the servo reference and any tagged jaw intent on an abort or supersession.
    /// Bumps `jog_gen` iff this release drops a jog intent belonging to the current `jog_gen`.
    pub(crate) fn release_servo_target(&mut self) {
        let cur = self.jog_rt.gen;
        let drops_current_jog = !self.jog_rt.exhausted
            && (self.jog_rt.target_armed == cur
                || self.jog_rt.gripper_armed == cur
                || self.jog_rt.active_inactivity.is_some_and(|(a, _)| a == cur));
        let cause = self.jog_rt.pending_release_cause.take().unwrap_or("RELEASED");
        self.release_servo_arm_target();
        self.jog_rt.working_tag = None;
        self.jog_rt.active_inactivity = None;
        if self.gripper_stream_kin_hash != 0 || self.jog_rt.gripper_armed != 0 {
            self.release_tagged_jaw();
        }
        if drops_current_jog {
            self.bump_jog_gen_rt(cause);
        }
    }

    /// Successful settle may leave the jaw regulating and preserves gesture-level inactivity
    /// tracking until the gesture ends or times out.
    pub(in crate::supervisor) fn release_servo_arm_target(&mut self) {
        self.servo_target_kin_hash = 0;
        self.jog_rt.target_armed = 0;
        self.jog_rt.target_seq = 0;
        self.jog_rt.target_lease_gen = 0;
        if let Some(v) = self.servo_target.take() {
            self.bump_motion_generation();
            // the spare is empty (capacity 0) while a target holds the buffer: nothing is freed
            if v.capacity() >= self.servo_target_spare.capacity() { self.servo_target_spare = v; }
        }
    }

    /// Clear a target at a call site that previously discarded its buffer.
    pub(crate) fn discard_servo_target(&mut self) {
        if !self.has_tagged_servo_intent() {
            self.servo_target = None;
            self.jog_rt.active_inactivity = None;
        } else {
            self.release_servo_target();
        }
    }

    /// Sets the servo target, in the existing or the spare buffer (no allocation while one
    /// has the capacity).
    pub(in crate::supervisor) fn set_servo_target(&mut self, src: &[f32], kin_hash: u64) {
        self.set_servo_target_with_jog(src, kin_hash, 0, 0, 0, None);
    }

    #[cfg(any(test, feature = "testing"))]
    pub(crate) fn record_pre_teardown_servo_target_for_test(&mut self) {
        match self.servo_target.as_deref() {
            Some(t) => {
                let n = t.len().min(crate::model::MAX_MOTION_DOF);
                self.jog_rt.pre_teardown_servo_target[..n].copy_from_slice(&t[..n]);
                self.jog_rt.pre_teardown_servo_target_len = n;
                self.jog_rt.pre_teardown_servo_target_present = true;
            }
            None => {
                self.jog_rt.pre_teardown_servo_target_len = 0;
                self.jog_rt.pre_teardown_servo_target_present = false;
            }
        }
        #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
        self.policy_cancel_slots.record_pre_teardown_servo_target_for_test(self.servo_target.as_deref());
    }

    #[cfg(any(test, feature = "testing"))]
    pub fn test_servo_target_submission_audit(&self) -> (u64, Vec<f32>, Option<Vec<f32>>) {
        let last = self.jog_rt.last_servo_target_written[..self.jog_rt.last_servo_target_written_len].to_vec();
        let pre = self
            .jog_rt
            .pre_teardown_servo_target_present
            .then(|| self.jog_rt.pre_teardown_servo_target[..self.jog_rt.pre_teardown_servo_target_len].to_vec());
        (self.jog_rt.servo_target_writes, last, pre)
    }

    /// Sets the servo target along with optional jog-gesture metadata (0 = non-jog).
    /// Installing a non-jog servo target over a retained jog-tagged target of the current gen
    /// advances `jog_gen` with `"SUPERSEDED"`.
    pub(in crate::supervisor) fn set_servo_target_with_jog(
        &mut self,
        src: &[f32],
        kin_hash: u64,
        jog_armed: u64,
        jog_seq: u32,
        jog_lease_gen: u64,
        inactivity_deadline: Option<Instant>,
    ) {
        let cur = self.jog_rt.gen;
        let supersedes_current_jog = jog_armed == 0
            && !self.jog_rt.exhausted
            && (self.jog_rt.target_armed == cur
                || self.jog_rt.gripper_armed == cur
                || self.jog_rt.active_inactivity.is_some_and(|(a, _)| a == cur));
        if jog_armed == 0 {
            self.jog_rt.active_inactivity = None;
        }
        self.servo_target_kin_hash = kin_hash;
        self.jog_rt.target_armed = jog_armed;
        self.jog_rt.target_seq = jog_seq;
        self.jog_rt.target_lease_gen = jog_lease_gen;
        if jog_armed != 0 {
            self.jog_rt.installed_seq = jog_seq;
            self.jog_rt.active_inactivity = inactivity_deadline.map(|d| (jog_armed, d));
        }
        self.gripper_stream_kin_hash = if self.gripper_stream_target.is_some() { kin_hash } else { 0 };
        self.jog_rt.gripper_armed = if self.gripper_stream_target.is_some() { jog_armed } else { 0 };
        if self.servo_target.is_none() {
            self.bump_motion_generation();
            let mut v = std::mem::take(&mut self.servo_target_spare);
            copy_into(&mut v, src);
            self.servo_target = Some(v);
        } else {
            set_vec(&mut self.servo_target, src);
        }
        #[cfg(any(test, feature = "testing"))]
        {
            self.jog_rt.servo_target_writes = self.jog_rt.servo_target_writes.saturating_add(1);
            let n = src.len().min(crate::model::MAX_MOTION_DOF);
            self.jog_rt.last_servo_target_written[..n].copy_from_slice(&src[..n]);
            self.jog_rt.last_servo_target_written_len = n;
            #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
            self.policy_cancel_slots.record_servo_target_write_for_test();
        }
        if supersedes_current_jog {
            self.bump_jog_gen_rt("SUPERSEDED");
        }
    }
}

impl SupervisorInner {
    pub(in crate::supervisor) fn clear_gripper_stream_target(&mut self) {
        self.gripper_stream_target = None;
        self.gripper_stream_kin_hash = 0;
        self.jog_rt.gripper_armed = 0;
    }

    pub(crate) fn stale_jog_hash(&self, kin_hash: u64, jog_armed: u64) -> bool {
        if kin_hash == 0 {
            return jog_armed != 0;
        }
        if !self.rt_executor_owned || kin_hash != self.active_kin_hash {
            return true;
        }
        #[cfg(not(target_arch = "wasm32"))]
        if !self.core.hub().kin_model().is_ready_hash(self.active_kin_hash) {
            return true;
        }
        false
    }

    pub(in crate::supervisor) fn has_tagged_servo_intent(&self) -> bool {
        self.servo_target_kin_hash != 0
            || self.gripper_stream_kin_hash != 0
            || self.jog_rt.target_armed != 0
            || self.jog_rt.gripper_armed != 0
    }

    pub(in crate::supervisor) fn release_tagged_jaw(&mut self) {
        self.clear_gripper_stream_target();
        self.gripper_stream_contact = None;
        self.gripper_stream_contact_detector.reset();
        if let Some((target, command)) = self.config.gripper_index().and_then(|g| {
            self.target_positions.get_mut(g).zip(self.commanded_positions.get(g))
        }) {
            *target = *command;
        }
    }

    /// Enforces the jog fence and gesture-level inactivity deadline before gripper regulation
    /// or any reference/Feetech step reads retained targets (0 alloc, 0 lock).
    pub(crate) fn fence_jog_targets_rt(&mut self) {
        let cur = self.jog_gen_now();
        if let Some((armed, deadline)) = self.jog_rt.active_inactivity {
            if armed != cur || self.jog_rt.exhausted {
                self.jog_rt.active_inactivity = None;
            } else if Instant::now() > deadline {
                self.jog_rt.active_inactivity = None;
                if self.servo_target.is_some() || self.has_tagged_servo_intent() {
                    self.jog_rt.pending_release_cause = Some("MOTION_TIMEOUT");
                    self.release_servo_target();
                    self.servo_settled_ticks.fill(0);
                }
                if self.jog_rt.gen == armed && !self.jog_rt.exhausted {
                    self.bump_jog_gen_rt("MOTION_TIMEOUT");
                }
            }
        }
        self.release_stale_jog_intent_rt();
    }

    /// Enforces jog and stale-model fences before gripper regulation or reference stepping.
    pub(crate) fn fence_tick_targets_rt(&mut self, fenced_before_intake: bool) {
        self.fence_jog_targets_rt();
        if !fenced_before_intake {
            self.fence_stale_model_target();
        }
    }

    /// Release stale arm and gripper intent before intake or either output stage reads it.
    pub(crate) fn fence_stale_model_target(&mut self) {
        if self.stale_jog_hash(self.servo_target_kin_hash, self.jog_rt.target_armed) {
            self.jog_rt.pending_release_cause = Some("MODEL_STALE");
            self.release_servo_target();
            let n = self.target_positions.len().min(self.commanded_positions.len());
            self.target_positions[..n].copy_from_slice(&self.commanded_positions[..n]);
            self.servo_settled_ticks.fill(0);
        } else if self.stale_jog_hash(self.gripper_stream_kin_hash, self.jog_rt.gripper_armed) {
            let drops_current =
                !self.jog_rt.exhausted && self.jog_rt.gripper_armed == self.jog_rt.gen;
            self.release_tagged_jaw();
            if drops_current {
                self.bump_jog_gen_rt("MODEL_STALE");
            }
        } else {
            return;
        }
        self.j7_admitted_stamp = None;
    }
}
