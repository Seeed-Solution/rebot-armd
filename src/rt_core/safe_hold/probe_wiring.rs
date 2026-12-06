//! Zero-allocation, zero-lock RT probe wiring for standalone SAFE-HOLD loops
//! (`run_loop_until_process_exit_with_shadow` and `run_post_exit_hold_forever`).
//!
//! Compiles to zero-sized no-ops when `feature = "rt-probe"` is disabled (or on `wasm32`).

use std::time::{Duration, Instant};

use crate::torque::shadow::ShadowRuntime;

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub(super) const SKIP_EARLY_DEADLINE: u32 = crate::rt_core::probe::SKIP_BUDGET_EXPIRED;

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
pub(super) const SKIP_EARLY_DEADLINE: u32 = 0;

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SafeHoldProbePath {
    Main,
    PostExit,
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub(super) struct SafeHoldProbeState {
    session: crate::rt_core::probe::ProbeSession,
    path: SafeHoldProbePath,
    planned_next_ns: u64,
    period_ns: u64,
    slot_recorded: bool,
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
impl SafeHoldProbeState {
    pub(super) fn new() -> Self {
        Self {
            session: crate::rt_core::probe::ProbeSession::enter_safe_hold(),
            path: SafeHoldProbePath::Main,
            planned_next_ns: 0,
            period_ns: 0,
            slot_recorded: false,
        }
    }

    #[inline]
    pub(super) fn enter_main_loop(&mut self) {
        self.path = SafeHoldProbePath::Main;
        self.session.advance_session_id();
    }

    #[inline]
    pub(super) fn enter_post_exit_loop(&mut self) {
        self.path = SafeHoldProbePath::PostExit;
        self.session.advance_session_id();
    }

    #[inline]
    pub(super) fn is_post_exit(&self) -> bool {
        self.path == SafeHoldProbePath::PostExit
    }

    #[inline]
    fn classify(&self, steady: bool) -> (crate::rt_core::probe::ProbeEventClass, bool) {
        if !steady {
            (crate::rt_core::probe::ProbeEventClass::SafeHold, false)
        } else if self.path == SafeHoldProbePath::PostExit {
            (crate::rt_core::probe::ProbeEventClass::SafeHoldPostExit, true)
        } else {
            (crate::rt_core::probe::ProbeEventClass::SafeHoldHold, true)
        }
    }

    #[inline]
    pub(super) fn begin_tick(
        &mut self,
        release_seq: u64,
        period: Duration,
        release_deadline: Instant,
        now_fn: &mut dyn FnMut() -> Instant,
        shadow: Option<&ShadowRuntime>,
    ) -> crate::rt_core::probe::ActiveReleaseClearGuard {
        let guard = crate::rt_core::probe::ActiveReleaseClearGuard::new();
        if !crate::rt_core::probe::is_enabled() {
            self.session.begin_release(0, 0, 0, 0, 0, 0);
            return guard;
        }
        let t_wake_ns = crate::rt_core::probe::mono_ns();
        let period_ns = period.max(Duration::from_millis(1)).as_nanos() as u64;
        let rem_ns = release_deadline
            .saturating_duration_since(now_fn())
            .as_nanos() as u64;
        let t_next_planned_ns = t_wake_ns.saturating_add(rem_ns);
        self.planned_next_ns = t_next_planned_ns;
        self.period_ns = period_ns;
        self.slot_recorded = false;
        self.session.begin_release(
            release_seq,
            period_ns,
            t_wake_ns,
            t_wake_ns,
            0,
            t_next_planned_ns,
        );
        if let Some(sh) = shadow {
            crate::rt_core::probe::mark_shadow_release_start(sh);
        }
        guard
    }

    #[inline]
    pub(super) fn flush_slot(
        &mut self,
        shadow: &mut Option<&mut ShadowRuntime>,
        steady: bool,
        skip_bits: u32,
    ) {
        let recording = self.session.is_recording();
        if recording {
            let (cls, rep) = self.classify(steady);
            crate::rt_core::probe::set_release_class_for_safe_hold(cls, rep);
            crate::rt_core::probe::mark_safe_hold_slot_enter(shadow.as_deref(), skip_bits);
        }
        let ran = if let Some(ref mut sh) = shadow {
            let enabled = sh.is_enabled();
            sh.flush_deferred_steps();
            enabled
        } else {
            false
        };
        if recording {
            crate::rt_core::probe::mark_safe_hold_slot_done(shadow.as_deref(), ran);
            self.slot_recorded = true;
        }
    }

    #[inline]
    pub(super) fn finish_tick(
        &mut self,
        shadow: Option<&ShadowRuntime>,
        steady: bool,
        skip_bits: u32,
    ) {
        if !self.session.is_recording() {
            return;
        }
        if !self.slot_recorded {
            let (cls, rep) = self.classify(steady);
            crate::rt_core::probe::set_release_class_for_safe_hold(cls, rep);
            crate::rt_core::probe::mark_safe_hold_slot_enter(shadow, skip_bits);
            crate::rt_core::probe::mark_safe_hold_slot_done(shadow, false);
        }
        let now_ns = crate::rt_core::probe::mono_ns();
        let after_overrun_ns = now_ns.max(self.planned_next_ns);
        self.session
            .finish_release(self.planned_next_ns, after_overrun_ns, self.period_ns);
    }
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[inline]
pub(super) fn capture(sh: &mut ShadowRuntime, f: impl FnOnce(&mut ShadowRuntime)) {
    if !crate::rt_core::probe::is_release_active() || !sh.is_enabled() {
        f(sh);
        return;
    }
    let t0 = crate::rt_core::probe::phase_start!();
    let seq0 = sh.probe_capture_order_seq();
    f(sh);
    let items = sh.probe_capture_order_seq().wrapping_sub(seq0) as usize;
    crate::rt_core::probe::mark_shadow_capture(t0, items);
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
pub(super) struct NoopGuard;

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
pub(super) struct SafeHoldProbeState;

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
impl SafeHoldProbeState {
    #[inline(always)]
    pub(super) fn new() -> Self {
        Self
    }

    #[inline(always)]
    pub(super) fn enter_main_loop(&mut self) {}

    #[inline(always)]
    pub(super) fn enter_post_exit_loop(&mut self) {}

    #[inline(always)]
    pub(super) fn is_post_exit(&self) -> bool {
        false
    }

    #[inline(always)]
    pub(super) fn begin_tick(
        &mut self,
        _release_seq: u64,
        _period: Duration,
        _release_deadline: Instant,
        _now_fn: &mut dyn FnMut() -> Instant,
        _shadow: Option<&ShadowRuntime>,
    ) -> NoopGuard {
        NoopGuard
    }

    #[inline(always)]
    pub(super) fn flush_slot(
        &mut self,
        shadow: &mut Option<&mut ShadowRuntime>,
        _steady: bool,
        _skip_bits: u32,
    ) {
        if let Some(ref mut sh) = shadow {
            sh.flush_deferred_steps();
        }
    }

    #[inline(always)]
    pub(super) fn finish_tick(
        &mut self,
        _shadow: Option<&ShadowRuntime>,
        _steady: bool,
        _skip_bits: u32,
    ) {
    }
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[inline(always)]
pub(super) fn capture(sh: &mut ShadowRuntime, f: impl FnOnce(&mut ShadowRuntime)) {
    f(sh);
}
