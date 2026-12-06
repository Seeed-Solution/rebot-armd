//! Writer release dispatch shared by the executor and detached SAFE-HOLD.

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crate::driver::rt_contract::{ReleaseIo, ReleaseSchedule};
use crate::driver::{ArmDriver, ArmDriverError, TorqueOutcome, TorqueProgress};
use crate::supervisor::{translate_driver_cutoff_conservative, DriverTxCapOutcome};
use crate::SupervisorInner;

use crate::rt_core::budget::ReleaseBudget;
use crate::rt_core::ops::ReleaseEngine;

/// Establish the legacy marker for pending drivers and in-memory fixtures
/// that instrument the old hooks.
pub(crate) fn begin_legacy_release_if_needed(drv: &mut dyn ArmDriver, seq: u64) {
    if !has_metered_adapter(drv) {
        drv.begin_control_release(seq);
    }
}

fn has_metered_adapter(drv: &dyn ArmDriver) -> bool {
    drv.rt_ext().is_some_and(|rt| {
        !cfg!(any(test, feature = "testing")) || rt.rt_io_bounds().max_tx_per_release != 0
    })
}

pub(crate) struct AdapterRelease {
    grant: ReleaseIo,
    unwind_cutoff: Instant,
    // Set after begin returns and consumed before invoking the hook.
    pub(crate) post_output_pending: bool,
}

/// Derive the Feetech slot from the original grid, including skipped grid points.
pub(super) fn scheduled_release(
    first_ns: u64,
    scheduled_ns: u64,
    period_ns: u64,
    wake_at: Instant,
    lateness_ns: u64,
) -> Option<ReleaseSchedule> {
    if period_ns != 20_000_000 {
        return None;
    }
    let scheduled_at = wake_at.checked_sub(Duration::from_nanos(lateness_ns))?;
    Some(ReleaseSchedule {
        index: scheduled_ns.checked_sub(first_ns)? / period_ns,
        scheduled_at,
        cutoff: scheduled_at + Duration::from_millis(18),
    })
}

/// Start an adapter with the intersection of the owner ledger and driver bounds.
/// Pending drivers and fixture probes retain the legacy deadline hook.
pub(crate) fn begin_driver_release(
    drv: &mut dyn ArmDriver,
    mut io: ReleaseIo,
    driver_now: Instant,
    adapter_release: &mut Option<AdapterRelease>,
) -> bool {
    if let Some(rt) = drv.rt_ext_mut() {
        let bounds = rt.rt_io_bounds();
        io.rx_remaining = io.rx_remaining.min(bounds.max_rx_per_release);
        io.tx_remaining = io.tx_remaining.min(bounds.max_tx_per_release);
        let entered = adapter_release.insert(AdapterRelease {
            grant: io,
            unwind_cutoff: driver_now.min(io.tx_cutoff),
            post_output_pending: false,
        });
        rt.begin_release(io);
        entered.post_output_pending = true;
        if !cfg!(any(test, feature = "testing")) || bounds.max_tx_per_release != 0 {
            return true;
        }
    }
    drv.set_tx_release_deadline(Some(io.tx_cutoff));
    false
}

pub(crate) fn begin_step2_adapter_release(
    core: &mut SupervisorInner,
    budget: &ReleaseBudget,
    now_fn: &mut dyn FnMut() -> Instant,
) -> Option<DriverTxCapOutcome> {
    let owner_cap = budget
        .deadline()
        .checked_sub(core.tx_release_publish_margin());
    let release_seq = core.control_release_seq;
    let drv = core.driver.as_mut()?.as_exclusive_mut()?;
    drv.rt_ext()?;
    let Some((driver_now, owner_now, tx_cutoff)) =
        owner_cap.and_then(|cap| translate_driver_cutoff_conservative(drv, cap, now_fn).ok())
    else {
        // Feedback still runs in the publication margin. Preserve the legacy
        // release marker without opening a managed TX window.
        if has_metered_adapter(drv) {
            drv.begin_control_release(release_seq);
        }
        return Some(DriverTxCapOutcome::Expired);
    };
    begin_driver_release(
        drv,
        ReleaseIo {
            release_seq,
            tx_cutoff,
            rx_remaining: budget.rx_remaining(),
            tx_remaining: budget.tx_remaining(),
        },
        driver_now,
        &mut core.core.adapter_release,
    );
    let schedule = budget.schedule.and_then(|schedule| {
        let scheduled_at = driver_now.checked_sub(owner_now.checked_duration_since(schedule.scheduled_at)?)?;
        let cutoff = scheduled_at + schedule.cutoff.checked_duration_since(schedule.scheduled_at)?;
        Some(ReleaseSchedule {
            scheduled_at,
            cutoff: cutoff.min(tx_cutoff),
            ..schedule
        })
    });
    if let Some(rt) = drv.rt_ext_mut() {
        rt.set_release_schedule(schedule);
    }
    Some(DriverTxCapOutcome::Installed)
}

pub(crate) fn end_driver_release(drv: &mut dyn ArmDriver) {
    if let Some(rt) = drv.rt_ext_mut() {
        let _ = rt.end_release();
    }
    // Preserve the legacy cleanup for pending drivers and fixture probes.
    if !has_metered_adapter(drv) {
        drv.set_tx_release_deadline(None);
    }
}

pub(crate) fn service_post_output(
    drv: &mut dyn ArmDriver,
    release: &mut AdapterRelease,
    remaining: (u16, u16),
    cutoff: Option<Instant>,
) -> Result<(), ArmDriverError> {
    stage_post_output_allowance(drv, release, remaining, cutoff);
    invoke_post_output(drv, release)
}

fn stage_post_output_allowance(
    drv: &mut dyn ArmDriver,
    release: &AdapterRelease,
    remaining: (u16, u16),
    cutoff: Option<Instant>,
) {
    let grant = release.grant;
    // Zero-bound test adapters have no I/O grant. Preserve their legacy
    // deadline callback trace while still invoking their release hook.
    if has_metered_adapter(drv) || grant.rx_remaining != 0 {
        let now = drv.clock_now();
        let cutoff = cutoff.map(|cutoff| cutoff.min(grant.tx_cutoff));
        let (remaining, cutoff) = match cutoff {
            Some(cutoff) if cutoff > now => (remaining, cutoff),
            _ => ((0, 0), now.min(grant.tx_cutoff)),
        };
        drv.set_tx_release_deadline(Some(cutoff));
        drv.sync_release_budget_limits(
            remaining.0.min(grant.rx_remaining),
            remaining.1.min(grant.tx_remaining),
        );
    }
}

pub(crate) fn service_post_output_on_unwind(
    drv: &mut dyn ArmDriver,
    release: &mut AdapterRelease,
) -> Result<(), ArmDriverError> {
    // Reuse the driver-clock sample taken before begin. The clock callback itself
    // may have panicked. If staging fails, leave the hook uncalled and end the release.
    drv.set_tx_release_deadline(Some(release.unwind_cutoff));
    drv.sync_release_budget_limits(0, 0);
    invoke_post_output(drv, release)
}

fn invoke_post_output(
    drv: &mut dyn ArmDriver,
    release: &mut AdapterRelease,
) -> Result<(), ArmDriverError> {
    let rt = drv.rt_ext_mut().expect("adapter release started");
    release.post_output_pending = false;
    rt.service_post_output()
}

pub(crate) fn end_executor_release(
    core: &mut SupervisorInner,
    engine: &mut ReleaseEngine,
    clean: bool,
    stopped_this_release: bool,
    deferred_shutdown_can_read: bool,
    control_stop: &AtomicBool,
    now_fn: &mut dyn FnMut() -> Instant,
) -> Result<Result<bool, ArmDriverError>, Box<dyn Any + Send>> {
    let mut release = core
        .core
        .adapter_release
        .take()
        .expect("adapter release entered");
    let before = catch_unwind(AssertUnwindSafe(|| {
        core.driver
            .as_mut()
            .and_then(|slot| slot.as_exclusive_mut())
            .map(|drv| drv.release_budget_consumed())
    }));
    let hook = catch_unwind(AssertUnwindSafe(|| {
        if !release.post_output_pending {
            return Ok(false);
        }
        let ledger = engine.last_release_budget();
        let owner_cap = ledger.and_then(|ledger| {
            ledger
                .deadline()
                .checked_sub(core.tx_release_publish_margin())
        });
        let Some(drv) = core
            .driver
            .as_mut()
            .and_then(|slot| slot.as_exclusive_mut())
        else {
            return Ok(false);
        };
        if !clean || before.is_err() {
            drv.tx_mut().set_requested_disable_context(None);
            return service_post_output_on_unwind(drv, &mut release).map(|()| false);
        }
        let cutoff = owner_cap.and_then(|cap| {
            translate_driver_cutoff_conservative(drv, cap, now_fn)
                .ok()
                .map(|(_, _, translated)| translated)
        });
        let blocked = stopped_this_release
            || control_stop.load(Ordering::Acquire)
            || engine.has_pending_urgent(core)
            || core.sessions.is_safe_hold_requested()
            || core.internal_fault_lane.is_fenced();
        let estop_latched = core.estop_state.is_latched();
        let scheduled_shutdown_pending = core.scheduled_shutdown_pending();
        let req_disable_ctx = core.active_requested_disable_context();
        let Some(drv) = core
            .driver
            .as_mut()
            .and_then(|slot| slot.as_exclusive_mut())
        else {
            return Ok(false);
        };
        let remaining = ledger.map_or((0, 0), |l| (l.rx_remaining(), l.tx_remaining()));
        let mut ctx_guard =
            crate::supervisor::RequestedDisableContextGuard::install(drv, req_disable_ctx);
        if scheduled_shutdown_pending {
            crate::rt_core::probe::mark!(feetech_shutdown_proof);
            if !deferred_shutdown_can_read || !estop_latched || blocked || cutoff.is_none() {
                release.post_output_pending = false;
                return Ok(false);
            }
            let drv = ctx_guard.driver_mut();
            stage_post_output_allowance(drv, &release, remaining, cutoff);
            let rt = drv.rt_ext_mut().expect("adapter release started");
            release.post_output_pending = false;
            let progress = rt.service_scheduled_shutdown();
            if progress.is_err() {
                rt.cancel_scheduled_shutdown();
            }
            drop(ctx_guard);
            if matches!(progress, Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))) {
                core.disable_accepted();
            }
            return progress.map(|_| false);
        }
        if deferred_shutdown_can_read && estop_latched && !blocked && cutoff.is_some() {
            let drv = ctx_guard.driver_mut();
            stage_post_output_allowance(drv, &release, remaining, cutoff);
            let rt = drv.rt_ext_mut().expect("adapter release started");
            release.post_output_pending = false;
            return rt.service_shutdown_disarm_reads().map(|()| true);
        }
        let res = service_post_output(
            ctx_guard.driver_mut(),
            &mut release,
            remaining,
            cutoff.filter(|_| !blocked && !estop_latched),
        );
        drop(ctx_guard);
        core.reconcile_protective_enable_disarm();
        res.map(|()| false)
    }));

    let Some(drv) = core
        .driver
        .as_mut()
        .and_then(|slot| slot.as_exclusive_mut())
    else {
        return hook;
    };
    if clean && hook.is_err() && release.post_output_pending {
        // A panic staging the normal grant still leaves the hook pending.
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drv.tx_mut().set_requested_disable_context(None);
            service_post_output_on_unwind(drv, &mut release)
        }));
    }
    // Cleanup and metering must still run after a hook panic.
    let end = catch_unwind(AssertUnwindSafe(|| {
        drv.rt_ext_mut().map(|rt| rt.end_release())
    }));
    // A broken meter must not discard totals from a successful end_release.
    let after = catch_unwind(AssertUnwindSafe(|| drv.release_budget_consumed()));
    let sampled = after.as_ref().copied().unwrap_or_default();
    let ended = end.as_ref().ok().and_then(|used| *used);
    let baseline = before.as_ref().ok().and_then(|sample| *sample);
    let totals = ended.map_or(sampled, |used| {
        (sampled.0.max(used.rx), sampled.1.max(used.tx))
    });
    let tail = baseline.map_or((0, 0), |(rx, tx)| {
        (totals.0.saturating_sub(rx), totals.1.saturating_sub(tx))
    });
    let known = baseline.unwrap_or_default();
    engine.charge_adapter_release_usage((totals.0.max(known.0), totals.1.max(known.1)), tail);
    #[cfg(not(target_arch = "wasm32"))]
    let shadow_enabled = core.torque_shadow.is_enabled();
    #[cfg(not(target_arch = "wasm32"))]
    if clean
        && (!stopped_this_release || shadow_enabled)
        && !{
            #[cfg(any(test, feature = "testing"))]
            crate::torque::shadow_tap::shadow_work_counters::inc_release_end_atomic_load();
            control_stop.load(Ordering::Acquire)
        }
        && shadow_enabled
    {
        let live_intent = match core.torque_intent {
            crate::supervisor::TorqueIntent::On => crate::torque::TorqueIntent::On,
            crate::supervisor::TorqueIntent::Off => crate::torque::TorqueIntent::Off,
        };
        let live_is_torqued = core.is_torqued;
        let live_stopped = core.safety.state().is_stopped();
        let dof = core.config.dof;
        let scratch_states = &mut core.scratch.states;
        core.torque_shadow.tap_driver_post_output_post_call(
            drv,
            scratch_states,
            dof,
            live_intent,
            live_is_torqued,
            live_stopped,
        );
    }
    before?;
    let hook_result = hook?;
    end?;
    after?;
    Ok(hook_result)
}

#[cfg(any(test, feature = "testing"))]
#[doc(hidden)]
pub fn testing_run_executor_release_end(
    core: &mut SupervisorInner,
    engine: &mut ReleaseEngine,
    clean: bool,
    stopped_this_release: bool,
    control_stop: &AtomicBool,
    now_fn: &mut dyn FnMut() -> Instant,
) -> Result<bool, ArmDriverError> {
    let now = now_fn();
    let budget = ReleaseBudget::for_release(1, now, now + Duration::from_millis(20));
    let _ = begin_step2_adapter_release(core, &budget, now_fn);
    end_executor_release(
        core,
        engine,
        clean,
        stopped_this_release,
        false,
        control_stop,
        now_fn,
    )
    .expect("no panic in testing_run_executor_release_end")
}

#[cfg(test)]
mod tests;
