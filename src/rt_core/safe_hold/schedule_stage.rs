//! Strictly monotonic Feetech release-schedule staging for the SAFE-HOLD loop.

use std::time::Instant;

use crate::driver::rt_contract::ReleaseSchedule;
use crate::driver::ArmDriver;

/// Derives a strictly monotonic [`ReleaseSchedule`] from each SAFE-HOLD tick when the owned
/// driver is already in scheduled mode (e.g. Feetech after executor releases).
///
/// Zero heap allocations and zero locks per tick.
#[derive(Default)]
pub(super) struct HoldScheduleStager {
    base_index: Option<u64>,
    last_staged: Option<u64>,
}

impl HoldScheduleStager {
    /// Stages a fresh [`ReleaseSchedule`] for the current hold tick if the driver supports
    /// Feetech release scheduling and already entered scheduled mode.
    pub(super) fn stage(
        &mut self,
        drv: &mut dyn ArmDriver,
        hold_tick: u64,
        drv_now: Instant,
        drv_cap: Instant,
        allow_from_startup: bool,
    ) {
        let Some(rt) = drv.rt_ext_mut() else {
            return;
        };
        if !rt.supports_feetech_release_schedule() {
            return;
        }
        let driver_last = match rt.last_release_schedule_index() {
            Some(last) => last,
            None if allow_from_startup => 0,
            None => return,
        };
        let base = *self.base_index.get_or_insert(driver_last);
        let floor = driver_last
            .max(self.last_staged.unwrap_or(0))
            .saturating_add(1);
        // Run two odd full-arm rest rounds per even hold tick (O, O, E at 50 Hz):
        // holds run every 60 ms (< 100 ms stall / 220 ms authority window) while
        // K=3 full rest rounds stay continuously <= 80 ms old across even ticks.
        let want_even = hold_tick.is_multiple_of(3);
        let mut index = base.saturating_add(hold_tick).max(floor);
        if index.is_multiple_of(2) != want_even {
            index = index.saturating_add(1);
        }
        self.last_staged = Some(index);
        rt.set_release_schedule(Some(ReleaseSchedule {
            index,
            scheduled_at: drv_now,
            cutoff: drv_cap,
        }));
    }
}
