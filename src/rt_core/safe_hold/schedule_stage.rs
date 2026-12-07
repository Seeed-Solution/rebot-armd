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
    ) {
        let Some(rt) = drv.rt_ext_mut() else {
            return;
        };
        if !rt.supports_feetech_release_schedule() {
            return;
        }
        let Some(driver_last) = rt.last_release_schedule_index() else {
            return;
        };
        let base = *self.base_index.get_or_insert(driver_last);
        let floor = driver_last
            .max(self.last_staged.unwrap_or(0))
            .saturating_add(1);
        let index = base.saturating_add(hold_tick).max(floor);
        self.last_staged = Some(index);
        rt.set_release_schedule(Some(ReleaseSchedule {
            index,
            scheduled_at: drv_now,
            cutoff: drv_cap,
        }));
    }
}
