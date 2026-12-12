//! Bounded, paired torque/load samples for the grasp holding verdict.
use super::GRIPPER_SQUEEZE_SAMPLE_CAP;

const RECOVERY_S: f64 = 0.8;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct SqueezeWindow {
    elapsed: f64,
    recovery_left: f64,
    taus: SqueezeSamples,
    loads: SqueezeSamples,
}

impl SqueezeWindow {
    pub(super) fn new(recovering: bool) -> Self {
        Self {
            elapsed: 0.0,
            recovery_left: if recovering { RECOVERY_S } else { 0.0 },
            taus: SqueezeSamples::new(),
            loads: SqueezeSamples::new(),
        }
    }

    /// A trip invalidates all preceding evidence. Only the first trip grants a recovery wait.
    pub(super) fn impact(&mut self, first: bool) {
        self.elapsed = 0.0;
        self.taus.clear();
        self.loads.clear();
        if first {
            self.recovery_left = RECOVERY_S;
        }
    }

    /// Once recovery ends the window consumes every tick, including unloaded ones.
    pub(super) fn waiting(&mut self, dt: f64, still_rebuilding: bool) -> bool {
        if still_rebuilding && self.recovery_left > 1e-9 {
            self.recovery_left -= dt;
            return true;
        }
        self.recovery_left = 0.0;
        false
    }

    pub(super) fn started(&self) -> bool {
        self.elapsed > 0.0
    }

    pub(super) fn record(&mut self, dt: f64, tau: f32, load: f32) {
        self.elapsed += dt;
        self.taus.push(tau.abs());
        self.loads.push(load.abs());
    }

    pub(super) fn complete(&self, settle_ms: u64) -> bool {
        self.elapsed * 1000.0 >= settle_ms as f64 - 1e-6
    }

    pub(super) fn medians(&mut self) -> (f32, f32) {
        (self.taus.median_in_place(), self.loads.median_in_place())
    }
}

/// Bounded, inline, zero-allocation sample ring for `GripPhase::Squeeze`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct SqueezeSamples {
    buf: [f32; GRIPPER_SQUEEZE_SAMPLE_CAP],
    len: usize,
    stride: usize,
    offered: usize,
}

impl SqueezeSamples {
    fn new() -> Self {
        Self { buf: [0.0; GRIPPER_SQUEEZE_SAMPLE_CAP], len: 0, stride: 1, offered: 0 }
    }

    fn clear(&mut self) {
        self.len = 0;
        self.stride = 1;
        self.offered = 0;
    }

    fn push(&mut self, value: f32) {
        self.offered += 1;
        if !(self.offered - 1).is_multiple_of(self.stride) {
            return;
        }
        if self.len == GRIPPER_SQUEEZE_SAMPLE_CAP {
            for i in 0..GRIPPER_SQUEEZE_SAMPLE_CAP / 2 {
                self.buf[i] = self.buf[2 * i];
            }
            self.len = GRIPPER_SQUEEZE_SAMPLE_CAP / 2;
            self.stride = self.stride.saturating_mul(2).max(1);
        }
        self.buf[self.len] = value;
        self.len += 1;
    }

    fn median_in_place(&mut self) -> f32 {
        if self.len == 0 {
            return 0.0;
        }
        // `sort_unstable_by` sorts in place with O(1) stack space and zero heap allocation.
        self.buf[..self.len].sort_unstable_by(|a, b| a.total_cmp(b));
        self.buf[self.len / 2]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_second_trip_discards_old_evidence_without_restarting_the_wait() {
        let mut window = SqueezeWindow::new(false);
        window.record(0.01, 0.20, 0.50);
        window.impact(true);
        assert!(!window.started());
        assert!(window.waiting(0.01, true));
        assert!(!window.waiting(0.01, false));
        for _ in 0..29 {
            window.record(0.01, 0.12, 0.20);
        }
        assert!(!window.complete(300));
        window.impact(false);
        for tick in 1..=30 {
            assert!(!window.waiting(0.01, true));
            window.record(0.01, 0.0, 0.0);
            assert_eq!(window.complete(300), tick == 30);
        }
        assert_eq!(window.medians(), (0.0, 0.0));
    }
}
