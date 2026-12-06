//! Fixed-size O(1) per-lane backlog release-epoch age trackers (PR4a-2 step 2).

/// Fixed-size O(1) oldest-remaining-record epoch tracker (zero heap allocation, bounded ring).
///
/// Tracks per-release live record counts across a 256-release window (`> 128`-release N1 cap),
/// advancing `oldest` strictly when all records from `oldest` have been popped/reduced so steady
/// 1-in/1-out flows never accumulate spurious age while a stalled record ages accurately.
#[derive(Debug, Clone, Copy)]
pub(in crate::torque) struct EpochAgeTracker {
    counts: [u16; 256],
    oldest: Option<u64>,
    total: usize,
}

impl Default for EpochAgeTracker {
    fn default() -> Self {
        Self {
            counts: [0; 256],
            oldest: None,
            total: 0,
        }
    }
}

impl EpochAgeTracker {
    #[inline]
    pub(in crate::torque) fn clear(&mut self) {
        if self.total > 0 || self.oldest.is_some() {
            self.counts = [0; 256];
            self.oldest = None;
            self.total = 0;
        }
    }

    #[inline]
    fn bucket_for(&self, epoch: u64) -> usize {
        if let Some(o) = self.oldest {
            if epoch.saturating_sub(o) >= 255 {
                return (o.wrapping_add(255) as usize) & 255;
            }
        }
        (epoch as usize) & 255
    }

    #[inline]
    pub(in crate::torque) fn push_n(&mut self, epoch: u64, n: usize) {
        if n == 0 {
            return;
        }
        let add = n.min(u16::MAX as usize) as u16;
        let idx = self.bucket_for(epoch);
        self.counts[idx] = self.counts[idx].saturating_add(add);
        self.total = self.total.saturating_add(n);
        self.oldest = Some(self.oldest.map_or(epoch, |o| o.min(epoch)));
    }

    #[inline]
    pub(in crate::torque) fn remove_at(&mut self, epoch: u64, current_epoch: u64) {
        if self.total == 0 {
            self.oldest = None;
            return;
        }
        let idx = self.bucket_for(epoch);
        self.counts[idx] = self.counts[idx].saturating_sub(1);
        self.total -= 1;
        if self.total == 0 {
            self.counts[idx] = 0;
            self.oldest = None;
            return;
        }
        if let Some(o) = self.oldest {
            if self.counts[(o as usize) & 255] == 0 {
                let limit = current_epoch.min(o.saturating_add(255));
                let mut cur = o.saturating_add(1);
                while cur <= limit {
                    if self.counts[(cur as usize) & 255] > 0 {
                        self.oldest = Some(cur);
                        return;
                    }
                    cur = cur.saturating_add(1);
                }
                self.oldest = Some(current_epoch);
            }
        }
    }

    #[inline]
    pub(in crate::torque) fn pop_oldest(&mut self, current_epoch: u64) -> Option<u64> {
        let o = self.oldest?;
        self.remove_at(o, current_epoch);
        Some(o)
    }

    #[inline]
    pub(in crate::torque) fn sync_fifo_len(&mut self, actual_len: usize, current_epoch: u64) {
        if actual_len == 0 {
            self.clear();
        } else if actual_len > self.total {
            self.push_n(current_epoch, actual_len - self.total);
        } else if actual_len < self.total {
            let drop_n = self.total - actual_len;
            for _ in 0..drop_n {
                if self.pop_oldest(current_epoch).is_none() {
                    break;
                }
            }
        }
    }

    #[inline]
    pub(in crate::torque) fn oldest(&self) -> Option<u64> {
        self.oldest
    }
}

/// Per-lane oldest-remaining-record epoch trackers stored inside `Box<ShadowRuntimeInner>` so
/// disabled runtimes allocate zero bytes.
#[derive(Debug, Clone, Copy, Default)]
pub(in crate::torque) struct BacklogAgeTrackers {
    pub(in crate::torque) pending: EpochAgeTracker,
    pub(in crate::torque) tap: EpochAgeTracker,
    pub(in crate::torque) driver: EpochAgeTracker,
}

impl BacklogAgeTrackers {
    #[inline]
    pub(in crate::torque) fn clear(&mut self) {
        self.pending.clear();
        self.tap.clear();
        self.driver.clear();
    }

    #[inline]
    pub(in crate::torque) fn oldest_across_lanes(&self) -> Option<u64> {
        [self.pending.oldest(), self.tap.oldest(), self.driver.oldest()]
            .into_iter()
            .flatten()
            .min()
    }
}
