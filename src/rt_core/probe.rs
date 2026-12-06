//! Measurement-only RT release probe for stop-class release slack (PR4a-2 step 1).
//!
//! Compiled strictly behind `--features rt-probe` (excluded from release builds).
//! When compiled in with `--rt-probe` off (the default), each control release performs
//! a single relaxed atomic bool load (`PROBE_ENABLED`) and zero clock reads or memory writes.
//! When enabled, a preallocated fixed-size SPSC ring (`RING_CAPACITY = 8192`) captures one
//! fixed-size `Copy` [`ProbeRecord`] per release on the RT thread (zero allocations, zero locks),
//! drained by a normal-priority non-RT background thread (`armd-rt-probe`) and served by
//! `GET /api/v1/diagnostics/rt-probe`.

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
mod imp {
    use std::cell::Cell;
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::{Arc, Mutex, OnceLock};
    use std::thread;
    use std::time::Duration;

    use rtrb::{Consumer, Producer, PushError, RingBuffer};
    use serde::{Deserialize, Serialize};

    /// Fixed capacity of the preallocated RT -> non-RT SPSC probe ring (>= 8192).
    pub const RING_CAPACITY: usize = 8192;

    /// Bounded non-RT retention buffer capacity (65 536 releases ~= 21.8 min at 50 Hz).
    pub const DRAIN_BUFFER_CAPACITY: usize = 65_536;

    /// Non-RT background drain poll interval (normal thread priority, zero RT wakeup syscalls).
    const DRAIN_POLL_INTERVAL: Duration = Duration::from_millis(20);

    // ---- Skip-reason bitflags (why shadow work was skipped on a release) ----
    pub const SKIP_STEP_ERR: u32 = 1 << 0;
    pub const SKIP_POST_OUTPUT_FAILURE: u32 = 1 << 1;
    pub const SKIP_STOPPED_THIS_RELEASE: u32 = 1 << 2;
    pub const SKIP_WAKE_SHADOW_URGENT: u32 = 1 << 3;
    pub const SKIP_RELEASE_FLAGS: u32 = 1 << 4;
    pub const SKIP_CONTROL_STOP: u32 = 1 << 5;
    pub const SKIP_PROGRESS_TRIPPED: u32 = 1 << 6;
    pub const SKIP_SAFE_HOLD_REQUESTED: u32 = 1 << 7;
    pub const SKIP_ESTOP_LATCHED: u32 = 1 << 8;
    pub const SKIP_NO_SHADOW_WINDOW: u32 = 1 << 9;
    pub const SKIP_SHADOW_DISABLED: u32 = 1 << 10;
    pub const SKIP_BUDGET_EXPIRED: u32 = 1 << 11;
    pub const SKIP_FEETECH_SHUTDOWN_PROOF: u32 = 1 << 12;

    // ---- TX outcome / path bitflags ----
    pub const TX_SENT: u32 = 1 << 0;
    pub const TX_MISSING: u32 = 1 << 1;
    pub const TX_REFUSED: u32 = 1 << 2;
    pub const TX_SUB_RELEASE_WAKE: u32 = 1 << 3;
    pub const TX_DRIVER_TAIL: u32 = 1 << 4;
    pub const TX_URGENT_SENT: u32 = 1 << 5;
    pub const TX_PERIODIC_SENT: u32 = 1 << 6;
    pub const TX_SUB_WAKE_URGENT_STOP: u32 = 1 << 7;
    pub const TX_PROTECTION_SENT: u32 = 1 << 8;

    /// Active urgent-TX provenance context on the RT thread (managed by [`UrgentTxGuard`]).
    #[repr(u8)]
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub enum UrgentTxContext {
        #[default]
        None = 0,
        Urgent = 1,
        Protection = 2,
    }

    /// Number of preallocated SAFE-HOLD SPSC rings (0 = primary, 1 = overlap fallback).
    const SAFE_HOLD_RING_SLOTS: usize = 2;

    /// Release event classification for per-class slack & budget analysis.
    ///
    /// First release of a stop-class episode is classified as `Stop` / `StopLeaseLoss` / `Estop` /
    /// `SafeHold`; subsequent held releases while remaining stopped/latched are classified as
    /// `*_hold` (`repeated_hold = true`) so repeated holds never inflate event counts.
    #[repr(u8)]
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
    #[serde(rename_all = "snake_case")]
    pub enum ProbeEventClass {
        #[default]
        Periodic = 0,
        StopHold = 1,
        StopLeaseLossHold = 2,
        EstopHold = 3,
        SafeHoldHold = 4,
        SafeHoldPostExit = 5,
        Urgent = 6,
        Stop = 7,
        StopLeaseLoss = 8,
        Estop = 9,
        SafeHold = 10,
    }

    impl ProbeEventClass {
        #[inline]
        pub const fn as_str(self) -> &'static str {
            match self {
                Self::Periodic => "periodic",
                Self::StopHold => "stop_hold",
                Self::StopLeaseLossHold => "stop_lease_loss_hold",
                Self::EstopHold => "estop_hold",
                Self::SafeHoldHold => "safe_hold_hold",
                Self::SafeHoldPostExit => "safe_hold_post_exit",
                Self::Urgent => "urgent",
                Self::Stop => "stop",
                Self::StopLeaseLoss => "stop_lease_loss",
                Self::Estop => "estop",
                Self::SafeHold => "safe_hold",
            }
        }

        /// True for first-episode stop/urgent event releases (excludes periodic & repeated holds).
        #[inline]
        pub const fn is_event(self) -> bool {
            matches!(
                self,
                Self::Urgent | Self::Stop | Self::StopLeaseLoss | Self::Estop | Self::SafeHold
            )
        }

        /// Maps a triggering event class to its repeated-hold counterpart.
        #[inline]
        pub const fn to_hold(self) -> Option<Self> {
            match self {
                Self::Stop => Some(Self::StopHold),
                Self::StopLeaseLoss => Some(Self::StopLeaseLossHold),
                Self::Estop => Some(Self::EstopHold),
                Self::SafeHold => Some(Self::SafeHoldHold),
                _ => None,
            }
        }

        /// Returns the higher-precedence class
        /// (`SafeHold > Estop > StopLeaseLoss > Stop > Urgent > *_Hold > Periodic`).
        #[inline]
        pub const fn escalate(self, next: Self) -> Self {
            if (next as u8) > (self as u8) {
                next
            } else {
                self
            }
        }
    }

    /// Fixed-size `Copy` record written once per release into the preallocated SPSC ring.
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
    pub struct ProbeRecord {
        pub session_id: u64,
        pub release_seq: u64,
        pub period_ns: u64,
        pub event_class: ProbeEventClass,
        pub skip_reason_bits: u32,
        pub tx_flags: u32,
        pub repeated_hold: bool,
        pub feetech_shutdown_proof: bool,
        pub shadow_ran: bool,
        pub t_scheduled_ns: u64,
        pub t_wake_ns: u64,
        pub t_urgent_accepted_ns: u64,
        pub t_last_tx_done_ns: u64,
        pub t_sub_wake_enter_ns: u64,
        pub t_sub_wake_done_ns: u64,
        pub t_driver_tail_enter_ns: u64,
        pub t_driver_tail_done_ns: u64,
        pub t_slot_enter_ns: u64,
        pub t_slot_done_ns: u64,
        pub t_release_end_ns: u64,
        pub t_next_planned_ns: u64,
        pub t_next_wake_ns: u64,
        pub wake_skipped: u64,
        pub overrun_skipped: u64,
        pub next_wake_skipped: u64,
        pub shadow_queue_depth_before: u32,
        pub shadow_queue_depth_after: u32,
        pub shadow_staging_drain_ns: u64,
        pub shadow_staging_drain_items: u32,
        pub shadow_tap_commit_ns: u64,
        pub shadow_tap_commit_items: u32,
        pub shadow_latch_scan_ns: u64,
        pub shadow_latch_scan_items: u32,
        pub shadow_reducer_ns: u64,
        pub shadow_reducer_cpu_ns: u64,
        pub shadow_reducer_items: u32,
        pub shadow_reducer_max_item_ns: u64,
        pub shadow_total_cpu_ns: u64,
        #[serde(default)]
        pub shadow_capture_ns: u64,
        #[serde(default)]
        pub shadow_capture_calls: u32,
        #[serde(default)]
        pub shadow_capture_items: u32,
        #[serde(default)]
        pub shadow_fifo_depth: u32,
        #[serde(default)]
        pub shadow_tap_depth: u32,
        #[serde(default)]
        pub shadow_tap_dropped_total: u64,
        #[serde(default)]
        pub shadow_staging_overflow_events_total: u64,
        #[serde(default)]
        pub shadow_staging_dropped_total: u64,
        #[serde(default)]
        pub shadow_driver_staging_dropped_total: u64,
        #[serde(default)]
        pub shadow_ring_overflow_events_total: u64,
        #[serde(default)]
        pub shadow_interval_unverifiable: bool,
        #[serde(default)]
        pub shadow_loss_records_delta: u64,
        #[serde(default)]
        pub shadow_loss_events_delta: u64,
    }

    const _: () = {
        const fn assert_copy<T: Copy>() {}
        assert_copy::<ProbeRecord>();
    };

    /// Lock-free, zero-allocation SPSC producer end for [`ProbeRecord`].
    pub struct ProbeProducer {
        tx: Producer<ProbeRecord>,
        dropped: Arc<AtomicU64>,
    }

    impl ProbeProducer {
        /// Pushes one record without allocating or blocking; increments drop counter on overflow.
        #[inline]
        pub fn try_push(&mut self, rec: ProbeRecord) -> bool {
            match self.tx.push(rec) {
                Ok(()) => true,
                Err(PushError::Full(_)) => {
                    self.dropped.fetch_add(1, Ordering::Relaxed);
                    false
                }
            }
        }

        #[inline]
        pub fn dropped(&self) -> u64 {
            self.dropped.load(Ordering::Relaxed)
        }
    }

    /// Lock-free SPSC consumer end for [`ProbeRecord`].
    pub struct ProbeConsumer {
        rx: Consumer<ProbeRecord>,
        dropped: Arc<AtomicU64>,
    }

    impl ProbeConsumer {
        #[inline]
        pub fn try_pop(&mut self) -> Option<ProbeRecord> {
            self.rx.pop().ok()
        }

        pub fn drain_into(&mut self, out: &mut Vec<ProbeRecord>) -> usize {
            let mut n = 0;
            while let Ok(rec) = self.rx.pop() {
                out.push(rec);
                n += 1;
            }
            n
        }

        #[inline]
        pub fn dropped(&self) -> u64 {
            self.dropped.load(Ordering::Relaxed)
        }
    }

    /// Allocates a fixed-size SPSC ring of `capacity` records and its shared drop counter.
    pub fn probe_ring(capacity: usize) -> (ProbeProducer, ProbeConsumer) {
        let cap = capacity.max(1);
        let (tx, rx) = RingBuffer::<ProbeRecord>::new(cap);
        let dropped = Arc::new(AtomicU64::new(0));
        (
            ProbeProducer {
                tx,
                dropped: Arc::clone(&dropped),
            },
            ProbeConsumer { rx, dropped },
        )
    }

    /// Monotonic nanoseconds matching `control_loop::mono_now_ns()` (`CLOCK_MONOTONIC` on Linux).
    #[cfg(target_os = "linux")]
    #[inline]
    pub fn mono_ns() -> u64 {
        let mut ts: libc::timespec = unsafe { std::mem::zeroed() };
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
    }

    #[cfg(not(target_os = "linux"))]
    #[inline]
    pub fn mono_ns() -> u64 {
        static START: OnceLock<std::time::Instant> = OnceLock::new();
        START.get_or_init(std::time::Instant::now).elapsed().as_nanos() as u64
    }

    #[inline]
    pub fn thread_cpu_ns() -> u64 {
        crate::diagnostics::tick::thread_cpu_ns()
    }

    /// Global runtime toggle controlled by `--rt-probe` (default off).
    static PROBE_ENABLED: AtomicBool = AtomicBool::new(false);

    /// Monotonically increasing executor session counter (incremented once per `ProbeSession::enter`).
    static NEXT_SESSION_ID: AtomicU64 = AtomicU64::new(0);

    /// Returns the most recently started executor session id (0 before any session starts).
    #[inline]
    pub fn current_session_id() -> u64 {
        NEXT_SESSION_ID.load(Ordering::Relaxed)
    }

    /// Single relaxed atomic bool load; returns `false` when `--rt-probe` is not enabled.
    #[inline]
    pub fn is_enabled() -> bool {
        PROBE_ENABLED.load(Ordering::Relaxed)
    }

    struct DrainStore {
        records: VecDeque<ProbeRecord>,
        total_drained: u64,
        store_evicted: u64,
    }

    impl DrainStore {
        fn new() -> Self {
            Self {
                records: VecDeque::with_capacity(RING_CAPACITY),
                total_drained: 0,
                store_evicted: 0,
            }
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum ProbeRingSlot {
        Control,
        SafeHold(usize),
    }

    fn probe_ring_with_shared_drops(
        capacity: usize,
        dropped: Arc<AtomicU64>,
    ) -> (ProbeProducer, ProbeConsumer) {
        let cap = capacity.max(1);
        let (tx, rx) = RingBuffer::<ProbeRecord>::new(cap);
        (
            ProbeProducer {
                tx,
                dropped: Arc::clone(&dropped),
            },
            ProbeConsumer { rx, dropped },
        )
    }

    struct ProbeHub {
        /// Taken ONCE by `control_loop::run` before entering the RT loop and returned on exit.
        /// Never locked during any RT release.
        producer_slot: Mutex<Option<ProbeProducer>>,
        /// Non-RT consumer drained continuously by `"armd-rt-probe"` and on-demand by HTTP reads.
        consumer: Mutex<ProbeConsumer>,
        /// Preallocated SAFE-HOLD SPSC producer slots (taken once in `SafeHoldBuffers::from_config`).
        safe_hold_producer_slots: [Mutex<Option<ProbeProducer>>; SAFE_HOLD_RING_SLOTS],
        safe_hold_consumers: [Mutex<ProbeConsumer>; SAFE_HOLD_RING_SLOTS],
        dropped: Arc<AtomicU64>,
        store: Mutex<DrainStore>,
        drain_started: AtomicBool,
    }

    impl ProbeHub {
        fn new() -> Self {
            let dropped = Arc::new(AtomicU64::new(0));
            let (prod, cons) = probe_ring_with_shared_drops(RING_CAPACITY, Arc::clone(&dropped));
            let (sh0_p, sh0_c) = probe_ring_with_shared_drops(RING_CAPACITY, Arc::clone(&dropped));
            let (sh1_p, sh1_c) = probe_ring_with_shared_drops(1024, Arc::clone(&dropped));
            Self {
                producer_slot: Mutex::new(Some(prod)),
                consumer: Mutex::new(cons),
                safe_hold_producer_slots: [Mutex::new(Some(sh0_p)), Mutex::new(Some(sh1_p))],
                safe_hold_consumers: [Mutex::new(sh0_c), Mutex::new(sh1_c)],
                dropped,
                store: Mutex::new(DrainStore::new()),
                drain_started: AtomicBool::new(false),
            }
        }

        fn ensure_drain_thread(hub: &'static Self) {
            if hub
                .drain_started
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                let _ = thread::Builder::new()
                    .name("armd-rt-probe".into())
                    .spawn(move || loop {
                        hub.drain_now();
                        thread::sleep(DRAIN_POLL_INTERVAL);
                    });
            }
        }

        fn drain_consumer_into_store(cons: &mut ProbeConsumer, store: &mut DrainStore) -> usize {
            let mut drained = 0usize;
            while let Some(rec) = cons.try_pop() {
                if let Some(prev) = store.records.back_mut() {
                    if prev.t_next_wake_ns == 0
                        && prev.session_id == rec.session_id
                        && prev.release_seq.wrapping_add(1) == rec.release_seq
                    {
                        prev.t_next_wake_ns = rec.t_wake_ns;
                        prev.next_wake_skipped = rec.wake_skipped;
                    }
                }
                if store.records.len() >= DRAIN_BUFFER_CAPACITY {
                    store.records.pop_front();
                    store.store_evicted = store.store_evicted.saturating_add(1);
                }
                store.records.push_back(rec);
                store.total_drained = store.total_drained.saturating_add(1);
                drained += 1;
            }
            drained
        }

        fn drain_now(&self) -> usize {
            let mut drained = {
                let mut cons = self.consumer.lock().unwrap_or_else(|e| e.into_inner());
                let mut store = self.store.lock().unwrap_or_else(|e| e.into_inner());
                Self::drain_consumer_into_store(&mut cons, &mut store)
            };
            for sh_cons in &self.safe_hold_consumers {
                let mut cons = sh_cons.lock().unwrap_or_else(|e| e.into_inner());
                let mut store = self.store.lock().unwrap_or_else(|e| e.into_inner());
                drained += Self::drain_consumer_into_store(&mut cons, &mut store);
            }
            drained
        }

        fn take_producer(&self) -> Option<ProbeProducer> {
            self.producer_slot
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .take()
        }

        fn return_producer(&self, slot: ProbeRingSlot, prod: ProbeProducer) {
            match slot {
                ProbeRingSlot::Control => {
                    *self.producer_slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(prod);
                }
                ProbeRingSlot::SafeHold(idx) => {
                    if let Some(m) = self.safe_hold_producer_slots.get(idx) {
                        *m.lock().unwrap_or_else(|e| e.into_inner()) = Some(prod);
                    }
                }
            }
        }

        fn take_safe_hold_producer(&self) -> Option<(usize, ProbeProducer)> {
            for (idx, m) in self.safe_hold_producer_slots.iter().enumerate() {
                if let Some(prod) = m.lock().unwrap_or_else(|e| e.into_inner()).take() {
                    return Some((idx, prod));
                }
            }
            None
        }
    }

    static GLOBAL_HUB: OnceLock<ProbeHub> = OnceLock::new();

    fn global_hub() -> &'static ProbeHub {
        GLOBAL_HUB.get_or_init(ProbeHub::new)
    }

    /// Preallocates the 8192-record SPSC ring, spawns the normal-priority non-RT drain thread,
    /// and enables runtime probing. Safe to call repeatedly.
    pub fn enable() {
        let hub = global_hub();
        ProbeHub::ensure_drain_thread(hub);
        PROBE_ENABLED.store(true, Ordering::Release);
    }

    /// Disables runtime probing (flag off: subsequent releases execute only one relaxed bool load).
    pub fn disable() {
        PROBE_ENABLED.store(false, Ordering::Release);
    }

    /// Status payload returned by `POST /api/v1/diagnostics/rt-probe`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    pub struct ProbeStatus {
        pub enabled: bool,
        pub drops: u64,
        pub records: usize,
    }

    /// Drains any pending SPSC records into the non-RT store and returns current status counts.
    pub fn status() -> ProbeStatus {
        let enabled = is_enabled();
        let Some(hub) = GLOBAL_HUB.get() else {
            return ProbeStatus {
                enabled,
                drops: 0,
                records: 0,
            };
        };
        hub.drain_now();
        let store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
        ProbeStatus {
            enabled,
            drops: hub.dropped.load(Ordering::Relaxed),
            records: store.records.len(),
        }
    }

    /// Snapshot returned by the non-RT drain endpoint (`GET /api/v1/diagnostics/rt-probe`).
    #[derive(Debug, Clone)]
    pub struct ProbeSnapshot {
        pub enabled: bool,
        pub session_id: u64,
        pub ring_capacity: usize,
        pub ring_dropped: u64,
        pub store_evicted: u64,
        pub total_drained: u64,
        pub records: Vec<ProbeRecord>,
    }

    /// Drains any pending SPSC records into the non-RT store and returns a snapshot.
    /// If `clear` is true, clears the retained non-RT store after copying.
    pub fn snapshot(clear: bool) -> ProbeSnapshot {
        let enabled = is_enabled();
        let session_id = current_session_id();
        let Some(hub) = GLOBAL_HUB.get() else {
            return ProbeSnapshot {
                enabled,
                session_id,
                ring_capacity: RING_CAPACITY,
                ring_dropped: 0,
                store_evicted: 0,
                total_drained: 0,
                records: Vec::new(),
            };
        };
        hub.drain_now();
        let mut store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
        let records: Vec<ProbeRecord> = if clear {
            store.records.drain(..).collect()
        } else {
            store.records.iter().copied().collect()
        };
        ProbeSnapshot {
            enabled,
            session_id,
            ring_capacity: RING_CAPACITY,
            ring_dropped: hub.dropped.load(Ordering::Relaxed),
            store_evicted: store.store_evicted,
            total_drained: store.total_drained,
            records,
        }
    }

    /// Test helper: drains SPSC ring and clears stored records + drop counter.
    #[cfg(any(test, feature = "testing"))]
    pub fn reset_for_test() {
        if let Some(hub) = GLOBAL_HUB.get() {
            hub.drain_now();
            let mut store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
            store.records.clear();
            store.total_drained = 0;
            store.store_evicted = 0;
            hub.dropped.store(0, Ordering::Relaxed);
        }
    }

    // ---- Per-thread RT scratch (zero alloc, zero lock) ----
    thread_local! {
        pub(super) static ACTIVE_ON: Cell<bool> = const { Cell::new(false) };
        static ACTIVE_REC: Cell<ProbeRecord> = const {
            Cell::new(ProbeRecord {
                session_id: 0,
                release_seq: 0,
                period_ns: 0,
                event_class: ProbeEventClass::Periodic,
                skip_reason_bits: 0,
                tx_flags: 0,
                repeated_hold: false,
                feetech_shutdown_proof: false,
                shadow_ran: false,
                t_scheduled_ns: 0,
                t_wake_ns: 0,
                t_urgent_accepted_ns: 0,
                t_last_tx_done_ns: 0,
                t_sub_wake_enter_ns: 0,
                t_sub_wake_done_ns: 0,
                t_driver_tail_enter_ns: 0,
                t_driver_tail_done_ns: 0,
                t_slot_enter_ns: 0,
                t_slot_done_ns: 0,
                t_release_end_ns: 0,
                t_next_planned_ns: 0,
                t_next_wake_ns: 0,
                wake_skipped: 0,
                overrun_skipped: 0,
                next_wake_skipped: 0,
                shadow_queue_depth_before: 0,
                shadow_queue_depth_after: 0,
                shadow_staging_drain_ns: 0,
                shadow_staging_drain_items: 0,
                shadow_tap_commit_ns: 0,
                shadow_tap_commit_items: 0,
                shadow_latch_scan_ns: 0,
                shadow_latch_scan_items: 0,
                shadow_reducer_ns: 0,
                shadow_reducer_cpu_ns: 0,
                shadow_reducer_items: 0,
                shadow_reducer_max_item_ns: 0,
                shadow_total_cpu_ns: 0,
                shadow_capture_ns: 0,
                shadow_capture_calls: 0,
                shadow_capture_items: 0,
                shadow_fifo_depth: 0,
                shadow_tap_depth: 0,
                shadow_tap_dropped_total: 0,
                shadow_staging_overflow_events_total: 0,
                shadow_staging_dropped_total: 0,
                shadow_driver_staging_dropped_total: 0,
                shadow_ring_overflow_events_total: 0,
                shadow_interval_unverifiable: false,
                shadow_loss_records_delta: 0,
                shadow_loss_events_delta: 0,
            })
        };
        pub(super) static SLOT_CPU_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_PHASE_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_PHASE_CPU_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_MAX_ITEM_NS: Cell<u64> = const { Cell::new(0) };
        pub(super) static RELEASE_SHADOW_OV_START: Cell<Option<crate::torque::shadow_tap::ShadowProbeOverflowSnapshot>> =
            const { Cell::new(None) };
        static ACTIVE_EPISODE_HOLD: Cell<Option<ProbeEventClass>> = const { Cell::new(None) };
        /// Release-local urgent/protection TX provenance managed strictly via [`UrgentTxGuard`].
        static URGENT_TX_CONTEXT: Cell<UrgentTxContext> = const { Cell::new(UrgentTxContext::None) };
    }

    /// Stack-only RAII guard ensuring `ACTIVE_ON` and `URGENT_TX_CONTEXT` are always cleared if
    /// a release unwinds through `catch_unwind` before reaching `finish_release`.
    pub struct ActiveReleaseClearGuard;

    impl ActiveReleaseClearGuard {
        #[inline]
        pub fn new() -> Self {
            Self
        }
    }

    impl Default for ActiveReleaseClearGuard {
        #[inline]
        fn default() -> Self {
            Self::new()
        }
    }

    impl Drop for ActiveReleaseClearGuard {
        #[inline]
        fn drop(&mut self) {
            if ACTIVE_ON.with(Cell::get) {
                ACTIVE_ON.with(|c| c.set(false));
                URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
                RELEASE_SHADOW_OV_START.with(|c| c.set(None));
            }
        }
    }

    /// Stack-only RAII guard for [`URGENT_TX_CONTEXT`]. Restores the previous context on drop,
    /// including when a panic unwinds through `catch_unwind`. Zero allocations, zero locks.
    pub struct UrgentTxGuard {
        prev: UrgentTxContext,
        active: bool,
    }

    impl UrgentTxGuard {
        #[inline]
        pub fn enter(ctx: UrgentTxContext) -> Self {
            if !ACTIVE_ON.with(Cell::get) {
                return Self {
                    prev: UrgentTxContext::None,
                    active: false,
                };
            }
            let prev = URGENT_TX_CONTEXT.with(|c| c.replace(ctx));
            Self { prev, active: true }
        }
    }

    impl Drop for UrgentTxGuard {
        #[inline]
        fn drop(&mut self) {
            if self.active {
                URGENT_TX_CONTEXT.with(|c| c.set(self.prev));
            }
        }
    }

    #[inline]
    pub fn is_release_active() -> bool {
        ACTIVE_ON.with(Cell::get)
    }

    #[inline]
    pub(super) fn with_active_rec(f: impl FnOnce(&mut ProbeRecord)) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        ACTIVE_REC.with(|c| {
            let mut rec = c.get();
            f(&mut rec);
            c.set(rec);
        });
    }

    /// Stack-owned RT control-loop session guard.
    /// Acquires the preallocated SPSC producer ONCE before applying `SCHED_FIFO` and returns it
    /// on drop. Per-release recording is decided once at `begin_release` via one relaxed bool load.
    pub struct ProbeSession {
        producer: Option<ProbeProducer>,
        slot: ProbeRingSlot,
        session_id: u64,
        recording: bool,
    }

    impl ProbeSession {
        /// Enters a control-loop probe session. Must be called BEFORE `SCHED_FIFO` is applied
        /// so runtime `POST /api/v1/diagnostics/rt-probe` toggles perform zero allocations and
        /// zero locks on the RT control thread.
        pub fn enter() -> Self {
            ACTIVE_EPISODE_HOLD.with(|c| c.set(None));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            let session_id = NEXT_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1;
            Self {
                producer: global_hub().take_producer(),
                slot: ProbeRingSlot::Control,
                session_id,
                recording: false,
            }
        }

        /// Preallocates a dedicated SAFE-HOLD probe session once before RT (`SafeHoldBuffers::from_config`).
        /// Subsequent SAFE-HOLD ticks perform zero allocations, zero frees, and zero locks.
        pub fn enter_safe_hold() -> Self {
            let session_id = NEXT_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1;
            let (slot, producer) = match global_hub().take_safe_hold_producer() {
                Some((idx, prod)) => (ProbeRingSlot::SafeHold(idx), Some(prod)),
                None => (ProbeRingSlot::SafeHold(usize::MAX), None),
            };
            Self {
                producer,
                slot,
                session_id,
                recording: false,
            }
        }

        /// Lock-free, zero-allocation session-id bump used at standalone SAFE-HOLD loop boundaries
        /// so `drain_now()` never pairs `t_next_wake_ns` across control-loop / ProcessExit gaps.
        #[inline]
        pub fn advance_session_id(&mut self) {
            self.session_id = NEXT_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1;
        }

        /// Monotonic session id assigned to this executor session.
        #[inline]
        pub fn session_id(&self) -> u64 {
            self.session_id
        }

        /// True iff the current release is actively recording (decided once at `begin_release`).
        #[inline]
        pub fn is_recording(&self) -> bool {
            self.recording
        }

        /// Starts a release. Decides recording ONCE from a single relaxed atomic bool load.
        /// When disabled, performs zero TLS writes, zero clock reads, and zero ring operations.
        #[inline]
        pub fn begin_release(
            &mut self,
            release_seq: u64,
            period_ns: u64,
            t_scheduled_ns: u64,
            t_wake_ns: u64,
            wake_skipped: u64,
            t_next_planned_ns: u64,
        ) {
            let on = is_enabled();
            self.recording = on;
            if !on {
                return;
            }
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            RELEASE_SHADOW_OV_START.with(|c| c.set(None));
            ACTIVE_REC.with(|c| {
                c.set(ProbeRecord {
                    session_id: self.session_id,
                    release_seq,
                    period_ns,
                    event_class: ProbeEventClass::Periodic,
                    t_scheduled_ns,
                    t_wake_ns,
                    t_next_planned_ns,
                    wake_skipped,
                    ..ProbeRecord::default()
                });
            });
            ACTIVE_ON.with(|c| c.set(true));
        }

        /// Finishes the current release strictly after completion seal.
        /// Uses the per-release `self.recording` decision (never re-reads the global atomic) so
        /// a toggle mid-release always finishes the started record cleanly and never half-publishes.
        #[inline]
        pub fn finish_release(
            &mut self,
            planned_before_overrun_ns: u64,
            next_after_overrun_ns: u64,
            period_ns: u64,
        ) {
            if !self.recording {
                return;
            }
            self.recording = false;
            ACTIVE_ON.with(|c| c.set(false));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            RELEASE_SHADOW_OV_START.with(|c| c.set(None));
            let end_ns = mono_ns();
            let mut rec = ACTIVE_REC.with(Cell::get);
            rec.t_release_end_ns = end_ns;
            rec.t_next_planned_ns = planned_before_overrun_ns;
            if period_ns > 0 && next_after_overrun_ns > planned_before_overrun_ns {
                rec.overrun_skipped =
                    next_after_overrun_ns.saturating_sub(planned_before_overrun_ns) / period_ns;
            }
            if rec.event_class.is_event()
                && (rec.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT)) == 0
                && (rec.tx_flags & TX_REFUSED) == 0
            {
                rec.tx_flags |= TX_MISSING;
            }
            if let Some(prod) = self.producer.as_mut() {
                prod.try_push(rec);
            }
        }
    }

    impl Drop for ProbeSession {
        fn drop(&mut self) {
            self.recording = false;
            ACTIVE_ON.with(|c| c.set(false));
            ACTIVE_EPISODE_HOLD.with(|c| c.set(None));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            RELEASE_SHADOW_OV_START.with(|c| c.set(None));
            if let Some(prod) = self.producer.take() {
                if let Some(hub) = GLOBAL_HUB.get() {
                    hub.return_producer(self.slot, prod);
                }
            }
        }
    }

    // ---- Zero-alloc RT call-site recorders (no-op unless ACTIVE_ON) ----

    #[inline]
    pub fn mark_urgent_accepted(class: ProbeEventClass) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.event_class = rec.event_class.escalate(class);
            if rec.t_urgent_accepted_ns == 0 {
                rec.t_urgent_accepted_ns = now;
            }
        });
    }

    /// Stamps a successful transport write at the driver transport boundary (`Ok(())` only).
    /// Urgent/protection vs periodic provenance comes strictly from [`UrgentTxGuard`] or an
    /// already-accepted stop-class release, not inferred from frame kind.
    #[inline]
    pub fn mark_transport_tx_ok() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let ctx = URGENT_TX_CONTEXT.with(Cell::get);
        let is_protection = ctx == UrgentTxContext::Protection;
        let is_urgent =
            ctx != UrgentTxContext::None || ACTIVE_REC.with(|c| c.get().event_class.is_event());
        if is_urgent {
            let now = mono_ns();
            let extra = if is_protection {
                TX_URGENT_SENT | TX_PROTECTION_SENT
            } else {
                TX_URGENT_SENT
            };
            with_active_rec(|rec| {
                rec.tx_flags |= TX_SENT | extra;
                rec.t_last_tx_done_ns = now;
            });
        } else {
            with_active_rec(|rec| {
                rec.tx_flags |= TX_SENT | TX_PERIODIC_SENT;
            });
        }
    }

    #[inline]
    pub fn mark_tx_refused() {
        with_active_rec(|rec| {
            rec.tx_flags |= TX_REFUSED;
        });
    }

    /// Records refusal/expiration bits from high-level `TickOutput` without stamping `t_last_tx_done_ns`
    /// (successful TX completion is stamped strictly at the transport boundary).
    #[inline]
    pub(crate) fn mark_tick_output(out: &crate::supervisor::types::TickOutput, cap_expired: bool) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        use crate::supervisor::types::TickOutput;
        match out {
            TickOutput::Expired { .. }
            | TickOutput::Error { .. }
            | TickOutput::EstopInhibited { .. }
            | TickOutput::LeaseFenced
            | TickOutput::ActionDeadlineRefused { .. } => {
                mark_tx_refused();
            }
            TickOutput::None if cap_expired => {
                mark_tx_refused();
            }
            TickOutput::Complete { .. } | TickOutput::Deferred { .. } | TickOutput::None => {}
        }
    }

    #[inline]
    pub fn mark_sub_wake_enter(t_ns: u64) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        with_active_rec(|rec| {
            rec.tx_flags |= TX_SUB_RELEASE_WAKE;
            if rec.t_sub_wake_enter_ns == 0 {
                rec.t_sub_wake_enter_ns = t_ns;
            }
        });
    }

    /// Records sub-release wake completion; only `urgent_stop_progressed` marks urgent-stop
    /// progress (`TX_SUB_WAKE_URGENT_STOP` + `Urgent` escalation), keeping ordinary transition
    /// or lifecycle wakes distinct.
    #[inline]
    pub fn mark_sub_wake_done(t_ns: u64, urgent_stop_progressed: bool) {
        with_active_rec(|rec| {
            rec.t_sub_wake_done_ns = t_ns;
            if urgent_stop_progressed {
                rec.tx_flags |= TX_SUB_WAKE_URGENT_STOP;
                rec.event_class = rec.event_class.escalate(ProbeEventClass::Urgent);
            }
        });
    }

    #[inline]
    pub fn mark_driver_tail_enter() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.tx_flags |= TX_DRIVER_TAIL;
            rec.t_driver_tail_enter_ns = now;
        });
    }

    #[inline]
    pub fn mark_driver_tail_done() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.t_driver_tail_done_ns = now;
        });
    }

    #[inline]
    pub fn mark_feetech_shutdown_proof() {
        with_active_rec(|rec| {
            rec.feetech_shutdown_proof = true;
            rec.skip_reason_bits |= SKIP_FEETECH_SHUTDOWN_PROOF;
        });
    }

    #[inline]
    pub fn mark_budget_expired() {
        with_active_rec(|rec| {
            rec.skip_reason_bits |= SKIP_BUDGET_EXPIRED;
        });
    }

    #[inline]
    pub fn mark_slot_enter(
        core: &crate::supervisor::SupervisorInner,
        step_err: bool,
        post_output_fail: bool,
        stopped_this_release: bool,
        wake_shadow_urgent: bool,
        step_release_flags: u32,
        control_stop: bool,
        progress_tripped: bool,
        no_shadow_window: bool,
    ) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        let cpu_now = thread_cpu_ns();
        SLOT_CPU_START_NS.with(|c| c.set(cpu_now));
        let safe_hold_req = core.sessions.is_safe_hold_requested();
        let estop_latched = core.estop_state.is_latched();
        let shadow_enabled = core.torque_shadow.is_enabled();
        let q_before = core.torque_shadow.pending_len().min(u32::MAX as usize) as u32;
        let is_stopped_state = core.safety.state().is_stopped();

        let mut bits = 0u32;
        if step_err {
            bits |= SKIP_STEP_ERR;
        }
        if post_output_fail {
            bits |= SKIP_POST_OUTPUT_FAILURE;
        }
        if stopped_this_release {
            bits |= SKIP_STOPPED_THIS_RELEASE;
        }
        if wake_shadow_urgent {
            bits |= SKIP_WAKE_SHADOW_URGENT;
        }
        if step_release_flags != 0 {
            bits |= SKIP_RELEASE_FLAGS;
        }
        if control_stop {
            bits |= SKIP_CONTROL_STOP;
        }
        if progress_tripped {
            bits |= SKIP_PROGRESS_TRIPPED;
        }
        if safe_hold_req {
            bits |= SKIP_SAFE_HOLD_REQUESTED;
        }
        if estop_latched {
            bits |= SKIP_ESTOP_LATCHED;
        }
        if no_shadow_window {
            bits |= SKIP_NO_SHADOW_WINDOW;
        }
        if !shadow_enabled {
            bits |= SKIP_SHADOW_DISABLED;
        }

        let prev_hold = ACTIVE_EPISODE_HOLD.with(Cell::get);
        let safe_hold_active = post_output_fail || safe_hold_req || progress_tripped;
        let estop_applied_now =
            (step_release_flags & crate::diagnostics::tick::RELEASE_FLAG_ESTOP_APPLIED) != 0;
        let is_torqued = core.is_torqued;

        with_active_rec(|rec| {
            rec.t_slot_enter_ns = now;
            rec.skip_reason_bits |= bits;
            rec.shadow_queue_depth_before = q_before;
            classify_release_episode(
                rec,
                prev_hold,
                safe_hold_active,
                estop_applied_now,
                estop_latched,
                stopped_this_release,
                is_stopped_state,
                is_torqued,
            );
            let next_hold = next_episode_hold_state(
                rec.event_class,
                prev_hold,
                is_stopped_state,
                is_torqued,
                estop_latched,
            );
            ACTIVE_EPISODE_HOLD.with(|c| c.set(next_hold));
        });
    }

    /// Pure episode classifier separating first-release events (`Stop`, `StopLeaseLoss`, `Estop`,
    /// `SafeHold`) from repeated hold releases (`*_hold`, `repeated_hold = true`).
    #[inline]
    pub(crate) fn classify_release_episode(
        rec: &mut ProbeRecord,
        prev_hold: Option<ProbeEventClass>,
        safe_hold_active: bool,
        estop_applied_now: bool,
        estop_latched: bool,
        stopped_this_release: bool,
        is_stopped_state: bool,
        is_torqued: bool,
    ) {
        if safe_hold_active {
            if prev_hold == Some(ProbeEventClass::SafeHoldHold) {
                rec.event_class = rec.event_class.escalate(ProbeEventClass::SafeHoldHold);
                rec.repeated_hold = true;
            } else {
                rec.event_class = rec.event_class.escalate(ProbeEventClass::SafeHold);
            }
        } else if estop_applied_now {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::Estop);
        } else if estop_latched && rec.event_class != ProbeEventClass::Estop {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::EstopHold);
            rec.repeated_hold = true;
        } else if stopped_this_release {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::Stop);
        } else if is_stopped_state && is_torqued && rec.event_class == ProbeEventClass::Periodic {
            if let Some(hold_cls) = prev_hold {
                rec.event_class = hold_cls;
                rec.repeated_hold = true;
            }
        }
        if rec.event_class.is_event() {
            rec.repeated_hold = false;
        }
    }

    #[inline]
    pub(crate) fn next_episode_hold_state(
        class: ProbeEventClass,
        prev_hold: Option<ProbeEventClass>,
        is_stopped_state: bool,
        is_torqued: bool,
        estop_latched: bool,
    ) -> Option<ProbeEventClass> {
        if let Some(hold_cls) = class.to_hold() {
            Some(hold_cls)
        } else if estop_latched {
            Some(ProbeEventClass::EstopHold)
        } else if is_stopped_state && is_torqued {
            prev_hold
        } else {
            None
        }
    }

    #[inline]
    pub fn phase_start() -> u64 {
        if ACTIVE_ON.with(Cell::get) {
            mono_ns()
        } else {
            0
        }
    }

    #[inline]
    pub fn mark_staging_drain(start_ns: u64, items: usize) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        let n = items.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_staging_drain_ns = rec.shadow_staging_drain_ns.saturating_add(elapsed);
            rec.shadow_staging_drain_items = rec.shadow_staging_drain_items.saturating_add(n);
        });
    }

    #[inline]
    pub fn mark_tap_commit(start_ns: u64, items: usize) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        let n = items.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_tap_commit_ns = rec.shadow_tap_commit_ns.saturating_add(elapsed);
            rec.shadow_tap_commit_items = rec.shadow_tap_commit_items.saturating_add(n);
        });
    }

    #[inline]
    pub fn mark_latch_scan(start_ns: u64, items: u32) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        with_active_rec(|rec| {
            rec.shadow_latch_scan_ns = rec.shadow_latch_scan_ns.saturating_add(elapsed);
            rec.shadow_latch_scan_items = rec.shadow_latch_scan_items.saturating_add(items);
        });
    }

    #[inline]
    pub fn mark_reducer_begin() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        REDUCER_PHASE_START_NS.with(|c| c.set(mono_ns()));
        REDUCER_PHASE_CPU_START_NS.with(|c| c.set(thread_cpu_ns()));
        REDUCER_MAX_ITEM_NS.with(|c| c.set(0));
    }

    #[inline]
    pub fn mark_reducer_item_done(item_start_ns: u64) {
        if item_start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(item_start_ns);
        REDUCER_MAX_ITEM_NS.with(|c| {
            if elapsed > c.get() {
                c.set(elapsed);
            }
        });
    }

    #[inline]
    pub fn mark_reducer_end(processed: usize) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let start = REDUCER_PHASE_START_NS.with(|c| c.replace(0));
        if start == 0 {
            return;
        }
        let wall = mono_ns().saturating_sub(start);
        let cpu = thread_cpu_ns().saturating_sub(REDUCER_PHASE_CPU_START_NS.with(|c| c.replace(0)));
        let max_item = REDUCER_MAX_ITEM_NS.with(|c| c.replace(0));
        let n = processed.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_reducer_ns = rec.shadow_reducer_ns.saturating_add(wall);
            rec.shadow_reducer_cpu_ns = rec.shadow_reducer_cpu_ns.saturating_add(cpu);
            rec.shadow_reducer_items = rec.shadow_reducer_items.saturating_add(n);
            if max_item > rec.shadow_reducer_max_item_ns {
                rec.shadow_reducer_max_item_ns = max_item;
            }
        });
    }

    /// Formats a [`ProbeSnapshot`] as JSON Lines: first line is a metadata header object
    /// (`{"type":"meta", ...}` including `drops`), followed by one JSON record per line.
    pub fn format_jsonl(snap: &ProbeSnapshot) -> String {
        use std::fmt::Write as _;
        let mut out = String::with_capacity(256 + snap.records.len().saturating_mul(512));
        let _ = writeln!(
            out,
            "{{\"type\":\"meta\",\"enabled\":{},\"session_id\":{},\"ring_capacity\":{},\"drops\":{},\"store_evicted\":{},\"total_drained\":{},\"count\":{}}}",
            snap.enabled,
            snap.session_id,
            snap.ring_capacity,
            snap.ring_dropped,
            snap.store_evicted,
            snap.total_drained,
            snap.records.len(),
        );
        for rec in &snap.records {
            if let Ok(line) = serde_json::to_string(rec) {
                out.push_str(&line);
                out.push('\n');
            }
        }
        out
    }
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub use imp::*;

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[path = "probe_shadow.rs"]
mod shadow_ext;
#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub use shadow_ext::*;

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[inline]
pub const fn is_enabled() -> bool {
    false
}

// ---- Compile-to-nothing call-site macros when `rt-probe` feature is off ----

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_session_enter {
    () => {
        $crate::rt_core::probe::ProbeSession::enter()
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_session_enter {
    () => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_phase_start {
    () => {
        $crate::rt_core::probe::phase_start()
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_phase_start {
    () => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_urgent_tx_guard {
    (urgent_if, $cond:expr) => {
        if $crate::rt_core::probe::is_release_active() && ($cond) {
            Some($crate::rt_core::probe::UrgentTxGuard::enter(
                $crate::rt_core::probe::UrgentTxContext::Urgent,
            ))
        } else {
            None
        }
    };
    (protection) => {
        if $crate::rt_core::probe::is_release_active() {
            Some($crate::rt_core::probe::UrgentTxGuard::enter(
                $crate::rt_core::probe::UrgentTxContext::Protection,
            ))
        } else {
            None
        }
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_urgent_tx_guard {
    ($($tt:tt)*) => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_mark {
    (begin_release, $sess:expr, $seq:expr, $period:expr, $sched:expr, $wake:expr, $wskip:expr, $next_plan:expr) => {
        ($sess).begin_release($seq, $period, $sched, $wake, $wskip, $next_plan)
    };
    (finish_release, $sess:expr, $planned:expr, $after:expr, $period:expr) => {
        if ($sess).is_recording() {
            ($sess).finish_release($planned, $after, $period);
        }
    };
    (urgent_accepted, $class:ident) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_urgent_accepted($crate::rt_core::probe::ProbeEventClass::$class);
        }
    };
    (transport_tx_ok) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_transport_tx_ok();
        }
    };
    (tx_refused) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tx_refused();
        }
    };
    (tx_output, $out:expr, $cap_exp:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tick_output($out, $cap_exp);
        }
    };
    (sub_wake_enter, $t:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_sub_wake_enter($t);
        }
    };
    (sub_wake_done, $t:expr, $urgent_progressed:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_sub_wake_done($t, $urgent_progressed);
        }
    };
    (driver_tail_enter) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_driver_tail_enter();
        }
    };
    (driver_tail_done) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_driver_tail_done();
        }
    };
    (feetech_shutdown_proof) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_feetech_shutdown_proof();
        }
    };
    (budget_expired) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_budget_expired();
        }
    };
    (slot_enter, $core:expr, $step_err:expr, $pof:expr, $stopped:expr, $wsu:expr, $rflags:expr, $cstop:expr, $ptrip:expr, $nosw:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_slot_enter($core, $step_err, $pof, $stopped, $wsu, $rflags, $cstop, $ptrip, $nosw);
        }
    };
    (slot_done, $core:expr, $ran:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_slot_done($core, $ran);
        }
    };
    (staging_drain, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_staging_drain($t0, $n);
        }
    };
    (tap_commit, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tap_commit($t0, $n);
        }
    };
    (latch_scan, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_latch_scan($t0, $n);
        }
    };
    (reducer_begin) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_begin();
        }
    };
    (reducer_item_done, $t0:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_item_done($t0);
        }
    };
    (shadow_capture, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_shadow_capture($t0, $n);
        }
    };
    (shadow_release_start, $sh:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_shadow_release_start($sh);
        }
    };
    (reducer_end, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_end($n);
        }
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_mark {
    ($($tt:tt)*) => {{}};
}

pub use crate::__rt_probe_mark as mark;
pub use crate::__rt_probe_phase_start as phase_start;
pub use crate::__rt_probe_session_enter as session_enter;
pub use crate::__rt_probe_urgent_tx_guard as urgent_tx_guard;

#[cfg(all(test, feature = "rt-probe", not(target_arch = "wasm32")))]
#[path = "probe_tests.rs"]
mod tests;

#[cfg(all(test, not(all(feature = "rt-probe", not(target_arch = "wasm32")))))]
#[path = "probe_off_tests.rs"]
mod off_tests;
