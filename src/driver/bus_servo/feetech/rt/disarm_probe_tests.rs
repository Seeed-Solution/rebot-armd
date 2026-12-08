//! Fail-before/pass-after tests for Feetech read-only disarm re-proving on writer-stall teardown.

use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread::Thread;
use std::time::{Duration, Instant};

use axum::extract::State;

use crate::api::rest::get_owner_status;
use crate::driver::bus_servo::FeetechArmDriver;
use crate::driver::rt_contract::testing::arm_executor;
use crate::driver::rt_contract::{ReleaseIo, ReleaseSchedule, RtDriverExt};
use crate::driver::{ArmDriver, RestPoseGateStatus, SHUTDOWN_DISARM_PROOF_WINDOW};
use crate::model::ArmConfig;
use crate::protocol::feetech;
use crate::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use crate::rt_core::safe_hold::SafeHoldControl;
use crate::rt_core::urgent::EstopGate;
use crate::supervisor::PanicDisableOutcome;
use crate::transport::{BoundedIoError, DriverClock, MockClock, Transport, TransportError};
use crate::ArmSupervisor;

use super::super::qualification_test_bus::QualificationBus;
use super::LegacyGoalProof;

const POSITIVE_REPLY_LATENCY: Option<Duration> = Some(Duration::from_micros(300));
type OnReadHook = Arc<dyn Fn(u8) + Send + Sync>;

struct SharedClock {
    mock: MockClock,
    allowed_ns: AtomicU64,
    park_on_sleep: AtomicBool,
    control_thread: OnceLock<Thread>,
}

fn dur_ns(d: Duration) -> u64 { u64::try_from(d.as_nanos()).unwrap_or(u64::MAX) }

impl SharedClock {
    fn new(initial_allowed: Duration) -> Arc<Self> {
        Arc::new(Self {
            mock: MockClock::new(),
            allowed_ns: AtomicU64::new(dur_ns(initial_allowed)),
            park_on_sleep: AtomicBool::new(false),
            control_thread: OnceLock::new(),
        })
    }
    fn mock(&self) -> &MockClock { &self.mock }
    fn unpark_control(&self) { if let Some(t) = self.control_thread.get() { t.unpark(); } }
    fn allow_more(&self, delta: Duration) { self.allowed_ns.fetch_add(dur_ns(delta), Ordering::Release); self.unpark_control(); }
    fn allow_at_least(&self, min_ns: u64) { self.allowed_ns.fetch_max(min_ns, Ordering::AcqRel); self.unpark_control(); }
    fn set_park_on_sleep(&self, park: bool) { self.park_on_sleep.store(park, Ordering::Release); }
}

impl ExecutorClock for SharedClock {
    fn now(&self) -> Instant { self.mock.now() }
    fn now_ns(&self) -> u64 { dur_ns(self.mock.elapsed()) }
    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let _ = self.control_thread.set(std::thread::current());
        loop {
            if stop.load(Ordering::Acquire) { return false; }
            let cur_ns = self.now_ns();
            if cur_ns >= target_ns { return false; }
            if target_ns <= self.allowed_ns.load(Ordering::Acquire) {
                self.mock.advance(Duration::from_nanos(target_ns - cur_ns));
                return true;
            }
            std::thread::park_timeout(Duration::from_millis(1));
        }
    }
    fn sleep(&self, dur: Duration, stop: &AtomicBool) {
        if self.park_on_sleep.load(Ordering::Acquire) && !stop.load(Ordering::Acquire) && !dur.is_zero() {
            std::thread::park_timeout(dur);
        }
        self.mock.advance(dur);
    }
    fn wake(&self) { self.unpark_control(); }
}

struct TestBusHandles {
    bus: Arc<Mutex<QualificationBus>>,
    dropped: Arc<AtomicBool>,
    on_read: Arc<Mutex<Option<OnReadHook>>>,
    panic_next_torque_rx: Arc<AtomicBool>,
}

struct SharedQualificationBus {
    clock: MockClock,
    inner: Arc<Mutex<QualificationBus>>,
    dropped: Arc<AtomicBool>,
    on_read: Arc<Mutex<Option<OnReadHook>>>,
    panic_next_torque_rx: Arc<AtomicBool>,
    panic_armed: AtomicBool,
}

impl Drop for SharedQualificationBus {
    fn drop(&mut self) { self.dropped.store(true, Ordering::Release); }
}

impl SharedQualificationBus {
    fn from_qualification(mut q: QualificationBus, clock: MockClock) -> (Self, TestBusHandles) {
        q.clock = clock.clone();
        let inner = Arc::new(Mutex::new(q));
        let dropped = Arc::new(AtomicBool::new(false));
        let on_read = Arc::new(Mutex::new(None));
        let panic_next_torque_rx = Arc::new(AtomicBool::new(false));
        (
            Self {
                clock, inner: Arc::clone(&inner), dropped: Arc::clone(&dropped),
                on_read: Arc::clone(&on_read), panic_next_torque_rx: Arc::clone(&panic_next_torque_rx),
                panic_armed: AtomicBool::new(false),
            },
            TestBusHandles { bus: inner, dropped, on_read, panic_next_torque_rx },
        )
    }

    fn new_so101(clock: MockClock, reply_latency: Option<Duration>) -> (Self, TestBusHandles) {
        let rest = [0.0f32, -1.94, 1.66, 0.12, 0.0, 0.0];
        let present = rest.map(|q| (2048.0 + q / (std::f32::consts::TAU / 4096.0)).round() as u16);
        let mut q = QualificationBus::new(present, [0; 6]);
        q.min = vec![500; 6];
        q.max = vec![3600; 6];
        q.protection_current = vec![500, 500, 500, 500, 500, 250];
        q.overload_torque = vec![0, 0, 0, 0, 0, 25];
        q.reply_latency = reply_latency;
        Self::from_qualification(q, clock)
    }

    fn maybe_panic_rx(&self, bus: &mut QualificationBus) {
        if self.panic_armed.swap(false, Ordering::AcqRel) {
            bus.rx.clear();
            bus.delayed_reply = None;
            panic!("simulated transport panic during probe RX");
        }
    }
}

impl Transport for SharedQualificationBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(Arc::new(self.clock.clone())) }
    fn supports_bounded_io(&self) -> bool { true }
    fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
    fn tx_wire_budget(&self, len: usize) -> Duration {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).tx_wire_budget(len)
    }
    fn tx_wire_min_time(&self, len: usize) -> Duration {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).tx_wire_min_time(len)
    }
    fn write_bounded_fenced(
        &mut self, packet: &[u8], deadline: Instant, check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if !check() { return Err(BoundedIoError::Fenced); }
        if self.clock.now() > deadline { return Err(BoundedIoError::BudgetExhausted); }
        let is_read = !matches!(packet[4], feetech::INST_SYNC_WRITE | feetech::INST_WRITE);
        let reg = packet[5];
        if is_read && reg == feetech::REG_TORQUE_ENABLE && self.panic_next_torque_rx.swap(false, Ordering::AcqRel) {
            self.panic_armed.store(true, Ordering::Release);
        }
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).write_bounded_fenced(packet, deadline, check)?;
        if is_read {
            if let Some(cb) = self.on_read.lock().unwrap_or_else(|e| e.into_inner()).clone() { cb(reg); }
        }
        Ok(())
    }
    fn try_read_nonblocking(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        let mut bus = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.maybe_panic_rx(&mut bus);
        bus.try_read_nonblocking(out)
    }
    fn read_bounded_fenced(
        &mut self, out: &mut [u8], deadline: Instant, check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        let mut bus = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.maybe_panic_rx(&mut bus);
        bus.read_bounded_fenced(out, deadline, check)
    }
    fn write(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        self.write_bounded_fenced(packet, self.clock.now(), &mut || true).expect("legacy mock write");
        Ok(packet.len())
    }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        Ok(self.try_read_nonblocking(out).expect("legacy mock read"))
    }
    fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
}

fn so101_config() -> ArmConfig { ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap() }

fn make_feetech_driver(bus: SharedQualificationBus, config: &ArmConfig) -> FeetechArmDriver<SharedQualificationBus> {
    FeetechArmDriver::new(bus, (1..=6).collect())
        .with_config(config.feetech.clone().unwrap())
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_feetech_qualification()
}

fn set_silent_axis(bus: &mut QualificationBus, silent_id: u8) {
    bus.drop_read_fn = Some(Box::new(move |id, _, _| id == silent_id));
}

fn seed_idle_rt_driver(
    clock: &MockClock, scheduled: bool, reply_latency: Option<Duration>,
) -> (FeetechArmDriver<SharedQualificationBus>, TestBusHandles) {
    let config = so101_config();
    let (bus, handles) = SharedQualificationBus::new_so101(clock.clone(), reply_latency);
    let mut driver = make_feetech_driver(bus, &config);
    driver.set_estop_gate(EstopGate::new(Arc::new(Default::default()), Arc::new(Default::default())));
    let mut run_rel = |seq: u64| {
        let now = clock.now();
        let cutoff = now + Duration::from_millis(18);
        driver.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 3 });
        if scheduled {
            driver.set_release_schedule(Some(ReleaseSchedule { index: seq, scheduled_at: now, cutoff }));
        }
        driver.service_post_output().unwrap();
        driver.end_release();
    };
    run_rel(1);
    clock.advance(Duration::from_millis(160));
    for seq in 2..=6u64 {
        run_rel(seq);
        clock.advance(Duration::from_millis(20));
    }
    (driver, handles)
}

struct IdleStallFixture {
    supervisor: Arc<ArmSupervisor>,
    handle: Option<RtExecutorHandle>,
    handles: TestBusHandles,
    saw_disarmed_proof: Arc<AtomicBool>,
    tripped: Arc<AtomicBool>,
}

impl Drop for IdleStallFixture {
    fn drop(&mut self) {
        if let Some(handle) = self.handle.take() {
            if self.supervisor.is_detached_safe_hold_active() { let _ = handle.emergency_disable_and_join(); }
            else { handle.stop_and_join(); }
        }
    }
}

async fn run_idle_stall_with_mutation(
    reply_latency: Option<Duration>,
    mutate_before_trip: impl Fn(&mut QualificationBus) + Send + Sync + 'static,
) -> IdleStallFixture {
    let config = so101_config();
    let clock = SharedClock::new(Duration::ZERO);
    let (shared_bus, handles) = SharedQualificationBus::new_so101(clock.mock().clone(), reply_latency);
    let driver = make_feetech_driver(shared_bus, &config);
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, true));
    supervisor.set_lease_enabled(false).await;
    supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();

    let safe_hold_slot: Arc<OnceLock<Arc<SafeHoldControl>>> = Arc::new(OnceLock::new());
    let saw_disarmed_proof = Arc::new(AtomicBool::new(false));
    let tripped = Arc::new(AtomicBool::new(false));
    let (hook_sh, hook_clock, hook_bus, hook_saw, hook_tripped) = (
        Arc::clone(&safe_hold_slot), Arc::clone(&clock), Arc::clone(&handles.bus),
        Arc::clone(&saw_disarmed_proof), Arc::clone(&tripped),
    );

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        after_release_fixture_setup: Some(Arc::new(move |core, _now| {
            if hook_tripped.load(Ordering::Acquire) || !core.cached_disarm_proof_holds() || !core.eligible_for_readonly_disarm_proof() {
                return;
            }
            let Some(ctrl) = hook_sh.get() else { return };
            hook_saw.store(true, Ordering::Release);
            hook_clock.mock().advance(Duration::from_millis(360));
            assert!(!core.cached_disarm_proof_holds(), "disarm proof must expire after 360 ms");
            mutate_before_trip(&mut hook_bus.lock().unwrap_or_else(|e| e.into_inner()));
            hook_clock.set_park_on_sleep(true);
            hook_clock.allow_at_least(hook_clock.now_ns() + dur_ns(Duration::from_millis(100)));
            assert!(ctrl.progress.trip_current_phase_for_test(&core.estop_state, &core.internal_fault_lane));
            hook_tripped.store(true, Ordering::Release);
        })),
        ..PersistTestHooks::default()
    };

    let handle = supervisor
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks)
        .await
        .expect("idle qualified Feetech driver must start on executor");
    safe_hold_slot.set(handle.safe_hold_control()).ok().unwrap();
    clock.allow_more(Duration::from_millis(1_000));

    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        if tripped.load(Ordering::Acquire)
            && (handle.is_exited()
                || (supervisor.is_detached_safe_hold_active() && supervisor.active_safe_hold_control().ticks() >= 1))
        {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    IdleStallFixture { supervisor, handle: Some(handle), handles, saw_disarmed_proof, tripped }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_idle_stall_reproves_disarm_and_exits_without_safe_hold() {
    let mut fx = run_idle_stall_with_mutation(POSITIVE_REPLY_LATENCY, |_| {}).await;
    assert!(fx.saw_disarmed_proof.load(Ordering::Acquire) && fx.tripped.load(Ordering::Acquire));
    let handle = fx.handle.take().unwrap();
    assert!(handle.is_exited() || fx.supervisor.is_detached_safe_hold_active());

    let detached = fx.supervisor.is_detached_safe_hold_active();
    let status = get_owner_status(State(Arc::clone(&fx.supervisor))).await.0;
    let dropped = fx.handles.dropped.load(Ordering::Acquire);
    let estop_latched = fx.supervisor.test_estop_latched();
    let fenced = fx.supervisor.internal_fault_fenced();
    let writes = fx.handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.clone();

    if detached {
        let _ = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join()).await.unwrap();
    } else {
        tokio::task::spawn_blocking(move || handle.stop_and_join()).await.unwrap();
    }

    assert!(!detached, "idle stall must exit cleanly (state={}, reason={:?})", status.safe_hold_state, status.safe_hold_reason);
    assert_eq!(status.safe_hold_state, "exited");
    assert_eq!(status.safe_hold_reason, None);
    assert!(dropped && estop_latched && fenced);
    assert!(writes.is_empty(), "idle stall re-proof must emit zero writes, got: {writes:?}");
}

#[test]
fn feetech_disarm_probe_emits_zero_torque_write_frames() {
    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, true, POSITIVE_REPLY_LATENCY);
    assert!(driver.is_hardware_disarmed_confirmed());

    clock.advance(Duration::from_millis(360));
    assert!(!driver.is_hardware_disarmed_confirmed());

    let (before_reads_len, before_torque_reads): (usize, Vec<usize>) = {
        let g = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
        assert!(g.writes.is_empty());
        let counts = (1..=6u8)
            .map(|id| g.read_counts.get(&(id, feetech::REG_TORQUE_ENABLE)).copied().unwrap_or(0))
            .collect();
        (g.reads.len(), counts)
    };

    assert!(driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.is_hardware_disarmed_confirmed());

    let g = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
    assert!(g.writes.is_empty(), "probe must emit zero writes, got: {:?}", g.writes);
    let mut axis_lens: [HashSet<u8>; 6] = Default::default();
    for &(reg, len, _echo_wire, mask) in &g.reads[before_reads_len..] {
        let wire_bytes = 8 + (mask.count_ones() as usize) * (7 + usize::from(len));
        assert!(wire_bytes <= 56, "exchange wire_bytes {wire_bytes} exceeded 56 (reg={reg:#x}, len={len})");
        if reg == feetech::REG_TORQUE_ENABLE {
            assert!(matches!(len, 3 | 4 | 5 | 6 | 7 | 9), "unexpected TorqueSequence length: {len}");
            for (axis, set) in axis_lens.iter_mut().enumerate() {
                if mask & (1 << axis) != 0 { set.insert(len); }
            }
        }
    }
    for id in 1..=6u8 {
        let axis = usize::from(id - 1);
        let delta = g.read_counts.get(&(id, feetech::REG_TORQUE_ENABLE)).copied().unwrap_or(0) - before_torque_reads[axis];
        assert!(delta >= 2, "servo {id} got {delta} torque reads (expected >= 2)");
        assert!(axis_lens[axis].len() >= 2, "servo {id} must see >= 2 distinct rotating lengths, got {:?}", axis_lens[axis]);
    }
}

#[test]
fn feetech_disarm_probe_non_rt_and_expired_deadline_fail_closed() {
    let clock = MockClock::new();
    let (mut driver, _handles) = seed_idle_rt_driver(&clock, true, POSITIVE_REPLY_LATENCY);
    assert!(driver.is_hardware_disarmed_confirmed());
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() - Duration::from_millis(1)));
    driver.set_rt_mode(false);
    assert!(driver.is_hardware_disarmed_confirmed());
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_torqued_stall_enters_safe_hold() {
    let config = so101_config();
    let clock = SharedClock::new(Duration::ZERO);
    let (shared_bus, handles) = SharedQualificationBus::new_so101(clock.mock().clone(), POSITIVE_REPLY_LATENCY);
    let driver = make_feetech_driver(shared_bus, &config);
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, true));
    supervisor.set_lease_enabled(false).await;
    supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();

    let safe_hold_slot: Arc<OnceLock<Arc<SafeHoldControl>>> = Arc::new(OnceLock::new());
    let (arm_trip, tripped) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    let (hook_sh, hook_clock, hook_arm, hook_tripped) = (
        Arc::clone(&safe_hold_slot), Arc::clone(&clock), Arc::clone(&arm_trip), Arc::clone(&tripped),
    );
    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        after_release_fixture_setup: Some(Arc::new(move |core, _now| {
            if !hook_arm.load(Ordering::Acquire) || hook_tripped.load(Ordering::Acquire) { return; }
            let Some(ctrl) = hook_sh.get() else { return };
            assert!(core.is_torqued && !core.eligible_for_readonly_disarm_proof());
            hook_clock.set_park_on_sleep(true);
            hook_clock.allow_at_least(hook_clock.now_ns() + dur_ns(Duration::from_millis(100)));
            assert!(ctrl.progress.trip_current_phase_for_test(&core.estop_state, &core.internal_fault_lane));
            hook_tripped.store(true, Ordering::Release);
        })),
        ..PersistTestHooks::default()
    };

    let handle = supervisor.start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks).await.unwrap();
    safe_hold_slot.set(handle.safe_hold_control()).ok().unwrap();

    let mut armed = false;
    {
        let arm = arm_executor(&handle);
        tokio::pin!(arm);
        for _ in 0..100 {
            tokio::select! {
                biased;
                () = &mut arm => { armed = true; break; }
                () = tokio::time::sleep(Duration::from_millis(1)) => { clock.allow_more(Duration::from_millis(20)); }
            }
        }
    }
    assert!(armed && handles.bus.lock().unwrap_or_else(|e| e.into_inner()).torque == vec![1; 6]);

    arm_trip.store(true, Ordering::Release);
    clock.allow_more(Duration::from_millis(60));
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        if tripped.load(Ordering::Acquire)
            && supervisor.is_detached_safe_hold_active()
            && supervisor.active_safe_hold_control().ticks() >= 1
        { break; }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    let active = supervisor.is_detached_safe_hold_active();
    let status = get_owner_status(State(Arc::clone(&supervisor))).await.0;
    let was_dropped = handles.dropped.load(Ordering::Acquire);
    let outcome = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join()).await.unwrap();
    assert!(matches!(outcome, PanicDisableOutcome::Confirmed | PanicDisableOutcome::Unconfirmed));
    assert!(active && !was_dropped);
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("teardown_while_energized"));
}

async fn assert_failed_idle_probe_enters_safe_hold(
    mutate: impl Fn(&mut QualificationBus) + Send + Sync + 'static,
) {
    let mut fx = run_idle_stall_with_mutation(POSITIVE_REPLY_LATENCY, mutate).await;
    assert!(fx.saw_disarmed_proof.load(Ordering::Acquire) && fx.tripped.load(Ordering::Acquire));
    let handle = fx.handle.take().unwrap();
    let active = fx.supervisor.is_detached_safe_hold_active();
    let status = get_owner_status(State(Arc::clone(&fx.supervisor))).await.0;
    let was_dropped = fx.handles.dropped.load(Ordering::Acquire);
    let pre_writes = fx.handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.clone();
    let _ = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join()).await.unwrap();

    assert!(active && !was_dropped && pre_writes.is_empty());
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("teardown_while_energized"));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_idle_stall_silent_axis_during_probe_enters_safe_hold() {
    assert_failed_idle_probe_enters_safe_hold(|bus| set_silent_axis(bus, 6)).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_idle_stall_enabled_axis_during_probe_enters_safe_hold() {
    assert_failed_idle_probe_enters_safe_hold(|bus| bus.torque[5] = 1).await;
}

#[test]
fn feetech_disarm_probe_adverse_position_status_fails_closed_without_rest_evidence() {
    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, true, POSITIVE_REPLY_LATENCY);
    driver.set_gripper_index(Some(5));
    clock.advance(Duration::from_millis(360));
    driver.reset_rest_evidence();
    assert!(!driver.is_feedback_valid());

    handles.bus.lock().unwrap_or_else(|e| e.into_inner()).position_alarm = Some(1);
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(!driver.is_hardware_disarmed_confirmed() && driver.feedback_instants()[0].is_none() && !driver.is_feedback_valid());
    assert_ne!(driver.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    assert!(handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.is_empty());

    handles.bus.lock().unwrap_or_else(|e| e.into_inner()).position_alarm = Some(6);
    assert!(driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.is_hardware_disarmed_confirmed() && driver.is_feedback_valid());
    assert_ne!(driver.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    assert!(handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.is_empty());
}

#[test]
fn feetech_disarm_probe_negative_torque_revokes_cached_off_proof() {
    for (axis, bad_val, silent_id) in [(0usize, 1u8, 2u8), (3, 2, 5)] {
        let clock = MockClock::new();
        let (mut driver, handles) = seed_idle_rt_driver(&clock, true, POSITIVE_REPLY_LATENCY);
        assert!(driver.is_hardware_disarmed_confirmed());
        {
            let mut g = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
            g.torque[axis] = bad_val;
            set_silent_axis(&mut g, silent_id);
        }
        assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
        assert!(!driver.is_hardware_disarmed_confirmed());
        assert!(driver.reported_enable[axis].is_none() && driver.last_enable_confirmed[axis].is_none());
        assert!(handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.is_empty());
    }
}

#[test]
fn feetech_disarm_probe_does_not_promote_legacy_goal_proof() {
    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, false, POSITIVE_REPLY_LATENCY);
    let dl = clock.now() + Duration::from_millis(200);
    driver.rt.legacy_goal_proof[0] = LegacyGoalProof::AwaitingReadback { deadline: dl };
    driver.rt.legacy_goal_proof[3] = LegacyGoalProof::AwaitingReadback { deadline: dl };

    handles.bus.lock().unwrap_or_else(|e| e.into_inner()).torque[0] = 1;
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.rt.legacy_goal_proof[0] != LegacyGoalProof::Ready && driver.rt.legacy_goal_proof[3] != LegacyGoalProof::Ready);
    assert!(driver.reported_enable[0].is_none());

    handles.bus.lock().unwrap_or_else(|e| e.into_inner()).torque[0] = 0;
    let dl2 = clock.now() + Duration::from_millis(200);
    for slot in &mut driver.rt.legacy_goal_proof[..6] { *slot = LegacyGoalProof::AwaitingReadback { deadline: dl2 }; }
    assert!(driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.rt.legacy_goal_proof[..6].iter().all(|p| *p == LegacyGoalProof::Unverified));
}

#[test]
fn feetech_disarm_probe_8_axes_and_quarantine_and_cooldown_recovery() {
    let clock = MockClock::new();
    let mut q = QualificationBus::new([2048; 8], [0; 8]);
    q.reply_latency = POSITIVE_REPLY_LATENCY;
    let (bus, handles) = SharedQualificationBus::from_qualification(q, clock.clone());
    let mut driver = FeetechArmDriver::new(bus, (1..=8).collect())
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_feetech_qualification();
    driver.rt_set_mode(true);
    driver.line.mark_reopened();
    assert!(driver.line.is_quarantined() && driver.rt.sequence.next_grouped_len(clock.now()).is_none());

    assert!(driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.is_hardware_disarmed_confirmed() && driver.is_feedback_valid() && !driver.line.is_quarantined());
    assert!(clock.elapsed() <= SHUTDOWN_DISARM_PROOF_WINDOW);
    let g = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
    assert!(g.writes.is_empty());
    for id in 1..=8u8 {
        assert!(g.read_counts.get(&(id, feetech::REG_TORQUE_ENABLE)).copied().unwrap_or(0) >= 2);
        assert!(g.read_counts.get(&(id, feetech::REG_PRESENT_POSITION)).copied().unwrap_or(0) >= 1);
    }
}

#[test]
fn feetech_disarm_probe_unwind_after_attempt_cleans_up_sequence() {
    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, true, POSITIVE_REPLY_LATENCY);
    clock.advance(Duration::from_millis(360));
    handles.panic_next_torque_rx.store(true, Ordering::Release);

    let unwind = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW)
    }));
    assert!(unwind.is_err() && !driver.line.is_in_release() && !driver.line.has_exchange());

    assert!(driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    assert!(driver.is_hardware_disarmed_confirmed());
    assert!(handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.is_empty());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_idle_stall_process_exit_during_probe_yields_and_disables() {
    // Sub-case A: Tight 80 ms ProcessExit arriving ~20 ms into a silent-axis stalled probe
    // cuts the probe short immediately, enters TeardownWhileEnergized SAFE-HOLD, and emits
    // protective torque-off SYNC_WRITE frames within the tight deadline.
    let config = so101_config();
    let clock = SharedClock::new(Duration::ZERO);
    let (shared_bus, handles) = SharedQualificationBus::new_so101(clock.mock().clone(), POSITIVE_REPLY_LATENCY);
    let driver = make_feetech_driver(shared_bus, &config);
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, true));
    supervisor.set_lease_enabled(false).await;
    supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();

    let safe_hold_slot: Arc<OnceLock<Arc<SafeHoldControl>>> = Arc::new(OnceLock::new());
    let (tripped, probe_entered) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    let (hook_sh, hook_clock, hook_bus, hook_on_read, hook_tripped, hook_entered) = (
        Arc::clone(&safe_hold_slot), Arc::clone(&clock), Arc::clone(&handles.bus),
        Arc::clone(&handles.on_read), Arc::clone(&tripped), Arc::clone(&probe_entered),
    );

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        panic_disable_timeout: Some(Duration::from_millis(80)),
        after_release_fixture_setup: Some(Arc::new(move |core, _now| {
            if hook_tripped.load(Ordering::Acquire) || !core.cached_disarm_proof_holds() || !core.eligible_for_readonly_disarm_proof() {
                return;
            }
            let Some(ctrl) = hook_sh.get().cloned() else { return };
            hook_clock.mock().advance(Duration::from_millis(360));
            set_silent_axis(&mut hook_bus.lock().unwrap_or_else(|e| e.into_inner()), 6);
            let (entered, ctrl_cb) = (Arc::clone(&hook_entered), Arc::clone(&ctrl));
            *hook_on_read.lock().unwrap_or_else(|e| e.into_inner()) = Some(Arc::new(move |_| {
                entered.store(true, Ordering::Release);
                if !ctrl_cb.process_exit_requested() { std::thread::sleep(Duration::from_millis(8)); }
            }));
            hook_clock.set_park_on_sleep(true);
            hook_clock.allow_at_least(hook_clock.now_ns() + dur_ns(Duration::from_millis(100)));
            assert!(ctrl.progress.trip_current_phase_for_test(&core.estop_state, &core.internal_fault_lane));
            hook_tripped.store(true, Ordering::Release);
        })),
        ..PersistTestHooks::default()
    };

    let handle = supervisor.start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks).await.unwrap();
    safe_hold_slot.set(handle.safe_hold_control()).ok().unwrap();
    clock.allow_more(Duration::from_millis(1_000));

    let wait_dl = Instant::now() + Duration::from_secs(5);
    while !probe_entered.load(Ordering::Acquire) && Instant::now() < wait_dl {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    assert!(probe_entered.load(Ordering::Acquire), "silent stalled probe never started");
    tokio::time::sleep(Duration::from_millis(20)).await;

    let pe_start = Instant::now();
    let outcome_silent = tokio::task::spawn_blocking(move || {
        handle.emergency_disable_and_join_until(Instant::now() + Duration::from_millis(80))
    }).await.unwrap();
    let pe_elapsed = pe_start.elapsed();
    let status_silent = get_owner_status(State(Arc::clone(&supervisor))).await.0;
    let writes_silent = handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.clone();

    assert!(pe_elapsed < Duration::from_millis(160), "silent probe must yield immediately (elapsed={pe_elapsed:?})");
    assert!(matches!(outcome_silent, PanicDisableOutcome::Confirmed | PanicDisableOutcome::Unconfirmed), "got {outcome_silent:?}");
    assert_eq!(status_silent.safe_hold_state, "exited");
    assert_eq!(status_silent.safe_hold_reason, Some("teardown_while_energized"));
    let emitted_torque_off = writes_silent.iter().any(|pkt| {
        pkt.len() >= 9
            && pkt[4] == feetech::INST_SYNC_WRITE
            && pkt[5] == feetech::REG_TORQUE_ENABLE
            && pkt[7..pkt.len() - 1].chunks_exact(2).all(|row| row[1] == 0)
    });
    assert!(emitted_torque_off, "protective disable must emit torque-off SYNC_WRITE, got: {writes_silent:?}");

    // Sub-case B: ProcessExit arriving right after readable idle probe completes returns Confirmed promptly.
    let mut fx = run_idle_stall_with_mutation(POSITIVE_REPLY_LATENCY, |_| {}).await;
    assert!(fx.saw_disarmed_proof.load(Ordering::Acquire) && fx.tripped.load(Ordering::Acquire));
    let handle_ok = fx.handle.take().unwrap();
    let ok_start = Instant::now();
    let outcome_ok = tokio::task::spawn_blocking(move || {
        handle_ok.emergency_disable_and_join_until(Instant::now() + Duration::from_millis(500))
    }).await.unwrap();
    let ok_elapsed = ok_start.elapsed();
    let status_ok = get_owner_status(State(Arc::clone(&fx.supervisor))).await.0;
    assert_eq!(outcome_ok, PanicDisableOutcome::Confirmed);
    assert!(ok_elapsed < Duration::from_millis(150), "must return Confirmed promptly (elapsed={ok_elapsed:?})");
    assert!(fx.handles.bus.lock().unwrap_or_else(|e| e.into_inner()).writes.is_empty());
    assert!(fx.handles.dropped.load(Ordering::Acquire));
    assert_eq!(status_ok.safe_hold_state, "exited");
    assert_eq!(status_ok.safe_hold_reason, None);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_non_live_cancel_driver_skips_stall_probe_and_enters_safe_hold() {
    use std::sync::atomic::AtomicUsize;
    struct NoLiveCancelDriver {
        probes: Arc<AtomicUsize>,
        stale: Arc<AtomicBool>,
        states: Vec<crate::model::JointState>,
    }
    impl ArmDriver for NoLiveCancelDriver {
        fn enable_state(&self) -> crate::driver::EnableState { crate::driver::EnableState::Disabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn is_hardware_disarmed_confirmed(&self) -> bool { !self.stale.load(Ordering::Acquire) }
        fn probe_hardware_disarmed_until(&mut self, _deadline: Instant) -> bool {
            self.probes.fetch_add(1, Ordering::AcqRel);
            true
        }
        fn read_joint_states(&mut self) -> Result<Vec<crate::model::JointState>, crate::driver::ArmDriverError> {
            Ok(self.states.clone())
        }
        fn read_joint_states_into(&mut self, out: &mut Vec<crate::model::JointState>) -> Result<(), crate::driver::ArmDriverError> {
            out.clear();
            out.extend_from_slice(&self.states);
            Ok(())
        }
        fn set_torque(&mut self, _enabled: bool) -> Result<(), crate::driver::ArmDriverError> { Ok(()) }
        fn write_joint_targets(&mut self, _targets: &[crate::JointTarget]) -> Result<(), crate::driver::ArmDriverError> { Ok(()) }
        fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
        fn rt_ext(&self) -> Option<&dyn crate::driver::rt_contract::RtDriverExt> { Some(self) }
        fn rt_ext_mut(&mut self) -> Option<&mut dyn crate::driver::rt_contract::RtDriverExt> { Some(self) }
        fn tx_ext(&self) -> Option<&dyn crate::driver::BoundedTxExt> { Some(self) }
        fn tx_ext_mut(&mut self) -> Option<&mut dyn crate::driver::BoundedTxExt> { Some(self) }
    }
    impl crate::driver::rt_contract::RtDriverExt for NoLiveCancelDriver {
        fn startup_probe(
            &mut self,
            _deadline: Instant,
            out: &mut [crate::driver::rt_contract::AxisProbe],
        ) -> crate::driver::rt_contract::ProbeReport {
            out.fill(crate::driver::rt_contract::AxisProbe::Answered {
                torque: crate::driver::rt_contract::TorqueReg::Off,
                fault: None,
                mode: None,
                position_fresh: true,
                at: Instant::now(),
            });
            crate::driver::rt_contract::ProbeReport {
                complete: true,
                ..crate::driver::rt_contract::ProbeReport::PASSIVE
            }
        }
        fn rt_io_bounds(&self) -> crate::driver::rt_contract::RtIoBounds {
            crate::driver::rt_contract::RtIoBounds {
                unit: crate::driver::rt_contract::IoUnit::CanFrame,
                max_tx_per_release: 16,
                max_rx_per_release: 16,
                worst_unit_time: Duration::from_micros(500),
                axis_watchdog: None,
                stall_limit: Duration::from_millis(100),
                evidence_reads_required: 1,
                exempt_tx: Default::default(),
            }
        }
        fn begin_release(&mut self, _io: ReleaseIo) {}
        fn service_post_output(&mut self) -> Result<(), crate::driver::ArmDriverError> { Ok(()) }
        fn end_release(&mut self) -> crate::driver::rt_contract::ReleaseIoUsed {
            crate::driver::rt_contract::ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
        }
        fn torque_evidence_into(&self, _out: &mut [crate::driver::rt_contract::TorqueEvidence]) -> usize { 0 }
        fn write_stop_hold(&mut self, _hold: &[crate::JointTarget]) -> Result<crate::driver::rt_contract::StopOutput, crate::driver::ArmDriverError> {
            Ok(crate::driver::rt_contract::StopOutput::Sent { mask: 0 })
        }
        fn read_executor_step2_feedback(
            &mut self, out: &mut Vec<crate::model::JointState>, _deadline: Instant,
        ) -> Option<Result<(u16, bool), crate::driver::ArmDriverError>> {
            out.clear();
            out.extend_from_slice(&self.states);
            Some(Ok((0, false)))
        }
    }
    impl crate::driver::BoundedTxExt for NoLiveCancelDriver {}

    let probes = Arc::new(AtomicUsize::new(0));
    let stale = Arc::new(AtomicBool::new(false));
    let config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    let drv = NoLiveCancelDriver {
        probes: Arc::clone(&probes),
        stale: Arc::clone(&stale),
        states: vec![crate::model::JointState::default(); config.dof],
    };
    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(drv));
    supervisor.set_lease_enabled(false).await;
    let clock = SharedClock::new(Duration::from_millis(50));
    let safe_hold_slot: Arc<OnceLock<Arc<SafeHoldControl>>> = Arc::new(OnceLock::new());
    let tripped = Arc::new(AtomicBool::new(false));
    let (sh_cb, tripped_cb, clock_cb, stale_cb) = (Arc::clone(&safe_hold_slot), Arc::clone(&tripped), Arc::clone(&clock), Arc::clone(&stale));
    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        after_release_fixture_setup: Some(Arc::new(move |core, _now| {
            if tripped_cb.load(Ordering::Acquire) { return; }
            let Some(ctrl) = sh_cb.get() else { return; };
            assert!(core.eligible_for_readonly_disarm_proof());
            stale_cb.store(true, Ordering::Release);
            clock_cb.allow_more(Duration::from_millis(200));
            assert!(ctrl.progress.trip_current_phase_for_test(&core.estop_state, &core.internal_fault_lane));
            tripped_cb.store(true, Ordering::Release);
        })),
        ..PersistTestHooks::default()
    };
    let handle = supervisor.start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks).await.unwrap();
    safe_hold_slot.set(handle.safe_hold_control()).ok().unwrap();
    clock.allow_more(Duration::from_millis(500));

    let dl = Instant::now() + Duration::from_secs(3);
    while !supervisor.is_detached_safe_hold_active() && Instant::now() < dl {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let probe_calls = probes.load(Ordering::Acquire);
    let safe_hold_active = supervisor.is_detached_safe_hold_active();
    let _ = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join_until(Instant::now() + Duration::from_secs(1))).await;
    assert_eq!(probe_calls, 0, "driver without live-cancel capability must never probe on writer stall");
    assert!(safe_hold_active, "driver without live-cancel capability must enter SAFE-HOLD on stale stall");
}

#[test]
fn feetech_disarm_probe_honours_live_deadline_within_one_2ms_slice() {
    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, false, Some(Duration::from_millis(50)));
    let t0 = clock.now();
    clock.advance(Duration::from_millis(360));
    assert!(!driver.is_hardware_disarmed_confirmed());

    // Now simulate a delayed/non-answering bus where live_deadline fires after 6 ms (mid-wait).
    {
        let mut bus = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
        bus.drop_read_fn = Some(Box::new(|_, _, _| true));
    }
    let start_drv = clock.now();
    let start_wall = Instant::now();
    let live_fire_at_drv = start_drv + Duration::from_millis(6);
    let live_deadline = || {
        if clock.now() >= live_fire_at_drv {
            start_wall
        } else {
            start_wall + SHUTDOWN_DISARM_PROOF_WINDOW
        }
    };
    let ok = driver.probe_hardware_disarmed_with_live_deadline(
        start_wall + SHUTDOWN_DISARM_PROOF_WINDOW,
        &live_deadline,
    );
    let elapsed_drv = clock.now().saturating_duration_since(start_drv);
    assert!(!ok);
    assert!(
        elapsed_drv <= Duration::from_millis(6 + 3),
        "probe must honour mid-wait live deadline within one <=2 ms slice (elapsed={elapsed_drv:?}, t0={t0:?})"
    );
}

#[test]
fn feetech_disarm_probe_failure_emits_no_tracing_on_calling_thread() {
    use std::sync::atomic::AtomicUsize;
    struct CountLayer(Arc<AtomicUsize>);
    impl<S: tracing::Subscriber> tracing_subscriber::Layer<S> for CountLayer {
        fn on_event(&self, _event: &tracing::Event<'_>, _ctx: tracing_subscriber::layer::Context<'_, S>) {
            self.0.fetch_add(1, Ordering::AcqRel);
        }
    }
    use tracing_subscriber::layer::SubscriberExt;

    let events = Arc::new(AtomicUsize::new(0));
    let sub = tracing_subscriber::registry().with(CountLayer(Arc::clone(&events)));
    let _guard = tracing::subscriber::set_default(sub);

    let clock = MockClock::new();
    let (mut driver, handles) = seed_idle_rt_driver(&clock, false, POSITIVE_REPLY_LATENCY);
    {
        let mut bus = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
        bus.drop_read_fn = Some(Box::new(|id, _, _| id == 6));
    }
    // 1) Zero-budget failure
    assert!(!driver.probe_hardware_disarmed_until(Instant::now()));
    // 2) Enabled-axis failure
    {
        let mut bus = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
        bus.drop_read_fn = None;
        bus.torque[5] = 1;
    }
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));
    // 3) Adverse position status failure (age past 250 ms feedback window first)
    clock.advance(Duration::from_millis(300));
    {
        let mut bus = handles.bus.lock().unwrap_or_else(|e| e.into_inner());
        bus.torque[5] = 0;
        bus.position_alarm = Some(1);
    }
    assert!(!driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW));

    assert_eq!(
        events.load(Ordering::Acquire),
        0,
        "probe failure path must emit zero synchronous tracing events on the calling thread"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_disarm_probe_accepts_delayed_off_reply_at_3ms_and_10ms() {
    for delay_ms in [3u64, 10] {
        let clock = MockClock::new();
        let (mut driver, _handles) =
            seed_idle_rt_driver(&clock, false, Some(Duration::from_millis(delay_ms)));
        clock.advance(Duration::from_millis(360));
        assert!(!driver.is_hardware_disarmed_confirmed());
        let ok = driver.probe_hardware_disarmed_until(Instant::now() + SHUTDOWN_DISARM_PROOF_WINDOW);
        assert!(ok, "valid OFF reply arriving {delay_ms} ms into wait must be accepted");
        assert!(driver.is_hardware_disarmed_confirmed());
    }
    // End-to-end idle stall on executor with 3 ms reply latency exits disarmed without SAFE-HOLD.
    let mut fx = run_idle_stall_with_mutation(POSITIVE_REPLY_LATENCY, |bus| {
        bus.reply_latency = Some(Duration::from_millis(3));
    }).await;
    assert!(fx.saw_disarmed_proof.load(Ordering::Acquire) && fx.tripped.load(Ordering::Acquire));
    let handle = fx.handle.take().unwrap();
    let status = get_owner_status(State(Arc::clone(&fx.supervisor))).await.0;
    assert!(!fx.supervisor.is_detached_safe_hold_active(), "3ms reply must exit disarmed, not SAFE-HOLD");
    assert_eq!(status.safe_hold_state, "exited");
    assert_eq!(status.safe_hold_reason, None);
    assert!(fx.handles.dropped.load(Ordering::Acquire));
    handle.stop_and_join();
}

#[test]
fn feetech_disarm_probe_inter_exchange_sleep_honours_1ms_deadline() {
    let clock = MockClock::new();
    // Seed with 6 releases so all 7 TorqueSequence lengths are in 150 ms cooldown -> probe enters inter-exchange sleep!
    let (mut driver, _handles) = seed_idle_rt_driver(&clock, false, POSITIVE_REPLY_LATENCY);
    clock.advance(Duration::from_millis(20));
    assert!(driver.is_hardware_disarmed_confirmed());
    // Wait until torque evidence ages (> 100 ms) while at least one length is still in 150 ms cooldown,
    // or age 110 ms so feedback is valid (250 ms) and missing_torque_mask != 0 hits inter-exchange sleep.
    clock.advance(Duration::from_millis(90));
    let start_drv = clock.now();
    let start_wall = Instant::now();
    let fire_at = start_drv + Duration::from_millis(1);
    let live_deadline = || {
        if clock.now() >= fire_at {
            start_wall
        } else {
            start_wall + SHUTDOWN_DISARM_PROOF_WINDOW
        }
    };
    let ok = driver.probe_hardware_disarmed_with_live_deadline(
        start_wall + SHUTDOWN_DISARM_PROOF_WINDOW,
        &live_deadline,
    );
    let elapsed = clock.now().saturating_duration_since(start_drv);
    assert!(!ok);
    assert!(
        elapsed <= Duration::from_millis(1 + 2),
        "inter-exchange sleep must honour 1 ms live deadline within ~1 ms + <=2 ms slice (elapsed={elapsed:?})"
    );
}
