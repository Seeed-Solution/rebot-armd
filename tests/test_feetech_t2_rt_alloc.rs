//! Allocation and I/O accounting across the Feetech executor release phases.

use std::alloc::{GlobalAlloc, Layout};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{
    ExemptTxClass, IoUnit, ReleaseIo, StopOutput, TorqueEvidence, TorqueReg,
};
use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DisableProtectiveReason, FeetechArmDriver, JointTarget,
    RestPoseGateStatus, StoppedDisableGate, TorqueOutcome, TorqueProgress, TxBatchOutcome,
};
use armd::protocol::feetech::*;
use armd::rt_core::urgent::EstopGate;
use armd::transport::{BoundedIoError, DriverClock, MockClock, Transport, TransportError};

fn matching_rest_envelope(arm_joints: [usize; armd::rt_core::mailbox::MAX_DOF], arm_joints_len: usize, rest_positions: [f32; armd::rt_core::mailbox::MAX_DOF], tolerance: f32) -> armd::driver::RestPoseEnvelope {
    let mut envelope = armd::driver::RestPoseEnvelope::from_config(&armd::model::ArmConfig::default());
    envelope.has_resting_pose = true;
    envelope.policy_valid = true;
    envelope.arm_joints = arm_joints;
    envelope.arm_joints_len = arm_joints_len;
    envelope.rest_positions = rest_positions;
    envelope.position_tolerances.fill(tolerance);
    envelope.max_total_deviation = tolerance * arm_joints_len as f32 + 0.001;
    envelope.max_velocities.fill(100.0);
    envelope.has_support_torque_limits = false;
    envelope.has_support_load_limits = false;
    envelope
}

thread_local! {
    static HEAP: Cell<Option<(usize, usize)>> = const { Cell::new(None) };
}

struct CountingAllocator;

const TIMED_ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

fn track(allocated: usize, freed: usize) {
    let _ = HEAP.try_with(|counts| {
        if let Some((old_alloc, old_free)) = counts.get() {
            counts.set(Some((old_alloc + allocated, old_free + freed)));
        }
    });
}

// SAFETY: all operations delegate to TimedAlloc with their original arguments. The
// tracking cell has no destructor and never allocates.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        track(1, 0);
        unsafe { TIMED_ALLOC.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        track(1, 0);
        unsafe { TIMED_ALLOC.alloc_zeroed(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        track(0, 1);
        unsafe { TIMED_ALLOC.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        track(1, 1);
        unsafe { TIMED_ALLOC.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

fn no_alloc<R>(f: impl FnOnce() -> R) -> R {
    struct StopCounting;
    impl Drop for StopCounting {
        fn drop(&mut self) {
            HEAP.set(None);
        }
    }

    HEAP.set(Some((0, 0)));
    let guard = StopCounting;
    let result = f();
    let counts = HEAP.get();
    drop(guard);
    assert_eq!(counts, Some((0, 0)));
    result
}

#[derive(Default)]
struct Clock {
    inner: MockClock,
    #[cfg(feature = "testing")]
    executor: Option<Arc<dyn armd::rt_core::executor::ExecutorClock>>,
    sleeps: AtomicUsize,
}

impl DriverClock for Clock {
    fn clock_id(&self) -> u64 {
        self.inner.clock_id()
    }

    fn now(&self) -> Instant {
        #[cfg(feature = "testing")]
        if let Some(executor) = &self.executor {
            self.inner.advance(executor.now().saturating_duration_since(self.inner.now()));
        }
        self.inner.now()
    }

    fn sleep(&self, duration: Duration) {
        self.sleeps.fetch_add(1, Ordering::Relaxed);
        self.inner.advance(duration);
    }

    fn yield_now(&self) {}
}

const ID: u8 = 1;
const AXES: usize = 6;
const RELEASE_PERIOD: Duration = Duration::from_millis(20);

struct RegisterBus {
    regs: [[u8; 128]; AXES],
    silent_mask: u8,
    ignore_writes_mask: u8,
    ignore_disable_mask: u8,
    ignored_disable_pose_delta_steps: u16,
    silent_after_disable_mask: u8,
    echo: bool,
    bytes: [u8; 256],
    used: usize,
    attempted: u16,
    sent: u16,
    goals: u16,
    goals_by_axis: [u16; AXES],
    reads: u64,
    register_writes: u16,
    flushes: u16,
    stop_during_prepare: bool,
    stop_before_disable: Option<armd::rt_core::urgent::StopRequests>,
    fail_legacy_relock: Option<u8>,
    ignored_relocks: u8,
    relock_attempts: u16,
    lock_readbacks: [u16; 2],
    pose_reads: u64,
    explicit_enables: u16,
    disables: u16,
    last_torque_len: u8,
    stale_torque_len: Option<u8>,
    torque_lengths: [u8; 2],
    torque_length_count: usize,
    torque_error: [u8; AXES],
    position_error: [u8; AXES],
    short_register: Option<u8>,
    omit_goal_echo: bool,
    delay_goal_return: Option<Duration>,
    delay_next_torque: Option<Duration>,
    /// Axes whose present position alternates by one step on every read (a loaded servo).
    present_jitter_mask: u8,
    jitter_phase: bool,
    rx_ready_at: Option<Instant>,
    read_chunk: Option<usize>,
    scheduled_trace: [(u8, u8, u8, usize); 4],
    scheduled_trace_len: Option<usize>,
    recovery_cutoff: Option<Instant>,
}

impl RegisterBus {
    fn new(echo: bool) -> Self {
        let mut bus = Self {
            regs: [[0; 128]; AXES],
            silent_mask: 0,
            ignore_writes_mask: 0,
            ignore_disable_mask: 0,
            ignored_disable_pose_delta_steps: 0,
            silent_after_disable_mask: 0,
            echo,
            bytes: [0; 256],
            used: 0,
            attempted: 0,
            sent: 0,
            goals: 0,
            goals_by_axis: [0; AXES],
            reads: 0,
            register_writes: 0,
            flushes: 0,
            stop_during_prepare: false,
            stop_before_disable: None,
            fail_legacy_relock: None,
            ignored_relocks: 0,
            relock_attempts: 0,
            lock_readbacks: [0; 2],
            pose_reads: 0,
            explicit_enables: 0,
            disables: 0,
            last_torque_len: 0,
            stale_torque_len: None,
            torque_lengths: [0; 2],
            torque_length_count: 0,
            torque_error: [0; AXES],
            position_error: [0; AXES],
            short_register: None,
            omit_goal_echo: false,
            delay_goal_return: None,
            delay_next_torque: None,
            present_jitter_mask: 0,
            jitter_phase: false,
            rx_ready_at: None,
            read_chunk: None,
            scheduled_trace: [(0, 0, 0, 0); 4],
            scheduled_trace_len: None,
            recovery_cutoff: None,
        };
        for regs in &mut bus.regs {
            regs[usize::from(REG_PRESENT_POSITION_L)..][..2]
                .copy_from_slice(&2048u16.to_le_bytes());
            regs[usize::from(REG_PRESENT_VOLTAGE)] = 50;
            regs[usize::from(REG_PRESENT_TEMPERATURE)] = 30;
        }
        bus
    }

    fn push(&mut self, bytes: &[u8]) {
        self.bytes[self.used..self.used + bytes.len()].copy_from_slice(bytes);
        self.used += bytes.len();
    }

    fn pull(&mut self, out: &mut [u8]) -> usize {
        let read_exchange = self.scheduled_trace_len.is_some_and(|len| {
            len != 0 && self.scheduled_trace[len - 1].0 == INST_SYNC_READ
        });
        let chunk = if read_exchange { self.read_chunk } else { None };
        let count = self.used.min(out.len()).min(chunk.unwrap_or(usize::MAX));
        out[..count].copy_from_slice(&self.bytes[..count]);
        self.bytes.copy_within(count..self.used, 0);
        self.used -= count;
        count
    }

    fn status(&mut self, id: u8, params: &[u8]) {
        self.status_with_error(id, params, 0);
    }

    fn status_with_error(&mut self, id: u8, params: &[u8], error: u8) {
        let length = u8::try_from(params.len() + 2).unwrap();
        self.push(&[0xff, 0xff, id, length, error]);
        self.push(params);
        self.push(&[calculate_checksum(id, length, error, params)]);
    }

    fn read_regs(&mut self, id: u8, reg: u8, count: u8) {
        let axis = usize::from(id - ID);
        if self.present_jitter_mask & (1 << axis) != 0 && reg <= REG_PRESENT_POSITION_L {
            if axis == self.present_jitter_mask.trailing_zeros() as usize {
                self.jitter_phase = !self.jitter_phase;
            }
            let present = usize::from(REG_PRESENT_POSITION_L);
            let raw = u16::from_le_bytes([self.regs[axis][present], self.regs[axis][present + 1]]);
            let raw = if self.jitter_phase { raw + 1 } else { raw - 1 };
            self.regs[axis][present..][..2].copy_from_slice(&raw.to_le_bytes());
        }
        let silent = if self.disables == 0 {
            self.silent_mask
        } else {
            self.silent_mask | self.silent_after_disable_mask
        };
        if silent & (1 << axis) != 0 {
            return;
        }
        self.reads += 1;
        if reg == REG_PRESENT_POSITION_L && count == 8 {
            self.pose_reads += 1;
        }
        if reg == REG_LOCK && count == 1 {
            self.lock_readbacks[usize::from(self.regs[axis][usize::from(REG_LOCK)])] += 1;
        }
        if reg == REG_TORQUE_ENABLE && self.torque_length_count < self.torque_lengths.len() {
            self.torque_lengths[self.torque_length_count] = count;
            self.torque_length_count += 1;
        }
        if reg == REG_TORQUE_ENABLE {
            self.last_torque_len = count;
            if let Some(stale_len) = self.stale_torque_len.take() {
                self.status(id, &[1; 10][..usize::from(stale_len)]);
            }
        }
        let mut data = [0; 20];
        let count = usize::from(count);
        data[..count].copy_from_slice(&self.regs[axis][usize::from(reg)..][..count]);
        let error = if reg == REG_TORQUE_ENABLE {
            self.torque_error[axis]
        } else if reg == REG_PRESENT_POSITION {
            self.position_error[axis]
        } else {
            0
        };
        self.status_with_error(id, &data[..count], error);
    }

    fn write_regs(&mut self, id: u8, addr: u8, data: &[u8]) {
        self.register_writes += 1;
        if addr == REG_LOCK && data == [1] {
            self.relock_attempts += 1;
            if self.ignored_relocks != 0 {
                self.ignored_relocks -= 1;
                return;
            }
        }
        if addr == REG_TORQUE_ENABLE {
            match data {
                [0] => self.disables += 1,
                [1] => self.explicit_enables += 1,
                _ => panic!("unexpected torque write {data:?}"),
            }
        }
        let axis = usize::from(id - ID);
        if self.ignore_writes_mask & (1 << axis) != 0 {
            return;
        }
        let regs = &mut self.regs[axis];
        if addr == REG_TORQUE_ENABLE && data == [0] && self.ignore_disable_mask & (1 << axis) != 0 {
            let present = &mut regs[usize::from(REG_PRESENT_POSITION)..][..2];
            let raw = u16::from_le_bytes(present.try_into().unwrap());
            present.copy_from_slice(&(raw + self.ignored_disable_pose_delta_steps).to_le_bytes());
            return;
        }
        let first = usize::from(addr);
        regs[first..first + data.len()].copy_from_slice(data);
        // A6/B4 observed that GOAL_POSITION writes energize an off servo.
        let goal = usize::from(REG_GOAL_POSITION_L);
        if first <= goal && first + data.len() > goal + 1 {
            self.goals += 1;
            self.goals_by_axis[axis] += 1;
            regs[usize::from(REG_TORQUE_ENABLE)] = 1;
            let position = [regs[goal], regs[goal + 1]];
            regs[usize::from(REG_PRESENT_POSITION_L)..][..2].copy_from_slice(&position);
        }
    }

    fn receive(&mut self, packet: &[u8]) {
        self.sent += 1;
        let omit_echo = self.omit_goal_echo
            && packet.get(4..6) == Some(&[INST_SYNC_WRITE, REG_GOAL_POSITION]);
        if self.echo && !omit_echo {
            self.push(packet);
        }
        let [0xff, 0xff, id, length, op, ..] = *packet else {
            panic!("invalid packet header");
        };
        assert_eq!(usize::from(length) + 4, packet.len());
        let params = &packet[5..packet.len() - 1];
        if let Some(next) = self.scheduled_trace_len.as_mut() {
            self.scheduled_trace[*next] = (op, params[0], params[1], packet.len());
            *next += 1;
        }
        assert_eq!(
            calculate_checksum(id, length, op, params),
            packet[packet.len() - 1]
        );
        let known_id = |id| (ID..ID + AXES as u8).contains(&id);
        match (op, params) {
            (INST_SYNC_READ, [reg, count, ids @ ..]) => {
                for &id in ids.iter().filter(|&&id| known_id(id)) {
                    self.read_regs(id, *reg, *count);
                }
            }
            (INST_READ, [reg, count]) if known_id(id) => self.read_regs(id, *reg, *count),
            (INST_SYNC_WRITE, [reg, width, payload @ ..]) => {
                for entry in payload.chunks_exact(usize::from(*width) + 1) {
                    if known_id(entry[0]) {
                        self.write_regs(entry[0], *reg, &entry[1..]);
                    }
                }
            }
            (INST_WRITE, [reg, data @ ..]) if known_id(id) => {
                self.write_regs(id, *reg, data);
                if self.silent_mask & (1 << (id - ID)) == 0 {
                    self.status(id, &[]);
                }
            }
            (INST_WRITE, [reg, data @ ..]) if id == BROADCAST_ID => {
                for id in ID..ID + AXES as u8 {
                    self.write_regs(id, *reg, data);
                }
            }
            (INST_PING, []) if known_id(id) => {
                if self.silent_mask & (1 << (id - ID)) == 0 {
                    self.status(id, &[]);
                }
            }
            _ => panic!("unsupported bus packet {packet:?}"),
        }
    }
}

#[derive(Clone)]
struct Bus {
    clock: Arc<Clock>,
    wire: Arc<Mutex<RegisterBus>>,
    abort: Arc<AtomicBool>,
}

impl Bus {
    fn new(echo: bool) -> Self {
        Self {
            clock: Arc::new(Clock::default()),
            wire: Arc::new(Mutex::new(RegisterBus::new(echo))),
            abort: Arc::new(AtomicBool::new(false)),
        }
    }

    fn observed(&self) -> (u16, u16, u16, u64) {
        let bus = self.wire.lock().unwrap();
        (bus.attempted, bus.sent, bus.goals, bus.reads)
    }

    fn release(&self, seq: u64, tx_remaining: u16, rx_remaining: u16) -> ReleaseIo {
        ReleaseIo {
            release_seq: seq,
            tx_cutoff: self.clock.now() + Duration::from_millis(12),
            rx_remaining,
            tx_remaining,
        }
    }
}

impl Transport for Bus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.clock.clone())
    }

    fn supports_bounded_io(&self) -> bool {
        true
    }

    fn write_bounded_fenced(
        &mut self,
        packet: &[u8],
        deadline: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        let mut bus = self.wire.lock().unwrap();
        bus.attempted += 1;
        if deadline.saturating_duration_since(self.clock.now()) < self.tx_wire_budget(packet.len())
        {
            return Err(BoundedIoError::BudgetExhausted);
        }
        if std::mem::take(&mut bus.stop_during_prepare) {
            self.abort.store(true, Ordering::SeqCst);
        }
        if packet.get(4..6) == Some(&[INST_SYNC_WRITE, REG_TORQUE_ENABLE]) {
            if let Some(stop) = bus.stop_before_disable.take() {
                stop.request();
            }
        }
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        if let Some(cutoff) = bus.recovery_cutoff {
            assert!(self.clock.now() < cutoff, "recovery TX at or after cutoff");
            assert_eq!(bus.used, 0, "recovery TX with previous exchange still on the wire");
        }
        if bus.short_register.is_some() && bus.short_register == packet.get(5).copied() {
            bus.short_register = None;
            let written = packet.len() - 1;
            if bus.echo {
                bus.push(&packet[..written]);
            }
            return Err(BoundedIoError::ShortWrite { written });
        }
        if packet[4] == INST_SYNC_READ && packet[5] == REG_TORQUE_ENABLE {
            if let Some(delay) = bus.delay_next_torque.take() {
                bus.rx_ready_at = Some(self.clock.now() + delay);
            }
        }
        bus.receive(packet);
        if packet.get(4..6) == Some(&[INST_SYNC_WRITE, REG_GOAL_POSITION]) {
            if let Some(delay) = bus.delay_goal_return.take() {
                self.clock.inner.advance(delay);
            }
        }
        Ok(())
    }

    fn read_bounded(&mut self, out: &mut [u8], deadline: Instant) -> Result<usize, BoundedIoError> {
        if self.clock.now() >= deadline {
            return Ok(0);
        }
        let count = self.try_read_nonblocking(out)?;
        if count == 0 {
            let wake = self
                .wire
                .lock()
                .unwrap()
                .rx_ready_at
                .map_or(deadline, |at| at.min(deadline));
            self.clock
                .inner
                .advance(wake.saturating_duration_since(self.clock.now()));
            if self.clock.now() < deadline {
                return self.try_read_nonblocking(out);
            }
        }
        Ok(count)
    }

    fn read_bounded_fenced(
        &mut self,
        out: &mut [u8],
        deadline: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        self.read_bounded(out, deadline)
    }

    fn try_read_nonblocking(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        let mut wire = self.wire.lock().unwrap();
        if wire.rx_ready_at.is_some_and(|at| self.clock.now() < at) {
            return Ok(0);
        }
        wire.rx_ready_at = None;
        let count = wire.pull(out);
        if wire.scheduled_trace_len.is_some() && count != 0 {
            self.clock.inner.advance(Duration::from_micros(count as u64 * 10));
        }
        Ok(count)
    }

    fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
        self.wire.lock().unwrap().used = 0;
        Ok(())
    }

    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }

    fn read(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        let count = self.try_read_nonblocking(out)?;
        if count == 0 {
            self.clock.inner.advance(Duration::from_millis(1));
        }
        Ok(count)
    }

    fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
        let mut wire = self.wire.lock().unwrap();
        if let [0xff, 0xff, id, 4, INST_WRITE, REG_LOCK, 1, _] = data {
            if wire.fail_legacy_relock == Some(*id) {
                wire.fail_legacy_relock = None;
                return Err(TransportError::Timeout);
            }
        }
        wire.receive(data);
        Ok(data.len())
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        self.wire.lock().unwrap().flushes += 1;
        Ok(())
    }

    fn clear_input_buffer(&mut self) {
        self.wire.lock().unwrap().used = 0;
    }
}

fn driver(bus: &Bus, echo: bool) -> FeetechArmDriver<Bus> {
    driver_with_ids(bus, echo, vec![ID])
}

fn driver_with_ids(bus: &Bus, echo: bool, ids: Vec<u8>) -> FeetechArmDriver<Bus> {
    let mut driver = FeetechArmDriver::new(bus.clone(), ids)
        .with_calibrated(true)
        .with_tx_echo(Some(echo));
    driver.set_estop_gate(EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    driver.set_abort_flag(bus.abort.clone());
    driver.set_rt_mode(true);
    driver
}

#[test]
fn zero_grant_cannot_even_attempt_feetech_io() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let mut states = Vec::with_capacity(1);
    let io = bus.release(1, 0, 0);
    let target = [JointTarget::position(0.2)];

    let used = no_alloc(|| {
        driver.rt_ext_mut().unwrap().begin_release(io);
        let _ = driver
            .rt_ext_mut()
            .unwrap()
            .read_executor_step2_feedback(&mut states, io.tx_cutoff)
            .unwrap();
        let output = driver.write_joint_targets_bounded(&target);
        assert!(!matches!(output, Ok(TxBatchOutcome::Complete)));
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        driver.rt_ext_mut().unwrap().end_release()
    });

    assert_eq!((used.rx, used.tx), (0, 0));
    assert_eq!(bus.observed(), (0, 0, 0, 0));
    assert_eq!(
        bus.wire.lock().unwrap().regs[0][usize::from(REG_TORQUE_ENABLE)],
        0
    );
}

#[test]
fn feetech_release_phases_meter_wire_attempts_without_allocating() {
    for echo in [false, true] {
        let bus = Bus::new(echo);
        let mut driver = driver(&bus, echo);
        let mut states = Vec::with_capacity(1);
        let target = [JointTarget::position(0.2)];
        let rt = driver.rt_ext().unwrap();
        let bounds = rt.rt_io_bounds();
        assert_eq!(bounds.unit, IoUnit::SerialTransaction);
        assert_eq!((rt.min_tx_per_release(), bounds.max_tx_per_release), (3, 3));
        assert_eq!(bounds.max_rx_per_release, 64);
        assert_eq!(bounds.worst_unit_time, Duration::from_micros(3500));
        assert_eq!(bounds.stall_limit, Duration::from_millis(100));
        assert_eq!(bounds.axis_watchdog, None);
        assert_eq!(bounds.evidence_reads_required, 2);
        let protective = bounds.exempt_tx[ExemptTxClass::ProtectiveDisable as usize];
        assert_eq!(protective.max_attempts, 1);
        assert!(protective.may_cross_cutoff);

        let mut rx_units = 0;
        let mut transition_done = false;
        let mut fenced = false;
        let mut motion_sent = false;
        let mut evidence = [TorqueEvidence::UNKNOWN; 1];
        for seq in 1..=20 {
            let io = bus.release(seq, 3, 64);
            let before = bus.observed();
            let used = no_alloc(|| {
                driver.rt_ext_mut().unwrap().begin_release(io);
                driver
                    .rt_ext_mut()
                    .unwrap()
                    .read_executor_step2_feedback(&mut states, io.tx_cutoff)
                    .unwrap()
                    .unwrap();
                assert_eq!(bus.observed(), before, "intake is RX only");
                if seq == 2 {
                    assert!(driver.is_feedback_valid());
                    assert!(matches!(
                        driver.begin_torque_budgeted(true, 64).unwrap(),
                        TorqueProgress::Pending { .. }
                    ));
                }
                if seq > 2 && !transition_done {
                    transition_done = matches!(
                        driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(),
                        TorqueProgress::Done(TorqueOutcome::Confirmed)
                    );
                }
                let rt = driver.rt_ext().unwrap();
                assert_eq!(rt.torque_evidence_into(&mut evidence), 1);

                if transition_done && !fenced {
                    assert_eq!((evidence[0].state, evidence[0].reads), (TorqueReg::On, 2));
                    assert!(evidence[0].request_seq > evidence[0].last_torque_tx_seq);
                    let before_output = bus.observed();
                    let usage = rt.metered_release_usage().unwrap();
                    bus.wire.lock().unwrap().stop_during_prepare = true;
                    assert!(matches!(
                        driver.write_joint_targets_bounded(&target),
                        Err(ArmDriverError::EstopInhibited)
                    ));
                    let after_output = bus.observed();
                    assert_eq!(after_output.0, before_output.0 + 1);
                    assert_eq!(after_output.1, before_output.1);
                    assert_eq!(after_output.2, before_output.2);
                    assert_eq!(
                        driver.rt_ext().unwrap().metered_release_usage().unwrap().1,
                        usage.1 + 1
                    );
                    bus.abort.store(false, Ordering::SeqCst);
                    fenced = true;
                } else if fenced {
                    assert!(matches!(
                        driver.write_joint_targets_bounded(&target).unwrap(),
                        TxBatchOutcome::Complete
                    ));
                    assert_eq!(bus.observed().2, before.2 + 1);
                    let last_torque_tx = evidence[0].last_torque_tx_seq;
                    driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
                    assert_eq!(evidence[0].reads, 0);
                    assert!(evidence[0].last_torque_tx_seq > last_torque_tx);
                    motion_sent = true;
                }
                driver.rt_ext_mut().unwrap().service_post_output().unwrap();
                driver.rt_ext_mut().unwrap().end_release()
            });
            let after = bus.observed();
            assert_eq!(used.tx, after.0 - before.0, "each TX attempt is metered");
            assert!(used.tx <= 3);
            assert!(used.rx <= 64);
            rx_units += u32::from(used.rx);
            if motion_sent {
                break;
            }
            bus.clock.inner.advance(RELEASE_PERIOD);
        }

        assert!(
            motion_sent,
            "two readbacks must permit a later ordinary output"
        );
        assert!(rx_units > 0, "reply processing must charge RX");
        let wire = bus.wire.lock().unwrap();
        assert_eq!(wire.torque_lengths, [3, 4]);
        assert_eq!(wire.regs[0][usize::from(REG_TORQUE_ENABLE)], 1);
        assert_eq!(wire.flushes, 0);
        assert_eq!(bus.clock.sleeps.load(Ordering::Relaxed), 0);
    }
}

#[test]
fn implicit_enable_and_protective_disable_each_need_two_fresh_readbacks() {
    let bus = Bus::new(true);
    bus.wire.lock().unwrap().torque_error[0] = 0x20; // overload
    let mut driver = driver(&bus, true);
    let mut states = Vec::with_capacity(1);
    let mut evidence = [TorqueEvidence::UNKNOWN; 1];
    let mut begin = false;
    let mut enabled = false;
    let mut first_on_seq = 0;

    for seq in 1..=20 {
        let io = bus.release(seq, 3, 64);
        no_alloc(|| {
            driver.rt_ext_mut().unwrap().begin_release(io);
            driver
                .rt_ext_mut()
                .unwrap()
                .read_executor_step2_feedback(&mut states, io.tx_cutoff)
                .unwrap()
                .unwrap();
            if seq == 2 {
                assert!(driver.is_feedback_valid());
                assert!(matches!(
                    driver.begin_torque_budgeted(true, 64).unwrap(),
                    TorqueProgress::Pending { .. }
                ));
                begin = true;
            }
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
            driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
            if begin {
                let progress = driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
                match evidence[0].reads {
                    0 => assert!(matches!(progress, TorqueProgress::Pending { .. })),
                    1 => {
                        assert_eq!(evidence[0].state, TorqueReg::On);
                        assert!(matches!(progress, TorqueProgress::Pending { .. }));
                        first_on_seq = evidence[0].request_seq;
                    }
                    2 => {
                        assert_eq!(driver.motor_status[0], 0x20);
                        assert!(matches!(
                            progress,
                            TorqueProgress::Done(TorqueOutcome::Confirmed)
                        ));
                        assert!(evidence[0].request_seq > first_on_seq);
                        enabled = true;
                    }
                    reads => panic!("unexpected read count {reads}"),
                }
            }
            driver.rt_ext_mut().unwrap().end_release();
        });
        if enabled {
            break;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(enabled && first_on_seq != 0);
    {
        let wire = bus.wire.lock().unwrap();
        let goal = usize::from(REG_GOAL_POSITION_L);
        assert_eq!(&wire.regs[0][goal..goal + 2], &2048u16.to_le_bytes());
        assert_eq!(wire.goals, 1);
        assert_eq!(wire.explicit_enables, 0);
        assert_eq!(wire.regs[0][usize::from(REG_TORQUE_ENABLE)], 1);
        assert_eq!(wire.torque_lengths, [3, 4]);
    }

    bus.clock.inner.advance(RELEASE_PERIOD);
    bus.wire.lock().unwrap().torque_error[0] = 0x04; // overheat
    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    let target = [JointTarget::position(0.2)];
    let mut expired = bus.release(21, 0, 64);
    expired.tx_cutoff = bus.clock.now() - Duration::from_millis(1);
    let before = bus.observed();
    no_alloc(|| {
        driver.rt_ext_mut().unwrap().begin_release(expired);
        assert!(matches!(
            driver.begin_disable_torque_budgeted(kind, 64).unwrap(),
            TorqueProgress::Pending { .. }
        ));
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        assert_eq!(evidence[0].reads, 0);
        assert!(evidence[0].last_torque_tx_seq > evidence[0].request_seq);
        for _ in 0..2 {
            assert!(matches!(
                driver
                    .poll_torque_budgeted(bus.clock.now() + RELEASE_PERIOD, 64)
                    .unwrap(),
                TorqueProgress::Pending { .. }
            ));
            assert!(!matches!(
                driver.write_joint_targets_bounded(&target).unwrap(),
                TxBatchOutcome::Complete
            ));
            driver
                .rt_ext_mut()
                .unwrap()
                .write_stop_hold(&target)
                .unwrap();
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        }
        let used = driver.rt_ext_mut().unwrap().end_release();
        assert_eq!(used.tx, 1);
    });
    let after = bus.observed();
    assert_eq!(after, (before.0 + 1, before.1 + 1, 1, before.3));
    {
        let mut wire = bus.wire.lock().unwrap();
        assert_eq!(wire.disables, 1);
        assert_eq!(wire.regs[0][usize::from(REG_TORQUE_ENABLE)], 0);
        // Delayed On status from the read before protective Off.
        wire.stale_torque_len = Some(4);
    }

    let mut first_off = None;
    let mut disabled = false;
    for seq in 22..=30 {
        bus.clock.inner.advance(RELEASE_PERIOD);
        let io = bus.release(seq, 3, 64);
        no_alloc(|| {
            driver.rt_ext_mut().unwrap().begin_release(io);
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
            driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
            let progress = driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
            let wire = bus.wire.lock().unwrap();
            assert_eq!(wire.goals, 1);
            assert_eq!(wire.regs[0][usize::from(REG_TORQUE_ENABLE)], 0);
            match evidence[0].reads {
                // A foreign length leaves the active read open for its own reply.
                0 => assert!(matches!(progress, TorqueProgress::Pending { .. })),
                1 => {
                    assert_eq!(evidence[0].state, TorqueReg::Off);
                    assert!(evidence[0].request_seq > evidence[0].last_torque_tx_seq);
                    assert!(matches!(progress, TorqueProgress::Pending { .. }));
                    first_off = Some((wire.last_torque_len, evidence[0].request_seq));
                }
                2 => {
                    assert_eq!(driver.motor_status[0], 0x04);
                    assert_eq!(evidence[0].state, TorqueReg::Off);
                    assert!(evidence[0].request_seq > evidence[0].last_torque_tx_seq);
                    assert!(matches!(
                        progress,
                        TorqueProgress::Done(TorqueOutcome::Confirmed)
                    ));
                    let (first_len, first_seq) = first_off.unwrap();
                    assert_ne!(wire.last_torque_len, first_len);
                    assert!(evidence[0].request_seq > first_seq);
                    disabled = true;
                }
                reads => panic!("unexpected read count {reads}"),
            }
            drop(wire);
            driver.rt_ext_mut().unwrap().end_release();
        });
        if disabled {
            break;
        }
    }
    assert!(disabled);
    assert_eq!(bus.wire.lock().unwrap().stale_torque_len, None);
}

#[test]
fn abort_enable_before_post_output_cancels_measured_goal_without_stamp_change() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let io = bus.release(1, 3, 64);
    driver.rt_ext_mut().unwrap().begin_release(io);
    driver.rt_ext_mut().unwrap().service_post_output().unwrap();
    driver.rt_ext_mut().unwrap().end_release();
    bus.clock.inner.advance(RELEASE_PERIOD);

    let io = bus.release(2, 3, 64);
    let mut states = Vec::with_capacity(1);
    no_alloc(|| {
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver
            .rt_ext_mut()
            .unwrap()
            .read_executor_step2_feedback(&mut states, io.tx_cutoff)
            .unwrap()
            .unwrap();
        assert!(driver.is_feedback_valid());
        assert!(matches!(
            driver.begin_torque_budgeted(true, 64).unwrap(),
            TorqueProgress::Pending { .. }
        ));
        driver.abort_enable();
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        assert!(matches!(
            driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Unconfirmed)
        ));
        driver.rt_ext_mut().unwrap().end_release();
    });
    let wire = bus.wire.lock().unwrap();
    assert_eq!(wire.goals, 0);
    assert_eq!(wire.explicit_enables, 0);
    assert_eq!(wire.regs[0][usize::from(REG_TORQUE_ENABLE)], 0);
}

#[test]
fn five_axes_confirm_off_while_sixth_stays_silent_and_energized() {
    let bus = Bus::new(true);
    let torque = usize::from(REG_TORQUE_ENABLE);
    {
        let mut wire = bus.wire.lock().unwrap();
        for regs in &mut wire.regs {
            regs[torque] = 1;
        }
        wire.silent_mask = 1 << (AXES - 1);
        wire.ignore_writes_mask = wire.silent_mask;
    }
    let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
    let io = bus.release(1, 0, 64);
    driver.rt_ext_mut().unwrap().begin_release(io);
    driver.rt_ext_mut().unwrap().end_release();
    bus.clock.inner.advance(Duration::from_millis(150));

    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    let mut evidence = [TorqueEvidence::UNKNOWN; AXES];
    let mut partial = false;
    let mut expired = false;
    for seq in 2..=30 {
        let io = bus.release(seq, 3, 64);
        no_alloc(|| {
            driver.rt_ext_mut().unwrap().begin_release(io);
            if seq == 2 {
                assert!(matches!(
                    driver.begin_disable_torque_budgeted(kind, 64).unwrap(),
                    TorqueProgress::Pending { .. }
                ));
            }
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
            let progress = driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
            assert_eq!(
                driver.rt_ext().unwrap().torque_evidence_into(&mut evidence),
                AXES
            );
            partial |= evidence[..AXES - 1].iter().all(|axis| {
                axis.state == TorqueReg::Off
                    && axis.reads == 2
                    && axis.request_seq > axis.last_torque_tx_seq
            });
            assert_eq!(evidence[AXES - 1].state, TorqueReg::Unknown);
            assert_eq!(evidence[AXES - 1].reads, 0);
            match progress {
                TorqueProgress::Pending { .. } => {}
                TorqueProgress::Done(TorqueOutcome::Unconfirmed) => expired = true,
                other => panic!("a silent axis cannot confirm the disable: {other:?}"),
            }
            let used = driver.rt_ext_mut().unwrap().end_release();
            assert!(used.tx <= 4);
            assert!(used.rx <= 64);
        });
        if expired {
            break;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(
        partial,
        "five axes must confirm without the silent sixth axis"
    );
    assert!(expired, "the six-axis job must expire unconfirmed");
    assert!(evidence[..AXES - 1]
        .iter()
        .all(|axis| axis.state == TorqueReg::Off));
    let wire = bus.wire.lock().unwrap();
    assert_eq!(wire.goals, 0);
    assert!(wire.regs[..AXES - 1].iter().all(|regs| regs[torque] == 0));
    assert_eq!(wire.regs[AXES - 1][torque], 1);
}

#[test]
fn unavailable_stop_hold_stalls_at_one_hundred_milliseconds() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let hold = [JointTarget::position(0.2)];
    for (seq, elapsed) in [(1, 0), (2, 99), (3, 100)] {
        let io = bus.release(seq, 0, 0);
        no_alloc(|| {
            let rt = driver.rt_ext_mut().unwrap();
            rt.begin_release(io);
            assert_eq!(
                rt.write_stop_hold(&hold).unwrap(),
                if elapsed == 100 {
                    StopOutput::Stalled { axis: 0 }
                } else {
                    StopOutput::Deferred { unsent_mask: 1 }
                }
            );
            let used = rt.end_release();
            assert_eq!((used.tx, used.rx), (0, 0));
        });
        if elapsed == 0 {
            bus.clock.inner.advance(Duration::from_millis(99));
        } else if elapsed == 99 {
            bus.clock.inner.advance(Duration::from_millis(1));
        }
    }
    assert_eq!(bus.observed(), (0, 0, 0, 0));
}

#[test]
fn changed_stop_hold_invalidates_rest_window_for_same_release_requested_off() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let torque = usize::from(REG_TORQUE_ENABLE);
    let goal = usize::from(REG_GOAL_POSITION_L);
    let mut states = Vec::with_capacity(1);
    let mut enabled = false;
    let mut exercised = false;
    for seq in 1..=30 {
        let io = bus.release(seq, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver
            .rt_ext_mut()
            .unwrap()
            .read_executor_step2_feedback(&mut states, io.tx_cutoff)
            .unwrap()
            .unwrap();
        if seq == 2 {
            assert!(driver.is_feedback_valid());
            let mut rest_positions = [0.0; armd::rt_core::mailbox::MAX_DOF];
            rest_positions[0] = states[0].position;
            driver.set_stopped_disable_gate(StoppedDisableGate {
                safety_stopped: Arc::new(AtomicBool::new(true)),
                has_resting_pose: true,
                arm_joints: [0; armd::rt_core::mailbox::MAX_DOF],
                arm_joints_len: 1,
                rest_positions,
                rest_pose_tolerance_rad: 0.05,
            });
            driver.set_rest_envelope(matching_rest_envelope(
                [0; armd::rt_core::mailbox::MAX_DOF],
                1,
                rest_positions,
                0.05,
            ));
            assert!(matches!(
                driver.begin_torque_budgeted(true, 64).unwrap(),
                TorqueProgress::Pending { .. }
            ));
        } else if seq > 2 && !enabled {
            enabled = matches!(
                driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            );
        }

        if enabled && driver.rest_pose_gate_status() == RestPoseGateStatus::Confirmed {
            let started_at = bus.clock.now();
            let kind = DisableKind::DisableRequested { started_at };
            let ctx = armd::driver::ext::RequestedDisableContext {
                key: armd::driver::ext::RequestedDisableOpKey {
                    owner_generation: 1,
                    op_seq: 1,
                },
                attempt_id: 1,
                logical_started_at: started_at,
                attempt_started_at: started_at,
                owner_epoch: 1,
                lease_gen: None,
                stop_gen: Some(0),
                park: None,
            };
            let hold = [JointTarget::position(states[0].position + 0.2)];
            driver.tx_ext_mut().unwrap().set_requested_disable_context(Some(ctx));
            assert!(matches!(
                driver.begin_disable_torque_budgeted(kind, 64).unwrap(),
                TorqueProgress::Pending { .. }
            ));
            driver.tx_ext_mut().unwrap().set_requested_disable_context(None);
            assert_eq!(
                driver.rt_ext_mut().unwrap().write_stop_hold(&hold).unwrap(),
                StopOutput::Sent { mask: 1 }
            );
            assert_ne!(
                driver.rest_pose_gate_status(),
                RestPoseGateStatus::Confirmed
            );
            driver.tx_ext_mut().unwrap().set_requested_disable_context(Some(ctx));
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
            driver.tx_ext_mut().unwrap().set_requested_disable_context(None);
            let wire = bus.wire.lock().unwrap();
            assert_eq!(wire.goals, 2);
            assert_ne!(&wire.regs[0][goal..goal + 2], &2048u16.to_le_bytes());
            assert_eq!(wire.disables, 0);
            assert_eq!(wire.regs[0][torque], 1);
            exercised = true;
        } else {
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        }
        driver.rt_ext_mut().unwrap().end_release();
        if exercised {
            break;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(
        exercised,
        "enabled fixture must establish a confirmed rest window"
    );
}

#[test]
fn tick_retries_commissioning_relock_and_waits_for_lock_readback_before_enable() {
    let bus = Bus::new(false);
    let lock = usize::from(REG_LOCK);
    let torque = usize::from(REG_TORQUE_ENABLE);
    {
        let mut wire = bus.wire.lock().unwrap();
        let regs = &mut wire.regs[0];
        let model = usize::from(REG_MODEL_L);
        regs[model..model + 2].copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
        let max_angle = usize::from(REG_MAX_ANGLE_LIMIT_L);
        regs[max_angle..max_angle + 2].copy_from_slice(&4095u16.to_le_bytes());
        regs[usize::from(REG_RETURN_DELAY)] = 1;
        regs[lock] = 1;
        wire.fail_legacy_relock = Some(ID);
        wire.ignored_relocks = 1;
    }
    let mut driver = FeetechArmDriver::new(bus.clone(), vec![ID])
        .with_calibrated(true)
        .with_tx_echo(Some(false));
    assert!(matches!(
        driver.configure_servos(),
        Err(ArmDriverError::Transport(TransportError::Timeout))
    ));
    {
        let wire = bus.wire.lock().unwrap();
        assert!(
            wire.fail_legacy_relock.is_none(),
            "commissioning reached failed cleanup"
        );
        assert_eq!(wire.regs[0][lock], 0);
        assert_eq!(wire.regs[0][torque], 0);
        assert_eq!(wire.goals, 0);
    }

    driver.set_estop_gate(EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    driver.set_abort_flag(bus.abort.clone());
    driver.set_rt_mode(true);
    let mut states = Vec::with_capacity(1);
    let mut pose_reads_at_enable = 0;
    let mut pose_polled_with_debt = false;
    let mut preseeded = false;
    for seq in 1..=27 {
        let io = bus.release(seq, 3, 64);
        no_alloc(|| {
            driver.rt_ext_mut().unwrap().begin_release(io);
            driver
                .rt_ext_mut()
                .unwrap()
                .read_executor_step2_feedback(&mut states, io.tx_cutoff)
                .unwrap()
                .unwrap();
            if seq == 2 {
                assert!(driver.is_feedback_valid());
                let before = bus.observed();
                pose_reads_at_enable = bus.wire.lock().unwrap().pose_reads;
                assert!(matches!(
                    driver.begin_torque_budgeted(true, 64).unwrap(),
                    TorqueProgress::Pending { .. }
                ));
                assert_eq!(bus.observed(), before, "begin enable must perform no I/O");
            }
            // Relock and pose polling proceed without polling the enable operation.
            driver.rt_ext_mut().unwrap().service_post_output().unwrap();
            let wire = bus.wire.lock().unwrap();
            if seq >= 2 && wire.lock_readbacks[1] == 0 {
                pose_polled_with_debt |= wire.pose_reads > pose_reads_at_enable;
                assert_eq!(wire.goals, 0);
                assert_eq!(wire.regs[0][torque], 0);
            }
            if wire.goals != 0 {
                assert_eq!(wire.goals, 1);
                assert_eq!(wire.relock_attempts, 2);
                assert!(wire.lock_readbacks[0] >= 1);
                assert!(wire.lock_readbacks[1] >= 1);
                assert_eq!(wire.regs[0][lock], 1);
                assert_eq!(wire.regs[0][torque], 1);
                preseeded = true;
            }
            drop(wire);
            driver.rt_ext_mut().unwrap().end_release();
        });
        if preseeded {
            break;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(pose_polled_with_debt);
    assert!(
        preseeded,
        "successful relock verification must unblock enable"
    );
}

#[test]
fn silent_relock_axis_cannot_starve_peer_relock_or_pose_polling() {
    let bus = Bus::new(false);
    let lock = usize::from(REG_LOCK);
    let torque = usize::from(REG_TORQUE_ENABLE);
    {
        let mut wire = bus.wire.lock().unwrap();
        for regs in &mut wire.regs[..2] {
            let model = usize::from(REG_MODEL_L);
            regs[model..model + 2].copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
            let max_angle = usize::from(REG_MAX_ANGLE_LIMIT_L);
            regs[max_angle..max_angle + 2].copy_from_slice(&4095u16.to_le_bytes());
            regs[usize::from(REG_RETURN_DELAY)] = 1;
            regs[lock] = 1;
        }
    }
    let mut driver = FeetechArmDriver::new(bus.clone(), vec![ID, ID + 1])
        .with_calibrated(true)
        .with_tx_echo(Some(false));
    for failed_id in [ID, ID + 1] {
        bus.wire.lock().unwrap().fail_legacy_relock = Some(failed_id);
        assert!(matches!(
            driver.configure_servos(),
            Err(ArmDriverError::Transport(TransportError::Timeout))
        ));
        let wire = bus.wire.lock().unwrap();
        assert!(wire.fail_legacy_relock.is_none());
        assert_eq!(wire.regs[usize::from(failed_id - ID)][lock], 0);
    }
    {
        let mut wire = bus.wire.lock().unwrap();
        assert_eq!((wire.regs[0][lock], wire.regs[1][lock]), (0, 0));
        wire.silent_mask = 0b01;
        wire.ignore_writes_mask = 0b01;
    }

    driver.set_estop_gate(EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    driver.set_abort_flag(bus.abort.clone());
    driver.set_rt_mode(true);
    let mut states = Vec::with_capacity(2);
    let mut pose_reads_after_relock = None;
    let mut progressed = false;
    for seq in 1..=40 {
        let io = bus.release(seq, 3, 64);
        no_alloc(|| {
            let rt = driver.rt_ext_mut().unwrap();
            rt.begin_release(io);
            rt.read_executor_step2_feedback(&mut states, io.tx_cutoff)
                .unwrap()
                .unwrap();
            rt.service_post_output().unwrap();
            rt.end_release();
        });
        {
            let wire = bus.wire.lock().unwrap();
            assert_eq!(wire.regs[0][lock], 0);
            assert_eq!((wire.goals, wire.explicit_enables), (0, 0));
            assert_eq!((wire.regs[0][torque], wire.regs[1][torque]), (0, 0));
            if wire.lock_readbacks[1] != 0 {
                // Only the responsive axis can produce this readback or a pose reply.
                assert_eq!(wire.regs[1][lock], 1);
                let baseline = *pose_reads_after_relock.get_or_insert(wire.pose_reads);
                progressed = wire.pose_reads >= baseline + 2
                    && driver
                        .fresh_measured_position_for(1, RELEASE_PERIOD * 3)
                        .is_some();
            }
        }
        if progressed {
            break;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(
        pose_reads_after_relock.is_some(),
        "peer relock must be verified"
    );
    assert!(progressed, "peer pose polling must continue after relock");
    assert!(driver
        .fresh_measured_position_for(0, RELEASE_PERIOD * 3)
        .is_none());
}

#[cfg(feature = "testing")]
#[path = "mit_support/scripted_clock.rs"]
mod scripted_clock;

#[path = "feetech_t2_rt_regressions/mod.rs"]
mod regressions;

#[test]
fn supervisor_latches_full_bounded_driver_fault_without_allocating() {
    use armd::safety::{BoundedFaultReason, FaultKind, FaultReason, SafetyState, SAFETY_LOG_TEXT_CAPACITY};
    use armd::supervisor::SupervisorInner;

    struct FaultDriver(&'static str, usize);

    impl ArmDriver for FaultDriver {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
            Ok(vec![armd::model::JointState::default(); self.1])
        }

        fn read_joint_states_into(&mut self, out: &mut Vec<armd::model::JointState>) -> Result<(), ArmDriverError> {
            out.clear();
            out.resize(self.1, armd::model::JointState::default());
            Ok(())
        }

        fn feedback_all_within(&self, dof: usize, _: Duration) -> bool {
            dof == self.1
        }

        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            out.clear();
            out.resize(self.1, Some(Duration::ZERO));
        }

        fn is_feedback_valid(&self) -> bool {
            true
        }

        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }

        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
            panic!("fault test does not change torque")
        }

        fn check_hardware_status(&self) -> Result<(), ArmDriverError> {
            Err(ArmDriverError::ProtocolStatic(self.0))
        }
    }

    let latch = |cause: &'static str| {
        let config = armd::ArmConfig::rebot_dm();
        let driver = FaultDriver(cause, config.dof);
        let mut inner = SupervisorInner::new(config).with_driver(Box::new(driver));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        no_alloc(|| inner.tick_control(0.02));
        let detail = inner.safety.latched_fault_detail(FaultKind::Other).unwrap();
        assert_eq!(detail.code, armd::FaultCode::HardwareFault);
        let BoundedFaultReason::Other(message) = detail.reason else {
            panic!("expected a formatted driver fault");
        };
        assert_eq!(inner.safety.fault().unwrap().message, message);
        let SafetyState::Fault(FaultReason::Other(legacy_message)) = inner.safety.state() else {
            panic!("expected a formatted legacy safety state");
        };
        assert_eq!(legacy_message, &message.to_string());
        message
    };

    let prefix = "x".repeat(250 - "Protocol error: ".len() - "cause A".len());
    let cause_a = format!("{prefix}cause A").leak();
    let cause_b = format!("{prefix}cause B").leak();
    let a = latch(cause_a);
    let b = latch(cause_b);
    assert_eq!(a.as_str().len(), 250);
    assert_eq!(&a.as_str()[..192], &b.as_str()[..192]);
    assert_eq!(a.to_string(), format!("Protocol error: {cause_a}"));
    assert_eq!(b.to_string(), format!("Protocol error: {cause_b}"));

    let long = latch("x".repeat(SAFETY_LOG_TEXT_CAPACITY).leak());
    assert_eq!(long.as_str().len(), SAFETY_LOG_TEXT_CAPACITY);
    assert!(long.is_truncated());
    assert_eq!(long.to_string(), format!("{}…", long.as_str()));
}

#[test]
fn feetech_disarm_probe_zero_alloc() {
    use armd::driver::rt_contract::RtDriverExt;
    let bus = Bus::new(false);
    let mut driver = driver_with_ids(&bus, false, (ID..ID + AXES as u8).collect());
    let now = bus.clock.inner.now();
    driver.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: now + Duration::from_millis(18),
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.service_post_output().unwrap();
    driver.end_release();
    bus.clock.inner.advance(Duration::from_millis(360));
    assert!(!driver.is_hardware_disarmed_confirmed());

    let ok = no_alloc(|| {
        driver.probe_hardware_disarmed_until(
            Instant::now() + armd::driver::SHUTDOWN_DISARM_PROOF_WINDOW,
        )
    });
    assert!(ok, "idle Feetech disarm probe must succeed with zero heap allocations");
    assert!(driver.is_hardware_disarmed_confirmed());

    bus.clock.inner.advance(Duration::from_millis(360));
    bus.wire.lock().unwrap().silent_mask = 1 << 5;
    let fail = no_alloc(|| {
        driver.probe_hardware_disarmed_until(
            Instant::now() + armd::driver::SHUTDOWN_DISARM_PROOF_WINDOW,
        )
    });
    assert!(!fail, "silent-axis Feetech disarm probe must fail closed with zero heap allocations");
}
