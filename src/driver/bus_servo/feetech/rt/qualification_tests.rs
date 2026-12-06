use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use crate::driver::rt_contract::{AxisProbe, ProbeReport};
use crate::model::{FeetechSetting, FeetechSettingMismatch};
use crate::rt_core::executor::{executor_admission, AdmissionRefusal};
use crate::transport::{DriverClock, MockClock};

use super::*;

struct QualificationBus {
    clock: MockClock,
    present: Vec<u16>,
    goal: Vec<u16>,
    drop_goal_row: Option<u8>,
    position_alarm: Option<u8>,
    speed: Vec<u16>,
    /// (axis, steps) added to that axis' present position on every position read.
    drift: Option<(usize, u16)>,
    min: Vec<u16>,
    max: Vec<u16>,
    offset: Vec<u16>,
    protection_current: Vec<u16>,
    overload_torque: Vec<u8>,
    mode: Vec<u8>,
    reply_delay: Duration,
    reply_latency: Option<Duration>,
    short_goal_write: bool,
    torque_after_short_write: Option<Vec<u8>>,
    rx: Vec<u8>,
    last_range_reply: Vec<u8>,
    replay_range_reply: bool,
    drop_read: Option<(u8, u8)>,
    drop_read_once: Option<(u8, u8)>,
    truncate_read_once: Option<(u8, u8)>,
    delay_next_range_reply: Option<Duration>,
    delayed_reply: Option<(Instant, Vec<u8>)>,
    reads: Vec<(u8, u8, usize, u8)>,
    writes: Vec<Vec<u8>>,
    live_motion_writes: Option<Arc<AtomicUsize>>,
    torque: Vec<u8>,
}

impl QualificationBus {
    fn new<const N: usize>(present: [u16; N], mode: [u8; N]) -> Self {
        Self {
            clock: MockClock::default(),
            present: present.to_vec(),
            goal: vec![0; N],
            drop_goal_row: None,
            position_alarm: None,
            speed: vec![0; N],
            drift: None,
            min: vec![856; N],
            max: vec![3000; N],
            offset: vec![42; N],
            protection_current: vec![500; N],
            overload_torque: vec![0; N],
            mode: mode.to_vec(),
            reply_delay: Duration::ZERO,
            reply_latency: None,
            short_goal_write: false,
            torque_after_short_write: None,
            rx: Vec::new(),
            last_range_reply: Vec::new(),
            replay_range_reply: false,
            drop_read: None,
            drop_read_once: None,
            truncate_read_once: None,
            delay_next_range_reply: None,
            delayed_reply: None,
            reads: Vec::new(),
            writes: Vec::new(),
            live_motion_writes: None,
            torque: vec![0; N],
        }
    }

    fn queue_reply(&mut self, id: u8, register: u8, size: u8) {
        if self.drop_read == Some((id, register)) {
            return;
        }
        if self.drop_read_once == Some((id, register)) {
            self.drop_read_once = None;
            return;
        }
        let axis = usize::from(id - 1);
        let mut params = [0; 10];
        match register {
            feetech::REG_MODEL_L => {
                params[..2].copy_from_slice(&feetech::EXPECTED_MODEL_STS3215.to_le_bytes());
            }
            feetech::REG_MIN_ANGLE_LIMIT_L => {
                params[..2].copy_from_slice(&self.min[axis].to_le_bytes());
                params[2..4].copy_from_slice(&self.max[axis].to_le_bytes());
            }
            feetech::REG_HOMING_OFFSET_L => {
                params[..2].copy_from_slice(&self.offset[axis].to_le_bytes());
                params[2] = self.mode[axis];
            }
            feetech::REG_PROTECTION_CURRENT_L => {
                params[..2].copy_from_slice(&self.protection_current[axis].to_le_bytes());
                params[3..5].copy_from_slice(&self.offset[axis].to_le_bytes());
                params[5] = self.mode[axis];
                params[8] = self.overload_torque[axis];
            }
            feetech::REG_PRESENT_POSITION => {
                if let Some((moving, steps)) = self.drift.filter(|&(moving, _)| moving == axis) {
                    self.present[moving] += steps;
                }
                params[..2].copy_from_slice(&self.present[axis].to_le_bytes());
                params[2..4].copy_from_slice(&self.speed[axis].to_le_bytes());
            }
            feetech::REG_GOAL_POSITION => {
                assert_eq!(size, 2);
                params[..2].copy_from_slice(&self.goal[axis].to_le_bytes());
            }
            feetech::REG_TORQUE_ENABLE => params[0] = self.torque[axis],
            _ => panic!("unexpected register {register:#x}"),
        }
        let params = &params[..usize::from(size)];
        if register == feetech::REG_MIN_ANGLE_LIMIT_L && self.replay_range_reply {
            self.rx.extend_from_slice(&self.last_range_reply);
            self.replay_range_reply = false;
        }
        let status = if register == feetech::REG_PRESENT_POSITION && self.position_alarm == Some(id) {
            0x20 // Overload
        } else {
            0
        };
        let start = self.rx.len();
        self.rx.extend_from_slice(&[0xff, 0xff, id, size + 2, status]);
        self.rx.extend_from_slice(params);
        self.rx.push(feetech::calculate_checksum(id, size + 2, status, params));
        if register == feetech::REG_MIN_ANGLE_LIMIT_L {
            self.last_range_reply.clear();
            self.last_range_reply.extend_from_slice(&self.rx[start..]);
            if let Some(delay) = self.delay_next_range_reply.take() {
                self.delayed_reply = Some((self.clock.now() + delay, self.rx.split_off(start)));
            }
        }
        if self.truncate_read_once == Some((id, register)) {
            self.truncate_read_once = None;
            self.rx.truncate(start + 4);
        }
    }
}

impl Transport for QualificationBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        if self.live_motion_writes.is_some() {
            None
        } else {
            Some(Arc::new(self.clock.clone()))
        }
    }

    fn supports_bounded_io(&self) -> bool {
        true
    }
    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }
    fn tx_wire_budget(&self, len: usize) -> Duration {
        if self.reply_latency.is_some() {
            self.tx_wire_min_time(len) + Duration::from_micros(700)
        } else {
            Duration::ZERO
        }
    }
    fn tx_wire_min_time(&self, len: usize) -> Duration {
        Duration::from_micros(len as u64 * 10)
    }

    fn write_bounded_fenced(
        &mut self,
        packet: &[u8],
        _: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        if matches!(packet[4], feetech::INST_SYNC_WRITE | feetech::INST_WRITE) {
            if matches!(packet[5], feetech::REG_GOAL_POSITION | feetech::REG_TORQUE_ENABLE) {
                if let Some(writes) = &self.live_motion_writes {
                    writes.fetch_add(1, Ordering::Relaxed);
                }
            }
            let goal_write = packet[5] == feetech::REG_GOAL_POSITION;
            let short = goal_write && self.short_goal_write;
            // Conservatively model complete rows as applied when a partial
            // transfer stops within the last goal row.
            let written = if short { packet.len() - 2 } else { packet.len() };
            self.writes.push(packet[..written].to_vec());
            if goal_write {
                let rows_end = if short { written } else { written - 1 };
                for row in packet[7..rows_end].chunks_exact(3) {
                    let axis = usize::from(row[0] - 1);
                    self.torque[axis] = 1; // STS3215 goal writes enable torque.
                    if self.drop_goal_row == Some(row[0]) {
                        self.drop_goal_row = None;
                    } else {
                        self.goal[axis] = u16::from_le_bytes([row[1], row[2]]);
                    }
                }
            } else if packet[5] == feetech::REG_TORQUE_ENABLE {
                if packet[4] == feetech::INST_SYNC_WRITE {
                    assert_eq!(packet[6], 1);
                    for row in packet[7..packet.len() - 1].chunks_exact(2) {
                        self.torque[usize::from(row[0] - 1)] = row[1];
                    }
                } else {
                    self.torque[usize::from(packet[2] - 1)] = packet[6];
                }
            }
            if short {
                self.torque_after_short_write = Some(self.torque.clone());
                return Err(BoundedIoError::ShortWrite { written });
            }
            return Ok(());
        }
        let ids = if packet[4] == feetech::INST_SYNC_READ {
            &packet[7..packet.len() - 1]
        } else {
            &packet[2..3]
        };
        let (register, size) = (packet[5], packet[6]);
        // Include full request echo when checking the protocol's exchange size.
        self.reads.push((
            register,
            size,
            2 * packet.len() + ids.len() * (usize::from(size) + 6),
            ids.iter().fold(0, |mask, &id| mask | 1 << (id - 1)),
        ));
        let start = self.rx.len();
        for &id in ids {
            self.queue_reply(id, register, size);
        }
        if let Some(latency) = self.reply_latency {
            let reply = self.rx.split_off(start);
            if !reply.is_empty() {
                assert!(self.delayed_reply.is_none(), "overlapping exchanges");
                let tx_end = self.clock.now() + self.tx_wire_min_time(packet.len());
                let complete_at = tx_end + latency + self.tx_wire_min_time(reply.len());
                self.delayed_reply = Some((complete_at, reply));
            }
        }
        Ok(())
    }

    fn try_read_nonblocking(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        if self
            .delayed_reply
            .as_ref()
            .is_some_and(|(at, _)| *at <= self.clock.now())
        {
            let (_, bytes) = self.delayed_reply.take().unwrap();
            self.rx.extend(bytes);
        }
        let n = out.len().min(self.rx.len());
        if n != 0 {
            self.clock.advance(self.reply_delay);
        }
        out[..n].copy_from_slice(&self.rx[..n]);
        self.rx.drain(..n);
        Ok(n)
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
        if self.rx.is_empty() {
            if let Some((at, _)) = &self.delayed_reply {
                if *at < deadline {
                    self.clock
                        .advance(at.saturating_duration_since(self.clock.now()));
                    return self.try_read_nonblocking(out);
                }
            }
            self.clock
                .advance(deadline.saturating_duration_since(self.clock.now()));
            return if check() {
                Ok(0)
            } else {
                Err(BoundedIoError::Fenced)
            };
        }
        self.try_read_nonblocking(out)
    }

    fn write(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        self.write_bounded_fenced(packet, self.clock.now(), &mut || true)
            .expect("legacy fake write");
        Ok(packet.len())
    }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        Ok(self.try_read_nonblocking(out).expect("legacy fake read"))
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }
}

fn qualified<const N: usize>(
    present: [u16; N],
    mode: [u8; N],
) -> FeetechArmDriver<QualificationBus> {
    let mut driver = FeetechArmDriver::new(
        QualificationBus::new(present, mode),
        (1..=N as u8).collect(),
    )
    .with_calibrated(true)
    .with_tx_echo(Some(false))
    .with_feetech_qualification();
    driver.set_estop_gate(crate::rt_core::urgent::EstopGate::new(
        Arc::new(Default::default()),
        Arc::new(Default::default()),
    ));
    driver
}

fn probe(driver: &mut FeetechArmDriver<QualificationBus>) -> ProbeReport {
    let mut axes = [AxisProbe::Unknown; MAX_DOF];
    let count = driver.servo_ids.len();
    let axes = &mut axes[..count];
    let report = driver.startup_probe(driver.clock_now() + Duration::from_millis(250), axes);
    assert!(
        report.complete && report.failure.is_none(),
        "{report:?}, {axes:?}"
    );
    assert!(axes.iter().all(|axis| matches!(
        axis,
        AxisProbe::Answered {
            torque: TorqueReg::Off,
            ..
        }
    )));
    report
}

fn release(
    driver: &mut FeetechArmDriver<QualificationBus>,
    seq: u64,
    start: bool,
) -> Result<TorqueProgress, ArmDriverError> {
    release_with_budget(driver, seq, start, Duration::from_millis(10))
}

fn release_with_budget(
    driver: &mut FeetechArmDriver<QualificationBus>,
    seq: u64,
    start: bool,
    budget: Duration,
) -> Result<TorqueProgress, ArmDriverError> {
    let clock = driver.transport().clock.clone();
    let now = clock.now();
    let cutoff = now + budget;
    driver.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: seq,
        scheduled_at: now,
        cutoff,
    }));
    let result = (|| {
        if start {
            let progress = driver.rt_start_torque(None, None)?;
            assert!(matches!(progress, TorqueProgress::Pending { .. }));
        }
        driver.service_post_output()?;
        driver.rt_poll_torque(cutoff)
    })();
    let used = driver.end_release();
    assert!(used.tx <= 3 && used.rx <= 64, "{used:?}");
    clock.advance((now + Duration::from_millis(20)).saturating_duration_since(clock.now()));
    result
}

fn enable_until_write_or_refusal(
    driver: &mut FeetechArmDriver<QualificationBus>,
) -> Result<(), ArmDriverError> {
    let first = driver.control_release_id + 1;
    for seq in first..first + 40 {
        let result = release(driver, seq, seq == first)?;
        if !driver.transport().writes.is_empty() {
            return Ok(());
        }
        assert!(
            matches!(result, TorqueProgress::Pending { .. }),
            "{result:?}"
        );
    }
    panic!("Enable neither wrote nor refused");
}

#[test]
fn feetech_qualification_requires_opt_in_and_commissions_read_only() {
    let off = FeetechArmDriver::new(QualificationBus::new([2048; 2], [0; 2]), vec![1, 2]);
    assert!(
        matches!(executor_admission(&off), Err(AdmissionRefusal::Unqualified(message)) if message.contains("pending hardware qualification"))
    );
    let mut on = qualified([2048; 2], [0; 2]);
    assert_eq!(executor_admission(&on), Ok(()));
    let report = probe(&mut on);
    assert_eq!(report.tx, 10);
    let limits = on.feetech_servo_limits();
    assert_eq!(
        limits[1],
        Some(crate::model::FeetechServoLimits {
            id: 2,
            min: 856,
            max: 3000,
            offset: 42,
            mode: 0
        })
    );
    let reads = &on.transport().reads;
    assert_eq!(
        reads
            .iter()
            .filter(|&&(reg, width, _, _)| reg == 0x09 && width == 4)
            .count(),
        2
    );
    assert_eq!(
        reads
            .iter()
            .filter(|&&(reg, width, _, _)| reg == 0x1c && width == 9)
            .count(),
        2
    );
    assert!(reads.iter().all(|read| read.2 <= 62), "{reads:?}");
    assert!(on.transport().writes.is_empty());
}

#[test]
fn feetech_qualification_refuses_outside_pose_and_wrong_mode_before_any_write() {
    let mut driver = qualified([800, 2048], [0, 1]);
    probe(&mut driver);
    let result = enable_until_write_or_refusal(&mut driver);
    let Err(ArmDriverError::FeetechPositionOutsideLimits(info)) = result else {
        panic!("unexpected Enable result: {result:?}");
    };
    let rows = info.joints.into_iter().flatten().collect::<Vec<_>>();
    assert_eq!(
        (
            rows[0].joint.get(),
            rows[0].present,
            rows[0].min,
            rows[0].max
        ),
        (1, 800, 856, 3000)
    );
    assert_eq!(
        (rows[1].joint.get(), rows[1].present, rows[1].mode),
        (2, 2048, 1)
    );
    assert_eq!(
        info.setting_mismatch,
        Some(FeetechSettingMismatch {
            servo_id: 2,
            setting: FeetechSetting::Mode,
            expected: 0,
            observed: 1,
        }),
    );
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0; 2]);
}

#[test]
fn feetech_qualification_preseeds_inside_pose_and_rejects_outside_goal() {
    let mut driver = qualified([2048, 2050, 2060, 2065, 2070, 2100], [0; 6]);
    probe(&mut driver);
    driver.line.transport_mut().present[1] = 2011;
    driver.line.transport_mut().min[5] = 1000;
    let startup_reads = driver.transport().reads.len();
    let confirmed = (1..=40).any(|seq| {
        matches!(
            release(&mut driver, seq, seq == 1).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed, "six-axis Enable did not confirm");
    assert_eq!(driver.transport().writes.len(), 1);
    assert_eq!(driver.transport().writes[0][5], feetech::REG_GOAL_POSITION);
    assert_eq!(
        driver.transport().present,
        [2048, 2011, 2060, 2065, 2070, 2100]
    );
    assert_eq!(driver.transport().torque, [1; 6]);
    assert_eq!(driver.feetech_servo_limits()[5].unwrap().min, 1000);
    let enable_reads = &driver.transport().reads[startup_reads..];
    for (register, width) in [(0x09, 4), (0x1c, 9), (0x38, 8), (0x2a, 2), (0x38, 2)] {
        let coverage = enable_reads
            .iter()
            .filter(|read| read.0 == register && read.1 == width)
            .fold(0, |mask, read| mask | read.3);
        assert_eq!(coverage, 0b11_1111, "{enable_reads:?}");
    }
    assert!(
        enable_reads.iter().all(|read| read.2 <= 62),
        "{enable_reads:?}"
    );
    let result = driver.rt_goal(TxClass::Motion, &[(1, 3001)], 1, TxFence::NONE);
    assert!(matches!(
        result,
        Err(ArmDriverError::ProtocolStatic(
            "FEETECH_GOAL_OUTSIDE_LIMITS"
        ))
    ));
    assert_eq!(driver.transport().writes.len(), 1);
}

#[test]
fn feetech_qualification_six_axis_enable_accepts_13_6_ms_replies() {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let startup_reads = driver.transport().reads.len();
    driver.line.transport_mut().reply_latency = Some(Duration::from_micros(13_600));
    let started = driver.clock_now();
    let mut confirmed = false;
    for seq in 1..=38 {
        let progress = release_with_budget(&mut driver, seq, seq == 1, Duration::from_millis(18))
            .unwrap();
        if matches!(progress, TorqueProgress::Done(TorqueOutcome::Confirmed)) {
            confirmed = true;
            break;
        }
    }
    assert!(confirmed, "six-axis Enable with 13.6 ms replies did not confirm");
    assert!(driver.clock_now() - started < QUALIFICATION_ENABLE_WINDOW);
    eprintln!("six axes, 13.6 ms reply delay: {} ms through confirmation release", (driver.clock_now() - started).as_millis());
    assert_eq!(driver.transport().writes.len(), 1);
    assert_eq!(driver.transport().writes[0][5], feetech::REG_GOAL_POSITION);
    assert_eq!(driver.transport().torque, [1; 6]);
    let reads = &driver.transport().reads[startup_reads..];
    assert!(reads.iter().all(|read| read.2 <= 62), "{reads:?}");
    assert_eq!(reads.len(), 17, "{reads:?}");
    let now = driver.clock_now();
    assert!(driver.last_feedback_instant[..6].iter().all(|sample| {
        sample.is_some_and(|at| now.saturating_duration_since(at) < Duration::from_millis(250))
    }));
    let pairs = &[0b00_0011, 0b00_1100, 0b11_0000][..];
    let proof_groups = &[0b00_1111, 0b11_0000][..];
    for (register, width, expected_masks) in [
        (feetech::REG_MIN_ANGLE_LIMIT_L, 4, pairs),
        (feetech::REG_PROTECTION_CURRENT_L, 9, pairs),
        (feetech::REG_GOAL_POSITION, 2, proof_groups),
        (feetech::REG_PRESENT_POSITION, 2, proof_groups),
    ] {
        let masks: Vec<_> = reads
            .iter()
            .filter(|read| (read.0, read.1) == (register, width))
            .map(|read| read.3)
            .collect();
        assert_eq!(masks, expected_masks, "{reads:?}");
    }
}

#[test]
fn feetech_qualification_retries_a_dropped_reply_once_and_confirms() {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let startup_reads = driver.transport().reads.len();
    let dropped = (4, feetech::REG_MIN_ANGLE_LIMIT_L);
    driver.line.transport_mut().drop_read_once = Some(dropped);
    driver.line.transport_mut().reply_latency = Some(Duration::from_micros(13_600));
    let started = driver.clock_now();

    let confirmed = (1..=38).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, seq == 1, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    assert!(driver.clock_now() - started < QUALIFICATION_ENABLE_WINDOW);
    let reads = &driver.transport().reads[startup_reads..];
    assert_eq!(
        reads
            .iter()
            .filter(|read| (read.0, read.1, read.3) == (dropped.1, 4, 0b00_1100))
            .count(),
        2,
        "{reads:?}"
    );
    assert_eq!(driver.transport().writes.len(), 1);
    assert_eq!(driver.transport().torque, [1; 6]);
}

#[test]
fn feetech_qualification_continues_an_open_read_on_the_next_release() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.reply_latency = Some(Duration::from_micros(13_600));
    let clock = bus.clock.clone();
    let now = clock.now();
    let cutoff = now + Duration::from_millis(10);
    let startup_reads = driver.transport().reads.len();

    driver.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: 1,
        scheduled_at: now,
        cutoff,
    }));
    clock.advance(Duration::from_millis(8));
    driver.rt_start_torque(None, None).unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert!(driver.rt_qualification_read_pending());

    clock.advance((now + Duration::from_millis(20)) - clock.now());
    let progress = release_with_budget(&mut driver, 2, false, Duration::from_millis(18)).unwrap();
    assert!(matches!(progress, TorqueProgress::Pending { .. }));
    assert!(!driver.rt_qualification_read_pending());
    assert!(!driver.line.has_exchange());
    assert_eq!(driver.transport().reads.len(), startup_reads + 1);
    assert!(driver.transport().delayed_reply.is_none());
    assert!(driver.transport().writes.is_empty());

    let confirmed = (3..=15).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, false, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    assert_eq!(driver.transport().writes.len(), 1);
    assert_eq!(driver.transport().torque, [1]);
}

#[test]
fn feetech_qualification_retries_when_first_observation_misses_the_window() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.reply_latency = Some(Duration::from_micros(13_600));
    let reads_before = bus.reads.len();

    release(&mut driver, 1, true).unwrap();
    assert!(driver.rt_qualification_read_pending());
    release_with_budget(&mut driver, 2, false, Duration::from_millis(18)).unwrap();
    assert!(!driver.rt_qualification_read_pending());
    assert!(driver.line.is_quarantined());
    assert!(driver.transport().writes.is_empty());

    let confirmed = (3..=20).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, false, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    let reads = &driver.transport().reads[reads_before..];
    assert_eq!(reads.iter().filter(|read| read.0 == feetech::REG_MIN_ANGLE_LIMIT_L).count(), 2);
    assert_eq!(driver.transport().writes.len(), 1);
}

#[test]
fn feetech_qualification_retries_a_frame_first_observed_after_expiry_in_the_same_release() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.reply_latency = Some(Duration::from_millis(16));
    bus.reply_delay = Duration::from_micros(700);
    let reads_before = bus.reads.len();

    release_with_budget(&mut driver, 1, true, Duration::from_millis(18)).unwrap();
    assert!(!driver.rt_qualification_read_pending());
    assert!(driver.line.is_quarantined());
    assert!(driver.transport().writes.is_empty());

    let bus = driver.line.transport_mut();
    bus.reply_delay = Duration::ZERO;
    bus.reply_latency = Some(Duration::from_micros(13_600));
    let confirmed = (2..=20).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, false, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    let reads = &driver.transport().reads[reads_before..];
    assert_eq!(reads.iter().filter(|read| read.0 == feetech::REG_MIN_ANGLE_LIMIT_L).count(), 2);
    assert_eq!(driver.transport().writes.len(), 1);
}

#[test]
fn feetech_qualification_retries_a_read_that_overruns_its_release() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.reply_latency = Some(Duration::from_millis(8));
    bus.reply_delay = Duration::from_millis(3);
    let reads_before = bus.reads.len();

    release(&mut driver, 1, true).unwrap();
    assert!(!driver.rt_qualification_read_pending());
    assert_eq!(
        driver.line.quarantine_reason(),
        Some(super::super::line_shapes::QuarantineReason::ClosureDeadlineExceeded)
    );
    assert!(driver.transport().writes.is_empty());

    driver.line.transport_mut().reply_delay = Duration::ZERO;
    let confirmed = (2..=20).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, false, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    let reads = &driver.transport().reads[reads_before..];
    assert_eq!(reads.iter().filter(|read| read.0 == feetech::REG_MIN_ANGLE_LIMIT_L).count(), 2);
    assert_eq!(driver.transport().writes.len(), 1);
}

#[test]
fn feetech_qualification_retires_a_truncated_read_before_retrying() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.truncate_read_once = Some((1, feetech::REG_MIN_ANGLE_LIMIT_L));
    let reads_before = bus.reads.len();

    release_with_budget(&mut driver, 1, true, Duration::from_millis(18)).unwrap();
    assert!(!driver.rt_qualification_read_pending());
    assert!(driver.line.is_quarantined());
    assert!(driver.transport().writes.is_empty());

    let confirmed = (2..=20).any(|seq| {
        matches!(
            release_with_budget(&mut driver, seq, false, Duration::from_millis(18)).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    let reads = &driver.transport().reads[reads_before..];
    assert_eq!(reads.iter().filter(|read| read.0 == feetech::REG_MIN_ANGLE_LIMIT_L).count(), 2);
    assert_eq!(driver.transport().writes.len(), 1);
}

#[test]
fn feetech_qualification_refreshes_stale_pose_reads_before_preseed() {
    let mut driver = qualified([2048; 3], [0; 3]);
    probe(&mut driver);
    let reads_before = driver.transport().reads.len();
    let first_pose_read = (1..=20).find(|&seq| {
        release(&mut driver, seq, seq == 1).unwrap();
        driver.transport().reads[reads_before..]
            .iter()
            .any(|read| read.0 == feetech::REG_PRESENT_POSITION && read.3 == 0b011)
    }).expect("initial pose read");
    assert!(driver.transport().writes.is_empty());

    let bus = driver.line.transport_mut();
    bus.present[0] = 2100;
    bus.clock.advance(TORQUE_FRESH);

    let confirmed = (first_pose_read + 1..=32).any(|seq| {
        matches!(
            release(&mut driver, seq, false).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    let reads = &driver.transport().reads[reads_before..];
    assert_eq!(
        reads.iter().filter(|read| read.0 == feetech::REG_PRESENT_POSITION && read.3 == 0b011).count(),
        2,
    );
    assert_eq!(driver.transport().writes.len(), 1);
    let goal = &driver.transport().writes[0];
    assert_eq!(&goal[5..10], &[feetech::REG_GOAL_POSITION, 2, 1, 52, 8]);
    assert_eq!(driver.transport().present[0], 2100);
}

#[test]
fn feetech_qualification_fence_expires_with_reply_pending() {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.reply_latency = Some(Duration::from_millis(18));
    let deadline = bus.clock.now() + Duration::from_millis(17);
    driver.rt_set_mode(true);
    driver.set_enable_authority(Some(deadline), None);
    let progress = release(&mut driver, 1, true).unwrap();
    assert!(matches!(progress, TorqueProgress::Pending { .. }));
    assert!(driver.rt_qualification_read_pending());
    assert!(driver.transport().delayed_reply.is_some());
    let progress = release(&mut driver, 2, false).unwrap();
    assert!(matches!(progress, TorqueProgress::Done(TorqueOutcome::Unconfirmed)));
    assert!(!driver.rt_qualification_read_pending());
    assert!(!driver.line.has_exchange());
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0; 6]);
}

#[test]
fn feetech_qualification_six_axis_probe_with_delayed_replies_fits_owner_budget() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().reply_delay = Duration::from_micros(2900);
    let started = driver.clock_now();
    let report = probe(&mut driver);
    assert_eq!(report.tx, 30);
    assert!(driver.clock_now() - started < Duration::from_millis(250));
    assert!(driver.transport().reads.iter().all(|read| read.2 <= 62));
    assert_eq!(driver.feetech_servo_limits().iter().flatten().count(), 6);
    assert!(driver.transport().writes.is_empty());
}

#[test]
fn feetech_qualification_defers_typed_refusal_after_position_changes_before_preseed() {
    let mut driver = qualified([2048, 860], [0; 2]);
    probe(&mut driver);
    driver.line.transport_mut().present[1] = 800;
    assert_eq!(driver.cached_raw_steps[1], 860);
    let result = enable_until_write_or_refusal(&mut driver);
    assert!(
        matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
        if info.joints[1].is_some_and(|joint| (joint.joint.get(), joint.present, joint.min) == (2, 800, 856))),
        "{result:?}"
    );
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0; 2]);
}

#[test]
fn feetech_qualification_never_retries_preseed_after_short_write() {
    let mut driver = qualified([2048; 2], [0; 2]);
    probe(&mut driver);
    driver.line.transport_mut().short_goal_write = true;
    let mut error = None;
    for seq in 1..=38 {
        match release(&mut driver, seq, seq == 1) {
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed)) => {
                panic!("Enable confirmed after a short preseed write");
            }
            Err(err) => {
                error = Some(err.to_string());
                break;
            }
            _ => {}
        }
    }
    let error = error.expect("short preseed write did not report failure");
    assert!(error.contains("FEETECH_GOAL_MISMATCH"), "{error}");
    let bus = driver.transport();
    assert_eq!(bus.torque_after_short_write.as_deref(), Some(&[1, 0][..]));
    assert_eq!(bus.goal, [2048, 0]);
    assert_eq!(
        bus.writes
            .iter()
            .filter(|p| p[5] == feetech::REG_GOAL_POSITION)
            .count(),
        1
    );
    assert_protective_disable_all(bus);
}

#[test]
fn feetech_qualification_uses_changed_eeprom_on_each_enable() {
    for (min, mode) in [(1332, 0), (0, 1)] {
        let mut driver = qualified([2048, 2048, 2048, 2048, 2048, 320], [0; 6]);
        driver.line.transport_mut().min[5] = 0;
        probe(&mut driver);
        assert_eq!(driver.feetech_servo_limits()[5].unwrap().min, 0);
        assert_eq!(driver.feetech_servo_limits()[5].unwrap().mode, 0);
        driver.line.transport_mut().min[5] = min;
        driver.line.transport_mut().mode[5] = mode;
        let now = driver.clock_now();
        driver.rt_apply_pose2_reply(5, 0, 320u16.to_le_bytes(), now, Some(now));

        let result = enable_until_write_or_refusal(&mut driver);
        assert!(
            matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
                if info.joints[5].is_some_and(|joint|
                    (joint.joint.get(), joint.present, joint.min, joint.max, joint.mode)
                        == (6, 320, min, 3000, mode))),
            "{result:?}"
        );
        let observed = driver.feetech_servo_limits()[5].unwrap();
        assert_eq!((observed.min, observed.mode), (min, mode));
        assert!(driver.transport().writes.is_empty());
        assert_eq!(driver.transport().torque, [0; 6]);
    }
}

#[test]
fn feetech_qualification_refuses_when_attempt_pose_reply_is_missing() {
    let mut driver = qualified([2048, 2050], [0; 2]);
    probe(&mut driver);
    let startup_reads = driver.transport().reads.len();
    driver.line.transport_mut().drop_read = Some((2, feetech::REG_PRESENT_POSITION));
    let result = enable_until_write_or_refusal(&mut driver);
    assert!(
        matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
            if info.unreadable_mask == 0b10),
        "{result:?}"
    );
    let reads = &driver.transport().reads[startup_reads..];
    assert_eq!(
        reads.iter().filter(|read| (read.0, read.1, read.3) == (feetech::REG_PRESENT_POSITION, 8, 0b11)).count(),
        3,
        "{reads:?}"
    );
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0; 2]);
}

#[test]
fn feetech_qualification_rejects_duplicate_from_prior_same_shape_exchange() {
    let mut driver = qualified([900], [0]);
    probe(&mut driver);
    driver.line.transport_mut().min[0] = 1332;
    driver.line.transport_mut().replay_range_reply = true;
    let result = enable_until_write_or_refusal(&mut driver);
    assert!(
        matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
            if info.unreadable_mask == 1),
        "{result:?}"
    );
    assert!(!driver.transport().replay_range_reply);
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0]);
}

#[test]
fn feetech_qualification_legacy_target_and_hold_cannot_energize_off_servo() {
    let mut driver = qualified([800], [0]);
    probe(&mut driver);
    let target = [JointTarget::position(
        feetech::FeetechJointCalib::default().steps_to_rad(900),
    )];
    assert!(matches!(
        driver.write_joint_targets(&target),
        Err(ArmDriverError::ProtocolStatic(
            "FEETECH_QUALIFICATION_REQUIRES_RT_OWNER"
        ))
    ));
    assert!(driver.transport().writes.is_empty());
    assert!(matches!(
        driver.write_measured_hold_masked(1, &target),
        Err(ArmDriverError::ProtocolStatic(
            "FEETECH_QUALIFICATION_REQUIRES_RT_OWNER"
        ))
    ));
    assert!(driver.transport().writes.is_empty());
    assert!(matches!(
        driver.set_torque(true),
        Err(ArmDriverError::ProtocolStatic(
            "FEETECH_QUALIFICATION_REQUIRES_RT_OWNER"
        ))
    ));
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().present, [800]);
    assert_eq!(driver.transport().torque, [0]);
}

fn assert_setting_mismatch_rejected(
    driver: &mut FeetechArmDriver<QualificationBus>,
    expected: FeetechSettingMismatch,
) {
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + Duration::from_millis(250), &mut axes);
    crate::rt_core::executor::start_state::assert_feetech_startup_disarmed(&axes, report);
    assert_eq!(report.tx, 30);
    assert_eq!(driver.startup_survey_hold_mask(), 0);
    assert!(driver.feetech_servo_limits().iter().all(Option::is_none));
    let result = enable_until_write_or_refusal(driver);
    assert!(
        matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
            if info.setting_mismatch == Some(expected) && info.unreadable_mask == 0),
        "{result:?}"
    );
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0; 6]);
}

#[test]
fn feetech_qualification_rejects_wrong_signed_homing_offset() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.config.joints[0].expected_homing_offset_steps = Some(5);
    driver.line.transport_mut().offset[0] = 0x0805;
    assert_setting_mismatch_rejected(&mut driver, FeetechSettingMismatch {
        servo_id: 1,
        setting: FeetechSetting::HomingOffset,
        expected: 5,
        observed: -5,
    });
}

#[test]
fn feetech_qualification_checks_joint_six_current_and_overload() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.config.joints[5].protection_current_raw = Some(250);
    driver.config.joints[5].overload_torque_raw = Some(30);
    driver.line.transport_mut().overload_torque[5] = 30;
    assert_setting_mismatch_rejected(&mut driver, FeetechSettingMismatch {
        servo_id: 6,
        setting: FeetechSetting::ProtectionCurrent,
        expected: 250,
        observed: 500,
    });

    driver
        .line
        .transport_mut()
        .clock
        .advance(Duration::from_millis(20));
    driver.line.transport_mut().protection_current[5] = 250;
    driver.line.transport_mut().overload_torque[5] = 31;
    assert_setting_mismatch_rejected(&mut driver, FeetechSettingMismatch {
        servo_id: 6,
        setting: FeetechSetting::OverloadTorque,
        expected: 30,
        observed: 31,
    });

    driver
        .line
        .transport_mut()
        .clock
        .advance(Duration::from_millis(20));
    driver.line.transport_mut().overload_torque[5] = 30;
    assert_eq!(probe(&mut driver).tx, 30);
}

#[test]
fn feetech_startup_overload_mismatch_preserves_torque_proof() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.config.joints[5].overload_torque_raw = Some(40);
    driver.line.transport_mut().overload_torque[5] = 25;
    assert_setting_mismatch_rejected(&mut driver, FeetechSettingMismatch {
        servo_id: 6,
        setting: FeetechSetting::OverloadTorque,
        expected: 40,
        observed: 25,
    });

    driver.line.transport_mut().torque[0] = 1;
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + Duration::from_millis(250), &mut axes);
    assert!(report.complete && report.failure.is_none(), "{report:?}");
    assert!(matches!(axes[0], AxisProbe::Answered { torque: TorqueReg::On, .. }), "{axes:?}");
    assert_eq!(driver.startup_survey_hold_mask(), 0);
    assert!(driver.transport().writes.is_empty());
}

#[test]
fn feetech_startup_mismatch_cannot_hide_a_missing_torque_reply() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.config.joints[5].overload_torque_raw = Some(40);
    let bus = driver.line.transport_mut();
    bus.overload_torque[5] = 25;
    bus.drop_read = Some((6, feetech::REG_TORQUE_ENABLE));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + Duration::from_millis(250), &mut axes);
    assert!(!report.complete && report.failure.is_some(), "{report:?}");
    assert!(matches!(axes[5], AxisProbe::Unknown), "{axes:?}");
    assert_eq!(driver.startup_survey_hold_mask(), 0);
    assert!(driver.transport().writes.is_empty());
}

#[tokio::test]
async fn feetech_startup_overload_mismatch_keeps_executor_idle_and_refuses_enable() {
    use crate::auth::OperatorGrant;
    use crate::rt_core::executor::ExecutorConfig;
    use crate::rt_core::requests::lease::{LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome};
    use crate::model::ArmConfig;
    use crate::ArmSupervisor;
    use axum::extract::State;

    let writes = Arc::new(AtomicUsize::new(0));
    let mut bus = QualificationBus::new([2048; 6], [0; 6]);
    bus.live_motion_writes = Some(Arc::clone(&writes));
    bus.overload_torque[5] = 25;
    let mut driver = FeetechArmDriver::new(bus, (1..=6).collect())
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_feetech_qualification();
    driver.config.joints[5].overload_torque_raw = Some(40);
    let config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    // Linux: default admission resolves the checks on; elsewhere the fake bus runs them explicitly.
    #[cfg(target_os = "linux")]
    let checks_on = {
        let resolved = crate::rt_core::executor::resolve_startup_owner(None, None, None, "so-arm101", &config)
            .unwrap();
        assert_eq!(resolved.effective, crate::rt_core::executor::RtOwner::Executor);
        resolved.feetech_qualification
    };
    #[cfg(not(target_os = "linux"))]
    let checks_on = true;
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, checks_on));
    supervisor.try_set_driver(Box::new(driver)).await.unwrap();
    let handle = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .unwrap();
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    assert_eq!(status.effective_owner, "executor");
    assert_eq!(status.start_state, "disarmed_confirmed");
    let connection = supervisor.try_claim_ws_slot().unwrap();
    supervisor.register_ws_connection_for_slot(connection.id()).await.unwrap();
    let LeaseOutcome::Granted { generation, .. } =
        supervisor.acquire_lease_ws(connection, "feetech-qualification", 1).await.unwrap()
    else {
        panic!("expected lease grant");
    };
    let before = supervisor.observation().await.unwrap();
    assert_eq!(before.safety_state, crate::safety::SafetyState::Idle);
    assert!(before.feetech_qualification && status.feetech_qualification);
    let result = supervisor.torque_ws(
        connection, generation, Some(before.epoch_id), true, 1, Ok(true),
        OwnerAuthPolicy::None, OperatorGrant::unenforced(), supervisor.capture_admission_stamp(),
    ).await.unwrap();
    let TorqueWsOutcome::Rejected { error, epoch_id } = result else {
        panic!("expected typed Enable refusal, got {result:?}");
    };
    assert_eq!(epoch_id, before.epoch_id);
    assert_eq!(error.code.as_deref(), Some(crate::model::FEETECH_POSITION_OUTSIDE_LIMITS));
    let details = error.details.expect("typed setting evidence");
    assert_eq!(details["recoverable"], true);
    assert_eq!(details["setting_mismatch"], serde_json::json!({
        "servo_id": 6, "setting": "overload torque", "expected": 40, "observed": 25,
    }));
    let after = supervisor.observation().await.unwrap();
    assert_eq!(after.safety_state, crate::safety::SafetyState::Idle);
    assert!(!after.is_torqued);
    assert_eq!(writes.load(Ordering::Relaxed), 0);
    handle.stop_and_join();
}

async fn assert_motion_with_torque_off_enters_safe_hold(overload_torque: u8) {
    use crate::model::ArmConfig;
    use crate::rt_core::executor::ExecutorConfig;
    use crate::ArmSupervisor;
    use axum::extract::State;

    let moving_driver = |live_motion_writes| {
        let mut bus = QualificationBus::new([2048; 6], [0; 6]);
        bus.live_motion_writes = live_motion_writes;
        bus.overload_torque[5] = overload_torque;
        // Negative speed, well above the stationary threshold in magnitude, and the
        // position keeps changing between startup surveys.
        bus.speed[0] = 0x8000 | 100;
        bus.drift = Some((0, 20));
        let mut driver = FeetechArmDriver::new(bus, (1..=6).collect())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_feetech_qualification();
        driver.config.joints[5].overload_torque_raw = Some(40);
        driver
    };
    let mut survey_driver = moving_driver(None);
    survey_driver.set_estop_gate(crate::rt_core::urgent::EstopGate::new(
        Arc::new(Default::default()),
        Arc::new(Default::default()),
    ));
    assert!(probe(&mut survey_driver).measured_motion);
    assert!(survey_driver.transport().writes.is_empty());

    let writes = Arc::new(AtomicUsize::new(0));
    let driver = moving_driver(Some(Arc::clone(&writes)));
    let config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    let supervisor = Arc::new(ArmSupervisor::new_with_feetech_qualification(config, true));
    supervisor.try_set_driver(Box::new(driver)).await.unwrap();

    assert!(supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .is_err());
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert!(status.detached_safe_hold);
    assert_eq!(writes.load(Ordering::Relaxed), 0, "goal position or torque enable write");
    // This mock can leave ProcessExit disable unconfirmed. The test runs in its own nextest process.
    let shutdown = supervisor
        .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
        .await;
    use crate::supervisor::PanicDisableOutcome::{Confirmed, Unconfirmed};
    assert!(matches!(shutdown, Confirmed | Unconfirmed), "{shutdown:?}");
}

#[tokio::test]
async fn feetech_startup_mismatch_with_motion_enters_safe_hold() {
    assert_motion_with_torque_off_enters_safe_hold(25).await;
}

#[tokio::test]
async fn feetech_startup_without_mismatch_with_motion_enters_safe_hold() {
    assert_motion_with_torque_off_enters_safe_hold(40).await;
}

#[test]
fn feetech_startup_invalid_angle_limit_preserves_torque_proof() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().max[5] = 4096;
    assert_setting_mismatch_rejected(&mut driver, FeetechSettingMismatch {
        servo_id: 6,
        setting: FeetechSetting::MaximumAngleLimit,
        expected: 4095,
        observed: 4096,
    });
}

#[test]
fn feetech_enable_reports_verified_mode_mismatch_with_missing_pose() {
    let mut driver = qualified([2048; 2], [0, 1]);
    probe(&mut driver);
    driver.line.transport_mut().drop_read = Some((2, feetech::REG_PRESENT_POSITION));
    let result = enable_until_write_or_refusal(&mut driver);
    assert!(matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
        if info.unreadable_mask == 1 << 1 && info.setting_mismatch == Some(FeetechSettingMismatch {
            servo_id: 2,
            setting: FeetechSetting::Mode,
            expected: 0,
            observed: 1,
        })), "{result:?}");
    assert!(driver.transport().writes.is_empty());
}

#[test]
fn feetech_qualification_refuses_protection_changes_after_startup() {
    for (current, overload) in [(500, 30), (250, 31)] {
        let mut driver = qualified([2048; 6], [0; 6]);
        driver.config.joints[5].protection_current_raw = Some(250);
        driver.config.joints[5].overload_torque_raw = Some(30);
        driver.line.transport_mut().protection_current[5] = 250;
        driver.line.transport_mut().overload_torque[5] = 30;
        probe(&mut driver);

        driver.line.transport_mut().protection_current[5] = current;
        driver.line.transport_mut().overload_torque[5] = overload;
        let (setting, expected, observed) = if current == 500 {
            (FeetechSetting::ProtectionCurrent, 250, 500)
        } else {
            (FeetechSetting::OverloadTorque, 30, 31)
        };
        let mismatch = FeetechSettingMismatch { servo_id: 6, setting, expected, observed };
        let result = enable_until_write_or_refusal(&mut driver);
        assert!(
            matches!(result, Err(ArmDriverError::FeetechPositionOutsideLimits(info))
                if info.unreadable_mask == 0 && info.setting_mismatch == Some(mismatch)),
            "{result:?}"
        );
        assert!(driver.transport().writes.is_empty());
        assert_eq!(driver.transport().torque, [0; 6]);
    }
}

#[test]
fn feetech_qualification_refused_reenable_withholds_goals_without_a_write_error() {
    let mut driver = qualified([2048, 2050], [0; 2]);
    probe(&mut driver);
    let confirmed = (1..=24).any(|seq| {
        matches!(
            release(&mut driver, seq, seq == 1).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed, "initial Enable did not confirm");
    assert_eq!(driver.transport().torque, [1; 2]);
    assert_eq!(driver.transport().writes.len(), 1);

    driver.line.transport_mut().mode[1] = 1;
    let refused = (25..=48).find_map(|seq| release(&mut driver, seq, seq == 25).err());
    assert!(matches!(
        refused,
        Some(ArmDriverError::FeetechPositionOutsideLimits(info))
            if info.joints[1].is_some_and(|row| row.mode == 1)
    ));
    let now = driver.clock_now();
    let cutoff = now + Duration::from_millis(10);
    driver.begin_release(ReleaseIo {
        release_seq: 49,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: 49,
        scheduled_at: now,
        cutoff,
    }));
    let targets = [JointTarget::position(0.0), JointTarget::position(0.0)];
    let report = driver.rt_output(0b11, &targets, false).unwrap();
    assert_eq!(report.outcome, TxBatchOutcome::Deferred { pending: 2 });
    assert_eq!(
        report.joint_status[..2],
        [JointHoldStatus::UnheldNoVerifiedMode; 2]
    );
    assert_eq!(driver.transport().writes.len(), 1);
    assert_eq!(driver.transport().torque, [1; 2]);
    driver.end_release();
}

#[test]
fn feetech_qualification_rejects_lone_delayed_reply_from_previous_request() {
    let mut driver = qualified([900], [0]);
    probe(&mut driver);
    let bus = driver.line.transport_mut();
    bus.clock.advance(Duration::from_millis(40));
    bus.delay_next_range_reply = Some(Duration::from_millis(21));
    let reads_before = bus.reads.len();
    let result = release(&mut driver, 1, true).unwrap();
    assert!(matches!(result, TorqueProgress::Pending { .. }));
    assert_eq!(driver.transport().reads.len(), reads_before + 1);
    let bus = driver.line.transport_mut();
    assert!(bus.delayed_reply.is_some());
    bus.min[0] = 1332;
    bus.drop_read = Some((1, feetech::REG_MIN_ANGLE_LIMIT_L));

    // The next release closes the missing request. The stale reply arrives
    // just afterwards and must be drained before another request can start.
    let refusal = (2..=18).find_map(|seq| release(&mut driver, seq, false).err());
    assert!(
        matches!(
            refusal,
            Some(ArmDriverError::FeetechPositionOutsideLimits(info)) if info.unreadable_mask == 1
        ),
        "{refusal:?}"
    );
    assert!(driver.transport().delayed_reply.is_none());
    assert_eq!(driver.transport().reads.len(), reads_before + 3);
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [0]);
}

#[test]
fn feetech_qualification_profile_range_failure_withholds_goal_and_hold() {
    let mut driver = qualified([2048], [0]);
    probe(&mut driver);
    let confirmed = (1..=24).any(|seq| {
        matches!(
            release(&mut driver, seq, seq == 1).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Confirmed)
        )
    });
    assert!(confirmed);
    assert!(driver.feetech_limits_verified_for_goals);
    driver.line.transport_mut().writes.clear();
    driver.effective_ranges[0] = (2100, 3000);
    let refusal = (25..=48).find_map(|seq| release(&mut driver, seq, seq == 25).err());
    assert!(
        matches!(
            refusal,
            Some(ArmDriverError::ProtocolStatic(
                "FEETECH_POSITION_OUT_OF_RANGE"
            ))
        ),
        "{refusal:?}"
    );

    let now = driver.clock_now();
    let cutoff = now + Duration::from_millis(10);
    driver.begin_release(ReleaseIo {
        release_seq: 49,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: 49,
        scheduled_at: now,
        cutoff,
    }));
    let targets = [JointTarget::position(
        driver.config.joints[0].steps_to_rad(2200),
    )];
    for hold in [false, true] {
        let report = driver.rt_output(1, &targets, hold).unwrap();
        assert_eq!(report.outcome, TxBatchOutcome::Deferred { pending: 1 });
        assert_eq!(
            report.joint_status[0],
            JointHoldStatus::UnheldNoVerifiedMode
        );
    }
    assert!(driver.transport().writes.is_empty());
    assert_eq!(driver.transport().torque, [1]);
    driver.end_release();
}

fn assert_protective_disable_all(bus: &QualificationBus) {
    let mut disabled = 0;
    for packet in &bus.writes {
        if packet[5] == feetech::REG_TORQUE_ENABLE {
            assert_eq!(packet[4], feetech::INST_SYNC_WRITE, "{packet:?}");
            for row in packet[7..packet.len() - 1].chunks_exact(2) {
                assert_eq!(row[1], 0, "{packet:?}");
                disabled |= 1 << (row[0] - 1);
            }
        }
    }
    assert_eq!(disabled, (1u64 << bus.torque.len()) - 1, "{:?}", bus.writes);
    assert!(
        bus.torque.iter().all(|&torque| torque == 0),
        "{:?}",
        bus.torque
    );
}

#[test]
fn feetech_goal_readback_refuses_missing_preseed_row() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    driver.line.transport_mut().drop_goal_row = Some(4);
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().goal, [2114, 2114, 2114, 0, 2114, 2114]);
    assert_eq!(driver.transport().torque, [1; 6]);

    let first = driver.control_release_id + 1;
    let targets: [JointTarget; 6] = std::array::from_fn(|_| JointTarget::position(0.0));
    let mut error = None;
    for seq in first..first + 40 {
        let now = driver.clock_now();
        let cutoff = now + Duration::from_millis(18);
        driver.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 3,
        });
        driver.set_release_schedule(Some(ReleaseSchedule {
            index: seq,
            scheduled_at: now,
            cutoff,
        }));
        driver.rt_output(0b11_1111, &targets, false).unwrap();
        let result = driver
            .service_post_output()
            .and_then(|()| driver.rt_poll_torque(cutoff));
        let used = driver.end_release();
        assert!(used.tx <= 3 && used.rx <= 64, "{used:?}");
        let clock = &driver.transport().clock;
        clock.advance((now + Duration::from_millis(20)).saturating_duration_since(clock.now()));
        match result {
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed)) => {
                panic!("Enable confirmed with stale GOAL_POSITION on servo 4");
            }
            Err(err) => error = Some(err),
            _ => {}
        }
        if error.is_some() && driver.transport().torque == [0; 6] {
            break;
        }
    }

    assert!(matches!(error, Some(ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
        servo_id: 4, register: "goal", expected: 2114, observed: Some(0), expiry_diag: None,
    }))), "{error:?}");
    let bus = driver.transport();
    assert_eq!(
        bus.writes
            .iter()
            .filter(|p| p[5] == feetech::REG_GOAL_POSITION)
            .count(),
        1
    );
    assert_protective_disable_all(bus);
}

#[path = "qualification_goal_failure_tests.rs"]
mod goal_failure_tests;

/// SO-ARM101 profile pose in raw steps (zero 2048), J4 drooped to -1.786 rad.
fn drooped_wrist_bus() -> QualificationBus {
    let rest = [0.0f32, -1.94, 1.66, 0.12, 0.0, 0.0]; // profiles/so_arm101.json resting_pose
    let mut present = [2048u16; 6];
    for (raw, q) in present.iter_mut().zip(rest) {
        *raw = (2048.0 + q / (std::f32::consts::TAU / 4096.0)).round() as u16;
    }
    present[3] = 884; // -1.786 rad, 2.29 rad from the resting pose
    let mut bus = QualificationBus::new(present, [0; 6]);
    bus.max = vec![3200; 6];
    bus.overload_torque[5] = 25;
    bus
}

async fn start_drooped(bus: QualificationBus) -> (
    Arc<crate::ArmSupervisor>,
    Result<crate::rt_core::executor::RtExecutorHandle, crate::ArmError>,
) {
    let mut config = crate::model::ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    // Per-unit wrist_flex range of the 2026-12-02 arm; the drooped pose is inside it.
    config.limits[3].min_position = -1.9731;
    let driver = FeetechArmDriver::new(bus, (1..=6).collect())
        .with_config(config.feetech.clone().unwrap())
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_feetech_qualification();
    let supervisor = Arc::new(crate::ArmSupervisor::new_with_feetech_qualification(config, true));
    supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();
    let started = supervisor
        .start_executor(crate::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await;
    (supervisor, started)
}

#[tokio::test]
async fn feetech_torque_off_drooped_wrist_starts_idle_with_off_rest_warning() {
    use axum::extract::State;
    let mut bus = drooped_wrist_bus();
    // A gravity-loaded torque-off joint can report speed while it stands still.
    bus.speed[3] = 0x8000 | 100;
    let (supervisor, started) = start_drooped(bus).await;
    let handle = started.expect("torque-off start away from rest reaches the executor");
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    assert_eq!(status.start_state, "disarmed_confirmed");
    assert_eq!(status.effective_owner, "executor");
    let warning = status.startup_warning.as_deref().unwrap_or_default();
    // The deviation depends on the profile's resting pose; the joint and the recovery text do not.
    assert!(warning.starts_with("J4 is ") && warning.ends_with(" rad from the resting pose; straighten it by hand (torque is off) or use Park after Enable"), "{warning}");
    let obs = supervisor.observation().await.unwrap();
    assert_eq!(obs.safety_state, crate::safety::SafetyState::Idle);
    assert!(!obs.is_torqued);
    assert!((obs.positions[3] + 1.786).abs() < 0.01, "{:?}", obs.positions);
    handle.stop_and_join();
}

#[tokio::test]
async fn feetech_torque_on_drooped_wrist_still_enters_safe_hold() {
    use axum::extract::State;
    let mut bus = drooped_wrist_bus();
    bus.torque = vec![1; 6];
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err());
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    assert_eq!(status.start_state, "energized");
    assert_eq!(status.startup_warning, None);
}

#[tokio::test]
async fn feetech_unreadable_drooped_wrist_position_still_enters_safe_hold() {
    use axum::extract::State;
    let mut bus = drooped_wrist_bus();
    bus.drop_read = Some((4, feetech::REG_PRESENT_POSITION));
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err());
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.startup_warning, None);
}

#[path = "qualification_startup_retry_tests.rs"]
mod startup_retry_tests;
