//! Shared fake Feetech bus for qualification and startup-survey tests.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::protocol::feetech;
use crate::transport::{BoundedIoError, DriverClock, MockClock, Transport, TransportError};

pub(super) type DropReadPredicate = Box<dyn FnMut(u8, u8, usize) -> bool + Send>;

pub(super) struct QualificationBus {
    pub clock: MockClock,
    pub present: Vec<u16>,
    pub goal: Vec<u16>,
    pub drop_goal_row: Option<u8>,
    pub position_alarm: Option<u8>,
    pub speed: Vec<u16>,
    /// (axis, steps) added to that axis' present position on every position read.
    pub drift: Option<(usize, u16)>,
    pub min: Vec<u16>,
    pub max: Vec<u16>,
    pub offset: Vec<u16>,
    pub protection_current: Vec<u16>,
    pub overload_torque: Vec<u8>,
    pub mode: Vec<u8>,
    pub reply_delay: Duration,
    pub reply_latency: Option<Duration>,
    pub tx_wire_delay: Duration,
    pub short_goal_write: bool,
    pub torque_after_short_write: Option<Vec<u8>>,
    pub rx: Vec<u8>,
    pub last_range_reply: Vec<u8>,
    pub replay_range_reply: bool,
    pub drop_read: Option<(u8, u8)>,
    pub drop_read_once: Option<(u8, u8)>,
    /// Optional predicate `(servo_id, register, 1_based_count_for_pair) -> drop`.
    pub drop_read_fn: Option<DropReadPredicate>,
    pub read_counts: HashMap<(u8, u8), usize>,
    pub truncate_read_once: Option<(u8, u8)>,
    pub late_read_once: Option<(u8, u8, Duration)>,
    pub delay_read_once: Option<(u8, u8, Duration)>,
    pub constant_rx_noise: Option<u8>,
    pub rx_noise_after_tx: Option<u8>,
    pub rx_after_next_read: Option<Vec<u8>>,
    pub read_error_once: bool,
    pending_read_delay: Option<Duration>,
    pub delay_next_range_reply: Option<Duration>,
    pub delayed_reply: Option<(Instant, Vec<u8>)>,
    pub reads: Vec<(u8, u8, usize, u8)>,
    pub writes: Vec<Vec<u8>>,
    pub live_motion_writes: Option<Arc<AtomicUsize>>,
    pub use_wall_clock: bool,
    pub force_mock_clock: bool,
    pub dropped: Option<Arc<AtomicBool>>,
    pub torque: Vec<u8>,
}

impl Drop for QualificationBus {
    fn drop(&mut self) {
        if let Some(dropped) = &self.dropped {
            dropped.store(true, Ordering::Release);
        }
    }
}

impl QualificationBus {
    pub(super) fn new<const N: usize>(present: [u16; N], mode: [u8; N]) -> Self {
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
            tx_wire_delay: Duration::ZERO,
            short_goal_write: false,
            torque_after_short_write: None,
            rx: Vec::new(),
            last_range_reply: Vec::new(),
            replay_range_reply: false,
            drop_read: None,
            drop_read_once: None,
            drop_read_fn: None,
            read_counts: HashMap::new(),
            truncate_read_once: None,
            late_read_once: None,
            delay_read_once: None,
            constant_rx_noise: None,
            rx_noise_after_tx: None,
            rx_after_next_read: None,
            read_error_once: false,
            pending_read_delay: None,
            delay_next_range_reply: None,
            delayed_reply: None,
            reads: Vec::new(),
            writes: Vec::new(),
            live_motion_writes: None,
            use_wall_clock: false,
            force_mock_clock: false,
            dropped: None,
            torque: vec![0; N],
        }
    }

    fn queue_reply(&mut self, id: u8, register: u8, size: u8) {
        let count = self.read_counts.entry((id, register)).or_insert(0);
        *count += 1;
        let attempt = *count;
        if self.drop_read == Some((id, register)) {
            return;
        }
        if self.drop_read_once == Some((id, register)) {
            self.drop_read_once = None;
            return;
        }
        if self
            .drop_read_fn
            .as_mut()
            .is_some_and(|pred| pred(id, register, attempt))
        {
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
        let status = if register == feetech::REG_PRESENT_POSITION && self.position_alarm == Some(id)
        {
            0x20 // Overload
        } else {
            0
        };
        let start = self.rx.len();
        self.rx.extend_from_slice(&[0xff, 0xff, id, size + 2, status]);
        self.rx.extend_from_slice(params);
        self.rx
            .push(feetech::calculate_checksum(id, size + 2, status, params));
        if let Some((late_id, late_reg, delay)) = self.late_read_once {
            if late_id == id && late_reg == register {
                self.late_read_once = None;
                self.pending_read_delay = Some(delay);
            }
        }
        if let Some((delay_id, delay_reg, delay)) = self.delay_read_once {
            if delay_id == id && delay_reg == register {
                self.delay_read_once = None;
                self.delayed_reply = Some((self.clock.now() + delay, self.rx.split_off(start)));
                return;
            }
        }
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
        if !self.force_mock_clock && (self.use_wall_clock || self.live_motion_writes.is_some()) {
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
        self.clock.advance(self.tx_wire_delay);
        if matches!(packet[4], feetech::INST_SYNC_WRITE | feetech::INST_WRITE) {
            if matches!(
                packet[5],
                feetech::REG_GOAL_POSITION | feetech::REG_TORQUE_ENABLE
            ) {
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
        if let Some(noise) = self.rx_noise_after_tx.take() {
            self.constant_rx_noise = Some(noise);
        } else if let Some(bytes) = self.rx_after_next_read.take() {
            self.rx.extend(bytes);
        } else {
            for &id in ids {
                self.queue_reply(id, register, size);
            }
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
        if self.read_error_once {
            self.read_error_once = false;
            return Err(BoundedIoError::TransportFault("MOCK_RX_ERROR"));
        }
        if let Some(byte) = self.constant_rx_noise {
            if !out.is_empty() {
                out[0] = byte;
                return Ok(1);
            }
        }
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
            let extra = self.pending_read_delay.take().unwrap_or(Duration::ZERO);
            self.clock.advance(self.reply_delay + extra);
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
        self.clock.advance(self.tx_wire_delay);
        if self.rx.is_empty() {
            if let Some((at, _)) = &self.delayed_reply {
                if *at < deadline {
                    self.clock
                        .advance(at.saturating_duration_since(self.clock.now()));
                    return self.try_read_nonblocking(out);
                }
            }
            if !self.force_mock_clock && (self.use_wall_clock || self.live_motion_writes.is_some()) {
                let rem = deadline.saturating_duration_since(Instant::now());
                if !rem.is_zero() {
                    std::thread::sleep(rem);
                }
            } else {
                self.clock
                    .advance(deadline.saturating_duration_since(self.clock.now()));
            }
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
