//! Read-only qualification survey and raw position checks for STS3215.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::{
    AxisProbe, ProbeFailure, ProbeReport, ReleaseIo, TorqueReg, VerifiedMode,
};
use crate::driver::{ArmDriver, ArmDriverError, FeetechArmDriver};
use crate::model::{FeetechServoLimits, FeetechSetting, FeetechSettingMismatch};
use crate::protocol::feetech;
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::Transport;

use super::line_shapes::{ClosureOutcome, EchoMode, PumpBudget, TxRequest, SHAPE_REUSE_GUARD};
use super::line_types::{FenceSources, RxFrame, RxSinkBuf, Tx, TxClass, TxFence};
use super::torque_sequence::LENGTHS;

const REPLY_WINDOW: Duration = Duration::from_millis(3);
// At six axes: 30 × 5 ms + 5 × 15 ms = 225 ms, within the 250 ms owner survey.
const EXCHANGE_BUDGET: Duration = Duration::from_millis(5);
const READS_PER_AXIS: usize = 5;
const MAX_SURVEY_RETRIES: u8 = 3;
const RX_PROBES: u16 = 32;

enum QualificationRead {
    Frame(RxFrame),
    CleanAllMissing,
    Failed,
}
pub(super) const SETTINGS_START: u8 = feetech::REG_PROTECTION_CURRENT_L;
pub(super) const SETTINGS_LEN: u8 = feetech::REG_OVERLOAD_TORQUE - SETTINGS_START + 1;
const OFFSET_INDEX: usize = (feetech::REG_HOMING_OFFSET_L - SETTINGS_START) as usize;
const MODE_INDEX: usize = (feetech::REG_OPERATING_MODE - SETTINGS_START) as usize;
const OVERLOAD_INDEX: usize = (feetech::REG_OVERLOAD_TORQUE - SETTINGS_START) as usize;

pub(super) fn qualification_range(
    servo_id: u8,
    range: &RxFrame,
) -> Result<(u16, u16), FeetechSettingMismatch> {
    let min = u16::from_le_bytes([range.params[0], range.params[1]]);
    let max = u16::from_le_bytes([range.params[2], range.params[3]]);
    if max > 4095 {
        return Err(FeetechSettingMismatch {
            servo_id,
            setting: FeetechSetting::MaximumAngleLimit,
            expected: 4095,
            observed: i32::from(max),
        });
    }
    if min > max {
        return Err(FeetechSettingMismatch {
            servo_id,
            setting: FeetechSetting::MinimumAngleLimit,
            expected: i32::from(max),
            observed: i32::from(min),
        });
    }
    Ok((min, max))
}

pub(super) fn qualification_mode_mismatch(servo_id: u8, mode: u8) -> Option<FeetechSettingMismatch> {
    (mode != 0).then_some(FeetechSettingMismatch {
        servo_id,
        setting: FeetechSetting::Mode,
        expected: 0,
        observed: i32::from(mode),
    })
}

/// Position change (steps) between startup surveys below which a joint stands still.
const STARTUP_STILL_STEPS: u32 = 2;

impl<T: Transport> FeetechArmDriver<T> {
    /// Verify configured protections and publish the initial EEPROM snapshot.
    pub(super) fn qualification_startup_probe(
        &mut self,
        deadline: Instant,
        out: &mut [AxisProbe],
    ) -> ProbeReport {
        out.fill(AxisProbe::Unknown);
        if !self.feetech_qualification {
            return ProbeReport::PASSIVE;
        }
        self.feetech_limits.fill(None);
        self.feetech_startup_probe_complete = false;
        self.feetech_limits_verified_for_goals = false;
        let mut report = ProbeReport {
            complete: false,
            failure: Some(ProbeFailure::Incomplete),
            ..ProbeReport::PASSIVE
        };
        if !self.rt_available() || out.len() != self.servo_ids.len() {
            return report;
        }
        self.line.set_echo_mode(EchoMode::from_option(self.tx_echo));
        if self.feetech_probe_ran {
            // A repeated survey reuses the previous survey's reply widths.
            self.clock_pause(SHAPE_REUSE_GUARD);
        }
        self.feetech_probe_ran = true;
        let mut limits = [None; MAX_DOF];
        let total_axes = out.len();
        let mut extra_exchanges = 0u8;
        for (axis, slot) in out.iter_mut().enumerate() {
            let id = self.servo_ids[axis];
            let result = (|| {
                let model = self.qualification_read_with_retry(
                    axis,
                    total_axes,
                    0,
                    id,
                    feetech::REG_MODEL_L,
                    2,
                    TxClass::Read,
                    deadline,
                    &mut extra_exchanges,
                    &mut report,
                )?;
                if u16::from_le_bytes([model.params[0], model.params[1]])
                    != feetech::EXPECTED_MODEL_STS3215
                {
                    return None;
                }
                let range = self.qualification_read_with_retry(
                    axis,
                    total_axes,
                    1,
                    id,
                    feetech::REG_MIN_ANGLE_LIMIT_L,
                    4,
                    TxClass::Read,
                    deadline,
                    &mut extra_exchanges,
                    &mut report,
                )?;
                let settings = self.qualification_read_with_retry(
                    axis,
                    total_axes,
                    2,
                    id,
                    SETTINGS_START,
                    SETTINGS_LEN,
                    TxClass::Read,
                    deadline,
                    &mut extra_exchanges,
                    &mut report,
                )?;
                let mode = settings.params[MODE_INDEX];
                // Configuration findings gate output independently of torque evidence.
                let entry = qualification_range(id, &range).and_then(|(min, max)| {
                    self.qualification_verified_settings(axis, &settings)
                        .map(|(offset, mode)| FeetechServoLimits { id, min, max, offset, mode })
                });
                let mismatch = match entry {
                    Ok(entry) => {
                        limits[axis] = Some(entry);
                        qualification_mode_mismatch(id, mode)
                    }
                    Err(mismatch) => Some(mismatch),
                };
                if let Some(mismatch) = mismatch {
                    tracing::warn!(
                        servo_id = mismatch.servo_id,
                        setting = mismatch.setting.as_str(),
                        expected = mismatch.expected,
                        observed = mismatch.observed,
                        "Feetech qualification startup setting mismatch"
                    );
                }
                let torque = self.qualification_read_with_retry(
                    axis,
                    total_axes,
                    3,
                    id,
                    feetech::REG_TORQUE_ENABLE,
                    LENGTHS[2],
                    TxClass::TorqueRead,
                    deadline,
                    &mut extra_exchanges,
                    &mut report,
                )?;
                let state = match torque.params[0] {
                    0 => TorqueReg::Off,
                    1 => TorqueReg::On,
                    _ => return None,
                };
                let verified_mode = (mode == 0).then_some(VerifiedMode {
                    value: 0,
                    verified_at: settings.rx_at,
                });
                if state == TorqueReg::On {
                    // An attributable On preempts retry-based admission even if the
                    // following position read is missing or invalid.
                    *slot = AxisProbe::Answered {
                        torque: TorqueReg::On,
                        fault: None,
                        mode: verified_mode,
                        position_fresh: false,
                        at: torque.rx_at,
                    };
                }
                let pose = self.qualification_read_with_retry(
                    axis,
                    total_axes,
                    4,
                    id,
                    feetech::REG_PRESENT_POSITION,
                    8,
                    TxClass::AncillaryRead,
                    deadline,
                    &mut extra_exchanges,
                    &mut report,
                )?;
                let mut telemetry = [0; 8];
                telemetry.copy_from_slice(&pose.params[..8]);
                if !self.apply_decoded_position_reply(
                    id,
                    0,
                    &telemetry,
                    pose.rx_at,
                    pose.req_started_at,
                ) {
                    return None;
                }
                // One speed-register sample is not proof of motion: a torque-off joint
                // loaded by gravity can report speed while it stands still. Motion counts
                // when the position also changed since the previous survey (or there was none).
                let steps = self.cached_raw_steps[axis];
                let moved = self.feetech_probe_prev_steps[axis]
                    .is_none_or(|prev| prev.abs_diff(steps) > STARTUP_STILL_STEPS);
                self.feetech_probe_prev_steps[axis] = Some(steps);
                let velocity = self.cached_states[axis].velocity;
                if moved && velocity.abs() > crate::tracking::STATIONARY_VELOCITY_RAD_S {
                    report.measured_motion = true;
                    tracing::warn!(
                        servo_id = id,
                        velocity_rad_s = velocity,
                        "Feetech startup survey: joint {} is moving",
                        axis + 1
                    );
                }
                self.reported_enable[axis] = Some(torque.params[0]);
                self.last_enable_confirmed[axis] = Some(torque.rx_at);
                Some(AxisProbe::Answered {
                    torque: state,
                    fault: None,
                    mode: verified_mode,
                    position_fresh: true,
                    at: torque.rx_at,
                })
            })();
            if let Some(probe) = result {
                *slot = probe;
            } else {
                tracing::warn!(
                    servo_id = id,
                    "Feetech startup survey: joint {} gave no valid reply; torque state unproven",
                    axis + 1
                );
                if self.clock_now() >= deadline {
                    report.failure = Some(ProbeFailure::Deadline);
                    return report;
                }
                // Keep surveying: a later servo that reports torque on must still be seen.
                report.unanswered |= 1 << axis;
            }
            // Read replies carry only ID and width. The bounded line also enforces
            // spacing between reuses of a width, even across different servo IDs.
            if axis + 1 < self.servo_ids.len() {
                let settle = self.clock_now() + SHAPE_REUSE_GUARD;
                if settle >= deadline {
                    report.failure = Some(ProbeFailure::Deadline);
                    return report;
                }
                self.clock_pause(settle.saturating_duration_since(self.clock_now()));
            }
        }
        if report.unanswered != 0 {
            let missing: Vec<u8> = (0..out.len())
                .filter(|axis| report.unanswered & (1 << axis) != 0)
                .map(|axis| self.servo_ids[axis])
                .collect();
            tracing::warn!(
                servo_ids = ?missing,
                "Feetech startup survey incomplete: no valid reply from servo ids {missing:?}"
            );
            return report;
        }
        if limits[..out.len()].iter().all(Option::is_some) {
            self.feetech_limits = limits;
        }
        self.feetech_startup_probe_complete = true;
        report.complete = true;
        report.failure = None;
        report
    }

    pub(super) fn qualification_verified_settings(
        &self,
        axis: usize,
        settings: &RxFrame,
    ) -> Result<(u16, u8), FeetechSettingMismatch> {
        let calib = self.config.joint_calib(axis);
        let servo_id = self.servo_ids[axis];
        let offset = u16::from_le_bytes([
            settings.params[OFFSET_INDEX],
            settings.params[OFFSET_INDEX + 1],
        ]);
        let decoded_offset = feetech::decode_sign_magnitude(offset, 0x0800);
        if let Some(expected) = calib.expected_homing_offset_steps {
            if expected != decoded_offset {
                return Err(FeetechSettingMismatch {
                    servo_id,
                    setting: FeetechSetting::HomingOffset,
                    expected: i32::from(expected),
                    observed: i32::from(decoded_offset),
                });
            }
        }
        let expected_current = calib
            .protection_current_raw
            .unwrap_or(self.config.protection_current_raw);
        let current = u16::from_le_bytes([settings.params[0], settings.params[1]]);
        if expected_current != current {
            return Err(FeetechSettingMismatch {
                servo_id,
                setting: FeetechSetting::ProtectionCurrent,
                expected: i32::from(expected_current),
                observed: i32::from(current),
            });
        }
        let overload = settings.params[OVERLOAD_INDEX];
        if let Some(expected) = calib
            .overload_torque_raw
            .or(self.config.overload_torque_raw)
        {
            if expected != overload {
                return Err(FeetechSettingMismatch {
                    servo_id,
                    setting: FeetechSetting::OverloadTorque,
                    expected: i32::from(expected),
                    observed: i32::from(overload),
                });
            }
        }
        Ok((offset, settings.params[MODE_INDEX]))
    }

    #[allow(clippy::too_many_arguments)]
    fn qualification_read_with_retry(
        &mut self,
        axis: usize,
        total_axes: usize,
        read_index: usize,
        id: u8,
        register: u8,
        len: u8,
        class: TxClass,
        deadline: Instant,
        extra_exchanges: &mut u8,
        report: &mut ProbeReport,
    ) -> Option<RxFrame> {
        match self.qualification_read(id, register, len, class, deadline, report) {
            QualificationRead::Frame(frame) => Some(frame),
            QualificationRead::Failed => None,
            QualificationRead::CleanAllMissing => {
                if *extra_exchanges >= MAX_SURVEY_RETRIES {
                    return None;
                }
                let remaining_axes = total_axes - 1 - axis;
                let remaining_reads =
                    (READS_PER_AXIS - 1 - read_index) + remaining_axes * READS_PER_AXIS;
                let reserve = SHAPE_REUSE_GUARD
                    + EXCHANGE_BUDGET
                    + EXCHANGE_BUDGET * (remaining_reads as u32)
                    + SHAPE_REUSE_GUARD * (remaining_axes as u32);
                if deadline.saturating_duration_since(self.clock_now()) < reserve {
                    return None;
                }
                *extra_exchanges += 1;
                let guard_until = self.clock_now() + SHAPE_REUSE_GUARD;
                let clock = self.clock.clone();
                self.line.drain_discard_rx_until(guard_until, &mut |d| {
                    if let Some(c) = &clock {
                        c.sleep(d);
                    } else {
                        std::thread::sleep(d);
                    }
                });
                if self.line.is_quarantined() {
                    return None;
                }
                match self.qualification_read(id, register, len, class, deadline, report) {
                    QualificationRead::Frame(frame) => Some(frame),
                    QualificationRead::CleanAllMissing | QualificationRead::Failed => None,
                }
            }
        }
    }

    fn qualification_read(
        &mut self,
        id: u8,
        register: u8,
        len: u8,
        class: TxClass,
        deadline: Instant,
        report: &mut ProbeReport,
    ) -> QualificationRead {
        let now = self.clock_now();
        let cutoff = deadline.min(now + EXCHANGE_BUDGET);
        if cutoff.saturating_duration_since(now) <= REPLY_WINDOW {
            return QualificationRead::Failed;
        }
        let mut packet = [0; 9];
        let len_tx = if class == TxClass::Read {
            let read = feetech::build_read_array(id, register, len);
            packet[..read.len()].copy_from_slice(&read);
            read.len()
        } else {
            let Ok(used) = feetech::write_sync_read_slice(&[id], register, len, &mut packet) else {
                return QualificationRead::Failed;
            };
            used
        };
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            ..FenceSources::default()
        };
        let fence = TxFence::motion_or_enable(Some(self.current_stop_stamp()), None, Some(cutoff));
        let clock = self.line.clock_handle();
        let mut allowed = || {
            sources.check(
                class,
                &fence,
                clock
                    .as_ref()
                    .map_or_else(Instant::now, |clock| clock.now()),
                false,
            )
        };
        self.line.begin_release(ReleaseIo {
            release_seq: 0,
            tx_cutoff: cutoff,
            rx_remaining: RX_PROBES,
            tx_remaining: 1,
        });
        let result = (|| {
            let mut frames = RxSinkBuf::new(now);
            let budget = PumpBudget {
                max_probes: RX_PROBES,
                deadline: cutoff,
                allow_bounded_wait: false,
            };
            let Ok(intake) = self.line.pump_bounded(budget, &mut frames, &mut allowed) else {
                return QualificationRead::Failed;
            };
            if !intake.saw_empty || intake.saw_surplus || intake.fenced {
                return QualificationRead::Failed;
            }
            report.queried = true;
            let tx = self.line.tx_exchange(
                TxRequest {
                    class,
                    expect_reply: true,
                    tx_deadline: cutoff - REPLY_WINDOW,
                    close_deadline: Some(cutoff),
                    positive_window: Some(REPLY_WINDOW),
                    reply_window: Some(REPLY_WINDOW),
                    min_close_reserve: REPLY_WINDOW,
                },
                &packet[..len_tx],
                &fence,
                &sources,
            );
            let Tx::Proven { at: tx_complete_at } = tx.tx else {
                return QualificationRead::Failed;
            };
            if tx.overran_closure || tx.exchange_id == 0 {
                return QualificationRead::Failed;
            }
            let status = self.line.pump_bounded(
                PumpBudget {
                    allow_bounded_wait: true,
                    ..budget
                },
                &mut frames,
                &mut allowed,
            );
            let closure = self.line.close_exchange(Some(cutoff));
            if status.ok().is_none_or(|s| s.fenced) {
                return QualificationRead::Failed;
            }
            match closure.outcome {
                ClosureOutcome::CleanAllMissing if frames.as_slice().is_empty() => {
                    return QualificationRead::CleanAllMissing;
                }
                ClosureOutcome::CleanComplete => {}
                _ => return QualificationRead::Failed,
            }
            let mut matching: Option<RxFrame> = None;
            for &frame in frames.as_slice() {
                if frame.attributed
                    && !frame.late
                    && frame.exchange_id == tx.exchange_id
                    && frame.rx_at >= tx_complete_at
                    && frame.id == id
                    && frame.request_register == Some(register)
                    && frame.req_started_at == Some(tx.started_at)
                    && frame.params_len == len
                {
                    if matching.is_some() {
                        // Ambiguous attribution: fail closed.
                        return QualificationRead::Failed;
                    }
                    matching = Some(frame);
                }
            }
            let Some(matching) = matching else {
                return QualificationRead::Failed;
            };
            if matching.error != 0 {
                tracing::warn!(
                    servo_id = id,
                    register,
                    status = matching.error,
                    "Feetech qualification read refused: nonzero servo status"
                );
                return QualificationRead::Failed;
            }
            QualificationRead::Frame(matching)
        })();
        let used = self.line.end_release();
        report.tx += used.tx;
        report.rx += used.rx;
        result
    }

    pub(in crate::driver::bus_servo) fn check_feetech_goal(
        &self,
        positions: &[(u8, u16)],
    ) -> Result<(), ArmDriverError> {
        if self.feetech_qualification && !self.feetech_limits_verified_for_goals {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_LIMIT_SNAPSHOT_UNAVAILABLE",
            ));
        }
        self.check_feetech_goal_range(positions)
    }

    pub(super) fn check_feetech_goal_range(
        &self,
        positions: &[(u8, u16)],
    ) -> Result<(), ArmDriverError> {
        if !self.feetech_qualification {
            return Ok(());
        }
        for &(id, goal) in positions {
            let axis = self
                .servo_ids
                .iter()
                .position(|&candidate| candidate == id)
                .ok_or(ArmDriverError::ProtocolStatic("FEETECH_GOAL_SERVO_UNKNOWN"))?;
            let limits = self.qualified_servo_limits(axis, id)?;
            if limits.mode != 0 || !(limits.min..=limits.max).contains(&goal) {
                return Err(ArmDriverError::ProtocolStatic(
                    "FEETECH_GOAL_OUTSIDE_LIMITS",
                ));
            }
        }
        Ok(())
    }

    fn qualified_servo_limits(
        &self,
        axis: usize,
        id: u8,
    ) -> Result<FeetechServoLimits, ArmDriverError> {
        self.feetech_limits
            .get(axis)
            .copied()
            .flatten()
            .filter(|limits| limits.id == id)
            .ok_or(ArmDriverError::ProtocolStatic(
                "FEETECH_LIMIT_SNAPSHOT_UNAVAILABLE",
            ))
    }
}
