//! Narrow TX class selection and exact kind/address/length RX sink dispatch for Feetech RT.

use std::time::Instant;

use crate::driver::FeetechArmDriver;
use crate::protocol::feetech;
use crate::transport::Transport;

use super::line_shapes::ExchangeKind;
use super::line_types::{RxFrame, TxClass};
use super::rt::LegacyGoalProof;
use crate::model::TorqueSampleSource;
use super::torque_sequence::LENGTHS;

pub(super) fn query_tx_class(register: u8, len: u8) -> TxClass {
    match (register, len) {
        (feetech::REG_TORQUE_ENABLE, 1) => TxClass::AuthorityRead,
        (feetech::REG_TORQUE_ENABLE, len) if LENGTHS.contains(&len) => TxClass::TorqueRead,
        (feetech::REG_PRESENT_POSITION, 2) => TxClass::PoseRead,
        (feetech::REG_PRESENT_POSITION, 8) => TxClass::AncillaryRead,
        _ => TxClass::Read,
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn rt_record_full_rest_frame(
        &mut self, axis: usize, frame: &RxFrame, release: u64, clean: bool,
    ) {
        let position = feetech::decode_present_position(u16::from_le_bytes([frame.params[0], frame.params[1]]));
        let default = feetech::FeetechJointCalib::default();
        let position = self.config.joints.get(axis).unwrap_or(&default).steps_to_rad(position);
        self.record_full_rest_reply(
            axis, frame.rx_at, frame.req_started_at, position, release,
            clean && !frame.late && frame.error == 0,
        );
    }

    /// Dispatch an attributed frame only on exact `(tx_class, exchange_kind, request_register,
    /// params_len)` and requested ID membership; never falls through to register-only dispatch.
    pub(super) fn rt_apply_attributed_frame(&mut self, frame: &RxFrame) {
        if !frame.attributed || frame.target_index.is_none() { return; }
        let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) else { return; };
        let shape = (frame.tx_class, frame.exchange_kind, frame.request_register, frame.params_len);
        let source = match shape {
            (Some(TxClass::TorqueRead), Some(ExchangeKind::TorqueRead), Some(feetech::REG_TORQUE_ENABLE), len) if LENGTHS.contains(&len) => TorqueSampleSource::TransitionVerify,
            (Some(TxClass::PoseRead), Some(ExchangeKind::PoseRead), Some(feetech::REG_PRESENT_POSITION), 2) => TorqueSampleSource::PoseRead,
            (Some(TxClass::AncillaryRead), Some(ExchangeKind::AncillaryRead | ExchangeKind::BaselinePositionRead), Some(feetech::REG_PRESENT_POSITION), 8) => TorqueSampleSource::AncillaryRead,
            _ => TorqueSampleSource::Unknown,
        };
        self.rt_observe_negative(axis, frame, source);
        match shape {
            (Some(TxClass::TorqueRead), Some(ExchangeKind::TorqueRead), Some(feetech::REG_TORQUE_ENABLE), len) if LENGTHS.contains(&len) => {
                self.rt.torque_status[axis] = frame.error;
                self.motor_status[axis] = frame.error;
                if !frame.late { self.rt.sequence.record(axis, &frame.params[..usize::from(frame.params_len)], frame.rx_at); }
                self.rt_apply_torque_withdrawal(axis, frame.params[0]);
            }
            (Some(TxClass::AuthorityRead), Some(ExchangeKind::AuthorityRead), Some(feetech::REG_TORQUE_ENABLE), 1) => {
                self.rt.torque_status[axis] = frame.error;
                self.motor_status[axis] = frame.error;
                self.rt_apply_torque_withdrawal(axis, frame.params[0]);
            }
            (Some(TxClass::PoseRead), Some(ExchangeKind::PoseRead), Some(feetech::REG_PRESENT_POSITION), 2) => {
                if frame.late { self.motor_status[axis] |= frame.error; }
                else { self.rt_apply_pose2_reply(axis, frame.error, [frame.params[0], frame.params[1]], frame.rx_at, frame.req_started_at); }
            }
            (Some(TxClass::AncillaryRead), Some(ExchangeKind::AncillaryRead), Some(feetech::REG_PRESENT_POSITION), 8) => {
                self.motor_status[axis] |= frame.error;
                if !frame.late { self.rt_apply_ancillary_telemetry(axis, frame); }
            }
            (Some(TxClass::AncillaryRead), Some(ExchangeKind::BaselinePositionRead), Some(feetech::REG_PRESENT_POSITION), 8) => {
                if frame.late { self.motor_status[axis] |= frame.error; } else {
                    let mut params = [0; 8];
                    params.copy_from_slice(&frame.params[..8]);
                    if self.apply_decoded_position_reply(frame.id, frame.error, &params, frame.rx_at, frame.req_started_at) {
                        self.rt_check_enable_drift(axis, self.cached_raw_steps[axis], frame.req_started_at, frame.rx_at);
                        self.rt.pose_round_mask |= 1 << axis;
                    }
                    self.motor_status[axis] |= self.rt.torque_status[axis];
                }
            }
            (Some(TxClass::Read), Some(ExchangeKind::LockRead), Some(feetech::REG_LOCK), 1) if !frame.late && frame.error == 0 && frame.params[0] == 1 => {
                self.relock_mask &= !(1 << axis);
                self.rt.relock_written = None;
            }
            _ => {}
        }
    }

    pub(super) fn rt_apply_ancillary_telemetry(&mut self, axis: usize, frame: &RxFrame) {
        let direction = if self.config.joints.get(axis).is_some_and(|calib| calib.drive_mode_invert) { -1.0 } else { 1.0 };
        self.cached_states[axis].velocity = direction * feetech::raw_speed_to_rad_s(u16::from_le_bytes([frame.params[2], frame.params[3]]));
        self.cached_loads[axis] = direction * feetech::raw_load_to_fraction(u16::from_le_bytes([frame.params[4], frame.params[5]]));
        let at = frame.req_started_at.unwrap_or(frame.rx_at);
        self.cached_states[axis].temperature = self.filtered_temperature(axis, frame.params[7], at);
    }

    /// Publishes a present-temperature byte through the axis plausibility filter
    /// ([`super::temperature`]); out-of-range axes publish NaN.
    pub(in crate::driver::bus_servo) fn filtered_temperature(&mut self, axis: usize, raw: u8, at: Instant) -> f32 {
        let Some(filter) = self.temperature_filters.get_mut(axis) else { return f32::NAN };
        let (published, verdict) = filter.sample(raw, at);
        if verdict != super::temperature::TemperatureSample::Accepted {
            tracing::debug!(axis, raw, ?verdict, "Feetech temperature sample rejected");
        }
        published
    }

    fn rt_apply_torque_withdrawal(&mut self, axis: usize, raw: u8) {
        if raw == 0 { self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Unverified; }
        if raw == 0 && self.reported_enable[axis] == Some(1) && !self.rt.schedule.enabled() {
            self.reported_torque_loss_sample_seq = self.reported_torque_loss_sample_seq.wrapping_add(1).max(1);
        }
        if raw <= 1 && self.reported_enable[axis] == Some(1 - raw) {
            self.reported_enable[axis] = None;
            self.last_enable_confirmed[axis] = None;
        }
    }

    pub(super) fn rt_apply_pose2_reply(&mut self, axis: usize, error: u8, bytes: [u8; 2], rx_at: Instant, req_started_at: Option<Instant>) {
        let raw_pos = feetech::decode_present_position(u16::from_le_bytes(bytes));
        let default_calib = feetech::FeetechJointCalib::default();
        let pos_rad = self.config.joints.get(axis).unwrap_or(&default_calib).steps_to_rad(raw_pos);
        if !pos_rad.is_finite() { return; }
        self.cached_raw_steps[axis] = raw_pos;
        self.cached_states[axis].position = pos_rad;
        self.motor_status[axis] = error | self.rt.torque_status[axis];
        self.last_feedback_instant[axis] = Some(req_started_at.unwrap_or(rx_at));
        if let Some(slot) = self.last_feedback_rx_instant.get_mut(axis) {
            *slot = Some(rx_at);
        }
        self.feedback_seq[axis] = self.feedback_seq[axis].wrapping_add(1);
        self.record_rest_pose_only(axis, req_started_at.unwrap_or(rx_at), error == 0);
        self.rt_check_enable_drift(axis, raw_pos, req_started_at, rx_at);
    }

    #[cfg(feature = "testing")]
    #[doc(hidden)]
    pub fn testing_apply_attributed_frame(&mut self, frame: &RxFrame) { self.rt_apply_attributed_frame(frame); }
}
