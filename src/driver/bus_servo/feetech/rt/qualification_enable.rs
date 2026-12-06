//! Attempt-local Feetech qualification reads, using the owner's release budget.

use super::*;
use crate::model::{
    FeetechLimitJoint, FeetechLimitRefusal, FeetechServoLimits, FeetechSettingMismatch,
};

use super::super::line::Line;
use super::super::line_shapes::{ClosureOutcome, PumpBudget, QuarantineReason, TxRequest, ENABLE_READBACK_AXES};
use super::super::line_types::RxFrame;
use super::super::qualification::{
    qualification_mode_mismatch, qualification_range, SETTINGS_LEN, SETTINGS_START,
};

// With vision on, first RX took up to 13.6 ms and the RX tail was about 12 ms.
// Wait past that combined bound from TX end or any more recent RX activity.
const REPLY_QUIET: Duration = Duration::from_millis(26);
// At 50 Hz, 13.6 ms reply latency plus RX quiet typically spaces reads by two
// releases. Six axes use six settings, three preseed pose and four proof exchanges.
// The four grouped torque reads follow in separate 20 ms releases.
pub(super) const QUALIFICATION_ENABLE_WINDOW: Duration = Duration::from_millis(750);

// Line expiry is exclusive. Include frames observed exactly at the endpoint.
const REPLY_WINDOW: Duration = Duration::from_millis(16).saturating_add(Duration::from_nanos(1));
const AXES_PER_EXCHANGE: usize = 2;
const PRESEED_POSITION_TOLERANCE_STEPS: u32 = 40;
const MAX_RETRIES: u8 = 2;

type Preseed = ([(u8, u16); MAX_DOF], Instant);

struct PendingRead {
    started_at: Instant,
    matched: [Option<RxFrame>; ENABLE_READBACK_AXES],
}

impl PendingRead {
    fn unreadable_mask(&self, mask: u8) -> u8 {
        let first_axis = mask.trailing_zeros() as usize;
        self.matched.iter().enumerate().fold(mask, |unreadable, (i, frame)| {
            if frame.is_some() {
                unreadable & !(1 << (first_axis + i))
            } else {
                unreadable
            }
        })
    }
}

pub(super) struct GoalReadback {
    pub(super) rows: [(u8, u16); MAX_DOF],
    pub(super) goal_axis: usize,
    pub(super) pose_axis: usize,
}

pub(super) struct EnableSurvey {
    pub(super) started_at: Instant,
    pending: Option<PendingRead>,
    retries: u8,
    pub(super) total_retries: u16,
    pub(super) release_deferrals: u16,
    limits: [Option<FeetechServoLimits>; MAX_DOF],
    raw: [i32; MAX_DOF],
    settings_axis: usize,
    range: [Option<(u16, u16)>; AXES_PER_EXCHANGE],
    pub(super) goal: Option<GoalReadback>,
    pose_axis: usize,
    oldest_pose_request: Option<Instant>,
}

impl EnableSurvey {
    pub(super) fn new(started_at: Instant) -> Self {
        Self {
            started_at,
            pending: None,
            retries: 0,
            total_retries: 0,
            release_deferrals: 0,
            limits: [None; MAX_DOF],
            raw: [0; MAX_DOF],
            settings_axis: 0,
            range: [None; AXES_PER_EXCHANGE],
            goal: None,
            pose_axis: 0,
            oldest_pose_request: None,
        }
    }

    pub(super) fn note_release_deferral(&mut self) {
        self.release_deferrals = self.release_deferrals.saturating_add(1);
    }

    pub(super) fn has_pending_read(&self) -> bool {
        self.pending.is_some()
    }

    pub(super) fn cancel_read(&mut self) -> bool {
        self.pending.take().is_some()
    }

    fn retry(&mut self, unreadable: u8) -> Result<(), FeetechLimitRefusal> {
        if self.retries == MAX_RETRIES {
            return Err(Self::failed(unreadable));
        }
        self.retries += 1;
        self.total_retries = self.total_retries.saturating_add(1);
        Ok(())
    }

    fn failed(mask: u8) -> FeetechLimitRefusal {
        FeetechLimitRefusal {
            joints: [None; MAX_DOF],
            unreadable_mask: mask,
            setting_mismatch: None,
        }
    }

    fn mismatch(setting: FeetechSettingMismatch) -> FeetechLimitRefusal {
        FeetechLimitRefusal {
            setting_mismatch: Some(setting),
            ..Self::failed(0)
        }
    }

    fn with_mode_mismatch(&self, mut refusal: FeetechLimitRefusal) -> FeetechLimitRefusal {
        refusal.setting_mismatch = refusal.setting_mismatch.or_else(|| {
            self.limits
                .iter()
                .flatten()
                .find_map(|limits| qualification_mode_mismatch(limits.id, limits.mode))
        });
        refusal
    }

    pub(super) fn proof_expiry_axis(&self, count: usize) -> Option<usize> {
        let goal = self.goal.as_ref()?;
        let start = if goal.goal_axis < count { goal.goal_axis } else { goal.pose_axis };
        if start == count {
            return None;
        }
        let end = (start + ENABLE_READBACK_AXES).min(count);
        let mask = group_mask(start, end);
        let unreadable = self.pending.as_ref().map_or(mask, |read| read.unreadable_mask(mask));
        Some(if unreadable == 0 { start } else { unreadable.trailing_zeros() as usize })
    }

    pub(super) fn expired(&self, mask: u8) -> FeetechLimitRefusal {
        // On expiry even a complete survey is no longer usable for preseed.
        let remaining = mask & !((1u16 << self.pose_axis) - 1) as u8;
        self.with_mode_mismatch(Self::failed(if remaining == 0 { mask } else { remaining }))
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn qualification_preseed(
        &mut self,
        job: Transition,
        cutoff: Instant,
    ) -> Result<Option<Preseed>, FeetechLimitRefusal> {
        let mut survey = self
            .rt
            .enable_survey
            .take()
            .expect("qualification Enable survey");
        let result = self
            .qualification_step(job, cutoff, &mut survey)
            .map_err(|refusal| survey.with_mode_mismatch(refusal));
        if result.as_ref().is_err_and(|refusal| {
            // An incomplete survey has no pose rows. Keep the snapshot for a
            // completed survey whose mode or position disallows preseed.
            refusal.joints.iter().all(Option::is_none)
        }) {
            self.feetech_limits.fill(None);
        }
        self.rt.enable_survey = Some(survey);
        result
    }

    fn qualification_step(
        &mut self,
        job: Transition,
        cutoff: Instant,
        survey: &mut EnableSurvey,
    ) -> Result<Option<Preseed>, FeetechLimitRefusal> {
        let count = self.servo_ids.len();
        if survey.settings_axis < count {
            self.qualification_settings(job, cutoff, survey)?;
            return Ok(None);
        }
        if survey.pose_axis < count {
            self.qualification_poses(job, cutoff, survey)?;
            if survey.pose_axis < count {
                return Ok(None);
            }
        }

        let deadline = survey.oldest_pose_request.expect("survey has pose samples") + TORQUE_FRESH;
        if self.clock_now() >= deadline {
            survey.pose_axis = 0;
            survey.oldest_pose_request = None;
            survey.total_retries = survey.total_retries.saturating_add(1);
            return Ok(None);
        }
        self.feetech_limits = survey.limits;
        let mut refusal = EnableSurvey::failed(0);
        let mut positions = [(0, 0); MAX_DOF];
        for (axis, entry) in survey.limits[..count].iter().enumerate() {
            let limits = entry.expect("survey has settings");
            let present = survey.raw[axis];
            if limits.mode != 0
                || present < i32::from(limits.min)
                || present > i32::from(limits.max)
            {
                refusal.joints[axis] = Some(FeetechLimitJoint {
                    joint: std::num::NonZeroU8::new((axis + 1) as u8).expect("one-based joint"),
                    present: present as i16,
                    min: limits.min,
                    max: limits.max,
                    mode: limits.mode,
                });
            }
            positions[axis] = (limits.id, present as u16);
        }
        if refusal.joints.iter().any(Option::is_some) {
            return Err(refusal);
        }
        Ok(Some((positions, deadline)))
    }

    fn qualification_settings(
        &mut self,
        job: Transition,
        cutoff: Instant,
        survey: &mut EnableSurvey,
    ) -> Result<(), FeetechLimitRefusal> {
        let start = survey.settings_axis;
        let end = (start + AXES_PER_EXCHANGE).min(self.servo_ids.len());
        let ids = &self.servo_ids[start..end];
        let checking_settings = survey.range[0].is_some();
        let (reg, width) = if checking_settings {
            (SETTINGS_START, SETTINGS_LEN)
        } else {
            (feetech::REG_MIN_ANGLE_LIMIT_L, 4)
        };
        let mask = group_mask(start, end);
        let mut packet = [0; 8 + AXES_PER_EXCHANGE];
        let mut read_ids = [0; AXES_PER_EXCHANGE];
        let read_ids = &mut read_ids[..ids.len()];
        read_ids.copy_from_slice(ids);
        let used = feetech::write_sync_read_slice(read_ids, reg, width, &mut packet)
            .map_err(|_| EnableSurvey::failed(mask))?;
        let Some(frames) = self.qualification_exchange(
            job, cutoff, survey, TxClass::Read, &packet[..used], read_ids, reg, width, mask,
        )? else {
            return Ok(());
        };
        for (i, frame) in frames.into_iter().flatten().enumerate() {
            let axis = start + i;
            let id = frame.id;
            if checking_settings {
                let (min, max) = survey.range[i].take().expect("checked range");
                let (offset, mode) = self.qualification_verified_settings(axis, &frame)
                    .map_err(EnableSurvey::mismatch)?;
                survey.limits[axis] = Some(FeetechServoLimits { id, min, max, offset, mode });
            } else {
                survey.range[i] = Some(qualification_range(id, &frame).map_err(EnableSurvey::mismatch)?);
            }
        }
        if checking_settings {
            survey.settings_axis = end;
        }
        Ok(())
    }

    pub(super) fn qualification_goal_readback(
        &mut self,
        job: Transition,
        cutoff: Instant,
    ) -> Result<bool, ArmDriverError> {
        let mut survey = self.rt.enable_survey.take().expect("Enable survey");
        let result = self.qualification_goal_step(job, cutoff, &mut survey);
        self.rt.enable_survey = Some(survey);
        result
    }

    fn qualification_goal_step(
        &mut self,
        job: Transition,
        cutoff: Instant,
        survey: &mut EnableSurvey,
    ) -> Result<bool, ArmDriverError> {
        let goal = survey.goal.as_ref().expect("preseed rows");
        let count = self.servo_ids.len();
        let checking_goal = goal.goal_axis < count;
        let (start, register, class) = if checking_goal {
            (goal.goal_axis, feetech::REG_GOAL_POSITION, TxClass::Read)
        } else {
            (goal.pose_axis, feetech::REG_PRESENT_POSITION, TxClass::PoseRead)
        };
        let end = (start + ENABLE_READBACK_AXES).min(count);
        let rows = goal.rows;
        let mut read_ids = [0; ENABLE_READBACK_AXES];
        let ids = &mut read_ids[..end - start];
        ids.copy_from_slice(&self.servo_ids[start..end]);
        let mask = group_mask(start, end);
        let mut packet = [0; 8 + ENABLE_READBACK_AXES];
        let used = feetech::write_sync_read_slice(ids, register, 2, &mut packet)
            .expect("validated servo IDs");
        let register_name = if checking_goal { "goal" } else { "present position" };
        let Some(frames) = self.qualification_exchange(
            job, cutoff, survey, class, &packet[..used], ids, register, 2, mask,
        ).map_err(|failure| {
            let axis = failure.unreadable_mask.trailing_zeros() as usize;
            let (id, expected) = rows[axis];
            goal_mismatch(id, expected, None, register_name)
        })? else {
            return Ok(false);
        };
        for (axis, frame) in (start..end).zip(frames.into_iter().flatten()) {
            let bytes = [frame.params[0], frame.params[1]];
            let raw = u16::from_le_bytes(bytes);
            let observed = if checking_goal { i32::from(raw) } else { feetech::decode_present_position(raw) };
            let (id, expected) = rows[axis];
            let tolerance = if checking_goal { 0 } else { PRESEED_POSITION_TOLERANCE_STEPS };
            if observed.abs_diff(i32::from(expected)) > tolerance {
                return Err(goal_mismatch(id, expected, Some(observed), register_name));
            }
            if !checking_goal {
                self.rt_apply_pose2_reply(axis, frame.error, bytes, frame.rx_at, frame.req_started_at);
            }
        }
        let goal = survey.goal.as_mut().expect("preseed rows");
        if checking_goal {
            goal.goal_axis = end;
        } else {
            goal.pose_axis = end;
        }
        Ok(goal.pose_axis == count)
    }

    fn qualification_poses(
        &mut self,
        job: Transition,
        cutoff: Instant,
        survey: &mut EnableSurvey,
    ) -> Result<(), FeetechLimitRefusal> {
        let start = survey.pose_axis;
        let end = (start + AXES_PER_EXCHANGE).min(self.servo_ids.len());
        let mut ids = [0; AXES_PER_EXCHANGE];
        let ids = &mut ids[..end - start];
        ids.copy_from_slice(&self.servo_ids[start..end]);
        let mask = group_mask(start, end);
        let mut packet = [0; 8 + AXES_PER_EXCHANGE];
        let register = feetech::REG_PRESENT_POSITION;
        let used = feetech::write_sync_read_slice(ids, register, 8, &mut packet)
            .map_err(|_| EnableSurvey::failed(mask))?;
        let Some(frames) = self.qualification_exchange(
            job,
            cutoff,
            survey,
            TxClass::AncillaryRead,
            &packet[..used],
            ids,
            register,
            8,
            mask,
        )?
        else {
            return Ok(());
        };
        for (axis, frame) in (start..end).zip(frames.into_iter().flatten()) {
            let params = frame.params[..8].try_into().expect("validated pose width");
            if !self.apply_decoded_position_reply(
                frame.id,
                frame.error,
                &params,
                frame.rx_at,
                frame.req_started_at,
            ) {
                return Err(EnableSurvey::failed(1 << axis));
            }
            survey.raw[axis] =
                feetech::decode_present_position(u16::from_le_bytes([params[0], params[1]]));
            survey.oldest_pose_request = survey.oldest_pose_request.or(frame.req_started_at);
        }
        survey.pose_axis = end;
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn qualification_exchange(
        &mut self,
        job: Transition,
        cutoff: Instant,
        survey: &mut EnableSurvey,
        class: TxClass,
        packet: &[u8],
        ids: &[u8],
        register: u8,
        width: u8,
        mask: u8,
    ) -> Result<Option<[Option<RxFrame>; ENABLE_READBACK_AXES]>, FeetechLimitRefusal> {
        let authority = job.expires.min(job.fence.authority_deadline.unwrap_or(job.expires));
        let cutoff = cutoff.min(authority);
        let now = self.clock_now();
        if now >= cutoff {
            survey.note_release_deferral();
            return Ok(None);
        }
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            current_lease_gen: None,
            ..FenceSources::default()
        };
        let clock = self.line.clock_handle();
        let mut allow = || {
            let now = clock.as_ref().map_or_else(Instant::now, |c| c.now());
            now < authority && sources.check(class, &job.fence, now, false)
        };
        if survey.pending.is_none() {
            survey.pending = start_read(
                &mut self.line,
                TxRequest {
                    class,
                    expect_reply: true,
                    tx_deadline: cutoff,
                    close_deadline: Some(authority),
                    positive_window: None,
                    reply_window: Some(REPLY_WINDOW),
                    min_close_reserve: REPLY_WINDOW,
                },
                packet,
                &job.fence,
                &sources,
                &mut allow,
            ).map_err(|()| EnableSurvey::failed(mask))?;
        }

        let Some(pending) = survey.pending.as_mut() else {
            survey.note_release_deferral();
            return Ok(None);
        };
        let Some(expires) = self.line.reply_expires_at() else {
            return Err(EnableSurvey::failed(mask));
        };
        let mut frames = RxSinkBuf::new(now);
        let status = self.line.pump_qualification(
            PumpBudget {
                max_probes: 8,
                deadline: cutoff,
                allow_bounded_wait: true,
            },
            &mut frames,
            &mut allow,
        );
        let Ok(status) = status else {
            self.line.finish_exchange(false);
            return Err(EnableSurvey::failed(mask));
        };
        let retired = !self.line.has_exchange();
        if status.fenced || status.saw_surplus || !allow()
            || (retired && self.line.quarantine_reason() != Some(QuarantineReason::ClosureDeadlineExceeded))
        {
            self.line.finish_exchange(false);
            return Err(EnableSurvey::failed(mask));
        }
        let overran_cutoff = retired || self.clock_now() > cutoff;

        // The servo echoes neither register nor request sequence. Line attributes
        // replies to the sole live exchange after quiet and a proven drain.
        for frame in frames.as_slice().iter().filter(|_| !overran_cutoff) {
            let Some(i) = ids.iter().position(|&id| id == frame.id) else { continue };
            if frame.attributed
                && !frame.late
                && frame.req_started_at == Some(pending.started_at)
                && frame.request_register == Some(register)
                && frame.params_len == width
                && frame.error == 0
            {
                pending.matched[i] = Some(*frame);
            }
        }
        let unreadable = pending.unreadable_mask(mask);
        let expired = self.clock_now() >= expires;
        if overran_cutoff || (!status.saw_empty && expired) {
            // An overrun or unproven drain invalidates this attempt. The next
            // one can start only after quarantine, quiet and a proven drain.
            self.line.finish_exchange(false);
            survey.pending = None;
            let retry_mask = if overran_cutoff || unreadable == 0 { mask } else { unreadable };
            survey.retry(retry_mask)?;
            return Ok(None);
        }
        if !status.saw_empty || (unreadable != 0 && !expired) {
            return Ok(None);
        }

        let pending = survey.pending.take().expect("qualification read in progress");
        let closure = self.line.close_exchange(Some(cutoff));
        if closure.started_at != Some(pending.started_at) {
            return Err(EnableSurvey::failed(mask));
        }
        match closure.outcome {
            ClosureOutcome::Quarantined(QuarantineReason::TruncatedWindow) if unreadable != 0 => {
                survey.retry(unreadable)?;
                return Ok(None);
            }
            ClosureOutcome::Quarantined(QuarantineReason::ClosureDeadlineExceeded) if allow() => {
                survey.retry(mask)?;
                return Ok(None);
            }
            ClosureOutcome::Quarantined(_) | ClosureOutcome::NoActiveExchange => {
                return Err(EnableSurvey::failed(mask));
            }
            _ => {}
        }
        if unreadable == 0 {
            survey.retries = 0;
            return Ok(Some(pending.matched));
        }
        survey.retry(unreadable)?;
        Ok(None)
    }

    pub(super) fn build_enable_expiry_diag(
        &self,
        job: Transition,
        survey: &EnableSurvey,
        now: Instant,
    ) -> FeetechEnableExpiryDiag {
        let count = self.servo_ids.len().min(MAX_DOF);
        let phase = match job.phase {
            Phase::Verify => FeetechEnableExpiryPhase::Verify,
            Phase::GoalReadback => FeetechEnableExpiryPhase::Preseed,
            Phase::Preseed => {
                if survey.settings_axis < count || survey.pose_axis < count {
                    FeetechEnableExpiryPhase::Survey
                } else {
                    FeetechEnableExpiryPhase::Preseed
                }
            }
            _ => FeetechEnableExpiryPhase::Verify,
        };
        let elapsed_ms = now
            .saturating_duration_since(survey.started_at)
            .as_millis()
            .min(u128::from(u16::MAX)) as u16;
        let window_ms = job
            .expires
            .saturating_duration_since(survey.started_at)
            .as_millis()
            .min(u128::from(u16::MAX)) as u16;
        let mut axes = [FeetechAxisExpiryProof::EMPTY; MAX_DOF];
        for (axis, slot) in axes.iter_mut().enumerate().take(count) {
            let ev = self.rt.sequence.evidence(axis);
            let post_write_on = ev.state == TorqueReg::On
                && ev.reads > 0
                && ev.request_seq > ev.last_torque_tx_seq;
            let reads = if post_write_on { ev.reads } else { 0 };
            let pair_age_ms = if post_write_on {
                ev.at.map(|at| {
                    now.saturating_duration_since(at)
                        .as_millis()
                        .min(u128::from(u16::MAX)) as u16
                })
            } else {
                None
            };
            let pos_age_ms = self
                .last_feedback_instant
                .get(axis)
                .copied()
                .flatten()
                .map(|at| {
                    now.saturating_duration_since(at)
                        .as_millis()
                        .min(u128::from(u16::MAX)) as u16
                });
            *slot = FeetechAxisExpiryProof {
                servo_id: self.servo_ids[axis],
                reads,
                pair_age_ms,
                pos_age_ms,
            };
        }
        FeetechEnableExpiryDiag {
            phase,
            elapsed_ms,
            window_ms,
            retries: survey.total_retries,
            release_deferrals: survey.release_deferrals,
            axis_count: count as u8,
            axes,
        }
    }
}

fn group_mask(start: usize, end: usize) -> u8 {
    (((1u16 << end) - 1) ^ ((1u16 << start) - 1)) as u8
}

fn start_read<T: Transport>(
    line: &mut Line<T>,
    req: TxRequest,
    packet: &[u8],
    fence: &TxFence,
    sources: &FenceSources<'_>,
    allow: &mut dyn FnMut() -> bool,
) -> Result<Option<PendingRead>, ()> {
    if !line.quiet_for(REPLY_QUIET) {
        return Ok(None);
    }
    let mut discarded = RxSinkBuf::new(line.clock_now());
    let drain = line.pump_bounded(
        PumpBudget {
            max_probes: 8,
            deadline: req.tx_deadline,
            allow_bounded_wait: false,
        },
        &mut discarded,
        allow,
    ).map_err(|_| ())?;
    if !drain.saw_empty || drain.fenced || !line.quiet_for(REPLY_QUIET) {
        return Ok(None);
    }
    let tx = line.tx_qualification_read(req, packet, fence, sources);
    match tx.tx {
        Tx::NotSent(
            TxRefusal::Io(_)
            | TxRefusal::InvalidShape(_)
            | TxRefusal::ByteCeilingExceeded { .. },
        )
        | Tx::Unproven { .. } => Err(()),
        Tx::NotSent(_) => Ok(None),
        Tx::Proven { .. } if tx.overran_deadline || tx.overran_closure => {
            line.finish_exchange(false);
            Err(())
        }
        Tx::Proven { .. } => Ok(Some(PendingRead {
            started_at: tx.started_at,
            matched: [None; ENABLE_READBACK_AXES],
        })),
    }
}
