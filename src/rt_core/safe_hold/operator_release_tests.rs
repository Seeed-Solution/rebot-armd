use super::*;
use crate::diagnostics::alloc::{snapshot_counts, time_this_thread, AllocCounts};
use crate::driver::rt_contract::{
    IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds, StopOutput, TorqueEvidence,
};
use crate::driver::ArmDriverError;
use crate::model::DriverCapabilities;

struct ReleaseDriver {
    now: Instant,
    submissions: u32,
    release_polls: u32,
    submit_count: u32,
    last_hold: u64,
    j7_speed: f32,
    incomplete_axis: bool,
    off_rest: bool,
    bus_ok: bool,
    outcome: Option<TorqueOutcome>,
    qualified: bool,
    blocked_by_hold_cadence: bool,
    rest_pose_gate: RestPoseGateStatus,
    seqs: [u64; MAX_DOF],
    has_seqs: bool,
    poll_round_seq: u64,
    poll_failed_seq: u64,
    last_failure_at: Option<Instant>,
    feetech_startup_off_capable: bool,
    torque_off_verified_at: Option<Instant>,
    torque_off_fresh_window: Duration,
    torque_any_on: bool,
    advance_on_begin_release: Option<Duration>,
}

impl ArmDriver for ReleaseDriver {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        unreachable!()
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        unreachable!()
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        unreachable!()
    }

    fn clock_now(&self) -> Instant {
        self.now
    }

    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        out[..7].fill(JointState::default());
        out[6].velocity = self.j7_speed;
        if self.off_rest {
            out[0].position = 0.4;
        }
        Ok((0, false))
    }

    fn is_feedback_valid(&self) -> bool {
        self.bus_ok
    }

    fn feedback_all_within(&self, _: usize, _: Duration) -> bool {
        self.bus_ok
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.fill(Some(Duration::ZERO));
        if self.incomplete_axis {
            out[6] = None;
        }
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        if self.has_seqs {
            out.extend_from_slice(&self.seqs[..7]);
        }
    }

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            ..DriverCapabilities::default()
        }
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<crate::driver::HoldPassReport, ArmDriverError> {
        assert_eq!(mask & self.safe_hold_release_affected_mask(), 0);
        self.last_hold = mask;
        Ok(crate::driver::HoldPassReport::empty(targets.len()))
    }

    fn begin_safe_hold_release(
        &mut self,
        estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        _: Instant,
        _: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if let Some(advance) = self.advance_on_begin_release {
            self.now += advance;
        }
        if let Some(off_deadline) = estop.off_evidence_deadline() {
            if self.now >= off_deadline {
                return Err(ArmDriverError::ProtocolStatic("FEETECH_OFF_EVIDENCE_EXPIRED"));
            }
        }
        if !estop.authorize_release_dispatch() {
            return Err(ArmDriverError::EstopInhibited);
        }
        self.submissions += self.submit_count;
        Ok(TorqueProgress::Pending { wake: self.now })
    }

    fn hold_cadence_blocks_release(&self) -> bool {
        self.blocked_by_hold_cadence
    }

    fn rest_pose_gate_status(&self) -> RestPoseGateStatus {
        self.rest_pose_gate
    }

    fn safe_hold_release_affected_mask(&self) -> u64 {
        (1u64 << self.submissions) - 1
    }

    fn poll_safe_hold_release(
        &mut self,
        _: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        _: Instant,
        _: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.release_polls += 1;
        Ok(self.outcome.map_or(
            TorqueProgress::Pending { wake: self.now },
            TorqueProgress::Done,
        ))
    }
}

impl RtDriverExt for ReleaseDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: 7,
            max_rx_per_release: 7,
            worst_unit_time: Duration::from_micros(150),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(100),
            evidence_reads_required: 1,
            exempt_tx: Default::default(),
        }
    }

    fn begin_release(&mut self, _: ReleaseIo) {}

    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: true,
        }
    }

    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize {
        0
    }

    fn feedback_round_stats(&self) -> Option<crate::driver::rt_contract::FeedbackRoundStats> {
        self.has_seqs
            .then_some(crate::driver::rt_contract::FeedbackRoundStats {
                rounds_complete: self.poll_round_seq,
                rounds_failed: self.poll_failed_seq,
                last_failure_at: self.last_failure_at,
            })
    }

    fn startup_all_off_verified_since(&self, since: Instant) -> Option<Instant> {
        if self.feetech_startup_off_capable && !self.torque_any_on {
            self.torque_off_verified_at.and_then(|at| {
                let exp = at + self.torque_off_fresh_window;
                (at > since && self.now < exp).then_some(exp)
            })
        } else {
            None
        }
    }

    fn write_stop_hold(&mut self, _: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        unreachable!()
    }

    fn doc_based_unqualified(&self) -> bool {
        !self.qualified
    }
}

fn fixture() -> (
    SafeHoldBuffers,
    SafeHoldControl,
    std::sync::Arc<EstopState>,
    ReleaseDriver,
    crate::auth::OperatorAuth,
    OperatorGrant,
) {
    let now = Instant::now();
    let mut policy = crate::model::RestingPosePolicy::rebot_dm();
    policy.position_tolerances.push(0.08);
    policy.support_torque_limits.clear();
    let config = ArmConfig {
        dof: 7,
        home_positions: vec![0.0; 7],
        resting_pose: Some(policy),
        ..ArmConfig::default()
    };
    let mut buffers = SafeHoldBuffers::from_config(&config, Duration::from_millis(10));
    let control = SafeHoldControl::new();
    let estop = std::sync::Arc::new(EstopState::new());
    buffers.attach_stop_mirrors(estop.clone(), Default::default(), None);
    let auth = crate::auth::OperatorAuth::enforced("123456", 30);
    let (token, _) = auth.unlock("123456").unwrap();
    let grant = auth.operator_grant(Some(&token));
    let driver = ReleaseDriver {
        now,
        submissions: 0,
        release_polls: 0,
        submit_count: 7,
        last_hold: 0,
        j7_speed: 0.0,
        incomplete_axis: false,
        off_rest: false,
        bus_ok: true,
        outcome: None,
        qualified: true,
        blocked_by_hold_cadence: false,
        rest_pose_gate: RestPoseGateStatus::Confirmed,
        seqs: [0; MAX_DOF],
        has_seqs: false,
        poll_round_seq: 0,
        poll_failed_seq: 0,
        last_failure_at: None,
        feetech_startup_off_capable: false,
        torque_off_verified_at: None,
        torque_off_fresh_window: Duration::from_millis(100),
        torque_any_on: false,
        advance_on_begin_release: None,
    };
    (buffers, control, estop, driver, auth, grant)
}

fn tick(buffers: &mut SafeHoldBuffers, ctrl: &SafeHoldControl, driver: &mut ReleaseDriver) {
    let now = driver.now;
    buffers.step_driver_with_shadow(
        driver,
        ctrl,
        now + Duration::from_millis(10),
        &mut || now,
        None,
    );
}

#[test]
fn fashionstar_hold_cadence_blocks_release_through_zero_offsets() {
    use crate::driver::{zero_offset::ZeroOffsetDriver, FashionStarArmDriver};
    use crate::transport::MockTransport;

    let driver = FashionStarArmDriver::new(MockTransport::new(), vec![1]);
    assert!(driver.rt_ext().is_none());
    assert!(ZeroOffsetDriver::new(Box::new(driver), &[0.1]).hold_cadence_blocks_release());
}

#[test]
fn hold_cadence_refuses_release_without_disabling_even_with_valid_rest() {
    let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
    driver.blocked_by_hold_cadence = true;
    tick(&mut buffers, &control, &mut driver);
    assert!(control.endpoint.latest().unwrap().release_refusal.is_none());
    assert_eq!(
        control.operator_release_refusal(&estop, driver.now).map(|status| status.refusal()),
        Some("fashionstar_hold_cadence")
    );

    // Exercise the writer-side veto independently of the HTTP admission check.
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(control.operator_release_status().refusal(), "fashionstar_hold_cadence");
    assert_eq!(driver.submissions, 0);
    assert_eq!(driver.last_hold, 0b111_1111);
    assert!(!estop.release_dispatching());
}

#[test]
fn initial_release_requires_the_driver_rest_window_even_at_fresh_measured_rest() {
    use OperatorReleaseStatus::*;
    use RestPoseGateStatus::*;

    let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
    let submitter = control.try_lock_operator_release().unwrap();
    for (gate, refusal) in [
        (PendingDrainOrWindow, StaleFeedback),
        (StaleOrMissing, StaleFeedback),
        (RefusedNonRest, OffRest),
    ] {
        driver.rest_pose_gate = gate;
        tick(&mut buffers, &control, &mut driver);
        let sample = control.endpoint.latest().unwrap();
        assert!(sample.feedback_valid && sample.capabilities.velocity_feedback);
        assert!(sample.states[..sample.dof].iter().all(|state| state.position == 0.0));
        assert!(control.operator_release_refusal(&estop, driver.now) == Some(refusal));

        // A request can be queued just before the evidence window becomes invalid.
        control.submit_operator_release(grant, &submitter);
        tick(&mut buffers, &control, &mut driver);
        assert!(control.operator_release_status() == refusal);
        assert!(!estop.release_dispatching());
        assert_eq!(driver.submissions, 0);
        assert_eq!(driver.last_hold, 0b111_1111);
    }

    driver.rest_pose_gate = RestPoseGateStatus::Confirmed;
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(estop.release_dispatching());
    assert_eq!(driver.submissions, 7);
}

#[test]
fn release_ticks_allocate_nothing_and_confirm_after_one_submission_per_axis() {
    let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    time_this_thread();
    let before = snapshot_counts();
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(snapshot_counts().delta_since(before), AllocCounts::ZERO);
    assert_eq!(driver.submissions, 7);
    assert!(estop.is_latched());
    assert!(estop.release_dispatching());
    assert!(!control.operator_release_confirmed());

    estop.request_operator_estop();
    driver.outcome = Some(TorqueOutcome::Confirmed);
    time_this_thread();
    let before = snapshot_counts();
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(snapshot_counts().delta_since(before), AllocCounts::ZERO);
    assert_eq!(driver.submissions, 7);
    assert!(control.operator_release_confirmed());
    assert!(estop.is_latched() && estop.release_vetoed());
}

#[test]
fn release_refuses_off_rest_missing_j7_and_bus_loss_before_any_submission() {
    use OperatorReleaseStatus::*;
    for (status, off_rest, incomplete_axis, bus_ok) in [
        (OffRest, true, false, true),
        (StaleFeedback, false, true, true),
        (BusLoss, false, false, false),
    ] {
        let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
        driver.off_rest = off_rest;
        driver.incomplete_axis = incomplete_axis;
        driver.bus_ok = bus_ok;
        let submitter = control.try_lock_operator_release().unwrap();
        control.submit_operator_release(grant, &submitter);
        tick(&mut buffers, &control, &mut driver);
        assert!(control.operator_release_status() == status);
        assert_eq!(driver.submissions, 0);
        assert!(!estop.release_dispatching());
    }
}

#[test]
fn every_non_entry_cause_vetoes_before_dispatch() {
    use OperatorReleaseStatus::EstopLatched;
    for latch in [
        EstopState::request_operator_estop,
        EstopState::request_watchdog_estop,
        EstopState::request_and_latch,
    ] {
        let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
        let submitter = control.try_lock_operator_release().unwrap();
        control.submit_operator_release(grant, &submitter);
        latch(&estop);
        tick(&mut buffers, &control, &mut driver);
        assert!(control.operator_release_status() == EstopLatched);
        assert_eq!(driver.submissions, 0);
    }
}

#[test]
fn only_doc_based_adapters_may_complete_unconfirmed() {
    for qualified in [true, false] {
        let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
        driver.qualified = qualified;
        let submitter = control.try_lock_operator_release().unwrap();
        control.submit_operator_release(grant, &submitter);
        tick(&mut buffers, &control, &mut driver);
        driver.outcome = Some(TorqueOutcome::Unconfirmed);
        tick(&mut buffers, &control, &mut driver);
        assert_eq!(control.operator_release_confirmed(), !qualified);
        assert_eq!(driver.submissions, 7);
        assert!(estop.is_latched());
    }
}

#[test]
fn release_refuses_a_hung_writer_and_still_vetoes_after_recovery() {
    use crate::rt_core::writer_monitor::Phase;

    let (mut buffers, control, estop, mut driver, _auth, _grant) = fixture();
    tick(&mut buffers, &control, &mut driver);
    control.progress.configure(Duration::from_millis(10));
    control.progress.enter(Phase::SafeHold);
    assert!(control
        .progress
        .trip_current_phase_for_test(&estop, &Default::default()));
    assert!(
        control.operator_release_refusal(&estop, driver.now)
            == Some(OperatorReleaseStatus::WriterHung)
    );
    tick(&mut buffers, &control, &mut driver);
    assert!(!control.progress.hung());
    assert!(
        control.operator_release_refusal(&estop, driver.now)
            == Some(OperatorReleaseStatus::EstopLatched)
    );
    assert_eq!(driver.submissions, 0);
}

#[test]
fn partial_release_services_remaining_axes_when_the_full_window_is_stale() {
    let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
    driver.submit_count = 1;
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(estop.release_dispatching());
    assert_eq!(driver.submissions, 1);

    driver.rest_pose_gate = RestPoseGateStatus::StaleOrMissing;
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(driver.release_polls, 1);
    assert_eq!(driver.last_hold, 0b111_1110);
    assert!(!control.operator_release_confirmed());
    assert_eq!(driver.submissions, 1);
}

#[test]
fn partial_dispatch_continues_holding_untouched_axes_and_requires_j7_rest() {
    let (mut buffers, control, estop, mut driver, _auth, grant) = fixture();
    driver.submit_count = 1;
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(driver.submissions, 1);
    assert_eq!(driver.last_hold, 0b111_1110);
    assert!(estop.release_dispatching());

    driver.j7_speed = 1.0;
    driver.outcome = Some(TorqueOutcome::Confirmed);
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(driver.last_hold, 0b111_1110);
    assert!(!control.operator_release_confirmed());

    driver.now += STOPPED_DISABLE_REQUEST_LIFETIME;
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == OperatorReleaseStatus::DisableUnconfirmed);
    assert_eq!(driver.last_hold, 0b111_1110);
    assert_eq!(driver.submissions, 1);
}

#[path = "operator_release_recovery_tests.rs"]
mod recovery_tests;
