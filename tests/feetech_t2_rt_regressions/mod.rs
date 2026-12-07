use super::*;

mod scheduled_authority;
#[cfg(feature = "testing")]
mod accepted_reference;
#[cfg(feature = "testing")]
mod deferred_shutdown;
#[cfg(feature = "testing")]
mod torque_off;
#[cfg(feature = "testing")]
mod thermal;
#[cfg(feature = "testing")]
mod enable_failed_disarm;
#[cfg(feature = "testing")]
mod clear_fault_proof_gate;
#[cfg(feature = "testing")]
mod safe_hold_schedule;

const TORQUE: usize = REG_TORQUE_ENABLE as usize;
const OVERLOAD: u8 = 0x20;
const THERMAL: u8 = 0x04;

fn matching_rest_envelope(
    arm_joints: [usize; armd::rt_core::mailbox::MAX_DOF],
    arm_joints_len: usize,
    rest_positions: [f32; armd::rt_core::mailbox::MAX_DOF],
    tolerance: f32,
) -> armd::driver::RestPoseEnvelope {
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

fn enable(driver: &mut FeetechArmDriver<Bus>, bus: &Bus, abort_after_preseed: bool) -> u64 {
    for seq in 1..=25 {
        let io = bus.release(seq, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        if seq == 2 {
            assert!(matches!(
                driver.begin_torque_budgeted(true, 64).unwrap(),
                TorqueProgress::Pending { .. }
            ));
        }
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        if seq == 2 && abort_after_preseed {
            assert!(driver.enable_frames_dispatched());
            assert!(!driver.abort_pending_disable());
            assert!(driver.torque_transition_pending());
            driver.abort_enable();
        }
        let done = if seq >= 2 {
            match driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap() {
                TorqueProgress::Done(outcome) => {
                    assert_eq!(
                        outcome,
                        if abort_after_preseed {
                            TorqueOutcome::Unconfirmed
                        } else {
                            TorqueOutcome::Confirmed
                        }
                    );
                    true
                }
                _ => false,
            }
        } else {
            false
        };
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock.inner.advance(RELEASE_PERIOD);
        if done {
            return seq + 1;
        }
    }
    panic!("enable did not finish");
}

fn hold(driver: &mut FeetechArmDriver<Bus>, targets: &[JointTarget]) -> StopOutput {
    driver
        .rt_ext_mut()
        .unwrap()
        .write_stop_hold(targets)
        .unwrap()
}

fn begin(driver: &mut FeetechArmDriver<Bus>, bus: &Bus, seq: u64) {
    let io = bus.release(seq, 3, 64);
    driver.rt_ext_mut().unwrap().begin_release(io);
    driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
}

fn finish(driver: &mut FeetechArmDriver<Bus>, bus: &Bus) {
    driver.rt_ext_mut().unwrap().service_post_output().unwrap();
    driver.rt_ext_mut().unwrap().end_release();
    bus.clock.inner.advance(RELEASE_PERIOD);
}

#[test]
fn hold_renews_per_write_and_an_axis_reporting_off_cannot_reenergize() {
    let bus = Bus::new(true);
    let mut driver = driver_with_ids(&bus, true, vec![ID, ID + 1]);
    let mut seq = enable(&mut driver, &bus, false);
    let targets = [JointTarget::position(0.2), JointTarget::position(0.2)];
    bus.wire.lock().unwrap().torque_error[..2].copy_from_slice(&[OVERLOAD, THERMAL]);
    let start = bus.clock.now();
    let mut previous = None;
    let mut evidence = [TorqueEvidence::UNKNOWN; 2];
    for step in 0..12 {
        no_alloc(|| {
            begin(&mut driver, &bus, seq);
            if matches!(hold(&mut driver, &targets), StopOutput::Sent { mask: 3 }) {
                if let Some(at) = previous {
                    assert!(bus.clock.now() - at < Duration::from_millis(100));
                }
                previous = Some(bus.clock.now());
                assert!(!matches!(
                    hold(&mut driver, &targets),
                    StopOutput::Sent { .. }
                ));
                driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
                assert_eq!(evidence[0].reads, 0);
            }
            finish(&mut driver, &bus);
            if step == 0 {
                assert_eq!(driver.motor_status[..2], [OVERLOAD, THERMAL]);
            }
        });
        seq += 1;
    }
    assert!(previous.unwrap() - start > Duration::from_millis(100));
    assert!(bus.wire.lock().unwrap().goals_by_axis[0] >= 8);

    // Drop torque before the post-write readback. The next Hold would
    // physically energize this servo if it were still included.
    let loss_before = driver.reported_torque_loss_sample_seq().unwrap();
    loop {
        begin(&mut driver, &bus, seq);
        seq += 1;
        if matches!(hold(&mut driver, &targets), StopOutput::Sent { mask: 3 }) {
            bus.wire.lock().unwrap().regs[0][TORQUE] = 0;
            finish(&mut driver, &bus);
            break;
        }
        assert!(bus.clock.now() - previous.unwrap() < Duration::from_millis(100));
        finish(&mut driver, &bus);
    }
    let before = bus.wire.lock().unwrap().goals_by_axis;
    assert_eq!(
        driver.reported_torque_loss_sample_seq().unwrap(),
        loss_before + 1
    );
    let mut peer_sent = false;
    for step in 0..8 {
        begin(&mut driver, &bus, seq + step);
        let report = driver.write_measured_hold_masked(3, &targets).unwrap();
        assert!(matches!(
            report.joint_status[0],
            armd::driver::JointHoldStatus::UnheldNoVerifiedMode
                | armd::driver::JointHoldStatus::SkippedOff
        ));
        peer_sent |= report.sent_any;
        finish(&mut driver, &bus);
    }
    let wire = bus.wire.lock().unwrap();
    assert_eq!(wire.goals_by_axis[0], before[0]);
    assert_eq!(wire.regs[0][TORQUE], 0);
    assert!(peer_sent);
}

#[test]
fn same_length_reply_after_exchange_expiry_cannot_renew_hold() {
    for (delay, accepted) in [(29, true), (31, false)] {
        let bus = Bus::new(false);
        let mut driver = driver(&bus, false);
        let seq = enable(&mut driver, &bus, false);
        let target = [JointTarget::position(0.2)];
        // The previous On is almost 100 ms old before the goal goes out.
        // The readback deadline starts at the goal, even across that boundary.
        bus.clock.inner.advance(Duration::from_millis(69));
        begin(&mut driver, &bus, seq);
        assert!(matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { mask: 1 }
        ));
        bus.wire.lock().unwrap().delay_next_torque = Some(Duration::from_millis(delay));
        let sent_at = bus.clock.now();
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        driver.rt_ext_mut().unwrap().end_release();
        // While the exact-length reply is withheld no new goal is admitted.
        bus.clock
            .inner
            .advance(Duration::from_millis(20).saturating_sub(bus.clock.now() - sent_at));
        begin(&mut driver, &bus, seq + 1);
        assert!(!matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { .. }
        ));
        driver.rt_ext_mut().unwrap().end_release();
        let ready = bus.wire.lock().unwrap().rx_ready_at.unwrap();
        bus.clock
            .inner
            .advance(ready.saturating_duration_since(bus.clock.now()));
        begin(&mut driver, &bus, seq + 2);
        let mut evidence = [TorqueEvidence::UNKNOWN];
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        assert_eq!(evidence[0].reads, u8::from(accepted));
        assert_eq!(
            evidence[0].request_seq > evidence[0].last_torque_tx_seq,
            accepted
        );
        assert_eq!(
            matches!(hold(&mut driver, &target), StopOutput::Sent { mask: 1 }),
            accepted
        );
        finish(&mut driver, &bus);
    }
}

#[test]
fn same_length_stale_on_and_fresh_off_cannot_renew_hold() {
    for rx in [1, 64] {
        let bus = Bus::new(false);
        let mut driver = driver(&bus, false);
        let seq = enable(&mut driver, &bus, false);
        let target = [JointTarget::position(0.2)];
        begin(&mut driver, &bus, seq);
        assert!(matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { mask: 1 }
        ));
        {
            let mut wire = bus.wire.lock().unwrap();
            assert_eq!(wire.torque_lengths, [3, 4]);
            wire.regs[0][TORQUE] = 0;
            // Replay an On of the current length immediately ahead of the real Off.
            wire.stale_torque_len = Some(5);
        }
        assert!(driver
            .rt_ext_mut()
            .unwrap()
            .tighten_release_allowance(rx, 3));
        finish(&mut driver, &bus);
        assert_eq!(bus.wire.lock().unwrap().last_torque_len, 5);
        let mut evidence = [TorqueEvidence::UNKNOWN];
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        assert_eq!(evidence[0].reads, 0);
        for release in seq + 1..seq + 12 {
            begin(&mut driver, &bus, release);
            assert!(!matches!(
                hold(&mut driver, &target),
                StopOutput::Sent { mask: 1 }
            ));
            finish(&mut driver, &bus);
        }
        let wire = bus.wire.lock().unwrap();
        assert_eq!((wire.goals, wire.regs[0][TORQUE]), (2, 0));
    }
}

#[test]
fn abort_after_preseed_never_grants_hold_from_background_on_reads() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let start = enable(&mut driver, &bus, true);
    let target = [JointTarget::position(0.2)];
    let mut evidence = [TorqueEvidence::UNKNOWN];
    for seq in start..start + 20 {
        begin(&mut driver, &bus, seq);
        assert!(!matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { .. }
        ));
        finish(&mut driver, &bus);
    }
    driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
    assert_eq!((evidence[0].state, evidence[0].reads), (TorqueReg::On, 2));
    let wire = bus.wire.lock().unwrap();
    assert_eq!(wire.goals, 1);
    assert_eq!(wire.regs[0][TORQUE], 1);
}

#[test]
fn short_goal_read_and_protective_disable_never_count_as_proof() {
    let bus = Bus::new(false);
    let mut driver = driver(&bus, false);
    let seq = enable(&mut driver, &bus, false);
    let target = [JointTarget::position(0.2)];
    let mut evidence = [TorqueEvidence::UNKNOWN];
    begin(&mut driver, &bus, seq);
    bus.wire.lock().unwrap().short_register = Some(REG_GOAL_POSITION_L);
    assert!(!matches!(
        hold(&mut driver, &target),
        StopOutput::Sent { .. }
    ));
    assert_eq!(bus.wire.lock().unwrap().goals, 1);
    driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
    assert!(evidence[0].last_torque_tx_seq > evidence[0].request_seq);
    assert_eq!(evidence[0].reads, 0);
    bus.wire.lock().unwrap().short_register = Some(REG_TORQUE_ENABLE);
    finish(&mut driver, &bus);
    let mut seq = seq + 1;
    loop {
        begin(&mut driver, &bus, seq);
        assert!(!matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { mask: 1 }
        ));
        finish(&mut driver, &bus);
        seq += 1;
        if bus.wire.lock().unwrap().short_register.is_none() {
            break;
        }
        assert!(seq < 25, "the short read was never attempted");
    }
    begin(&mut driver, &bus, seq);

    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    bus.wire.lock().unwrap().short_register = Some(REG_TORQUE_ENABLE);
    assert!(matches!(
        driver.begin_disable_torque_budgeted(kind, 64).unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 1);
    driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
    assert_eq!(evidence[0].reads, 0);
    assert!(!matches!(
        hold(&mut driver, &target),
        StopOutput::Sent { .. }
    ));
    finish(&mut driver, &bus);
    for release in seq + 1..seq + 20 {
        let io = bus.release(release, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        let outcome = driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
        driver.rt_ext_mut().unwrap().end_release();
        if matches!(outcome, TorqueProgress::Done(TorqueOutcome::Confirmed)) {
            assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 0);
            assert_eq!(bus.wire.lock().unwrap().goals, 1);
            return;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    panic!("protective disable never confirmed after retry");
}

#[test]
fn protective_disable_follows_hold_in_the_same_release() {
    let bus = Bus::new(true);
    let mut driver = driver(&bus, true);
    let seq = enable(&mut driver, &bus, false);
    let target = [JointTarget::position(0.2)];
    begin(&mut driver, &bus, seq);
    assert!(matches!(
        hold(&mut driver, &target),
        StopOutput::Sent { mask: 1 }
    ));
    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    assert!(matches!(
        driver.begin_disable_torque_budgeted(kind, 64).unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert!(!matches!(
        hold(&mut driver, &target),
        StopOutput::Sent { .. }
    ));
    let wire = bus.wire.lock().unwrap();
    assert_eq!((wire.goals, wire.disables, wire.regs[0][TORQUE]), (2, 1, 0));
    drop(wire);
    finish(&mut driver, &bus);
    for release in seq + 1..seq + 15 {
        let io = bus.release(release, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        let outcome = driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap();
        assert!(!matches!(
            hold(&mut driver, &target),
            StopOutput::Sent { mask: 1 }
        ));
        driver.rt_ext_mut().unwrap().end_release();
        if matches!(outcome, TorqueProgress::Done(TorqueOutcome::Confirmed)) {
            assert_eq!(bus.wire.lock().unwrap().goals, 2);
            return;
        }
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    panic!("same-release protective Off never confirmed");
}

// Step 3/4 admission blocker. Panic/teardown must be able to dispatch the
// bounded ProcessExit protective Off even after the adapter release closes.
#[test]
#[ignore = "T2 step 3: protective disable outside a release"]
fn protective_process_exit_disables_without_an_open_release() {
    let bus = Bus::new(false);
    let mut driver = driver(&bus, false);
    enable(&mut driver, &bus, false);
    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::ProcessExit,
    };
    driver.begin_disable_torque_budgeted(kind, 64).unwrap();
    assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 0);
}

#[test]
fn repeat_requested_disable_keeps_its_verify_job() {
    let bus = Bus::new(false);
    let mut driver = driver(&bus, false);
    let start = enable(&mut driver, &bus, false);
    let mut states = Vec::with_capacity(1);
    let mut set_gate = false;
    let mut evidence = [TorqueEvidence::UNKNOWN];
    let mut req_ctx: Option<armd::driver::ext::RequestedDisableContext> = None;
    for seq in start..start + 25 {
        let io = bus.release(seq, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        driver
            .rt_ext_mut()
            .unwrap()
            .read_executor_step2_feedback(&mut states, io.tx_cutoff)
            .unwrap()
            .unwrap();
        if !set_gate {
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
            set_gate = true;
        }
        if driver.torque_transition_pending()
            || driver.rest_pose_gate_status() == RestPoseGateStatus::Confirmed
        {
            let ctx = *req_ctx.get_or_insert_with(|| {
                let started_at = bus.clock.now();
                armd::driver::ext::RequestedDisableContext {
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
                }
            });
            driver.tx_ext_mut().unwrap().set_requested_disable_context(Some(ctx));
            let progress = driver.begin_torque_budgeted(false, 64).unwrap();
            driver.tx_ext_mut().unwrap().set_requested_disable_context(None);
            if matches!(progress, TorqueProgress::Done(TorqueOutcome::Confirmed)) {
                assert_eq!(bus.wire.lock().unwrap().disables, 1);
                assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 0);
                return;
            }
        }
        driver.tx_ext_mut().unwrap().set_requested_disable_context(req_ctx);
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        driver.tx_ext_mut().unwrap().set_requested_disable_context(None);
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        if evidence[0].state == TorqueReg::Off && evidence[0].reads == 2 {
            // service_post_output finalized the original job in this release.
            // The preceding same-key begin calls occurred during Verify.
            // The original job still confirmed after one write.
            driver.tx_ext_mut().unwrap().set_requested_disable_context(req_ctx);
            assert!(matches!(
                driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            ));
            driver.tx_ext_mut().unwrap().set_requested_disable_context(None);
            assert_eq!(bus.wire.lock().unwrap().disables, 1);
            driver.rt_ext_mut().unwrap().end_release();
            return;
        }
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    panic!("repeated requested disable did not confirm");
}

#[test]
fn one_silent_readback_does_not_starve_the_healthy_peer_hold() {
    let bus = Bus::new(true);
    let mut driver = driver_with_ids(&bus, true, vec![ID, ID + 1]);
    let start = enable(&mut driver, &bus, false);
    let targets = [JointTarget::position(0.2), JointTarget::position(0.2)];
    begin(&mut driver, &bus, start);
    assert!(matches!(
        hold(&mut driver, &targets),
        StopOutput::Sent { mask: 3 }
    ));
    bus.wire.lock().unwrap().silent_mask = 1;
    finish(&mut driver, &bus);
    let started = bus.clock.now();
    let mut last_sent = started;
    for seq in start + 1..start + 18 {
        begin(&mut driver, &bus, seq);
        let before = bus.wire.lock().unwrap().goals_by_axis[1];
        hold(&mut driver, &targets);
        if bus.wire.lock().unwrap().goals_by_axis[1] > before {
            assert!(bus.clock.now() - last_sent < Duration::from_millis(100));
            last_sent = bus.clock.now();
        }
        finish(&mut driver, &bus);
    }
    let wire = bus.wire.lock().unwrap();
    assert_eq!(wire.goals_by_axis[0], 2);
    assert!(wire.goals_by_axis[1] >= 5);
    assert!(last_sent - started > Duration::from_millis(100));
}

#[test]
fn write_window_uses_each_axis_reply_time_even_when_a_peer_times_out() {
    for (latency, renews) in [(5, true), (25, false)] {
        let bus = Bus::new(false);
        let mut driver = driver_with_ids(&bus, false, vec![ID, ID + 1]);
        let seq = enable(&mut driver, &bus, false);
        let targets = [JointTarget::position(0.2), JointTarget::position(0.2)];
        begin(&mut driver, &bus, seq);
        let goal_at = bus.clock.now();
        assert!(matches!(
            hold(&mut driver, &targets),
            StopOutput::Sent { mask: 3 }
        ));
        driver.rt_ext_mut().unwrap().end_release();

        // Model a gap in grants after the goal. Both replies are expected, but
        // only the healthy axis answers, just inside or outside the write window.
        bus.clock.inner.advance(Duration::from_millis(80));
        {
            let mut wire = bus.wire.lock().unwrap();
            wire.silent_mask = 1;
            wire.delay_next_torque = Some(Duration::from_millis(latency));
        }
        begin(&mut driver, &bus, seq + 1);
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        driver.rt_ext_mut().unwrap().end_release();
        let rx_at = bus.wire.lock().unwrap().rx_ready_at.unwrap();
        assert_eq!(rx_at - goal_at < Duration::from_millis(100), renews);
        bus.clock.inner.advance(rx_at - bus.clock.now());
        begin(&mut driver, &bus, seq + 2);
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock
            .inner
            .advance(goal_at + Duration::from_millis(120) - bus.clock.now());
        begin(&mut driver, &bus, seq + 3);
        let mut evidence = [TorqueEvidence::UNKNOWN; 2];
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        assert_eq!((evidence[1].reads, evidence[1].at), (1, Some(rx_at)));
        finish(&mut driver, &bus);

        begin(&mut driver, &bus, seq + 4);
        hold(&mut driver, &targets);
        assert_eq!(
            bus.wire.lock().unwrap().goals_by_axis[..2],
            [2, 2 + u16::from(renews)]
        );
        driver.rt_ext_mut().unwrap().end_release();
    }
}

#[test]
fn enable_refreshes_expired_axis_proof_before_confirming_all_axes() {
    let bus = Bus::new(false);
    let mut driver = driver_with_ids(&bus, false, vec![ID, ID + 1]);
    let target = [JointTarget::position(0.2), JointTarget::position(0.2)];
    let mut evidence = [TorqueEvidence::UNKNOWN; 2];
    let mut initial_pair = None;
    let mut peer_returned = false;
    for seq in 1..=26 {
        let io = bus.release(seq, 3, 64);
        driver.rt_ext_mut().unwrap().begin_release(io);
        if seq == 2 {
            driver.begin_torque_budgeted(true, 64).unwrap();
        }
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        if seq == 2 {
            assert!(driver.enable_frames_dispatched());
            bus.wire.lock().unwrap().silent_mask = 2;
        }
        let confirmed = seq >= 2
            && matches!(
                driver.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            );
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        if initial_pair.is_none() && evidence[0].reads == 2 {
            initial_pair = evidence[0].at;
        }
        if confirmed {
            assert!(peer_returned);
            for proof in evidence {
                assert_eq!((proof.state, proof.reads), (TorqueReg::On, 2));
                let at = proof.at.unwrap();
                assert!(at > initial_pair.unwrap());
                assert!(bus.clock.now() - at < Duration::from_millis(100));
            }
            driver.rt_ext_mut().unwrap().end_release();
            bus.clock.inner.advance(RELEASE_PERIOD);
            begin(&mut driver, &bus, seq + 1);
            assert!(matches!(
                hold(&mut driver, &target),
                StopOutput::Sent { mask: 3 }
            ));
            driver.rt_ext_mut().unwrap().end_release();
            return;
        }
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock.inner.advance(RELEASE_PERIOD);
        if !peer_returned
            && initial_pair.is_some_and(|at| bus.clock.now() - at > Duration::from_millis(110))
        {
            bus.wire.lock().unwrap().silent_mask = 0;
            peer_returned = true;
        }
    }
    panic!("enable never reached two fresh proofs on both axes");
}

#[test]
fn contradicting_on_revokes_disarm_before_its_exchange_drains() {
    let bus = Bus::new(false);
    let mut driver = driver(&bus, false);
    let mut disarmed = false;
    for seq in 1..=35 {
        begin(&mut driver, &bus, seq);
        if disarmed {
            assert!(driver.rt_ext_mut().unwrap().tighten_release_allowance(1, 3));
        }
        let disarmed_before_rx = driver.is_hardware_disarmed_confirmed();
        let previous_len = bus.wire.lock().unwrap().last_torque_len;
        driver.rt_ext_mut().unwrap().service_post_output().unwrap();
        if disarmed && bus.wire.lock().unwrap().last_torque_len != previous_len {
            assert!(disarmed_before_rx);
            let mut evidence = [TorqueEvidence::UNKNOWN];
            driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
            assert_eq!((evidence[0].state, evidence[0].reads), (TorqueReg::Off, 0));
            assert!(!driver.is_hardware_disarmed_confirmed());
            driver.rt_ext_mut().unwrap().end_release();
            return;
        }
        if driver.is_hardware_disarmed_confirmed() && !disarmed {
            disarmed = true;
            bus.wire.lock().unwrap().regs[0][TORQUE] = 1;
        }
        driver.rt_ext_mut().unwrap().end_release();
        bus.clock.inner.advance(RELEASE_PERIOD);
    }
    panic!("fixture never delivered a contradictory torque reply");
}

#[cfg(feature = "testing")]
mod line_a1;
mod operation_key;
