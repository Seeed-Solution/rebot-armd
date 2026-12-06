use super::*;

fn assert_goal_failure(
    driver: &mut FeetechArmDriver<QualificationBus>,
    first_release: u64,
    servo_id: u8,
    register: &'static str,
) {
    let mut failure = None;
    for seq in first_release..first_release + 32 {
        match release(driver, seq, false) {
            Err(error) => failure = Some(error),
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
                if driver.transport().torque.iter().any(|&value| value != 0) =>
            {
                panic!("Enable confirmed without verified GOAL_POSITION");
            }
            Ok(_) => {}
        }
        if failure.is_some() && driver.transport().torque == [0; 6] {
            break;
        }
    }
    assert!(
        matches!(failure, Some(ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
            servo_id: actual_id,
            register: actual_register,
            observed: None,
            expected: 2114,
            ..
        })) if actual_id == servo_id && actual_register == register),
        "{failure:?}"
    );
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_disables_all_after_missing_reply_retries() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    driver.line.transport_mut().drop_read = Some((4, feetech::REG_GOAL_POSITION));
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);

    let first_release = driver.control_release_id + 1;
    assert_goal_failure(&mut driver, first_release, 4, "goal");
    let reads = &driver.transport().reads;
    assert_eq!(
        reads
            .iter()
            .filter(|read| (read.0, read.1, read.3) == (feetech::REG_GOAL_POSITION, 2, 0b00_1111))
            .count(),
        3,
        "{reads:?}"
    );
}

#[test]
fn feetech_goal_readback_disables_all_on_enable_expiry() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);
    let first_release = driver.control_release_id + 1;
    driver
        .line
        .transport_mut()
        .clock
        .advance(QUALIFICATION_ENABLE_WINDOW);

    assert_goal_failure(&mut driver, first_release, 1, "Enable proof expired");
}

#[test]
fn feetech_goal_readback_disables_for_present_drift_after_enable() {
    assert_delayed_present_drift_disables(None);
    assert_delayed_present_drift_disables(Some(4));
}

fn assert_delayed_present_drift_disables(position_alarm: Option<u8>) {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let confirmed = (1..=38)
        .find(|&seq| {
            matches!(
                release(&mut driver, seq, seq == 1).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            )
        })
        .expect("Enable did not confirm");
    assert_eq!(driver.transport().goal, [2048; 6]);
    assert_eq!(driver.transport().torque, [1; 6]);
    driver.line.transport_mut().present[3] = 1664;
    driver.line.transport_mut().position_alarm = position_alarm;
    let started = driver.clock_now();
    let reads_before_drift = driver.transport().reads.len();
    // One 13.6 ms ancillary read fits; authority plus pose in one slot does not.
    driver.line.transport_mut().reply_latency = Some(Duration::from_micros(13_600));

    let mut error = None;
    for seq in confirmed + 1..=confirmed + 20 {
        if let Err(err) = release_with_budget(&mut driver, seq, false, Duration::from_millis(18)) {
            error = Some(err);
        }
        if error.is_some() && driver.transport().torque == [0; 6] {
            break;
        }
    }

    assert!(
        matches!(
            error,
            Some(ArmDriverError::FeetechGoalMismatch(
                FeetechGoalMismatchInfo {
                    servo_id: 4,
                    register: "present position",
                    expected: 2048,
                    observed: Some(1664),
                    expiry_diag: None,
                }
            ))
        ),
        "{error:?}; monitor reads: {:?}",
        &driver.transport().reads[reads_before_drift..]
    );
    assert!(driver.clock_now() - started < Duration::from_millis(500));
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_protects_with_ordinary_release_io_closed() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);
    let now = driver.clock_now();
    let seq = driver.control_release_id + 1;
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
    driver.rt_abort_enable();
    // The executor withdraws its ordinary I/O allowance once E-stop is latched.
    driver.set_tx_release_deadline(Some(now));
    driver.tighten_release_allowance(0, 0);
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_checks_present_with_correct_goal() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    driver.line.transport_mut().present[2] = 2074;
    driver.line.transport_mut().present[3] = 2073;
    assert_eq!(driver.transport().goal, [2114; 6]);

    let first = driver.control_release_id + 1;
    let error = (first..first + 32).find_map(|seq| release(&mut driver, seq, false).err());
    assert!(
        matches!(
            error,
            Some(ArmDriverError::FeetechGoalMismatch(
                FeetechGoalMismatchInfo {
                    servo_id: 4,
                    register: "present position",
                    expected: 2114,
                    observed: Some(2073),
                    expiry_diag: None,
                }
            ))
        ),
        "{error:?}"
    );
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_protects_if_new_goal_is_unproven_during_initial_monitor() {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let confirmed = (1..=38)
        .find(|&seq| {
            matches!(
                release(&mut driver, seq, seq == 1).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            )
        })
        .expect("Enable did not confirm");

    driver.rt_record_goal_write(
        TxClass::Motion,
        &[(4, 2114)],
        1 << 3,
        driver.clock_now(),
        false,
    );
    let error = release(&mut driver, confirmed + 1, false).unwrap_err();
    assert!(
        matches!(
            error,
            ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
                servo_id: 4,
                register: "commanded goal",
                expected: 2114,
                observed: None,
                expiry_diag: None,
            })
        ),
        "{error:?}"
    );
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_enable_expiry_message_includes_phase_window_axes_retries_and_deferrals() {
    // Case 1: Expiry during preseed (GoalReadback) after a dropped read retry and a release deferral.
    {
        let mut driver = qualified([2114; 6], [0; 6]);
        probe(&mut driver);
        driver.line.transport_mut().drop_read_once = Some((1, feetech::REG_GOAL_POSITION));
        enable_until_write_or_refusal(&mut driver).unwrap();
        let mut seq = driver.control_release_id + 1;
        // Run one release with a tiny budget (forces a release deferral) and a few normal releases
        // so the dropped goal read triggers a retry.
        let _ = release_with_budget(&mut driver, seq, false, Duration::from_micros(1));
        seq += 1;
        for _ in 0..4 {
            let _ = release(&mut driver, seq, false);
            seq += 1;
        }
        driver
            .line
            .transport_mut()
            .clock
            .advance(QUALIFICATION_ENABLE_WINDOW);

        let error = (seq..seq + 8)
            .find_map(|s| release(&mut driver, s, false).err())
            .expect("expected Enable proof expired error");
        let ArmDriverError::FeetechGoalMismatch(info) = &error else {
            panic!("expected FeetechGoalMismatch, got {error:?}");
        };
        let diag = info.expiry_diag.expect("expiry_diag must be populated");
        assert_eq!(diag.phase, FeetechEnableExpiryPhase::Preseed);
        assert_eq!(diag.window_ms, 750);
        assert!(diag.elapsed_ms >= 750, "elapsed_ms={}", diag.elapsed_ms);
        assert!(diag.retries >= 1, "expected >=1 retry, got {}", diag.retries);
        assert!(
            diag.release_deferrals >= 1,
            "expected >=1 release deferral, got {}",
            diag.release_deferrals
        );
        assert_eq!(diag.axis_count, 6);
        let msg = error.to_string();
        assert!(msg.contains("phase=preseed"), "expected phase=preseed in: {msg}");
        assert!(msg.contains("/750ms"), "expected elapsed/750ms in: {msg}");
        assert!(msg.contains("retries="), "expected retries= in: {msg}");
        assert!(msg.contains("defers="), "expected defers= in: {msg}");
        assert!(msg.contains("axes=1:") && msg.contains(",6:"), "expected per-axis proof in: {msg}");
        // Bounded formatting into SAFETY_LOG_TEXT_CAPACITY must preserve the diagnostic block.
        let mut bounded = crate::safety::BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
        error.write_bounded(&mut bounded);
        assert!(bounded.as_str().contains("phase=preseed"), "{}", bounded.as_str());
        assert!(bounded.as_str().contains("/750ms"), "{}", bounded.as_str());
        assert!(bounded.as_str().contains("axes=1:"), "{}", bounded.as_str());
    }

    // Case 2: Expiry during Verify (after goal & present-position readback completed, before
    // all axes accumulate 2 agreeing post-write torque reads).
    {
        let mut driver = qualified([2114; 6], [0; 6]);
        probe(&mut driver);
        enable_until_write_or_refusal(&mut driver).unwrap();
        let mut seq = driver.control_release_id + 1;
        // Advance until Phase::Verify is reached, then drop torque reads so proof cannot complete.
        for _ in 0..24 {
            let _ = release(&mut driver, seq, false);
            seq += 1;
            if matches!(driver.rt.transition.map(|t| t.phase), Some(Phase::Verify)) {
                break;
            }
        }
        assert!(
            matches!(driver.rt.transition.map(|t| t.phase), Some(Phase::Verify)),
            "expected to reach Phase::Verify"
        );
        // Let one group read succeed or stay partial, then expire the 750 ms window.
        driver.line.transport_mut().drop_read = Some((1, feetech::REG_TORQUE_ENABLE));
        let _ = release(&mut driver, seq, false);
        seq += 1;
        driver
            .line
            .transport_mut()
            .clock
            .advance(QUALIFICATION_ENABLE_WINDOW);

        let error = (seq..seq + 8)
            .find_map(|s| release(&mut driver, s, false).err())
            .expect("expected Enable proof expired error in Verify");
        let ArmDriverError::FeetechGoalMismatch(info) = &error else {
            panic!("expected FeetechGoalMismatch, got {error:?}");
        };
        let diag = info.expiry_diag.expect("expiry_diag must be populated");
        assert_eq!(diag.phase, FeetechEnableExpiryPhase::Verify);
        assert_eq!(diag.window_ms, 750);
        assert!(diag.elapsed_ms >= 750, "elapsed_ms={}", diag.elapsed_ms);
        assert_eq!(diag.axis_count, 6);
        assert!(diag.axes[0].pos_age_ms().is_some(), "expected position age on axis 1");
        let msg = error.to_string();
        assert!(msg.contains("phase=verify"), "expected phase=verify in: {msg}");
        assert!(msg.contains("/750ms"), "expected elapsed/750ms in: {msg}");
        assert!(msg.contains("retries="), "expected retries= in: {msg}");
        assert!(msg.contains("defers="), "expected defers= in: {msg}");
        assert!(msg.contains("axes=1:") && msg.contains(",6:"), "expected per-axis proof in: {msg}");
    }
}

#[test]
fn feetech_enable_survey_expiry_includes_bounded_diag_and_keeps_prewrite_semantics() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    driver.line.transport_mut().drop_read_once = Some((1, feetech::REG_MIN_ANGLE_LIMIT_L));
    let _ = release(&mut driver, 1, true);
    // Tiny release budget forces a release deferral during Phase::Preseed survey.
    let _ = release_with_budget(&mut driver, 2, false, Duration::from_micros(1));
    // Run enough releases for the dropped settings read to trigger a retry while still in survey.
    let mut seq = 3;
    for _ in 0..3 {
        let _ = release(&mut driver, seq, false);
        seq += 1;
    }
    assert!(
        driver.transport().writes.is_empty(),
        "preseed must not have been written before survey expiry"
    );
    assert_eq!(driver.transport().torque, [0; 6]);

    driver
        .line
        .transport_mut()
        .clock
        .advance(QUALIFICATION_ENABLE_WINDOW);

    let error = (seq..seq + 8)
        .find_map(|s| release(&mut driver, s, false).err())
        .expect("expected survey expiry error");

    // Pre-preseed expiry must keep protection behaviour unchanged: zero writes, torque stays off.
    assert!(
        driver.transport().writes.is_empty(),
        "survey expiry must not dispatch preseed or protective disable writes"
    );
    assert_eq!(driver.transport().torque, [0; 6]);

    let ArmDriverError::FeetechEnableSurveyExpired(info) = &error else {
        panic!("expected FeetechEnableSurveyExpired, got {error:?}");
    };
    assert_ne!(info.unreadable_mask, 0);
    assert_eq!(info.expiry_diag.phase, FeetechEnableExpiryPhase::Survey);
    assert_eq!(info.expiry_diag.window_ms, 750);
    assert!(info.expiry_diag.elapsed_ms >= 750);
    assert!(info.expiry_diag.retries >= 1);
    assert!(info.expiry_diag.release_deferrals >= 1);
    assert_eq!(info.expiry_diag.axis_count, 6);

    let msg = error.to_string();
    assert!(
        msg.starts_with(crate::model::FEETECH_POSITION_OUTSIDE_LIMITS),
        "survey expiry must keep FEETECH_POSITION_OUTSIDE_LIMITS error prefix: {msg}"
    );
    assert!(
        msg.contains("phase=survey"),
        "expected phase=survey in survey expiry diagnostic: {msg}"
    );
    assert!(
        msg.contains("/750ms"),
        "expected elapsed/750ms in survey expiry diagnostic: {msg}"
    );
    assert!(
        msg.contains("retries=") && !msg.contains("retries=0"),
        "expected retries>=1 in survey expiry diagnostic: {msg}"
    );
    assert!(
        msg.contains("defers=") && !msg.contains("defers=0"),
        "expected defers>=1 in survey expiry diagnostic: {msg}"
    );
    assert!(
        msg.contains("axes=1:") && msg.contains(",6:"),
        "expected per-axis proof in survey expiry diagnostic: {msg}"
    );

    let mut bounded =
        crate::safety::BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::empty();
    error.write_bounded(&mut bounded);
    assert!(
        bounded.as_str().contains("phase=survey") && bounded.as_str().contains("axes=1:"),
        "bounded survey expiry text must preserve diagnostic: {}",
        bounded.as_str()
    );
}
