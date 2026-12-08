//! Unit tests for recovered-bus all-OFF SAFE-HOLD release proof (SURVEY-BUSLOSS Part B).

use super::*;

fn startup_all_off_bus_loss_fixture() -> (
    SafeHoldBuffers,
    SafeHoldControl,
    std::sync::Arc<EstopState>,
    ReleaseDriver,
    crate::auth::OperatorAuth,
    OperatorGrant,
) {
    let (mut buffers, control, estop, mut driver, auth, grant) = fixture();
    buffers.restrict_startup_hold(&control, 0);
    control.mark_active(SafeHoldReason::StartupEnergized);
    driver.has_seqs = true;
    driver.feetech_startup_off_capable = true;
    // Tick 1 fails feedback -> latches bus_loss_latched and records last_failed_feedback_drv_at.
    driver.bus_ok = false;
    tick(&mut buffers, &control, &mut driver);
    assert!(control.bus_loss_latched());
    assert!(control.holding_unconfirmed());
    (buffers, control, estop, driver, auth, grant)
}

fn advance_all_axes(driver: &mut ReleaseDriver, step: Duration) {
    driver.now += step;
    driver.poll_round_seq += 1;
    for seq in &mut driver.seqs[..7] {
        *seq += 1;
    }
}

#[test]
fn recovered_bus_all_off_zero_dispatch_without_operator_request() {
    let (mut buffers, control, estop, mut driver, _auth, _grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);

    assert!(control.operator_release_refusal(&estop, driver.now).is_none());
    // Multiple additional ticks with no operator request -> zero dispatch.
    for _ in 0..3 {
        advance_all_axes(&mut driver, Duration::from_millis(20));
        driver.torque_off_verified_at = Some(driver.now);
        tick(&mut buffers, &control, &mut driver);
    }
    assert_eq!(driver.submissions, 0);
    assert!(!estop.release_dispatching());
    assert!(!control.operator_release_confirmed());
}

#[test]
fn recovered_bus_refuses_one_round_only_and_frozen_axis_with_zero_dispatch() {
    use OperatorReleaseStatus::BusLoss;

    // 1) One recovered round only -> BusLoss, zero dispatch.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);
    assert!(!estop.release_dispatching());

    // 2) Frozen axis (axes 0..6 advance 3 rounds, axis 6 stays frozen at 0) -> BusLoss, zero dispatch.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    for _ in 0..3 {
        driver.now += Duration::from_millis(20);
        for seq in &mut driver.seqs[..6] {
            *seq += 1;
        }
        driver.torque_off_verified_at = Some(driver.now);
        tick(&mut buffers, &control, &mut driver);
    }
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);
    assert!(!estop.release_dispatching());
}

#[test]
fn recovered_bus_refuses_stale_or_on_torque_evidence_with_zero_dispatch() {
    use OperatorReleaseStatus::BusLoss;

    // 1) OFF evidence predating the failed feedback check -> BusLoss.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    let failed_at = driver.now;
    driver.bus_ok = true;
    driver.torque_off_verified_at = Some(failed_at); // not strictly after failed_at
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);

    // 2) OFF evidence expired past TORQUE_FRESH -> BusLoss.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    let off_at = driver.now;
    driver.torque_off_verified_at = Some(off_at);
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(120)); // exceeds 100ms fresh window
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);

    // 3) Axis reporting ON -> BusLoss.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    driver.torque_any_on = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);
}

#[test]
fn recovered_bus_refuses_off_rest_and_renewed_loss_between_preflight_and_dispatch() {
    use OperatorReleaseStatus::{BusLoss, OffRest};

    // 1) Recovered bus all-OFF, yet off rest -> OffRest, zero dispatch.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    driver.off_rest = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(OffRest));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == OffRest);
    assert_eq!(driver.submissions, 0);
    assert!(!estop.release_dispatching());

    // 2) Preflight passes, request submitted Pending, then renewed bus loss hits before dispatch ->
    // writer refuses BusLoss with zero dispatch and resets streak.
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());

    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    // Renewed bus loss before the writer services the Pending request.
    driver.bus_ok = false;
    driver.now += Duration::from_millis(20);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);
    assert!(!estop.release_dispatching());
}

#[test]
fn recovered_bus_scope_excludes_non_startup_energized_and_non_feetech_adapters() {
    use OperatorReleaseStatus::BusLoss;

    // 1) Non-StartupEnergized (ControlPanic) -> stays BusLoss.
    let (mut buffers, control, estop, mut driver, _auth, _grant) = fixture();
    control.mark_active(SafeHoldReason::ControlPanic);
    driver.has_seqs = true;
    driver.feetech_startup_off_capable = true;
    driver.bus_ok = false;
    tick(&mut buffers, &control, &mut driver);
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));

    // 2) Non-Feetech adapter (startup_all_off_verified_since returns false) -> stays BusLoss.
    let (mut buffers, control, estop, mut driver, _auth, _grant) =
        startup_all_off_bus_loss_fixture();
    driver.feetech_startup_off_capable = false;
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
}

#[test]
fn recovered_bus_all_off_dispatches_zero_alloc_confirms_and_retains_fault_history() {
    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());

    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    time_this_thread();
    let before = snapshot_counts();
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(snapshot_counts().delta_since(before), AllocCounts::ZERO);
    assert_eq!(driver.submissions, 7);
    assert!(estop.release_dispatching());
    assert!(!control.operator_release_confirmed());

    driver.outcome = Some(TorqueOutcome::Confirmed);
    driver.now += Duration::from_millis(20);
    time_this_thread();
    let before = snapshot_counts();
    tick(&mut buffers, &control, &mut driver);
    assert_eq!(snapshot_counts().delta_since(before), AllocCounts::ZERO);
    assert!(control.operator_release_confirmed());
    assert!(control.bus_loss_latched(), "fault history retained");
    assert!(!control.process_exit_requested(), "no ProcessExit");
}

#[test]
fn recovered_bus_alternating_single_axis_advances_never_reach_available() {
    use OperatorReleaseStatus::BusLoss;

    let (mut buffers, control, estop, mut driver, _auth, _grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    // Alternating partial advances: even axes on odd ticks, odd axes on even ticks.
    // Baseline [0,0,...] -> [1,0,...] -> [1,1,...] -> [2,1,...] -> [2,2,...]
    // without a complete full-arm poll round.
    for round in 0..4 {
        driver.now += Duration::from_millis(20);
        for axis in (round % 2..7).step_by(2) {
            driver.seqs[axis] += 1;
        }
        driver.torque_off_verified_at = Some(driver.now);
        tick(&mut buffers, &control, &mut driver);
        assert!(
            control.operator_release_refusal(&estop, driver.now) == Some(BusLoss),
            "partial alternating round {round} must never make release available"
        );
    }
    assert_eq!(driver.submissions, 0);
}

#[test]
fn recovered_bus_off_evidence_expiring_between_permit_and_send_refuses_with_zero_writes() {
    use OperatorReleaseStatus::BusLoss;

    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    advance_all_axes(&mut driver, Duration::from_millis(20));
    // OFF evidence valid for 100ms from driver.now (expires at now + 100ms).
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());

    // Advance 90ms (still valid at permit creation: 90ms < 100ms), but advance 20ms
    // right before send inside begin_safe_hold_release (110ms > 100ms) -> send fence must refuse.
    advance_all_axes(&mut driver, Duration::from_millis(90));
    driver.advance_on_begin_release = Some(Duration::from_millis(20));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(
        control.operator_release_status() == BusLoss,
        "expired OFF evidence at send must refuse with BusLoss"
    );
    assert_eq!(driver.submissions, 0, "must not dispatch when OFF evidence expired");
    assert!(!estop.release_dispatching());
}

#[test]
fn recovered_bus_partial_failure_with_fresh_cache_and_coalesced_completion_resets_and_gates_cutoff() {
    use OperatorReleaseStatus::BusLoss;

    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;
    // 1) Duplicate snapshots (rounds_complete unchanged) must not count twice.
    advance_all_axes(&mut driver, Duration::from_millis(20));
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    driver.now += Duration::from_millis(20);
    // Repeat tick with same poll_round_seq (duplicate snapshot).
    tick(&mut buffers, &control, &mut driver);
    assert!(
        control.operator_release_refusal(&estop, driver.now) == Some(BusLoss),
        "duplicate snapshot must not count as 2nd completion"
    );

    // 2) Full -> partial failure (rounds_failed increments, even with fresh cache) + coalesced completion
    // in the same tick -> must reset streak + expiries, discard coalesced completion, set cutoff := last_failure_at!
    driver.now += Duration::from_millis(20);
    let failure_at = driver.now;
    driver.poll_failed_seq += 1;
    driver.last_failure_at = Some(failure_at);
    // Coalesced completion in the same observation: rounds_complete ALSO increments,
    // and OFF proof straddles cutoff (at == failure_at, not strictly after).
    driver.poll_round_seq += 1;
    driver.torque_off_verified_at = Some(failure_at);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));

    // 3) First post-failure full round, but OFF proof still straddles cutoff (at == failure_at) -> BusLoss.
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));

    // 4) Second post-failure full round, but OFF proof STILL straddles cutoff -> BusLoss, zero dispatch.
    advance_all_axes(&mut driver, Duration::from_millis(20));
    tick(&mut buffers, &control, &mut driver);
    assert!(
        control.operator_release_refusal(&estop, driver.now) == Some(BusLoss),
        "OFF proof straddling cutoff must stay BusLoss"
    );
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);

    // 5) Now fresh OFF proof strictly after cutoff -> becomes available and dispatches!
    driver.now += Duration::from_millis(20);
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());
}

/// I2: Inject a failed round, then a coalesced completion, then valid post-cutoff OFF proof
/// timestamped strictly AFTER the cutoff -> refused after 1st new completion, dispatched only after 2nd.
#[test]
fn recovered_bus_valid_off_proof_after_first_completion_still_refuses_until_second() {
    use OperatorReleaseStatus::BusLoss;

    let (mut buffers, control, estop, mut driver, _auth, grant) =
        startup_all_off_bus_loss_fixture();
    driver.bus_ok = true;

    // 1) Inject a failed round followed by a coalesced completion in the same observation,
    //    establishing cutoff := failure_at.
    driver.now += Duration::from_millis(20);
    let failure_at = driver.now;
    driver.poll_failed_seq += 1;
    driver.last_failure_at = Some(failure_at);
    driver.poll_round_seq += 1;
    driver.torque_off_verified_at = Some(failure_at);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));

    // 2) First new completion + valid OFF proof timestamped strictly AFTER cutoff -> still BusLoss, zero dispatch.
    advance_all_axes(&mut driver, Duration::from_millis(20));
    assert!(driver.now > failure_at, "OFF proof must be strictly after cutoff");
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now) == Some(BusLoss));
    let submitter = control.try_lock_operator_release().unwrap();
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_status() == BusLoss);
    assert_eq!(driver.submissions, 0);

    // 3) Second new completion + valid OFF proof strictly AFTER cutoff -> becomes available and dispatches.
    advance_all_axes(&mut driver, Duration::from_millis(20));
    assert!(driver.now > failure_at, "OFF proof must be strictly after cutoff");
    driver.torque_off_verified_at = Some(driver.now);
    tick(&mut buffers, &control, &mut driver);
    assert!(control.operator_release_refusal(&estop, driver.now).is_none());
    control.submit_operator_release(grant, &submitter);
    tick(&mut buffers, &control, &mut driver);
    assert!(estop.release_dispatching());
    assert_eq!(driver.submissions, 7);
}
