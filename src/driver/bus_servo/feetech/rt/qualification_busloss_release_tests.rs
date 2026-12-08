//! End-to-end recovered-bus all-OFF SAFE-HOLD release tests (SURVEY-BUSLOSS Part B).

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::extract::State;

use super::*;

fn resting_wall_bus() -> (QualificationBus, Arc<AtomicUsize>, Arc<AtomicBool>) {
    let rest = [0.0f32, -1.94, 1.66, 0.12, 0.0, 0.0];
    let mut present = [2048u16; 6];
    for (raw, q) in present.iter_mut().zip(rest) {
        *raw = (2048.0 + q / (std::f32::consts::TAU / 4096.0)).round() as u16;
    }
    let writes = Arc::new(AtomicUsize::new(0));
    let dropped = Arc::new(AtomicBool::new(false));
    let mut bus = QualificationBus::new(present, [0; 6]);
    bus.max = vec![3200; 6];
    bus.overload_torque[5] = 25;
    bus.live_motion_writes = Some(Arc::clone(&writes));
    bus.dropped = Some(Arc::clone(&dropped));
    (bus, writes, dropped)
}

/// Waits for the SAFE-HOLD thread itself to catch the rising edge of recovered all-OFF release
/// availability and hold the paced mock clock on that exact tick until the caller submits
/// `safe_hold_release` (so host CPU contention cannot push dispatch into the TorqueSequence
/// REUSE gap between grouped reads).
async fn wait_recovered_release_available_and_hold(
    supervisor: &Arc<crate::ArmSupervisor>,
    clock: &PacedMockClock,
) -> crate::api::rest::OwnerStatusResponse {
    clock.arm_hold_on_available(Arc::clone(supervisor));
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if clock.is_held_available() {
            let status = crate::api::rest::get_owner_status(State(Arc::clone(supervisor)))
                .await
                .0;
            if status.bus_loss_latched && status.safe_hold_release == Some("available") {
                return status;
            }
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    clock.disarm();
    panic!(
        "SAFE-HOLD release did not become available after recovered all-OFF bus (last status: {:?})",
        supervisor.safe_hold_release_unavailable()
    );
}

/// Headline test (Part B): startup surveys lose servo 6 replies across all attempts ->
/// detached StartupEnergized SAFE-HOLD latches bus_loss_latched; then bus recovers at rest
/// with all 6 axes OFF. Operator release succeeds ONLY after disable confirmation + transport
/// closure, retains bus_loss_latched fault history, and requires no ProcessExit.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_recovered_bus_all_off_startup_safe_hold_releases_via_http_without_process_exit() {
    let (mut bus, writes, dropped) = resting_wall_bus();
    // Drop servo 6 REG_TORQUE_ENABLE on all 4 startup surveys (1 read per survey = 4 reads).
    // Once SAFE-HOLD starts its background polling, every servo replies cleanly with torque OFF.
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 4
    }));
    let (supervisor, started, clock) = start_drooped_paced(bus).await;
    assert!(started.is_err(), "exhausted startup surveys must enter SAFE-HOLD");

    let auth = crate::auth::OperatorAuth::enforced("123456", 30);
    let (token, _) = auth.unlock("123456").unwrap();
    let grant = auth.operator_grant(Some(&token));
    let ctrl = supervisor.active_safe_hold_control();

    // Wait for SAFE-HOLD to latch bus_loss on tick 1, then recover with >=2 full-axis feedback
    // rounds + fresh 2-read attributable OFF evidence + K=3 rest confirmation.
    let status = wait_recovered_release_available_and_hold(&supervisor, &clock).await;
    assert_eq!(status.effective_owner, "failed");
    assert!(status.detached_safe_hold);
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("startup_energized"));
    assert!(status.bus_loss_latched, "fault history must remain latched");
    assert!(status.hold_unconfirmed, "all-disabled arm keeps holding_unconfirmed");
    assert!(status.torque_unproven);
    // Zero actuator writes before operator explicitly requests release.
    assert_eq!(writes.load(Ordering::Acquire), 0);
    assert!(!dropped.load(Ordering::Acquire));

    supervisor
        .safe_hold_release(grant)
        .await
        .expect("recovered all-OFF SAFE-HOLD release must succeed");

    assert_eq!(writes.load(Ordering::Acquire), 1, "exactly one torque-off batch");
    assert!(dropped.load(Ordering::Acquire), "transport must be closed before release returns");
    assert!(ctrl.operator_release_closed());
    assert!(ctrl.released_at_rest());
    assert!(ctrl.is_exited());
    assert!(ctrl.bus_loss_latched(), "bus_loss_latched fault history must be retained");
    assert!(!ctrl.process_exit_requested(), "release must not use ProcessExit");

    let after = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(after.safe_hold_state, "exited");
    assert!(after.bus_loss_latched);
}

/// Recovered all-OFF bus away from rest MUST still refuse release with 409 off_rest and zero writes.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_recovered_bus_all_off_away_from_rest_refuses_off_rest_with_zero_writes() {
    let (mut bus, writes, dropped) = resting_wall_bus();
    bus.present[3] = 884; // drooped wrist away from resting pose
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 4
    }));
    let (supervisor, started, _clock) = start_drooped_paced(bus).await;
    assert!(started.is_err());

    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if supervisor.safe_hold_release_unavailable() == Some("off_rest") {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert_eq!(supervisor.safe_hold_release_unavailable(), Some("off_rest"));

    let auth = crate::auth::OperatorAuth::enforced("123456", 30);
    let (token, _) = auth.unlock("123456").unwrap();
    let grant = auth.operator_grant(Some(&token));
    let err = supervisor
        .safe_hold_release(grant)
        .await
        .expect_err("off-rest arm must refuse release");
    match err {
        crate::ArmError::Rejected { status, code, .. } => {
            assert_eq!(status, 409);
            assert_eq!(code, "off_rest");
        }
        other => panic!("expected 409 off_rest, got {other:?}"),
    }
    assert_eq!(writes.load(Ordering::Acquire), 0);
    assert!(!dropped.load(Ordering::Acquire));
}

/// N2: HTTP-level test of POST /api/v1/safety/safe_hold_release for recovered all-OFF case
/// (token extraction + 204 mapping).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn feetech_recovered_bus_all_off_startup_safe_hold_releases_via_http_router_204() {
    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    let (mut bus, writes, dropped) = resting_wall_bus();
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 4
    }));
    let (supervisor, started, clock) = start_drooped_paced(bus).await;
    assert!(started.is_err());

    let auth = crate::auth::OperatorAuth::enforced("123456", 30);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = crate::api::create_router_with_auth(Arc::clone(&supervisor), auth);
    let req = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty())
        .unwrap();

    let _ = wait_recovered_release_available_and_hold(&supervisor, &clock).await;

    let resp = tokio::time::timeout(Duration::from_secs(3), router.oneshot(req))
        .await
        .expect("POST /api/v1/safety/safe_hold_release timed out")
        .unwrap();
    let status = resp.status();
    let body = axum::body::to_bytes(resp.into_body(), 4096).await.unwrap();
    assert_eq!(
        status,
        StatusCode::NO_CONTENT,
        "unexpected safe_hold_release response: {}",
        String::from_utf8_lossy(&body)
    );
    assert_eq!(writes.load(Ordering::Acquire), 1);
    assert!(dropped.load(Ordering::Acquire));
    let ctrl = supervisor.active_safe_hold_control();
    assert!(ctrl.bus_loss_latched(), "bus_loss_latched fault history retained");
    assert!(!ctrl.process_exit_requested(), "no ProcessExit");
}

/// I1: A scheduled rest-round attempt that sends no TX (slot headroom skip on first group)
/// is NEUTRAL (does not increment rounds_failed), whereas a started round whose second group
/// fails/drops increments rounds_failed.
#[test]
fn feetech_scheduled_rest_round_headroom_skip_is_neutral_and_started_partial_increments_failed() {
    use crate::driver::rt_contract::{ReleaseIo, ReleaseSchedule, RtDriverExt};
    use crate::driver::ArmDriver;

    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    driver.set_rt_mode(true);
    let now = driver.clock_now();
    // 1) Headroom skip on first group: cutoff is only 400 us away (< CLOSE_RESERVE = 500 us)
    // so ancillary_group returns None without sending any TX -> rounds_failed must stay 0.
    let cutoff = now + Duration::from_micros(400);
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
    driver.service_post_output().unwrap();
    driver.end_release();
    let stats = driver.feedback_round_stats().unwrap();
    assert_eq!(stats.rounds_complete, 0);
    assert_eq!(
        stats.rounds_failed, 0,
        "skipped first group (no TX) must be neutral, not a failure"
    );

    // 2) Started round (group 0 succeeds with fresh cached positions, group 1 drops servo 6) ->
    // rounds_failed increments to 1 and last_failure_at is recorded.
    driver.line.transport_mut().clock.advance(Duration::from_millis(20));
    driver.line.transport_mut().drop_read_once = Some((6, feetech::REG_PRESENT_POSITION));
    let now = driver.clock_now();
    let cutoff = now + Duration::from_millis(18);
    driver.begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: 3,
        scheduled_at: now,
        cutoff,
    }));
    driver.service_post_output().unwrap();
    driver.end_release();
    let stats = driver.feedback_round_stats().unwrap();
    assert_eq!(stats.rounds_complete, 0);
    assert_eq!(stats.rounds_failed, 1);
    assert!(stats.last_failure_at.is_some());
    // Cached positions from group 0 + prior poll are still fresh (freshness alone would have passed).
    let mut cached = [0.0f32; 6];
    assert!(
        driver.fresh_joint_positions_into(&[0, 1, 2, 3, 4, 5], Duration::from_millis(100), &mut cached),
        "cached positions must still be fresh on partial-round failure"
    );
}
