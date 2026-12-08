//! Startup surveys with a lost servo reply (UART byte loss with vision on).

use axum::extract::State;

use crate::rt_core::executor::start_state::{SETTLING_RESURVEYS, SURVEY_INTERVAL};

use super::*;

/// SO-ARM101 at its resting pose, torque off.
fn resting_bus() -> QualificationBus {
    let rest = [0.0f32, -1.94, 1.66, 0.12, 0.0, 0.0]; // profiles/so_arm101.json resting_pose
    let mut present = [2048u16; 6];
    for (raw, q) in present.iter_mut().zip(rest) {
        *raw = (2048.0 + q / (std::f32::consts::TAU / 4096.0)).round() as u16;
    }
    let mut bus = QualificationBus::new(present, [0; 6]);
    bus.max = vec![3200; 6];
    bus.overload_torque[5] = 25;
    bus
}

/// Start the executor; returns whether it started, the owner status taken right
/// after the start, and how long the start took.
async fn start_timed(bus: QualificationBus) -> (bool, crate::api::rest::OwnerStatusResponse, Duration) {
    let started_at = Instant::now();
    let (supervisor, started) = start_drooped(bus).await;
    let elapsed = started_at.elapsed();
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor))).await.0;
    let ok = started.map(|handle| handle.stop_and_join()).is_ok();
    (ok, status, elapsed)
}

#[tokio::test]
async fn feetech_lost_torque_reply_is_resurveyed_and_starts_idle() {
    let mut bus = resting_bus();
    // Drop both the first-pass read and the single in-survey retry so survey 1
    // stays incomplete and triggers a cross-survey resurvey.
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 2
    }));
    let (ok, status, elapsed) = start_timed(bus).await;
    assert!(ok, "start_state {}", status.start_state);
    assert_eq!(status.start_state, "disarmed_confirmed");
    assert_eq!(status.safe_hold_state, "inactive");
    assert_eq!(status.startup_warning, None);
    assert!(elapsed >= SURVEY_INTERVAL, "no resurvey: {elapsed:?}");
}

#[tokio::test]
async fn feetech_servo_that_never_replies_keeps_safe_hold() {
    let mut bus = resting_bus();
    bus.drop_read = Some((6, feetech::REG_MODEL_L));
    let (ok, status, elapsed) = start_timed(bus).await;
    assert!(!ok);
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert!(elapsed >= SURVEY_INTERVAL * u32::from(SETTLING_RESURVEYS), "{elapsed:?}");
}

#[tokio::test]
async fn feetech_torque_on_with_a_lost_reply_enters_safe_hold_without_resurvey() {
    let mut bus = resting_bus();
    bus.torque[1] = 1;
    bus.drop_read = Some((6, feetech::REG_TORQUE_ENABLE));
    let (ok, status, elapsed) = start_timed(bus).await;
    assert!(!ok);
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert!(elapsed < SURVEY_INTERVAL, "resurveyed: {elapsed:?}");
}
