//! Startup-survey single-exchange (no retry) and bounded-intake tests (SURVEY-BUSLOSS fix2).

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::extract::State;

use crate::driver::rt_contract::{AxisProbe, ProbeFailure, TorqueReg};
use crate::rt_core::executor::start_state::{SETTLING_RESURVEYS, SURVEY_BUDGET, SURVEY_INTERVAL};

use super::*;

fn resting_bus() -> QualificationBus {
    let rest = [0.0f32, -1.94, 1.66, 0.12, 0.0, 0.0];
    let mut present = [2048u16; 6];
    for (raw, q) in present.iter_mut().zip(rest) {
        *raw = (2048.0 + q / (std::f32::consts::TAU / 4096.0)).round() as u16;
    }
    let mut bus = QualificationBus::new(present, [0; 6]);
    bus.max = vec![3200; 6];
    bus.overload_torque[5] = 25;
    bus
}

/// No same-survey retry: a single dropped reply is never retried within the survey
/// (1 TX per axis/key, unanswered, zero OFF credit on that axis). Even if a late
/// reply is queued after the cutoff, it is not retried or credited.
#[test]
fn feetech_survey_missing_reply_is_not_retried_and_gives_zero_off_credit() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().drop_read_once = Some((3, feetech::REG_TORQUE_ENABLE));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(
        !report.complete && report.failure == Some(ProbeFailure::Incomplete),
        "{report:?}"
    );
    assert_eq!(report.unanswered, 1 << 2);
    assert!(matches!(axes[2], AxisProbe::Unknown), "{:?}", axes[2]);
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(3, feetech::REG_TORQUE_ENABLE))
            .unwrap_or(&0),
        1,
        "must not retry same register within survey"
    );
    assert!(driver.transport().writes.is_empty());

    // Delayed reply arriving after the 5ms cutoff -> 1 TX, unanswered, zero OFF credit.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().delay_read_once =
        Some((3, feetech::REG_TORQUE_ENABLE, Duration::from_millis(6)));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure.is_some(), "{report:?}");
    assert_ne!(report.unanswered & (1 << 2), 0, "{report:?}");
    assert!(matches!(axes[2], AxisProbe::Unknown), "{:?}", axes[2]);
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(3, feetech::REG_TORQUE_ENABLE))
            .unwrap_or(&0),
        1
    );
}

/// Late reply from survey 1 arriving before/at survey 2 reuse is drained/rejected cleanly.
#[test]
fn feetech_survey_late_reply_at_next_survey_reuse_is_rejected() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().delay_read_once =
        Some((6, feetech::REG_TORQUE_ENABLE, Duration::from_millis(6)));
    let mut axes = [AxisProbe::Unknown; 6];
    let report1 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report1.complete);
    assert_eq!(report1.unanswered, 1 << 5);

    // Advance to next survey (~1s later); the lingering late reply from survey 1 sits
    // on the wire when survey 2 starts -> axis 1 intake sees surplus and fails closed.
    driver.line.transport_mut().clock.advance(SURVEY_INTERVAL);
    let report2 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report2.complete, "{report2:?}");
    assert_ne!(report2.unanswered & 1, 0, "axis 0 must fail closed on lingering reply: {report2:?}");
    assert!(matches!(axes[0], AxisProbe::Unknown), "{:?}", axes[0]);
}

/// Continuous RX noise exceeding 32 probes / byte cap or an RX I/O error ->
/// unproven boundary -> axis missing, zero OFF credit.
#[test]
fn feetech_survey_continuous_rx_and_read_error_fail_closed() {
    // 1) Continuous RX noise exhausts the 32-probe intake cap before TX.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().constant_rx_noise = Some(0x55);
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete);
    assert!(axes.iter().all(|a| matches!(a, AxisProbe::Unknown)));
    assert_eq!(report.tx, 0, "unproven boundary must not transmit");

    // 2) Transport read error on intake -> axis missing, zero OFF credit.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().read_error_once = true;
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete);
    assert!(matches!(axes[0], AxisProbe::Unknown));
}

/// B1: Old OFF reply delivered just after the next matching TX (>= REPLY_LIFETIME later)
/// with the new reply dropped -> rejected, no OFF credit; and reuse attempt < REPLY_LIFETIME
/// -> no TX, unanswered.
#[test]
fn feetech_survey_cross_survey_reply_lifetime_and_reuse_guard() {
    // 1) Reuse attempt < REPLY_LIFETIME (50ms < 100ms) -> no TX for that key, axis unanswered.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().drop_read_once = Some((3, feetech::REG_TORQUE_ENABLE));
    let mut axes = [AxisProbe::Unknown; 6];
    let report1 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report1.complete);
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(3, feetech::REG_TORQUE_ENABLE))
            .unwrap_or(&0),
        1
    );

    // Survey 1 + initial SHAPE_REUSE_GUARD span ~93ms (< REPLY_LIFETIME = 100ms), so
    // calling startup_probe immediately again hits the < REPLY_LIFETIME reuse guard.
    let report2 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report2.complete);
    assert!(matches!(axes[2], AxisProbe::Unknown));
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(3, feetech::REG_TORQUE_ENABLE))
            .unwrap_or(&0),
        1,
        "reuse < REPLY_LIFETIME must not transmit"
    );

    // 2) Old OFF reply from survey 1 delayed past REPLY_LIFETIME (105ms) while survey 2
    // runs >= REPLY_LIFETIME later and drops its own reply -> rejected, no OFF credit.
    let mut driver = qualified([2048; 6], [0; 6]);
    {
        let bus = driver.line.transport_mut();
        bus.delay_read_once = Some((3, feetech::REG_TORQUE_ENABLE, Duration::from_millis(105)));
        bus.drop_read_fn = Some(Box::new(|id, reg, count| {
            id == 3 && reg == feetech::REG_TORQUE_ENABLE && count == 2
        }));
    }
    let report1 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report1.complete);
    driver.line.transport_mut().clock.advance(Duration::from_millis(105));
    let report2 = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report2.complete);
    assert!(matches!(axes[2], AxisProbe::Unknown), "old reply must not grant OFF credit: {:?}", axes[2]);
}

/// I2: Assert probe cap (32 probes), byte cap (ByteCeilingExceeded), and deadline cap separately.
#[test]
fn feetech_survey_enforces_probe_byte_and_deadline_caps_separately() {
    use crate::driver::bus_servo::feetech::line_shapes::TxRequest;
    use crate::driver::bus_servo::feetech::line_types::{FenceSources, TxFence, TxRefusal};

    // 1) Probe cap: 32-probe RX intake cap trips before TX even with clean noise.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().constant_rx_noise = Some(0xaa);
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete);
    assert_eq!(report.tx, 0);
    assert!(report.rx > 0);

    // 2) Deadline cap: deadline <= REPLY_WINDOW (3 ms) -> fails immediately with ProbeFailure::Deadline.
    let mut driver = qualified([2048; 6], [0; 6]);
    let report = driver.startup_probe(driver.clock_now() + Duration::from_millis(2), &mut axes);
    assert!(!report.complete && report.failure == Some(ProbeFailure::Deadline), "{report:?}");
    assert_eq!(report.tx, 0);

    // 3) Byte cap: Line::tx_exchange rejects a packet exceeding DEFAULT_BYTE_CEILING (56 B).
    let mut driver = qualified([2048; 6], [0; 6]);
    let now = driver.clock_now();
    driver.line.begin_release(crate::driver::rt_contract::ReleaseIo {
        release_seq: 0,
        tx_cutoff: now + Duration::from_millis(10),
        rx_remaining: 32,
        tx_remaining: 1,
    });
    let mut pkt = [0u8; 64];
    let used = feetech::write_sync_read_slice(&[1, 2, 3, 4], feetech::REG_TORQUE_ENABLE, 10, &mut pkt).unwrap();
    let out = driver.line.tx_exchange(
        TxRequest {
            class: crate::driver::bus_servo::feetech::line_types::TxClass::TorqueRead,
            expect_reply: true,
            tx_deadline: now + Duration::from_millis(5),
            close_deadline: Some(now + Duration::from_millis(10)),
            positive_window: Some(Duration::from_millis(3)),
            reply_window: Some(Duration::from_millis(3)),
            min_close_reserve: Duration::from_millis(3),
        },
        &pkt[..used],
        &TxFence::NONE,
        &FenceSources::default(),
    );
    assert!(matches!(
        out.tx,
        crate::driver::bus_servo::feetech::line_types::Tx::NotSent(TxRefusal::ByteCeilingExceeded { .. })
    ), "{:?}", out.tx);
    let _ = driver.line.end_release();
}

/// No cross-attempt union: every joint answers in 3 of 4 surveys, yet each survey misses one
/// servo -> enters detached SAFE-HOLD (contradictory).
#[tokio::test]
async fn feetech_survey_rotating_misses_never_union_across_attempts_and_enter_safe_hold() {
    let mut bus = resting_bus();
    let survey_idx = Arc::new(AtomicUsize::new(0));
    let drop_pair = Arc::new(AtomicUsize::new(0));
    let survey_idx_c = Arc::clone(&survey_idx);
    let drop_pair_c = Arc::clone(&drop_pair);
    bus.drop_read_fn = Some(Box::new(move |id, reg, _count| {
        if id == 1 && reg == feetech::REG_MODEL_L {
            let s = survey_idx_c.fetch_add(1, Ordering::Relaxed);
            drop_pair_c.store(s, Ordering::Relaxed);
        }
        let current_survey = drop_pair_c.load(Ordering::Relaxed);
        let doomed_servo = ((current_survey % 6) + 1) as u8;
        id == doomed_servo && reg == feetech::REG_TORQUE_ENABLE
    }));
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err(), "rotating incomplete surveys must not admit");
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("startup_energized"));
    assert!(
        survey_idx.load(Ordering::Relaxed) > usize::from(SETTLING_RESURVEYS),
        "expected full settling resurveys before SAFE-HOLD"
    );
}

/// Late reply produces CleanCompleteLate -> rejected and NOT retried.
#[test]
fn feetech_survey_late_reply_is_rejected_without_retry() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().late_read_once = Some((
        3,
        feetech::REG_TORQUE_ENABLE,
        Duration::from_millis(4),
    ));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure == Some(ProbeFailure::Incomplete), "{report:?}");
    assert_ne!(report.unanswered & (1 << 2), 0, "{report:?}");
    assert!(driver.line.is_quarantined());
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(3, feetech::REG_TORQUE_ENABLE))
            .unwrap_or(&0),
        1,
        "late reply must not be retried"
    );
    assert!(driver.transport().writes.is_empty());
}

/// Nonzero servo status -> rejected and NOT retried.
#[test]
fn feetech_survey_nonzero_status_is_rejected_without_retry() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().position_alarm = Some(4);
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure == Some(ProbeFailure::Incomplete), "{report:?}");
    assert_eq!(report.unanswered, 1 << 3);
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(4, feetech::REG_PRESENT_POSITION))
            .unwrap_or(&0),
        1,
        "nonzero servo status must not be retried"
    );
    assert!(driver.transport().writes.is_empty());
}

/// Attributable ON followed by a missing position read MUST still record TorqueReg::On on that
/// axis so it preempts settling resurveys and enters SAFE-HOLD immediately (hold_mask == 0).
#[tokio::test]
async fn feetech_survey_on_with_missing_position_preempts_resurvey_and_enters_safe_hold() {
    let mut driver = qualified([2048; 6], [0; 6]);
    let bus = driver.line.transport_mut();
    bus.torque[1] = 1;
    bus.drop_read = Some((2, feetech::REG_PRESENT_POSITION));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure == Some(ProbeFailure::Incomplete), "{report:?}");
    assert_eq!(report.unanswered, 1 << 1);
    assert!(
        matches!(
            axes[1],
            AxisProbe::Answered {
                torque: TorqueReg::On,
                position_fresh: false,
                ..
            }
        ),
        "attributable ON must survive missing position read: {:?}",
        axes[1]
    );
    assert!(driver.transport().writes.is_empty());

    let mut bus = resting_bus();
    bus.torque[1] = 1;
    bus.drop_read = Some((2, feetech::REG_PRESENT_POSITION));
    let wall_start = Instant::now();
    let (supervisor, started) = start_drooped(bus).await;
    let elapsed = wall_start.elapsed();
    assert!(started.is_err());
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert!(
        elapsed < SURVEY_INTERVAL,
        "attributable ON with missing pose must not resurvey: {elapsed:?}"
    );
}

/// Persistent motion with torque OFF enters SAFE-HOLD without setting torque_unproven.
#[tokio::test]
async fn feetech_survey_persistent_motion_enters_safe_hold() {
    let mut bus = resting_bus();
    bus.speed[0] = 0x8000 | 100;
    bus.drift = Some((0, 20));
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err());
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(status.start_state, "contradictory");
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("startup_energized"));
    assert!(
        !status.torque_unproven,
        "persistent motion with all axes proven OFF must not set torque_unproven"
    );
}

/// Executor level: once detached SAFE-HOLD is entered, later all-Disabled samples
/// never leave detached SAFE-HOLD automatically (ownership.rs:1231).
#[tokio::test]
async fn feetech_detached_safe_hold_never_auto_exits_on_later_disabled_samples() {
    let mut bus = resting_bus();
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 4
    }));
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err(), "exhausted startup surveys must enter detached SAFE-HOLD");

    tokio::time::sleep(Duration::from_millis(350)).await;

    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(status.effective_owner, "failed");
    assert!(status.detached_safe_hold);
    assert_eq!(status.safe_hold_state, "active");
    assert_eq!(status.safe_hold_reason, Some("startup_energized"));
    let obs = supervisor.safe_hold_observation().expect("detached SAFE-HOLD observation");
    assert_eq!(obs.safety_state, crate::safety::SafetyState::EStop);
}

#[tokio::test]
async fn feetech_startup_safe_hold_sets_torque_unproven_only_for_incomplete_evidence() {
    let mut incomplete_bus = resting_bus();
    incomplete_bus.drop_read = Some((6, feetech::REG_TORQUE_ENABLE));
    let (sup_inc, res_inc) = start_drooped(incomplete_bus).await;
    assert!(res_inc.is_err());
    let status_inc = crate::api::rest::get_owner_status(State(Arc::clone(&sup_inc)))
        .await
        .0;
    assert_eq!(status_inc.safe_hold_reason, Some("startup_energized"));
    assert!(status_inc.torque_unproven);
    let obs_inc = sup_inc.safe_hold_observation().expect("incomplete SAFE-HOLD obs");
    let diag_inc = obs_inc.safe_hold.expect("safe_hold diag");
    assert_eq!(diag_inc.reason, crate::model::SafeHoldReason::StartupEnergized);
    assert!(diag_inc.torque_unproven);

    let mut energized_bus = resting_bus();
    energized_bus.torque[0] = 1;
    let (sup_on, res_on) = start_drooped(energized_bus).await;
    assert!(res_on.is_err());
    let status_on = crate::api::rest::get_owner_status(State(Arc::clone(&sup_on)))
        .await
        .0;
    assert_eq!(status_on.safe_hold_reason, Some("startup_energized"));
    assert!(!status_on.torque_unproven);
    let obs_on = sup_on.safe_hold_observation().expect("energized SAFE-HOLD obs");
    let diag_on = obs_on.safe_hold.expect("safe_hold diag");
    assert_eq!(diag_on.reason, crate::model::SafeHoldReason::StartupEnergized);
    assert!(!diag_on.torque_unproven);
}
