//! In-survey retry and startup-survey admission tests (SURVEY-BUSLOSS Part A).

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

/// Headline test: 3 transient drops across different servos/registers within a single survey
/// are retried in-survey (<=3 extra exchanges, <=250 ms, zero actuator writes) -> disarmed_confirmed.
#[tokio::test]
async fn feetech_survey_rotating_transient_drops_retry_within_survey_to_disarmed_confirmed() {
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().drop_read_fn = Some(Box::new(|id, reg, count| {
        count == 1
            && matches!(
                (id, reg),
                (1, feetech::REG_MODEL_L)
                    | (3, feetech::REG_TORQUE_ENABLE)
                    | (6, feetech::REG_PRESENT_POSITION)
            )
    }));
    let started = driver.clock_now();
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(started + SURVEY_BUDGET, &mut axes);
    let elapsed = driver.clock_now().saturating_duration_since(started);
    assert!(report.complete && report.failure.is_none(), "{report:?}");
    assert_eq!(report.unanswered, 0);
    assert_eq!(report.tx, 33, "30 first-pass + 3 retries: {report:?}");
    assert!(elapsed <= SURVEY_BUDGET, "exceeded 250ms budget: {elapsed:?}");
    assert!(driver.transport().writes.is_empty());
    crate::rt_core::executor::start_state::assert_feetech_startup_disarmed(&axes, report);

    // Executor level: 3 transient drops on survey 1 succeed immediately without resurveying.
    let mut bus = resting_bus();
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        count == 1
            && matches!(
                (id, reg),
                (2, feetech::REG_MIN_ANGLE_LIMIT_L)
                    | (4, feetech::REG_TORQUE_ENABLE)
                    | (5, feetech::REG_PRESENT_POSITION)
            )
    }));
    let wall_start = Instant::now();
    let (supervisor, started) = start_drooped(bus).await;
    let wall_elapsed = wall_start.elapsed();
    let handle = started.expect("3 transient drops recovered in survey 1");
    let status = crate::api::rest::get_owner_status(State(Arc::clone(&supervisor)))
        .await
        .0;
    assert_eq!(status.start_state, "disarmed_confirmed");
    assert_eq!(status.safe_hold_state, "inactive");
    assert!(
        wall_elapsed < SURVEY_INTERVAL,
        "should recover within first survey without waiting SURVEY_INTERVAL: {wall_elapsed:?}"
    );
    handle.stop_and_join();
}

/// No cross-attempt union: every joint answers in 3 of 4 surveys, yet each survey misses one
/// servo across both first pass and retry -> enters detached SAFE-HOLD (contradictory).
#[tokio::test]
async fn feetech_survey_rotating_misses_never_union_across_attempts_and_enter_safe_hold() {
    let mut bus = resting_bus();
    // Survey 0 drops servo 1 (both first pass & retry), survey 1 drops servo 2,
    // survey 2 drops servo 3, survey 3 drops servo 4.
    // Track which survey we are in by counting servo 1's first-pass REG_MODEL_L reads.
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

/// Late reply produces CleanCompleteLate (not CleanAllMissing) -> rejected and NOT retried.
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

    // Executor level: enters SAFE-HOLD immediately without waiting SURVEY_INTERVAL.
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

/// Exhausted retry budget: 4 transient drops in one survey only retry the first 3;
/// the 4th is skipped and leaves that axis unanswered. Also tight deadline skips retry
/// so remaining first-pass reads still fit.
#[test]
fn feetech_survey_respects_retry_cap_and_time_reserve() {
    // 1) 4 transient drops -> cap 3 extra exchanges -> 4th drop skipped.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().drop_read_fn = Some(Box::new(|id, reg, count| {
        count == 1
            && matches!(
                (id, reg),
                (1, feetech::REG_MODEL_L)
                    | (2, feetech::REG_MODEL_L)
                    | (3, feetech::REG_MODEL_L)
                    | (4, feetech::REG_MODEL_L)
            )
    }));
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure == Some(ProbeFailure::Incomplete), "{report:?}");
    assert_eq!(report.unanswered, 1 << 3, "4th servo must be unanswered");
    assert!(report.tx <= 33, "must not exceed 3 extra exchanges: {report:?}");
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(4, feetech::REG_MODEL_L))
            .unwrap_or(&0),
        1,
        "4th drop must not be retried"
    );
    assert!(driver.transport().writes.is_empty());

    // 2) Tight deadline (230ms < 240ms reserve for axis 0 read 0): skip retry, complete
    // remaining axes' first-pass reads without hitting Deadline.
    let mut driver = qualified([2048; 6], [0; 6]);
    driver.line.transport_mut().drop_read_once = Some((1, feetech::REG_MODEL_L));
    let started = driver.clock_now();
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(started + Duration::from_millis(230), &mut axes);
    assert_eq!(report.failure, Some(ProbeFailure::Incomplete), "{report:?}");
    assert_eq!(report.unanswered, 1 << 0);
    assert_eq!(
        *driver
            .transport()
            .read_counts
            .get(&(1, feetech::REG_MODEL_L))
            .unwrap_or(&0),
        1,
        "retry must be skipped when time reserve does not fit"
    );
    assert!(axes[1..6].iter().all(|a| matches!(a, AxisProbe::Answered { torque: TorqueReg::Off, .. })));
}

/// Persistent motion with torque OFF still enters SAFE-HOLD after bounded settling resurveys.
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

/// I3: First reply delayed into the retry guard/window while retry's own reply is dropped ->
/// must NOT be misattributed as a valid reply (axis stays unproven / SAFE-HOLD path, no OFF credit).
#[test]
fn feetech_survey_late_first_reply_in_retry_window_is_rejected_without_off_credit() {
    let mut driver = qualified([2048; 6], [0; 6]);
    {
        let bus = driver.line.transport_mut();
        // Simulate 500 us TX wire time so tx_complete_at > started_at.
        bus.tx_wire_delay = Duration::from_micros(500);
        // First REG_TORQUE_ENABLE read for servo 3 (at t=0) is delayed 10ms (arrives
        // during the 15ms guard interval [3ms, 18ms] before retry), while the retry's
        // own reply is dropped.
        bus.delay_read_once = Some((3, feetech::REG_TORQUE_ENABLE, Duration::from_millis(10)));
        bus.drop_read_fn = Some(Box::new(|id, reg, count| {
            id == 3 && reg == feetech::REG_TORQUE_ENABLE && count == 2
        }));
    }
    let mut axes = [AxisProbe::Unknown; 6];
    let report = driver.startup_probe(driver.clock_now() + SURVEY_BUDGET, &mut axes);
    assert!(!report.complete && report.failure.is_some(), "{report:?}");
    assert!(
        matches!(axes[2], AxisProbe::Unknown),
        "late first reply must not grant OFF credit on retry: {:?}",
        axes[2]
    );
    assert!(driver.transport().writes.is_empty());
}

/// Executor level: once detached SAFE-HOLD is entered, later all-Disabled samples
/// never leave detached SAFE-HOLD automatically (ownership.rs:1231).
#[tokio::test]
async fn feetech_detached_safe_hold_never_auto_exits_on_later_disabled_samples() {
    let mut bus = resting_bus();
    // Drop servo 6 REG_TORQUE_ENABLE during all 4 startup surveys (first pass + retry = 8 reads),
    // then let the bus recover completely during detached SAFE-HOLD!
    bus.drop_read_fn = Some(Box::new(|id, reg, count| {
        id == 6 && reg == feetech::REG_TORQUE_ENABLE && count <= 8
    }));
    let (supervisor, started) = start_drooped(bus).await;
    assert!(started.is_err(), "exhausted startup surveys must enter detached SAFE-HOLD");

    // Wait for SAFE-HOLD loop to run several healthy all-Disabled rounds + torque polls.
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
    // Incomplete startup survey -> StartupEnergized with torque_unproven = true.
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

    // Proven energized startup survey -> StartupEnergized with torque_unproven = false.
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
