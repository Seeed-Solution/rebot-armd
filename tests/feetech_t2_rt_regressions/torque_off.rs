use super::*;
use crate::scripted_clock::ScriptedClock;
use armd::model::ArmConfig;
use armd::rt_core::broker::{Authority, ClientId, Reply, TransitionOp};
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::requests::motion::{self, MotionPlanSnapshot, MotionRequest};
use armd::safety::{FaultDetail, FaultKind};
use armd::{ArmSupervisor, SupervisorInner};
use std::future::Future;
use std::task::{Context, Poll, Waker};

const PERIOD_NS: u64 = 20_000_000;

struct Arm {
    sup: ArmSupervisor,
    handle: RtExecutorHandle,
    clock: Arc<ScriptedClock>,
    bus: Bus,
    park: Arc<AtomicBool>,
    disarm_proven: Arc<AtomicBool>,
    watchdog_latched: Arc<AtomicBool>,
    transition_pending: Arc<AtomicBool>,
    estop_latched: Arc<AtomicBool>,
}


fn torque_on(
    sup: &ArmSupervisor,
    handle: &RtExecutorHandle,
    clock: &ScriptedClock,
    bus: &Bus,
    seq: u64,
) {
    torque_on_as(sup, handle, clock, bus, (1, seq, 0));
}

/// Waits for a broker reply while granting releases.
fn drive<T>(clock: &ScriptedClock, handle: &RtExecutorHandle, fut: impl Future<Output = T>) -> T {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = std::pin::pin!(fut);
    for _ in 0..200 {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
        clock.run_full_releases(PERIOD_NS, 1);
        handle.drain_broker_replies();
    }
    panic!("no reply within 200 releases");
}

fn acquire_lease(sup: &ArmSupervisor, handle: &RtExecutorHandle, clock: &ScriptedClock, client: u64, seq: u64) -> u64 {
    use armd::model::HolderLabel;
    use armd::rt_core::requests::lease::{ConnectionHandle, LeaseAcquire, LeaseOutcome, LeaseRequest};
    let reply = drive(clock, handle, handle.submit_lease_async(
        ClientId(client),
        seq,
        Authority {
            epoch: sup.hub().latest().unwrap().obs.epoch_id,
            stop_generation: handle.stop_requests().current(),
            ..Authority::default()
        },
        clock.now() + Duration::from_secs(2),
        LeaseRequest::Acquire(LeaseAcquire {
            connection: ConnectionHandle::from_ws_id(client).unwrap(),
            label: HolderLabel::new("sdk"),
            has_label: true,
        }),
    ))
    .unwrap();
    match reply {
        Reply::Lease { outcome: LeaseOutcome::Granted { generation, .. }, .. } => generation,
        other => panic!("lease acquire: {other:?}"),
    }
}

fn release_lease(sup: &ArmSupervisor, handle: &RtExecutorHandle, clock: &ScriptedClock, client: u64, seq: u64, generation: u64) {
    use armd::rt_core::requests::lease::{ConnectionHandle, LeaseRelease, LeaseRequest};
    let reply = drive(clock, handle, handle.submit_lease_async(
        ClientId(client),
        seq,
        Authority {
            lease_generation: generation,
            epoch: sup.hub().latest().unwrap().obs.epoch_id,
            stop_generation: handle.stop_requests().current(),
            ..Authority::default()
        },
        clock.now() + Duration::from_secs(2),
        LeaseRequest::Release(LeaseRelease {
            connection: ConnectionHandle::from_ws_id(client).unwrap(),
            generation,
        }),
    ))
    .unwrap();
    assert!(matches!(reply, Reply::Lease { .. }), "lease release: {reply:?}");
}

fn torque_on_as(
    sup: &ArmSupervisor,
    handle: &RtExecutorHandle,
    clock: &ScriptedClock,
    bus: &Bus,
    (client, seq, lease): (u64, u64, u64),
) {
    let mut cx = Context::from_waker(Waker::noop());
    let deadline = clock.now() + Duration::from_secs(2);
    let mut enable = std::pin::pin!(handle.submit_transition_async(
        ClientId(client),
        seq,
        Authority {
            lease_generation: lease,
            epoch: sup.hub().latest().unwrap().obs.epoch_id,
            stop_generation: handle.stop_requests().current(),
            ..Authority::default()
        },
        deadline,
        TransitionOp::TorqueOn,
    ));
    assert!(enable.as_mut().poll(&mut cx).is_pending());
    loop {
        clock.run_full_releases(PERIOD_NS, 1);
        handle.drain_broker_replies();
        if let Poll::Ready(result) = enable.as_mut().poll(&mut cx) {
            let result = result.unwrap();
            assert!(
                matches!(
                    result,
                    Reply::Terminal {
                        outcome: armd::rt_core::broker::Outcome::Completed,
                        ..
                    }
                ),
                "{result:?}"
            );
            break;
        }
        assert!(clock.now() < deadline, "enable timed out");
    }
    clock.run_full_releases(PERIOD_NS, 20);
    assert!(sup.hub().latest().unwrap().obs.is_torqued);
    assert!(bus
        .wire
        .lock()
        .unwrap()
        .regs
        .iter()
        .all(|regs| regs[TORQUE] == 1));
}

impl Arm {
    async fn enabled(offset_rad: f32, fault_after_enable: bool) -> Self {
        Self::enabled_with(offset_rad, fault_after_enable, false).await.0
    }

    /// With `leases`, client 1 holds lease generation 1 for the first Enable.
    async fn enabled_with(offset_rad: f32, fault_after_enable: bool, leases: bool) -> (Self, u64) {
        let clock = ScriptedClock::new();
        let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
        // Scripted time runs seconds without client traffic; the lease must not expire.
        cfg.lease_timeout_ms = 60_000;
        let mut servo_cfg = cfg.feetech.clone().unwrap();
        servo_cfg.calibrated = true;
        let rest: Vec<_> = cfg
            .resting_positions()
            .iter()
            .zip(&servo_cfg.joints)
            .map(|(&q, calibration)| {
                calibration.steps_to_rad(i32::from(calibration.rad_to_steps(q)))
            })
            .collect();
        cfg.home_positions.clone_from(&rest);
        cfg.home_positions[0] += offset_rad;
        cfg.resting_pose.as_mut().unwrap().positions = Some(rest);
        let mut bus = Bus::new(true);
        bus.clock = Arc::new(Clock {
            inner: MockClock::starting_at(clock.now()),
            executor: Some(clock.clone()),
            ..Clock::default()
        });
        for (axis, (regs, &position)) in bus
            .wire
            .lock()
            .unwrap()
            .regs
            .iter_mut()
            .zip(&cfg.home_positions)
            .enumerate()
        {
            let calibration = &servo_cfg.joints[axis];
            let raw = calibration.rad_to_steps(position);
            regs[usize::from(REG_PRESENT_POSITION)..][..2].copy_from_slice(&raw.to_le_bytes());
            regs[usize::from(REG_MODEL_L)..][..2]
                .copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
            regs[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2].copy_from_slice(&4095u16.to_le_bytes());
            let current = calibration
                .protection_current_raw
                .unwrap_or(servo_cfg.protection_current_raw);
            regs[usize::from(REG_PROTECTION_CURRENT_L)..][..2]
                .copy_from_slice(&current.to_le_bytes());
            regs[usize::from(REG_OVERLOAD_TORQUE)] = calibration.overload_torque_raw.unwrap_or(40);
        }
        let driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect())
            .with_config(servo_cfg)
            .with_feetech_qualification();
        let sup =
            ArmSupervisor::new_with_feetech_qualification(cfg, true).with_driver(Box::new(driver));
        if !leases {
            sup.set_lease_enabled(false).await;
        }
        let park = Arc::new(AtomicBool::new(false));
        let disarm_proven = Arc::new(AtomicBool::new(false));
        let latch_watchdog = Arc::new(AtomicBool::new(false));
        let watchdog_latched = Arc::new(AtomicBool::new(false));
        let transition_pending = Arc::new(AtomicBool::new(false));
        let estop_latched = Arc::new(AtomicBool::new(false));
        let fixture = {
            let park = park.clone();
            let disarm_proven = disarm_proven.clone();
            let latch_watchdog = latch_watchdog.clone();
            let watchdog_latched = watchdog_latched.clone();
            let transition_pending = transition_pending.clone();
            let estop_latched = estop_latched.clone();
            Arc::new(move |core: &mut SupervisorInner, clock_now| {
                if latch_watchdog.swap(false, Ordering::Relaxed) {
                    core.safety
                        .latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
                }
                watchdog_latched.store(
                    core.safety
                        .has_latched_fault_kind(FaultKind::WatchdogTimeout),
                    Ordering::Relaxed,
                );
                if park.swap(false, Ordering::Relaxed) {
                    let plan = motion::prepare_motion(
                        &MotionPlanSnapshot::from_supervisor(core),
                        &MotionRequest::park(),
                    )
                    .unwrap();
                    let installed = motion::install_park_at(
                        core,
                        core.current_admission_stamp(),
                        &plan.slot,
                        None,
                        Some(core.safety.epoch_id()),
                        true,
                        core.boot_id(),
                        clock_now,
                    )
                    .unwrap();
                    assert!(matches!(installed, motion::MotionInstalled::Started { .. }));
                }
                transition_pending.store(
                    core.torque_transition_pending(),
                    Ordering::Relaxed,
                );
                estop_latched.store(
                    core.e_stop_latched.load(Ordering::Relaxed)
                        || core.estop_state.is_latched(),
                    Ordering::Relaxed,
                );
                disarm_proven.store(
                    core.driver
                        .as_ref()
                        .unwrap()
                        .as_exclusive_ref()
                        .unwrap()
                        .is_hardware_disarmed_confirmed(),
                    Ordering::Relaxed,
                );
            })
        };
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(RELEASE_PERIOD),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    after_release_fixture_setup: Some(fixture),
                    ..Default::default()
                },
            )
            .await
            .unwrap();

        let mut cx = Context::from_waker(Waker::noop());
        let mut open = std::pin::pin!(handle.open_connection_async(1));
        assert!(open.as_mut().poll(&mut cx).is_pending());
        clock.run_full_releases(PERIOD_NS, 1);
        open.await.unwrap().unwrap();
        clock.run_full_releases(PERIOD_NS, 15);
        let lease = if leases {
            let mut open2 = std::pin::pin!(handle.open_connection_async(2));
            assert!(open2.as_mut().poll(&mut cx).is_pending());
            clock.run_full_releases(PERIOD_NS, 1);
            open2.await.unwrap().unwrap();
            acquire_lease(&sup, &handle, &clock, 1, 100)
        } else {
            0
        };
        torque_on_as(&sup, &handle, &clock, &bus, (1, 1, lease));
        if fault_after_enable {
            latch_watchdog.store(true, Ordering::Relaxed);
            clock.run_full_releases(PERIOD_NS, 2);
            assert!(watchdog_latched.load(Ordering::Relaxed));
        }
        (
            Self {
                sup,
                handle: handle.clone(),
                clock,
                bus,
                park,
                disarm_proven,
                watchdog_latched,
                transition_pending,
                estop_latched,
            },
            lease,
        )
    }

    fn request_shutdown(&self, deadline: Instant) -> bool {
        let mut request = std::pin::pin!(self.handle.request_shutdown_until(deadline));
        let mut cx = Context::from_waker(Waker::noop());
        assert!(request.as_mut().poll(&mut cx).is_pending());
        loop {
            self.clock.run_full_releases(PERIOD_NS, 1);
            self.handle.maintenance_in_flight_for_test();
            if let Poll::Ready(result) = request.as_mut().poll(&mut cx) {
                assert!(self.clock.now() < deadline, "shutdown exceeded 600 ms");
                return result.unwrap();
            }
            assert!(self.clock.now() < deadline, "shutdown exceeded 600 ms");
        }
    }

    async fn commit_shutdown(&self, deadline: Instant) {
        let handle = self.handle.clone();
        let commit = tokio::task::spawn_blocking(move || handle.shutdown_and_join_until(deadline));
        while self.handle.maintenance_in_flight_for_test() == 0 {
            assert!(!commit.is_finished());
            assert!(Instant::now() < deadline);
            tokio::task::yield_now().await;
        }
        while self.handle.maintenance_in_flight_for_test() > 0 && !self.handle.is_exited() {
            self.clock
                .run_full_releases_until(PERIOD_NS, 1, || self.handle.is_exited());
            assert!(self.clock.now() < deadline);
        }
        commit.await.unwrap().unwrap();
    }

    fn assert_disarmed(&self) {
        let wire = self.bus.wire.lock().unwrap();
        assert_eq!(wire.disables, AXES as u16, "TORQUE_ENABLE=0 writes");
        assert!(wire.regs.iter().all(|regs| regs[TORQUE] == 0));
        assert!(
            self.disarm_proven.load(Ordering::Relaxed),
            "causal disarm proof"
        );
        assert!(!self.sup.hub().latest().unwrap().obs.is_torqued);
    }
}

impl Arm {
    fn park_to_rest(&self) -> Arc<armd::rt_core::publish::Snapshot> {
        let prev_id = self
            .sup
            .hub()
            .latest()
            .and_then(|s| s.obs.action.as_ref().map(|a| a.id))
            .unwrap_or(0);
        self.park.store(true, Ordering::Relaxed);
        for _ in 0..150 {
            self.clock.run_full_releases(PERIOD_NS, 1);
            let obs = &self.sup.hub().latest().unwrap().obs;
            if obs
                .action
                .as_ref()
                .is_some_and(|action| action.id > prev_id && !action.is_running())
            {
                break;
            }
        }
        self.sup.hub().latest().unwrap()
    }
}

#[tokio::test]
async fn executor_park_at_rest_confirms_torque_off() {
    let arm = Arm::enabled(0.0, false).await;
    let snapshot = arm.park_to_rest();
    arm.handle.stop_and_join();
    let action = snapshot.obs.action.as_ref().unwrap();
    assert_eq!(
        action.state.as_str(),
        "done",
        "park within 3000 ms: {action:?}"
    );
    arm.assert_disarmed();
}

#[tokio::test]
async fn executor_park_tail_rest_gate_refusal_stays_armed_and_retries() {
    let arm = Arm::enabled(0.0, false).await;
    let veto_axis = 1usize; // J2 (shoulder_lift)
    let present_off = usize::from(REG_PRESENT_POSITION);
    let rest_raw = {
        let wire = arm.bus.wire.lock().unwrap();
        u16::from_le_bytes([
            wire.regs[veto_axis][present_off],
            wire.regs[veto_axis][present_off + 1],
        ])
    };
    let perturbed_raw = rest_raw.wrapping_add(300); // ~0.46 rad > 0.15 rad tolerance

    arm.park.store(true, Ordering::Relaxed);
    let mut injected = false;
    let mut refused_snapshot = None;
    let hold = arm.handle.safe_hold_control();
    for _ in 0..150 {
        arm.clock
            .run_full_releases_until(PERIOD_NS, 1, || hold.is_active());
        if hold.is_active() {
            break;
        }
        if !injected && arm.transition_pending.load(Ordering::Relaxed) {
            let mut wire = arm.bus.wire.lock().unwrap();
            assert_eq!(
                wire.disables, 0,
                "disable must not have been dispatched before tail actuation"
            );
            wire.regs[veto_axis][present_off..present_off + 2]
                .copy_from_slice(&perturbed_raw.to_le_bytes());
            injected = true;
        }
        let snap = arm.sup.hub().latest().unwrap();
        if injected
            && snap
                .obs
                .action
                .as_ref()
                .is_some_and(|a| !a.is_running())
        {
            refused_snapshot = Some(snap);
            break;
        }
    }
    if hold.is_active() {
        let reason = hold.reason();
        arm.handle.stop_and_join();
        panic!("undispatched tail rest-gate refusal must NOT trigger SAFE-HOLD (reason={reason:?})");
    }
    assert!(injected, "park disable transition was never admitted");
    let snap = refused_snapshot.expect("first park action must terminate with refusal");
    let action = snap.obs.action.as_ref().unwrap();
    assert_eq!(action.state.as_str(), "failed", "action={action:?}");
    assert_eq!(
        action.code.as_deref(),
        Some("TORQUE_OFF_WOULD_DROP"),
        "action={action:?}"
    );
    let msg = action.message.as_deref().unwrap_or("");
    assert!(
        (msg.contains("shoulder_lift") || msg.contains("J2")) && msg.contains("0.150"),
        "refusal message must name vetoing axis and limit: {msg:?}"
    );
    assert_eq!(
        snap.obs.safety_state,
        armd::safety::SafetyState::Armed,
        "arm must stay Armed after undispatched rest-gate refusal: {:?}",
        snap.obs.safety_state
    );
    assert!(snap.obs.fault.is_none(), "no fault latched on refusal: {:?}", snap.obs.fault);
    assert!(snap.obs.is_torqued, "arm must remain energized after refusal");
    assert!(
        !arm.estop_latched.load(Ordering::Relaxed),
        "no estop latch on refusal"
    );
    {
        let wire = arm.bus.wire.lock().unwrap();
        assert_eq!(wire.disables, 0, "zero disable packets must be transmitted");
        assert!(wire.regs.iter().all(|regs| regs[TORQUE] == 1));
    }

    // Executor keeps releasing normally; restore in-tolerance position and retry park.
    {
        let mut wire = arm.bus.wire.lock().unwrap();
        wire.regs[veto_axis][present_off..present_off + 2]
            .copy_from_slice(&rest_raw.to_le_bytes());
    }
    arm.clock.run_full_releases(PERIOD_NS, 15);
    assert!(!hold.is_active(), "executor must keep releasing without SAFE-HOLD");
    assert!(!arm.handle.is_exited(), "executor must still be running");

    let retry_snap = arm.park_to_rest();
    arm.handle.stop_and_join();
    let retry_action = retry_snap.obs.action.as_ref().unwrap();
    assert_eq!(
        retry_action.state.as_str(),
        "done",
        "second park after returning in tolerance must succeed: {retry_action:?}"
    );
    arm.assert_disarmed();
}

#[tokio::test]
async fn executor_shutdown_at_rest_disables_before_confirming() {
    for fault in [false, true] {
        let arm = Arm::enabled(0.0, fault).await;
        let deadline = arm.clock.now() + Duration::from_millis(600);
        let goals_before = arm.bus.wire.lock().unwrap().goals;
        let confirmed = arm.request_shutdown(deadline);
        if !confirmed {
            arm.handle.stop_and_join();
        }
        arm.assert_disarmed();
        assert!(confirmed, "shutdown admission refused");
        assert!(
            arm.bus.wire.lock().unwrap().goals > goals_before,
            "stopped hold during rest qualification"
        );
        let now = arm.clock.now();
        arm.commit_shutdown(now + deadline.saturating_duration_since(now) / 2)
            .await;
        assert_eq!(arm.watchdog_latched.load(Ordering::Relaxed), fault);
    }
}

/// Real SO-ARM101 rc10: enable, park (torque off), enable again at rest, SIGTERM refused the
/// rest-qualified shutdown while rc4 confirmed it.
#[tokio::test]
async fn executor_shutdown_at_rest_after_park_and_reenable_disables() {
    let arm = Arm::enabled(0.0, false).await;
    let parked = arm.park_to_rest();
    assert_eq!(parked.obs.action.as_ref().unwrap().state.as_str(), "done");
    assert!(arm.bus.wire.lock().unwrap().regs.iter().all(|regs| regs[TORQUE] == 0));
    arm.clock.run_full_releases(PERIOD_NS, 15);
    torque_on(&arm.sup, &arm.handle, &arm.clock, &arm.bus, 2);
    arm.bus.wire.lock().unwrap().disables = 0;
    let deadline = arm.clock.now() + Duration::from_millis(600);
    let confirmed = arm.request_shutdown(deadline);
    if !confirmed {
        arm.handle.stop_and_join();
    }
    arm.assert_disarmed();
    assert!(confirmed, "shutdown admission refused");
    let now = arm.clock.now();
    arm.commit_shutdown(now + deadline.saturating_duration_since(now) / 2)
        .await;
}

/// Same sequence with leases as on the device: client 1 (lease 1) enables, the arm parks and
/// client 1 releases; client 2 takes lease 2, enables at rest, then SIGTERM.
#[tokio::test]
async fn executor_shutdown_after_park_under_second_lease_disables() {
    let (arm, lease1) = Arm::enabled_with(0.0, false, true).await;
    assert_eq!(lease1, 1);
    let parked = arm.park_to_rest();
    assert_eq!(parked.obs.action.as_ref().unwrap().state.as_str(), "done");
    release_lease(&arm.sup, &arm.handle, &arm.clock, 1, 101, lease1);
    arm.clock.run_full_releases(PERIOD_NS, 15);
    let lease2 = acquire_lease(&arm.sup, &arm.handle, &arm.clock, 2, 1);
    assert_eq!(lease2, 2);
    torque_on_as(&arm.sup, &arm.handle, &arm.clock, &arm.bus, (2, 2, lease2));
    arm.clock.run_full_releases(PERIOD_NS, 25);
    arm.bus.wire.lock().unwrap().disables = 0;
    let deadline = arm.clock.now() + Duration::from_millis(600);
    let confirmed = arm.request_shutdown(deadline);
    let record = armd::driver::feetech_shutdown_report();
    eprintln!("{record:?}");
    if !confirmed {
        arm.handle.stop_and_join();
        panic!("shutdown refused under lease 2: {record:?}");
    }
    assert!(record.is_some_and(|r| r.contains("expected=2") && r.contains("end=proof_confirmed")));
    arm.assert_disarmed();
    let now = arm.clock.now();
    arm.commit_shutdown(now + deadline.saturating_duration_since(now) / 2)
        .await;
}

/// Real SO-ARM101 rc11 record after park, re-enable under lease 2 and SIGTERM: rounds ok=8
/// max=3 expiry_missing=6 gate=pending, no write. A loaded servo reads +-1 step; each stopped
/// hold at the new measured position counted as motion and reset the rest window.
#[tokio::test]
async fn executor_shutdown_at_rest_with_one_step_position_jitter_disables() {
    let arm = Arm::enabled(0.0, false).await;
    assert_eq!(arm.park_to_rest().obs.action.as_ref().unwrap().state.as_str(), "done");
    arm.clock.run_full_releases(PERIOD_NS, 15);
    torque_on(&arm.sup, &arm.handle, &arm.clock, &arm.bus, 2);
    {
        let mut wire = arm.bus.wire.lock().unwrap();
        wire.present_jitter_mask = 0b10;
        wire.disables = 0;
    }
    arm.clock.run_full_releases(PERIOD_NS, 10);
    let deadline = arm.clock.now() + Duration::from_millis(600);
    let confirmed = arm.request_shutdown(deadline);
    let record = armd::driver::feetech_shutdown_report();
    if !confirmed {
        arm.handle.stop_and_join();
        panic!("shutdown refused with jitter: {record:?}");
    }
    arm.assert_disarmed();
    let now = arm.clock.now();
    arm.commit_shutdown(now + deadline.saturating_duration_since(now) / 2)
        .await;
}

#[tokio::test]
async fn executor_shutdown_outside_rest_holds_torque() {
    let arm = Arm::enabled(0.25, true).await;
    let confirmed = arm.request_shutdown(arm.clock.now() + Duration::from_millis(600));
    arm.handle.stop_and_join();
    assert!(!confirmed);
    let record = armd::driver::feetech_shutdown_report().expect("decision record");
    eprintln!("{record}");
    assert!(
        record.contains("end=refused_non_rest") && record.contains("violation=outside_tolerance joint=0")
            && record.contains("write attempts=0"),
        "{record}"
    );
    let wire = arm.bus.wire.lock().unwrap();
    assert_eq!(wire.disables, 0);
    assert!(wire.regs.iter().all(|regs| regs[TORQUE] == 1));
    assert!(arm.watchdog_latched.load(Ordering::Relaxed));
}

#[tokio::test]
async fn executor_shutdown_requires_off_readback_from_every_axis() {
    let arm = Arm::enabled(0.0, true).await;
    let hold_position = {
        let mut wire = arm.bus.wire.lock().unwrap();
        wire.ignore_disable_mask = 1 << (AXES - 1);
        wire.ignored_disable_pose_delta_steps = 24;
        let present = &wire.regs[AXES - 1][usize::from(REG_PRESENT_POSITION)..][..2];
        u16::from_le_bytes(present.try_into().unwrap()) + wire.ignored_disable_pose_delta_steps
    };
    let confirmed = arm.request_shutdown(arm.clock.now() + Duration::from_millis(600));
    let goals_before = arm.bus.wire.lock().unwrap().goals_by_axis;
    arm.clock.run_full_releases(PERIOD_NS, 6);
    arm.handle.stop_and_join();
    assert!(!confirmed);
    let wire = arm.bus.wire.lock().unwrap();
    assert_eq!(wire.disables, AXES as u16);
    assert!(
        wire.goals_by_axis[AXES - 1] > goals_before[AXES - 1],
        "stopped hold must resume on the axis proven on"
    );
    assert_eq!(
        wire.goals_by_axis[..AXES - 1],
        goals_before[..AXES - 1],
        "goals would reenergize disabled axes"
    );
    let goal = &wire.regs[AXES - 1][usize::from(REG_GOAL_POSITION)..][..2];
    assert_eq!(
        u16::from_le_bytes(goal.try_into().unwrap()),
        hold_position,
        "restored hold must use the position measured after the disable write"
    );
    assert_eq!(wire.regs[AXES - 1][TORQUE], 1);
    assert!(!arm.disarm_proven.load(Ordering::Relaxed));
    assert!(arm.watchdog_latched.load(Ordering::Relaxed));
}

#[tokio::test]
async fn executor_shutdown_disable_is_fenced_at_the_transport() {
    let arm = Arm::enabled(0.0, false).await;
    arm.bus.wire.lock().unwrap().stop_before_disable = Some(arm.handle.stop_requests().clone());
    let confirmed = arm.request_shutdown(arm.clock.now() + Duration::from_millis(600));
    arm.handle.stop_and_join();
    assert!(!confirmed);
    let wire = arm.bus.wire.lock().unwrap();
    assert!(
        wire.stop_before_disable.is_none(),
        "shutdown must reach the write callback"
    );
    assert_eq!(wire.disables, 0);
    assert!(wire.regs.iter().all(|regs| regs[TORQUE] == 1));
}

#[tokio::test]
async fn executor_shutdown_missing_readback_keeps_unproven_axes_masked() {
    let arm = Arm::enabled(0.0, false).await;
    {
        let mut wire = arm.bus.wire.lock().unwrap();
        wire.ignore_disable_mask = 1 << (AXES - 1);
        wire.silent_after_disable_mask = 1;
    }
    let confirmed = arm.request_shutdown(arm.clock.now() + Duration::from_millis(600));
    let goals = arm.bus.wire.lock().unwrap().goals_by_axis;
    arm.clock.run_full_releases(PERIOD_NS, 6);
    arm.handle.stop_and_join();
    assert!(!confirmed);
    let wire = arm.bus.wire.lock().unwrap();
    assert_eq!(wire.disables, AXES as u16);
    assert_eq!(wire.goals_by_axis, goals);
    assert_eq!(wire.regs[AXES - 1][TORQUE], 1);
}

#[tokio::test]
async fn executor_reports_feetech_goal_mismatch_after_enable() {
    let arm = Arm::enabled(0.0, false).await;
    let servo = 3;
    {
        let mut wire = arm.bus.wire.lock().unwrap();
        let registers = &mut wire.regs[servo];
        let offset = usize::from(REG_PRESENT_POSITION);
        let present = u16::from_le_bytes([registers[offset], registers[offset + 1]]);
        registers[offset..offset + 2].copy_from_slice(&(present - 400).to_le_bytes());
    }
    let hold = arm.handle.safe_hold_control();
    arm.clock.run_full_releases_until(PERIOD_NS, 4, || hold.is_active());
    use armd::model::SafeHoldReason;
    let reason = hold.reason();
    assert_eq!(reason, SafeHoldReason::FeetechGoalMismatch);
    assert_eq!(serde_json::to_value(reason).unwrap(), "FEETECH_GOAL_MISMATCH");
    assert!(arm.bus.wire.lock().unwrap().regs.iter().all(|regs| regs[TORQUE] == 0));
    arm.handle.stop_and_join();
}

