use super::*;
use crate::scripted_clock::ScriptedClock;
use armd::model::{ArmConfig, EnableState};
use armd::rt_core::broker::{Authority, ClientId, Outcome, Reply, TransitionOp};
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::safety::FaultCode;
use armd::{ArmSupervisor, SafetyState, SupervisorInner, TorqueIntent};
use std::future::Future;
use std::task::{Context, Poll, Waker};

const PERIOD_NS: u64 = 20_000_000;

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

struct QualifiedRig {
    sup: ArmSupervisor,
    handle: RtExecutorHandle,
    clock: Arc<ScriptedClock>,
    bus: Bus,
    disarm_proven: Arc<AtomicBool>,
}

impl QualifiedRig {
    async fn start() -> Self {
        let clock = ScriptedClock::new();
        let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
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
            regs[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2]
                .copy_from_slice(&4095u16.to_le_bytes());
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
        sup.set_lease_enabled(false).await;
        let disarm_proven = Arc::new(AtomicBool::new(false));
        let fixture = {
            let disarm_proven = disarm_proven.clone();
            Arc::new(move |core: &mut SupervisorInner, _| {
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
        Self {
            sup,
            handle: handle.clone(),
            clock,
            bus,
            disarm_proven,
        }
    }

    fn trigger_failed_hold_enable(&self) {
        // Axis 0 ignores the preseed GOAL_POSITION write so goal readback fails with
        // FEETECH_GOAL_MISMATCH and starts protective torque-off.
        self.bus.wire.lock().unwrap().ignore_writes_mask = 1 << 0;
        let deadline = self.clock.now() + Duration::from_secs(2);
        let reply = drive(
            &self.clock,
            &self.handle,
            self.handle.submit_transition_async(
                ClientId(1),
                1,
                Authority {
                    epoch: self.sup.hub().latest().unwrap().obs.epoch_id,
                    stop_generation: self.handle.stop_requests().current(),
                    ..Authority::default()
                },
                deadline,
                TransitionOp::TorqueOn,
            ),
        )
        .unwrap();
        assert!(
            matches!(
                reply,
                Reply::Terminal {
                    outcome: Outcome::Failed(armd::driver::FEETECH_GOAL_MISMATCH),
                    ..
                }
            ),
            "expected FEETECH_GOAL_MISMATCH, got {reply:?}"
        );
        self.bus.wire.lock().unwrap().ignore_writes_mask = 0;
    }

    fn clear_fault(&self) -> SafetyState {
        drive(&self.clock, &self.handle, self.handle.clear_fault_async())
            .unwrap()
            .expect("clear_fault should succeed")
    }
}

#[tokio::test]
async fn protective_disable_after_failed_hold_reconciles_is_torqued_and_keeps_fault_latch() {
    let rig = QualifiedRig::start().await;
    rig.trigger_failed_hold_enable();

    // Immediately after FailedHold (before protective Off proof completes), torque is reported on.
    let initial = rig.sup.hub().latest().unwrap().obs.clone();
    assert_eq!(initial.fault.as_ref().map(|f| f.code), Some(FaultCode::EnableFailed));
    assert!(initial.is_torqued);

    // Run releases until the protective disable writes TORQUE_ENABLE=0 and proves Off on every axis.
    for _ in 0..40 {
        rig.clock.run_full_releases(PERIOD_NS, 1);
        if rig.disarm_proven.load(Ordering::Relaxed) {
            break;
        }
    }
    assert!(rig.disarm_proven.load(Ordering::Relaxed), "driver must prove all axes Off");
    // One more release so the published observation reflects the reconciled state.
    rig.clock.run_full_releases(PERIOD_NS, 1);

    let obs = rig.sup.hub().latest().unwrap().obs.clone();
    assert_eq!(obs.enable_state, EnableState::Disabled);
    assert!(
        !obs.is_torqued,
        "confirmed protective disable after FailedHold must reconcile is_torqued=false"
    );
    assert_eq!(
        obs.fault.as_ref().map(|f| f.code),
        Some(FaultCode::EnableFailed),
        "ENABLE_FAILED fault latch must stay active until clear_fault"
    );

    // Clearing the fault after confirmed Off must keep is_torqued=false.
    let cleared = rig.clear_fault();
    assert_eq!(cleared, SafetyState::Idle);
    rig.clock.run_full_releases(PERIOD_NS, 2);
    let after_clear = rig.sup.hub().latest().unwrap().obs.clone();
    assert_eq!(after_clear.safety_state, SafetyState::Idle);
    assert!(!after_clear.is_torqued);
    assert_eq!(after_clear.enable_state, EnableState::Disabled);

    rig.handle.stop_and_join();
}

#[tokio::test]
async fn incomplete_protective_disable_after_failed_hold_keeps_is_torqued_true() {
    let rig = QualifiedRig::start().await;
    // Axis 1 is energized by preseed and ignores TORQUE_ENABLE=0 writes, so post-write Off proof
    // can never complete on every axis.
    rig.bus.wire.lock().unwrap().ignore_disable_mask = 1 << 1;
    rig.trigger_failed_hold_enable();

    // Run well past the 500 ms protective disable window.
    rig.clock.run_full_releases(PERIOD_NS, 40);
    assert!(!rig.disarm_proven.load(Ordering::Relaxed), "Off proof must stay incomplete");
    assert_eq!(rig.bus.wire.lock().unwrap().regs[1][TORQUE], 1, "axis 1 must remain energized");
    let obs = rig.sup.hub().latest().unwrap().obs.clone();
    assert!(
        obs.is_torqued,
        "is_torqued must remain true when protective disable Off proof is incomplete"
    );
    assert!(
        obs.faults.contains(&FaultCode::EnableFailed),
        "ENABLE_FAILED must stay latched in obs.faults: {:?}",
        obs.faults
    );

    rig.handle.stop_and_join();
}

#[tokio::test]
async fn clear_fault_executor_does_not_keep_is_torqued_true_when_driver_confirmed_off() {
    let clock = ScriptedClock::new();
    let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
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
    sup.set_lease_enabled(false).await;

    let run_check = Arc::new(AtomicBool::new(false));
    let check_result = Arc::new(Mutex::new(None::<(bool, TorqueIntent, armd::supervisor::EnableLifecycle)>));
    let fixture = {
        let run_check = run_check.clone();
        let check_result = check_result.clone();
        let bus = bus.clone();
        Arc::new(move |core: &mut SupervisorInner, _| {
            if !run_check.swap(false, Ordering::Relaxed) {
                return;
            }
            assert_eq!(core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
            assert_eq!(core.torque_intent(), TorqueIntent::On);
            assert!(core.is_torqued);

            // Finish protective disable directly on the driver while core is still in FailedHold
            // (before any supervisor tick reconciliation) and refresh position feedback.
            let drv = core.driver.as_mut().unwrap().as_exclusive_mut().unwrap();
            for seq in 500..=560 {
                let now = bus.clock.now();
                let io = bus.release(seq, 3, 64);
                drv.rt_ext_mut().unwrap().begin_release(io);
                drv.rt_ext_mut().unwrap().set_release_schedule(Some(
                    armd::driver::rt_contract::ReleaseSchedule {
                        index: seq,
                        scheduled_at: now,
                        cutoff: io.tx_cutoff,
                    },
                ));
                let _ = drv.rt_ext_mut().unwrap().service_post_output();
                drv.rt_ext_mut().unwrap().end_release();
                bus.clock.inner.advance(RELEASE_PERIOD);
                if drv.is_hardware_disarmed_confirmed() {
                    break;
                }
            }
            assert!(drv.is_hardware_disarmed_confirmed(), "driver must confirm Off");
            let mut states = Vec::new();
            let now = bus.clock.now();
            let io = bus.release(561, 3, 64);
            drv.rt_ext_mut().unwrap().begin_release(io);
            drv.rt_ext_mut().unwrap().set_release_schedule(Some(
                armd::driver::rt_contract::ReleaseSchedule {
                    index: 561,
                    scheduled_at: now,
                    cutoff: io.tx_cutoff,
                },
            ));
            let _ = drv.rt_ext_mut().unwrap().read_executor_step2_feedback(&mut states, io.tx_cutoff);
            let _ = drv.rt_ext_mut().unwrap().service_post_output();
            drv.rt_ext_mut().unwrap().end_release();

            let cleared = core
                .clear_fault_executor_bounded(Instant::now() + Duration::from_secs(1))
                .expect("clear_fault_executor should succeed");
            assert_eq!(cleared, SafetyState::Idle);
            *check_result.lock().unwrap() =
                Some((core.is_torqued, core.torque_intent(), core.enable_lifecycle()));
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

    // Trigger FailedHold with axis 0 ignoring writes; protective disable stays unconfirmed while
    // ignore_writes_mask is set.
    bus.wire.lock().unwrap().ignore_writes_mask = 1 << 0;
    let deadline = clock.now() + Duration::from_secs(2);
    let reply = drive(
        &clock,
        &handle,
        handle.submit_transition_async(
            ClientId(1),
            1,
            Authority {
                epoch: sup.hub().latest().unwrap().obs.epoch_id,
                stop_generation: handle.stop_requests().current(),
                ..Authority::default()
            },
            deadline,
            TransitionOp::TorqueOn,
        ),
    )
    .unwrap();
    assert!(matches!(
        reply,
        Reply::Terminal {
            outcome: Outcome::Failed(armd::driver::FEETECH_GOAL_MISMATCH),
            ..
        }
    ));
    bus.wire.lock().unwrap().ignore_writes_mask = 0;

    run_check.store(true, Ordering::Relaxed);
    clock.run_full_releases(PERIOD_NS, 1);
    handle.stop_and_join();

    let (is_torqued, torque_intent, lifecycle) =
        check_result.lock().unwrap().expect("fixture hook must have run");
    assert!(
        !is_torqued,
        "clear_fault_executor must not keep is_torqued=true when driver has confirmed Off"
    );
    assert_eq!(torque_intent, TorqueIntent::Off);
    assert_eq!(lifecycle, armd::supervisor::EnableLifecycle::Disarmed);
}
