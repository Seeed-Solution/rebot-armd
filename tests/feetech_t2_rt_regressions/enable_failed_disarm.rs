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
    protective_proven: Arc<AtomicBool>,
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
        let protective_proven = Arc::new(AtomicBool::new(false));
        let fixture = {
            let disarm_proven = disarm_proven.clone();
            let protective_proven = protective_proven.clone();
            Arc::new(move |core: &mut SupervisorInner, _| {
                let drv = core.driver.as_ref().unwrap().as_exclusive_ref().unwrap();
                disarm_proven.store(drv.is_hardware_disarmed_confirmed(), Ordering::Relaxed);
                protective_proven
                    .store(drv.protective_enable_disarm_confirmed(), Ordering::Relaxed);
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
            protective_proven,
        }
    }

    fn trigger_failed_hold_enable(&self, seq: u64) {
        // Axis 0 ignores the preseed GOAL_POSITION write so goal readback fails with
        // FEETECH_GOAL_MISMATCH and starts protective torque-off.
        self.bus.wire.lock().unwrap().ignore_writes_mask = 1 << 0;
        let deadline = self.clock.now() + Duration::from_secs(2);
        let reply = drive(
            &self.clock,
            &self.handle,
            self.handle.submit_transition_async(
                ClientId(1),
                seq,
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
    rig.trigger_failed_hold_enable(1);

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
    rig.trigger_failed_hold_enable(1);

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

struct ProtectiveProofTestDriver {
    positions: Vec<f32>,
    protective_confirmed: Arc<AtomicBool>,
}

impl armd::driver::ArmDriver for ProtectiveProofTestDriver {
    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: false,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: true,
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn enable_state(&self) -> EnableState {
        if self.protective_confirmed.load(Ordering::Relaxed) {
            EnableState::Disabled
        } else {
            EnableState::Unknown
        }
    }

    fn is_hardware_disarmed_confirmed(&self) -> bool {
        self.protective_confirmed.load(Ordering::Relaxed)
    }

    fn protective_enable_disarm_confirmed(&self) -> bool {
        self.protective_confirmed.load(Ordering::Relaxed)
    }

    fn has_any_joint_enabled(&self) -> bool {
        !self.protective_confirmed.load(Ordering::Relaxed)
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::from_millis(10)); self.positions.len()]
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.resize(self.positions.len(), Some(Duration::from_millis(10)));
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.resize(self.positions.len(), Some(10));
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        dof == self.positions.len() && Duration::from_millis(10) <= max_age
    }

    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
        Ok(self
            .positions
            .iter()
            .map(|&position| armd::model::JointState {
                position,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<armd::model::JointState>) -> Option<()> {
        out.clear();
        out.extend(self.positions.iter().map(|&position| armd::model::JointState {
            position,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        }));
        Some(())
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<armd::model::JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let states = self.read_joint_states()?;
        out.clear();
        out.extend(states);
        Ok((1, false))
    }

    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool {
        out.clear();
        out.resize(self.positions.len(), 0.0);
        true
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn write_measured_hold_masked(
        &mut self,
        hold_mask: u64,
        targets: &[JointTarget],
    ) -> Result<armd::driver::HoldPassReport, ArmDriverError> {
        let dof = self
            .positions
            .len()
            .min(armd::rt_core::mailbox::MAX_DOF)
            .min(targets.len());
        let mut report = armd::driver::HoldPassReport::empty(dof);
        for j in 0..dof {
            report.joint_status[j] = if (hold_mask & (1u64 << j)) != 0 {
                report.sent_any = true;
                armd::driver::JointHoldStatus::Held
            } else {
                armd::driver::JointHoldStatus::SkippedOff
            };
        }
        Ok(report)
    }

    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        if enable {
            Err(ArmDriverError::ProtocolStatic("mock enable failed"))
        } else {
            Ok(())
        }
    }

    fn begin_torque_budgeted(
        &mut self,
        enable: bool,
        _: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if enable {
            Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
        } else {
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
        }
    }
}

#[test]
fn clear_fault_legacy_reconciles_is_torqued_when_protective_enable_disarm_confirmed() {
    let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    cfg.lease_timeout_ms = 60_000;
    let rest = cfg.resting_positions().to_vec();
    cfg.home_positions.clone_from(&rest);
    cfg.resting_pose.as_mut().unwrap().positions = Some(rest.clone());

    let protective_confirmed = Arc::new(AtomicBool::new(false));
    let drv = ProtectiveProofTestDriver {
        positions: rest,
        protective_confirmed: protective_confirmed.clone(),
    };
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.tick(0.02);

    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    assert!(SupervisorInner::enable_torque(admitted).is_err());
    assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert_eq!(inner.torque_intent(), TorqueIntent::On);
    assert!(inner.is_torqued);

    // Driver confirms its protective enable-verification disable BEFORE tick reconciliation.
    protective_confirmed.store(true, Ordering::Relaxed);

    let cleared = inner
        .clear_fault()
        .expect("legacy clear_fault should succeed");
    assert_eq!(cleared, SafetyState::Idle);
    assert!(
        !inner.is_torqued,
        "legacy clear_fault must reconcile is_torqued=false when protective_enable_disarm_confirmed() is true"
    );
    assert_eq!(inner.torque_intent(), TorqueIntent::Off);
    assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::Disarmed);
}

#[tokio::test]
async fn partial_protective_disable_and_timeout_never_publishes_is_torqued_false_on_any_release() {
    let rig = QualifiedRig::start().await;
    // Axis 1 stays energized while axes 0,2,3,4,5 turn off during protective disable.
    rig.bus.wire.lock().unwrap().ignore_disable_mask = 1 << 1;
    rig.trigger_failed_hold_enable(1);

    let initial = rig.sup.hub().latest().unwrap();
    assert!(
        initial.obs.is_torqued,
        "initial FailedHold observation must report is_torqued=true"
    );
    let mut last_seq = initial.meta.seq;
    let mut releases_checked = 0usize;

    // Sample EVERY single published observation across the full 500 ms protective disable window
    // and well past timeout: `is_torqued` must NEVER drop to `false` early on any release.
    for step in 0..45 {
        rig.clock.run_full_releases(PERIOD_NS, 1);
        let latest = rig.sup.hub().latest().unwrap();
        let obs = latest.obs.clone();
        assert!(
            latest.meta.seq > last_seq,
            "expected observation sequence to advance on release {step}"
        );
        last_seq = latest.meta.seq;
        releases_checked += 1;
        assert!(
            obs.is_torqued,
            "release {step} (seq={}) published transient is_torqued=false during partial protective disable / timeout",
            latest.meta.seq
        );
        assert!(
            obs.faults.contains(&FaultCode::EnableFailed),
            "release {step} lost ENABLE_FAILED latch: {:?}",
            obs.faults
        );
        assert!(
            !rig.protective_proven.load(Ordering::Relaxed),
            "release {step} must not claim protective_enable_disarm_confirmed() while axis 1 is still on"
        );
    }
    assert_eq!(releases_checked, 45);
    let wire = rig.bus.wire.lock().unwrap();
    assert_eq!(wire.regs[1][TORQUE], 1, "axis 1 must remain energized");
    for axis in [0usize, 2, 3, 4, 5] {
        assert_eq!(wire.regs[axis][TORQUE], 0, "axis {axis} should have disabled");
    }
    drop(wire);

    rig.handle.stop_and_join();
}

#[tokio::test]
async fn subsequent_enable_attempt_invalidates_protective_enable_disarm_proof() {
    let rig = QualifiedRig::start().await;

    // 1. First FailedHold completes protective disable -> protective_enable_disarm_confirmed() == true.
    rig.trigger_failed_hold_enable(1);
    for _ in 0..40 {
        rig.clock.run_full_releases(PERIOD_NS, 1);
        if rig.protective_proven.load(Ordering::Relaxed) {
            break;
        }
    }
    assert!(
        rig.protective_proven.load(Ordering::Relaxed),
        "first protective disable must set protective_enable_disarm_confirmed()"
    );
    rig.clock.run_full_releases(PERIOD_NS, 1);
    assert!(!rig.sup.hub().latest().unwrap().obs.is_torqued);

    // Clear the first fault; proof marker stays true until a subsequent enable starts.
    assert_eq!(rig.clear_fault(), SafetyState::Idle);
    rig.clock.run_full_releases(PERIOD_NS, 1);
    assert!(rig.protective_proven.load(Ordering::Relaxed));

    // 2. Subsequent enable attempt fails AND axis 1 ignores protective TORQUE_ENABLE=0 writes:
    //    the earlier protective-disable proof marker MUST be invalidated immediately when the
    //    new enable begins, so neither tick reconciliation nor a subsequent clear_fault may
    //    clear `is_torqued`.
    rig.bus.wire.lock().unwrap().ignore_disable_mask = 1 << 1;
    rig.trigger_failed_hold_enable(2);
    assert!(
        !rig.protective_proven.load(Ordering::Relaxed),
        "subsequent enable attempt must invalidate prior protective_enable_disarm_confirmed() proof"
    );

    // Run past the protective disable timeout and verify every release keeps is_torqued=true.
    for step in 0..40 {
        rig.clock.run_full_releases(PERIOD_NS, 1);
        assert!(
            !rig.protective_proven.load(Ordering::Relaxed),
            "stale protective proof must remain invalidated on release {step}"
        );
        assert!(
            rig.sup.hub().latest().unwrap().obs.is_torqued,
            "is_torqued must remain true after unconfirmed second protective disable (release {step})"
        );
    }

    // Clearing the fault after the invalidated second protective disable MUST keep is_torqued=true.
    assert_eq!(rig.clear_fault(), SafetyState::Idle);
    rig.clock.run_full_releases(PERIOD_NS, 2);
    let after_clear = rig.sup.hub().latest().unwrap().obs.clone();
    assert_eq!(after_clear.safety_state, SafetyState::Idle);
    assert!(
        after_clear.is_torqued,
        "clear_fault after invalidated protective proof must keep is_torqued=true"
    );

    rig.handle.stop_and_join();
}
