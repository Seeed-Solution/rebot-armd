use super::*;
use crate::scripted_clock::ScriptedClock;
use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, FeetechArmDriver,
    HoldPassReport, JointHoldStatus, JointTarget, TorqueOutcome, TorqueProgress,
};
use armd::model::{ArmConfig, JointState};
use armd::protocol::feetech::{
    self, REG_MAX_ANGLE_LIMIT_L, REG_MODEL_L, REG_OVERLOAD_TORQUE,
    REG_PRESENT_POSITION, REG_PROTECTION_CURRENT_L, REG_TORQUE_ENABLE,
};
use armd::rt_core::broker::{Authority, ClientId, Outcome, Reply, TransitionOp};
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::mailbox::MAX_DOF;
use armd::safety::{FaultCode, SafetyError, SafetyState};
use armd::supervisor::EnableLifecycle;
use armd::transport::{MockClock, MockTransport};
use armd::{ArmSupervisor, SupervisorInner, TorqueIntent};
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

fn enable_torque_admitted(inner: &mut SupervisorInner) -> Result<SafetyState, SafetyError> {
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp)?;
    SupervisorInner::enable_torque(admitted)
}

fn calibrated_feetech_config() -> ArmConfig {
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
    cfg.feetech = Some(servo_cfg);
    cfg.home_positions.clone_from(&rest);
    cfg.resting_pose.as_mut().unwrap().positions = Some(rest);
    cfg
}

fn encode_feetech_response(id: u8, err: u8, params: &[u8]) -> Vec<u8> {
    let len = (params.len() + 2) as u8;
    let mut sum: u32 = u32::from(id) + u32::from(len) + u32::from(err);
    for &b in params {
        sum += u32::from(b);
    }
    let checksum = !(sum as u8);
    let mut out = Vec::with_capacity(6 + params.len());
    out.extend_from_slice(&[0xFF, 0xFF, id, len, err]);
    out.extend_from_slice(params);
    out.push(checksum);
    out
}

fn feetech_feedback_bytes(ids: &[u8], steps: &[u16]) -> Vec<u8> {
    let mut out = Vec::new();
    for (&id, &raw) in ids.iter().zip(steps.iter()) {
        let lo = (raw & 0xFF) as u8;
        let hi = (raw >> 8) as u8;
        // 8 bytes: pos(2), speed(2), load(2), voltage(1=74 -> 7.4V), temp(1=30C)
        let params = [lo, hi, 0, 0, 0, 0, 74, 30];
        out.extend(encode_feetech_response(id, 0, &params));
    }
    out
}

fn feetech_reg_u8_resp(id: u8, val: u8) -> Vec<u8> {
    encode_feetech_response(id, 0, &[val])
}

fn run_rt_feetech_generic_disarm_clear() {
    let clock = ScriptedClock::new();
    let cfg = calibrated_feetech_config();
    assert!(cfg.feetech.is_some());
    let servo_cfg = cfg.feetech.clone().unwrap();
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
        regs[usize::from(REG_MODEL_L)..][..2].copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
        regs[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2].copy_from_slice(&4095u16.to_le_bytes());
        let current = calibration
            .protection_current_raw
            .unwrap_or(servo_cfg.protection_current_raw);
        regs[usize::from(REG_PROTECTION_CURRENT_L)..][..2].copy_from_slice(&current.to_le_bytes());
        regs[usize::from(REG_OVERLOAD_TORQUE)] = calibration.overload_torque_raw.unwrap_or(40);
    }

    // Qualified RT Feetech driver: trigger FailedHold with axis 1 ignoring the protective
    // TORQUE_ENABLE=0 write so the protective disable times out unconfirmed
    // (`protective_enable_disarm_confirmed() == false`). Then axis 1 drops to 0 out-of-band and
    // idle RT polling reads fresh sequenced Off on all axes (`is_hardware_disarmed_confirmed() ==
    // true`, `protective_enable_disarm_confirmed() == false`). Clear-fault MUST NOT treat that
    // generic idle disarm evidence as protective-disable confirmation.
    let driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect())
        .with_config(servo_cfg)
        .with_feetech_qualification();
    let sup =
        ArmSupervisor::new_with_feetech_qualification(cfg, true).with_driver(Box::new(driver));
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .unwrap();

    rt.block_on(async {
        sup.set_lease_enabled(false).await;
        let run_clear = Arc::new(AtomicBool::new(false));
        let disarmed_seen = Arc::new(AtomicBool::new(false));
        let result = Arc::new(Mutex::new(None::<(
            EnableLifecycle,
            TorqueIntent,
            bool,
            bool,
            bool,
            Result<(SafetyState, bool), String>,
        )>));
        let fixture = {
            let run_clear = run_clear.clone();
            let disarmed_seen = disarmed_seen.clone();
            let result = result.clone();
            Arc::new(move |core: &mut SupervisorInner, _| {
                let (generic_off, protective_off) = {
                    let drv = core.driver.as_ref().unwrap().as_exclusive_ref().unwrap();
                    (
                        drv.is_hardware_disarmed_confirmed(),
                        drv.protective_enable_disarm_confirmed(),
                    )
                };
                if generic_off && !protective_off {
                    disarmed_seen.store(true, Ordering::Relaxed);
                }
                if !run_clear.swap(false, Ordering::Relaxed) {
                    return;
                }
                let before = (
                    core.enable_lifecycle(),
                    core.torque_intent(),
                    core.is_torqued,
                    generic_off,
                    protective_off,
                );
                let cleared = core
                    .clear_fault_executor_bounded(Instant::now() + Duration::from_secs(1))
                    .map(|s| (s, core.is_torqued))
                    .map_err(|e| format!("{e:?}"));
                *result.lock().unwrap() = Some((
                    before.0, before.1, before.2, before.3, before.4, cleared,
                ));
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

        // Axis 0 starts energized so generic `is_hardware_disarmed_confirmed()` is false.
        // Delay RX past the broker transition so TorqueOn starts its survey and is then revoked by
        // closing the lease holder connection BEFORE preseed is dispatched (no protective disable
        // is started). Because generic disarm proof is false at failure, supervisor enters
        // FailedHold (`enable_dispatched == false`).
        {
            let mut wire = bus.wire.lock().unwrap();
            wire.regs[0][TORQUE] = 1;
        }
        clock.run_full_releases(PERIOD_NS, 5);
        let now = clock.now();
        bus.wire.lock().unwrap().rx_ready_at = Some(now + Duration::from_secs(2));
        let deadline = now + Duration::from_secs(2);
        let mut torque_fut = std::pin::pin!(handle.submit_transition_async(
            ClientId(1),
            1,
            Authority {
                epoch: sup.hub().latest().unwrap().obs.epoch_id,
                stop_generation: handle.stop_requests().current(),
                ..Authority::default()
            },
            deadline,
            TransitionOp::TorqueOn,
        ));
        let mut cx = Context::from_waker(Waker::noop());
        assert!(torque_fut.as_mut().poll(&mut cx).is_pending());
        // Admit TorqueOn into survey phase (blocked on rx_ready_at).
        clock.run_full_releases(PERIOD_NS, 2);
        // Interrupt mid-survey with a Stop generation bump -> aborted before preseed.
        let _ = handle.stop_requests().request();
        let reply = drive(&clock, &handle, torque_fut).unwrap();
        assert!(
            matches!(reply, Reply::Terminal { outcome: Outcome::Failed(_), .. }),
            "expected failed TorqueOn reply, got {reply:?}"
        );
        assert!(
            sup.hub().latest().unwrap().obs.is_torqued,
            "is_torqued must be true in FailedHold"
        );

        // Now axis 0 drops to 0 out-of-band; idle RT background polling acquires two fresh
        // sequenced Off reads per axis -> generic `is_hardware_disarmed_confirmed() == true`,
        // while `protective_enable_disarm_confirmed()` remains `false`.
        {
            let mut wire = bus.wire.lock().unwrap();
            wire.rx_ready_at = None;
            wire.regs[0][TORQUE] = 0;
        }
        disarmed_seen.store(false, Ordering::Relaxed);
        for _ in 0..40 {
            clock.run_full_releases(PERIOD_NS, 1);
            if disarmed_seen.load(Ordering::Relaxed) {
                break;
            }
        }
        assert!(
            disarmed_seen.load(Ordering::Relaxed),
            "idle RT polling must establish generic is_hardware_disarmed_confirmed()"
        );

        run_clear.store(true, Ordering::Relaxed);
        clock.run_full_releases(PERIOD_NS, 1);
        handle.stop_and_join();

        let (lifecycle, intent, was_torqued, generic_off, protective_off, cleared) =
            result.lock().unwrap().clone().expect("clear hook must have run");
        assert_eq!(lifecycle, EnableLifecycle::FailedHold);
        assert_eq!(intent, TorqueIntent::On);
        assert!(was_torqued);
        assert!(
            generic_off,
            "RT Feetech idle polling must prove generic is_hardware_disarmed_confirmed()"
        );
        assert!(
            !protective_off,
            "protective_enable_disarm_confirmed() must remain false after protective timeout"
        );
        let (state, is_torqued_after) = cleared.expect("clear_fault should succeed");
        assert_eq!(state, SafetyState::Idle);
        assert!(
            is_torqued_after,
            "generic RT Feetech disarm evidence without protective_enable_disarm_confirmed() must keep is_torqued=true"
        );
    });
}

#[test]
fn rt_feetech_generic_disarm_keeps_is_torqued_true_on_executor_clear() {
    run_rt_feetech_generic_disarm_clear();
}

fn build_non_rt_feetech_failed_hold_with_cached_off() -> SupervisorInner {
    let cfg = calibrated_feetech_config();
    assert!(cfg.feetech.is_some());
    let servo_cfg = cfg.feetech.clone().unwrap();
    let clock = MockClock::new();
    let mut mock = MockTransport::new().with_clock(clock.clone());
    let servo_ids: Vec<u8> = (1..=6).collect();
    let steps: Vec<u16> = cfg
        .home_positions
        .iter()
        .zip(&servo_cfg.joints)
        .map(|(&q, cal)| cal.rad_to_steps(q))
        .collect();
    let sync_pos_req_1 =
        feetech::build_sync_read(&servo_ids[..3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    let sync_pos_req_2 =
        feetech::build_sync_read(&servo_ids[3..], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
    mock.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &steps[..3]));
    mock.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &steps[3..]));
    for &id in &servo_ids {
        let req = feetech::build_read(id, REG_TORQUE_ENABLE, 1);
        mock.stage_reply(&req, &feetech_reg_u8_resp(id, 0));
    }

    let mut drv = FeetechArmDriver::new(mock, servo_ids)
        .with_config(servo_cfg)
        .with_calibrated(false)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
    // Single feedback read makes positions fresh while leaving reported_enable incomplete so
    // enable refusal enters FailedHold (torque_enable_commanded remains false).
    drv.read_joint_states().unwrap();

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    let err = enable_torque_admitted(&mut inner).unwrap_err();
    assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::FailedHold);
    assert_eq!(inner.torque_intent(), TorqueIntent::On);
    assert!(inner.is_torqued);
    assert_eq!(
        inner.safety.fault().map(|f| f.code),
        Some(FaultCode::EnableFailed)
    );
    // Establish non-RT cached `reported_enable == [Some(0); 6]` within 600 ms on the driver
    // (generic `is_hardware_disarmed_confirmed() == true`, `protective_enable_disarm_confirmed() == false`)
    // while supervisor stays in FailedHold with torque_intent=On, is_torqued=true.
    inner
        .driver
        .as_mut()
        .unwrap()
        .with_mut(|drv| drv.set_torque(false))
        .unwrap()
        .unwrap();
    inner.tick(0.02);
    let (generic_off, protective_off) = {
        let drv = inner.driver.as_ref().unwrap().read().unwrap();
        (
            drv.is_hardware_disarmed_confirmed(),
            drv.protective_enable_disarm_confirmed(),
        )
    };
    assert!(
        generic_off,
        "non-RT Feetech cached Off reads within 600 ms must satisfy generic is_hardware_disarmed_confirmed()"
    );
    assert!(
        !protective_off,
        "non-RT Feetech must never satisfy protective_enable_disarm_confirmed()"
    );
    inner
}

#[test]
fn non_rt_feetech_cached_off_keeps_is_torqued_true_on_executor_clear() {
    let mut inner = build_non_rt_feetech_failed_hold_with_cached_off();
    let cleared = inner
        .clear_fault_executor_bounded(Instant::now() + Duration::from_secs(1))
        .expect("executor clear_fault should succeed");
    assert_eq!(cleared, SafetyState::Idle);
    assert!(
        inner.is_torqued,
        "non-RT Feetech cached Off evidence must NOT clear is_torqued on executor clear_fault"
    );
}

#[test]
fn non_rt_feetech_cached_off_keeps_is_torqued_true_on_legacy_clear() {
    let mut inner = build_non_rt_feetech_failed_hold_with_cached_off();
    let cleared = inner
        .clear_fault()
        .expect("legacy clear_fault should succeed");
    assert_eq!(cleared, SafetyState::Idle);
    assert!(
        inner.is_torqued,
        "non-RT Feetech cached Off evidence must NOT clear is_torqued on legacy clear_fault"
    );
}

struct NonFeetechGenericDisarmDriver {
    positions: Vec<f32>,
}

impl ArmDriver for NonFeetechGenericDisarmDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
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
        EnableState::Disabled
    }

    fn is_hardware_disarmed_confirmed(&self) -> bool {
        true
    }

    fn has_any_joint_enabled(&self) -> bool {
        false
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

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self
            .positions
            .iter()
            .map(|&position| JointState {
                position,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend(self.positions.iter().map(|&position| JointState {
            position,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        }));
        Some(())
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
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
    ) -> Result<HoldPassReport, ArmDriverError> {
        let dof = self.positions.len().min(MAX_DOF).min(targets.len());
        let mut report = HoldPassReport::empty(dof);
        for j in 0..dof {
            report.joint_status[j] = if (hold_mask & (1u64 << j)) != 0 {
                report.sent_any = true;
                JointHoldStatus::Held
            } else {
                JointHoldStatus::SkippedOff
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

fn build_non_feetech_on_feetech_profile_failed_hold() -> SupervisorInner {
    let cfg = calibrated_feetech_config();
    assert!(cfg.feetech.is_some());
    let drv = NonFeetechGenericDisarmDriver {
        positions: cfg.home_positions.clone(),
    };
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.tick(0.02);
    let err = enable_torque_admitted(&mut inner).unwrap_err();
    assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::FailedHold);
    assert_eq!(inner.torque_intent(), TorqueIntent::On);
    assert!(inner.is_torqued);
    let (generic_off, protective_off) = {
        let drv = inner.driver.as_ref().unwrap().read().unwrap();
        (
            drv.is_hardware_disarmed_confirmed(),
            drv.protective_enable_disarm_confirmed(),
        )
    };
    assert!(generic_off);
    assert!(!protective_off);
    inner
}

#[test]
fn non_feetech_driver_on_feetech_profile_keeps_is_torqued_true_on_executor_clear() {
    let mut inner = build_non_feetech_on_feetech_profile_failed_hold();
    let cleared = inner
        .clear_fault_executor_bounded(Instant::now() + Duration::from_secs(1))
        .expect("executor clear_fault should succeed");
    assert_eq!(cleared, SafetyState::Idle);
    assert!(
        inner.is_torqued,
        "non-Feetech driver mounted on a Feetech profile must NOT clear is_torqued via generic is_hardware_disarmed_confirmed()"
    );
}

#[test]
fn non_feetech_driver_on_feetech_profile_keeps_is_torqued_true_on_legacy_clear() {
    let mut inner = build_non_feetech_on_feetech_profile_failed_hold();
    let cleared = inner
        .clear_fault()
        .expect("legacy clear_fault should succeed");
    assert_eq!(cleared, SafetyState::Idle);
    assert!(
        inner.is_torqued,
        "non-Feetech driver mounted on a Feetech profile must NOT clear is_torqued via generic is_hardware_disarmed_confirmed()"
    );
}
