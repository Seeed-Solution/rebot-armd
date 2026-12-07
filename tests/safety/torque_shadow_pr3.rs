// TQ-PR3 tests:
// 1. Reproductions & fixes for the 4 observed SO-ARM101 divergence classes:
//    - Group 1: write_enable (Feetech 620–680ms qualification enable with exact 750ms window + format)
//    - Group 2a: enable_start FaultLatched cascade from Group 1
//    - Group 2b: enable_start DisableInProgress (Feetech causal poll_issued + post-output disable dispatch)
//    - Group 3: stop while SafetyState::Moving right after authorized_stop() (bounded off-thread settle)
//    - Group 4: stop_lease_loss intent=Off after Feetech post-output disable
// 2. Synthetic SO-ARM101 multi-cycle scenario + per-kind coverage table (0 unexplained,
//    write_motion / write_hold / serial_timeout / causal_sample all checked & Agrees).
// 3. Negative parity checks proving new PR3 checks fire on real violations.
// 4. PR3 reducer model extensions (BootSync, RestEnvelopeUpdate, partial-disable holds,
//    AxisFenceUpdate, ProcessExitDeferred) and Gaps #4, #5, #6.
// 5. Gap #1: ZeroOffsetDriver 4-driver non-zero-offset shadow parity (Damiao J7 + Feetech + FS + RS).
// Included from `tests/safety/torque_shadow.rs`.

fn build_feetech_6dof_config(shadow_enabled: bool) -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.profile_id = Some("so101_pr3".into());
    cfg.dof = 6;
    cfg.joint_names = (1..=6).map(|i| format!("j{i}")).collect();
    cfg.torque_shadow_enabled = shadow_enabled;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 6]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    cfg.rest_pose_tolerance_rad = 0.05;
    cfg
}

/// Groups 1 & 2a reproduction: Feetech RT qualification enable takes 620–680 ms on SO-ARM101
/// under the exact live 750 ms qualification enable deadline (non-qualification stays at 500 ms).
/// With `enable_deadline_at = Some(now + 750ms)`, 620 ms and 680 ms enables succeed cleanly with 0
/// divergences, while a > 750 ms stall expires to FailedHold and reports `kind=Enable` (never `None`).
#[test]
fn pr3_repro_group1_and_2a_feetech_620ms_qualification_enable_no_false_expiry() {
    use armd::torque::pr3_model::FEETECH_QUALIFICATION_ENABLE_DEADLINE_US;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use armd::torque::{DEFAULT_ENABLE_DEADLINE_US, MAX_CHANNELS};

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    assert_eq!(
        rt.state().unwrap().config.groups[0].enable_deadline_us,
        DEFAULT_ENABLE_DEADLINE_US
    );

    let full_mask = ChannelMask::from_count(6);
    let mut outcomes_sent = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    let mut outcomes_deferred = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    for c in 0..6 {
        outcomes_sent[c] = MotorWriteOutcome::Sent;
        outcomes_deferred[c] = MotorWriteOutcome::Deferred;
    }

    let mut rel_seq = 0u64;
    // Two consecutive qualification enable cycles (620 ms and 680 ms under exact 750 ms window).
    for (op_i, duration_ms) in [620u64, 680u64].into_iter().enumerate() {
        let live_op_id = (op_i + 1) as u64;
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id,
            enable_deadline_at: Some(
                clock.now() + Duration::from_micros(FEETECH_QUALIFICATION_ENABLE_DEADLINE_US),
            ),
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        let ticks = duration_ms / 20;
        for _ in 0..ticks {
            clock.advance(Duration::from_millis(20));
            rel_seq += 1;
            rt.enqueue(ShadowInputKind::Release {
                release_seq: rel_seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            });
            let now = clock.now();
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::Enable,
                write_done: now,
                now,
                target_mask: full_mask,
                outcomes: outcomes_deferred,
                ambiguous_gap: false,
            }));
        }
        let done_at = clock.now();
        rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::Enable,
            write_done: done_at,
            now: done_at,
            target_mask: full_mask,
            outcomes: outcomes_sent,
            ambiguous_gap: false,
        }));
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id,
            confirmed_mask: full_mask,
            outcome: HandshakeOutcome::Confirmed,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
    }

    let snap = hub.snapshot();
    assert_eq!(
        snap.unexplained_divergences_total, 0,
        "Feetech 620ms & 680ms enables must have 0 unexplained divergences: {snap:?}"
    );
    assert_eq!(snap.last_state.drive_state, DriveState::OperationEnabled);
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::WriteEnable).status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::EnableStart).status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::HandshakeResult).status,
        EventKindCoverageStatus::Agrees
    );

    // Negative check: enable taking 900 ms (> 750 ms) MUST expire to FailedHold, format `kind=Enable`
    // (never `kind=None`), and flag HandshakeResult::Confirmed mismatch.
    let clock2 = Arc::new(MockClock::new());
    let (mut rt2, hub2) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock2.clone()));
    rt2.enqueue(ShadowInputKind::EnableStart {
        live_op_id: 1,
        enable_deadline_at: Some(
            clock2.now() + Duration::from_micros(FEETECH_QUALIFICATION_ENABLE_DEADLINE_US),
        ),
        live_refusal: None,
        live_intent: TorqueIntent::On,
        live_is_torqued: false,
        live_stopped: true,
    });
    for i in 1..=45u64 {
        clock2.advance(Duration::from_millis(20));
        rt2.enqueue(ShadowInputKind::Release {
            release_seq: i,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
    }
    let late = clock2.now();
    rt2.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
        device: 0,
        kind: WriteKind::Enable,
        write_done: late,
        now: late,
        target_mask: full_mask,
        outcomes: outcomes_sent,
        ambiguous_gap: false,
    }));
    rt2.enqueue(ShadowInputKind::HandshakeResult {
        live_op_id: 1,
        confirmed_mask: full_mask,
        outcome: HandshakeOutcome::Confirmed,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt2.flush_and_drain_sync();
    let snap2 = hub2.snapshot();
    assert!(
        snap2
            .recent_divergences
            .iter()
            .any(|d| d.detail.contains("kind=Enable") && !d.detail.contains("kind=None")),
        "unmatched Enable write must print kind=Enable, not kind=None: {:?}",
        snap2.recent_divergences
    );
    assert!(
        snap2
            .recent_divergences
            .iter()
            .any(|d| d.event_kind == Some(ShadowEventKind::HandshakeResult)),
        "HandshakeResult::Confirmed while stuck in FailedHold must be flagged: {:?}",
        snap2.recent_divergences
    );
}

/// Groups 2b & 4 reproduction: Feetech RT post-output scheduled disable + causal `poll_issued`
/// provenance via `copy_axis_rx_meta` and `copy_disable_dispatches_since`.
/// Verifies zero `DisableInProgress` on immediate re-enable (< 1s) and zero `stop_lease_loss`
/// intent mismatch after Feetech disables in `service_post_output()`.
#[test]
fn pr3_repro_group2b_and_4_feetech_post_output_disable_causal_poll_and_lease_loss() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{DisableKind, RestPoseEnvelope, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct MockFeetechBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
    }
    impl MockFeetechBus {
        fn handle_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for MockFeetechBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool {
            true
        }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> {
            self.handle_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), armd::transport::BoundedIoError> {
            if !check() {
                return Err(armd::transport::BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, armd::transport::BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, armd::transport::BoundedIoError> {
            if !check() {
                return Err(armd::transport::BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, armd::transport::BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(
        MockFeetechBus {
            clock: clock.clone(),
            rx: VecDeque::new(),
        },
        vec![1, 2, 3, 4, 5, 6],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.5);
    env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    // Start in armed + stopped state via BootSync.
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    let mut states = vec![JointState::default(); 6];
    let mut scratch = Vec::with_capacity(6);
    // 4 causal feedback releases (20 ms apart -> K=3 span >= 40 ms, real MockFeetechBus replies).
    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        rt.enqueue(ShadowInputKind::Release {
            release_seq: seq,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 16,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
    }
    assert_eq!(
        drv.rest_pose_gate_status(),
        armd::driver::RestPoseGateStatus::Confirmed,
        "Feetech 6-DOF rest pose gate must confirm after causal MockFeetechBus reads"
    );

    // Request disable -> Feetech RT returns Pending, then dispatches torque-off in service_post_output().
    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 5,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
    drv.tx_ext_mut().unwrap().set_requested_disable_context(Some(
        armd::driver::ext::RequestedDisableContext {
            key: armd::driver::ext::RequestedDisableOpKey {
                owner_generation: 1,
                op_seq: 1,
            },
            attempt_id: 1,
            logical_started_at: started_at,
            attempt_started_at: started_at,
            owner_epoch: 0,
            lease_gen: None,
            stop_gen: Some(0),
            park: None,
        },
    ));
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
    assert!(res.is_ok(), "begin_disable_torque_budgeted failed: {res:?}");
    rt.enqueue(ShadowInputKind::DisableRequest {
        live_op_id: 10,
        explicit_release_authorized: false,
        live_refusal: None,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: true,
    });
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        6,
        started_at,
    );
    let post_res = drv.service_post_output();
    assert!(post_res.is_ok(), "service_post_output failed: {post_res:?}");
    assert_eq!(
        drv.disable_dispatched_mask(),
        0x3f,
        "Feetech service_post_output() must dispatch 6-axis torque-off on wire"
    );
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::Off, false, true);
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    let after_dis = hub.snapshot();
    assert_eq!(
        after_dis.last_state.torque_intent,
        TorqueIntent::Off,
        "post-output disable tap must complete DisableRequested in reducer: {after_dis:?}"
    );
    assert_eq!(after_dis.last_state.drive_state, DriveState::SwitchOnDisabled);

    // Group 4: Stop(LeaseLoss) right after Feetech disable must agree on intent=Off, stopped=true.
    clock.advance(Duration::from_millis(20));
    rt.enqueue(ShadowInputKind::Stop {
        kind: StopKind::LeaseLoss,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: true,
    });
    // Group 2b: Re-enable within 100 ms (< 1 s) must NOT hit DisableInProgress!
    clock.advance(Duration::from_millis(80));
    rt.enqueue(ShadowInputKind::EnableStart {
        live_op_id: 11,
        enable_deadline_at: None,
        live_refusal: None,
        live_intent: TorqueIntent::On,
        live_is_torqued: false,
        live_stopped: true,
    });
    let done_res = Ok(armd::driver::TorqueProgress::Done(
        armd::driver::TorqueOutcome::Confirmed,
    ));
    rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &done_res, 6, clock.now());
    rt.enqueue(ShadowInputKind::HandshakeResult {
        live_op_id: 11,
        confirmed_mask: ChannelMask::from_count(6),
        outcome: HandshakeOutcome::Confirmed,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt.flush_and_drain_sync();

    let final_snap = hub.snapshot();
    assert_eq!(
        final_snap.unexplained_divergences_total, 0,
        "Feetech post-output disable + lease_loss + fast re-enable must have 0 divergences: {final_snap:?}"
    );
    assert_eq!(
        final_snap
            .comparisons_by_kind
            .get(ShadowEventKind::WriteDisableRequested)
            .status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        final_snap
            .comparisons_by_kind
            .get(ShadowEventKind::StopLeaseLoss)
            .status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        final_snap
            .comparisons_by_kind
            .get(ShadowEventKind::EnableStart)
            .status,
        EventKindCoverageStatus::Agrees
    );
}

/// Group 3 reproduction: user `Stop` (and `LeaseLoss`) while `SafetyState::Moving` immediately
/// after `stop_motion()` cancels active trajectory/servo before the next control tick transitions
/// `SafetyState::Moving -> Armed`.
#[test]
fn pr3_repro_group3_stop_and_lease_loss_while_safety_state_moving() {
    use armd::rt_core::ops::VirtualClock;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind, ShadowStopCause};

    let mut cfg = build_dm_config(true);
    cfg.damiao_gripper = None;
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let drv = build_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.test_set_torque_shadow_owner(ShadowOwner::Executor);

    let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BootId(303),
        Capacities {
            commands: 8,
            plans: 1,
            replies: 32,
        },
        VirtualClock::starting_at(clock.now()),
    );

    // Arm the robot cleanly.
    let auth = Authority {
        lease_generation: 0,
        epoch: fx.core.safety.epoch_id(),
        stop_generation: fx.core.current_stop_gen(),
        config_revision: 0,
        parent_generation: 0,
    };
    broker
        .submit(
            ClientId(1),
            1,
            auth,
            clock.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
    for _ in 0..16 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        if fx.core.is_torqued {
            break;
        }
    }
    assert!(fx.core.is_torqued);

    // Put safety state into Moving, invoke user stop, then let real control ticks transition
    // `SafetyState::Moving -> Armed` naturally (deferred stop parity settles within bound).
    fx.core.safety.mark_motion_started().expect("enter Moving");
    assert_eq!(*fx.core.safety.state(), SafetyState::Moving);

    fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, 1);
    for _ in 0..2 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
    }
    assert_ne!(*fx.core.safety.state(), SafetyState::Moving);
    fx.core.test_flush_and_drain_torque_shadow();

    // Also test LeaseLoss while SafetyState::Moving settling naturally on subsequent ticks.
    fx.core.safety.mark_motion_started().expect("re-enter Moving");
    assert_eq!(*fx.core.safety.state(), SafetyState::Moving);
    fx.core.test_fence_displaced_lease_generation(2, true);
    for _ in 0..2 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
    }
    assert_ne!(*fx.core.safety.state(), SafetyState::Moving);
    fx.core.test_flush_and_drain_torque_shadow();

    let diag = fx.core.torque_shadow_diagnostics();
    assert_eq!(
        diag.unexplained_divergences_total, 0,
        "Stop and LeaseLoss settling out of SafetyState::Moving within bound must agree: {diag:?}"
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Stop).status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::StopLeaseLoss).status,
        EventKindCoverageStatus::Agrees
    );
}

/// Synthetic multi-cycle SO-ARM101 scenario constructed to exercise the event-kind coverage table:
/// 7 qualification enables (620–680 ms under the 750 ms window), jog motion writes, hold writes,
/// 3 user stops, 7 Feetech post-output disables, 4 lease-loss stops, 33 serial timeouts, and
/// causal samples. Asserts 0 unexplained divergences and all PR3-checked event kinds report `Agrees`.
#[test]
fn pr3_so_arm101_synthetic_scenario_and_coverage_table() {
    use armd::torque::pr3_model::FEETECH_QUALIFICATION_ENABLE_DEADLINE_US;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use armd::torque::MAX_CHANNELS;

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);

    let full_mask = ChannelMask::from_count(6);
    let mut sent = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    let mut deferred = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    for c in 0..6 {
        sent[c] = MotorWriteOutcome::Sent;
        deferred[c] = MotorWriteOutcome::Deferred;
    }

    let mut sample_id = 1u64;
    let mut rel_seq = 0u64;
    let push_causal_tick = |rt: &mut ShadowRuntime,
                            rel_seq: &mut u64,
                            sample_id: &mut u64,
                            intent: TorqueIntent,
                            torqued: bool,
                            stopped: bool| {
        let now = clock.now();
        *rel_seq += 1;
        rt.enqueue(ShadowInputKind::Release {
            release_seq: *rel_seq,
            live_intent: intent,
            live_is_torqued: torqued,
            live_stopped: stopped,
        });
        for ch in 0..6u8 {
            *sample_id += 1;
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                channel: ch,
                sample_id: *sample_id,
                stamp: RxStampKind::Valid {
                    rx_at: now,
                    drift_ns: 0,
                    live_post_settle: true,
                },
                decode_now: now,
                position_rad: 0.0,
                velocity_rad_s: Some(0.0),
                temperature_c: Some(32.0),
                reported_enabled: Some(torqued),
                correlated_after_write_done: Some(now),
                poll_issued: Some(now),
                provenance: EvidenceProvenance::HardwareCausal,
            }));
        }
    };

    // Synthetic 7-cycle SO-ARM101 workload: 620..680 ms qualification enables,
    // 3 user stops, 4 lease-loss stops, and 33 serial timeouts.
    let enable_durations_ms = [620u64, 622, 620, 620, 680, 620, 620];
    let stops_in_cycle = [0usize, 2, 1, 0, 0, 0, 0];
    let lease_loss_after_disable = [true, true, false, false, false, false, true];
    let mut serial_timeouts_left = 33usize;
    let mut op_id = 1u64;

    // Initial lease-loss while disarmed.
    rt.enqueue(ShadowInputKind::Stop {
        kind: StopKind::LeaseLoss,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: true,
    });

    for cycle in 0..7 {
        op_id += 1;
        let en_op = op_id;
        // 1. EnableStart + qualification ticks (620..680 ms under 750 ms window) + WriteResult(Enable, Sent) + Confirmed.
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: en_op,
            enable_deadline_at: Some(
                clock.now() + Duration::from_micros(FEETECH_QUALIFICATION_ENABLE_DEADLINE_US),
            ),
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        let ticks = enable_durations_ms[cycle] / 20;
        for _ in 0..ticks {
            clock.advance(Duration::from_millis(20));
            push_causal_tick(&mut rt, &mut rel_seq, &mut sample_id, TorqueIntent::On, false, true);
            let now = clock.now();
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::Enable,
                write_done: now,
                now,
                target_mask: full_mask,
                outcomes: deferred,
                ambiguous_gap: false,
            }));
        }
        let done_at = clock.now();
        rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::Enable,
            write_done: done_at,
            now: done_at,
            target_mask: full_mask,
            outcomes: sent,
            ambiguous_gap: false,
        }));
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id: en_op,
            confirmed_mask: full_mask,
            outcome: HandshakeOutcome::Confirmed,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });

        // 2. Active jog motion writes + intermittent user stops + resumed motion.
        for step_i in 0..8 {
            clock.advance(Duration::from_millis(20));
            push_causal_tick(&mut rt, &mut rel_seq, &mut sample_id, TorqueIntent::On, true, false);
            let now = clock.now();
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::Motion,
                write_done: now,
                now,
                target_mask: full_mask,
                outcomes: sent,
                ambiguous_gap: false,
            }));
            if step_i < stops_in_cycle[cycle] {
                rt.enqueue(ShadowInputKind::Stop {
                    kind: StopKind::Stop,
                    live_intent: TorqueIntent::On,
                    live_is_torqued: true,
                    live_stopped: true,
                });
            }
        }

        // Inject serial timeouts (33 total across the 7 cycles) followed by silence recovery.
        let batch_to = if cycle == 6 {
            serial_timeouts_left
        } else {
            serial_timeouts_left.min(5)
        };
        for _ in 0..batch_to {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            rel_seq += 1;
            rt.enqueue(ShadowInputKind::Release {
                release_seq: rel_seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            });
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now,
            }));
            serial_timeouts_left -= 1;
        }
        clock.advance(Duration::from_millis(120));

        // 3. Stopped holds + K=3 causal rest samples.
        for _ in 0..4 {
            clock.advance(Duration::from_millis(20));
            push_causal_tick(&mut rt, &mut rel_seq, &mut sample_id, TorqueIntent::On, true, true);
            let now = clock.now();
            rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::Hold,
                write_done: now,
                now,
                target_mask: full_mask,
                outcomes: sent,
                ambiguous_gap: false,
            }));
        }

        // 4. DisableRequest + Feetech post-output TransitionWake + WriteResult(DisableRequested, Sent).
        clock.advance(Duration::from_millis(20));
        let dis_at = clock.now();
        rel_seq += 1;
        op_id += 1;
        rt.enqueue(ShadowInputKind::Release {
            release_seq: rel_seq,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.enqueue(ShadowInputKind::DisableRequest {
            live_op_id: op_id,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        });
        rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::DisableRequested,
            write_done: dis_at,
            now: dis_at,
            target_mask: full_mask,
            outcomes: deferred,
            ambiguous_gap: false,
        }));
        rt.enqueue(ShadowInputKind::TransitionWake {
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        });
        rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::DisableRequested,
            write_done: dis_at,
            now: dis_at,
            target_mask: full_mask,
            outcomes: sent,
            ambiguous_gap: false,
        }));

        if lease_loss_after_disable[cycle] {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Stop {
                kind: StopKind::LeaseLoss,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            });
        }

        // Fast re-enable gap (< 1s) in cycles 3..6.
        clock.advance(Duration::from_millis(200));
        rt.flush_and_drain_sync();
    }

    let snap = hub.snapshot();
    assert_eq!(
        snap.unexplained_divergences_total, 0,
        "SO-ARM101 synthetic scenario must have 0 unexplained divergences: {snap:?}"
    );
    assert_eq!(snap.taxonomy.invariant_violation, 0);
    assert!(!snap.ring.interval_unverifiable);

    let must_agree = [
        ShadowEventKind::CausalSample,
        ShadowEventKind::WriteHold,
        ShadowEventKind::WriteMotion,
        ShadowEventKind::WriteEnable,
        ShadowEventKind::WriteDisableRequested,
        ShadowEventKind::HandshakeResult,
        ShadowEventKind::EnableStart,
        ShadowEventKind::Stop,
        ShadowEventKind::StopLeaseLoss,
        ShadowEventKind::SerialTimeout,
    ];
    for kind in must_agree {
        let row = snap.comparisons_by_kind.get(kind);
        assert!(
            row.comparisons >= 1
                && row.unexplained == 0
                && row.status == EventKindCoverageStatus::Agrees,
            "SO-ARM101 synthetic scenario expected Agrees for {kind:?}, got {row:?}"
        );
    }
    let disable_req_row = snap.comparisons_by_kind.get(ShadowEventKind::DisableRequest);
    assert!(
        disable_req_row.events >= 1
            && disable_req_row.comparisons == 0
            && disable_req_row.coverage_gaps >= 1
            && disable_req_row.unexplained == 0
            && disable_req_row.status == EventKindCoverageStatus::ObservedUnchecked,
        "Feetech internal dispatch gate must report ObservedUnchecked/coverage gap for DisableRequest, got {disable_req_row:?}"
    );

    if let Ok(path) = std::env::var("ARMD_DUMP_SO_SCENARIO_JSON") {
        let payload = serde_json::json!({
            "scenario_id": "so101-synthetic-7cycle",
            "torque_shadow": &snap,
        });
        std::fs::write(path, serde_json::to_string_pretty(&payload).unwrap()).unwrap();
    }
}

/// Negative parity checks: prove PR3 parity checks for `write_motion`, `write_hold`,
/// `serial_timeout`, and `causal_sample` actively detect real live-vs-reducer violations.
#[test]
fn pr3_parity_negative_checks_write_motion_hold_serial_timeout_causal_sample() {
    use armd::torque::shadow::{
        EventKindCoverageStatus, ShadowEventKind, ShadowFaultInjection,
    };
    use armd::torque::{RestEnvelopeVerdict, MAX_CHANNELS};

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    let full_mask = ChannelMask::from_count(6);
    let mut sent = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    for c in 0..6 {
        sent[c] = MotorWriteOutcome::Sent;
    }

    // 1. Live write_motion while SwitchOnDisabled (disarmed) MUST diverge!
    let t0 = clock.now();
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
        device: 0,
        kind: WriteKind::Motion,
        write_done: t0,
        now: t0,
        target_mask: full_mask,
        outcomes: sent,
        ambiguous_gap: false,
    }));
    // 2. Live write_hold while intent == Off (no partial disable) MUST diverge!
    clock.advance(Duration::from_millis(20));
    let t1 = clock.now();
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
        device: 0,
        kind: WriteKind::Hold,
        write_done: t1,
        now: t1,
        target_mask: full_mask,
        outcomes: sent,
        ambiguous_gap: false,
    }));
    // 3. Invalid Future CausalSample accepted by live MUST diverge with CausalTimingOrder!
    clock.advance(Duration::from_millis(20));
    let t2 = clock.now();
    rt.set_injected_fault(ShadowFaultInjection::InjectLiveAcceptedInvalidSample);
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
        channel: 0,
        sample_id: 1,
        stamp: RxStampKind::Future,
        decode_now: t2,
        position_rad: 0.0,
        velocity_rad_s: Some(0.0),
        temperature_c: Some(30.0),
        reported_enabled: None,
        correlated_after_write_done: None,
        poll_issued: None,
        provenance: EvidenceProvenance::HardwareCausal,
    }));
    rt.flush_and_drain_sync();
    // 4. SerialTimeout with wrong live quarantine duration (10 ms < 100 ms required) MUST diverge!
    clock.advance(Duration::from_millis(5));
    let t3 = clock.now();
    rt.set_injected_fault(ShadowFaultInjection::InjectWrongLiveQuarantineUs(10_000));
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
        device: 0,
        now: t3,
    }));
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::WriteMotion).unexplained,
        1,
        "write_motion while disarmed must diverge: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::WriteHold).unexplained,
        1,
        "write_hold while disarmed must diverge: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::CausalSample).unexplained,
        1,
        "live accepting an invalid Future CausalSample must diverge: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::CausalSample).status,
        EventKindCoverageStatus::Diverged
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::SerialTimeout).unexplained,
        1,
        "live applying wrong SerialTimeout quarantine duration must diverge: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::SerialTimeout).status,
        EventKindCoverageStatus::Diverged
    );
    assert!(snap.recent_divergences.iter().any(|d| {
        d.event_kind == Some(ShadowEventKind::CausalSample)
            && d.category == DivergenceCategory::CausalTimingOrder
    }));
    assert!(snap.recent_divergences.iter().any(|d| {
        d.event_kind == Some(ShadowEventKind::SerialTimeout)
            && d.category == DivergenceCategory::CausalTimingOrder
    }));
    assert!(snap.recent_divergences.iter().any(|d| {
        d.event_kind == Some(ShadowEventKind::WriteMotion)
            && d.category == DivergenceCategory::AuthorityRecipientMismatch
    }));
    assert!(snap.recent_divergences.iter().any(|d| {
        d.event_kind == Some(ShadowEventKind::WriteHold)
            && d.category == DivergenceCategory::AuthorityRecipientMismatch
    }));

    // 4. RestEnvelopeUpdate(NotAtRest) during AwaitRestGate refuses TorqueOffWouldDrop.
    let clock2 = Arc::new(MockClock::new());
    let (mut rt2, hub2) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock2.clone()));
    rt2.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock2.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );
    rt2.enqueue(ShadowInputKind::DisableRequest {
        live_op_id: 1,
        explicit_release_authorized: false,
        live_refusal: None,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt2.enqueue(ShadowInputKind::RestEnvelopeUpdate {
        verdict: RestEnvelopeVerdict::NotAtRest,
    });
    rt2.flush_and_drain_sync();
    assert!(
        rt2.state().unwrap().groups[0].disable_tx.is_none(),
        "NotAtRest RestEnvelopeUpdate must cancel AwaitRestGate disable_tx"
    );
    let _ = hub2.snapshot();
}

/// Undispatched Feetech tail rest-gate refusal: reducer predicts `TorqueOffWouldDrop` on the
/// out-of-tolerance `CausalSample` and keeps `OperationEnabled` + holds; live completes the tail
/// as a typed per-attempt refusal (0 disable packets, `poll_torque` returns `TorqueOffWouldDrop`,
/// stays Armed/torqued/holding). Live and reducer must agree with 0 unexplained divergences, and
/// a subsequent park after returning to rest must succeed cleanly.
#[test]
fn pr3_feetech_undispatched_tail_rest_gate_refusal_matches_reducer() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{ArmDriverError, DisableKind, RestPoseEnvelope, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering};

    struct ScriptedFeetechBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        axis1_steps: Arc<AtomicU16>,
    }
    impl ScriptedFeetechBus {
        fn steps_for(&self, id: u8) -> u16 {
            if id == 2 {
                self.axis1_steps.load(Ordering::Relaxed)
            } else {
                2048
            }
        }
        fn handle_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&self.steps_for(data[2]).to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&self.steps_for(sid).to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for ScriptedFeetechBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.handle_tx(d); Ok(d.len()) }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { self.handle_tx(d); Ok(()) }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 { return Err(TransportError::WouldBlock); }
            for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        fn supports_bounded_io(&self) -> bool { true }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> {
            self.handle_tx(d); Ok(())
        }
        fn write_bounded_fenced(
            &mut self, d: &[u8], dl: Instant, check: &mut dyn FnMut() -> bool,
        ) -> Result<(), armd::transport::BoundedIoError> {
            if !check() { return Err(armd::transport::BoundedIoError::Fenced); }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, armd::transport::BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self, b: &mut [u8], dl: Instant, check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, armd::transport::BoundedIoError> {
            if !check() { return Err(armd::transport::BoundedIoError::Fenced); }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, armd::transport::BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> { self.rx.clear(); Ok(()) }
        fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
    }

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let axis1_steps = Arc::new(AtomicU16::new(2048));
    let mut drv = FeetechArmDriver::new(
        ScriptedFeetechBus { clock: clock.clone(), rx: VecDeque::new(), axis1_steps: axis1_steps.clone() },
        vec![1, 2, 3, 4, 5, 6],
    ).with_tx_echo(Some(false)).with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) { *slot = i; }
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)), has_resting_pose: true,
        arm_joints, arm_joints_len: 6, rest_positions: [0.0; MAX_DOF], rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true; env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]); env.arm_joints_len = 6;
    env.rest_positions.fill(0.0); env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.5); env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env); drv.set_rt_mode(true); drv.set_shadow_enabled(true);

    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg, VendorKind::Feetech, Some(clock.clone()),
        armd::torque::shadow::LiveBootSync { live_is_torqued: true, live_stopped: true, ..Default::default() },
    );

    let mut states = vec![JointState::default(); 6];
    let mut scratch = Vec::with_capacity(6);
    for seq in 1..=2u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        rt.enqueue(ShadowInputKind::Release { release_seq: seq, live_intent: TorqueIntent::On, live_is_torqued: true, live_stopped: true });
        drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 16 });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
    }

    // Release 3: park disable admitted (Pending, 0 frames sent), then fresh out-of-tolerance reply
    // arrives before tail actuation -> reducer refuses on CausalSample, live refuses in tail and
    // returns Ok(()) with 0 disable packets.
    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 3,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    drv.begin_release(ReleaseIo {
        release_seq: 3,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    let ctx1 = armd::driver::ext::RequestedDisableContext {
        key: armd::driver::ext::RequestedDisableOpKey {
            owner_generation: 1,
            op_seq: 1,
        },
        attempt_id: 1,
        logical_started_at: started_at,
        attempt_started_at: started_at,
        owner_epoch: 0,
        lease_gen: None,
        stop_gen: Some(0),
        park: None,
    };
    drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
    drv.tx_ext_mut()
        .unwrap()
        .set_requested_disable_context(Some(ctx1));
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
    assert!(
        matches!(res, Ok(armd::driver::TorqueProgress::Pending { .. })),
        "expected Pending on AwaitRestGate: {res:?}"
    );
    rt.enqueue(ShadowInputKind::DisableRequest {
        live_op_id: 1,
        explicit_release_authorized: false,
        live_refusal: None,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        6,
        started_at,
    );
    // Out-of-tolerance reply on axis 1 (~0.46 rad > 0.05 rad) will be returned on the fresh
    // background SYNC_READ issued after admission while awaiting K=3 rest confirmation.
    axis1_steps.store(2048 + 300, Ordering::Relaxed);
    let post_res = drv.service_post_output();
    assert!(post_res.is_ok(), "release 3 tail defer must succeed: {post_res:?}");
    assert_eq!(drv.disable_dispatched_mask(), 0, "zero disable packets sent");
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::On, true, true);
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    // Release 4: fresh out-of-tolerance reply arrives -> reducer refuses TorqueOffWouldDrop on
    // CausalSample, live tail sees RefusedNonRest before any disable packet and returns Ok(()).
    clock.advance(Duration::from_millis(20));
    let r4_now = clock.now();
    let r4_cutoff = r4_now + Duration::from_millis(12);
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 4,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    drv.begin_release(ReleaseIo {
        release_seq: 4,
        tx_cutoff: r4_cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    drv.tx_ext_mut()
        .unwrap()
        .set_requested_disable_context(Some(ctx1));
    let _ = drv.read_joint_states_budgeted(&mut states, r4_cutoff, 64);
    let _ = drv.read_cached_joint_states_into(&mut states);
    rt.tap_driver_read_post_call(&mut drv, &states, 6);
    let post_res = drv.service_post_output();
    assert!(
        post_res.is_ok(),
        "undispatched tail rest-gate refusal must return Ok(()), got {post_res:?}"
    );
    assert_eq!(drv.disable_dispatched_mask(), 0, "zero disable packets sent");
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::On, true, true);
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    // Release 5: authority-validated poll surfaces TorqueOffWouldDrop; live stays Armed + holding.
    clock.advance(Duration::from_millis(20));
    let r5_now = clock.now();
    let r5_cutoff = r5_now + Duration::from_millis(12);
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 5,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: r5_cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    drv.tx_ext_mut()
        .unwrap()
        .set_requested_disable_context(Some(ctx1));
    let poll_res = drv.poll_torque_budgeted(r5_cutoff, 64);
    assert!(
        matches!(poll_res, Err(ArmDriverError::TorqueOffWouldDrop)),
        "poll must return TorqueOffWouldDrop: {poll_res:?}"
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        0,
        &poll_res,
        6,
        r5_now,
    );
    rt.enqueue(ShadowInputKind::LiveHoldCheckpoint {
        hold_mask: ChannelMask::from_count(6),
        stale_held_mask: ChannelMask::EMPTY,
        contended: false,
        escalated: false,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    assert_eq!(
        snap.unexplained_divergences_total, 0,
        "undispatched rest-gate refusal must agree between live and reducer: {snap:?}"
    );
    assert_eq!(snap.last_state.torque_intent, TorqueIntent::On);
    assert_eq!(
        snap.comparisons_by_kind.get(ShadowEventKind::CausalSample).status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        snap.comparisons_by_kind
            .get(ShadowEventKind::LiveHoldCheckpoint)
            .status,
        EventKindCoverageStatus::Agrees
    );
    assert_eq!(
        snap.comparisons_by_kind
            .get(ShadowEventKind::WriteDisableRequested)
            .status,
        EventKindCoverageStatus::Agrees
    );

    // Negative check: if live drops holds after the refusal (pre-fix SafeHold symptom),
    // LiveHoldCheckpoint MUST still catch the hold-mask mismatch as ExtraAction!
    clock.advance(Duration::from_millis(20));
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 6,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt.enqueue(ShadowInputKind::LiveHoldCheckpoint {
        hold_mask: ChannelMask::EMPTY,
        stale_held_mask: ChannelMask::EMPTY,
        contended: false,
        escalated: false,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt.flush_and_drain_sync();
    let neg_snap = hub.snapshot();
    assert_eq!(
        neg_snap.taxonomy.extra_action, 1,
        "dropped live hold after rest-gate refusal must flag ExtraAction: {neg_snap:?}"
    );

    // Negative check 2: (a) wrong live refusal reason (DisableRequestExpired) after causal veto
    // MUST immediately flag OutcomeRefusalMismatch; (b) missing refusal past the 1 s deadline MUST
    // flag OutcomeRefusalMismatch; (c) unexpected sent disable frame MUST flag MissingAction.
    clock.advance(Duration::from_millis(20));
    rt.enqueue(ShadowInputKind::DisableRequest {
        live_op_id: 2, explicit_release_authorized: false, live_refusal: None,
        live_intent: TorqueIntent::On, live_is_torqued: true, live_stopped: true,
    });
    let t_veto = clock.now();
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
        channel: 1, sample_id: 900,
        stamp: RxStampKind::Valid { rx_at: t_veto, drift_ns: 0, live_post_settle: true },
        decode_now: t_veto, position_rad: 0.46, velocity_rad_s: Some(0.0), temperature_c: Some(30.0),
        reported_enabled: Some(true), correlated_after_write_done: Some(t_veto),
        poll_issued: Some(t_veto), provenance: EvidenceProvenance::HardwareCausal,
    }));
    // (a) Live surfaces DisableRequestExpired (mapped to Other, NOT TorqueOffWouldDrop) -> mismatch!
    let exp_err: Result<armd::driver::TorqueProgress, ArmDriverError> = Err(ArmDriverError::DisableRequestExpired);
    rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, 0, &exp_err, 6, t_veto);
    rt.flush_and_drain_sync();
    assert_eq!(hub.snapshot().taxonomy.outcome_refusal_mismatch, 1, "wrong refusal reason must flag OutcomeRefusalMismatch");

    // (b) Delayed poll past 1 s request deadline with no live refusal -> mismatch; (c) sent frame -> MissingAction.
    clock.advance(Duration::from_millis(20));
    rt.enqueue(ShadowInputKind::DisableRequest {
        live_op_id: 3, explicit_release_authorized: false, live_refusal: None,
        live_intent: TorqueIntent::On, live_is_torqued: true, live_stopped: true,
    });
    let t_veto2 = clock.now();
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
        channel: 1, sample_id: 901,
        stamp: RxStampKind::Valid { rx_at: t_veto2, drift_ns: 0, live_post_settle: true },
        decode_now: t_veto2, position_rad: 0.46, velocity_rad_s: Some(0.0), temperature_c: Some(30.0),
        reported_enabled: Some(true), correlated_after_write_done: Some(t_veto2),
        poll_issued: Some(t_veto2), provenance: EvidenceProvenance::HardwareCausal,
    }));
    // Contended/deferred for 4 releases (< 1 s) must NOT falsely expire yet:
    for seq in 7..=10u64 {
        clock.advance(Duration::from_millis(20));
        rt.enqueue(ShadowInputKind::Release {
            release_seq: seq, live_intent: TorqueIntent::On, live_is_torqued: true, live_stopped: true,
        });
    }
    rt.flush_and_drain_sync();
    assert_eq!(hub.snapshot().taxonomy.outcome_refusal_mismatch, 1, "delayed valid poll within 1 s must not falsely expire");
    // Past 1 s deadline -> expires as OutcomeRefusalMismatch!
    clock.advance(Duration::from_millis(1000));
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 11, live_intent: TorqueIntent::On, live_is_torqued: true, live_stopped: true,
    });
    let mut sent = [MotorWriteOutcome::NotTargeted; armd::torque::MAX_CHANNELS];
    for s in sent.iter_mut().take(6) { *s = MotorWriteOutcome::Sent; }
    let t_bad = clock.now();
    rt.enqueue(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
        device: 0, kind: WriteKind::DisableRequested, write_done: t_bad, now: t_bad,
        target_mask: ChannelMask::from_count(6), outcomes: sent, ambiguous_gap: false,
    }));
    rt.flush_and_drain_sync();
    let neg2 = hub.snapshot();
    assert_eq!(neg2.taxonomy.outcome_refusal_mismatch, 2, "missing live refusal past 1 s deadline must flag OutcomeRefusalMismatch: {neg2:?}");
    assert_eq!(neg2.taxonomy.missing_action, 1, "unexpected sent disable frame after veto must flag MissingAction: {neg2:?}");
}
