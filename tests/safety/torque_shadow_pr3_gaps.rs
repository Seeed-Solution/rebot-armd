// TQ-PR3 model extensions (BootSync, RestEnvelopeUpdate, partial-disable holds, AxisFenceUpdate,
// ProcessExitDeferred) and PR3 gaps #1, #4, #5, #6 tests.
// Included from `tests/safety/torque_shadow.rs`.

/// PR3 model extensions (BootSync, RestEnvelopeUpdate, partial-disable holds, AxisFenceUpdate,
/// ProcessExitDeferred) + Gaps #4 (RobStride RT Future/OffsetDrifted rejects),
/// #5 (per-axis enable progress + refusal attribution), and #6 (off-thread retired tail drain).
#[test]
fn pr3_model_extensions_and_gaps_4_5_6() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{ArmDriverError, TorqueOutcome, TorqueProgress};
    use armd::model::JointState;
    use armd::protocol::robstride as rs_wire;
    use armd::torque::invariants::check_invariants;
    use armd::torque::pr3_model::{
        predict_group_hold_mask_with_partial_disable, BootSyncParams, RestEnvelopeVerdict,
    };
    use armd::torque::reducer::step;
    use armd::torque::{CausalSample, Event, TorqueState, WriteResult, MAX_CHANNELS};

    let make_sample = |ch: u8, now: u64| CausalSample {
        channel: ch,
        sample_id: now + u64::from(ch),
        rx_timestamp_us: now,
        now_us: now,
        clock_offset_drift_us: 0,
        position_rad: 0.0,
        velocity_rad_s: Some(0.0),
        temperature_c: Some(30.0),
        reported_enabled: Some(true),
        correlated_after_write_done_us: Some(now),
        poll_issued_us: Some(now),
        release_evidence: None,
        is_handshake_ack_only: false,
    };

    // --- 1. Pure reducer model checks (BootSync, AxisFenceUpdate, ProcessExitDeferred, partial holds) ---
    let mut cfg = TorqueConfig::rebot_dm_default();
    cfg.channel_count = 2;
    cfg.recipient_count = 2;
    cfg.groups[0].channels = ChannelMask::from_count(2);
    cfg.groups[0].recipients = ChannelMask::from_count(2);
    cfg.groups[0].disable_repeats = 1;
    cfg.channels[0].vendor = VendorKind::Feetech;
    cfg.channels[1].vendor = VendorKind::Feetech;
    for ch in 0..2 {
        cfg.channels[ch].damiao_timeout_reg = None;
        cfg.channels[ch].rest_position_rad = 0.0;
        cfg.channels[ch].rest_tolerance_rad = 0.05;
        cfg.recipients[ch].channels = ChannelMask::bit(ch as u8);
    }
    let mut st = TorqueState::new(cfg).expect("valid config");

    // BootSync -> Armed + Stopped -> QuickStopActive, invariant-clean.
    let prev = st;
    let ev = Event::BootSync {
        sync: BootSyncParams {
            group: 0,
            live_is_torqued: true,
            live_stopped: true,
            estop_latched: false,
            has_fault: false,
            failed_hold: false,
        },
        now_us: 1000,
    };
    let act = step(&mut st, ev);
    check_invariants(&st, &prev, &ev, &act).expect("BootSync invariants");
    assert_eq!(st.groups[0].drive_state, DriveState::QuickStopActive);

    // AxisFenceUpdate blocks EnableStart with FaultLatched and unblocks when cleared.
    let prev = st;
    let ev_fence = Event::AxisFenceUpdate {
        device: 0,
        inhibit_mask: ChannelMask::bit(0),
        isolated_mask: ChannelMask::EMPTY,
        now_us: 2000,
    };
    let act = step(&mut st, ev_fence);
    check_invariants(&st, &prev, &ev_fence, &act).expect("AxisFenceUpdate invariants");
    let act_en = step(&mut st, Event::EnableStart { group: 0, now_us: 3000, enable_deadline_us: None });
    assert_eq!(act_en.refusals[0].map(|r| r.code), Some(RefusalCode::FaultLatched));
    let _ = step(
        &mut st,
        Event::AxisFenceUpdate {
            device: 0,
            inhibit_mask: ChannelMask::EMPTY,
            isolated_mask: ChannelMask::EMPTY,
            now_us: 4000,
        },
    );

    // ProcessExitDeferred: stays armed until K=3 causal rest samples satisfy proof, then emits Protective.
    let _ = step(
        &mut st,
        Event::ProcessExitDeferred {
            group: 0,
            deadline_us: 500_000,
            now_us: 10_000,
        },
    );
    assert!(st.groups[0].process_exit_deferred);
    let mut fired_protective = false;
    for k in 0..3u64 {
        let now = 20_000 + k * 20_000;
        let _ = step(&mut st, Event::Release { now_us: now });
        for ch in 0..2u8 {
            let a = step(&mut st, Event::CausalSample(make_sample(ch, now)));
            if a.disables[0].is_some_and(|d| d.kind == armd::torque::DisableKind::Protective) {
                fired_protective = true;
            }
        }
        let a_rel = step(&mut st, Event::Release { now_us: now + 1_000 });
        if a_rel.disables[0].is_some_and(|d| d.kind == armd::torque::DisableKind::Protective) {
            fired_protective = true;
        }
    }
    assert!(
        fired_protective,
        "ProcessExitDeferred must release protective disable once K=3 rest proof holds"
    );

    // Partial-disable holds in reducer (`predict_group_hold_mask_with_partial_disable`):
    let mut st2 = TorqueState::new(cfg).expect("valid config");
    let _ = step(
        &mut st2,
        Event::BootSync {
            sync: BootSyncParams {
                group: 0,
                live_is_torqued: true,
                live_stopped: true,
                ..Default::default()
            },
            now_us: 10_000,
        },
    );
    for k in 0..3u64 {
        let now = 20_000 + k * 20_000;
        let _ = step(&mut st2, Event::Release { now_us: now });
        for ch in 0..2u8 {
            let _ = step(&mut st2, Event::CausalSample(make_sample(ch, now)));
        }
    }
    let a_req = step(
        &mut st2,
        Event::DisableRequest {
            group: 0,
            now_us: 70_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    let dis = a_req.disables[0].expect("rest gate satisfied -> disable authorized");
    let mut partial = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    partial[0] = MotorWriteOutcome::Sent;
    partial[1] = MotorWriteOutcome::Deferred;
    let _ = step(
        &mut st2,
        Event::WriteResult(WriteResult {
            device: 0,
            group: 0,
            kind: WriteKind::DisableRequested,
            dispatch_id: dis.dispatch_id,
            generation: dis.generation,
            target_mask: ChannelMask::from_count(2),
            outcomes: partial,
            write_done_us: 71_000,
            now_us: 71_000,
        }),
    );
    // Axis 0 is off, axis 1 still needs a hold -> partial-disable hold mask must be {1} (0x2)!
    let hold_mask = predict_group_hold_mask_with_partial_disable(&st2, 0, 72_000);
    assert_eq!(hold_mask, ChannelMask::bit(1));

    // RestEnvelopeUpdate(NotAtRest) revokes AuthorizedForRelease cleanly.
    let mut st3 = TorqueState::new(cfg).expect("valid config");
    let _ = step(
        &mut st3,
        Event::BootSync {
            sync: BootSyncParams {
                group: 0,
                live_is_torqued: true,
                live_stopped: true,
                ..Default::default()
            },
            now_us: 10_000,
        },
    );
    let _ = step(
        &mut st3,
        Event::RestEnvelopeUpdate {
            group: 0,
            verdict: RestEnvelopeVerdict::NotAtRest,
            now_us: 15_000,
        },
    );
    for k in 0..3u64 {
        let now = 20_000 + k * 20_000;
        for ch in 0..2u8 {
            let _ = step(&mut st3, Event::CausalSample(make_sample(ch, now)));
        }
    }
    let a_blk = step(
        &mut st3,
        Event::DisableRequest {
            group: 0,
            now_us: 70_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    assert!(
        a_blk.disables[0].is_none(),
        "RestEnvelopeVerdict::NotAtRest must block disable authorization"
    );

    // --- 2. Gap #4: RobStride RT Future RX reject surfaces via copy_rx_rejects_since ---
    {
        struct FutureRsCan {
            clock: Arc<MockClock>,
            rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
        }
        impl CanTransport for FutureRsCan {
            fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.receive_with_rx_time().map(|(f, _)| f)
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx.pop_front().ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
            fn supports_nonblocking_rt(&self) -> bool {
                true
            }
            fn supports_bounded_flush(&self) -> bool {
                true
            }
            fn flush_is_noop(&self) -> bool {
                true
            }
        }
        let clock = Arc::new(MockClock::new());
        let now = clock.now();
        let future_ts = now + Duration::from_secs(2);
        let fb = CanFrame::new_extended(
            rs_wire::build_feedback_extended_id(0, 1, 0xFD),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap();
        let mut drv = RobStrideArmDriver::new(
            FutureRsCan {
                clock: clock.clone(),
                rx: VecDeque::from([(fb, Some(CanRxTime::Monotonic(future_ts)))]),
            },
            vec![1],
        );
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: now + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let mut states = vec![JointState::default(); 1];
        let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
        let mut sbuf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let staged = drv.drain_shadow_observations(&mut sbuf).copied;
        assert_eq!(staged, 0, "RobStride RT Future reject must do 0 in-driver staging");

        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        tap.tap_read_post_call(&drv, &states, 1);
        let mut drained = Vec::new();
        let _ = tap.sort_and_drain(|ts, k| drained.push((ts, k)));
        assert!(
            drained.iter().any(|(_, k)| matches!(
                k,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: 0,
                    stamp: RxStampKind::Future,
                    ..
                })
            )),
            "RobStride RT Future reject must surface via copy_rx_rejects_since: {drained:?}"
        );
        let _ = drv.end_release();
    }

    // --- 3. Gap #5: Per-axis enable progress & first-unsent-axis refusal attribution ---
    {
        struct DummySer(Arc<MockClock>);
        impl Transport for DummySer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
                Ok(d.len())
            }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
                Ok(())
            }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.0.clone() as Arc<dyn DriverClock>)
            }
        }
        let clock = Arc::new(MockClock::new());
        let fdrv = FeetechArmDriver::new(DummySer(clock.clone()), vec![1, 2, 3]);
        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        let err_res: Result<TorqueProgress, ArmDriverError> = Err(ArmDriverError::LeaseFenced);
        tap.tap_torque_progress_post_call(&fdrv, WriteKind::Enable, 0, &err_res, 3, clock.now());
        let mut drained = Vec::new();
        let _ = tap.sort_and_drain(|_, k| drained.push(k));
        assert!(matches!(
            drained.first(),
            Some(ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            })) if *target_mask == ChannelMask::from_count(3)
                && outcomes[0] == MotorWriteOutcome::RejectedStale
        ));
        // PR4a Major 3: terminal `Done` with `enable_dispatched_mask() == 0` must NOT fabricate
        // `Sent` records; only axes actually dispatched on wire produce `Sent`.
        let done_res: Result<TorqueProgress, ArmDriverError> =
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        tap.tap_torque_progress_post_call(&fdrv, WriteKind::Enable, 0, &done_res, 3, clock.now());
        drained.clear();
        let _ = tap.sort_and_drain(|_, k| drained.push(k));
        assert!(
            drained.is_empty(),
            "terminal Done with zero dispatched axes must not fabricate Sent: {drained:?}"
        );
    }

    // --- 4. Gap #6: Off-control final shadow tail drain when ShadowRuntime drops ---
    {
        let cfg_ft = build_feetech_6dof_config(true);
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg_ft, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        });
        rt.enqueue(ShadowInputKind::Stop {
            kind: StopKind::LeaseLoss,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        });
        assert_eq!(rt.pending_len(), 2);
        drop(rt);
        hub.drain_now();
        let snap = hub.snapshot();
        assert_eq!(
            snap.events_processed, 2,
            "Gap #6: off-thread ShadowHub must drain retired tail records on ShadowRuntime drop: {snap:?}"
        );
        assert_eq!(snap.unexplained_divergences_total, 0);
    }
}

/// Gap #1: End-to-end `ZeroOffsetDriver` shadow parity across ALL FOUR drivers (Damiao J7 + arm
/// rest gate, Feetech RT, FashionStar RT, RobStride RT) with non-zero joint offsets.
#[test]
fn pr3_gap1_zero_offset_four_drivers_shadow_parity() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{
        FashionStarArmDriver, PosForceIntent, PosForceIntentKind, PosForceIntentStamp,
        RestPoseEnvelope, StoppedDisableGate,
    };
    use armd::model::JointState;
    use armd::protocol::{fashionstar as fs_wire, robstride as rs_wire};
    use armd::rt_core::mailbox::MAX_DOF;
    use std::sync::atomic::{AtomicBool, AtomicU64};

    let make_gate = |dof: usize| {
        let mut arm_joints = [0; MAX_DOF];
        for (i, slot) in arm_joints.iter_mut().enumerate().take(dof) {
            *slot = i;
        }
        StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: dof,
            rest_positions: [0.0; MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    // --- 1. Damiao (6 arm joints + J7 gripper) with non-zero offsets ---
    {
        let offsets = [0.35f32, -0.25, 0.15, -0.10, 0.20, -0.30, 0.40];
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let inner = build_dm_driver(bus.clone(), &cfg);
        let mut drv = ZeroOffsetDriver::new(Box::new(inner), &offsets);
        drv.set_stopped_disable_gate(make_gate(6));
        drv.set_shadow_enabled(true);

        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.set_pose(&offsets);
                s.push_all_feedback();
            });
            let states = drv.read_joint_states().unwrap();
            for (i, st) in states.iter().enumerate().take(7) {
                assert!(
                    st.position.abs() < 0.02,
                    "Damiao ZeroOffset joint {i} must be ~0.0, got {}",
                    st.position
                );
            }
        }
        assert_eq!(
            drv.rest_pose_gate_status(),
            armd::driver::RestPoseGateStatus::Confirmed,
            "Damiao ZeroOffset must confirm rest gate at motor == offset"
        );
        let mut obs = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let n = drv.drain_shadow_observations(&mut obs).copied;
        assert!(n >= 7);
        for item in obs.iter().take(n).flatten() {
            if let ShadowDriverObs::CausalSample {
                channel,
                position_rad,
                ..
            } = item
            {
                assert!(
                    position_rad.abs() < 0.02,
                    "Damiao ZeroOffset shadow CausalSample ch {channel} must be joint-space ~0.0, got {position_rad}"
                );
            }
        }
        if let Some(j7_pos) = drv
            .pos_force_ext()
            .expect("pos_force_ext")
            .pos_force_last_fresh_position()
        {
            assert!(
                j7_pos.abs() < 0.02,
                "J7 fresh position must be joint-space ~0.0, got {j7_pos}"
            );
        }
        let stamp = PosForceIntentStamp {
            stop_gen: 0,
            estop_epoch: 0,
            lease_gen: 0,
        };
        let _ = drv
            .pos_force_ext_mut()
            .expect("pos_force_ext_mut")
            .emit_pos_force_j7(
                PosForceIntent {
                    kind: PosForceIntentKind::Target {
                        position: 0.1,
                        velocity: Some(1.0),
                        current_raw: Some(100),
                    },
                    stamp,
                },
                stamp,
            );
    }

    // --- 2. Feetech RT wrapped in ZeroOffsetDriver ---
    {
        struct ZoFt {
            clock: Arc<MockClock>,
            rx: VecDeque<u8>,
        }
        impl Transport for ZoFt {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
                Ok(d.len())
            }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
                Ok(())
            }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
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
            fn write_bounded(&mut self, _: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> {
                Ok(())
            }
            fn read_bounded(&mut self, _: &mut [u8], _: Instant) -> Result<usize, armd::transport::BoundedIoError> {
                Ok(0)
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
        let clock = Arc::new(MockClock::new());
        let offset = 0.25f32;
        let mut inner = FeetechArmDriver::new(
            ZoFt {
                clock: clock.clone(),
                rx: VecDeque::new(),
            },
            vec![1, 2],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        inner.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        inner.set_abort_flag(Arc::new(AtomicBool::new(false)));
        inner.set_rt_mode(true);
        let mut drv = ZeroOffsetDriver::new(Box::new(inner), &[offset, offset]);
        drv.set_stopped_disable_gate(make_gate(2));
        let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
        env.has_resting_pose = true;
        env.policy_valid = true;
        env.arm_joints[..2].copy_from_slice(&[0, 1]);
        env.arm_joints_len = 2;
        env.rest_positions.fill(0.0);
        env.position_tolerances.fill(0.05);
        env.max_velocities.fill(0.5);
        env.max_total_deviation = 0.2;
        drv.set_rest_envelope(env);
        drv.set_shadow_enabled(true);
        let mut states = vec![JointState::default(); 2];
        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        for seq in 1..=3u64 {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: now + Duration::from_millis(10),
                rx_remaining: 32,
                tx_remaining: 8,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 32);
            let _ = drv.end_release();
        }
        assert_eq!(
            drv.shadow_ext().expect("shadow_ext").shadow_vendor_kind(),
            VendorKind::Feetech
        );
        tap.tap_read_post_call(&drv, &states, 2);
    }

    // --- 3. FashionStar RT wrapped in ZeroOffsetDriver ---
    {
        struct ZoFs {
            clock: Arc<MockClock>,
            angle_decideg: i16,
            input: Vec<u8>,
        }
        impl ZoFs {
            fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
                let n = out.len().min(self.input.len());
                out[..n].copy_from_slice(&self.input[..n]);
                self.input.drain(..n);
                Ok(n)
            }
            fn submit(&mut self, pkt: &[u8]) -> Result<usize, TransportError> {
                if pkt.len() >= 5 && pkt[2] == fs_wire::CMD_QUERY_SERVO_ANGLE {
                    self.input.extend(fs_wire::build_packet_with_header(
                        fs_wire::FASHIONSTAR_RESPONSE_HEADER,
                        pkt[4],
                        fs_wire::CMD_QUERY_SERVO_ANGLE,
                        &self.angle_decideg.to_le_bytes(),
                    ));
                }
                Ok(pkt.len())
            }
            fn recover(&mut self) -> Result<bool, TransportError> {
                self.input.clear();
                Ok(true)
            }
        }
        impl Transport for ZoFs {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
                Ok(d.len())
            }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
                Ok(())
            }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
        }
        let clock = Arc::new(MockClock::new());
        let angle_decideg = 150i16; // +15.0 deg = +0.2618 rad
        let offset = (angle_decideg as f32 * 0.1).to_radians();
        let mut inner = FashionStarArmDriver::new(
            ZoFs {
                clock: clock.clone(),
                angle_decideg,
                input: Vec::new(),
            },
            vec![1, 2],
        )
        .with_bounded_serial_io(ZoFs::read_once, ZoFs::submit, ZoFs::recover);
        inner.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        inner.set_rt_mode(true);
        let mut drv = ZeroOffsetDriver::new(Box::new(inner), &[offset, offset]);
        drv.set_stopped_disable_gate(make_gate(2));
        drv.set_shadow_enabled(true);

        let mut states = Vec::with_capacity(2);
        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        for seq in 1..=4u64 {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: now + Duration::from_millis(10),
                rx_remaining: 16,
                tx_remaining: 8,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
            let _ = drv.service_post_output();
            let _ = drv.read_cached_joint_states_into(&mut states);
            tap.tap_read_post_call(&drv, &states, 2);
            let _ = drv.end_release();
        }
        assert_eq!(
            drv.rest_pose_gate_status(),
            armd::driver::RestPoseGateStatus::Confirmed,
            "FashionStar ZeroOffset must confirm rest gate at motor == offset"
        );
        let mut drained = Vec::new();
        let _ = tap.sort_and_drain(|_, k| drained.push(k));
        assert!(!drained.is_empty());
        for k in drained {
            if let ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample { position_rad, .. }) = k {
                assert!(
                    position_rad.abs() < 0.01,
                    "FashionStar ZeroOffset tap sample must be joint-space ~0.0, got {position_rad}"
                );
            }
        }
    }

    // --- 4. RobStride RT wrapped in ZeroOffsetDriver ---
    {
        let clock = Arc::new(MockClock::new());
        let raw_pos: u16 = 0x8400;
        let offset = ((raw_pos as f32 / 65535.0) * 2.0 - 1.0) * (4.0 * std::f32::consts::PI);
        let pos_bytes = raw_pos.to_be_bytes();
        let make_fb = |id: u8| {
            CanFrame::new_extended(
                rs_wire::build_feedback_extended_id(0, id, 0xFD),
                &[pos_bytes[0], pos_bytes[1], 0x80, 0, 0x80, 0, 0, 250],
            )
            .unwrap()
        };
        let rx_queue = Arc::new(Mutex::new(VecDeque::new()));
        struct SharedRsCan {
            clock: Arc<MockClock>,
            rx: Arc<Mutex<VecDeque<(CanFrame, Instant)>>>,
        }
        impl CanTransport for SharedRsCan {
            fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.receive_with_rx_time().map(|(f, _)| f)
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx
                    .lock()
                    .unwrap()
                    .pop_front()
                    .map(|(f, at)| (f, Some(CanRxTime::Monotonic(at))))
                    .ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
            fn supports_nonblocking_rt(&self) -> bool {
                true
            }
            fn supports_bounded_flush(&self) -> bool {
                true
            }
            fn flush_is_noop(&self) -> bool {
                true
            }
        }
        let mut inner = RobStrideArmDriver::new(
            SharedRsCan {
                clock: clock.clone(),
                rx: rx_queue.clone(),
            },
            vec![1, 2],
        );
        inner.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        inner.set_rt_mode(true);
        let mut drv = ZeroOffsetDriver::new(Box::new(inner), &[offset, offset]);
        drv.set_stopped_disable_gate(make_gate(2));
        drv.set_shadow_enabled(true);

        let mut states = Vec::with_capacity(2);
        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        for seq in 1..=4u64 {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            {
                let mut q = rx_queue.lock().unwrap();
                q.push_back((make_fb(1), now));
                q.push_back((make_fb(2), now));
            }
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: now + Duration::from_millis(10),
                rx_remaining: 16,
                tx_remaining: 8,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
            tap.tap_read_post_call(&drv, &states, 2);
            let _ = drv.end_release();
        }
        assert_eq!(
            drv.rest_pose_gate_status(),
            armd::driver::RestPoseGateStatus::Confirmed,
            "RobStride ZeroOffset must confirm rest gate at motor == offset"
        );
        let mut drained = Vec::new();
        let _ = tap.sort_and_drain(|_, k| drained.push(k));
        assert!(!drained.is_empty());
        for k in drained {
            if let ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample { position_rad, .. }) = k {
                assert!(
                    position_rad.abs() < 0.01,
                    "RobStride ZeroOffset tap sample must be joint-space ~0.0, got {position_rad}"
                );
            }
        }
    }
}
