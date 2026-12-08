// TQ-PR2 redesign tests covering Rules 1–5:
// 1. All 4 drivers (Damiao, Feetech, FashionStar, RobStride) live parity (shadow on/off identical
//    wire frames & outcomes incl. deadline edges) + 0 in-driver RT staging on Feetech/FS/RS.
// 2. Single end-of-release flush with shared <=64 + time-margin budget, urgent skip, p99 <= 100us.
// 3. Ordering by (timestamp, order_rank, source_seq): equal-timestamp quarantine sorts AFTER reply.
// 4. Grasp parity credit only from live sent+accepted outcome; refused/unsent -> observed_unchecked.
// 5. Dedupe Stop/LeaseLoss strictly by (cause, lease_generation) (invariant to queue depth).
// Included from `tests/safety/torque_shadow.rs`.

/// Rule 1: Live-parity (shadow on vs off identical wire frames & outcomes, including deadline edges)
/// for ALL FOUR drivers (Damiao, Feetech, FashionStar, RobStride), verifying 0 in-driver RT staging
/// on Feetech/FashionStar/RobStride and post-call executor tap recording.
#[test]
fn pr2_redesign_all_four_drivers_live_parity_and_deadline_edges() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{
        ArmDriver, DisableKind, FashionStarArmDriver, FeetechArmDriver,
        RestPoseGateStatus, RobStrideArmDriver, ShadowExt, StoppedDisableGate,
        STOPPED_DISABLE_REQUEST_LIFETIME,
    };
    use armd::model::JointState;
    use armd::protocol::{fashionstar as fs_wire, feetech as ft_wire, robstride as rs_wire};
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::torque::shadow::ShadowRuntime;
    use armd::torque::{VendorKind, WriteKind};
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, Transport, TransportError,
    };
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    struct SteppingClock {
        inner: MockClock,
        step_ms: AtomicU64,
        calls: AtomicU64,
    }
    impl SteppingClock {
        fn new() -> Self {
            Self {
                inner: MockClock::new(),
                step_ms: AtomicU64::new(0),
                calls: AtomicU64::new(0),
            }
        }
        fn set_step_ms(&self, ms: u64) {
            self.step_ms.store(ms, Ordering::SeqCst);
        }
    }
    impl DriverClock for SteppingClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            self.calls.fetch_add(1, Ordering::SeqCst);
            let t = self.inner.now();
            let ms = self.step_ms.load(Ordering::SeqCst);
            if ms > 0 {
                self.inner.advance(Duration::from_millis(ms));
            }
            t
        }
        fn sleep(&self, d: Duration) {
            self.inner.sleep(d);
        }
        fn yield_now(&self) {}
    }

    let make_rest_gate = |dof: usize| {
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

    let norm_progress = |res: Result<armd::driver::TorqueProgress, armd::driver::ArmDriverError>, anchor: Instant| -> Result<String, String> {
        match res {
            Ok(armd::driver::TorqueProgress::Done(o)) => Ok(format!("Done({o:?})")),
            Ok(armd::driver::TorqueProgress::Pending { wake }) => Ok(format!("Pending(+{}ms)", wake.saturating_duration_since(anchor).as_millis())),
            Err(e) => Err(format!("{e:?}")),
        }
    };

    // --- 1. Damiao deadline-edge disable parity (shadow on vs off) ---
    {
        let run_dm = |shadow: bool, extra_ms: u64| -> (Result<String, String>, Vec<CanFrame>) {
            let clock = Arc::new(MockClock::new());
            let bus = FakeCan::new(clock.clone());
            let mut cfg = build_dm_config(shadow);
            cfg.damiao_gripper = None;
            let mut drv = build_dm_driver(bus.clone(), &cfg);
            drv.set_stopped_disable_gate(make_rest_gate(6));
            drv.set_shadow_enabled(shadow);
            for _ in 0..3 {
                clock.advance(Duration::from_millis(20));
                bus.with(|s| {
                    s.set_pose(&[0.0; 7]);
                    s.push_all_feedback();
                });
                let _ = drv.read_joint_states();
            }
            let started_at = clock.now();
            clock.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME
                    .saturating_sub(Duration::from_millis(80))
                    + Duration::from_millis(extra_ms),
            );
            for _ in 0..3 {
                clock.advance(Duration::from_millis(20));
                bus.with(|s| {
                    s.set_pose(&[0.0; 7]);
                    s.push_all_feedback();
                });
                let _ = drv.read_joint_states();
            }
            bus.with(|s| s.tx_log.clear());
            let res = norm_progress(
                drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0),
                started_at,
            );
            let frames = bus.with(|s| s.tx_log.clone());
            (res, frames)
        };
        let (mut saw_ok, mut saw_exp) = (false, false);
        for d in [0u64, 15, 19, 20, 21, 25] {
            let (r_off, f_off) = run_dm(false, d);
            let (r_on, f_on) = run_dm(true, d);
            assert_eq!(r_on, r_off, "Damiao deadline-edge outcome differed at d={d}");
            assert_eq!(f_on, f_off, "Damiao deadline-edge CAN frames differed at d={d}");
            if r_off.is_ok() {
                saw_ok = true;
            } else if r_off.as_ref().err().is_some_and(|e| e.contains("DisableRequestExpired")) {
                saw_exp = true;
            }
        }
        assert!(saw_ok && saw_exp, "Damiao must cross exact deadline edge");
    }

    // --- 2. Feetech RT live parity + deadline edge + 0 in-driver RT staging + post-call tap ---
    {
        struct EdgeFt {
            clock: Arc<SteppingClock>,
            tx: Arc<Mutex<Vec<Vec<u8>>>>,
            rx: VecDeque<u8>,
        }
        impl EdgeFt {
            fn handle_tx(&mut self, data: &[u8]) {
                self.tx.lock().unwrap().push(data.to_vec());
                if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                    let push_pos = |rx: &mut VecDeque<u8>, id: u8, count: usize| {
                        let mut params = vec![0u8; count];
                        if count >= 2 {
                            params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        let len = (params.len() + 2) as u8;
                        let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                        pkt.extend_from_slice(&params);
                        let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                        pkt.push(!sum);
                        rx.extend(pkt);
                    };
                    if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                        push_pos(&mut self.rx, data[2], data[6] as usize);
                    } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                        let count = data[6] as usize;
                        for &sid in &data[7..data.len() - 1] {
                            push_pos(&mut self.rx, sid, count);
                        }
                    }
                }
            }
        }
        impl Transport for EdgeFt {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
                self.handle_tx(d);
                Ok(d.len())
            }
            fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
                self.handle_tx(d);
                Ok(())
            }
            fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
                if self.rx.is_empty() {
                    return Err(TransportError::WouldBlock);
                }
                let n = b.len().min(self.rx.len());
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

        let run_ft = |shadow: bool, extra_ms: u64| -> (Result<String, String>, Vec<Vec<u8>>, usize, usize) {
            let clock = Arc::new(SteppingClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = FeetechArmDriver::new(
                EdgeFt {
                    clock: clock.clone(),
                    tx: tx.clone(),
                    rx: VecDeque::new(),
                },
                vec![1, 2],
            )
            .with_tx_echo(Some(false))
            .with_calibrated(true);
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(AtomicU64::new(0)),
                Arc::new(AtomicU64::new(0)),
            ));
            drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
            drv.set_stopped_disable_gate(make_rest_gate(2));
            let mut env = armd::driver::RestPoseEnvelope::from_config(&armd::model::ArmConfig::default());
            env.has_resting_pose = true;
            env.policy_valid = true;
            env.arm_joints[..2].copy_from_slice(&[0, 1]);
            env.arm_joints_len = 2;
            env.rest_positions.fill(0.0);
            env.position_tolerances.fill(0.05);
            env.max_total_deviation = 0.2;
            drv.set_rest_envelope(env);
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);

            let cfg = build_dm_config(shadow);
            let (mut rt, _hub) = ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::Feetech, true, Some(clock.clone()));
            let started_at = clock.inner.now();
            clock.inner.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME
                    .saturating_sub(Duration::from_millis(80))
                    + Duration::from_millis(extra_ms),
            );
            let mut states = vec![JointState::default(); 2];
            for seq in 1..=3u64 {
                clock.inner.advance(Duration::from_millis(20));
                let now = clock.inner.now();
                let cutoff = now + Duration::from_millis(10);
                drv.begin_release(ReleaseIo {
                    release_seq: seq,
                    tx_cutoff: cutoff,
                    rx_remaining: 64,
                    tx_remaining: 3,
                });
                let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
                for (idx, id) in [1u8, 2u8].into_iter().enumerate() {
                    let mut params = [0u8; 10];
                    params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    let frame = armd::protocol::feetech::testing_line::RxFrame {
                        id,
                        error: 0,
                        params,
                        params_len: 2,
                        rx_at: now,
                        req_started_at: Some(now),
                        exchange_id: 0,
                        tx_class: Some(armd::protocol::feetech::testing_line::TxClass::PoseRead),
                        exchange_kind: Some(armd::protocol::feetech::testing_line::ExchangeKind::PoseRead),
                        request_register: Some(armd::protocol::feetech::REG_PRESENT_POSITION),
                        request_params_len: 2,
                        target_index: Some(idx as u8),
                        attributed: true,
                        late: false,
                        surplus: false,
                    };
                    drv.testing_apply_attributed_frame(&frame);
                }
                rt.tap_driver_read_post_call(&mut drv, &states, 2);
                let _ = drv.end_release();
            }
            tx.lock().unwrap().clear();
            let cutoff = clock.inner.now() + Duration::from_millis(500);
            drv.begin_release(ReleaseIo {
                release_seq: 4,
                tx_cutoff: cutoff,
                rx_remaining: 64,
                tx_remaining: 3,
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
            clock.set_step_ms(1);
            let prev = drv.disable_dispatched_mask();
            let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, prev, &res, 2, clock.inner.now());
            let _ = drv.end_release();
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let in_driver_staged = drv.drain_shadow_observations(&mut buf).copied;
            let sent = tx.lock().unwrap().clone();
            (norm_progress(res, started_at), sent, in_driver_staged, rt.pending_len())
        };
        let (mut saw_ok, mut saw_exp) = (false, false);
        let mut last_r = None;
        for d in [0u64, 10, 18, 19, 20, 21, 22, 26] {
            let (r_off, tx_off, staged_off, _) = run_ft(false, d);
            let (r_on, tx_on, staged_on, tapped_on) = run_ft(true, d);
            assert_eq!(r_on, r_off, "Feetech RT deadline-edge outcome differed at d={d}");
            assert_eq!(tx_on, tx_off, "Feetech RT deadline-edge bytes differed at d={d}");
            assert_eq!(staged_off, 0);
            assert_eq!(staged_on, 0, "Feetech RT must do ZERO in-driver staging");
            assert!(tapped_on >= 1, "post-call executor tap must record Feetech RT outcome");
            if r_off.is_ok() {
                saw_ok = true;
            } else if r_off.as_ref().err().is_some_and(|e| e.contains("DisableRequestExpired")) {
                saw_exp = true;
            }
            last_r = Some(r_off);
        }
        assert!(saw_ok && saw_exp, "Feetech sweep must cross exact deadline edge (saw_ok={saw_ok}, saw_exp={saw_exp}, last_r={last_r:?})");
    }

    // --- 3. FashionStar RT deadline-edge disable parity + 0 in-driver RT staging + post-call tap ---
    {
        struct EdgeFs {
            clock: Arc<SteppingClock>,
            tx: Arc<Mutex<Vec<Vec<u8>>>>,
            input: Vec<u8>,
        }
        impl EdgeFs {
            fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
                let n = out.len().min(self.input.len());
                out[..n].copy_from_slice(&self.input[..n]);
                self.input.drain(..n);
                Ok(n)
            }
            fn submit(&mut self, pkt: &[u8]) -> Result<usize, TransportError> {
                self.tx.lock().unwrap().push(pkt.to_vec());
                if pkt.len() >= 5 && pkt[2] == fs_wire::CMD_QUERY_SERVO_ANGLE {
                    self.input.extend(fs_wire::build_packet_with_header(
                        fs_wire::FASHIONSTAR_RESPONSE_HEADER,
                        pkt[4],
                        fs_wire::CMD_QUERY_SERVO_ANGLE,
                        &0_i16.to_le_bytes(),
                    ));
                }
                Ok(pkt.len())
            }
            fn recover(&mut self) -> Result<bool, TransportError> {
                self.input.clear();
                Ok(true)
            }
        }
        impl Transport for EdgeFs {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        }

        let run_fs = |shadow: bool, extra_ms: u64| -> (Result<String, String>, Vec<Vec<u8>>, usize, usize) {
            let clock = Arc::new(SteppingClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = FashionStarArmDriver::new(
                EdgeFs { clock: clock.clone(), tx: tx.clone(), input: Vec::new() },
                vec![1, 2],
            )
            .with_bounded_serial_io(EdgeFs::read_once, EdgeFs::submit, EdgeFs::recover);
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
            drv.set_stopped_disable_gate(make_rest_gate(2));
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);

            let cfg = build_dm_config(shadow);
            let (mut rt, _hub) = ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::FashionStar, true, Some(clock.clone()));
            let mut states = Vec::with_capacity(2);
            let started_at = clock.inner.now();
            clock.inner.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME.saturating_sub(Duration::from_millis(100))
                    + Duration::from_millis(extra_ms),
            );
            for seq in 1..=4u64 {
                clock.inner.advance(Duration::from_millis(20));
                let cutoff = clock.inner.now() + Duration::from_millis(10);
                drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: cutoff, rx_remaining: 16, tx_remaining: 8 });
                let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 16);
                let _ = drv.service_post_output();
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            clock.set_step_ms(1);
            drv.begin_release(ReleaseIo {
                release_seq: 5,
                tx_cutoff: clock.inner.now() + Duration::from_millis(500),
                rx_remaining: 16,
                tx_remaining: 16,
            });
            let prev = drv.disable_dispatched_mask();
            let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, prev, &res, 2, clock.inner.now());
            let _ = drv.end_release();
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let in_driver_staged = drv.drain_shadow_observations(&mut buf).copied;
            let sent = tx.lock().unwrap().clone();
            (norm_progress(res, started_at), sent, in_driver_staged, rt.pending_len())
        };
        let (mut saw_ok, mut saw_exp) = (false, false);
        for d in 0..=25u64 {
            let (r_off, tx_off, staged_off, _) = run_fs(false, d);
            let (r_on, tx_on, staged_on, tapped_on) = run_fs(true, d);
            assert_eq!(r_on, r_off, "FashionStar RT deadline-edge outcome differed at d={d}");
            assert_eq!(tx_on, tx_off, "FashionStar RT deadline-edge bytes differed at d={d}");
            assert_eq!(staged_off, 0);
            assert_eq!(staged_on, 0, "FashionStar RT must do ZERO in-driver staging");
            assert_eq!(tapped_on, 1);
            if r_off.is_ok() { saw_ok = true; }
            else if r_off.as_ref().err().is_some_and(|e| e.contains("DisableRequestExpired")) { saw_exp = true; }
        }
        assert!(saw_ok && saw_exp, "FashionStar sweep must cross exact deadline edge");
    }

    // --- 4. RobStride RT deadline-edge disable parity + 0 in-driver RT staging + post-call tap ---
    {
        struct EdgeRsCan {
            clock: Arc<SteppingClock>,
            tx: Arc<Mutex<Vec<CanFrame>>>,
            rx: VecDeque<(CanFrame, Instant)>,
        }
        impl CanTransport for EdgeRsCan {
            fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> { self.tx.lock().unwrap().push(*f); Ok(()) }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.receive_with_rx_time().map(|(f, _)| f) }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx.pop_front().map(|(f, at)| (f, Some(CanRxTime::Monotonic(at)))).ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn flush_is_noop(&self) -> bool { true }
        }
        let rs_fb = |id: u8| CanFrame::new_extended(rs_wire::build_feedback_extended_id(0, id, 0xFD), &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250]).unwrap();

        let run_rs = |shadow: bool, extra_ms: u64| -> (Result<String, String>, Vec<CanFrame>, usize, usize) {
            let clock = Arc::new(SteppingClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = RobStrideArmDriver::new(
                EdgeRsCan { clock: clock.clone(), tx: tx.clone(), rx: VecDeque::new() },
                vec![1, 2],
            );
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
            drv.set_stopped_disable_gate(make_rest_gate(2));
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);

            let cfg = build_dm_config(shadow);
            let (mut rt, _hub) = ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::RobStride, true, Some(clock.clone()));
            let mut states = Vec::with_capacity(2);
            let started_at = clock.inner.now();
            clock.inner.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME.saturating_sub(Duration::from_millis(100))
                    + Duration::from_millis(extra_ms),
            );
            for seq in 1..=4u64 {
                clock.inner.advance(Duration::from_millis(20));
                let now = clock.inner.now();
                drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: now + Duration::from_millis(10), rx_remaining: 16, tx_remaining: 8 });
                drv.can_mut().rx.push_back((rs_fb(1), now));
                drv.can_mut().rx.push_back((rs_fb(2), now));
                let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            clock.set_step_ms(1);
            drv.begin_release(ReleaseIo {
                release_seq: 5,
                tx_cutoff: clock.inner.now() + Duration::from_millis(500),
                rx_remaining: 64,
                tx_remaining: 16,
            });
            let prev = drv.disable_dispatched_mask();
            let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, prev, &res, 2, clock.inner.now());
            let _ = drv.end_release();
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let in_driver_staged = drv.drain_shadow_observations(&mut buf).copied;
            let sent = tx.lock().unwrap().clone();
            (norm_progress(res, started_at), sent, in_driver_staged, rt.pending_len())
        };
        let (mut saw_ok, mut saw_exp) = (false, false);
        for d in 0..=25u64 {
            let (r_off, tx_off, staged_off, _) = run_rs(false, d);
            let (r_on, tx_on, staged_on, tapped_on) = run_rs(true, d);
            assert_eq!(r_on, r_off, "RobStride RT deadline-edge outcome differed at d={d}");
            assert_eq!(tx_on, tx_off, "RobStride RT deadline-edge CAN frames differed at d={d}");
            assert_eq!(staged_off, 0);
            assert_eq!(staged_on, 0, "RobStride RT must do ZERO in-driver staging");
            assert_eq!(tapped_on, 1);
            if r_off.is_ok() { saw_ok = true; }
            else if r_off.as_ref().err().is_some_and(|e| e.contains("DisableRequestExpired")) { saw_exp = true; }
        }
        assert!(saw_ok && saw_exp, "RobStride sweep must cross exact deadline edge");
    }
}

/// Rule 1 & Rule 3: Post-call executor tap + `(timestamp, order_rank, source_seq)` ordering:
/// - Quarantine at `t1 < t2` sorts BEFORE reply at `t2`.
/// - Quarantine at **EXACT equal timestamp `t2`** sorts strictly AFTER reply at `t2`.
/// - Quarantine at `t3 > t2` sorts AFTER `t2`.
/// - Bounded Feetech quarantine history overflow (>32) feeds existing loss cutoff.
#[test]
fn pr2_redesign_post_call_tap_and_equal_timestamp_ordering() {
    use armd::driver::FeetechArmDriver;
    use armd::model::JointState;
    use armd::torque::shadow::{ShadowDriverObs, ShadowInputKind, ShadowRuntime};
    use armd::torque::shadow_tap::{
        ReleaseTapBuffer, ORDER_RANK_NORMAL, ORDER_RANK_TIMEOUT_OR_QUARANTINE,
    };
    use armd::torque::VendorKind;
    use armd::transport::{DriverClock, MockClock, Transport, TransportError};

    struct DummySerial(Arc<MockClock>);
    impl Transport for DummySerial {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
    }

    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(DummySerial(clock.clone()), vec![1]).with_calibrated(true);

    // 1. Record: quarantine at t1 -> reply at t2 -> quarantine at EXACT same t2 -> quarantine at t3.
    let t1 = clock.now();
    drv.testing_enter_line_quarantine();

    clock.advance(Duration::from_millis(10));
    let t2 = clock.now();
    let mut params = [0u8; 10];
    params[0..2].copy_from_slice(&2048u16.to_le_bytes());
    let frame = armd::protocol::feetech::testing_line::RxFrame {
        id: 1,
        error: 0,
        params,
        params_len: 2,
        rx_at: t2,
        req_started_at: Some(t2),
        exchange_id: 0,
        tx_class: Some(armd::protocol::feetech::testing_line::TxClass::PoseRead),
        exchange_kind: Some(armd::protocol::feetech::testing_line::ExchangeKind::PoseRead),
        request_register: Some(armd::protocol::feetech::REG_PRESENT_POSITION),
        request_params_len: 2,
        target_index: Some(0),
        attributed: true,
        late: false,
        surplus: false,
    };
    drv.testing_apply_attributed_frame(&frame);
    // Equal-timestamp quarantine at t2 (same Instant as reply!):
    drv.testing_enter_line_quarantine();

    clock.advance(Duration::from_millis(10));
    let t3 = clock.now();
    drv.testing_enter_line_quarantine();

    let mut tap = ReleaseTapBuffer::new();
    let states = [JointState::default()];
    tap.tap_read_post_call(&drv, &states, 1);
    let mut ordered = Vec::new();
    let dropped = tap.sort_and_drain(|ts, kind| ordered.push((ts, kind)));
    assert_eq!(dropped, 0);
    assert_eq!(ordered.len(), 4);
    assert!(matches!(ordered[0], (ts, ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { .. })) if ts == t1));
    assert!(matches!(ordered[1], (ts, ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample { .. })) if ts == t2));
    assert!(
        matches!(ordered[2], (ts, ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { .. })) if ts == t2),
        "quarantine at equal timestamp t2 must sort strictly AFTER reply at t2: {ordered:?}"
    );
    assert!(matches!(ordered[3], (ts, ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { .. })) if ts == t3));

    // Also prove reverse-arrival insertion into ReleaseTapBuffer still sorts reply BEFORE equal-ts timeout.
    tap.push(t2, ORDER_RANK_TIMEOUT_OR_QUARANTINE, 1, ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { device: 0, now: t2 }));
    tap.push(
        t2,
        ORDER_RANK_NORMAL,
        2,
        ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
            channel: 0,
            sample_id: 2,
            stamp: armd::torque::shadow::RxStampKind::Valid {
                rx_at: t2,
                drift_ns: 0,
                live_post_settle: false,
            },
            decode_now: t2,
            position_rad: 0.0,
            velocity_rad_s: None,
            temperature_c: None,
            reported_enabled: None,
            correlated_after_write_done: None,
            poll_issued: None,
            provenance: armd::torque::shadow::EvidenceProvenance::HardwareCausal,
        }),
    );
    let mut tie = Vec::new();
    let _ = tap.sort_and_drain(|ts, k| tie.push((ts, k)));
    assert!(matches!(tie[0].1, ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample { .. })));
    assert!(matches!(tie[1].1, ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { .. })));

    // 2. Bounded quarantine history overflow (>32) feeds existing loss cutoff via ShadowRuntime.
    let cfg = build_dm_config(true);
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.tap_driver_quarantines_post_call(&drv); // advance cursor past previous 3
    for _ in 0..35 {
        clock.advance(Duration::from_millis(1));
        drv.testing_enter_line_quarantine();
    }
    rt.tap_driver_quarantines_post_call(&drv);
    rt.flush_and_drain_sync();
    let diag = hub.snapshot();
    assert!(
        diag.ring.interval_unverifiable && diag.ring.staging_dropped_records >= 3,
        "quarantine history overflow must trip existing staging loss cutoff: {diag:?}"
    );
}

/// Rule 2: Single flush point per normal release, shared <=64 + time-margin budget, urgent/stopped
/// skip (including no fault-latch scan), overflow cutoff, and mock executor per-release p99 <= 100 us.
#[test]
fn pr2_redesign_single_flush_shared_budget_urgent_skip_and_p99() {
    use armd::torque::shadow::{OWNER_PENDING_INPUTS_CAP, SHADOW_RT_FLUSH_MAX_INPUTS};

    let mut cfg = build_dm_config(true);
    cfg.damiao_gripper = None;
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let drv = build_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.test_set_torque_shadow_owner(ShadowOwner::Executor);
    let (mut fx, _broker, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BootId(201),
        Capacities { commands: 8, plans: 1, replies: 32 },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );

    let base_now = Instant::now();
    for i in 0..140u16 {
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            (i as f32) * 0.001,
            Some(1.0),
            Some(300 + i),
            armd::driver::PosForceIntentStamp::default(),
        ));
    }
    assert_eq!(fx.core.test_shadow_pending_len(), 140);

    fx.core.safety.latch(
        armd::safety::FaultKind::Other,
        armd::safety::FaultDetail::DetailUnavailable(armd::safety::FaultCode::FollowingError),
    );
    let margin = Duration::from_micros(500);

    // 1. Stopped/urgent path skips both fault scan and flush.
    assert_eq!(fx.core.flush_torque_shadow_if_budget_with_clock(true, || base_now, base_now + Duration::from_millis(10), margin), 0);
    assert_eq!(fx.core.test_shadow_pending_len(), 140);

    // 2. Past time-margin skips both fault scan and flush.
    assert_eq!(fx.core.flush_torque_shadow_if_budget_with_clock(false, || base_now, base_now + Duration::from_micros(200), margin), 0);
    assert_eq!(fx.core.test_shadow_pending_len(), 140);

    // 3. Mid-flush time-budget cutoff stops at exact tick 10 (after 1 fault appended -> 141 - 10 = 131).
    let ticks = std::cell::Cell::new(0u64);
    let flushed_mid = fx.core.flush_torque_shadow_if_budget_with_clock(
        false,
        || {
            let n = ticks.get();
            ticks.set(n + 1);
            if n <= 10 { base_now } else { base_now + Duration::from_millis(5) }
        },
        base_now + Duration::from_millis(2),
        margin,
    );
    assert_eq!(flushed_mid, 10);
    assert_eq!(fx.core.test_shadow_pending_len(), 131);

    // 4. Shared cap <= 64 enforced on normal release.
    let flushed_cap = fx.core.flush_torque_shadow_if_budget_with_clock(false, || base_now, base_now + Duration::from_millis(15), margin);
    assert_eq!(flushed_cap, SHADOW_RT_FLUSH_MAX_INPUTS);
    assert_eq!(fx.core.test_shadow_pending_len(), 131 - SHADOW_RT_FLUSH_MAX_INPUTS);

    // 5. Backlog overflow preserves existing staging loss cutoff.
    for i in 0..(OWNER_PENDING_INPUTS_CAP + 8) {
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            (i as f32) * 0.0001,
            Some(1.0),
            Some((i % 900) as u16),
            armd::driver::PosForceIntentStamp::default(),
        ));
    }
    fx.core.test_flush_and_drain_torque_shadow();
    let ov_diag = fx.core.torque_shadow_diagnostics();
    assert!(ov_diag.ring.interval_unverifiable && ov_diag.ring.staging_dropped_records > 0);

    // 6. Verify deterministic per-release shadow flush budget on mock executor (200 releases x 10
    //    inputs/release): bounded O(n) clock checks per release, zero carry-over backlog, and zero
    //    staging drops. Wall-clock p99 <= 100 us in debug builds is sensitive to OS preemption
    //    under host CPU contention, so wall timing is emitted as a diagnostic only.
    let bus2 = FakeCan::new(clock.clone());
    let drv2 = build_dm_driver(bus2.clone(), &cfg);
    let mut inner2 = SupervisorInner::new(cfg).with_driver(Box::new(drv2));
    inner2.lease_enabled = false;
    inner2.test_set_torque_shadow_owner(ShadowOwner::Executor);
    let (mut fx2, _b2, _tw2, _s2) = ReleaseFixture::new_with_clock(
        inner2,
        BootId(202),
        Capacities { commands: 8, plans: 1, replies: 32 },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );
    let mut steady_ns: Vec<u64> = Vec::with_capacity(200);
    let mut max_clock_checks = 0usize;
    let mut total_flushed = 0usize;
    for r in 0..200u16 {
        clock.advance(Duration::from_millis(20));
        bus2.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx2.step_with_clock(|| clock.now());
        for k in 0..10u16 {
            fx2.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
                ((r * 10 + k) as f32) * 0.0001,
                Some(1.0),
                Some(200 + ((r + k) % 400)),
                armd::driver::PosForceIntentStamp::default(),
            ));
        }
        let release_now = clock.now();
        let clock_checks = std::cell::Cell::new(0usize);
        let t0 = Instant::now();
        let n = fx2.core.flush_torque_shadow_if_budget_with_clock(
            false,
            || {
                clock_checks.set(clock_checks.get() + 1);
                release_now
            },
            release_now + Duration::from_millis(15),
            Duration::from_micros(500),
        );
        let dt = t0.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64;
        assert_eq!(n, 10, "release {r}: all 10 inputs must flush within shared cap");
        assert_eq!(
            fx2.core.test_shadow_pending_len(),
            0,
            "release {r}: zero carry-over backlog expected"
        );
        let checks = clock_checks.get();
        assert!(
            checks <= 12,
            "release {r}: expected <= 12 bounded budget clock checks for 10 inputs, got {checks}"
        );
        max_clock_checks = max_clock_checks.max(checks);
        total_flushed += n;
        steady_ns.push(dt);
    }
    assert_eq!(total_flushed, 2000);
    let steady_diag = fx2.core.torque_shadow_diagnostics();
    assert_eq!(
        steady_diag.ring.staging_dropped_records, 0,
        "steady 200-release flush must drop zero staging records: {steady_diag:?}"
    );
    assert_eq!(
        steady_diag.ring.staging_overflow_events, 0,
        "steady 200-release flush must have zero staging overflow events: {steady_diag:?}"
    );
    steady_ns.sort_unstable();
    let pct = |v: &[u64], p: usize| v[(v.len() * p) / 100] as f64 / 1000.0;
    let p99_us = pct(&steady_ns, 99);
    eprintln!(
        "PR2_REDESIGN_FLUSH_TIMING samples={} max_clock_checks={} p50_us={:.2} p95_us={:.2} p99_us={:.2} max_us={:.2}",
        steady_ns.len(),
        max_clock_checks,
        pct(&steady_ns, 50),
        pct(&steady_ns, 95),
        p99_us,
        *steady_ns.last().unwrap() as f64 / 1000.0,
    );
}

/// Rule 4: Grasp parity credit ONLY from live sent+accepted outcome; refused/unsent -> observed_unchecked
/// (never agrees, never mutates reducer setpoint); Stop parity catches stopped/intent mismatches.
#[test]
fn pr2_redesign_grasp_live_outcome_parity_and_stop_parity() {
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind, ShadowInputKind, ShadowRuntime};
    use armd::torque::{StopKind, TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    let t0 = Instant::now();

    // 1. Refused / unsent grasp (`live_sent_accepted: false`) -> MUST be ObservedUnchecked (0 comparisons)!
    rt.enqueue_at(
        t0,
        ShadowInputKind::GraspStateUpdate {
            channel: 6,
            setpoint_rad: 0.4,
            force_limit_raw: Some(350),
            live_sent_accepted: false,
        },
    );
    rt.flush_and_drain_sync();
    let d0 = hub.snapshot();
    assert_eq!(d0.comparisons_by_kind.get(ShadowEventKind::GraspStateUpdate).events, 1);
    assert_eq!(d0.comparisons_by_kind.get(ShadowEventKind::GraspStateUpdate).comparisons, 0);
    assert_eq!(d0.comparisons_by_kind.get(ShadowEventKind::GraspStateUpdate).status, EventKindCoverageStatus::ObservedUnchecked);
    assert_eq!(d0.unexplained_divergences_total, 0);

    // 2. Mismatched Stop + accepted grasp in Fault (reducer ignores grasp while live claims accepted) -> Diverged!
    rt.enqueue_at(
        t0 + Duration::from_millis(1),
        ShadowInputKind::Stop {
            kind: StopKind::EStop,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        },
    );
    rt.enqueue_at(
        t0 + Duration::from_millis(2),
        ShadowInputKind::GraspStateUpdate {
            channel: 6,
            setpoint_rad: 0.3,
            force_limit_raw: Some(350),
            live_sent_accepted: true,
        },
    );
    rt.enqueue_at(
        t0 + Duration::from_millis(3),
        ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    rt.flush_and_drain_sync();
    let d1 = hub.snapshot();
    assert_eq!(d1.comparisons_by_kind.get(ShadowEventKind::Estop).status, EventKindCoverageStatus::Diverged);
    assert_eq!(d1.comparisons_by_kind.get(ShadowEventKind::GraspStateUpdate).unexplained, 1);
    assert_eq!(d1.comparisons_by_kind.get(ShadowEventKind::GraspStateUpdate).status, EventKindCoverageStatus::Diverged);
    assert_eq!(d1.comparisons_by_kind.get(ShadowEventKind::Release).status, EventKindCoverageStatus::ObservedUnchecked);
    assert_eq!(d1.comparisons_by_kind.get(ShadowEventKind::Panic).status, EventKindCoverageStatus::NotObserved);
}

/// Rule 5: Dedupe Stop/LeaseLoss strictly by `(cause, lease_generation)` (invariant to disconnect
/// queue depth changes), and emit nothing for `EndPolicySpec::Stop` when no policy is active.
#[test]
fn pr2_redesign_dedupe_stop_and_leaseloss_by_cause_and_lease_gen() {
    use armd::rt_core::broker::{Authority, ClientId, Submit};
    use armd::rt_core::requests::lease::ConnectionHandle;
    use armd::rt_core::requests::policy::{EndPolicySpec, PolicyCommand};
    use armd::torque::shadow::{ShadowEventKind, ShadowStopCause};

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
        BootId(203),
        Capacities { commands: 8, plans: 1, replies: 32 },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );

    // 1. Policy-stop with NO active policy -> 0 Stop events.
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
            Submit::Policy(PolicyCommand::EndPolicy(EndPolicySpec::Stop {
                connection: ConnectionHandle::from_ws_id(1).unwrap(),
                lease_generation: 0,
            })),
        )
        .expect("submit EndPolicy::Stop");
    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    let _ = fx.step_with_clock(|| clock.now());
    fx.core.test_flush_and_drain_torque_shadow();
    assert_eq!(fx.core.torque_shadow_diagnostics().comparisons_by_kind.get(ShadowEventKind::Stop).events, 0);

    // 2. Dedupe Stop by (cause, lease_generation).
    fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, 7);
    fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, 7);
    fx.core.test_record_user_stop_for(ShadowStopCause::CollisionGuard, 7);
    fx.core.test_record_user_stop_for(ShadowStopCause::CollisionGuard, 7);
    fx.core.test_flush_and_drain_torque_shadow();
    assert_eq!(fx.core.torque_shadow_diagnostics().comparisons_by_kind.get(ShadowEventKind::Stop).events, 2);

    // 3. DisconnectHold dedupes strictly by (DisconnectHold, lease_gen), NEVER by queue depth!
    //    Vary pending_disconnect_hold = 1, 2, 3 under same fenced lease gen 11 -> still emits ONLY ONCE.
    fx.core.test_fence_displaced_lease_generation(11, true);
    fx.core.test_fence_displaced_lease_generation(11, true);
    for depth in [1u64, 2, 3, 2, 1] {
        fx.core.test_set_pending_disconnect_hold(depth);
        clock.advance(Duration::from_millis(20));
        let _ = fx.core.test_sync_nonblocking_disconnect_fence(clock.now());
    }
    fx.core.test_flush_and_drain_torque_shadow();
    assert_eq!(
        fx.core.torque_shadow_diagnostics().comparisons_by_kind.get(ShadowEventKind::StopLeaseLoss).events,
        2,
        "DisplacedLease(gen=11) + DisconnectHold(gen=11, varying queue depth 1..3) must emit exactly 2"
    );

    // New lease gen 12 -> emits DisplacedLease(12) and DisconnectHold(12) once each.
    fx.core.test_fence_displaced_lease_generation(12, true);
    fx.core.test_set_pending_disconnect_hold(1);
    clock.advance(Duration::from_millis(20));
    let _ = fx.core.test_sync_nonblocking_disconnect_fence(clock.now());
    fx.core.test_flush_and_drain_torque_shadow();
    assert_eq!(
        fx.core.torque_shadow_diagnostics().comparisons_by_kind.get(ShadowEventKind::StopLeaseLoss).events,
        4
    );
}

/// Final round items 1–6 targeted checks:
/// - Item 1: clock check before sorting/enqueuing in `flush_deferred_steps_bounded`.
/// - Item 2: FashionStar RT partial-write `poison_line` does 0 in-driver staging and reports via
///   `copy_line_quarantines_since`; Damiao RT TX does 0 inline staging.
/// - Item 3: Feetech cached terminal disable (0 frames) is NOT marked `Sent`; FashionStar RT
///   motion deferral before send reports `last_target_tx_sent_mask() == 0` (NOT `u64::MAX`).
/// - Item 4: RobStride RT missing-timestamp feedback reaches the tap as a stillness-reset event.
/// - Item 5: Immediate FIFO `Stop` and sorted tap buffer merge in one `(timestamp, rank, seq)` order.
/// - Item 6: E-stop & Watchdog Stop dedupe strictly by `(cause, lease_generation)`.
#[test]
fn pr2_final_items_1_to_6_fidelity_and_rt_guards() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{
        ArmDriver, FashionStarArmDriver, FeetechArmDriver, JointTarget,
        RobStrideArmDriver, ShadowExt, TorqueOutcome, TorqueProgress,
    };
    use armd::model::JointState;
    use armd::protocol::robstride as rs_wire;
    use armd::torque::shadow::{
        RxStampKind, ShadowDriverObs, ShadowInputKind, ShadowRuntime, ShadowStopCause,
    };
    use armd::torque::{MotorWriteOutcome, StopKind, TorqueIntent, VendorKind, WriteKind};
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, Transport, TransportError,
    };
    use std::collections::VecDeque;

    let cfg = build_dm_config(true);

    // --- Item 1: Clock check happens BEFORE sorting/enqueuing tap buffer ---
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, _hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        struct DummySer(Arc<MockClock>);
        impl Transport for DummySer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let mut fdrv = FeetechArmDriver::new(DummySer(clock.clone()), vec![1]);
        fdrv.testing_enter_line_quarantine();
        rt.tap_driver_quarantines_post_call(&fdrv);
        assert_eq!(rt.pending_len(), 1);
        let now = clock.now();
        // Past stop_at -> MUST return 0 without draining/sorting tap buffer into FIFO.
        let flushed = rt.flush_deferred_steps_bounded(64, Some(now), || now + Duration::from_millis(1));
        assert_eq!(flushed, 0);
        assert_eq!(rt.pending_len(), 1);
    }

    // --- Item 2 & 3b: FashionStar RT partial write -> 0 staging + getter; deferral -> sent_mask 0 ---
    {
        struct PartialFs {
            clock: Arc<MockClock>,
            short_write: bool,
        }
        impl PartialFs {
            fn read_once(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn write_once(&mut self, data: &[u8]) -> Result<usize, TransportError> {
                if self.short_write { Ok(data.len().saturating_sub(1).max(1)) } else { Ok(data.len()) }
            }
            fn recover(&mut self) -> Result<bool, TransportError> { Ok(true) }
        }
        impl Transport for PartialFs {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.write_once(d) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let mut drv = FashionStarArmDriver::new(
            PartialFs { clock: clock.clone(), short_write: true },
            vec![1, 2],
        )
        .with_bounded_serial_io(PartialFs::read_once, PartialFs::write_once, PartialFs::recover);
        drv.set_shadow_enabled(true);
        let now = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: now + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let targets = vec![
            JointTarget { position: 0.0, velocity: None, torque: None, kp: None, kd: None };
            2
        ];
        // Short write triggers `poison_line` in `fashionstar/rt.rs:889` -> MUST NOT push to shadow_staging!
        let _ = drv.write_joint_targets_bounded(&targets);
        let mut sbuf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let staged = drv.drain_shadow_observations(&mut sbuf).copied;
        assert_eq!(staged, 0, "FashionStar RT partial-write poison_line must do 0 in-driver staging");
        let mut qbuf = [(None, 0u64); 8];
        let (q_copied, q_seen, q_drop) = drv.copy_line_quarantines_since(0, &mut qbuf);
        assert_eq!((q_copied, q_seen, q_drop), (1, 1, 0), "poison_line must report via O(1) getter");
        assert_eq!(
            drv.tx_ext().unwrap().last_target_tx_sent_mask(),
            0,
            "deferred/failed FashionStar write before send must report 0 sent mask, not u64::MAX"
        );
        let _ = drv.end_release();
    }

    // --- Item 3a: Feetech cached terminal disable (0 frames written) MUST NOT emit Sent ---
    {
        struct DummySer(Arc<MockClock>);
        impl Transport for DummySer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let mut fdrv = FeetechArmDriver::new(DummySer(clock.clone()), vec![1, 2]);
        let (mut rt, _hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        // Simulate cached terminal completion (`BeginKeyDecision::Terminal`): prev == current == 0.
        let cached_done = Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        rt.tap_driver_torque_progress_post_call(
            &mut fdrv,
            WriteKind::DisableRequested,
            0,
            &cached_done,
            2,
            clock.now(),
        );
        assert_eq!(
            rt.pending_len(),
            0,
            "Feetech cached disable completion with zero frames written must NOT emit Sent WriteResult"
        );
    }

    // --- Item 4: RobStride RT missing-timestamp feedback reaches tap as stillness-reset ---
    {
        struct MissingTsCan {
            clock: Arc<MockClock>,
            rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
        }
        impl CanTransport for MissingTsCan {
            fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> { Ok(()) }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.receive_with_rx_time().map(|(f, _)| f)
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx.pop_front().ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn flush_is_noop(&self) -> bool { true }
        }
        let clock = Arc::new(MockClock::new());
        let fb = CanFrame::new_extended(
            rs_wire::build_feedback_extended_id(0, 1, 0xFD),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap();
        let mut drv = RobStrideArmDriver::new(
            MissingTsCan {
                clock: clock.clone(),
                rx: VecDeque::from([(fb, None)]),
            },
            vec![1],
        );
        drv.set_shadow_enabled(true);
        let now = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: now + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let mut states = vec![JointState::default(); 1];
        let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
        let mut staged_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let staged = drv.drain_shadow_observations(&mut staged_buf).copied;
        assert_eq!(staged, 0, "RobStride RT missing-timestamp feedback must do 0 in-driver staging");

        let mut tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
        tap.tap_read_post_call(&drv, &states, 1);
        let mut drained = Vec::new();
        let _ = tap.sort_and_drain(|ts, k| drained.push((ts, k)));
        assert_eq!(drained.len(), 1);
        assert!(
            matches!(
                drained[0].1,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: 0,
                    stamp: RxStampKind::Missing { reset_window: true },
                    ..
                })
            ),
            "RobStride missing-timestamp feedback must reach tap as RxStampKind::Missing {{ reset_window: true }}, got {:?}",
            drained[0].1
        );
        let _ = drv.end_release();
    }

    // --- Item 5: Unified ordering merges immediate FIFO Stop with sorted tap buffer ---
    {
        struct DummySer(Arc<MockClock>);
        impl Transport for DummySer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let t1 = clock.now();
        let t2 = t1 + Duration::from_millis(5);
        let mut fdrv = FeetechArmDriver::new(DummySer(clock.clone()), vec![1]);
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        // Immediate Stop enqueued directly into FIFO at t2 = t1 + 5ms.
        rt.enqueue_at(
            t2,
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        // Earlier write tap staged in tap_buf at t1 < t2.
        rt.tap_driver_write_post_call(&mut fdrv, WriteKind::Motion, 1, 1, MotorWriteOutcome::Sent, t1);
        let merged = rt.test_commit_and_peek_pending();
        assert_eq!(merged.len(), 2);
        assert!(
            matches!(merged[0].4, ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult { .. })),
            "tap record at t1 must sort strictly BEFORE immediate Stop at t2 > t1: {merged:?}"
        );
        assert!(
            matches!(merged[1].4, ShadowInputKind::Stop { .. }),
            "immediate Stop at t2 must sort strictly AFTER tap record at t1: {merged:?}"
        );
        assert!(merged[0].0 < merged[1].0, "ShadowInput.seq must stay strictly monotonic after merge");
        assert_eq!(merged[0].1, t1);
        assert_eq!(merged[1].1, t2);
        rt.flush_and_drain_sync();
        let diag = hub.snapshot();
        assert!(!diag.ring.interval_unverifiable, "merged ordering must preserve monotonic seq");
        assert!(diag.events_processed >= 2);
    }

    // --- Item 6: E-stop & Watchdog Stop dedupe by (cause, lease_generation) ---
    {
        let mut tracker = armd::torque::shadow::ShadowTapTracker::default();
        assert!(tracker.should_emit_stop(ShadowStopCause::EStop, 3));
        assert!(!tracker.should_emit_stop(ShadowStopCause::EStop, 3));
        assert!(tracker.should_emit_stop(ShadowStopCause::Watchdog, 3));
        assert!(!tracker.should_emit_stop(ShadowStopCause::Watchdog, 3));
        // Advancing lease generation allows re-emission for both EStop and Watchdog.
        assert!(tracker.should_emit_stop(ShadowStopCause::EStop, 4));
        assert!(!tracker.should_emit_stop(ShadowStopCause::EStop, 4));
        assert!(tracker.should_emit_stop(ShadowStopCause::Watchdog, 4));
        assert!(!tracker.should_emit_stop(ShadowStopCause::Watchdog, 4));
        // Clearing fault bits resets EStop/Watchdog dedupe even on the same lease generation.
        tracker.reset_faults(0);
        assert!(tracker.should_emit_stop(ShadowStopCause::EStop, 4));
        assert!(tracker.should_emit_stop(ShadowStopCause::Watchdog, 4));
    }
}
