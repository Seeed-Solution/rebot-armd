// TQ-PR4a Revision 2 tests: attempt-scoped dispatch attribution (`Unknown` on unproven/stale/legacy,
// single-source mutual exclusion, FashionStar short-write ambiguity, early rejection before reset).
// Included from `tests/safety/torque_shadow.rs`.

/// R2 Test 1: Early enable rejections on real Damiao, Feetech, FashionStar, and RobStride drivers
/// must NEVER report stale `Sent` bits from a prior attempt; stale/unproven attempts must mark the
/// shadow interval unverifiable instead of crediting comparisons.
#[test]
fn pr4a_r2_early_rejection_before_reset_never_reports_stale_sent_and_marks_unverifiable() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{ArmDriverError, DisableKind, FashionStarArmDriver, TorqueOutcome, TorqueProgress};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::protocol::robstride as rs_wire;
    use armd::torque::shadow_tap::ReleaseTapBuffer;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    let count_sent_and_unknown = |recs: &[ShadowInputKind], dof: usize| -> (Vec<u32>, Vec<u32>) {
        let mut sent = vec![0u32; dof];
        let mut other_non_sent = vec![0u32; dof];
        for r in recs {
            if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            }) = r
            {
                for ch in 0..dof {
                    if target_mask.contains(ch as u8) {
                        match outcomes[ch] {
                            MotorWriteOutcome::Sent => sent[ch] += 1,
                            MotorWriteOutcome::Unknown => other_non_sent[ch] += 1,
                            _ => {}
                        }
                    }
                }
            }
        }
        (sent, other_non_sent)
    };

    // 1a. Real Damiao: Attempt 1 succeeds (`Sent`), then pending disable makes Attempt 2 reject
    //     early at `if self.torque_hs.is_some()` BEFORE reset -> must NOT leak stale `Sent`!
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let mut cfg = build_dm_config(true);
        cfg.damiao_gripper = None;
        let mut drv = build_dm_driver(bus.clone(), &cfg);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t1 + Duration::from_millis(12),
            rx_remaining: 32,
            tx_remaining: 16,
        });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. }) | Ok(TorqueProgress::Done(_))));
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &r1, 7, t1);
        let r1p = if matches!(r1, Ok(TorqueProgress::Pending { .. })) {
            clock.advance(Duration::from_millis(5));
            bus.with(|s| s.push_all_feedback());
            let p = drv.poll_torque_budgeted(clock.now() + Duration::from_millis(10), 32);
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &p, 7, clock.now());
            p
        } else {
            r1
        };
        assert!(matches!(r1p, Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))));
        let _ = drv.end_release();
        rt.flush_and_drain_sync();

        // Start a disable transition so `torque_hs.is_some()` is true, then call `begin_torque(true)`
        // (hits early rejection at `enable.rs:94` BEFORE any reset).
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        bus.with(|s| s.silent_disable = true);
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t2 + Duration::from_millis(12),
            rx_remaining: 32,
            tx_remaining: 16,
        });
        let _ = drv.begin_disable_torque_budgeted(
            DisableKind::DisableProtective {
                reason: armd::driver::DisableProtectiveReason::ProcessExit,
            },
            16,
        );
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(r2.is_err(), "Damiao must reject enable while disable transition is pending: {r2:?}");
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &r2, 7, t2);
        let pending = rt.test_commit_and_peek_pending();
        let kinds: Vec<ShadowInputKind> = pending.iter().map(|p| p.4).collect();
        let (sent, non_sent) = count_sent_and_unknown(&kinds, 7);
        assert_eq!(
            sent,
            vec![0; 7],
            "Damiao early rejection while transition pending must NOT emit stale Sent: sent={sent:?}"
        );
        assert_eq!(
            non_sent,
            vec![1; 7],
            "Damiao stale-attempt rejection must emit Unknown for all axes: non_sent={non_sent:?}"
        );
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
        assert!(
            hub.snapshot().ring.interval_unverifiable,
            "stale-attempt Unknown must mark interval unverifiable"
        );
    }

    // 1b. Real Feetech RT: Attempt 1 dispatches Preseed (`shadow_enable_proven = true`), then
    //     Attempt 2 rejects early on `FEETECH_ENABLE_POSE_UNVERIFIED` -> must NOT leak stale `Sent`!
    {
        struct FtEarly {
            clock: Arc<MockClock>,
            rx: VecDeque<u8>,
        }
        impl FtEarly {
            fn handle_tx(&mut self, data: &[u8]) {
                if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                    let push = |rx: &mut VecDeque<u8>, id: u8, reg: u8, count: usize| {
                        let mut params = vec![0u8; count];
                        if reg == ft_wire::REG_TORQUE_ENABLE && count >= 1 {
                            params[0] = 1;
                        } else if reg == ft_wire::REG_PRESENT_POSITION && count >= 2 {
                            params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                            if count >= 8 {
                                params[6] = 74;
                                params[7] = 30;
                            }
                        }
                        let len = (params.len() + 2) as u8;
                        let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                        pkt.extend_from_slice(&params);
                        let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                        pkt.push(!sum);
                        rx.extend(pkt);
                    };
                    if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                        for &sid in &data[7..data.len() - 1] {
                            push(&mut self.rx, sid, data[5], data[6] as usize);
                        }
                    }
                }
            }
        }
        impl Transport for FtEarly {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.handle_tx(d); Ok(d.len()) }
            fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { self.handle_tx(d); Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_bounded_io(&self) -> bool { true }
            fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> { self.handle_tx(d); Ok(()) }
            fn write_bounded_fenced(&mut self, d: &[u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<(), armd::transport::BoundedIoError> {
                if !check() { return Err(armd::transport::BoundedIoError::Fenced); }
                self.write_bounded(d, dl)
            }
            fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, armd::transport::BoundedIoError> { self.try_read_nonblocking(b) }
            fn read_bounded_fenced(&mut self, b: &mut [u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<usize, armd::transport::BoundedIoError> {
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

        let clock = Arc::new(MockClock::new());
        let mut drv = FeetechArmDriver::new(FtEarly { clock: clock.clone(), rx: VecDeque::new() }, vec![1, 2])
            .with_tx_echo(Some(false))
            .with_calibrated(true);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        let mut states = vec![JointState::default(); 2];
        // Populate valid feedback.
        for seq in 1..=2u64 {
            clock.advance(Duration::from_millis(20));
            let t = clock.now();
            drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: t + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
            let _ = drv.read_joint_states_budgeted(&mut states, t + Duration::from_millis(12), 64);
            let _ = drv.service_post_output();
            let _ = drv.end_release();
        }
        // Attempt 1: Preseed proves wire TX (`shadow_enable_proven = true`), then finishes.
        let mut tap = ReleaseTapBuffer::new();
        clock.advance(Duration::from_millis(20));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 3, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
        let r1 = drv.begin_torque_budgeted(true, 64);
        let _ = drv.service_post_output();
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        for step in 4..=10u64 {
            clock.advance(Duration::from_millis(45));
            let t = clock.now();
            drv.begin_release(ReleaseIo { release_seq: step, tx_cutoff: t + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
            let _ = drv.read_joint_states_budgeted(&mut states, t + Duration::from_millis(12), 64);
            let _ = drv.service_post_output();
            let p = drv.poll_torque_budgeted(t + Duration::from_millis(12), 64);
            tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &p, 2, t);
            let _ = drv.end_release();
            if matches!(p, Ok(TorqueProgress::Done(_))) {
                break;
            }
        }
        let _ = tap.sort_and_drain(|_, _| {});

        // Let feedback expire (> 250ms) so Attempt 2 rejects early on `FEETECH_ENABLE_POSE_UNVERIFIED`!
        clock.advance(Duration::from_millis(400));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 20, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
        let r2 = drv.begin_torque_budgeted(true, 64);
        assert!(r2.is_err(), "Feetech must reject stale-feedback enable: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(
            sent2,
            vec![0, 0],
            "Feetech early rejection must NOT leak previous attempt's Sent bits: sent2={sent2:?} recs2={recs2:?}"
        );
    }

    // 1c. Real FashionStar RT & RobStride RT: Attempt 1 succeeds (`dispatched_mask = 0x3`),
    //     Attempt 2 rejects early on `EstopInhibited` -> must NOT leak stale `Sent`!
    {
        struct FsOk { clock: Arc<MockClock> }
        impl FsOk {
            fn r(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Ok(0) }
            fn w(&mut self, p: &[u8]) -> Result<usize, TransportError> { Ok(p.len()) }
            fn rec(&mut self) -> Result<bool, TransportError> { Ok(true) }
        }
        impl Transport for FsOk {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let abort = Arc::new(AtomicBool::new(false));
        let mut drv = FashionStarArmDriver::new(FsOk { clock: clock.clone() }, vec![1, 2])
            .with_bounded_serial_io(FsOk::r, FsOk::w, FsOk::rec);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
        drv.set_abort_flag(abort.clone());
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 1, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(r1.is_ok());
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        let _ = tap.sort_and_drain(|_, _| {});

        abort.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 2, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "FS must reject on abort: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(sent2, vec![0, 0], "FashionStar early rejection must NOT leak stale Sent: {recs2:?}");
    }

    {
        struct RsOk { clock: Arc<MockClock>, rx: VecDeque<(CanFrame, Instant)> }
        impl CanTransport for RsOk {
            fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> {
                if f.is_extended && ((f.id >> 24) & 0x1F) == 3 {
                    let fb = CanFrame::new_extended(
                        rs_wire::build_feedback_extended_id(2, (f.id & 0xFF) as u8, 0xFD),
                        &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
                    ).unwrap();
                    self.rx.push_back((fb, self.clock.now()));
                }
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.receive_with_rx_time().map(|(f, _)| f) }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx.pop_front().map(|(f, t)| (f, Some(CanRxTime::Monotonic(t)))).ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn flush_is_noop(&self) -> bool { true }
        }
        let clock = Arc::new(MockClock::new());
        let abort = Arc::new(AtomicBool::new(false));
        let mut drv = RobStrideArmDriver::new(RsOk { clock: clock.clone(), rx: VecDeque::new() }, vec![1, 2]);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
        drv.set_abort_flag(abort.clone());
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 1, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(r1.is_ok());
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        let _ = tap.sort_and_drain(|_, _| {});

        abort.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 2, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "RS must reject on abort: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(sent2, vec![0, 0], "RobStride early rejection must NOT leak stale Sent: {recs2:?}");
    }
}

/// R2 Test 2: FashionStar RT short write turns into a deferral (`Pending`), so the shadow contract
/// MUST record `Unknown` for the affected axis (never `Sent`, never silent) and mark the interval
/// unverifiable.
#[test]
fn pr4a_r2_fashionstar_short_write_records_unknown_and_marks_unverifiable() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{FashionStarArmDriver, TorqueProgress};
    use std::sync::atomic::AtomicU64;

    struct FsShort { clock: Arc<MockClock> }
    impl FsShort {
        fn r(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Ok(0) }
        fn w(&mut self, p: &[u8]) -> Result<usize, TransportError> {
            // Short write: fewer bytes than `p.len()` -> `rt_write_packet` sets `partial_write=true`
            // and returns WouldBlock so `rt_service_enable` returns `Ok(Pending)`.
            Ok(p.len().saturating_sub(2).max(1))
        }
        fn rec(&mut self) -> Result<bool, TransportError> { Ok(true) }
    }
    impl Transport for FsShort {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    let clock = Arc::new(MockClock::new());
    let mut drv = FashionStarArmDriver::new(FsShort { clock: clock.clone() }, vec![1, 2])
        .with_bounded_serial_io(FsShort::r, FsShort::w, FsShort::rec);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let cfg = build_dm_config(true);
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::FashionStar, true, Some(clock.clone()));
    let t = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: t + Duration::from_millis(12),
        rx_remaining: 16,
        tx_remaining: 16,
    });
    let res = drv.begin_torque_budgeted(true, 16);
    assert!(matches!(res, Ok(TorqueProgress::Pending { .. })), "FS short write defers as Pending: {res:?}");
    rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, t);
    let pending = rt.test_commit_and_peek_pending();
    let has_axis0_write = pending.iter().any(|(_, _, _, _, k)| {
        matches!(
            k,
            ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            }) if target_mask.contains(0) && outcomes[0] == MotorWriteOutcome::Unknown
        )
    });
    assert!(
        has_axis0_write,
        "FashionStar RT short write must record Unknown for axis 0 (not silent, not Sent): {pending:?}"
    );
    let _ = drv.end_release();
    rt.flush_and_drain_sync();
    assert!(
        hub.snapshot().ring.interval_unverifiable,
        "FashionStar RT short write Unknown must mark interval unverifiable"
    );
}

/// R2 Test 3: Legacy FashionStar and Legacy RobStride enable paths must NOT stage `WriteKind::Enable`
/// (no double counting) and must record `Unknown` only, marking the interval unverifiable.
#[test]
fn pr4a_r2_legacy_fashionstar_and_robstride_record_unknown_only_no_double_count() {
    use armd::driver::FashionStarArmDriver;

    struct FsLegacySer { clock: Arc<MockClock>, fail_on_write: usize, writes: usize }
    impl Transport for FsLegacySer {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
            self.writes += 1;
            if self.fail_on_write > 0 && self.writes == self.fail_on_write {
                return Err(TransportError::Io(std::io::Error::other("injected legacy fs err")));
            }
            Ok(())
        }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    struct RsLegacyCan { clock: Arc<MockClock>, fail_on_tx: usize, txs: usize }
    impl CanTransport for RsLegacyCan {
        fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
            self.txs += 1;
            if self.fail_on_tx > 0 && self.txs == self.fail_on_tx {
                return Err(TransportError::Io(std::io::Error::other("injected legacy rs err")));
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    for fail_at in [0usize, 2usize] {
        // Legacy FashionStar
        {
            let clock = Arc::new(MockClock::new());
            let mut drv = FashionStarArmDriver::new(
                FsLegacySer { clock: clock.clone(), fail_on_write: fail_at, writes: 0 },
                vec![1, 2],
            );
            drv.set_shadow_enabled(true);
            let cfg = build_dm_config(true);
            let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::FashionStar, true, Some(clock.clone()));
            let res = drv.begin_torque(true);
            assert_eq!(res.is_ok(), fail_at == 0);
            // Structural single-source check: legacy FS must NOT stage WriteKind::Enable!
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let n = drv.drain_shadow_observations(&mut buf).copied;
            let staged_en = buf[..n].iter().flatten().filter(|o| {
                matches!(o, ShadowDriverObs::WriteResult { kind: WriteKind::Enable, .. })
            }).count();
            assert_eq!(staged_en, 0, "legacy FashionStar must not stage WriteKind::Enable (double-count hazard)");
            assert_eq!(drv.shadow_ext().unwrap().enable_dispatched_mask(), 0, "legacy FashionStar must not report Sent mask");
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, clock.now());
            rt.flush_and_drain_sync();
            assert!(hub.snapshot().ring.interval_unverifiable, "legacy FashionStar fail_at={fail_at} must mark interval unverifiable");
        }

        // Legacy RobStride
        {
            let clock = Arc::new(MockClock::new());
            let mut drv = RobStrideArmDriver::new(
                RsLegacyCan { clock: clock.clone(), fail_on_tx: fail_at, txs: 0 },
                vec![1, 2],
            );
            drv.set_shadow_enabled(true);
            let cfg = build_dm_config(true);
            let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::RobStride, true, Some(clock.clone()));
            let res = drv.begin_torque(true);
            assert_eq!(res.is_ok(), fail_at == 0);
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let n = drv.drain_shadow_observations(&mut buf).copied;
            let staged_en = buf[..n].iter().flatten().filter(|o| {
                matches!(o, ShadowDriverObs::WriteResult { kind: WriteKind::Enable, .. })
            }).count();
            assert_eq!(staged_en, 0, "legacy RobStride must not stage WriteKind::Enable");
            assert_eq!(drv.shadow_ext().unwrap().enable_dispatched_mask(), 0, "legacy RobStride must not report Sent mask");
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, clock.now());
            rt.flush_and_drain_sync();
            assert!(hub.snapshot().ring.interval_unverifiable, "legacy RobStride fail_at={fail_at} must mark interval unverifiable");
        }
    }
}

/// R2 Test 4: Single-source mutual exclusion — `SimArmDriver` (`stages_own_write_results() == true`)
/// must expose zero post-call enable masks even while an enable handshake is pending.
#[test]
fn pr4a_r2_single_source_sim_exposes_zero_post_call_mask() {
    use armd::driver::TorqueProgress;
    use armd::sim_driver::{SimArmDriver, SimCommand, SimMode, SimState};
    use std::net::UdpSocket;

    let peer = UdpSocket::bind("127.0.0.1:0").expect("bind udp peer");
    peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let addr = peer.local_addr().unwrap().to_string();
    let dof = 3usize;
    let mut sim = std::thread::scope(|scope| {
        let responder = scope.spawn(|| {
            let mut packet = [0u8; 4096];
            let (hello, driver_addr) = loop {
                let (n, driver_addr) = peer.recv_from(&mut packet).unwrap();
                let msg: SimCommand = serde_json::from_slice(&packet[..n]).unwrap();
                if msg.kind == "hello" {
                    break (msg, driver_addr);
                }
            };
            let state = SimState {
                v: 2,
                kind: "state".into(),
                session: 42,
                writer_id: 1,
                hello_nonce: Some(hello.seq),
                seq: 1,
                applied_seq: 0,
                enable_seq: 0,
                modes: vec![SimMode::PosVel; dof],
                mode_seq: vec![0; dof],
                enabled: false,
                q: vec![0.0; dof],
                dq: vec![0.0; dof],
                tau: vec![0.0; dof],
                temp: vec![30.0; dof],
                loads: None,
                t: 0.0,
            };
            peer.send_to(&serde_json::to_vec(&state).unwrap(), driver_addr).unwrap();
        });
        let drv = SimArmDriver::connect(&addr, dof).expect("connect sim");
        responder.join().unwrap();
        drv
    });
    sim.set_shadow_enabled(true);
    assert!(sim.shadow_ext().unwrap().stages_own_write_results());
    let res = sim.begin_torque_budgeted(true, 16);
    assert!(matches!(res, Ok(TorqueProgress::Pending { .. })));
    assert_eq!(
        sim.shadow_ext().unwrap().enable_dispatched_mask(),
        0,
        "SimArmDriver (stages_own_write_results()==true) must never expose post-call enable_dispatched_mask"
    );
    assert_eq!(sim.shadow_ext().unwrap().enable_unproven_mask(), 0);
    assert_eq!(sim.shadow_ext().unwrap().enable_attempt_id(), 0);
}

/// R3 Test 1: Real Damiao RT enable partially dispatches (returns `Pending`), then a subsequent
/// start is rejected early BEFORE attempt reset (production `EnableStart` + start tap flow).
/// Must NEVER re-credit stale `Sent` bits from the pending attempt; must emit `Unknown` and mark
/// the shadow interval unverifiable.
#[test]
fn pr4a_r3_damiao_rejected_start_while_partial_enable_pending_never_credits_stale_sent() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::TorqueProgress;
    use std::sync::atomic::AtomicU64;

    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let mut cfg = build_dm_config(true);
    cfg.damiao_gripper = None;
    let mut drv = build_dm_driver(bus.clone(), &cfg);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_shadow_enabled(true);
    bus.with(|s| s.push_all_feedback());
    let _ = drv.read_joint_states();
    drv.set_torque(true).expect("seed Damiao verified modes");
    drv.set_stopped_disable_gate(pr4a_make_rest_gate(6));
    for _ in 0..4 {
        clock.advance(Duration::from_millis(25));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();
    }
    drv.disable_torque(armd::driver::DisableKind::DisableRequested {
        started_at: clock.now(),
    })
    .expect("disarm after mode seed");
    clock.advance(Duration::from_millis(25));
    bus.with(|s| s.push_all_feedback());
    let _ = drv.read_joint_states();
    drv.set_rt_mode(true);

    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    let t1 = clock.now();
    // Limit TX budget to 2 frames so axes 0..1 transmit CMD_ENABLE and attempt 1 stays Pending
    // with `enable_dispatched_mask() == 0b000_0011` (NOT terminal).
    drv.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: t1 + Duration::from_millis(12),
        rx_remaining: 32,
        tx_remaining: 2,
    });
    let r1 = drv.begin_torque_budgeted(true, 0);
    assert!(
        matches!(r1, Ok(TorqueProgress::Pending { .. })),
        "attempt 1 must remain Pending after partial enable send: {r1:?}"
    );
    let dispatched_1 = drv.shadow_ext().unwrap().enable_dispatched_mask();
    assert_eq!(
        dispatched_1, 0b000_0011,
        "attempt 1 must have partially dispatched axes 0..1 on wire"
    );
    // Production `enable_prepare.rs` sequence for attempt 1:
    rt.enqueue_at(
        t1,
        ShadowInputKind::EnableStart {
            live_op_id: 1,
            enable_deadline_at: drv.shadow_ext().unwrap().active_enable_expires(),
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: false,
        },
    );
    rt.tap_driver_torque_progress_post_call_in_phase(
        &mut drv,
        WriteKind::Enable,
        0,
        &r1,
        7,
        t1,
        armd::torque::shadow_dispatch::ProgressTapPhase::Start,
    );
    let _ = drv.end_release();
    rt.flush_and_drain_sync();
    assert!(!hub.snapshot().ring.interval_unverifiable);

    // Also verify direct `ReleaseTapBuffer::tap_torque_progress_post_call_in_phase(..., Start)`
    // WITHOUT an intervening `EnableStart` reset rejects stale `attempt_id == active_attempt_id`.
    let mut direct_tap = armd::torque::shadow_tap::ReleaseTapBuffer::new();
    direct_tap.tap_torque_progress_post_call_in_phase(
        &drv,
        WriteKind::Enable,
        0,
        &r1,
        7,
        t1,
        armd::torque::shadow_dispatch::ProgressTapPhase::Start,
    );
    let _ = direct_tap.sort_and_drain(|_, _| {});

    // Attempt 2 starts while attempt 1 is STILL pending (never reached Done/Err):
    // Damiao rejects at `if self.torque_hs.is_some()` BEFORE stamping a new attempt id or clearing masks.
    clock.advance(Duration::from_millis(20));
    let t2 = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: t2 + Duration::from_millis(12),
        rx_remaining: 32,
        tx_remaining: 16,
    });
    let r2 = drv.begin_torque_budgeted(true, 16);
    assert!(
        r2.is_err(),
        "second enable start while partial attempt 1 is pending must be rejected: {r2:?}"
    );
    direct_tap.tap_torque_progress_post_call_in_phase(
        &drv,
        WriteKind::Enable,
        0,
        &r2,
        7,
        t2,
        armd::torque::shadow_dispatch::ProgressTapPhase::Start,
    );
    let mut direct_sent = vec![0u32; 7];
    let mut direct_unknown = vec![0u32; 7];
    let _ = direct_tap.sort_and_drain(|_, kind| {
        if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            kind: WriteKind::Enable,
            target_mask,
            outcomes,
            ..
        }) = kind
        {
            for ch in 0..7 {
                if target_mask.contains(ch as u8) {
                    match outcomes[ch] {
                        MotorWriteOutcome::Sent => direct_sent[ch] += 1,
                        MotorWriteOutcome::Unknown => direct_unknown[ch] += 1,
                        _ => {}
                    }
                }
            }
        }
    });
    assert_eq!(direct_sent, vec![0; 7], "direct Start tap without EnableStart reset must NOT emit stale Sent");
    assert_eq!(direct_unknown, vec![1; 7], "direct Start tap without fresh attempt stamp must emit Unknown");

    // Exact production `enable_prepare.rs:719-737` sequence: EnableStart resets active tracking,
    // then the explicit Start tap runs on the rejected result.
    rt.enqueue_at(
        t2,
        ShadowInputKind::EnableStart {
            live_op_id: 2,
            enable_deadline_at: None,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: false,
        },
    );
    rt.tap_driver_torque_progress_post_call_in_phase(
        &mut drv,
        WriteKind::Enable,
        0,
        &r2,
        7,
        t2,
        armd::torque::shadow_dispatch::ProgressTapPhase::Start,
    );
    let pending = rt.test_commit_and_peek_pending();
    let mut sent = vec![0u32; 7];
    let mut unknown = vec![0u32; 7];
    for (_, _, _, _, kind) in &pending {
        if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            kind: WriteKind::Enable,
            target_mask,
            outcomes,
            ..
        }) = kind
        {
            for ch in 0..7 {
                if target_mask.contains(ch as u8) {
                    match outcomes[ch] {
                        MotorWriteOutcome::Sent => sent[ch] += 1,
                        MotorWriteOutcome::Unknown => unknown[ch] += 1,
                        _ => {}
                    }
                }
            }
        }
    }
    assert_eq!(
        sent,
        vec![0; 7],
        "rejected start while partial enable is pending must NEVER credit stale Sent: sent={sent:?}"
    );
    assert_eq!(
        unknown,
        vec![1; 7],
        "rejected start without fresh attempt stamp must record Unknown for all axes: unknown={unknown:?}"
    );
    let _ = drv.end_release();
    rt.flush_and_drain_sync();
    assert!(
        hub.snapshot().ring.interval_unverifiable,
        "Unknown from rejected start must mark interval unverifiable"
    );
}

/// R3 Test 2: Legacy Feetech `legacy_write_all` writes a non-empty prefix and then returns an error
/// (`WouldBlock` or `Io(BrokenPipe)`). Transport behavior stays unchanged, and the staged enable
/// write result MUST record `MotorWriteOutcome::Unknown` (with `ambiguous_gap: true`) so the
/// comparator marks the interval unverifiable instead of entering comparison.
#[test]
fn pr4a_r3_legacy_feetech_prefix_write_error_stages_unknown_and_marks_unverifiable() {
    use armd::protocol::feetech as ft_wire;
    use armd::torque::shadow::ShadowEventKind;
    use armd::transport::{DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct PrefixFailFtBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        fail_with_would_block: bool,
        prefix_written: Arc<AtomicUsize>,
        torque_enable_write_calls: usize,
    }
    impl PrefixFailFtBus {
        fn respond_read(&mut self, data: &[u8]) {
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
    impl Transport for PrefixFailFtBus {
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
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            let is_torque_enable = d.len() >= 7
                && d[0] == 0xFF
                && d[1] == 0xFF
                && d[4] == ft_wire::INST_WRITE
                && d[5] == ft_wire::REG_TORQUE_ENABLE
                && d[6] == 1;
            if is_torque_enable && self.torque_enable_write_calls == 0 {
                self.torque_enable_write_calls = 1;
                let prefix = 3.min(d.len());
                self.prefix_written.fetch_add(prefix, Ordering::SeqCst);
                return Ok(prefix);
            }
            if self.torque_enable_write_calls == 1 {
                self.torque_enable_write_calls = 2;
                return if self.fail_with_would_block {
                    Err(TransportError::WouldBlock)
                } else {
                    Err(TransportError::Io(std::io::Error::new(
                        std::io::ErrorKind::BrokenPipe,
                        "serial cable unplugged mid-frame",
                    )))
                };
            }
            self.respond_read(d);
            Ok(d.len())
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
    }

    for fail_with_would_block in [true, false] {
        let clock = Arc::new(MockClock::new());
        let prefix_written = Arc::new(AtomicUsize::new(0));
        let mut drv = FeetechArmDriver::new(
            PrefixFailFtBus {
                clock: clock.clone(),
                rx: VecDeque::new(),
                fail_with_would_block,
                prefix_written: prefix_written.clone(),
                torque_enable_write_calls: 0,
            },
            vec![1, 2],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        drv.set_shadow_enabled(true);
        let _ = drv.read_joint_states().expect("initial legacy Feetech feedback");

        let cfg = build_feetech_6dof_config(true);
        let (mut rt, hub) = ShadowRuntime::new_with_hub(
            &cfg,
            true,
            VendorKind::Feetech,
            true,
            Some(clock.clone()),
        );
        let now = clock.now();
        rt.enqueue_at(
            now,
            ShadowInputKind::EnableStart {
                live_op_id: 1,
                enable_deadline_at: None,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: false,
            },
        );
        let res = drv.set_torque(true);
        assert!(
            res.is_err(),
            "legacy Feetech set_torque(true) must fail after prefix write error (would_block={fail_with_would_block})"
        );
        assert_eq!(
            prefix_written.load(Ordering::SeqCst),
            3,
            "transport write_all must preserve prefix write before error"
        );
        rt.drain_from_driver(&mut drv);
        let pending = rt.test_commit_and_peek_pending();
        let enable_writes: Vec<_> = pending
            .iter()
            .filter_map(|(_, _, _, _, kind)| match kind {
                ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                    kind: WriteKind::Enable,
                    target_mask,
                    outcomes,
                    ambiguous_gap,
                    ..
                }) => Some((*target_mask, *outcomes, *ambiguous_gap)),
                _ => None,
            })
            .collect();
        assert_eq!(enable_writes.len(), 1, "expected 1 staged Enable write result");
        let (mask, outcomes, ambig_gap) = enable_writes[0];
        assert!(mask.contains(0));
        assert_eq!(
            outcomes[0],
            MotorWriteOutcome::Unknown,
            "legacy_write_all error after prefix write must stage Unknown (would_block={fail_with_would_block}), got {:?}",
            outcomes[0]
        );
        assert!(ambig_gap, "legacy_write_all unproven write must set ambiguous_gap=true");
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert!(
            snap.ring.interval_unverifiable,
            "Unknown staged from legacy Feetech must mark interval unverifiable"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::WriteEnable)
                .comparisons,
            0,
            "unproven legacy Feetech write must NOT enter comparison"
        );
    }
}

/// R3 Test 3: `scripts/gen_v166_parity_fixture.sh` must be pinned to `v1.6.6` (`9eceb2df`) and
/// reject non-v1.6.6 ref arguments with exit code 2 before touching git or the fixture.
#[test]
fn pr4a_r3_gen_v166_parity_fixture_script_rejects_other_refs() {
    let manifest_dir = env!("CARGO_MANIFEST_DIR");
    let script = std::path::Path::new(manifest_dir).join("scripts/gen_v166_parity_fixture.sh");
    for bad_ref in ["v0.0.0-not-v166", "HEAD"] {
        let out = std::process::Command::new("bash")
            .arg(&script)
            .arg(bad_ref)
            .output()
            .expect("run gen_v166_parity_fixture.sh with non-v1.6.6 ref");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert_eq!(
            out.status.code(),
            Some(2),
            "script must reject ref {bad_ref:?} with exit code 2 (got {:?}, stderr={stderr})",
            out.status.code()
        );
        assert!(
            stderr.contains("v1.6.6") && stderr.contains("9eceb2df"),
            "script rejection stderr for {bad_ref:?} must state pinned v1.6.6 / 9eceb2df: {stderr}"
        );
    }
}
