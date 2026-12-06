// =========================================================================
// PR4a-2 step 2 — Resumable backlog storage, partial drain, N1-N4, size assert
// =========================================================================

#[test]
fn pr4a2_step2_tap_slot_size_assert_and_preallocation() {
    use armd::torque::shadow::{ShadowRuntime, MAX_TAP_SLOT_BYTES};
    use armd::torque::shadow_tap::{OrderedTapRecord, RELEASE_TAP_BUF_CAP};
    use armd::torque::VendorKind;

    assert_eq!(RELEASE_TAP_BUF_CAP, 1024);
    assert_eq!(MAX_TAP_SLOT_BYTES, 192);
    assert!(
        std::mem::size_of::<Option<OrderedTapRecord>>() <= 192,
        "Option<OrderedTapRecord> size {} must be <= 192 B",
        std::mem::size_of::<Option<OrderedTapRecord>>()
    );
    let cfg = build_dm_config(true);
    let (rt, _hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, None);
    assert_eq!(rt.test_tap_allocated_capacity(), 1024);
    let (rt_off, _hub_off) =
        ShadowRuntime::new_with_hub(&cfg, false, VendorKind::Feetech, true, None);
    assert_eq!(rt_off.test_tap_allocated_capacity(), 0);
}

#[test]
fn pr4a2_step2_partial_drain_ring_cursor_seal_hook_and_drivers() {
    use armd::driver::{
        ArmDriver, DisableKind, DisableProtectiveReason, FashionStarArmDriver, FeetechArmDriver,
        RobStrideArmDriver, ShadowExt,
    };
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowDriverStaging, ShadowOverflowAtomics, DRIVER_SHADOW_STAGING_CAP,
    };
    use armd::torque::WriteKind;
    use armd::transport::{CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, Transport, TransportError};
    use std::collections::VecDeque;
    use std::sync::atomic::Ordering;

    // 1. Direct ShadowDriverStaging partial drain, wrap-around, undrained claim by copied count,
    //    and deferred push-overflow dropped reporting strictly once remaining == 0.
    {
        let ov = Arc::new(ShadowOverflowAtomics::new());
        let mut st = ShadowDriverStaging::new(true);
        st.attach_overflow(Some(Arc::clone(&ov)));
        let t0 = Instant::now();
        for ms in 0..(DRIVER_SHADOW_STAGING_CAP as u64 + 5) {
            st.push(ShadowDriverObs::SerialTimeout {
                device: (ms & 0xFF) as u8,
                now: t0 + Duration::from_millis(ms),
            });
        }
        assert_eq!(st.len(), DRIVER_SHADOW_STAGING_CAP);
        assert_eq!(st.dropped(), 5);

        let mut chunk = [None; 3];
        let d1 = st.drain_into(&mut chunk);
        assert_eq!(d1.copied, 3);
        assert_eq!(d1.remaining, DRIVER_SHADOW_STAGING_CAP - 3);
        assert!(d1.has_remaining());
        assert_eq!(d1.dropped, 0, "dropped must stay 0 while remaining > 0");
        assert!(matches!(chunk[0], Some(ShadowDriverObs::SerialTimeout { device: 0, .. })));
        assert!(matches!(chunk[2], Some(ShadowDriverObs::SerialTimeout { device: 2, .. })));

        // Ring wrap-around: pushing 2 new items fills the freed prefix slots without overwriting suffix.
        for ms in 2000..2002u64 {
            st.push(ShadowDriverObs::SerialTimeout {
                device: (ms - 2000 + 99) as u8,
                now: t0 + Duration::from_millis(ms),
            });
        }
        assert_eq!(st.len(), DRIVER_SHADOW_STAGING_CAP - 1);

        // Drain the rest to empty; dropped == 5 reports ONLY on the final empty drain!
        let mut rest = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let d2 = st.drain_into(&mut rest);
        assert_eq!(d2.copied, DRIVER_SHADOW_STAGING_CAP - 1);
        assert_eq!(d2.remaining, 0);
        assert!(!d2.has_remaining());
        assert_eq!(d2.dropped, 5);
        assert!(matches!(rest[0], Some(ShadowDriverObs::SerialTimeout { device: 3, .. })));
        assert!(matches!(
            rest[d2.copied - 1],
            Some(ShadowDriverObs::SerialTimeout { device: 100, .. })
        ));
        assert_eq!(ov.short_staging_drain_dropped.load(Ordering::Relaxed), 0);
        assert_eq!(ov.short_staging_drain_events.load(Ordering::Relaxed), 0);
    }

    // 2. Feetech (SO) `seal_pending_shadow_disable_batch(captured_at)` + partial drain + ZeroOffset forwarding + O(1) discard.
    {
        struct DummySer(Arc<MockClock>);
        impl Transport for DummySer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                self.0.advance(Duration::from_millis(50));
                Err(TransportError::Timeout)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let mut fdrv = FeetechArmDriver::new(DummySer(clock.clone()), vec![1, 2]);
        fdrv.set_shadow_enabled(true);
        let before_op = clock.now();
        let _ = fdrv.begin_disable_torque(DisableKind::DisableProtective {
            reason: DisableProtectiveReason::ProcessExit,
        });
        let after_op = clock.now();
        assert!(fdrv.staged_shadow_len() >= 1);
        // Calling seal again after producer-boundary sealing is an idempotent no-op.
        let later_seal_ts = clock.now() + Duration::from_millis(77);
        fdrv.seal_pending_shadow_disable_batch(later_seal_ts);
        // Advance clock AFTER sealing so drain must preserve the producer-boundary timestamp.
        clock.advance(Duration::from_millis(500));
        let mut one = [None; 1];
        let mut found_sealed_ts = false;
        loop {
            let d = fdrv.drain_shadow_observations(&mut one);
            if d.copied == 1 {
                if let Some(ShadowDriverObs::WriteResult {
                    kind: WriteKind::DisableProtective,
                    write_done,
                    now,
                    ..
                }) = one[0].take()
                {
                    assert!(
                        write_done >= before_op && write_done <= after_op && now == write_done,
                        "sealed batch must keep producer-boundary timestamp ({before_op:?}..={after_op:?}), got {write_done:?}/{now:?}"
                    );
                    found_sealed_ts = true;
                }
            }
            if !d.has_remaining() {
                break;
            }
        }
        assert!(found_sealed_ts, "Feetech sealed disable batch must drain via partial 1-slot drain");

        // ZeroOffsetDriver forwarding for seal + partial drain + discard.
        let mut zdrv = ZeroOffsetDriver::new(Box::new(fdrv), &[0.1, -0.2]);
        zdrv.set_shadow_enabled(true);
        let _ = zdrv.begin_disable_torque(DisableKind::DisableProtective {
            reason: DisableProtectiveReason::ProcessExit,
        });
        assert!(zdrv.staged_shadow_len() >= 1);
        let (disc_u, disc_d) = zdrv.discard_shadow_observations();
        assert!(disc_u >= 1 && disc_d == 0);
        assert_eq!(zdrv.staged_shadow_len(), 0);
        assert!(!zdrv.has_staged_shadow_work());
    }

    // 3. Damiao (DM) partial 1-record drain + O(1) discard.
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let mut ddrv = build_dm_driver(bus.clone(), &cfg);
        ddrv.set_shadow_enabled(true);
        let mut init_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let _ = ddrv.drain_shadow_observations(&mut init_buf);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = ddrv.read_joint_states();
        let total = ddrv.staged_shadow_len();
        assert!(total >= 7);
        let mut one = [None; 1];
        let d1 = ddrv.drain_shadow_observations(&mut one);
        assert_eq!(d1.copied, 1);
        assert_eq!(d1.remaining, total - 1);
        assert_eq!(d1.dropped, 0);
        let (disc_u, disc_d) = ddrv.discard_shadow_observations();
        assert_eq!(disc_u as usize, total - 1);
        assert_eq!(disc_d, 0);
        assert_eq!(ddrv.staged_shadow_len(), 0);
    }

    // 4. FashionStar (FS), RobStride (RS), and SimArmDriver partial drain + discard contract.
    {
        struct DummyFs(Arc<MockClock>);
        impl Transport for DummyFs {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                self.0.advance(Duration::from_millis(50));
                Err(TransportError::Timeout)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let mut fs = FashionStarArmDriver::new(DummyFs(clock.clone()), vec![1, 2]);
        fs.set_shadow_enabled(true);
        let _ = fs.read_joint_states();
        let fs_len = fs.staged_shadow_len();
        if fs_len > 0 {
            let (u, _) = fs.discard_shadow_observations();
            assert_eq!(u as usize, fs_len);
            assert_eq!(fs.staged_shadow_len(), 0);
        }

        struct DummyRsCan(Arc<MockClock>, VecDeque<(CanFrame, Option<CanRxTime>)>);
        impl CanTransport for DummyRsCan {
            fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> { Ok(()) }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.receive_with_rx_time().map(|(f, _)| f)
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.1.pop_front().ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let mut q = VecDeque::new();
        for id in 1..=3u8 {
            q.push_back((
                CanFrame::new_extended((2u32 << 24) | ((id as u32) << 8) | 0xFD, &[0; 8]).unwrap(),
                None,
            ));
        }
        let mut rs = RobStrideArmDriver::new(DummyRsCan(clock.clone(), q), vec![1, 2, 3]);
        rs.set_shadow_enabled(true);
        let _ = rs.read_joint_states();
        assert_eq!(rs.staged_shadow_len(), 3);
        let mut one = [None; 1];
        let r1 = rs.drain_shadow_observations(&mut one);
        assert_eq!((r1.copied, r1.remaining, r1.dropped), (1, 2, 0));
        let (ru, rd) = rs.discard_shadow_observations();
        assert_eq!((ru, rd), (2, 0));
        assert_eq!(rs.staged_shadow_len(), 0);

        // Default trait (`NoExt`) returns empty partial drain and (0, 0) discard.
        struct BareDrv;
        impl ArmDriver for BareDrv {
            fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> { Ok(vec![]) }
            fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn is_enabled(&self) -> bool { false }
        }
        let mut bare_obj: Box<dyn ArmDriver> = Box::new(BareDrv);
        let b1 = bare_obj.shadow_mut().drain_shadow_observations(&mut one);
        assert_eq!((b1.copied, b1.remaining, b1.dropped), (0, 0, 0));
        assert_eq!(bare_obj.shadow_mut().discard_shadow_observations(), (0, 0));
        assert_eq!(bare_obj.shadow().staged_shadow_len(), 0);
        assert!(!bare_obj.shadow().has_staged_shadow_work());
    }
}

#[test]
fn pr4a2_step2_incremental_insertion_stable_ties_unit_accounting_and_n3_n4() {
    use armd::torque::shadow::{ShadowDriverObs, ShadowInputKind, ShadowRuntime};
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::{TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    let t0 = clock.now();

    // 1. Ordered append costs exactly 1 unit via tail fast path; reduction costs 1 unit each.
    rt.test_push_tap_record(
        t0 + Duration::from_millis(10),
        ORDER_RANK_NORMAL,
        1,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 0,
            now: t0 + Duration::from_millis(10),
        }),
        DispatchAttribution::PerAxis,
    );
    rt.test_push_tap_record(
        t0 + Duration::from_millis(20),
        ORDER_RANK_NORMAL,
        2,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 1,
            now: t0 + Duration::from_millis(20),
        }),
        DispatchAttribution::Batch,
    );
    // Spend 1 unit: admits record 1 (tail fast path -> completed in 1 unit), does NOT reduce because
    // tap lane still has record 2 (N4!).
    let p1 = rt.service_backlog_slot(None, 1, None, || clock.now());
    assert_eq!(p1.units_used, 1);
    assert_eq!(p1.tap_records_admitted, 1);
    assert_eq!(p1.insertions_completed, 1);
    assert_eq!(p1.records_reduced, 0, "N4: must not reduce while tap lane is non-empty");
    assert!(!rt.can_reduce_pending(None));

    // Spend 1 unit: admits record 2 (tail fast path -> completed in 1 unit), still 0 reduced due to budget=1.
    let p2 = rt.service_backlog_slot(None, 1, None, || clock.now());
    assert_eq!(p2.units_used, 1);
    assert_eq!(p2.tap_records_admitted, 1);
    assert_eq!(p2.insertions_completed, 1);
    assert_eq!(p2.records_reduced, 0);
    assert!(rt.can_reduce_pending(None));

    // 2. Stable ties + out-of-order interrupted insertion + attempt attribution preserved across pauses.
    // Push two identical-key records at t0+10ms (tie with existing t0+10ms, seq=1) with distinct devices & attributions.
    rt.test_push_tap_record(
        t0 + Duration::from_millis(10),
        ORDER_RANK_NORMAL,
        1,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 10,
            now: t0 + Duration::from_millis(10),
        }),
        DispatchAttribution::Batch,
    );
    rt.test_push_tap_record(
        t0 + Duration::from_millis(10),
        ORDER_RANK_NORMAL,
        1,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 11,
            now: t0 + Duration::from_millis(10),
        }),
        DispatchAttribution::PerAxis,
    );

    // 1 unit admits device=10 out-of-order -> pauses mid-insertion!
    let p3 = rt.service_backlog_slot(None, 1, None, || clock.now());
    assert_eq!(p3.units_used, 1);
    assert_eq!(p3.tap_records_admitted, 1);
    assert_eq!(p3.insertions_completed, 0);
    assert_eq!(p3.records_reduced, 0);
    assert!(rt.has_pending_insertion());
    // N4: bounded flush MUST NOT reduce while an insertion is in progress.
    assert_eq!(rt.flush_deferred_steps_bounded(64, None, || clock.now()), 0);
    assert!(rt.has_pending_insertion());

    // Step 1 unit at a time until both tied records finish inserting (still blocked from reducing until tap is empty).
    let mut safety_guard = 0;
    while rt.has_pending_insertion() || !rt.can_reduce_pending(None) {
        let p = rt.service_backlog_slot(None, 1, None, || clock.now());
        assert_eq!(p.units_used, 1);
        assert_eq!(p.records_reduced, 0, "N4: must not reduce before lanes empty and insertion complete");
        safety_guard += 1;
        assert!(safety_guard < 32);
    }

    let pending = rt.test_peek_pending_with_attribution();
    assert_eq!(pending.len(), 4);
    // Strict monotonic seqs [1, 2, 3, 4], exact stable tie order [dev 0, dev 10, dev 11, dev 1] + attribution preserved!
    let seqs: Vec<u64> = pending.iter().map(|p| p.0).collect();
    assert_eq!(seqs, vec![1, 2, 3, 4]);
    let devs_and_attr: Vec<(u8, DispatchAttribution)> = pending
        .iter()
        .map(|p| match p.4 {
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { device, .. }) => (device, p.5),
            other => panic!("unexpected pending kind: {other:?}"),
        })
        .collect();
    assert_eq!(
        devs_and_attr,
        vec![
            (0, DispatchAttribution::PerAxis),
            (10, DispatchAttribution::Batch),
            (11, DispatchAttribution::PerAxis),
            (1, DispatchAttribution::Batch),
        ]
    );

    // 3. N3: Reduce first 2 items, then insert a newly visible item whose timestamp (t0+5ms) is
    //    EARLIER than the already-reduced prefix (t0+10ms). Must sort at front of pending with a
    //    later seq (> reduced prefix) and MUST NOT create any loss boundary!
    let pr = rt.service_backlog_slot(None, 2, None, || clock.now());
    assert_eq!(pr.records_reduced, 2);
    rt.test_push_tap_record(
        t0 + Duration::from_millis(5),
        ORDER_RANK_NORMAL,
        99,
        ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: false,
        },
        DispatchAttribution::PerAxis,
    );
    let p_n3 = rt.service_backlog_slot(None, 16, None, || clock.now());
    assert_eq!(p_n3.tap_records_admitted, 1);
    assert_eq!(p_n3.records_reduced, 3);
    hub.drain_now();
    let snap = hub.snapshot();
    assert!(
        !snap.ring.interval_unverifiable,
        "N3: earlier key than reduced prefix must NOT latch unverifiable: {snap:?}"
    );
    assert_eq!(snap.ring.first_unverifiable_seq, None);
    assert_eq!(snap.events_processed, 5);
}

#[test]
fn pr4a2_step2_n2_finish_pending_insertion_on_flush_retire_and_handback() {
    use armd::torque::shadow::{ShadowDriverObs, ShadowInputKind, ShadowOwner, ShadowRuntime};
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::VendorKind;

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let t0 = clock.now();

    // Helper: create a runtime paused mid-insertion at pos=1 (out-of-order t0+5ms inserting before t0+10ms, t0+20ms).
    let make_paused_rt = || {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.enqueue_at(
            t0 + Duration::from_millis(10),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 1,
                now: t0 + Duration::from_millis(10),
            }),
        );
        rt.enqueue_at(
            t0 + Duration::from_millis(20),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 2,
                now: t0 + Duration::from_millis(20),
            }),
        );
        rt.test_push_tap_record(
            t0 + Duration::from_millis(5),
            ORDER_RANK_NORMAL,
            3,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(5),
            }),
            DispatchAttribution::PerAxis,
        );
        // 2 units: unit 1 admits out-of-order (Shift @ pos=2), unit 2 shifts pos=2 -> pauses at Compare @ pos=1!
        let p = rt.service_backlog_slot(None, 2, None, || clock.now());
        assert_eq!(p.units_used, 2);
        assert!(rt.has_pending_insertion(), "runtime must be paused mid-insertion");
        (rt, hub)
    };

    // A. Unbounded flush (`flush_deferred_steps`) restores ring and processes all 3 records cleanly.
    {
        let (mut rt, hub) = make_paused_rt();
        rt.flush_deferred_steps();
        assert!(!rt.has_pending_insertion());
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable, "flush after pause must stay clean: {snap:?}");
        assert_eq!(snap.events_processed, 3);
    }

    // B. Retirement (`ShadowRuntime::drop`) calls `finish_pending_insertion()` before snapshotting
    //    `RetiredTailMeta`, so the hub rebuilds & flushes all 3 records cleanly with zero corruption.
    {
        let (rt, hub) = make_paused_rt();
        drop(rt);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable, "retire after pause must stay clean: {snap:?}");
        assert_eq!(snap.events_processed, 3);
    }

    // C. Handback receiver sequence (`finish_pending_insertion` + `flush_deferred_steps` + `set_owner(Legacy)`).
    {
        let (mut rt, hub) = make_paused_rt();
        rt.set_owner(ShadowOwner::Executor);
        rt.finish_pending_insertion();
        assert!(!rt.has_pending_insertion());
        let peek = rt.test_peek_pending_with_attribution();
        let seqs: Vec<u64> = peek.iter().map(|p| p.0).collect();
        let devs: Vec<u8> = peek
            .iter()
            .map(|p| match p.4 {
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { device, .. }) => device,
                other => panic!("unexpected kind: {other:?}"),
            })
            .collect();
        assert_eq!(seqs, vec![1, 2, 3], "restored ring must preserve monotonic seq");
        assert_eq!(devs, vec![0, 1, 2], "restored ring must preserve key order");
        rt.flush_deferred_steps();
        rt.set_owner(ShadowOwner::Legacy);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable);
        assert_eq!(snap.owner, ShadowOwner::Legacy);
        assert_eq!(snap.events_processed, 3);
    }
}

#[test]
fn pr4a2_step2_n1_o1_cap_discard_age_and_count_survives_remount_and_freezes_cursors() {
    use armd::driver::{ArmDriver, ShadowExt};
    use armd::torque::shadow::{
        LiveBootSync, ShadowDriverObs, ShadowInputKind, ShadowRuntime,
        SHADOW_BACKLOG_MAX_AGE_RELEASES, SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::{TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let t0 = clock.now();

    // Case 1: Age cap (128 releases) triggers on a ZERO-unit release, while paused mid-insertion,
    // resets bindings, freezes all four seen_*_seq cursors, discards driver staging, survives remount.
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let bus = FakeCan::new(clock.clone());
        let mut drv = build_dm_driver(bus.clone(), &cfg);
        drv.set_shadow_enabled(true);
        drv.attach_shadow_overflow(Some(Arc::clone(rt.overflow_atomics())));

        // First process 2 clean records (seqs 1, 2) so cutoff starts at seq 3!
        for i in 0..2u64 {
            rt.enqueue_at(
                t0 + Duration::from_millis(i),
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: i as u8,
                    now: t0 + Duration::from_millis(i),
                }),
            );
        }
        rt.flush_and_drain_sync();
        assert_eq!(hub.snapshot().events_processed, 2);

        // Seed active bindings + non-zero seen_*_seq cursors.
        rt.test_seed_active_bindings();
        assert_eq!(rt.test_has_active_bindings(), (true, true, true));
        rt.test_set_seen_history_seqs(17, 23, 31, 41);

        // Stage records in driver + pending + tap, and pause mid-insertion at pos=0!
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();
        assert!(drv.staged_shadow_len() >= 7);
        rt.enqueue_at(
            t0 + Duration::from_millis(50),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 5,
                now: t0 + Duration::from_millis(50),
            }),
        );
        rt.test_push_tap_record(
            t0 + Duration::from_millis(10),
            ORDER_RANK_NORMAL,
            99,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 4,
                now: t0 + Duration::from_millis(10),
            }),
            DispatchAttribution::PerAxis,
        );
        // Spend 2 units (admit tap record -> Shift -> paused at pos=0 with carry_seq=3) without draining driver!
        // First drain driver? No, service_backlog_slot drains driver first, so pause directly via admit_ordered_input_incremental:
        let completed = rt.admit_ordered_input_incremental(
            t0 + Duration::from_millis(40),
            ORDER_RANK_NORMAL,
            77,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 3,
                now: t0 + Duration::from_millis(40),
            }),
            DispatchAttribution::PerAxis,
        );
        assert!(!completed);
        assert!(rt.has_pending_insertion());

        // Advance 128 releases of backlog age (record captured at epoch 0 -> epoch 128 has age 128).
        for _ in 0..SHADOW_BACKLOG_MAX_AGE_RELEASES {
            rt.note_release_boundary(drv.staged_shadow_len());
        }
        assert_eq!(rt.backlog_age_releases(), SHADOW_BACKLOG_MAX_AGE_RELEASES);

        // Zero-unit release triggers O(1) cap discard!
        let prog = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 0, None, || clock.now());
        assert!(prog.cap_discarded, "zero-unit release at age=128 must trigger O(1) cap discard");
        assert_eq!(prog.units_used, 0);
        assert!(rt.is_session_discarded());
        assert!(!rt.is_enabled());
        assert!(!rt.has_pending_insertion());
        assert_eq!(rt.pending_len(), 0);
        assert_eq!(drv.staged_shadow_len(), 0, "driver staging must be discarded in O(1)");
        assert_eq!(
            rt.test_has_active_bindings(),
            (false, false, false),
            "N1: enable/disable/park bindings must reset to inactive defaults"
        );
        assert_eq!(
            rt.test_seen_history_seqs(),
            (17, 23, 31, 41),
            "N1: all four seen_*_seq history cursors must remain frozen"
        );

        // Live op ID tracking continues unaffected.
        let id1 = rt.alloc_live_op_id();
        let id2 = rt.alloc_live_op_id();
        assert_eq!(id2, id1 + 1);

        // Further capture and reduction are permanently disabled for this session.
        rt.enqueue_at(
            t0 + Duration::from_millis(100),
            ShadowInputKind::Release {
                release_seq: 999,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: false,
            },
        );
        assert_eq!(rt.pending_len(), 0);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(snap.enabled, "diagnostics must keep enabled=true while reporting unverifiable");
        assert!(snap.ring.interval_unverifiable);
        assert_eq!(snap.ring.first_unverifiable_seq, Some(3));
        assert!(snap.ring.staging_dropped_records >= 8);

        // Latch survives driver remount (`reinit_for_driver_synced`).
        rt.reinit_for_driver_synced(&cfg, VendorKind::Feetech, Some(clock.clone()), LiveBootSync::default());
        assert!(rt.is_session_discarded());
        assert!(!rt.is_enabled());
        rt.enqueue_at(
            t0 + Duration::from_millis(200),
            ShadowInputKind::Release {
                release_seq: 1000,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: false,
            },
        );
        assert_eq!(rt.pending_len(), 0);
        hub.drain_now();
        let snap_after = hub.snapshot();
        assert!(snap_after.ring.interval_unverifiable, "N1 latch must survive driver remount");
        assert_eq!(snap_after.ring.first_unverifiable_seq, Some(3));
        assert_eq!(snap_after.ring.driver_staging_undrained_at_exit, 0);
    }

    // Case 2: Record count cap (1,024 outstanding records across lanes) triggers O(1) discard immediately.
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        for i in 0..(SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS as u64) {
            rt.test_push_tap_record(
                t0 + Duration::from_millis(i),
                ORDER_RANK_NORMAL,
                i + 1,
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: 0,
                    now: t0 + Duration::from_millis(i),
                }),
                DispatchAttribution::PerAxis,
            );
        }
        assert_eq!(rt.outstanding_backlog_len(0), SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS);
        let prog = rt.service_backlog_slot(None, 64, None, || clock.now());
        assert!(prog.cap_discarded);
        assert!(rt.is_session_discarded());
        assert_eq!(rt.pending_len(), 0);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(snap.ring.interval_unverifiable);
        assert_eq!(snap.ring.staging_dropped_records, SHADOW_BACKLOG_MAX_OUTSTANDING_RECORDS as u64);
    }
}

#[test]
fn pr4a2_step2_partial_drain_push_overflow_and_tap_overflow_loss_boundaries() {
    use armd::driver::ArmDriver;
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowDriverStaging, ShadowInputKind, ShadowRuntime,
        DRIVER_SHADOW_STAGING_CAP,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::{ORDER_RANK_NORMAL, RELEASE_TAP_BUF_CAP};
    use armd::torque::{StopKind, TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let t0 = clock.now();

    // 1. Tap buffer overflow (> 1,024 slots): partial incremental tap drain retains `dropped` and
    //    `first_suffix_drop_key` until the final tap record is admitted, cutting off strictly at
    //    the dropped key while keeping earlier records verifiable!
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        // Queue 3 kept records at t0+10, t0+20, t0+30, plus fill remaining 1021 slots at t0+40..1060,
        // then push 2 overflow records at t0+25 (earlier than t0+30!) and t0+2000.
        // `first_suffix_drop_key` must be t0+25 so t0+10 and t0+20 remain verifiable while t0+30+ are cut off.
        rt.test_push_tap_record(
            t0 + Duration::from_millis(10),
            ORDER_RANK_NORMAL,
            1,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(10),
            }),
            DispatchAttribution::PerAxis,
        );
        rt.test_push_tap_record(
            t0 + Duration::from_millis(20),
            ORDER_RANK_NORMAL,
            2,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(20),
            }),
            DispatchAttribution::PerAxis,
        );
        for i in 2..RELEASE_TAP_BUF_CAP {
            let ms = 30 + (i as u64);
            rt.test_push_tap_record(
                t0 + Duration::from_millis(ms),
                ORDER_RANK_NORMAL,
                (i + 1) as u64,
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: 0,
                    now: t0 + Duration::from_millis(ms),
                }),
                DispatchAttribution::PerAxis,
            );
        }
        // Overflow record at t0+25ms -> sets first_suffix_drop_key = (t0+25ms, 0, 2000).
        rt.test_push_tap_record(
            t0 + Duration::from_millis(25),
            ORDER_RANK_NORMAL,
            2000,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(25),
            }),
            DispatchAttribution::PerAxis,
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert!(snap.ring.interval_unverifiable);
        assert_eq!(snap.ring.first_unverifiable_seq, Some(3), "cutoff must land at t0+30ms (seq=3) after t0+10,20ms: {snap:?}");
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            2,
            "first 2 records strictly before dropped t0+25ms remain verifiable: {snap:?}"
        );
    }

    // 2. Partial driver drain via `service_backlog_slot` with a mock staging driver:
    //    when driver staging overflows on push and is drained 1 record at a time across slots,
    //    `dropped` is emitted strictly when `remaining == 0` and cuts off a later Stop.
    {
        struct StagingOnlyDrv {
            st: ShadowDriverStaging,
        }
        impl armd::driver::ArmDriver for StagingOnlyDrv {
            fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> { Ok(vec![]) }
            fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn is_enabled(&self) -> bool { false }
            fn shadow_ext(&self) -> Option<&dyn armd::driver::ShadowExt> { Some(self) }
            fn shadow_ext_mut(&mut self) -> Option<&mut dyn armd::driver::ShadowExt> { Some(self) }
        }
        impl armd::driver::ShadowExt for StagingOnlyDrv {
            fn drain_shadow_observations(
                &mut self,
                out: &mut [Option<ShadowDriverObs>],
            ) -> armd::torque::shadow::ShadowStagingDrain {
                self.st.drain_into(out)
            }
            fn discard_shadow_observations(&mut self) -> (u64, u64) {
                self.st.discard()
            }
            fn staged_shadow_len(&self) -> usize {
                self.st.len()
            }
            fn has_staged_shadow_work(&self) -> bool {
                self.st.has_pending_or_dropped()
            }
        }

        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let mut drv = StagingOnlyDrv {
            st: ShadowDriverStaging::new(true),
        };
        drv.st.attach_overflow(Some(Arc::clone(rt.overflow_atomics())));

        // Enqueue a later Stop at t0 + 5000ms first.
        rt.enqueue_at(
            t0 + Duration::from_millis(5000),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        // Stage 3 observations at t0 + 10..12ms -> drain 1 per slot via `service_backlog_slot`
        // (keeping outstanding < 1024 so N1 cap does not fire).
        for ms in 10..13u64 {
            drv.st.push(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(ms),
            });
        }
        assert_eq!(drv.staged_shadow_len(), 3);

        // Slot 1 (budget 1): admits 1st driver record out-of-order -> pauses mid-insertion; 0 reduced!
        let p1 = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 1, None, || clock.now());
        assert_eq!(p1.driver_records_admitted, 1);
        assert_eq!(p1.records_reduced, 0);
        assert_eq!(drv.staged_shadow_len(), 2);
        assert!(rt.has_pending_insertion());

        // Drain & reduce remaining via small 2-unit slots until empty.
        for _ in 0..32 {
            let _ = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 2, None, || clock.now());
            if rt.pending_len() == 0 && !drv.has_staged_shadow_work() {
                break;
            }
        }
        assert_eq!(drv.staged_shadow_len(), 0);
        assert_eq!(rt.pending_len(), 0);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable, "partial 1-record driver drain must stay clean: {snap:?}");
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            3
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            1
        );
        assert_eq!(DRIVER_SHADOW_STAGING_CAP, 1024);
    }
}

#[test]
fn pr4a2_step2_m1_sync_tap_admission_sorts_before_capacity_overflow() {
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowInputKind, ShadowRuntime, OWNER_PENDING_INPUTS_CAP,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::VendorKind;

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    let t0 = clock.now();

    // Fill 1,023 pending records strictly earlier than t20 (t0 + 1..=1023 ms), leaving 1 slot free.
    for ms in 1..(OWNER_PENDING_INPUTS_CAP as u64) {
        rt.enqueue_at(
            t0 + Duration::from_millis(ms),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(ms),
            }),
        );
    }
    assert_eq!(rt.pending_len(), OWNER_PENDING_INPUTS_CAP - 1);

    // Stage taps in reverse timestamp order: t30 first, then earlier t20.
    rt.test_push_tap_record(
        t0 + Duration::from_millis(3000),
        ORDER_RANK_NORMAL,
        1,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 30,
            now: t0 + Duration::from_millis(3000),
        }),
        DispatchAttribution::PerAxis,
    );
    rt.test_push_tap_record(
        t0 + Duration::from_millis(2000),
        ORDER_RANK_NORMAL,
        2,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 20,
            now: t0 + Duration::from_millis(2000),
        }),
        DispatchAttribution::PerAxis,
    );

    // Synchronous commit must sort tap_buf before admitting so earlier t20 survives at slot 1,024
    // (seq 1,024) and later t30 overflows at seq 1,025 (matching v1.6.6 survivor semantics).
    rt.commit_release_tap_buffer();
    let pending = rt.test_peek_pending_with_attribution();
    assert_eq!(pending.len(), OWNER_PENDING_INPUTS_CAP);
    let survivor = pending.last().expect("slot 1024 populated");
    assert_eq!(survivor.0, OWNER_PENDING_INPUTS_CAP as u64);
    assert!(
        matches!(
            survivor.4,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { device: 20, .. })
        ),
        "M1: earlier t20 (device=20) must survive at slot 1024, got {:?}",
        survivor.4
    );

    // Flush in two halves so SPSC ring (1024) never overflows.
    rt.flush_deferred_steps_bounded(512, None, || clock.now());
    hub.drain_now();
    rt.flush_and_drain_sync();
    let snap = hub.snapshot();
    assert!(snap.ring.interval_unverifiable);
    assert_eq!(snap.ring.staging_dropped_records, 1);
    assert_eq!(
        snap.ring.first_unverifiable_seq,
        Some(OWNER_PENDING_INPUTS_CAP as u64 + 1)
    );
}

#[test]
fn pr4a2_step2_m2_loss_boundaries_wait_for_both_lanes_and_budget_scan() {
    use armd::driver::{ArmDriver, ShadowExt};
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowInputKind, ShadowRuntime, ShadowStagingDrain,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::{StopKind, TorqueIntent, VendorKind};
    use std::cell::Cell;
    use std::sync::atomic::Ordering;

    struct LossOnceDrv {
        obs: Option<ShadowDriverObs>,
        dropped: u64,
        loss_ts: Instant,
        ov: Arc<armd::torque::shadow::ShadowOverflowAtomics>,
    }
    impl ArmDriver for LossOnceDrv {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> { Ok(vec![]) }
        fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
        fn is_enabled(&self) -> bool { false }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
    }
    impl ShadowExt for LossOnceDrv {
        fn drain_shadow_observations(
            &mut self,
            out: &mut [Option<ShadowDriverObs>],
        ) -> ShadowStagingDrain {
            let mut copied = 0;
            if let (Some(slot), Some(item)) = (out.first_mut(), self.obs.take()) {
                *slot = Some(item);
                copied = 1;
            }
            let remaining = usize::from(self.obs.is_some());
            let dropped = if remaining == 0 {
                let d = std::mem::replace(&mut self.dropped, 0);
                if d > 0 {
                    self.ov.test_note_drain_loss_instant(self.loss_ts);
                }
                d
            } else {
                0
            };
            ShadowStagingDrain { copied, remaining, dropped }
        }
        fn staged_shadow_len(&self) -> usize {
            usize::from(self.obs.is_some())
        }
        fn has_staged_shadow_work(&self) -> bool {
            self.obs.is_some() || self.dropped > 0
        }
    }

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let t0 = clock.now();

    // Part A: Pending [t10, t40], driver loss at t20, waiting tap at t15.
    // Driver loss MUST stay unresolved until tap t15 has merged, so t15 gets seq 2 (verifiable)
    // and t40 gets seq 3 == first_unverifiable_seq!
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        rt.enqueue_at(
            t0 + Duration::from_millis(10),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 10,
                now: t0 + Duration::from_millis(10),
            }),
        );
        rt.enqueue_at(
            t0 + Duration::from_millis(40),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        // Waiting tap at t15 (strictly before driver loss at t20).
        rt.test_push_tap_record(
            t0 + Duration::from_millis(15),
            ORDER_RANK_NORMAL,
            99,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 15,
                now: t0 + Duration::from_millis(15),
            }),
            DispatchAttribution::PerAxis,
        );
        // Driver reports loss at t20 (no kept record, dropped=2).
        let mut drv = LossOnceDrv {
            obs: None,
            dropped: 2,
            loss_ts: t0 + Duration::from_millis(20),
            ov: Arc::clone(rt.overflow_atomics()),
        };

        // 1 unit drains driver loss while tap t15 is STILL waiting -> loss MUST NOT publish yet!
        let p1 = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 1, None, || clock.now());
        assert_eq!(p1.units_used, 1);
        assert_eq!(p1.records_reduced, 0);
        assert_eq!(
            rt.overflow_atomics().first_staging_loss_seq.load(Ordering::Acquire),
            u64::MAX,
            "M2: driver loss must stay unresolved while tap lane still has t15 waiting"
        );

        // Drive remaining merge, budgeted resolution, and reduction in small 1-unit slots.
        for _ in 0..32 {
            let _ = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 1, None, || clock.now());
            if rt.pending_len() == 0 && !rt.has_pending_steps() {
                break;
            }
        }
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(snap.ring.interval_unverifiable);
        assert_eq!(
            snap.ring.first_unverifiable_seq,
            Some(3),
            "M2: t10 (seq 1) and t15 (seq 2) precede loss t20; cutoff must be t40 (seq 3): {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            2,
            "M2: both t10 and waiting tap t15 must remain verifiable: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "M2: t40 Stop after loss t20 must NOT be compared as verifiable: {snap:?}"
        );
    }

    // Part B: Resolution scans 1 pending slot per unit and respects both unit budget and clock gate
    // (no whole-ring scan inside a single unit).
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        for ms in 1..=12u64 {
            rt.enqueue_at(
                t0 + Duration::from_millis(ms),
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: ms as u8,
                    now: t0 + Duration::from_millis(ms),
                }),
            );
        }
        let mut drv = LossOnceDrv {
            obs: None,
            dropped: 1,
            loss_ts: t0 + Duration::from_millis(10),
            ov: Arc::clone(rt.overflow_atomics()),
        };
        // Unit 1: ingest driver loss into unresolved queue (0 scans yet).
        // Units 2..=4: scan only 3 pending slots (offsets 0, 1, 2 -> t1, t2, t3 < t10) -> must pause
        // by budget with cutoff STILL unpublished and 0 records reduced!
        let p_budget = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 4, None, || clock.now());
        assert_eq!(p_budget.units_used, 4);
        assert!(p_budget.stopped_by_budget);
        assert_eq!(p_budget.records_reduced, 0);
        assert_eq!(
            rt.overflow_atomics().first_staging_loss_seq.load(Ordering::Acquire),
            u64::MAX,
            "M2: budgeted scan must not scan the whole ring in 4 units when loss is at slot 10"
        );

        // Next slot: deadline expires after 2 clock checks -> must pause mid-scan with stopped_by_deadline!
        let calls = Cell::new(0usize);
        let p_dl = rt.service_backlog_slot(
            Some(&mut drv as &mut dyn ArmDriver),
            64,
            Some(t0 + Duration::from_millis(5)),
            || {
                let c = calls.get();
                calls.set(c + 1);
                if c < 2 { t0 } else { t0 + Duration::from_millis(10) }
            },
        );
        assert_eq!(p_dl.units_used, 2);
        assert!(p_dl.stopped_by_deadline);
        assert_eq!(p_dl.records_reduced, 0);
        assert_eq!(
            rt.overflow_atomics().first_staging_loss_seq.load(Ordering::Acquire),
            u64::MAX,
            "M2: deadline must pause mid-scan before reaching slot 10"
        );

        // Complete scan & reduction: cutoff lands cleanly at seq 10 (t10).
        let p_done = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 64, None, || clock.now());
        assert_eq!(p_done.records_reduced, 12);
        hub.drain_now();
        let snap = hub.snapshot();
        assert_eq!(snap.ring.first_unverifiable_seq, Some(10));
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            9
        );
    }
}

#[test]
fn pr4a2_step2_m3_n1_oldest_record_age_steady_1in_1out_and_deferred_loss_counted() {
    use armd::driver::{ArmDriver, ShadowExt};
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowInputKind, ShadowRuntime, ShadowStagingDrain,
        SHADOW_BACKLOG_MAX_AGE_RELEASES,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::VendorKind;

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let t0 = clock.now();

    // Part A: Steady 1-in / 1-out for 200 releases (queue NEVER empties, always 1 remaining).
    // Oldest remaining record is always <= 1 release old -> MUST NOT trigger N1 cap discard!
    {
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.note_release_boundary(0);
        rt.test_push_tap_record(
            t0,
            ORDER_RANK_NORMAL,
            1,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout { device: 0, now: t0 }),
            DispatchAttribution::PerAxis,
        );
        // Admit record 0 (1 unit) without reducing -> pending_len == 1.
        let p0 = rt.service_backlog_slot(None, 1, None, || clock.now());
        assert_eq!(p0.tap_records_admitted, 1);
        assert_eq!(p0.records_reduced, 0);
        assert_eq!(rt.pending_len(), 1);

        for rel in 1..=200u64 {
            rt.note_release_boundary(0);
            rt.test_push_tap_record(
                t0 + Duration::from_millis(rel),
                ORDER_RANK_NORMAL,
                rel + 1,
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: (rel & 0xFF) as u8,
                    now: t0 + Duration::from_millis(rel),
                }),
                DispatchAttribution::PerAxis,
            );
            // 2 units: 1 unit admits new record (tail fast path), 1 unit reduces the older record -> pending_len stays 1!
            let p = rt.service_backlog_slot(None, 2, None, || clock.now());
            assert!(
                !p.cap_discarded && !rt.is_session_discarded(),
                "M3: steady 1-in/1-out must NOT discard at release {rel} (age={})",
                rt.backlog_age_releases()
            );
            assert_eq!(p.tap_records_admitted, 1);
            assert_eq!(p.records_reduced, 1);
            assert_eq!(rt.pending_len(), 1);
            assert!(
                rt.backlog_age_releases() <= 1,
                "M3: oldest remaining record age at release {rel} must be <= 1, got {}",
                rt.backlog_age_releases()
            );
        }
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable);
        assert_eq!(snap.events_processed, 200);
    }

    // Part B: A truly stalled record from release 1 stays in pending while newer earlier-keyed
    // records flow 1-in/1-out ahead of it -> MUST trigger N1 discard at age == 128!
    {
        let (mut rt, _hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.note_release_boundary(0);
        rt.enqueue_at(
            t0 + Duration::from_millis(10_000),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 99,
                now: t0 + Duration::from_millis(10_000),
            }),
        );
        let mut discarded_at = None;
        for rel in 1..=(SHADOW_BACKLOG_MAX_AGE_RELEASES + 4) {
            rt.note_release_boundary(0);
            let p = rt.service_backlog_slot(None, 0, None, || clock.now());
            if p.cap_discarded {
                discarded_at = Some(rel);
                break;
            }
            // Enqueue & immediately reduce a newer record at earlier timestamp so queue stays active
            // while the release-1 record at t0+10_000ms remains stalled at the tail.
            rt.enqueue_at(
                t0 + Duration::from_millis(rel),
                ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: 1,
                    now: t0 + Duration::from_millis(rel),
                }),
            );
            let pr = rt.service_backlog_slot(None, 1, None, || clock.now());
            assert_eq!(pr.records_reduced, 1);
            assert_eq!(rt.pending_len(), 1);
        }
        assert_eq!(
            discarded_at,
            Some(SHADOW_BACKLOG_MAX_AGE_RELEASES),
            "M3: stalled release-1 record must trigger N1 discard at exact age 128"
        );
    }

    // Part C: Unresolved/deferred loss relinquished by driver MUST be included in N1 discard count.
    {
        struct RelinquishLossDrv {
            dropped: u64,
        }
        impl ArmDriver for RelinquishLossDrv {
            fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> { Ok(vec![]) }
            fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
            fn is_enabled(&self) -> bool { false }
            fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
            fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
        }
        impl ShadowExt for RelinquishLossDrv {
            fn drain_shadow_observations(
                &mut self,
                _: &mut [Option<ShadowDriverObs>],
            ) -> ShadowStagingDrain {
                let d = std::mem::replace(&mut self.dropped, 0);
                ShadowStagingDrain { copied: 0, remaining: 0, dropped: d }
            }
            fn has_staged_shadow_work(&self) -> bool {
                self.dropped > 0
            }
        }

        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        rt.note_release_boundary(0);
        // 1 pending record + 1 waiting tap record + 5 relinquished driver-dropped records.
        rt.enqueue_at(
            t0 + Duration::from_millis(10),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(10),
            }),
        );
        rt.test_push_tap_record(
            t0 + Duration::from_millis(20),
            ORDER_RANK_NORMAL,
            2,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 1,
                now: t0 + Duration::from_millis(20),
            }),
            DispatchAttribution::PerAxis,
        );
        let mut drv = RelinquishLossDrv { dropped: 5 };
        // 1 unit consumes driver's dropped=5 into unresolved_losses (driver now has 0).
        let p1 = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 1, None, || clock.now());
        assert_eq!(p1.units_used, 1);
        assert_eq!(drv.dropped, 0);
        assert!(rt.has_unresolved_loss());

        // Age 128 releases and trigger N1 cap discard on a zero-unit release.
        for _ in 0..SHADOW_BACKLOG_MAX_AGE_RELEASES {
            rt.note_release_boundary(0);
        }
        let pd = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 0, None, || clock.now());
        assert!(pd.cap_discarded);
        hub.drain_now();
        let snap = hub.snapshot();
        assert!(snap.ring.interval_unverifiable);
        assert_eq!(snap.ring.staging_overflow_events, 1, "M3: single discard report");
        assert_eq!(
            snap.ring.staging_dropped_records,
            1 + 1 + 5,
            "M3: discard report must include pending(1) + tap(1) + unresolved/deferred(5) = 7: {snap:?}"
        );
    }
}

#[test]
fn pr4a2_step2_m4_producer_boundary_seals_disable_batch_timestamp_on_delayed_drain() {
    use armd::driver::{
        ArmDriver, DisableKind, DisableProtectiveReason, FeetechArmDriver, ShadowExt,
    };
    use armd::torque::shadow::{ShadowDriverObs, DRIVER_SHADOW_STAGING_CAP};
    use armd::torque::WriteKind;
    use armd::transport::{DriverClock, MockClock, Transport, TransportError};

    // 1. Feetech: delayed drain (10 s after begin_disable_torque) must observe producer-boundary
    //    timestamp WITHOUT manually invoking `seal_pending_shadow_disable_batch`.
    {
        struct DelayedSer(Arc<MockClock>);
        impl Transport for DelayedSer {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                self.0.advance(Duration::from_millis(50));
                Err(TransportError::Timeout)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let mut fdrv = FeetechArmDriver::new(DelayedSer(clock.clone()), vec![1, 2]);
        fdrv.set_shadow_enabled(true);

        let before_op = clock.now();
        let _ = fdrv.begin_disable_torque(DisableKind::DisableProtective {
            reason: DisableProtectiveReason::ProcessExit,
        });
        let after_op = clock.now();

        // Delay drain by 10 seconds — sealed batch must retain producer-boundary timestamp!
        clock.advance(Duration::from_secs(10));
        let delayed_drain_time = clock.now();
        let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let drain = fdrv.drain_shadow_observations(&mut buf);
        let ts = buf[..drain.copied]
            .iter()
            .flatten()
            .find_map(|o| match o {
                ShadowDriverObs::WriteResult {
                    kind: WriteKind::DisableProtective,
                    write_done,
                    now,
                    ..
                } => Some((*write_done, *now)),
                _ => None,
            })
            .expect("expected Feetech DisableProtective WriteResult");
        assert!(
            ts.0 >= before_op && ts.0 <= after_op && ts.1 <= after_op,
            "M4: Feetech disable batch must be sealed at producer boundary (<= {after_op:?}), got {ts:?} (delayed drain was {delayed_drain_time:?})"
        );
    }

    // 2. Damiao: delayed drain (10 s after begin_disable_torque) must also observe producer-boundary
    //    timestamp sealed through `seal_pending_shadow_disable_batch`.
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let mut ddrv = build_dm_driver(bus.clone(), &cfg);
        ddrv.set_shadow_enabled(true);
        let mut init_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let _ = ddrv.drain_shadow_observations(&mut init_buf);

        let before_op = clock.now();
        let _ = ddrv.begin_disable_torque(DisableKind::DisableProtective {
            reason: DisableProtectiveReason::ProcessExit,
        });
        let after_op = clock.now();

        clock.advance(Duration::from_secs(10));
        let delayed_drain_time = clock.now();
        let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let drain = ddrv.drain_shadow_observations(&mut buf);
        let ts = buf[..drain.copied]
            .iter()
            .flatten()
            .find_map(|o| match o {
                ShadowDriverObs::WriteResult {
                    kind: WriteKind::DisableProtective,
                    write_done,
                    now,
                    ..
                } => Some((*write_done, *now)),
                _ => None,
            })
            .expect("expected Damiao DisableProtective WriteResult");
        assert!(
            ts.0 >= before_op && ts.0 <= after_op && ts.1 <= after_op,
            "M4: Damiao disable batch must be sealed at producer boundary (<= {after_op:?}), got {ts:?} (delayed drain was {delayed_drain_time:?})"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pr4a2_step2_m5_handback_receiver_drains_retained_staging_and_finishes_paused_insertion() {
    use armd::driver::{ArmDriver, ArmDriverError, DamiaoArmDriver, EnableState, JointTarget, ShadowExt};
    use armd::model::JointState;
    use armd::rt_core::executor::ExecutorConfig;
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowDriverStaging, ShadowOwner, ShadowStagingDrain,
    };
    use armd::torque::VendorKind;
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct RtHandbackCan(FakeCan);
    impl armd::transport::CanTransport for RtHandbackCan {
        fn transmit(&mut self, f: &armd::transport::CanFrame) -> Result<(), armd::transport::TransportError> {
            self.0.transmit(f)
        }
        fn receive(&mut self) -> Result<armd::transport::CanFrame, armd::transport::TransportError> {
            self.0.receive()
        }
        fn receive_with_rx_time(&mut self) -> Result<(armd::transport::CanFrame, Option<armd::transport::CanRxTime>), armd::transport::TransportError> {
            self.0.receive_with_rx_time()
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.0.flush()
        }
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            self.0.clock()
        }
        fn supports_nonblocking_rt(&self) -> bool { true }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
    }

    struct HandbackRetainedDrv {
        inner: DamiaoArmDriver<RtHandbackCan>,
        extra_st: ShadowDriverStaging,
        staged_after_rt_exit: Arc<AtomicUsize>,
    }
    impl ArmDriver for HandbackRetainedDrv {
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            self.inner.read_joint_states()
        }
        fn read_joint_states_budgeted(
            &mut self,
            out: &mut Vec<JointState>,
            deadline: Instant,
            max_rx_frames: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            self.inner.read_joint_states_budgeted(out, deadline, max_rx_frames)
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            self.inner.read_cached_joint_states_into(out)
        }
        fn write_joint_targets(&mut self, t: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.inner.write_joint_targets(t)
        }
        fn set_torque(&mut self, en: bool) -> Result<(), ArmDriverError> {
            self.inner.set_torque(en)
        }
        fn is_enabled(&self) -> bool {
            false
        }
        fn enable_state(&self) -> EnableState {
            EnableState::Disabled
        }
        fn is_hardware_disarmed_confirmed(&self) -> bool {
            true
        }
        fn set_rt_mode(&mut self, active: bool) {
            self.inner.set_rt_mode(active);
            // Runs at control_loop.rs:1304 strictly AFTER sender drain, so observations pushed here
            // remain retained in driver staging when `handback.rs` receives `core`.
            if !active {
                let now = Instant::now();
                self.extra_st.push(ShadowDriverObs::SerialTimeout { device: 0, now });
                self.extra_st.push(ShadowDriverObs::SerialTimeout {
                    device: 1,
                    now: now + Duration::from_millis(1),
                });
                self.staged_after_rt_exit.store(self.extra_st.len(), Ordering::Release);
            }
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            self.inner.supports_rt_executor()
        }
        fn capabilities(&self) -> armd::driver::DriverCapabilities {
            self.inner.capabilities()
        }
        fn driver_clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            self.inner.driver_clock()
        }
        fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
            self.inner.rt_ext()
        }
        fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
            self.inner.rt_ext_mut()
        }
        fn tx_ext(&self) -> Option<&dyn armd::driver::BoundedTxExt> {
            self.inner.tx_ext()
        }
        fn tx_ext_mut(&mut self) -> Option<&mut dyn armd::driver::BoundedTxExt> {
            self.inner.tx_ext_mut()
        }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> {
            Some(self)
        }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> {
            Some(self)
        }
    }
    impl ShadowExt for HandbackRetainedDrv {
        fn shadow_vendor_kind(&self) -> VendorKind {
            VendorKind::Damiao
        }
        fn set_shadow_enabled(&mut self, enabled: bool) {
            self.inner.set_shadow_enabled(enabled);
            self.extra_st.set_enabled(enabled);
        }
        fn attach_shadow_overflow(
            &mut self,
            overflow: Option<Arc<armd::torque::shadow::ShadowOverflowAtomics>>,
        ) {
            self.inner.attach_shadow_overflow(overflow.clone());
            self.extra_st.attach_overflow(overflow);
        }
        fn drain_shadow_observations(
            &mut self,
            out: &mut [Option<ShadowDriverObs>],
        ) -> ShadowStagingDrain {
            if self.extra_st.has_pending_or_dropped() {
                let res = self.extra_st.drain_into(out);
                self.staged_after_rt_exit.store(res.remaining, Ordering::Release);
                return res;
            }
            self.inner.drain_shadow_observations(out)
        }
        fn discard_shadow_observations(&mut self) -> (u64, u64) {
            let (u1, d1) = self.inner.discard_shadow_observations();
            let (u2, d2) = self.extra_st.discard();
            self.staged_after_rt_exit.store(0, Ordering::Release);
            (u1 + u2, d1 + d2)
        }
        fn staged_shadow_len(&self) -> usize {
            self.inner.staged_shadow_len() + self.extra_st.len()
        }
        fn has_staged_shadow_work(&self) -> bool {
            self.inner.has_staged_shadow_work() || self.extra_st.has_pending_or_dropped()
        }
    }

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock);
    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    let limits: Vec<armd::protocol::damiao::DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let mut dm = DamiaoArmDriver::new_without_timeout_check(
        RtHandbackCan(bus),
        (1..=7).collect(),
    )
    .with_joint_limits(limits)
    .unwrap();
    let _ = dm.read_joint_states();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let staged_counter = Arc::new(AtomicUsize::new(0));
    sup.set_driver(Box::new(HandbackRetainedDrv {
        inner: dm,
        extra_st: ShadowDriverStaging::new(true),
        staged_after_rt_exit: Arc::clone(&staged_counter),
    }))
    .await;

    let _handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start executor");
    let (stop_legacy, jh_legacy) = sup
        .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(20))
        .await
        .expect("handback to legacy");
    stop_legacy.store(true, Ordering::Release);
    let _ = jh_legacy.join();

    assert_eq!(
        staged_counter.load(Ordering::Acquire),
        0,
        "M5: handback receiver must drain retained driver staging before reduction and Legacy switch"
    );
    sup.torque_shadow_hub().drain_now();
    let snap = sup.torque_shadow_diagnostics();
    assert_eq!(snap.owner, ShadowOwner::Legacy);
    assert!(!snap.ring.interval_unverifiable, "handback must remain verifiable: {snap:?}");
    assert!(
        snap.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
            .comparisons
            >= 2,
        "M5: retained driver staging observations must be reduced by handback receiver: {snap:?}"
    );

    // Part B: Exercise the exact receiver helper with BOTH a paused incremental insertion AND
    // retained driver staging present simultaneously at handback arrival.
    {
        let cfg2 = build_dm_config(true);
        let clock2 = Arc::new(MockClock::new());
        let t0 = clock2.now();
        let bus2 = FakeCan::new(clock2.clone());
        let limits2: Vec<armd::protocol::damiao::DamiaoLimits> = cfg2
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let dm2 = DamiaoArmDriver::new_without_timeout_check(
            RtHandbackCan(bus2),
            (1..=7).collect(),
        )
        .with_joint_limits(limits2)
        .unwrap();
        let sup2 = Arc::new(ArmSupervisor::new(cfg2));
        let staged_counter2 = Arc::new(AtomicUsize::new(0));
        sup2.set_driver(Box::new(HandbackRetainedDrv {
            inner: dm2,
            extra_st: ShadowDriverStaging::new(true),
            staged_after_rt_exit: Arc::clone(&staged_counter2),
        }))
        .await;
        // Seed 2 retained driver observations + 2 pending records (one paused mid-insertion).
        {
            let mut inner = sup2.inner().write().await;
            inner.test_torque_shadow_mut().set_owner(ShadowOwner::Executor);
            // Trigger set_rt_mode(false) to retain 2 observations in driver staging, then pause an insertion.
            inner.test_with_driver_mut(|drv| drv.set_rt_mode(false));
            assert_eq!(staged_counter2.load(Ordering::Acquire), 2);
            inner.test_torque_shadow_mut().enqueue_at(
                t0 + Duration::from_millis(20),
                armd::torque::shadow::ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: 20,
                    now: t0 + Duration::from_millis(20),
                }),
            );
            let done = inner.test_torque_shadow_mut().admit_ordered_input_incremental(
                t0 + Duration::from_millis(10),
                armd::torque::shadow_tap::ORDER_RANK_NORMAL,
                99,
                armd::torque::shadow::ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                    device: 10,
                    now: t0 + Duration::from_millis(10),
                }),
                armd::torque::shadow_dispatch::DispatchAttribution::PerAxis,
            );
            assert!(!done && inner.test_torque_shadow_mut().has_pending_insertion());

            sup2.test_finalize_handback_shadow_on_receiver(&mut inner);
            assert!(!inner.test_torque_shadow_mut().has_pending_insertion());
            assert_eq!(inner.test_torque_shadow_mut().pending_len(), 0);
            assert_eq!(inner.test_torque_shadow_mut().owner(), ShadowOwner::Legacy);
        }
        assert_eq!(staged_counter2.load(Ordering::Acquire), 0);
        sup2.torque_shadow_hub().drain_now();
        let snap2 = sup2.torque_shadow_diagnostics();
        assert_eq!(snap2.owner, ShadowOwner::Legacy);
        assert!(!snap2.ring.interval_unverifiable, "receiver handback must stay clean: {snap2:?}");
        assert_eq!(
            snap2.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            4,
            "M5: receiver must finish paused insertion (2) + drain retained driver staging (2) before Legacy switch: {snap2:?}"
        );
    }
}

#[test]
fn pr4a2_step2_m1_minor_push_overflow_retained_metadata_short_drain_exact_cutoff() {
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowDriverStaging, ShadowInputKind, ShadowRuntime, ShadowStagingDrain,
        DRIVER_SHADOW_STAGING_CAP,
    };
    use armd::torque::{StopKind, TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    let t0 = clock.now();

    let mut st = ShadowDriverStaging::new(true);
    st.attach_overflow(Some(Arc::clone(rt.overflow_atomics())));

    // Push DRIVER_SHADOW_STAGING_CAP + 4 records (t0 + 0..=1027 ms):
    // 1,024 records kept (t0 + 0..=1023 ms), 4 overflowed starting at t0 + 1024 ms.
    for ms in 0..(DRIVER_SHADOW_STAGING_CAP as u64 + 4) {
        st.push(ShadowDriverObs::SerialTimeout {
            device: (ms & 0xFF) as u8,
            now: t0 + Duration::from_millis(ms),
        });
    }
    assert_eq!(st.len(), DRIVER_SHADOW_STAGING_CAP);
    assert_eq!(st.dropped(), 4);

    // Short drain 1 (10 records): copies prefix, retains suffix (1,014) and overflow metadata (4).
    let mut d1 = ShadowStagingDrain::default();
    rt.drain_driver_staging_into_fifo(|scratch| {
        d1 = st.drain_into(&mut scratch[..10]);
        d1
    });
    assert_eq!((d1.copied, d1.remaining, d1.dropped), (10, DRIVER_SHADOW_STAGING_CAP - 10, 0));
    assert_eq!(st.dropped(), 4, "m1: push-overflow metadata must remain retained across short drain");
    rt.flush_and_drain_sync();
    assert!(!hub.snapshot().ring.interval_unverifiable);
    assert_eq!(hub.snapshot().events_processed, 10);

    // Enqueue a later Stop at t0 + 5000 ms (strictly after the t0 + 1024 ms push overflow).
    rt.enqueue_at(
        t0 + Duration::from_millis(5000),
        ShadowInputKind::Stop {
            kind: StopKind::Stop,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );

    // Short drain 2 (4 records): still retains remaining suffix (1,010) and dropped == 4.
    let mut d2 = ShadowStagingDrain::default();
    rt.drain_driver_staging_into_fifo(|scratch| {
        d2 = st.drain_into(&mut scratch[..4]);
        d2
    });
    assert_eq!((d2.copied, d2.remaining, d2.dropped), (4, DRIVER_SHADOW_STAGING_CAP - 14, 0));
    assert_eq!(st.dropped(), 4);
    assert!(!hub.snapshot().ring.interval_unverifiable);

    // Final drain 3 (remaining 1,010 records): remaining hits 0 -> emits dropped=4 with exact
    // boundary AtOrAfterInstant(t0 + 1024 ms) so cutoff lands at Stop (seq 1,025).
    let mut d3 = ShadowStagingDrain::default();
    rt.drain_driver_staging_into_fifo(|scratch| {
        d3 = st.drain_into(scratch);
        d3
    });
    assert_eq!((d3.copied, d3.remaining, d3.dropped), (DRIVER_SHADOW_STAGING_CAP - 14, 0, 4));
    assert_eq!(st.dropped(), 0);

    // Flush in two halves so the 1,024-slot SPSC ring never overflows.
    rt.flush_deferred_steps_bounded(512, None, || clock.now());
    hub.drain_now();
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    assert!(snap.ring.interval_unverifiable, "m1: final drain must latch unverifiable: {snap:?}");
    assert_eq!(snap.ring.ring_dropped_records, 0);
    assert_eq!(snap.ring.staging_dropped_records, 4);
    assert_eq!(snap.ring.short_staging_drain_dropped, 0);
    assert_eq!(snap.ring.short_staging_drain_events, 0);
    assert_eq!(
        snap.ring.first_unverifiable_seq,
        Some(DRIVER_SHADOW_STAGING_CAP as u64 + 1),
        "m1: exact cutoff must land at later Stop (seq=1025) after all 1,024 kept records: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
            .comparisons,
        DRIVER_SHADOW_STAGING_CAP as u64,
        "m1: all 1,024 kept records strictly before overflow must remain verifiable: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::Stop)
            .comparisons,
        0,
        "m1: Stop strictly after push overflow must NOT be credited as verifiable: {snap:?}"
    );
}

#[test]
fn pr4a2_step2_fix2_m2_interrupted_scan_allocates_fallback_seq_at_publish() {
    use armd::driver::{ArmDriver, ShadowExt};
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowInputKind, ShadowRuntime, ShadowStagingDrain,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ORDER_RANK_NORMAL;
    use armd::torque::VendorKind;
    use std::sync::atomic::Ordering;

    struct SingleLossDrv {
        dropped: u64,
        loss_ts: Instant,
        ov: Arc<armd::torque::shadow::ShadowOverflowAtomics>,
    }
    impl ArmDriver for SingleLossDrv {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> { Ok(vec![]) }
        fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
        fn is_enabled(&self) -> bool { false }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
    }
    impl ShadowExt for SingleLossDrv {
        fn drain_shadow_observations(
            &mut self,
            _: &mut [Option<ShadowDriverObs>],
        ) -> ShadowStagingDrain {
            let d = std::mem::replace(&mut self.dropped, 0);
            if d > 0 {
                self.ov.test_note_drain_loss_instant(self.loss_ts);
            }
            ShadowStagingDrain { copied: 0, remaining: 0, dropped: d }
        }
        fn has_staged_shadow_work(&self) -> bool {
            self.dropped > 0
        }
    }

    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    let t0 = clock.now();

    // Pending holds t10 (seq 1) and t15 (seq 2).
    rt.enqueue_at(
        t0 + Duration::from_millis(10),
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 10,
            now: t0 + Duration::from_millis(10),
        }),
    );
    rt.enqueue_at(
        t0 + Duration::from_millis(15),
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 15,
            now: t0 + Duration::from_millis(15),
        }),
    );

    // One-lane driver loss at t30 (strictly after t10, t15, AND upcoming t20).
    let mut drv = SingleLossDrv {
        dropped: 1,
        loss_ts: t0 + Duration::from_millis(30),
        ov: Arc::clone(rt.overflow_atomics()),
    };

    // Spend 2 units:
    // - Unit 1 ingests driver loss at t30 into unresolved_losses.
    // - Unit 2 scans slot 0 (t10 < t30) and pauses mid-scan without publishing!
    let p1 = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 2, None, || clock.now());
    assert_eq!(p1.units_used, 2);
    assert_eq!(p1.records_reduced, 0);
    assert!(rt.has_unresolved_loss());
    assert_eq!(
        rt.overflow_atomics().first_staging_loss_seq.load(Ordering::Acquire),
        u64::MAX,
        "loss must still be unresolved after partial scan"
    );

    // Clean tap at t20 (strictly before loss t30) arrives while the scan is interrupted!
    rt.test_push_tap_record(
        t0 + Duration::from_millis(20),
        ORDER_RANK_NORMAL,
        99,
        ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
            device: 20,
            now: t0 + Duration::from_millis(20),
        }),
        DispatchAttribution::PerAxis,
    );

    // Resume and finish merging t20, completing the scan, and reducing all 3 pending records.
    let p2 = rt.service_backlog_slot(Some(&mut drv as &mut dyn ArmDriver), 32, None, || clock.now());
    assert_eq!(p2.tap_records_admitted, 1);
    assert_eq!(p2.records_reduced, 3);
    assert!(!rt.has_unresolved_loss());

    hub.drain_now();
    let snap = hub.snapshot();
    assert!(snap.ring.interval_unverifiable);
    assert_eq!(
        snap.ring.first_unverifiable_seq,
        Some(4),
        "M2 fix2: fallback seq must be allocated at publish (seq 4 after t10=1, t15=2, t20=3), not at scan start: {snap:?}"
    );
    assert_eq!(
        snap.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
            .comparisons,
        3,
        "M2 fix2: clean tap t20 arriving during interrupted scan must remain verifiable: {snap:?}"
    );
}

#[test]
fn pr4a2_step2_fix2_m4_feetech_blocking_disable_partial_retry_merges_single_write_record() {
    use armd::driver::{
        ArmDriver, DisableKind, FeetechArmDriver, RestPoseEnvelope, ShadowExt, StoppedDisableGate,
    };
    use armd::protocol::feetech::{
        INST_READ, INST_SYNC_READ, INST_WRITE, REG_PRESENT_POSITION, REG_TORQUE_ENABLE,
    };
    use armd::torque::shadow::{ShadowDriverObs, DRIVER_SHADOW_STAGING_CAP};
    use armd::torque::{ChannelMask, MotorWriteOutcome, WriteKind};
    use armd::transport::{DriverClock, MockClock, Transport, TransportError};
    use std::collections::VecDeque;

    fn build_reply(id: u8, payload: &[u8]) -> Vec<u8> {
        let len = (payload.len() + 2) as u8;
        let mut pkt = Vec::with_capacity(payload.len() + 6);
        pkt.extend_from_slice(&[0xFF, 0xFF, id, len, 0x00]);
        pkt.extend_from_slice(payload);
        let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        pkt.push(!sum);
        pkt
    }

    struct PartialRetryFeetechSer {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        disable_writes: usize,
    }
    impl PartialRetryFeetechSer {
        fn enqueue_read_reply(&mut self, id: u8, reg: u8, nbytes: usize) {
            let mut payload = vec![0u8; nbytes];
            if reg == REG_PRESENT_POSITION && nbytes >= 8 {
                let pos = 2048u16.to_le_bytes();
                payload[0] = pos[0];
                payload[1] = pos[1];
                payload[6] = 74; // 7.4 V
                payload[7] = 30; // 30 C
            } else if reg == REG_PRESENT_POSITION && nbytes >= 2 {
                let pos = 2048u16.to_le_bytes();
                payload[0] = pos[0];
                payload[1] = pos[1];
            }
            self.rx.extend(build_reply(id, &payload));
        }
    }
    impl Transport for PartialRetryFeetechSer {
        fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
            self.write_all(data)?;
            Ok(data.len())
        }
        fn write_all(&mut self, data: &[u8]) -> Result<(), TransportError> {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let id = data[2];
                let inst = data[4];
                if inst == INST_READ && data.len() >= 7 {
                    self.enqueue_read_reply(id, data[5], usize::from(data[6]));
                } else if inst == INST_SYNC_READ && data.len() >= 8 {
                    let reg = data[5];
                    let nbytes = usize::from(data[6]);
                    for &sid in &data[7..data.len() - 1] {
                        self.enqueue_read_reply(sid, reg, nbytes);
                    }
                } else if inst == INST_WRITE && data.len() >= 7 && data[5] == REG_TORQUE_ENABLE && data[6] == 0 {
                    self.disable_writes += 1;
                    // On servo 1's first disable write, advance clock past the 100 ms rest-gate expiry
                    // so servo 2 defers (`Pending`), forcing `disable_torque` to re-poll and retry servo 2!
                    if self.disable_writes == 1 {
                        self.clock.advance(Duration::from_millis(110));
                    }
                }
            }
            Ok(())
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            if self.rx.is_empty() {
                return Err(TransportError::WouldBlock);
            }
            let n = buf.len().min(self.rx.len());
            for slot in buf.iter_mut().take(n) {
                *slot = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clear_input_buffer(&mut self) {
            self.rx.clear();
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
    }

    let clock = Arc::new(MockClock::new());
    let mut fdrv = FeetechArmDriver::new(
        PartialRetryFeetechSer {
            clock: clock.clone(),
            rx: VecDeque::new(),
            disable_writes: 0,
        },
        vec![1, 2],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    let first_states = fdrv.read_joint_states().expect("initial resting read");
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    arm_joints[1] = 1;
    let mut rest_positions = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
    rest_positions[0] = first_states[0].position;
    rest_positions[1] = first_states[1].position;
    fdrv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions,
        rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&armd::model::ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..2].copy_from_slice(&[0, 1]);
    env.arm_joints_len = 2;
    env.rest_positions[0] = first_states[0].position;
    env.rest_positions[1] = first_states[1].position;
    env.position_tolerances.fill(0.05);
    env.max_total_deviation = 0.2;
    env.max_velocities.fill(0.5);
    fdrv.set_rest_envelope(env);
    fdrv.set_shadow_enabled(true);

    // Establish K=3 resting pose evidence before calling blocking `disable_torque`.
    for _ in 0..3 {
        clock.advance(Duration::from_millis(25));
        let _ = fdrv.read_joint_states().expect("resting read");
    }
    let mut clear_buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let _ = fdrv.drain_shadow_observations(&mut clear_buf);

    let started_at = clock.now();
    fdrv.disable_torque(DisableKind::DisableRequested { started_at })
        .expect("blocking disable_torque partial send + retry must succeed");
    let after_op = clock.now();

    // Delay drain by 10 seconds to prove the single merged batch carries the outer producer timestamp.
    clock.advance(Duration::from_secs(10));
    let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let drain = fdrv.drain_shadow_observations(&mut buf);

    let disable_writes: Vec<(ChannelMask, [MotorWriteOutcome; 32], Instant, Instant)> = buf
        [..drain.copied]
        .iter()
        .flatten()
        .filter_map(|o| match o {
            ShadowDriverObs::WriteResult {
                kind: WriteKind::DisableRequested,
                target_mask,
                outcomes,
                write_done,
                now,
                ..
            } => Some((*target_mask, *outcomes, *write_done, *now)),
            _ => None,
        })
        .collect();

    assert_eq!(
        disable_writes.len(),
        1,
        "M4 fix2: blocking disable_torque partial send + retry must emit ONE merged WriteResult (as at 7622e9e0), got {}: {disable_writes:?}",
        disable_writes.len()
    );
    let (mask, outcomes, write_done, now) = disable_writes[0];
    assert_eq!(mask, ChannelMask(0b11), "merged WriteResult must target both axes");
    assert_eq!(outcomes[0], MotorWriteOutcome::Sent);
    assert_eq!(outcomes[1], MotorWriteOutcome::Sent);
    assert!(
        write_done >= started_at && write_done <= after_op && now == write_done,
        "M4 fix2: single merged batch must carry outer blocking producer timestamp (<= {after_op:?}), got {write_done:?}/{now:?}"
    );
}
