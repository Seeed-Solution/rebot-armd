// TQ-PR4a Item 1 (Gap 5), Item 2 (Gap 6), Item 3 (Short staging drain), Item 4 (Provenance & Diagnostics).
// Included from `tests/safety/torque_shadow.rs`.

fn pr4a_count_enable_sent_per_axis(
    records: &[ShadowInputKind],
    dof: usize,
) -> (Vec<usize>, Vec<usize>, Vec<usize>) {
    let mut sent = vec![0usize; dof];
    let mut deferred = vec![0usize; dof];
    let mut refused = vec![0usize; dof];
    for rec in records {
        if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            kind: WriteKind::Enable,
            target_mask,
            outcomes,
            ..
        }) = rec
        {
            for ch in target_mask.iter() {
                let idx = usize::from(ch);
                if idx >= dof {
                    continue;
                }
                match outcomes[idx] {
                    MotorWriteOutcome::Sent => sent[idx] += 1,
                    MotorWriteOutcome::Deferred => deferred[idx] += 1,
                    MotorWriteOutcome::RejectedStale | MotorWriteOutcome::Failed => refused[idx] += 1,
                    _ => {}
                }
            }
        }
    }
    (sent, deferred, refused)
}

/// Gap 5 test 1: Multi-tick enable (Feetech batch & progressive per-axis) must record dispatch
/// evidence strictly ONCE per (kind, attempt, axis) with no duplicate `Sent` on `Done` and no
/// spurious `Deferred` after `Sent`.
#[test]
fn pr4a_gap5_multi_tick_enable_dispatches_once_per_axis_and_feetech_batch() {
    use armd::driver::{ArmDriverError, TorqueOutcome, TorqueProgress};
    use armd::torque::shadow_tap::ReleaseTapBuffer;

    // 1. Progressive per-axis mock driver (dispatches axis 0, then axis 1, then Done on axis 2).
    struct ProgEnableDrv {
        en_mask: u64,
        clock: Arc<MockClock>,
    }
    impl ArmDriver for ProgEnableDrv {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
            Ok(vec![armd::model::JointState::default(); 3])
        }
        fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn is_enabled(&self) -> bool { false }
        fn clock_now(&self) -> Instant { self.clock.now() }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
    }
    impl ShadowExt for ProgEnableDrv {
        fn shadow_vendor_kind(&self) -> VendorKind { VendorKind::RobStride }
        fn uses_post_call_executor_tap(&self) -> bool { true }
        fn enable_attempt_id(&self) -> u64 { 1 }
        fn enable_dispatched_mask(&self) -> u64 { self.en_mask }
    }

    let clock = Arc::new(MockClock::new());
    let mut drv = ProgEnableDrv { en_mask: 0x1, clock: clock.clone() };
    let mut tap = ReleaseTapBuffer::new();
    let pending: Result<TorqueProgress, ArmDriverError> =
        Ok(TorqueProgress::Pending { wake: clock.now() });
    let done: Result<TorqueProgress, ArmDriverError> =
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));

    // Tick 1: axis 0 dispatched
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &pending, 3, clock.now());
    // Tick 2: still axis 0 only (no new progress)
    clock.advance(Duration::from_millis(5));
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &pending, 3, clock.now());
    // Tick 3: axis 1 dispatched
    clock.advance(Duration::from_millis(5));
    drv.en_mask = 0x3;
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &pending, 3, clock.now());
    // Tick 4: axis 2 dispatches and ACK confirms (`Done`); driver exposes all 3 dispatched axes.
    clock.advance(Duration::from_millis(5));
    drv.en_mask = 0x7;
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &done, 3, clock.now());

    let mut records = Vec::new();
    let _ = tap.sort_and_drain(|_, k| records.push(k));
    let (sent, deferred, refused) = pr4a_count_enable_sent_per_axis(&records, 3);
    assert_eq!(
        sent,
        vec![1, 1, 1],
        "progressive multi-tick enable must report Sent strictly once per axis, got sent={sent:?} records={records:?}"
    );
    assert_eq!(
        deferred,
        vec![0, 0, 0],
        "already-dispatched axes must not be overwritten with Deferred, got deferred={deferred:?}"
    );
    assert_eq!(refused, vec![0, 0, 0]);

    // 2. Feetech all-axis batch: Pending with cur_en == full_mask -> Pending (ACK wait) -> Done.
    let mut fdrv = ProgEnableDrv { en_mask: 0x7, clock: clock.clone() };
    let mut ftap = ReleaseTapBuffer::new();
    ftap.tap_torque_progress_post_call(&fdrv, WriteKind::Enable, 0, &pending, 3, clock.now());
    clock.advance(Duration::from_millis(5));
    ftap.tap_torque_progress_post_call(&fdrv, WriteKind::Enable, 0, &pending, 3, clock.now());
    clock.advance(Duration::from_millis(5));
    fdrv.en_mask = 0; // driver clears rt.active on Done
    ftap.tap_torque_progress_post_call(&fdrv, WriteKind::Enable, 0, &done, 3, clock.now());
    let mut frecords = Vec::new();
    let _ = ftap.sort_and_drain(|_, k| frecords.push(k));
    let (fsent, fdef, fref) = pr4a_count_enable_sent_per_axis(&frecords, 3);
    assert_eq!(
        fsent,
        vec![1, 1, 1],
        "batch enable Pending->Pending->Done must report Sent strictly once per axis, got sent={fsent:?} records={frecords:?}"
    );
    assert_eq!(
        fdef,
        vec![0, 0, 0],
        "batch enable ACK-wait Pending ticks must not emit Deferred for already-sent axes, got deferred={fdef:?}"
    );
    assert_eq!(fref, vec![0, 0, 0]);
}

/// Gap 5 test 2: Distinguish zero-progress refusal, partial-progress refusal, and post-dispatch
/// poll errors (never fabricating a pre-send refusal for already-dispatched axes).
#[test]
fn pr4a_gap5_zero_progress_refusal_vs_partial_and_post_dispatch_poll_error() {
    use armd::driver::{ArmDriverError, TorqueProgress};
    use armd::torque::shadow_tap::ReleaseTapBuffer;

    struct PollErrDrv {
        en_mask: u64,
        clock: Arc<MockClock>,
    }
    impl ArmDriver for PollErrDrv {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
            Ok(vec![armd::model::JointState::default(); 3])
        }
        fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn is_enabled(&self) -> bool { false }
        fn clock_now(&self) -> Instant { self.clock.now() }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
    }
    impl ShadowExt for PollErrDrv {
        fn shadow_vendor_kind(&self) -> VendorKind { VendorKind::Feetech }
        fn uses_post_call_executor_tap(&self) -> bool { true }
        fn enable_attempt_id(&self) -> u64 { 1 }
        fn enable_dispatched_mask(&self) -> u64 { self.en_mask }
    }

    let clock = Arc::new(MockClock::new());
    let pending: Result<TorqueProgress, ArmDriverError> =
        Ok(TorqueProgress::Pending { wake: clock.now() });
    let err_estop: Result<TorqueProgress, ArmDriverError> = Err(ArmDriverError::EstopInhibited);

    // Post-dispatch poll error: all 3 axes dispatched on tick 1, then poll fails with EstopInhibited.
    let drv = PollErrDrv { en_mask: 0x7, clock: clock.clone() };
    let mut tap = ReleaseTapBuffer::new();
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &pending, 3, clock.now());
    clock.advance(Duration::from_millis(5));
    tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &err_estop, 3, clock.now());

    let mut records = Vec::new();
    let _ = tap.sort_and_drain(|_, k| records.push(k));
    let (sent, deferred, refused) = pr4a_count_enable_sent_per_axis(&records, 3);
    assert_eq!(sent, vec![1, 1, 1], "dispatched axes recorded once");
    assert_eq!(deferred, vec![0, 0, 0]);
    assert_eq!(
        refused,
        vec![0, 0, 0],
        "post-dispatch poll error must NOT fabricate a pre-send refusal for already-dispatched axes: {records:?}"
    );

    // Zero-progress refusal on Feetech (enable_dispatched_mask == 0) must record Batch attribution
    // explicitly rather than guessing a single axis.
    let zdrv = PollErrDrv { en_mask: 0, clock: clock.clone() };
    let mut ztap = ReleaseTapBuffer::new();
    let err_lease: Result<TorqueProgress, ArmDriverError> = Err(ArmDriverError::LeaseFenced);
    ztap.tap_torque_progress_post_call(&zdrv, WriteKind::Enable, 0, &err_lease, 3, clock.now());
    let mut zrecs = Vec::new();
    let _ = ztap.sort_and_drain_records(|r| zrecs.push(r));
    assert_eq!(zrecs.len(), 1);
    assert_eq!(
        zrecs[0].attribution,
        armd::torque::shadow_dispatch::DispatchAttribution::Batch,
        "zero-progress refusal must explicitly record Batch attribution"
    );
    assert!(matches!(
        zrecs[0].kind,
        ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            kind: WriteKind::Enable,
            target_mask,
            outcomes,
            ..
        }) if target_mask == ChannelMask::from_count(3)
            && outcomes[0] == MotorWriteOutcome::RejectedStale
            && outcomes[1] == MotorWriteOutcome::RejectedStale
            && outcomes[2] == MotorWriteOutcome::RejectedStale
    ));

    // Partial-progress refusal on a per-axis driver (axis 0 sent, then Err) must attribute refusal
    // strictly to the first unsent axis (axis 1) with PerAxis attribution.
    struct PerAxisPartDrv { en_mask: u64, clock: Arc<MockClock> }
    impl ArmDriver for PerAxisPartDrv {
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> { Ok(vec![]) }
        fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn is_enabled(&self) -> bool { false }
        fn clock_now(&self) -> Instant { self.clock.now() }
        fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
        fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
    }
    impl ShadowExt for PerAxisPartDrv {
        fn shadow_vendor_kind(&self) -> VendorKind { VendorKind::RobStride }
        fn uses_post_call_executor_tap(&self) -> bool { true }
        fn enable_attempt_id(&self) -> u64 { 1 }
        fn enable_dispatched_mask(&self) -> u64 { self.en_mask }
    }
    let pdrv = PerAxisPartDrv { en_mask: 0x1, clock: clock.clone() };
    let mut ptap = ReleaseTapBuffer::new();
    ptap.tap_torque_progress_post_call(&pdrv, WriteKind::Enable, 0, &pending, 3, clock.now());
    clock.advance(Duration::from_millis(5));
    ptap.tap_torque_progress_post_call(&pdrv, WriteKind::Enable, 0, &err_lease, 3, clock.now());
    let mut precs = Vec::new();
    let _ = ptap.sort_and_drain_records(|r| precs.push(r));
    assert_eq!(precs.len(), 2, "expected 1 Sent(axis0) + 1 Refused(axis1): {precs:?}");
    assert_eq!(precs[1].attribution, armd::torque::shadow_dispatch::DispatchAttribution::PerAxis);
    assert!(matches!(
        precs[1].kind,
        ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            kind: WriteKind::Enable,
            target_mask,
            outcomes,
            ..
        }) if target_mask == ChannelMask::bit(1)
            && outcomes[1] == MotorWriteOutcome::RejectedStale
    ));
}

/// Gap 5 test 3: SimArmDriver — early pre-send error before staging produces one refusal record;
/// multi-tick enable Pending->Done produces one dispatch record (no double-count even via tap);
/// post-dispatch poll error does not fabricate a pre-send refusal.
#[test]
fn pr4a_gap5_sim_multi_tick_enable_early_error_and_poll_error() {
    use armd::driver::{ArmDriverError, TorqueProgress};
    use armd::sim_driver::{SimArmDriver, SimCommand, SimMode, SimState};
    use armd::torque::shadow_tap::ReleaseTapBuffer;
    use std::net::UdpSocket;
    use std::sync::atomic::{AtomicU64, Ordering};

    let peer = UdpSocket::bind("127.0.0.1:0").expect("bind udp peer");
    peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let addr = peer.local_addr().unwrap().to_string();
    let dof = 3usize;
    let session = 42u64;
    let writer_id = 1u64;

    let (mut sim_drv, driver_addr) = std::thread::scope(|scope| {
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
                session,
                writer_id,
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
            driver_addr
        });
        let drv = SimArmDriver::connect(&addr, dof).expect("connect sim driver");
        let driver_addr = responder.join().unwrap();
        (drv, driver_addr)
    });

    let estop_epoch = Arc::new(AtomicU64::new(0));
    let estop_latched = Arc::new(AtomicU64::new(0));
    sim_drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        estop_epoch.clone(),
        estop_latched.clone(),
    ));
    sim_drv.set_shadow_enabled(true);

    let mut cfg = build_dm_config(true);
    cfg.dof = dof;
    cfg.joint_names = vec!["j1".into(), "j2".into(), "j3".into()];
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);

    // 3a. Early pre-send error before staging (E-Stop inhibited before send_ref stages WriteResult).
    estop_latched.store(1, Ordering::SeqCst);
    let now = Instant::now();
    let res_early = sim_drv.begin_torque(true);
    assert!(
        matches!(res_early, Err(ArmDriverError::EstopInhibited)),
        "expected EstopInhibited before staging, got {res_early:?}"
    );
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_early, dof, now);
    let pending_early = rt.test_commit_and_peek_pending();
    let early_kinds: Vec<ShadowInputKind> = pending_early.into_iter().map(|x| x.4).collect();
    let (_, _, early_refused) = pr4a_count_enable_sent_per_axis(&early_kinds, dof);
    assert_eq!(
        early_refused,
        vec![1, 1, 1],
        "Sim early error before staging must still produce one refusal record, got {early_kinds:?}"
    );
    rt.flush_and_drain_sync();

    // 3a-deferred (R1 Major 4): release-cutoff `TxDeferred` before staging must classify as
    // `MotorWriteOutcome::Deferred` (never `Failed`) with `DispatchAttribution::Batch`.
    {
        use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
        use armd::torque::shadow_dispatch::DispatchAttribution;
        estop_latched.store(0, Ordering::SeqCst);
        let past_cutoff = Instant::now().checked_sub(Duration::from_millis(5)).unwrap_or_else(Instant::now);
        sim_drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: past_cutoff,
            rx_remaining: 8,
            tx_remaining: 1,
        });
        let res_def = sim_drv.begin_torque_budgeted(true, 0);
        assert!(
            matches!(res_def, Err(ArmDriverError::TxDeferred { .. })),
            "expired release cutoff on Sim must return TxDeferred, got {res_def:?}"
        );
        rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_def, dof, Instant::now());
        let _ = sim_drv.end_release();
        let pending_def = rt.test_commit_and_peek_pending();
        let def_kinds: Vec<ShadowInputKind> = pending_def.into_iter().map(|x| x.4).collect();
        let (dsent, ddef, dref) = pr4a_count_enable_sent_per_axis(&def_kinds, dof);
        assert_eq!(dsent, vec![0, 0, 0]);
        assert_eq!(
            ddef,
            vec![1, 1, 1],
            "Sim release-cutoff TxDeferred must be classified as Deferred, not Failed: {def_kinds:?}"
        );
        assert_eq!(
            dref,
            vec![0, 0, 0],
            "Sim release-cutoff TxDeferred must not be classified as Failed/RejectedStale: {def_kinds:?}"
        );
        rt.flush_and_drain_sync();
        let (_, _, attr_def) = hub
            .test_last_record_provenance()
            .expect("TxDeferred record provenance");
        assert_eq!(attr_def, DispatchAttribution::Batch);
    }

    // Clear E-Stop for multi-tick enable.
    estop_latched.store(0, Ordering::SeqCst);
    let res_begin = sim_drv.begin_torque(true);
    assert!(matches!(res_begin, Ok(TorqueProgress::Pending { .. })), "begin_torque: {res_begin:?}");
    // Receive the enable UDP command from sim_drv.
    let mut pkt = [0u8; 4096];
    let (n, _) = peer.recv_from(&mut pkt).expect("recv sim enable cmd");
    let cmd: SimCommand = serde_json::from_slice(&pkt[..n]).unwrap();
    assert_eq!(cmd.enable, Some(true));

    // Also test direct ReleaseTapBuffer tap does not double-count a driver that stages its own writes.
    let mut direct_tap = ReleaseTapBuffer::new();
    direct_tap.tap_torque_progress_post_call(&sim_drv, WriteKind::Enable, 0, &res_begin, dof, Instant::now());
    let mut direct_recs = Vec::new();
    let _ = direct_tap.sort_and_drain(|_, k| direct_recs.push(k));
    assert!(
        direct_recs.is_empty(),
        "ReleaseTapBuffer must not duplicate WriteResult for a driver that stages its own writes: {direct_recs:?}"
    );

    // 3b. Multi-tick enable via ShadowRuntime: Pending -> Pending -> Done(Confirmed).
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_begin, dof, Instant::now());
    let res_poll1 = sim_drv.poll_torque(Instant::now() + Duration::from_millis(5));
    assert!(matches!(res_poll1, Ok(TorqueProgress::Pending { .. })));
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_poll1, dof, Instant::now());

    // Peer sends ACK for cmd.seq.
    let ack = SimState {
        v: 2,
        kind: "state".into(),
        session,
        writer_id,
        hello_nonce: None,
        seq: 2,
        applied_seq: cmd.seq,
        enable_seq: cmd.seq,
        modes: vec![SimMode::PosVel; dof],
        mode_seq: vec![0; dof],
        enabled: true,
        q: vec![0.0; dof],
        dq: vec![0.0; dof],
        tau: vec![0.0; dof],
        temp: vec![30.0; dof],
        loads: None,
        t: 0.02,
    };
    peer.send_to(&serde_json::to_vec(&ack).unwrap(), driver_addr).unwrap();
    let mut res_done = Err(ArmDriverError::Protocol("not polled".into()));
    for _ in 0..50 {
        let r = sim_drv.poll_torque(Instant::now() + Duration::from_millis(5));
        if matches!(r, Ok(TorqueProgress::Done(_))) {
            res_done = r;
            break;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(matches!(res_done, Ok(TorqueProgress::Done(_))), "expected Done, got {res_done:?}");
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_done, dof, Instant::now());

    let pending_multi = rt.test_commit_and_peek_pending();
    let multi_kinds: Vec<ShadowInputKind> = pending_multi.into_iter().map(|x| x.4).collect();
    let (msent, mdef, mref) = pr4a_count_enable_sent_per_axis(&multi_kinds, dof);
    assert_eq!(msent, vec![1, 1, 1], "Sim multi-tick enable must report Sent once per axis: {multi_kinds:?}");
    assert_eq!(mdef, vec![0, 0, 0]);
    assert_eq!(mref, vec![0, 0, 0]);
    rt.flush_and_drain_sync();

    // 3c. Post-dispatch poll error on Sim: begin_torque sends & stages Sent, then E-Stop latches
    // before poll_torque -> poll_torque returns Err(EstopInhibited) which must NOT emit a refusal.
    let res_begin2 = sim_drv.begin_torque(true);
    assert!(matches!(res_begin2, Ok(TorqueProgress::Pending { .. })));
    let _ = peer.recv_from(&mut pkt);
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_begin2, dof, Instant::now());
    estop_latched.store(1, Ordering::SeqCst);
    let res_poll_err = sim_drv.poll_torque(Instant::now() + Duration::from_millis(5));
    assert!(matches!(res_poll_err, Err(ArmDriverError::EstopInhibited)));
    rt.tap_driver_torque_progress_post_call(&mut sim_drv, WriteKind::Enable, 0, &res_poll_err, dof, Instant::now());

    let pending_post = rt.test_commit_and_peek_pending();
    let post_kinds: Vec<ShadowInputKind> = pending_post.into_iter().map(|x| x.4).collect();
    let (psent, pdef, pref) = pr4a_count_enable_sent_per_axis(&post_kinds, dof);
    assert_eq!(psent, vec![1, 1, 1]);
    assert_eq!(pdef, vec![0, 0, 0]);
    assert_eq!(
        pref,
        vec![0, 0, 0],
        "Sim post-dispatch poll error must NOT fabricate a pre-send refusal: {post_kinds:?}"
    );
    // 3b-batch (R1 Major 4): Sim's staged UDP batch WriteResult must preserve Batch provenance.
    rt.flush_and_drain_sync();
    {
        use armd::torque::shadow_dispatch::DispatchAttribution;
        let (_, _, attr_staged) = hub
            .test_last_record_provenance()
            .expect("Sim staged UDP batch record provenance");
        assert_eq!(
            attr_staged,
            DispatchAttribution::Batch,
            "Sim staged UDP batch WriteResult must preserve DispatchAttribution::Batch"
        );
    }
}

/// Gap 6: Undrained driver staging records (plus already-dropped records) at exit must mark
/// the owner's tail interval unverifiable BEFORE any runtime tail replay — across both
/// drop/reclaim interleavings (runtime drops before driver; driver drops + another hub reclaims
/// before runtime drops).
#[test]
fn pr4a_gap6_driver_staging_undrained_at_exit_and_interleaving() {
    let cfg = build_dm_config(true);

    // --- Interleaving 1: runtime drops & reclaims BEFORE driver staging drops (with overflowed records too) ---
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 1,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        assert!(!hub.snapshot().ring.interval_unverifiable);
        assert!(!hub.snapshot().ring.tail_unverifiable);
        assert_eq!(hub.snapshot().events_processed, 1);

        let mut staging = armd::torque::shadow::ShadowDriverStaging::new(true);
        staging.attach_overflow(Some(Arc::clone(rt.overflow_atomics())));
        // Fill all DRIVER_SHADOW_STAGING_CAP slots + 2 already-dropped overflow records.
        for i in 0..(DRIVER_SHADOW_STAGING_CAP + 2) {
            staging.push(ShadowDriverObs::SerialTimeout {
                device: (i % 4) as u8,
                now: clock.now(),
            });
        }
        clock.advance(Duration::from_millis(5));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );

        // Runtime drops and hub drains BEFORE staging drops!
        drop(rt);
        hub.drain_now();
        let mid_snap = hub.snapshot();
        assert_eq!(
            mid_snap.ring.driver_staging_undrained_at_exit,
            DRIVER_SHADOW_STAGING_CAP as u64,
            "owner runtime retirement must carry undrained staging count before publication: {mid_snap:?}"
        );
        assert!(mid_snap.ring.tail_unverifiable);
        assert!(mid_snap.ring.interval_unverifiable);
        assert_eq!(
            mid_snap.ring.staging_dropped_records,
            (DRIVER_SHADOW_STAGING_CAP + 2) as u64,
            "already-dropped staging records must also be carried into retirement: {mid_snap:?}"
        );
        assert_eq!(
            mid_snap
                .comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "tail Stop must NOT be compared as verifiable after driver staging loss: {mid_snap:?}"
        );

        // Now drop staging and drain again: must NOT double-count!
        drop(staging);
        hub.drain_now();
        let after_snap = hub.snapshot();
        assert_eq!(
            after_snap.ring.driver_staging_undrained_at_exit,
            DRIVER_SHADOW_STAGING_CAP as u64,
            "subsequent staging reclaim must not double-count already-claimed exit loss: {after_snap:?}"
        );
        assert_eq!(
            after_snap.ring.staging_dropped_records,
            (DRIVER_SHADOW_STAGING_CAP + 2) as u64
        );
    }

    // --- Interleaving 2: driver staging drops FIRST, unrelated hub2 drains global stack, THEN runtime drops ---
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt1, hub1) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let (_rt2, hub2) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));

        let mut staging = armd::torque::shadow::ShadowDriverStaging::new(true);
        staging.attach_overflow(Some(Arc::clone(rt1.overflow_atomics())));
        for ch in 0..3u8 {
            staging.push(ShadowDriverObs::SerialTimeout {
                device: ch,
                now: clock.now(),
            });
        }
        clock.advance(Duration::from_millis(5));
        rt1.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );

        // Driver staging drops FIRST; unrelated hub2 runs reclaim_retired_driver_staging() BEFORE rt1 drops!
        drop(staging);
        hub2.drain_now();
        let snap2 = hub2.snapshot();
        assert_eq!(
            snap2.ring.driver_staging_undrained_at_exit, 0,
            "unrelated hub2 must NOT absorb hub1's staging loss"
        );
        assert!(!snap2.ring.tail_unverifiable);

        // Now rt1 drops and hub1 drains: hub1's tail Stop MUST still be marked unverifiable BEFORE replay!
        drop(rt1);
        hub1.drain_now();
        let snap1 = hub1.snapshot();
        assert_eq!(snap1.ring.driver_staging_undrained_at_exit, 3, "hub1 must receive exact undrained count: {snap1:?}");
        assert!(snap1.ring.tail_unverifiable, "hub1 tail must be unverifiable: {snap1:?}");
        assert!(snap1.ring.interval_unverifiable, "hub1 interval must be unverifiable: {snap1:?}");
        assert_eq!(
            snap1
                .comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "hub1 tail Stop must NOT be compared as verifiable even when hub2 reclaimed staging first: {snap1:?}"
        );
    }

    // --- Interleaving 3 (R1 Major 1): foreign hub subtracts live counts and PAUSES before
    // publishing cutoff; owner rt1 retires and hub1 drains DURING that pause window ---
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt1, hub1) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let (_rt2, hub2) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));

        let mut staging = armd::torque::shadow::ShadowDriverStaging::new(true);
        staging.attach_overflow(Some(Arc::clone(rt1.overflow_atomics())));
        for ch in 0..3u8 {
            staging.push(ShadowDriverObs::SerialTimeout {
                device: ch,
                now: clock.now(),
            });
        }
        clock.advance(Duration::from_millis(5));
        rt1.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );

        let paused_tx = Arc::new((std::sync::Mutex::new(false), std::sync::Condvar::new()));
        let resume_tx = Arc::new((std::sync::Mutex::new(false), std::sync::Condvar::new()));
        let paused_hook = Arc::clone(&paused_tx);
        let resume_hook = Arc::clone(&resume_tx);
        let ov1_ptr = Arc::as_ptr(rt1.overflow_atomics()) as usize;
        armd::torque::shadow_staging::set_test_foreign_reclaim_after_claim_hook(
            ov1_ptr,
            Some(Box::new(move || {
                {
                    let mut p = paused_hook.0.lock().unwrap();
                    *p = true;
                    paused_hook.1.notify_all();
                }
                let mut r = resume_hook.0.lock().unwrap();
                while !*r {
                    r = resume_hook.1.wait(r).unwrap();
                }
            })),
        );

        drop(staging);
        let hub2_t = Arc::clone(&hub2);
        let foreign = std::thread::spawn(move || {
            hub2_t.drain_now();
        });

        // Wait until the foreign reclaim thread has subtracted ov1's live counts and paused.
        {
            let mut p = paused_tx.0.lock().unwrap();
            while !*p {
                p = paused_tx.1.wait(p).unwrap();
            }
        }

        // Owner retires and drains its tail DURING the foreign pause window!
        drop(rt1);
        hub1.drain_now();
        let mid_snap = hub1.snapshot();

        // Release foreign thread regardless of assertion result so it never leaks.
        {
            let mut r = resume_tx.0.lock().unwrap();
            *r = true;
            resume_tx.1.notify_all();
        }
        foreign.join().unwrap();
        armd::torque::shadow_staging::set_test_foreign_reclaim_after_claim_hook(0, None);

        assert!(
            mid_snap.ring.tail_unverifiable,
            "owner retirement during foreign post-claim pause must observe tail_unverifiable: {mid_snap:?}"
        );
        assert!(
            mid_snap.ring.interval_unverifiable,
            "owner retirement during foreign post-claim pause must latch interval_unverifiable: {mid_snap:?}"
        );
        assert_eq!(
            mid_snap
                .comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "owner tail Stop MUST NOT be credited during foreign post-claim pause: {mid_snap:?}"
        );

        // Wait briefly in case a sibling parallel test thread reclaimed ov1 from the global stack.
        let deadline = Instant::now() + Duration::from_secs(1);
        let mut final_snap = hub1.snapshot();
        while final_snap.ring.driver_staging_undrained_at_exit == 0 && Instant::now() < deadline {
            std::thread::yield_now();
            hub1.drain_now();
            final_snap = hub1.snapshot();
        }
        assert_eq!(
            final_snap.ring.driver_staging_undrained_at_exit, 3,
            "final undrained count must match after foreign thread resumes: {final_snap:?}"
        );
        assert_eq!(final_snap.ring.staging_dropped_records, 3);
        assert_eq!(
            final_snap
                .comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "tail Stop must stay uncredited after foreign thread resumes: {final_snap:?}"
        );
    }
}

/// Item 3 (updated for PR4a-2 step 2 partial-drain contract):
/// Partial staging drain (`out.len() < staging.len()`) must consume only the supplied prefix,
/// claim `staging_live_undrained` by copied count, retain the suffix and accumulated overflow
/// metadata, and report `dropped` + its loss boundary ONLY when `remaining == 0`.
#[test]
fn pr4a_item3_short_staging_drain_marks_later_inputs_unverifiable() {
    let cfg = build_dm_config(true);
    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));

    let t0 = clock.now();
    // Enqueue a LATER Stop at t0 + 2000 ms into pending_inputs first.
    rt.enqueue_at(
        t0 + Duration::from_millis(2000),
        ShadowInputKind::Stop {
            kind: StopKind::Stop,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );

    // Stage 1024 + 3 earlier driver observations so push overflows by 3 at t0 + 1024..=1026 ms
    // (strictly BEFORE the Stop at t0 + 2000 ms).
    let mut staging = armd::torque::shadow::ShadowDriverStaging::new(true);
    staging.attach_overflow(Some(Arc::clone(rt.overflow_atomics())));
    for ms in 0..(armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP as u64 + 3) {
        staging.push(ShadowDriverObs::SerialTimeout {
            device: 0,
            now: t0 + Duration::from_millis(ms),
        });
    }
    // Partial prefix drain of 2 records must NOT treat the short slice as loss and must NOT
    // report push-overflow `dropped` yet while records remain.
    let mut first_drain = armd::torque::shadow::ShadowStagingDrain::default();
    rt.drain_driver_staging_into_fifo(|scratch| {
        first_drain = staging.drain_into(&mut scratch[..2]);
        first_drain
    });
    assert_eq!(first_drain.copied, 2);
    assert_eq!(first_drain.remaining, armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP - 2);
    assert_eq!(first_drain.dropped, 0, "dropped must be held until remaining == 0");
    assert_eq!(staging.len(), armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP - 2);

    // Draining a second partial slice still keeps remaining suffix intact without loss.
    let mut scratch_part = [None; 4];
    let second_drain = staging.drain_into(&mut scratch_part);
    assert_eq!(second_drain.copied, 4);
    assert_eq!(second_drain.remaining, armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP - 6);
    assert_eq!(second_drain.dropped, 0);

    // Discard remaining in-flight records into a fresh full drain to verify boundary on final drain.
    // Use a small fresh runtime to verify exact cutoff seq with partial drains + push overflow:
    let (mut rt2, hub2) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    rt2.enqueue_at(
        t0 + Duration::from_millis(2000),
        ShadowInputKind::Stop {
            kind: StopKind::Stop,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    let mut st2 = armd::torque::shadow::ShadowDriverStaging::new(true);
    st2.attach_overflow(Some(Arc::clone(rt2.overflow_atomics())));
    for ms in 10..15u64 {
        st2.push(ShadowDriverObs::SerialTimeout {
            device: 0,
            now: t0 + Duration::from_millis(ms),
        });
    }
    // Drain 2, then 3 -> zero loss, all 5 + Stop verified cleanly!
    let mut d1 = armd::torque::shadow::ShadowStagingDrain::default();
    rt2.drain_driver_staging_into_fifo(|scratch| {
        d1 = st2.drain_into(&mut scratch[..2]);
        d1
    });
    assert_eq!((d1.copied, d1.remaining, d1.dropped), (2, 3, 0));
    let mut d2 = armd::torque::shadow::ShadowStagingDrain::default();
    rt2.drain_driver_staging_into_fifo(|scratch| {
        d2 = st2.drain_into(&mut scratch[..8]);
        d2
    });
    assert_eq!((d2.copied, d2.remaining, d2.dropped), (3, 0, 0));
    rt2.flush_and_drain_sync();
    let snap2 = hub2.snapshot();
    assert!(!snap2.ring.interval_unverifiable, "partial drain must NOT mark unverifiable: {snap2:?}");
    assert_eq!(snap2.ring.staging_dropped_records, 0);
    assert_eq!(snap2.ring.short_staging_drain_dropped, 0);
    assert_eq!(
        snap2.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
            .comparisons,
        5
    );
    assert_eq!(
        snap2.comparisons_by_kind
            .get(armd::torque::shadow::ShadowEventKind::Stop)
            .comparisons,
        1
    );
    drop(staging);
    rt.flush_and_drain_sync();
    assert!(hub.snapshot().ring.interval_unverifiable);
}

/// R1 Major 5 (updated for PR4a-2 step 2 partial-drain contract):
/// 1. `scratch[..0]` partial staging drain copies 0 records without dropping any staged records;
///    a subsequent full drain recovers every record cleanly.
/// 2. Lost prefix from Feetech quarantine history ring overwrite (`copy_line_quarantines_since`
///    dropping oldest entries) must conservatively cut off rather than crediting kept suffix
///    entries or a queued Stop before `max_kept_key`.
#[test]
fn pr4a_item3_zero_slice_short_drain_and_feetech_quarantine_lost_prefix() {
    // --- 1. `scratch[..0]` partial staging drain preserves all 5 records without loss ---
    {
        let cfg = build_dm_config(true);
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));

        let t0 = clock.now();
        rt.enqueue_at(
            t0 + Duration::from_millis(20),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );

        let mut staging = armd::torque::shadow::ShadowDriverStaging::new(true);
        staging.attach_overflow(Some(Arc::clone(rt.overflow_atomics())));
        for ms in 10..15u64 {
            staging.push(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(ms),
            });
        }
        let mut zero_drain = armd::torque::shadow::ShadowStagingDrain::default();
        rt.drain_driver_staging_into_fifo(|scratch| {
            zero_drain = staging.drain_into(&mut scratch[..0]);
            zero_drain
        });
        assert_eq!((zero_drain.copied, zero_drain.remaining, zero_drain.dropped), (0, 5, 0));
        let mut rest_drain = armd::torque::shadow::ShadowStagingDrain::default();
        rt.drain_driver_staging_into_fifo(|scratch| {
            rest_drain = staging.drain_into(scratch);
            rest_drain
        });
        assert_eq!((rest_drain.copied, rest_drain.remaining, rest_drain.dropped), (5, 0, 0));
        rt.flush_and_drain_sync();

        let snap = hub.snapshot();
        assert!(!snap.ring.interval_unverifiable, "zero-slice partial drain must not lose records: {snap:?}");
        assert_eq!(snap.ring.short_staging_drain_dropped, 0);
        assert_eq!(snap.ring.short_staging_drain_events, 0);
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            5
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            1
        );
    }

    // --- 2. Feetech quarantine ring lost prefix (`copy_line_quarantines_since` drops oldest 8) ---
    {
        struct DummyFt(Arc<MockClock>);
        impl Transport for DummyFt {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.0.clone() as Arc<dyn DriverClock>) }
        }

        let clock = Arc::new(MockClock::new());
        let mut drv = FeetechArmDriver::new(DummyFt(clock.clone()), vec![1, 2]);
        drv.set_shadow_enabled(true);

        let cfg = build_feetech_6dof_config(true);
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));

        // Trigger 40 quarantines (> LINE_QUARANTINE_HISTORY_CAP = 32) without polling shadow so the
        // circular quarantine ring overwrites its oldest 8 entries (lost prefix at t0+5..40 ms!).
        let t0 = clock.now();
        for _ in 0..40u64 {
            clock.advance(Duration::from_millis(5));
            drv.testing_enter_line_quarantine();
        }
        // Confirm real Feetech quarantine history reports a lost prefix (`copied=32, dropped=8`).
        let mut probe = [(None, 0u64); 32];
        let (copied_probe, _, dropped_probe) = drv.copy_line_quarantines_since(0, &mut probe);
        assert_eq!(
            (copied_probe, dropped_probe),
            (32, 8),
            "Feetech quarantine ring must overflow and drop 8-entry prefix"
        );

        // Queue a Stop at t0 + 100 ms (STRICTLY BEFORE max_kept quarantine timestamp at t0 + 200 ms!),
        // then pull driver quarantines via post-call tap and flush.
        rt.enqueue_at(
            t0 + Duration::from_millis(100),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.tap_driver_quarantines_post_call(&drv);
        rt.flush_and_drain_sync();

        let snap = hub.snapshot();
        assert!(snap.ring.interval_unverifiable, "quarantine prefix loss must latch unverifiable: {snap:?}");
        assert!(snap.ring.staging_dropped_records >= dropped_probe);
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::Stop)
                .comparisons,
            0,
            "Stop queued before max_kept quarantine must NOT be credited after lost prefix: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(armd::torque::shadow::ShadowEventKind::SerialTimeout)
                .comparisons,
            0,
            "kept quarantine suffix after lost prefix must NOT be credited: {snap:?}"
        );
    }
}

/// Item 4: `ShadowRecord` provenance (`enforced: false`, `dispatch_attempt_id`, `dispatch_attribution`),
/// `GET /api/v1/diagnostics/shadow-blackbox` new counters + `tail_unverifiable`, and
/// `scripts/torque_shadow_report.py` text, JSON, and `--strict` reporting.
#[tokio::test]
async fn pr4a_item4_provenance_diagnostics_and_report_script() {
    // 1. Verify ShadowRecord provenance fields (enforced == false, dispatch_attempt_id > 0, Batch attribution).
    {
        use armd::driver::{ArmDriverError, TorqueProgress};
        use armd::torque::shadow_dispatch::DispatchAttribution;

        struct BatchEnDrv(Arc<MockClock>);
        impl ArmDriver for BatchEnDrv {
            fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> { Ok(vec![]) }
            fn write_joint_targets(&mut self, _: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
            fn is_enabled(&self) -> bool { false }
            fn clock_now(&self) -> Instant { self.0.now() }
            fn shadow_ext(&self) -> Option<&dyn ShadowExt> { Some(self) }
            fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { Some(self) }
        }
        impl ShadowExt for BatchEnDrv {
            fn shadow_vendor_kind(&self) -> VendorKind { VendorKind::Feetech }
            fn uses_post_call_executor_tap(&self) -> bool { true }
            fn enable_attempt_id(&self) -> u64 { 1 }
            fn enable_dispatched_mask(&self) -> u64 { 0x3f }
            fn enable_dispatch_attribution(&self) -> DispatchAttribution { DispatchAttribution::Batch }
        }
        let clock = Arc::new(MockClock::new());
        let ft_cfg = build_feetech_6dof_config(true);
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&ft_cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        let mut drv = BatchEnDrv(clock.clone());
        let now = clock.now();
        rt.enqueue_at(
            now,
            ShadowInputKind::EnableStart {
                live_op_id: 77,
                enable_deadline_at: Some(now + Duration::from_millis(620)),
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: false,
            },
        );
        rt.flush_and_drain_sync();
        let (enforced_es, attempt_es, _) = hub
            .test_last_record_provenance()
            .expect("EnableStart record provenance");
        assert!(!enforced_es, "PR4a ShadowRecord.enforced must always be false");
        assert!(attempt_es > 0, "EnableStart must carry non-zero dispatch_attempt_id");

        let pending: Result<TorqueProgress, ArmDriverError> =
            Ok(TorqueProgress::Pending { wake: now });
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &pending, 6, now);
        rt.flush_and_drain_sync();
        let (enforced_wr, attempt_wr, attr_wr) = hub
            .test_last_record_provenance()
            .expect("WriteResult(Enable) record provenance");
        assert!(!enforced_wr, "PR4a ShadowRecord.enforced must always be false");
        assert_eq!(
            attempt_wr, attempt_es,
            "WriteResult(Enable) must carry the matching enable attempt_id"
        );
        assert_eq!(
            attr_wr,
            DispatchAttribution::Batch,
            "Feetech batch enable record must carry DispatchAttribution::Batch"
        );
    }

    // 2. Verify GET /api/v1/diagnostics, GET /api/v1/diagnostics/shadow-blackbox, bb_shadow.jsonl,
    //    and scripts/torque_shadow_report.py with non-zero new counters and tail_unverifiable=true.
    let dir = tempfile::tempdir().expect("tempdir");
    let cfg = build_dm_config(true);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.torque_shadow_hub()
        .attach_blackbox_dir(dir.path(), 9, Instant::now())
        .expect("attach bb_shadow dir");

    {
        let ov = Arc::clone(sup.torque_shadow_hub().overflow_atomics());
        ov.record_short_staging_drain(1);

        let mut st_exit = armd::torque::shadow::ShadowDriverStaging::new(true);
        st_exit.attach_overflow(Some(ov));
        for _ in 0..2 {
            st_exit.push(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: Instant::now(),
            });
        }
        drop(st_exit);

        let mut inner = sup.inner().write().await;
        inner.authorized_stop();
        inner.test_flush_and_drain_torque_shadow();
    }
    sup.torque_shadow_hub()
        .stop_and_flush_bounded(Duration::from_secs(2));

    let diag_state = armd::diagnostics::DiagnosticsState {
        blackbox_dir: Some(dir.path().to_path_buf()),
        boot: 9,
    };
    let detector = armd::api::proxy::DetectorUpstream::from_env();
    let grasp = armd::grasp::GraspDeps::http(detector.clone(), None);
    let app = armd::api::create_router_full(
        sup.clone(),
        detector,
        grasp,
        diag_state,
        OperatorAuth::disabled(),
    );

    let diag_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(diag_resp.status(), StatusCode::OK);
    let diag_bytes = axum::body::to_bytes(diag_resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let diag_json: serde_json::Value = serde_json::from_slice(&diag_bytes).unwrap();

    // Verify GET /api/v1/diagnostics/shadow-blackbox exposes new counters + tail_unverifiable + enforced:false.
    let bb_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(bb_resp.status(), StatusCode::OK);
    let bb_bytes = axum::body::to_bytes(bb_resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let bb_json: serde_json::Value = serde_json::from_slice(&bb_bytes).unwrap();
    assert_eq!(
        bb_json["enforced"].as_bool(),
        Some(false),
        "shadow-blackbox must report enforced=false in PR4a: {bb_json}"
    );
    assert_eq!(
        bb_json["driver_staging_undrained_at_exit"].as_u64(),
        Some(2),
        "shadow-blackbox must expose driver_staging_undrained_at_exit: {bb_json}"
    );
    assert_eq!(
        bb_json["short_staging_drain_dropped"].as_u64(),
        Some(1),
        "shadow-blackbox must expose short_staging_drain_dropped: {bb_json}"
    );
    assert_eq!(
        bb_json["short_staging_drain_events"].as_u64(),
        Some(1),
        "shadow-blackbox must expose short_staging_drain_events: {bb_json}"
    );
    assert_eq!(
        bb_json["tail_unverifiable"].as_bool(),
        Some(true),
        "shadow-blackbox must expose tail_unverifiable: {bb_json}"
    );

    // Verify scripts/torque_shadow_report.py shows new counters and tail_unverifiable in both text and --json.
    let diag_file = dir.path().join("diag.json");
    std::fs::write(&diag_file, serde_json::to_vec_pretty(&diag_json).unwrap()).unwrap();
    let script = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scripts/torque_shadow_report.py");
    let text_out = std::process::Command::new("python3")
        .arg(&script)
        .arg("--diagnostics-file")
        .arg(&diag_file)
        .output()
        .expect("run torque_shadow_report.py");
    assert!(
        text_out.status.success(),
        "report script text failed: {}",
        String::from_utf8_lossy(&text_out.stderr)
    );
    let text_stdout = String::from_utf8_lossy(&text_out.stdout);
    assert!(
        text_stdout.contains("tail_unverifiable=True")
            && text_stdout.contains("driver_staging_undrained_at_exit=2")
            && text_stdout.contains("short_staging_drain_dropped=1"),
        "report text table must show new counters and tail_unverifiable:\n{text_stdout}"
    );

    let json_out = std::process::Command::new("python3")
        .arg(&script)
        .arg("--diagnostics-file")
        .arg(&diag_file)
        .arg("--json")
        .output()
        .expect("run torque_shadow_report.py --json");
    assert!(
        json_out.status.success(),
        "report script --json failed: {}",
        String::from_utf8_lossy(&json_out.stderr)
    );
    let rep_json: serde_json::Value =
        serde_json::from_slice(&json_out.stdout).expect("parse report --json");
    assert_eq!(rep_json["tail_unverifiable"].as_bool(), Some(true));
    assert_eq!(rep_json["driver_staging_undrained_at_exit"].as_u64(), Some(2));
    assert_eq!(rep_json["short_staging_drain_dropped"].as_u64(), Some(1));
    assert_eq!(rep_json["short_staging_drain_events"].as_u64(), Some(1));

    let strict_out = std::process::Command::new("python3")
        .arg(&script)
        .arg("--diagnostics-file")
        .arg(&diag_file)
        .arg("--strict")
        .output()
        .expect("run torque_shadow_report.py --strict");
    assert_eq!(
        strict_out.status.code(),
        Some(1),
        "report script --strict must exit 1 when tail_unverifiable=true"
    );

    let bb_recs = bb_json["records"].as_array().expect("records array");
    assert!(
        bb_recs.iter().any(|r| r["event"] == "summary"
            && r["enforced"] == false
            && r["tail_unverifiable"] == true
            && r["driver_staging_undrained_at_exit"] == 2
            && r["short_staging_drain_dropped"] == 1),
        "bb_shadow.jsonl summary must include enforced=false, tail_unverifiable, and new counters: {bb_recs:?}"
    );
}

/// R1 Minor 2: `GET /api/v1/diagnostics/shadow-blackbox?prev=1` must scope counters strictly to
/// the previous boot's records and never leak current-boot live counters into `?prev=1`.
#[tokio::test]
async fn pr4a_minor2_shadow_blackbox_prev_boot_scopes_counters() {
    let dir = tempfile::tempdir().unwrap();
    // Seed boot 1 (previous boot) clean summary AND boot 1 dirty summary in two separate routers:
    // Case A: boot 1 clean, boot 2 (current) dirty -> ?prev=1 must NOT leak boot 2's dirty counters.
    let shadow_path = dir.path().join(SHADOW_BB_FILE);
    std::fs::write(
        &shadow_path,
        concat!(
            "{\"t_ms\":10,\"boot\":1,\"event\":\"summary\",\"owner\":\"legacy\",\"events\":5,",
            "\"comparisons\":5,\"unexplained\":0,\"invariant_violations\":0,",
            "\"interval_unverifiable\":false,\"tail_unverifiable\":false,",
            "\"driver_staging_undrained_at_exit\":0,\"short_staging_drain_dropped\":0,",
            "\"short_staging_drain_events\":0,\"ring_dropped\":0,\"staging_dropped\":0,",
            "\"enforced\":false}\n"
        ),
    )
    .unwrap();

    let cfg = build_dm_config(true);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let diag_state = armd::diagnostics::DiagnosticsState {
        blackbox_dir: Some(dir.path().to_path_buf()),
        boot: 2,
    };
    let detector = armd::api::proxy::DetectorUpstream::from_env();
    let grasp = armd::grasp::GraspDeps::http(detector.clone(), None);
    let app = armd::api::create_router_full(
        sup.clone(),
        detector,
        grasp,
        diag_state,
        OperatorAuth::disabled(),
    );

    // Dirty boot 2 (current boot) with exit undrained=3 and short drain=2.
    let ov = Arc::clone(sup.torque_shadow_hub().overflow_atomics());
    let mut st_exit = armd::torque::shadow::ShadowDriverStaging::new(true);
    st_exit.attach_overflow(Some(Arc::clone(&ov)));
    for ch in 0..3u8 {
        st_exit.push(ShadowDriverObs::SerialTimeout { device: ch, now: Instant::now() });
    }
    drop(st_exit);
    ov.record_short_staging_drain(2);
    sup.torque_shadow_hub().drain_now();

    // Current boot (boot 2) reflects current dirty counters.
    let cur_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(cur_resp.status(), StatusCode::OK);
    let cur_bytes = axum::body::to_bytes(cur_resp.into_body(), usize::MAX).await.unwrap();
    let cur_json: serde_json::Value = serde_json::from_slice(&cur_bytes).unwrap();
    assert_eq!(cur_json["boot"].as_u64(), Some(2));
    assert_eq!(cur_json["driver_staging_undrained_at_exit"].as_u64(), Some(3));
    assert_eq!(cur_json["short_staging_drain_dropped"].as_u64(), Some(2));
    assert_eq!(cur_json["tail_unverifiable"].as_bool(), Some(true));

    // Previous boot (?prev=1, boot 1) MUST reflect boot 1's clean counters, NOT boot 2's dirty ones!
    let prev_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox?prev=1")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(prev_resp.status(), StatusCode::OK);
    let prev_bytes = axum::body::to_bytes(prev_resp.into_body(), usize::MAX).await.unwrap();
    let prev_json: serde_json::Value = serde_json::from_slice(&prev_bytes).unwrap();
    assert_eq!(prev_json["boot"].as_u64(), Some(1));
    assert_eq!(prev_json["records"].as_array().map(|a| a.len()), Some(1));
    assert_eq!(
        prev_json["driver_staging_undrained_at_exit"].as_u64(),
        Some(0),
        "?prev=1 must NOT leak current boot's undrained counter: {prev_json}"
    );
    assert_eq!(
        prev_json["short_staging_drain_dropped"].as_u64(),
        Some(0),
        "?prev=1 must NOT leak current boot's short drain counter: {prev_json}"
    );
    assert_eq!(
        prev_json["tail_unverifiable"].as_bool(),
        Some(false),
        "?prev=1 must NOT leak current boot's tail_unverifiable: {prev_json}"
    );
    assert_eq!(
        prev_json["interval_unverifiable"].as_bool(),
        Some(false),
        "?prev=1 must NOT leak current boot's interval_unverifiable: {prev_json}"
    );
    assert!(
        prev_json.get("comparisons_by_kind").is_none(),
        "?prev=1 must NOT attach current boot's comparisons_by_kind: {prev_json}"
    );

    // Case B: boot 1 dirty (undrained=5, tail_unverifiable=true), boot 2 clean -> ?prev=1 reports boot 1's 5!
    let dir2 = tempfile::tempdir().unwrap();
    std::fs::write(
        dir2.path().join(SHADOW_BB_FILE),
        concat!(
            "{\"t_ms\":10,\"boot\":1,\"event\":\"summary\",\"owner\":\"executor\",\"events\":9,",
            "\"comparisons\":4,\"unexplained\":0,\"invariant_violations\":0,",
            "\"interval_unverifiable\":true,\"tail_unverifiable\":true,",
            "\"driver_staging_undrained_at_exit\":5,\"short_staging_drain_dropped\":3,",
            "\"short_staging_drain_events\":2,\"ring_dropped\":0,\"staging_dropped\":8,",
            "\"enforced\":false}\n"
        ),
    )
    .unwrap();
    let sup2 = Arc::new(ArmSupervisor::new(build_dm_config(true)));
    let detector2 = armd::api::proxy::DetectorUpstream::from_env();
    let grasp2 = armd::grasp::GraspDeps::http(detector2.clone(), None);
    let app2 = armd::api::create_router_full(
        sup2,
        detector2,
        grasp2,
        armd::diagnostics::DiagnosticsState {
            blackbox_dir: Some(dir2.path().to_path_buf()),
            boot: 2,
        },
        OperatorAuth::disabled(),
    );
    let prev2_resp = app2
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox?prev=1")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    let prev2_bytes = axum::body::to_bytes(prev2_resp.into_body(), usize::MAX).await.unwrap();
    let prev2_json: serde_json::Value = serde_json::from_slice(&prev2_bytes).unwrap();
    assert_eq!(prev2_json["boot"].as_u64(), Some(1));
    assert_eq!(prev2_json["records"].as_array().map(|a| a.len()), Some(1));
    assert_eq!(prev2_json["driver_staging_undrained_at_exit"].as_u64(), Some(5));
    assert_eq!(prev2_json["short_staging_drain_dropped"].as_u64(), Some(3));
    assert_eq!(prev2_json["short_staging_drain_events"].as_u64(), Some(2));
    assert_eq!(prev2_json["tail_unverifiable"].as_bool(), Some(true));
    assert_eq!(prev2_json["interval_unverifiable"].as_bool(), Some(true));

    // Case C: ?all_boots=1 must not attach single-boot live counters from current boot.
    let all_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox?all_boots=1")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(all_resp.status(), StatusCode::OK);
    let all_bytes = axum::body::to_bytes(all_resp.into_body(), usize::MAX).await.unwrap();
    let all_json: serde_json::Value = serde_json::from_slice(&all_bytes).unwrap();
    assert_eq!(all_json["all_boots"].as_bool(), Some(true));
    assert!(all_json.get("driver_staging_undrained_at_exit").is_none());
    assert!(all_json.get("comparisons_by_kind").is_none());
}

/// R1 Major 2 (Gap 5): Real Damiao, FashionStar, and RobStride drivers must record per-attempt
/// enable transport progress so partial sends before `Pending` or a subsequent error emit `Sent`
/// strictly for dispatched axes and attribute a later error to the first unsent axis (`PerAxis`)
/// rather than a full-batch refusal.
#[test]
fn pr4a_gap5_real_drivers_partial_enable_pending_and_error() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{ArmDriverError, FashionStarArmDriver, TorqueProgress};
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ReleaseTapBuffer;
    use std::sync::atomic::{AtomicU64, Ordering};

    let summarize_enables =
        |tap: &mut ReleaseTapBuffer, dof: usize| -> (Vec<u32>, Vec<u32>, Vec<DispatchAttribution>) {
            let mut sent = vec![0u32; dof];
            let mut refused = vec![0u32; dof];
            let mut refused_attrs = Vec::new();
            let _ = tap.sort_and_drain_records(|rec| {
                if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                    kind: WriteKind::Enable,
                    target_mask,
                    outcomes,
                    ..
                }) = rec.kind
                {
                    let mut had_refusal = false;
                    for ch in 0..dof {
                        if target_mask.contains(ch as u8) {
                            match outcomes[ch] {
                                MotorWriteOutcome::Sent => sent[ch] += 1,
                                MotorWriteOutcome::RejectedStale | MotorWriteOutcome::Failed => {
                                    refused[ch] += 1;
                                    had_refusal = true;
                                }
                                _ => {}
                            }
                        }
                    }
                    if had_refusal {
                        refused_attrs.push(rec.attribution);
                    }
                }
            });
            (sent, refused, refused_attrs)
        };

    // --- 1. Real FashionStarArmDriver (3 axes): send axis 0 -> Pending -> E-stop error on axis 1 ---
    {
        struct PartialFs {
            clock: Arc<MockClock>,
            tx: Arc<Mutex<Vec<Vec<u8>>>>,
        }
        impl PartialFs {
            fn read_once(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Ok(0)
            }
            fn submit(&mut self, bytes: &[u8]) -> Result<usize, TransportError> {
                self.tx.lock().unwrap().push(bytes.to_vec());
                Ok(bytes.len())
            }
            fn recover(&mut self) -> Result<bool, TransportError> {
                Ok(true)
            }
        }
        impl Transport for PartialFs {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        }

        let clock = Arc::new(MockClock::new());
        let tx = Arc::new(Mutex::new(Vec::new()));
        let estop_gen = Arc::new(AtomicU64::new(0));
        let stop_gen = Arc::new(AtomicU64::new(0));
        let mut drv = FashionStarArmDriver::new(
            PartialFs { clock: clock.clone(), tx: tx.clone() },
            vec![1, 2, 3],
        )
        .with_bounded_serial_io(PartialFs::read_once, PartialFs::submit, PartialFs::recover);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            estop_gen.clone(),
            stop_gen.clone(),
        ));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();

        // Release 1: tx_remaining=1 -> sends axis 0 only, then returns Pending.
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t1 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 1,
        });
        let r1 = drv.begin_torque_budgeted(true, 0);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. })), "FS must pause after axis 0: {r1:?}");
        assert_eq!(
            drv.enable_dispatched_mask(),
            0b001,
            "FS must expose per-attempt enable_dispatched_mask=0b001 after partial send"
        );
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 3, t1);
        let _ = drv.end_release();

        // Release 2: E-stop fires before remaining axes -> poll_torque returns Err(EstopInhibited).
        estop_gen.fetch_add(1, Ordering::SeqCst);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t2 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let r2 = drv.poll_torque_budgeted(t2 + Duration::from_millis(10), 0);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "FS poll after E-stop: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 3, t2);
        let _ = drv.end_release();

        let (sent, refused, attrs) = summarize_enables(&mut tap, 3);
        assert_eq!(sent, vec![1, 0, 0], "FS must credit only dispatched axis 0 once");
        assert_eq!(refused, vec![0, 1, 0], "FS must attribute poll error to first unsent axis 1, not full batch");
        assert_eq!(attrs, vec![DispatchAttribution::PerAxis]);
    }

    // --- 2. Real RobStrideArmDriver (3 axes): send axis 0 -> Pending -> E-stop error on axis 1 ---
    {
        struct PartialRsCan {
            clock: Arc<MockClock>,
            tx: Arc<Mutex<Vec<CanFrame>>>,
        }
        impl CanTransport for PartialRsCan {
            fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> {
                self.tx.lock().unwrap().push(*f);
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn flush_is_noop(&self) -> bool { true }
        }

        let clock = Arc::new(MockClock::new());
        let tx = Arc::new(Mutex::new(Vec::new()));
        let estop_gen = Arc::new(AtomicU64::new(0));
        let stop_gen = Arc::new(AtomicU64::new(0));
        let mut drv = RobStrideArmDriver::new(
            PartialRsCan { clock: clock.clone(), tx: tx.clone() },
            vec![1, 2, 3],
        );
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            estop_gen.clone(),
            stop_gen.clone(),
        ));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();

        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t1 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 1,
        });
        let r1 = drv.begin_torque_budgeted(true, 0);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. })), "RS must pause after axis 0: {r1:?}");
        assert_eq!(
            drv.enable_dispatched_mask(),
            0b001,
            "RS must expose per-attempt enable_dispatched_mask=0b001 after partial send"
        );
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 3, t1);
        let _ = drv.end_release();

        estop_gen.fetch_add(1, Ordering::SeqCst);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t2 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let r2 = drv.poll_torque_budgeted(t2 + Duration::from_millis(10), 0);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "RS poll after E-stop: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 3, t2);
        let _ = drv.end_release();

        let (sent, refused, attrs) = summarize_enables(&mut tap, 3);
        assert_eq!(sent, vec![1, 0, 0], "RS must credit only dispatched axis 0 once");
        assert_eq!(refused, vec![0, 1, 0], "RS must attribute poll error to first unsent axis 1, not full batch");
        assert_eq!(attrs, vec![DispatchAttribution::PerAxis]);
    }

    // --- 3. Real DamiaoArmDriver (7 axes, RT mode): send axes 0..2 -> Pending -> E-stop error ---
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let mut cfg = build_dm_config(true);
        cfg.damiao_gripper = None;
        let estop_gen = Arc::new(AtomicU64::new(0));
        let stop_gen = Arc::new(AtomicU64::new(0));
        let mut drv = build_dm_driver(bus.clone(), &cfg);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            estop_gen.clone(),
            stop_gen.clone(),
        ));
        drv.set_shadow_enabled(true);

        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states();
        // Seed verified modes via normal blocking enable+disable so mode readback is cached.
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

        let mut tap = ReleaseTapBuffer::new();

        // Limit TX budget to 2 frames on release 10 so axes 0 and 1 transmit CMD_ENABLE and
        // begin_torque returns Pending cleanly before E-stop fires on release 11.
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 10,
            tx_cutoff: t1 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 2,
        });
        let r1 = drv.begin_torque_budgeted(true, 0);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. })), "Damiao must pause after axes 0..1: {r1:?}");
        assert_eq!(
            drv.enable_dispatched_mask(),
            0b000_0011,
            "Damiao must expose per-attempt enable_dispatched_mask=0b000_0011 after partial send"
        );
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 7, t1);
        let _ = drv.end_release();

        // E-stop fires before remaining axes -> poll_torque returns Err(EstopInhibited).
        estop_gen.fetch_add(1, Ordering::SeqCst);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 11,
            tx_cutoff: t2 + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 16,
        });
        let r2 = drv.poll_torque_budgeted(t2 + Duration::from_millis(10), 0);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "Damiao poll after E-stop: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 7, t2);
        let _ = drv.end_release();

        let (sent, refused, attrs) = summarize_enables(&mut tap, 7);
        assert_eq!(sent, vec![1, 1, 0, 0, 0, 0, 0], "Damiao must credit only dispatched axes 0..1 once");
        assert_eq!(refused, vec![0, 0, 1, 0, 0, 0, 0], "Damiao must attribute poll error to first unsent axis 2, not full batch");
        assert_eq!(attrs, vec![DispatchAttribution::PerAxis]);
    }
}

/// R1 Major 3 (Gap 5): Dispatch evidence must stay separate from handshake completion:
/// 1. Real Damiao fast-path already-enabled `Done(Confirmed)` sends 0 frames -> 0 `Sent` records.
/// 2. Real Feetech `Done(Unconfirmed)` expired before transmission -> 0 `Sent` records.
/// 3. Real Feetech `Tx::Unproven` short write -> classified as `Ambiguous`, never `Sent`.
#[test]
fn pr4a_gap5_terminal_done_never_fabricates_sends_and_unproven_is_ambiguous() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{TorqueOutcome, TorqueProgress};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::ReleaseTapBuffer;
    use std::sync::atomic::{AtomicBool, AtomicU64};

    let count_enable_outcomes = |tap: &mut ReleaseTapBuffer, dof: usize| -> (Vec<u32>, Vec<u32>, Vec<DispatchAttribution>) {
        let mut sent = vec![0u32; dof];
        let mut ambig = vec![0u32; dof];
        let mut ambig_attrs = Vec::new();
        let _ = tap.sort_and_drain_records(|rec| {
            if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            }) = rec.kind
            {
                let mut had_ambig = false;
                for ch in 0..dof {
                    if target_mask.contains(ch as u8) {
                        match outcomes[ch] {
                            MotorWriteOutcome::Sent => sent[ch] += 1,
                            MotorWriteOutcome::Unknown => { ambig[ch] += 1; had_ambig = true; }
                            _ => {}
                        }
                    }
                }
                if had_ambig {
                    ambig_attrs.push(rec.attribution);
                }
            }
        });
        (sent, ambig, ambig_attrs)
    };

    // --- 1. Real Damiao already-enabled fast-path (`Done(Confirmed)` with 0 CMD_ENABLE TX) ---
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
        drv.set_shadow_enabled(true);
        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states();
        // Arm the driver cleanly so all motors are enabled & verified.
        drv.set_torque(true).expect("initial Damiao enable");
        clock.advance(Duration::from_millis(10));
        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states();
        drv.set_rt_mode(true);

        let tx_before = bus.with(|s| s.tx_log.len());
        let t = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 16,
        });
        let res = drv.begin_torque_budgeted(true, 0);
        assert!(
            matches!(res, Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))),
            "already-enabled Damiao must hit fast-path Done(Confirmed): {res:?}"
        );
        let enable_tx_sent = bus.with(|s| {
            s.tx_log[tx_before..]
                .iter()
                .filter(|f| f.dlc == 8 && f.data == damiao::CMD_ENABLE)
                .count()
        });
        assert_eq!(enable_tx_sent, 0, "Damiao fast-path must transmit 0 CMD_ENABLE frames");

        let mut tap = ReleaseTapBuffer::new();
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &res, 7, t);
        let _ = drv.end_release();
        let (sent, ambig, _) = count_enable_outcomes(&mut tap, 7);
        assert_eq!(
            sent,
            vec![0; 7],
            "Damiao already-enabled fast-path must NOT fabricate Sent records: sent={sent:?}"
        );
        assert_eq!(ambig, vec![0; 7]);
    }

    // Shared Feetech transport supporting optional ShortWrite on SYNC_WRITE (TorqueOn).
    struct FtTestTransport {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        short_write_sync: bool,
    }
    impl FtTestTransport {
        fn push_pos(rx: &mut VecDeque<u8>, id: u8, count: usize) {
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
        }
        fn handle_tx(&mut self, data: &[u8]) -> Result<(), armd::transport::BoundedIoError> {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                if self.short_write_sync && data[4] == ft_wire::INST_SYNC_WRITE {
                    return Err(armd::transport::BoundedIoError::ShortWrite { written: 3 });
                }
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    Self::push_pos(&mut self.rx, data[2], data[6] as usize);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        Self::push_pos(&mut self.rx, sid, count);
                    }
                }
            }
            Ok(())
        }
    }
    impl Transport for FtTestTransport {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { let _ = self.handle_tx(d); Ok(d.len()) }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { let _ = self.handle_tx(d); Ok(()) }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            if self.rx.is_empty() { return Err(TransportError::WouldBlock); }
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        fn supports_bounded_io(&self) -> bool { true }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> { self.handle_tx(d) }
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

    let make_ft = |clock: Arc<MockClock>, short_write_sync: bool| -> FeetechArmDriver<FtTestTransport> {
        let mut drv = FeetechArmDriver::new(
            FtTestTransport { clock: clock.clone(), rx: VecDeque::new(), short_write_sync },
            vec![1, 2],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        // Seed valid feedback across 2 releases (`read_joint_states_budgeted` + `service_post_output`).
        let mut states = vec![JointState::default(); 2];
        for seq in 1..=2u64 {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            let cutoff = now + Duration::from_millis(10);
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: cutoff,
                rx_remaining: 64,
                tx_remaining: 8,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
            let _ = drv.service_post_output();
            let _ = drv.read_cached_joint_states_into(&mut states);
            let _ = drv.end_release();
        }
        assert!(drv.is_feedback_valid(), "Feetech feedback must be valid before enable");
        drv
    };

    // --- 2. Real Feetech `Done(Unconfirmed)` expired BEFORE transmission ---
    {
        let clock = Arc::new(MockClock::new());
        let mut drv = make_ft(clock.clone(), false);
        let mut tap = ReleaseTapBuffer::new();

        clock.advance(Duration::from_millis(20));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t1 + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 3,
        });
        let r1 = drv.begin_torque_budgeted(true, 0);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. })), "Feetech begin enable: {r1:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();

        // Advance past TORQUE_WINDOW (500 ms) WITHOUT ever transmitting TorqueOn -> Done(Unconfirmed).
        clock.advance(Duration::from_millis(600));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 3,
            tx_cutoff: t2 + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 3,
        });
        let r2 = drv.poll_torque_budgeted(t2 + Duration::from_millis(10), 0);
        assert!(
            matches!(r2, Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))),
            "expired Feetech enable before tx must return Done(Unconfirmed): {r2:?}"
        );
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();

        let (sent, ambig, _) = count_enable_outcomes(&mut tap, 2);
        assert_eq!(
            sent,
            vec![0, 0],
            "Feetech Done(Unconfirmed) without transmission must NOT fabricate Sent: sent={sent:?}"
        );
        assert_eq!(ambig, vec![0, 0]);
    }

    // --- 3. Real Feetech `Tx::Unproven` short write -> classified as Ambiguous, NEVER Sent ---
    {
        let clock = Arc::new(MockClock::new());
        let mut drv = make_ft(clock.clone(), true);
        let mut tap = ReleaseTapBuffer::new();

        clock.advance(Duration::from_millis(20));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t1 + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 3,
        });
        let r1 = drv.begin_torque_budgeted(true, 0);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. })), "Feetech begin enable: {r1:?}");
        // `service_post_output()` drives Feetech `Phase::Preseed` -> `rt_goal(TxClass::TorqueOn)` ->
        // transport returns `ShortWrite` -> `Tx::Unproven`!
        let _ = drv.service_post_output();
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();

        // Next release poll must NOT duplicate the `Ambiguous` record or fabricate `Sent`.
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 3,
            tx_cutoff: t2 + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: 3,
        });
        let r2 = drv.poll_torque_budgeted(t2 + Duration::from_millis(10), 0);
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();

        let (sent, ambig, attrs) = count_enable_outcomes(&mut tap, 2);
        assert_eq!(
            sent,
            vec![0, 0],
            "Feetech Tx::Unproven short write must NOT be classified as Sent: sent={sent:?}"
        );
        assert_eq!(
            ambig,
            vec![1, 1],
            "Feetech Tx::Unproven short write must be classified as Ambiguous across batch: ambig={ambig:?}"
        );
        assert_eq!(attrs, vec![DispatchAttribution::Batch]);
    }
}



