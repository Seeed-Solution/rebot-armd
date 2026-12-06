
// =========================================================================
// R12 M3: Zero-allocation Feetech RT disable path + RX budget & deadline proof
// =========================================================================

struct ZeroAllocFeetechState {
    clock: Arc<MockClock>,
    rx: [u8; 4096],
    rx_head: usize,
    rx_tail: usize,
    tx: [u8; 4096],
    tx_len: usize,
    read_calls: u64,
    // Fixed-size staged replies (zero heap alloc during `write_all`):
    stage_req: [[u8; 16]; 10],
    stage_req_len: [usize; 10],
    stage_rep: [[u8; 64]; 10],
    stage_rep_len: [usize; 10],
    stage_used: [bool; 10],
}

impl ZeroAllocFeetechState {
    fn new(clock: Arc<MockClock>) -> Self {
        Self {
            clock,
            rx: [0u8; 4096],
            rx_head: 0,
            rx_tail: 0,
            tx: [0u8; 4096],
            tx_len: 0,
            read_calls: 0,
            stage_req: [[0u8; 16]; 10],
            stage_req_len: [0; 10],
            stage_rep: [[0u8; 64]; 10],
            stage_rep_len: [0; 10],
            stage_used: [false; 10],
        }
    }

    fn clear_tx(&mut self) {
        self.tx_len = 0;
    }

    fn clear_rx(&mut self) {
        self.rx_head = 0;
        self.rx_tail = 0;
    }

    fn push_rx(&mut self, bytes: &[u8]) {
        assert!(self.rx_tail + bytes.len() <= self.rx.len());
        self.rx[self.rx_tail..self.rx_tail + bytes.len()].copy_from_slice(bytes);
        self.rx_tail += bytes.len();
    }

    fn stage_reply(&mut self, slot: usize, req: &[u8], rep: &[u8]) {
        self.stage_req[slot][..req.len()].copy_from_slice(req);
        self.stage_req_len[slot] = req.len();
        self.stage_rep[slot][..rep.len()].copy_from_slice(rep);
        self.stage_rep_len[slot] = rep.len();
        self.stage_used[slot] = true;
    }

    fn clear_staged(&mut self) {
        self.stage_used = [false; 10];
    }

    fn count_torque_off_writes(&self) -> usize {
        let mut count = 0;
        let data = &self.tx[..self.tx_len];
        let mut i = 0;
        while i + 8 <= data.len() {
            if data[i] == 0xFF
                && data[i + 1] == 0xFF
                && data[i + 3] == 0x04
                && data[i + 4] == 0x03
                && data[i + 5] == armd::protocol::feetech::REG_TORQUE_ENABLE
                && data[i + 6] == 0x00
            {
                count += 1;
                i += 8;
            } else {
                i += 1;
            }
        }
        count
    }
}

#[derive(Clone)]
struct ZeroAllocFeetechTransport(Arc<Mutex<ZeroAllocFeetechState>>);

impl ZeroAllocFeetechTransport {
    fn new(clock: Arc<MockClock>) -> Self {
        Self(Arc::new(Mutex::new(ZeroAllocFeetechState::new(clock))))
    }
    fn with<R>(&self, f: impl FnOnce(&mut ZeroAllocFeetechState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }
}

impl armd::transport::Transport for ZeroAllocFeetechTransport {
    fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
        self.write_all(data)?;
        Ok(data.len())
    }

    fn write_all(&mut self, data: &[u8]) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        assert!(s.tx_len + data.len() <= s.tx.len());
        let start = s.tx_len;
        s.tx[start..start + data.len()].copy_from_slice(data);
        s.tx_len += data.len();
        for slot in 0..10 {
            if s.stage_used[slot] && s.stage_req_len[slot] == data.len() && &s.stage_req[slot][..data.len()] == data {
                let rlen = s.stage_rep_len[slot];
                let mut rep_copy = [0u8; 64];
                rep_copy[..rlen].copy_from_slice(&s.stage_rep[slot][..rlen]);
                s.stage_used[slot] = false;
                s.push_rx(&rep_copy[..rlen]);
                break;
            }
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        let mut s = self.0.lock().unwrap();
        s.read_calls += 1;
        let avail = s.rx_tail.saturating_sub(s.rx_head);
        if avail == 0 {
            s.clock.advance(Duration::from_millis(1));
            return Err(TransportError::WouldBlock);
        }
        let n = avail.min(buf.len());
        buf[..n].copy_from_slice(&s.rx[s.rx_head..s.rx_head + n]);
        s.rx_head += n;
        if s.rx_head == s.rx_tail {
            s.rx_head = 0;
            s.rx_tail = 0;
        }
        Ok(n)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn clear_input_buffer(&mut self) {
        self.0.lock().unwrap().clear_rx();
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.0.lock().unwrap().clock.clone() as Arc<dyn DriverClock>)
    }
}

fn build_feetech_pos_replies(ids: &[u8], steps: &[u16], out: &mut [u8]) -> usize {
    let mut off = 0;
    for (&id, &pos) in ids.iter().zip(steps.iter()) {
        let [p_lo, p_hi] = pos.to_le_bytes();
        let params = [p_lo, p_hi, 0, 0, 0, 0, 120, 30];
        let cs = armd::protocol::feetech::calculate_checksum(id, 10, 0, &params);
        out[off] = 0xFF;
        out[off + 1] = 0xFF;
        out[off + 2] = id;
        out[off + 3] = 10;
        out[off + 4] = 0;
        out[off + 5..off + 13].copy_from_slice(&params);
        out[off + 13] = cs;
        off += 14;
    }
    off
}

#[test]
fn r12_m3_feetech_rt_disable_path_zero_alloc_and_honours_rx_budget_and_deadline() {
    use armd::driver::{
        ArmDriverError, DisableKind, DisableProtectiveReason, FeetechArmDriver, RestPoseEnvelope,
        RestPoseGateStatus, TorqueOutcome, TorqueProgress,
    };
    use armd::protocol::feetech;

    let clock = Arc::new(MockClock::new());
    let transport = ZeroAllocFeetechTransport::new(clock.clone());
    let servo_ids: [u8; 6] = [1, 2, 3, 4, 5, 6];
    let rest_steps: [u16; 6] = [2048; 6];
    let raised_steps: [u16; 6] = [2400, 2048, 2048, 2048, 2048, 2048];
    let mut drv = FeetechArmDriver::new(transport.clone(), servo_ids.to_vec())
        .with_calibrated(true)
        .with_tx_echo(Some(false));
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: {
            let mut a = [0usize; armd::rt_core::mailbox::MAX_DOF];
            for i in 0..5 {
                a[i] = i;
            }
            a
        },
        arm_joints_len: 5,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.15,
    });
    let mut config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    config.resting_pose.as_mut().unwrap().positions = Some(vec![0.0; servo_ids.len()]);
    drv.set_rest_envelope(RestPoseEnvelope::from_config(&config));

    let mut req1 = [0u8; 16];
    let req1_len = feetech::write_sync_read_slice(&servo_ids[..3], feetech::REG_PRESENT_POSITION_L, 8, &mut req1).unwrap();
    let mut req2 = [0u8; 16];
    let req2_len = feetech::write_sync_read_slice(&servo_ids[3..], feetech::REG_PRESENT_POSITION_L, 8, &mut req2).unwrap();
    let mut rep_rest1 = [0u8; 64];
    let rep_rest1_len = build_feetech_pos_replies(&servo_ids[..3], &rest_steps[..3], &mut rep_rest1);
    let mut rep_rest2 = [0u8; 64];
    let rep_rest2_len = build_feetech_pos_replies(&servo_ids[3..], &rest_steps[3..], &mut rep_rest2);
    let mut rep_raised1 = [0u8; 64];
    let rep_raised1_len = build_feetech_pos_replies(&servo_ids[..3], &raised_steps[..3], &mut rep_raised1);

    // 1. Unsupported budgeted entry points & idle poll_torque return static error codes with (0, 0) allocs.
    let mut states_buf = Vec::with_capacity(6);
    let dl0 = clock.now() + Duration::from_millis(8);
    let (r_rx, a, f) = counted(|| drv.read_joint_states_budgeted(&mut states_buf, dl0, 6));
    assert!(matches!(r_rx, Err(ArmDriverError::ProtocolStatic(_))));
    assert_eq!((a, f), (0, 0), "M3: read_joint_states_budgeted unsupported must allocate (0, 0)");

    let (r_bt, a, f) = counted(|| drv.begin_torque_budgeted(true, 6));
    assert!(matches!(r_bt, Err(ArmDriverError::ProtocolStatic(_))));
    assert_eq!((a, f), (0, 0), "M3: begin_torque_budgeted unsupported must allocate (0, 0)");

    let (r_pb, a, f) = counted(|| drv.poll_torque_budgeted(dl0, 6));
    assert!(matches!(r_pb, Err(ArmDriverError::ProtocolStatic(_))));
    assert_eq!((a, f), (0, 0), "M3: idle poll_torque_budgeted must allocate (0, 0)");

    let (r_pt, a, f) = counted(|| drv.poll_torque(dl0));
    assert!(matches!(r_pt, Err(ArmDriverError::ProtocolStatic(_))));
    assert_eq!((a, f), (0, 0), "M3: idle poll_torque must allocate (0, 0)");

    // 2. Off-rest refusal: begin_disable_torque_budgeted(DisableRequested, 0) refuses with (0, 0) allocs & 0 bus I/O.
    transport.with(|s| {
        s.stage_reply(0, &req1[..req1_len], &rep_raised1[..rep_raised1_len]);
        s.stage_reply(1, &req2[..req2_len], &rep_rest2[..rep_rest2_len]);
    });
    drv.read_joint_states().unwrap();
    transport.with(|s| {
        s.clear_tx();
        s.read_calls = 0;
    });
    let started_raised = clock.now();
    let (r_refuse, a, f) = counted(|| {
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableRequested { started_at: started_raised },
            0,
        )
    });
    assert!(matches!(r_refuse, Err(ArmDriverError::TorqueOffWouldDrop)));
    assert_eq!((a, f), (0, 0), "M3: off-rest refusal must allocate (0, 0)");
    assert_eq!(transport.with(|s| (s.tx_len, s.read_calls)), (0, 0));

    // 3. Move to rest pose (no K=3 window yet): begin_disable_torque_budgeted(kind, 0) defers with (0, 0) allocs.
    clock.advance(Duration::from_millis(120)); // age out raised sample so gate sees stale/missing -> defer
    transport.with(|s| {
        s.clear_tx();
        s.clear_staged();
        s.read_calls = 0;
    });
    let started_rest = clock.now();
    let (r_defer, a, f) = counted(|| {
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableRequested { started_at: started_rest },
            0,
        )
    });
    assert!(matches!(r_defer, Ok(TorqueProgress::Pending { .. })));
    assert_eq!((a, f), (0, 0), "M3: deferred begin_disable_torque_budgeted must allocate (0, 0)");
    assert_eq!(transport.with(|s| (s.tx_len, s.read_calls)), (0, 0));

    // 4. Expired deadline (deadline <= now): poll_torque_budgeted performs 0 bus TX/RX with (0, 0) allocs.
    transport.with(|s| {
        s.clear_tx();
        s.read_calls = 0;
        s.stage_reply(0, &req1[..req1_len], &rep_rest1[..rep_rest1_len]);
        s.stage_reply(1, &req2[..req2_len], &rep_rest2[..rep_rest2_len]);
    });
    let expired_dl = clock.now();
    let (r_exp_dl, a, f) = counted(|| drv.poll_torque_budgeted(expired_dl, 6));
    assert!(matches!(r_exp_dl, Ok(TorqueProgress::Pending { .. })));
    assert_eq!(drv.take_last_poll_rx(), Some((0, false)));
    assert_eq!((a, f), (0, 0), "M3: expired-deadline poll must allocate (0, 0)");
    assert_eq!(
        transport.with(|s| (s.tx_len, s.read_calls)),
        (0, 0),
        "M3: expired deadline must perform 0 bus TX/RX"
    );

    // 5. Zero RX budget (max_rx_frames == 0): poll_torque_budgeted performs 0 bus TX/RX with (0, 0) allocs.
    let valid_dl = clock.now() + Duration::from_millis(8);
    let (r_zero_rx, a, f) = counted(|| drv.poll_torque_budgeted(valid_dl, 0));
    assert!(matches!(r_zero_rx, Ok(TorqueProgress::Pending { .. })));
    assert_eq!(drv.take_last_poll_rx(), Some((0, true)));
    assert_eq!((a, f), (0, 0), "M3: max_rx_frames=0 poll must allocate (0, 0)");
    assert_eq!(
        transport.with(|s| (s.tx_len, s.read_calls)),
        (0, 0),
        "M3: max_rx_frames=0 must perform 0 bus TX/RX"
    );

    // 5b. Tight mid-poll deadline (2 ms < CHUNK_TIMEOUT 4 ms < MAX_READ_DURATION 8 ms) with no
    //     replies staged: poll_torque_budgeted MUST stop at the caller deadline, not 4/8 ms, and allocate (0, 0).
    transport.with(|s| {
        s.clear_tx();
        s.clear_rx();
        s.clear_staged();
    });
    let t_before_tight = clock.now();
    let tight_dl = t_before_tight + Duration::from_millis(2);
    let (r_tight, a, f) = counted(|| drv.poll_torque_budgeted(tight_dl, 6));
    assert!(matches!(r_tight, Ok(TorqueProgress::Pending { .. })));
    assert_eq!((a, f), (0, 0), "M3: tight-deadline poll must allocate (0, 0)");
    let elapsed_tight = clock.now().saturating_duration_since(t_before_tight);
    assert!(
        elapsed_tight <= Duration::from_millis(3),
        "M3: poll_torque_budgeted must honour caller 2 ms deadline (elapsed {elapsed_tight:?} > 3 ms)"
    );
    // Clear poisoned line from the intentional silent-bus timeout (20 ms idle).
    clock.advance(Duration::from_millis(25));

    // 6. Partial RX budget (max_rx_frames == 2 on 6-servo arm): decodes at most 2 frames, marks
    //    budget_exhausted = true, does NOT poll chunk 2, and allocates (0, 0)!
    transport.with(|s| {
        s.clear_tx();
        s.clear_rx();
        s.clear_staged();
        s.stage_reply(0, &req1[..req1_len], &rep_rest1[..rep_rest1_len]);
        s.stage_reply(1, &req2[..req2_len], &rep_rest2[..rep_rest2_len]);
    });
    let (r_cap2, a, f) = counted(|| drv.poll_torque_budgeted(clock.now() + Duration::from_millis(8), 2));
    assert!(matches!(r_cap2, Ok(TorqueProgress::Pending { .. })));
    assert_eq!(
        drv.take_last_poll_rx(),
        Some((2, true)),
        "M3: poll_torque_budgeted(max_rx_frames=2) must stop at 2 decoded frames with exhausted=true"
    );
    assert_eq!((a, f), (0, 0), "M3: partial RX budget poll must allocate (0, 0)");
    assert!(
        transport.with(|s| s.stage_used[0] ^ s.stage_used[1]),
        "M3: exactly one chunk may be requested before exhausting max_rx_frames=2; second chunk must NOT be requested"
    );

    // 7. Complete K=3 rest confirmation & disable dispatch across spaced polls with max_rx_frames=6:
    //    every single poll (including post-disable REG_TORQUE_ENABLE readback!) allocates (0, 0),
    //    stays <= 6 RX frames, and transmits all 6 TORQUE_ENABLE=0 writes!
    let mut done = false;
    for poll_idx in 0..5 {
        clock.advance(Duration::from_millis(15));
        transport.with(|s| {
            s.clear_tx();
            s.clear_rx();
            s.clear_staged();
            s.stage_reply(0, &req1[..req1_len], &rep_rest1[..rep_rest1_len]);
            s.stage_reply(1, &req2[..req2_len], &rep_rest2[..rep_rest2_len]);
            for (idx, &id) in servo_ids.iter().enumerate() {
                let rd = feetech::build_read_array(id, feetech::REG_TORQUE_ENABLE, 1);
                let cs = feetech::calculate_checksum(id, 3, 0, &[0]);
                let rep = [0xFF, 0xFF, id, 3, 0, 0, cs];
                s.stage_reply(2 + idx, &rd, &rep);
            }
        });
        let dl = clock.now() + Duration::from_millis(8);
        let (res, a, f) = counted(|| drv.poll_torque_budgeted(dl, 6));
        assert_eq!((a, f), (0, 0), "M3: poll #{poll_idx} must allocate (0, 0)");
        let (rx_used, _exhausted) = drv.take_last_poll_rx().unwrap();
        assert!(rx_used <= 6, "M3: poll #{poll_idx} exceeded max_rx_frames=6 (got {rx_used})");
        match res.unwrap() {
            TorqueProgress::Done(TorqueOutcome::Confirmed) => {
                done = true;
                break;
            }
            TorqueProgress::Done(TorqueOutcome::Unconfirmed) => {
                panic!("M3: unexpected TorqueOutcome::Unconfirmed");
            }
            TorqueProgress::Pending { .. } => {}
        }
    }
    assert!(done, "M3: deferred Feetech RT disable must complete on K=3");
    assert_eq!(
        transport.with(|s| s.count_torque_off_writes()),
        6,
        "M3: all 6 servos must receive TORQUE_ENABLE=0"
    );

    // 8. M1 + M3 interaction: when K=3 is ALREADY confirmed and a queued non-rest position reply
    //    sits in transport RX, begin_disable_torque_budgeted(DisableRequested, 0) honours
    //    max_rx_frames=0 (0 RX reads, 0 TX writes, (0, 0) allocs) AND DEFERS instead of discarding
    //    the queued reply; the following poll_torque_budgeted(dl, 6) drains+decodes it within
    //    budget and refuses with TorqueOffWouldDrop (0 torque-off writes, (0, 0) allocs)!
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    transport.with(|s| {
        s.clear_tx();
        s.clear_rx();
        s.push_rx(&rep_raised1[..rep_raised1_len]);
        s.read_calls = 0;
    });
    let started_already_confirmed = clock.now();
    let (r_imm, a, f) = counted(|| {
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableRequested { started_at: started_already_confirmed },
            0,
        )
    });
    assert!(
        matches!(r_imm, Ok(TorqueProgress::Pending { .. })),
        "M1+M3: begin_disable_torque_budgeted(0) must defer rather than discard queued RX or violate rx_budget=0"
    );
    assert_eq!((a, f), (0, 0), "M3: begin_disable_torque_budgeted(0) must allocate (0, 0)");
    assert_eq!(
        transport.with(|s| (s.tx_len, s.read_calls)),
        (0, 0),
        "M3: begin_disable_torque_budgeted(0) must perform 0 bus TX/RX"
    );

    let dl_check = clock.now() + Duration::from_millis(8);
    let (r_refuse_queued, a, f) = counted(|| drv.poll_torque_budgeted(dl_check, 6));
    assert!(
        matches!(r_refuse_queued, Err(ArmDriverError::TorqueOffWouldDrop)),
        "M1+M3: budgeted poll must decode the queued raised reply before clearing and refuse, got {r_refuse_queued:?}"
    );
    assert_eq!((a, f), (0, 0), "M3: queued-reply refusal on poll_torque_budgeted must allocate (0, 0)");
    assert_eq!(
        transport.with(|s| s.count_torque_off_writes()),
        0,
        "M1+M3: 0 torque-off writes after queued non-rest reply"
    );

    // 9. DisableProtective with max_rx_frames=0: dispatches all 6 writes with 0 RX reads and (0, 0) allocs.
    transport.with(|s| {
        s.clear_tx();
        s.clear_rx();
        s.read_calls = 0;
    });
    let (r_prot, a, f) = counted(|| {
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableProtective { reason: DisableProtectiveReason::Thermal },
            0,
        )
    });
    assert!(matches!(r_prot, Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))));
    assert_eq!((a, f), (0, 0), "M3: DisableProtective begin_disable_torque_budgeted(0) must allocate (0, 0)");
    assert_eq!(
        transport.with(|s| (s.count_torque_off_writes(), s.read_calls)),
        (6, 0),
        "M3: DisableProtective(0) must write all 6 disable frames with 0 RX reads"
    );
}

/// Shadow PR1 RT zero-allocation proof under BOTH outgoing SPSC ring saturation (>1024 records
/// with no off-thread worker draining) AND driver staging overflow (>128 RX frames in one pass):
/// proves strictly (0 allocs, 0 frees) across normal releases, stopped torque-off, and transition
/// wakes while `interval_unverifiable` latches cleanly.
#[test]
fn rt_torque_off_shadow_on_ring_saturation_and_staging_overflow_zero_allocs() {
    let clock = Arc::new(MockClock::new());
    let bus = ZeroAllocBus::new(clock.clone());
    let mut cfg = ArmConfig::rebot_dm();
    cfg.torque_shadow_enabled = true;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 7]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap();
    bus.with(|s| s.push_all_feedback());
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    drv.set_rt_mode(true);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);
    let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new(
        inner,
        BOOT,
        Capacities { commands: 8, plans: 1, replies: 16 },
    );

    // Warm up 2 releases off-count so lazy caches are initialized (worker is NOT started, so
    // the 1024-entry SPSC ring is never drained during the measured saturation phase!).
    for _ in 0..2 {
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        let _ = fx.step();
        fx.core.test_flush_and_drain_torque_shadow();
    }

    // 1. Saturate the 1024-entry SPSC ring with 220 measured releases (~1760 records, no drain)
    //    AND flush strictly on RT with 0 allocs and 0 frees!
    let mut total_a = 0u64;
    let mut total_f = 0u64;
    for _ in 0..220 {
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        let (_, a, f) = counted(|| {
            let _ = fx.step();
            fx.core.torque_shadow_flush_for_test();
        });
        total_a += a;
        total_f += f;
    }
    assert_eq!(
        (total_a, total_f),
        (0, 0),
        "220 RT releases through full SPSC ring saturation must perform (0, 0) heap ops"
    );

    // Verify the outgoing SPSC ring is ALREADY saturated BEFORE the transition wake!
    let pre_wake_diag = fx.core.torque_shadow_diagnostics();
    assert!(
        pre_wake_diag.ring.interval_unverifiable && pre_wake_diag.ring.ring_dropped_records > 0,
        "SPSC ring must already be saturated before submitting transition wake: {pre_wake_diag:?}"
    );

    // 2. Submit a TorqueOff transition wake while ring is already saturated and burst RX
    //    is queued; witness the transition start + wake polling and assert strictly (0, 0) heap ops!
    submit_torque_off(&fx, &mut b, 10);
    bus.with(|s| {
        for _ in 0..25 {
            s.push_all_feedback();
        }
    });
    let mut witnessed_cmd = false;
    let mut witnessed_transition_activity = false;
    let mut wake_allocs = 0u64;
    let mut wake_frees = 0u64;
    for _ in 0..8 {
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        let (rep, a_ov, f_ov) = counted(|| {
            let r = fx.step();
            fx.core.torque_shadow_flush_for_test();
            r
        });
        wake_allocs += a_ov;
        wake_frees += f_ov;
        if rep.command.is_some() {
            witnessed_cmd = true;
        }
        if rep.transition_ended.is_some() || rep.poll.torque.is_some() {
            witnessed_transition_activity = true;
        }
        if rep.transition_ended.is_some() {
            break;
        }
    }
    assert!(witnessed_cmd, "must witness TorqueOff command commit under ring saturation");
    assert!(
        witnessed_transition_activity,
        "must witness transition wake/completion activity under ring saturation"
    );
    assert_eq!(
        (wake_allocs, wake_frees),
        (0, 0),
        "RT release + witnessed transition wake under saturated SPSC ring + burst RX must perform (0, 0) heap ops"
    );

    // Drain off-thread and assert permanent session-latched unverifiable flag & ring drops.
    fx.core.test_flush_and_drain_torque_shadow();
    let diag = fx.core.torque_shadow_diagnostics();
    assert!(diag.enabled);
    assert!(
        diag.ring.interval_unverifiable,
        "ring saturation must latch interval_unverifiable = true: {diag:?}"
    );
    assert!(
        diag.ring.ring_dropped_records > 0,
        "saturated ring must report dropped records: {diag:?}"
    );
    assert_eq!(diag.taxonomy.invariant_violation, 0);

    // 3. Direct driver inline staging overflow (> DRIVER_SHADOW_STAGING_CAP = 128 frames
    //    in one read_joint_states_budgeted call): must perform strictly (0, 0) heap ops
    //    and report non-zero dropped count on drain!
    let limits2: Vec<DamiaoLimits> = ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let bus2 = ZeroAllocBus::new(clock.clone());
    let mut drv2 = DamiaoArmDriver::new_without_timeout_check(bus2.clone(), (1..=7).collect())
        .with_joint_limits(limits2)
        .unwrap();
    drv2.set_rt_mode(true);
    drv2.set_shadow_enabled(true);
    let mut js_buf = Vec::with_capacity(7);
    let mut obs_buf = vec![None; armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP];
    // Warm up one read off-count.
    bus2.with(|s| s.push_all_feedback());
    let _ = drv2.read_joint_states_budgeted(&mut js_buf, clock.now() + Duration::from_millis(5), 32);
    let _ = drv2.drain_shadow_observations(&mut obs_buf);

    // Push 160 * 7 = 1120 frames (> DRIVER_SHADOW_STAGING_CAP = 1024) into the pre-allocated VecDeque
    // (ensure capacity off-count so bus push never affects measured RT ops).
    bus2.with(|s| {
        s.rx.reserve(1200);
        for _ in 0..160 {
            s.push_all_feedback();
        }
    });
    let dl = clock.now() + Duration::from_millis(20);
    let (res, a_st, f_st) = counted(|| {
        // Each budgeted read is internally capped to 64 RX frames; 18 consecutive reads before
        // draining stage 1120 frames into the 1024-slot buffer (overflowing by 96) with 0 allocs.
        let mut last = Ok((0u16, false));
        for _ in 0..18 {
            last = drv2.read_joint_states_budgeted(&mut js_buf, dl, 64);
            if last.is_err() {
                break;
            }
        }
        let drained = drv2.drain_shadow_observations(&mut obs_buf);
        (last, drained)
    });
    assert!(res.0.is_ok());
    assert_eq!(
        (a_st, f_st),
        (0, 0),
        "driver staging overflow (>DRIVER_SHADOW_STAGING_CAP frames) + drain must perform (0, 0) heap ops"
    );
    assert_eq!(res.1.copied, armd::torque::shadow::DRIVER_SHADOW_STAGING_CAP);
    assert_eq!(res.1.remaining, 0);
    assert!(
        res.1.dropped >= 80,
        "1120 staged frames into 1024-slot buffer must report >= 80 dropped, got {}",
        res.1.dropped
    );

    // 4. Hard-RT teardown proof: dropping BOTH `ShadowDriverStaging` and `ShadowRuntime` on
    //    `armd-control` (`ControlThreadGuard`) AND running `record_post_panic_disable_shadow`
    //    on `armd-control` with BOTH `DriverSlot::Exclusive` and `DriverSlot::Legacy` MUST
    //    perform strictly (0, 0) heap ops and NEVER touch the driver mutex!
    let (td_rt, td_hub) = armd::torque::shadow::ShadowRuntime::new_with_hub(
        &ArmConfig::rebot_dm(),
        true,
        armd::torque::VendorKind::Damiao,
        true,
        None,
    );
    td_hub.start_worker().unwrap();
    let td_staging = armd::torque::shadow::ShadowDriverStaging::new(true);
    let (_, a_td, f_td) = counted(|| {
        let _rt_guard = armd::rt_core::executor::ControlThreadGuard::enter();
        drop(td_staging);
        drop(td_rt);
    });
    assert_eq!(
        (a_td, f_td),
        (0, 0),
        "armd-control teardown dropping ShadowDriverStaging and ShadowRuntime must perform (0, 0) heap ops"
    );
    td_hub.stop_and_flush_bounded(Duration::from_secs(1));

    // 4a. Direct `record_post_panic_disable_shadow` on `armd-control` with `DriverSlot::Exclusive`
    //     across unsaturated Confirmed, unsaturated Failed, and saturated SPSC ring cases:
    //     must perform (0, 0) allocs/frees and 0 driver mutex lock attempts in every case,
    //     and latch ring loss when saturated.
    for (saturate_ring, failed_outcome) in [(false, false), (false, true), (true, false)] {
        let td_clock = Arc::new(MockClock::new());
        let td_bus = ZeroAllocBus::new(td_clock.clone());
        let mut td_cfg = ArmConfig::rebot_dm();
        td_cfg.torque_shadow_enabled = true;
        let td_limits: Vec<DamiaoLimits> = td_cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let mut td_drv = DamiaoArmDriver::new_without_timeout_check(td_bus.clone(), (1..=7).collect())
            .with_joint_limits(td_limits)
            .unwrap();
        td_drv.set_rt_mode(true);
        let mut ex_inner = SupervisorInner::new(td_cfg).with_driver(Box::new(td_drv));
        ex_inner.test_into_exclusive_driver().unwrap();
        td_bus.with(|s| s.push_all_feedback());
        let _ = ex_inner.tick_control(0.02);
        if saturate_ring {
            for _ in 0..(armd::torque::shadow::SHADOW_RING_CAPACITY + 16) {
                td_clock.advance(Duration::from_millis(2));
                let _ = ex_inner.tick_control(0.002);
            }
        }
        let outcome = if failed_outcome {
            armd::supervisor::PanicDisableOutcome::Failed("injected failure".into())
        } else {
            armd::supervisor::PanicDisableOutcome::Confirmed
        };
        let locks_before = ex_inner.test_driver_lock_attempts();
        let (_, a_ex, f_ex) = counted(|| {
            let _rt_guard = armd::rt_core::executor::ControlThreadGuard::enter();
            ex_inner.test_record_post_panic_disable_shadow(true, &outcome);
        });
        assert_eq!(
            (a_ex, f_ex),
            (0, 0),
            "record_post_panic_disable_shadow(Exclusive, sat={saturate_ring}, failed={failed_outcome}) on armd-control must perform (0, 0) heap ops"
        );
        assert_eq!(
            ex_inner.test_driver_lock_attempts(),
            locks_before,
            "record_post_panic_disable_shadow(Exclusive, sat={saturate_ring}, failed={failed_outcome}) must perform 0 driver mutex lock attempts"
        );
        ex_inner.test_flush_and_drain_torque_shadow();
        let ex_diag = ex_inner.torque_shadow_diagnostics();
        assert!(ex_diag.events_processed > 0);
        if saturate_ring {
            assert!(
                ex_diag.ring.interval_unverifiable && ex_diag.ring.ring_dropped_records > 0,
                "saturated exclusive RT teardown must latch ring loss: {ex_diag:?}"
            );
        } else if failed_outcome {
            assert!(
                ex_diag.ring.interval_unverifiable && ex_diag.ring.staging_dropped_records >= 1,
                "failed exclusive RT teardown must latch staging loss: {ex_diag:?}"
            );
        } else {
            assert!(
                !ex_diag.ring.interval_unverifiable,
                "unsaturated confirmed exclusive drain on armd-control should not latch loss: {ex_diag:?}"
            );
        }
    }

    // 4b. Direct `record_post_panic_disable_shadow` on `armd-control` with `DriverSlot::Legacy`
    //     (both normal and under SPSC ring saturation): MUST perform (0, 0) heap ops, 0 driver
    //     mutex lock attempts, and latch `interval_unverifiable` via external staging loss!
    for saturate_ring in [false, true] {
        let td_clock = Arc::new(MockClock::new());
        let td_bus = ZeroAllocBus::new(td_clock.clone());
        let mut td_cfg = ArmConfig::rebot_dm();
        td_cfg.torque_shadow_enabled = true;
        let td_limits: Vec<DamiaoLimits> = td_cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let td_drv = DamiaoArmDriver::new_without_timeout_check(td_bus.clone(), (1..=7).collect())
            .with_joint_limits(td_limits)
            .unwrap();
        let mut leg_inner = SupervisorInner::new(td_cfg).with_driver(Box::new(td_drv));
        if saturate_ring {
            for _ in 0..(armd::torque::shadow::SHADOW_RING_CAPACITY + 16) {
                td_clock.advance(Duration::from_millis(2));
                leg_inner.tick_control(0.002);
            }
        }
        let locks_before = leg_inner.test_driver_lock_attempts();
        let (_, a_leg, f_leg) = counted(|| {
            let _rt_guard = armd::rt_core::executor::ControlThreadGuard::enter();
            leg_inner.test_record_post_panic_disable_shadow(
                true,
                &armd::supervisor::PanicDisableOutcome::Confirmed,
            );
        });
        assert_eq!(
            (a_leg, f_leg),
            (0, 0),
            "record_post_panic_disable_shadow(Legacy, sat={saturate_ring}) on armd-control must perform (0, 0) heap ops"
        );
        assert_eq!(
            leg_inner.test_driver_lock_attempts(),
            locks_before,
            "record_post_panic_disable_shadow(Legacy, sat={saturate_ring}) must perform 0 driver lock attempts on armd-control"
        );
        leg_inner.test_flush_and_drain_torque_shadow();
        let leg_diag = leg_inner.torque_shadow_diagnostics();
        assert!(
            leg_diag.ring.interval_unverifiable,
            "legacy RT teardown must latch interval_unverifiable (sat={saturate_ring}): {leg_diag:?}"
        );
        assert!(
            leg_diag.ring.staging_dropped_records >= 1,
            "legacy RT teardown must record staging loss (sat={saturate_ring}): {leg_diag:?}"
        );
    }
}

#[test]
fn rt_enable_freshen_zero_alloc_on_stale_idle_and_silent_j7() {
    // Verify that `DamiaoTorque::Freshen` on `armd-control` performs strictly (0, 0) heap
    // allocations and frees for BOTH:
    //   (a) successful enable after stale disabled idle (> 120 ms), and
    //   (b) fail-closed `EnableFreshenTimeout` into `FailedHold` when J7 is silent.
    let build_pf_disarmed = |j7_silent: bool| {
        let clock = Arc::new(MockClock::new());
        let bus = ZeroAllocBus::new(clock.clone());
        bus.with(|s| {
            s.motors[6].q = -0.14;
            s.ctrl_modes[6] = damiao::CTRL_MODE_POS_FORCE;
        });
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let limits: Vec<DamiaoLimits> = cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force gripper");
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_drive(grip)
            .unwrap();
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).unwrap();
        inner.tick(0.02);
        let (mut fx, b, _tw, _stop) = ReleaseFixture::new(
            inner,
            BOOT,
            Capacities {
                commands: 8,
                plans: 2,
                replies: 16,
            },
        );
        // Pre-warm observation slots before counting allocations.
        for _ in 0..5 {
            bus.with(|s| s.push_all_feedback());
            fx.step();
            clock.advance(RELEASE);
        }
        if j7_silent {
            bus.with(|s| s.silent_mask = 1 << 6);
        }
        (fx, b, bus, clock)
    };

    // (a) Stale idle (140 ms) -> Freshen -> Readback -> 0x307 -> CMD_ENABLE: strictly (0, 0).
    {
        let (mut fx, mut b, _bus, clock) = build_pf_disarmed(false);
        clock.advance(Duration::from_millis(140));
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        let mut total_a = 0u64;
        let mut total_f = 0u64;
        let mut ended = None;
        for _ in 0..25 {
            let (rep, a, f) = counted(|| fx.step());
            total_a += a;
            total_f += f;
            clock.advance(RELEASE);
            if let Some((_, o)) = rep.transition_ended {
                ended = Some(o);
                break;
            }
        }
        assert_eq!(ended, Some(Outcome::Completed));
        assert!(fx.core.is_torqued);
        assert_eq!(
            (total_a, total_f),
            (0, 0),
            "RT stale-idle enable through Freshen must allocate/free 0"
        );
    }

    // (b) Stale idle (140 ms) with silent J7 -> EnableFreshenTimeout -> FailedHold: strictly (0, 0).
    {
        let (mut fx, mut b, _bus, clock) = build_pf_disarmed(true);
        clock.advance(Duration::from_millis(140));
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        let mut total_a = 0u64;
        let mut total_f = 0u64;
        let mut ended = None;
        for _ in 0..25 {
            let (rep, a, f) = counted(|| fx.step());
            total_a += a;
            total_f += f;
            clock.advance(RELEASE);
            if let Some((_, o)) = rep.transition_ended {
                ended = Some(o);
                break;
            }
        }
        assert_eq!(ended, Some(Outcome::Failed("ENABLE_FAILED")));
        assert_eq!(
            fx.core.enable_lifecycle(),
            armd::supervisor::EnableLifecycle::FailedHold
        );
        assert_eq!(
            (total_a, total_f),
            (0, 0),
            "RT silent-J7 EnableFreshenTimeout into FailedHold must allocate/free 0"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pr2_executor_shadow_taps_zero_alloc_and_zero_locks() {
    use armd::diagnostics::alloc::AllocCounts;
    use armd::rt_core::broker::{Reply, RequestId};
    use armd::rt_core::executor::ExecutorConfig;
    use armd::ArmSupervisor;
    use std::sync::atomic::Ordering;
    use std::time::Instant;

    let clock = Arc::new(MockClock::new());
    let bus = ZeroAllocBus::new(clock.clone());
    bus.with(|s| {
        s.rx.reserve(1024);
        s.push_all_feedback();
    });
    let mut cfg = ArmConfig::rebot_dm();
    cfg.torque_shadow_enabled = true;
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap();
    let _ = drv.read_joint_states();

    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.set_driver(Box::new(drv)).await;
    sup.set_lease_enabled(false).await;
    {
        let mut inner = sup.inner().write().await;
        inner.register_live_connection(1).unwrap();
    }

    let mut ex_cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
    ex_cfg.alloc_timing = true;
    let handle = sup.start_executor(ex_cfg).await.expect("start real executor");

    let rt_locks_before = armd::rt_core::rt_gate::rt_lock_attempts();

    // Drive real executor releases (post-call tap + bounded sort + single normal-release flush
    // all running strictly inside WholeReleaseAllocGuard + ReleaseGuard on armd-control).
    let wait_releases = |target: u64, clock: &Arc<MockClock>, bus: &ZeroAllocBus| {
        let dl = Instant::now() + Duration::from_secs(3);
        while handle.stats().completed_releases.load(Ordering::Acquire) < target {
            assert!(
                Instant::now() < dl,
                "timed out waiting for {target} real executor releases (got {})",
                handle.stats().completed_releases.load(Ordering::Acquire)
            );
            clock.advance(Duration::from_millis(10));
            bus.with(|s| {
                if s.rx.len() < 28 {
                    s.push_all_feedback();
                }
            });
            std::thread::sleep(Duration::from_millis(2));
        }
    };

    wait_releases(4, &clock, &bus);

    // Submit real TorqueOn transition through the executor broker.
    let ep = sup.hub().latest().map_or(1, |s| s.obs.epoch_id);
    let stop_gen = handle.stop_requests().current();
    let req_on: RequestId = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            1,
            Authority {
                lease_generation: 0,
                epoch: ep,
                stop_generation: stop_gen,
                config_revision: 0,
                parent_generation: 0,
            },
            Instant::now() + Duration::from_secs(3),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
    let dl = Instant::now() + Duration::from_secs(3);
    let mut on_done = false;
    while !on_done && Instant::now() < dl {
        clock.advance(Duration::from_millis(10));
        bus.with(|s| {
            if s.rx.len() < 28 {
                s.push_all_feedback();
            }
        });
        handle.broker().lock().unwrap().poll(|_, r| {
            if matches!(r, Reply::Terminal { request, .. } if request == req_on) {
                on_done = true;
            }
            true
        });
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(on_done, "TorqueOn must finish on real executor");

    // Request a real authorized Stop on the executor control thread (triggers Stop tap + sort + flush).
    let stop_seq = handle.stop_requests().request();
    let dl2 = Instant::now() + Duration::from_secs(3);
    while handle.stop_requests().applied() < stop_seq {
        assert!(Instant::now() < dl2, "timed out waiting for real executor Stop application");
        clock.advance(Duration::from_millis(10));
        bus.with(|s| {
            if s.rx.len() < 28 {
                s.push_all_feedback();
            }
        });
        std::thread::sleep(Duration::from_millis(2));
    }

    // Advance 4 more normal releases so the single normal-release shadow flush drains Stop + reads.
    let base_rel = handle.stats().completed_releases.load(Ordering::Acquire);
    wait_releases(base_rel + 4, &clock, &bus);

    let rel_allocs = handle.stats().release_allocs.snapshot();
    let wake_allocs = handle.stats().wake_allocs.snapshot();
    let rt_locks_after = armd::rt_core::rt_gate::rt_lock_attempts();

    assert_eq!(
        rel_allocs,
        AllocCounts::ZERO,
        "real executor release path (including shadow post-call tap, bounded sort, and flush) must perform 0 heap ops"
    );
    assert_eq!(
        wake_allocs,
        AllocCounts::ZERO,
        "real executor sub-release wakes must perform 0 heap ops"
    );
    assert_eq!(
        rt_locks_after, rt_locks_before,
        "real executor release path (including shadow tap/sort/flush) must perform 0 RT lock attempts"
    );

    sup.torque_shadow_hub().drain_now();
    let snap = sup.torque_shadow_diagnostics();
    assert!(snap.enabled);
    assert_eq!(snap.owner, armd::torque::shadow::ShadowOwner::Executor);
    assert!(!snap.ring.interval_unverifiable, "shadow ring must remain verifiable: {snap:?}");
    assert!(snap.events_processed > 0, "real executor shadow flush must process events");
    assert!(
        snap.comparisons_by_kind.stop.comparisons >= 1,
        "real executor Stop tap must record >= 1 stop comparison: {:?}",
        snap.comparisons_by_kind
    );

    let outcome = sup
        .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(3))
        .await;
    assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed);
}

#[test]
fn pr4a2_step2_resumable_backlog_incremental_insert_and_o1_discard_zero_rt_alloc_lock() {
    use armd::driver::{ArmDriver, DamiaoArmDriver, ShadowExt};
    use armd::protocol::damiao::DamiaoLimits;
    use armd::torque::shadow::{
        ShadowDriverObs, ShadowInputKind, ShadowRuntime, SHADOW_BACKLOG_MAX_AGE_RELEASES,
    };
    use armd::torque::shadow_dispatch::DispatchAttribution;
    use armd::torque::shadow_tap::{ORDER_RANK_NORMAL, RELEASE_TAP_BUF_CAP};
    use armd::torque::VendorKind;

    let clock = Arc::new(MockClock::new());
    let cfg = ArmConfig::rebot_dm();
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let bus = ZeroAllocBus::new(clock.clone());
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap();
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
    drv.attach_shadow_overflow(Some(Arc::clone(rt.overflow_atomics())));
    assert_eq!(rt.test_tap_allocated_capacity(), RELEASE_TAP_BUF_CAP);

    // Pre-populate RX frames off-count so bus VecDeque never allocates.
    bus.with(|s| {
        s.rx.reserve(64);
        s.push_all_feedback();
        s.push_all_feedback();
    });
    let mut js_buf = Vec::with_capacity(7);
    let t0 = clock.now();

    let lock_before = armd::rt_core::rt_gate::rt_lock_attempts();
    let ((), allocs, frees) = counted(|| {
        let _rt_guard = armd::rt_core::executor::ControlThreadGuard::enter();
        // 1. Read into driver staging + push out-of-order records into 1024-slot tap lane.
        let _ = drv.read_joint_states_budgeted(&mut js_buf, t0 + Duration::from_millis(5), 32);
        for i in (0..16u64).rev() {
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
        // 2. Partial 1-record driver drain + incremental out-of-order insertion across budgeted slots.
        let p1 = rt.service_backlog_slot(
            Some(&mut drv as &mut dyn ArmDriver),
            4,
            Some(t0 + Duration::from_millis(50)),
            || t0,
        );
        assert_eq!(p1.units_used, 4);
        // 3. Complete any paused insertion (`finish_pending_insertion`) with 0 alloc/free/lock.
        rt.finish_pending_insertion();
        // 4. Drain & reduce remaining via budgeted slots.
        for _ in 0..32 {
            let _ = rt.service_backlog_slot(
                Some(&mut drv as &mut dyn ArmDriver),
                32,
                Some(t0 + Duration::from_millis(50)),
                || t0,
            );
            if rt.pending_len() == 0 && !drv.has_staged_shadow_work() {
                break;
            }
        }
        // 5. Trigger N1 O(1) cap discard on a zero-unit release with active partial insertion.
        rt.enqueue_at(
            t0 + Duration::from_millis(100),
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 0,
                now: t0 + Duration::from_millis(100),
            }),
        );
        let _ = rt.admit_ordered_input_incremental(
            t0 + Duration::from_millis(50),
            ORDER_RANK_NORMAL,
            999,
            ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                device: 1,
                now: t0 + Duration::from_millis(50),
            }),
            DispatchAttribution::Batch,
        );
        for _ in 0..=SHADOW_BACKLOG_MAX_AGE_RELEASES {
            rt.note_release_boundary(drv.staged_shadow_len());
        }
        let pd = rt.service_backlog_slot(
            Some(&mut drv as &mut dyn ArmDriver),
            0,
            Some(t0 + Duration::from_millis(50)),
            || t0,
        );
        assert!(pd.cap_discarded);
        drop(rt);
    });
    let lock_after = armd::rt_core::rt_gate::rt_lock_attempts();
    assert_eq!(
        (allocs, frees),
        (0, 0),
        "PR4a-2 step 2 partial drain + incremental insertion + finish_pending_insertion + O(1) discard + drop must perform (0, 0) heap ops"
    );
    assert_eq!(
        lock_after - lock_before,
        0,
        "PR4a-2 step 2 backlog path must perform 0 RT lock attempts"
    );
    hub.drain_now();
    assert!(hub.snapshot().ring.interval_unverifiable);
}
