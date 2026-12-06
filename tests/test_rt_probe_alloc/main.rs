//! Allocation and lock-freedom proof for the measurement-only RT probe (`feature = "rt-probe"`).
//!
//! Verifies under [`TimedAlloc`] and [`armd::rt_core::rt_gate`]:
//! 1. Standalone SPSC probe ring push, wrap-around, and drop counting perform 0 heap ops and 0 RT locks.
//! 2. Full RT executor releases with `rt-probe` compiled in and `--rt-probe` OFF perform 0 heap ops,
//!    0 RT locks, and emit 0 probe records.
//! 3. Full RT executor releases with `rt-probe` compiled in and `--rt-probe` ON perform 0 heap ops,
//!    0 RT locks, 0 drops, and record paired periodic + stop-class timestamps and skip-reason bits.

use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use armd::diagnostics::alloc::{self, AllocCounts, TimedAlloc};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::rt_core::probe::{
    self, ProbeEventClass, ProbeRecord, RING_CAPACITY, SKIP_STOPPED_THIS_RELEASE,
};
use armd::rt_core::rt_gate;
use armd::{ArmConfig, ArmSupervisor};

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

#[path = "../mit_support/scripted_clock.rs"]
mod scripted_clock;
use scripted_clock::ScriptedClock;

fn alloc_cfg(period: Duration) -> ExecutorConfig {
    let mut cfg = ExecutorConfig::for_tests(period);
    cfg.alloc_timing = true;
    cfg
}

#[test]
fn probe_ring_wrap_drop_and_zero_alloc_zero_lock() {
    let (mut prod, mut cons) = probe::probe_ring(8);
    const { assert!(RING_CAPACITY >= 8192) };

    let jh = thread::spawn(move || {
        alloc::time_this_thread();
        let lock_before = rt_gate::rt_lock_attempts();
        let before = alloc::snapshot_counts();

        // Fill 8 slots + overflow 4 -> 4 drops, 0 allocs
        for seq in 1..=12u64 {
            let pushed = prod.try_push(ProbeRecord {
                release_seq: seq,
                event_class: if seq % 3 == 0 {
                    ProbeEventClass::Stop
                } else {
                    ProbeEventClass::Periodic
                },
                ..ProbeRecord::default()
            });
            assert_eq!(pushed, seq <= 8);
        }
        assert_eq!(prod.dropped(), 4);

        // Drain 5 slots to force wrap-around
        let mut popped = [0u64; 5];
        for slot in &mut popped {
            *slot = cons.try_pop().expect("record").release_seq;
        }
        assert_eq!(popped, [1, 2, 3, 4, 5]);

        // Push 7 more: 5 succeed (wrapping across ring end), 2 drop -> total 6 drops
        for seq in 100..107u64 {
            let pushed = prod.try_push(ProbeRecord {
                release_seq: seq,
                ..ProbeRecord::default()
            });
            assert_eq!(pushed, seq < 105);
        }
        assert_eq!(prod.dropped(), 6);
        assert_eq!(cons.dropped(), 6);

        let after = alloc::snapshot_counts();
        let lock_after = rt_gate::rt_lock_attempts();

        assert_eq!(
            after.delta_since(before),
            AllocCounts::ZERO,
            "SPSC probe ring push/pop/wrap/drop must perform strictly 0 heap operations"
        );
        assert_eq!(
            lock_after - lock_before,
            0,
            "SPSC probe ring must perform 0 RT lock attempts"
        );

        let mut remaining = Vec::new();
        assert_eq!(cons.drain_into(&mut remaining), 8);
        let seqs: Vec<u64> = remaining.iter().map(|r| r.release_seq).collect();
        assert_eq!(seqs, vec![6, 7, 8, 100, 101, 102, 103, 104]);
    });
    jh.join().unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_executor_flag_off_zero_alloc_zero_lock_zero_records() {
    probe::disable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    clock.run_steps(period_ns, 5);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 3);

    assert_eq!(handle.stats().completed_releases.load(Ordering::Acquire), 8);
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "flag-off RT releases must perform strictly 0 heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "flag-off RT releases must perform 0 RT lock attempts"
    );

    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert!(!snap.enabled);
    assert_eq!(snap.ring_dropped, 0);
    assert!(
        snap.records.is_empty(),
        "flag-off run must emit 0 probe records, got {}",
        snap.records.len()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_executor_flag_on_zero_alloc_zero_lock_captures_stop_and_periodic() {
    probe::enable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    // Run 4 normal periodic releases, request an authorized stop, then run 4 more releases.
    clock.run_steps(period_ns, 4);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 4);

    assert_eq!(handle.stats().completed_releases.load(Ordering::Acquire), 8);
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "flag-on RT releases must perform strictly 0 heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "flag-on RT releases must perform 0 RT lock attempts"
    );

    probe::disable();
    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0, "expected zero SPSC drops");
    assert_eq!(
        snap.records.len(),
        8,
        "expected 8 probed releases, got {}",
        snap.records.len()
    );

    let periodic_count = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Periodic)
        .count();
    let stop_recs: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Stop)
        .collect();
    assert!(periodic_count >= 4, "expected >=4 periodic records, got {periodic_count}");
    assert!(
        !stop_recs.is_empty(),
        "expected at least one stop-class record in {:?}",
        snap.records
            .iter()
            .map(|r| (r.release_seq, r.event_class, r.skip_reason_bits))
            .collect::<Vec<_>>()
    );

    let stop_rec = stop_recs[0];
    assert!(stop_rec.t_wake_ns > 0);
    assert!(stop_rec.t_urgent_accepted_ns > 0);
    assert!(stop_rec.t_slot_enter_ns > 0);
    assert!(stop_rec.t_release_end_ns >= stop_rec.t_slot_enter_ns);
    assert!(stop_rec.t_next_planned_ns > 0);
    assert!(stop_rec.t_next_wake_ns > 0, "subsequent release must stamp t_next_wake_ns");
    assert_ne!(
        stop_rec.skip_reason_bits & SKIP_STOPPED_THIS_RELEASE,
        0,
        "stop-class release must set SKIP_STOPPED_THIS_RELEASE"
    );
    assert!(!stop_rec.shadow_ran, "stop-class release must still skip shadow flush");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_runtime_http_toggle_off_to_on_to_off_zero_alloc_zero_lock() {
    use axum::body::Body;
    use axum::http::{header, Request, StatusCode};
    use tower::ServiceExt;

    probe::disable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let auth = armd::OperatorAuth::enforced("135790", 1800);
    let (token, _) = auth.unlock("135790").unwrap();
    let router = armd::create_router_with_auth(sup.clone(), auth);

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    // 1. Flag starts OFF: 4 releases emit 0 probe records and 0 allocs/locks.
    clock.run_steps(period_ns, 4);
    assert_eq!(probe::status().records, 0);
    assert!(!probe::is_enabled());
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

    // 2. Unauthorized POST rejected (403) and keeps probe OFF.
    let unauth = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(unauth.status(), StatusCode::FORBIDDEN);
    assert!(!probe::is_enabled());

    // 3. Authorized POST enabled=true -> subsequent releases emit records with 0 RT allocs/locks.
    let on_resp = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::AUTHORIZATION, format!("Bearer {token}"))
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(on_resp.status(), StatusCode::OK);
    let on_json: serde_json::Value =
        serde_json::from_slice(&axum::body::to_bytes(on_resp.into_body(), usize::MAX).await.unwrap())
            .unwrap();
    assert_eq!(on_json["enabled"], true);
    assert_eq!(on_json["drops"], 0);

    clock.run_steps(period_ns, 5);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 2);

    // 4. Authorized POST enabled=false -> flush transition record on next wake, then no new records.
    let off_resp = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::AUTHORIZATION, format!("Bearer {token}"))
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":false}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(off_resp.status(), StatusCode::OK);
    let off_json: serde_json::Value =
        serde_json::from_slice(&axum::body::to_bytes(off_resp.into_body(), usize::MAX).await.unwrap())
            .unwrap();
    assert_eq!(off_json["enabled"], false);
    assert_eq!(off_json["drops"], 0);

    // All 7 ON-block releases are already published immediately at finish_release (0 work on OFF).
    let after_off_count = probe::status().records;
    assert_eq!(
        after_off_count, 7,
        "expected exactly the 7 ON-block releases to be recorded, got {after_off_count}"
    );

    // Step 5 more releases while OFF -> zero new records and zero ring pushes!
    clock.run_steps(period_ns, 5);
    assert_eq!(
        probe::status().records,
        after_off_count,
        "no new records may appear after POST enabled=false"
    );

    // Verify 0 RT heap allocations and 0 RT lock attempts across the entire toggle lifecycle!
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "runtime HTTP toggle must perform strictly 0 RT heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "runtime HTTP toggle must perform 0 RT lock attempts"
    );

    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0);
    assert_eq!(snap.records.len(), 7);
    assert!(
        snap.records.iter().any(|r| r.event_class == ProbeEventClass::Stop),
        "ON block must capture the stop release"
    );
    assert!(
        snap.records[..6].iter().all(|r| r.t_next_wake_ns > 0),
        "consecutive ON releases must have t_next_wake_ns linked on non-RT drain"
    );
}

/// Zero-alloc, lock-free 6-axis Feetech serial responder for RT probe + torque-shadow tests.
struct ZeroAllocFeetechBus {
    regs: [[u8; 128]; 6],
    rx: [u8; 256],
    rx_len: usize,
    clock: Option<Arc<armd::transport::MockClock>>,
}

impl ZeroAllocFeetechBus {
    fn new(clock: Option<Arc<armd::transport::MockClock>>) -> Self {
        let mut regs = [[0u8; 128]; 6];
        for r in &mut regs {
            use armd::protocol::feetech::*;
            r[usize::from(REG_MODEL_L)..][..2]
                .copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
            r[usize::from(REG_MIN_ANGLE_LIMIT_L)..][..2].copy_from_slice(&856u16.to_le_bytes());
            r[usize::from(REG_MIN_ANGLE_LIMIT_L) + 2..][..2]
                .copy_from_slice(&3000u16.to_le_bytes());
            r[usize::from(REG_PROTECTION_CURRENT_L)..][..2].copy_from_slice(&500u16.to_le_bytes());
            r[usize::from(REG_HOMING_OFFSET_L)..][..2].copy_from_slice(&42u16.to_le_bytes());
            r[usize::from(REG_PRESENT_POSITION_L)..][..2].copy_from_slice(&2048u16.to_le_bytes());
            r[usize::from(REG_GOAL_POSITION_L)..][..2].copy_from_slice(&2048u16.to_le_bytes());
            r[usize::from(REG_PRESENT_TEMPERATURE)] = 30;
            r[usize::from(REG_TORQUE_ENABLE)] = 0;
            r[usize::from(REG_LOCK)] = 1;
        }
        Self {
            regs,
            rx: [0u8; 256],
            rx_len: 0,
            clock,
        }
    }

    fn push(&mut self, bytes: &[u8]) {
        let avail = self.rx.len().saturating_sub(self.rx_len);
        let n = bytes.len().min(avail);
        self.rx[self.rx_len..self.rx_len + n].copy_from_slice(&bytes[..n]);
        self.rx_len += n;
    }

    fn status(&mut self, id: u8, params: &[u8]) {
        let length = (params.len() + 2) as u8;
        let chk = armd::protocol::feetech::calculate_checksum(id, length, 0, params);
        self.push(&[0xFF, 0xFF, id, length, 0]);
        self.push(params);
        self.push(&[chk]);
    }

    fn handle_tx(&mut self, pkt: &[u8]) {
        use armd::protocol::feetech::*;
        if pkt.len() < 6 || pkt[0] != 0xFF || pkt[1] != 0xFF {
            return;
        }
        let id = pkt[2];
        let inst = pkt[4];
        match inst {
            INST_PING => {
                if (1..=6).contains(&id) {
                    self.status(id, &[]);
                }
            }
            INST_READ if pkt.len() >= 8 => {
                let reg = usize::from(pkt[5]);
                let count = usize::from(pkt[6]).min(20);
                if (1..=6).contains(&id) && reg + count <= 128 {
                    let mut buf = [0u8; 20];
                    buf[..count].copy_from_slice(&self.regs[usize::from(id - 1)][reg..reg + count]);
                    self.status(id, &buf[..count]);
                }
            }
            INST_SYNC_READ if pkt.len() >= 8 => {
                let reg = usize::from(pkt[5]);
                let count = usize::from(pkt[6]).min(20);
                let ids_end = pkt.len().saturating_sub(1);
                for &sid in &pkt[7..ids_end] {
                    if (1..=6).contains(&sid) && reg + count <= 128 {
                        let mut buf = [0u8; 20];
                        buf[..count]
                            .copy_from_slice(&self.regs[usize::from(sid - 1)][reg..reg + count]);
                        self.status(sid, &buf[..count]);
                    }
                }
            }
            INST_WRITE if pkt.len() >= 7 => {
                let reg = usize::from(pkt[5]);
                let data = &pkt[6..pkt.len().saturating_sub(1)];
                if (1..=6).contains(&id) && reg + data.len() <= 128 {
                    self.regs[usize::from(id - 1)][reg..reg + data.len()].copy_from_slice(data);
                    self.status(id, &[]);
                }
            }
            INST_SYNC_WRITE if pkt.len() >= 8 => {
                let reg = usize::from(pkt[5]);
                let per = usize::from(pkt[6]);
                let mut i = 7;
                let end = pkt.len().saturating_sub(1);
                while i + 1 + per <= end {
                    let sid = pkt[i];
                    let data = &pkt[i + 1..i + 1 + per];
                    if (1..=6).contains(&sid) && reg + per <= 128 {
                        self.regs[usize::from(sid - 1)][reg..reg + per].copy_from_slice(data);
                    }
                    i += 1 + per;
                }
            }
            _ => {}
        }
    }
}

impl armd::transport::Transport for ZeroAllocFeetechBus {
    fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
        self.clock
            .as_ref()
            .map(|c| Arc::clone(c) as Arc<dyn armd::transport::DriverClock>)
    }
    fn supports_bounded_io(&self) -> bool {
        true
    }
    fn write_bounded_fenced(
        &mut self,
        data: &[u8],
        _deadline: std::time::Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<(), armd::transport::BoundedIoError> {
        if !check() {
            return Err(armd::transport::BoundedIoError::Fenced);
        }
        self.handle_tx(data);
        Ok(())
    }
    fn read_bounded(
        &mut self,
        out: &mut [u8],
        _deadline: std::time::Instant,
    ) -> Result<usize, armd::transport::BoundedIoError> {
        self.try_read_nonblocking(out)
    }
    fn read_bounded_fenced(
        &mut self,
        out: &mut [u8],
        deadline: std::time::Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, armd::transport::BoundedIoError> {
        if !check() {
            return Err(armd::transport::BoundedIoError::Fenced);
        }
        self.read_bounded(out, deadline)
    }
    fn try_read_nonblocking(
        &mut self,
        out: &mut [u8],
    ) -> Result<usize, armd::transport::BoundedIoError> {
        let n = self.rx_len.min(out.len());
        out[..n].copy_from_slice(&self.rx[..n]);
        if n < self.rx_len {
            self.rx.copy_within(n..self.rx_len, 0);
        }
        self.rx_len -= n;
        Ok(n)
    }
    fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> {
        self.rx_len = 0;
        Ok(())
    }
    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }
    fn tx_wire_budget(&self, _len: usize) -> Duration {
        Duration::ZERO
    }
    fn tx_wire_min_time(&self, _len: usize) -> Duration {
        Duration::ZERO
    }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
        Ok(self.try_read_nonblocking(out).unwrap_or(0))
    }
    fn write(&mut self, data: &[u8]) -> Result<usize, armd::transport::TransportError> {
        self.handle_tx(data);
        Ok(data.len())
    }
    fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
        Ok(())
    }
    fn clear_input_buffer(&mut self) {
        self.rx_len = 0;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_shadow_capture_and_estop_latched_overflow_baseline_zero_alloc() {
    use armd::driver::{ArmDriver, FeetechArmDriver};
    use armd::rt_core::probe::SKIP_ESTOP_LATCHED;

    probe::enable();
    probe::reset_for_test();

    let bus = ZeroAllocFeetechBus::new(None);
    let mut drv = FeetechArmDriver::new(bus, vec![1, 2, 3, 4, 5, 6])
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_feetech_qualification();
    drv.read_joint_states().expect("initial feetech read");

    let mut cfg = ArmConfig::default();
    cfg.torque_shadow_enabled = true;
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let exec_clock = ScriptedClock::new();
    let hooks = PersistTestHooks {
        clock: Some(exec_clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    // 1. Periodic releases: shadow_capture runs and shadow slot drains tap buffer.
    for _ in 0..4 {
        exec_clock.run_steps(period_ns, 1);
    }

    // 2. Authorized stop event: shadow_capture runs, slot skipped.
    handle.stop_requests().request();
    exec_clock.run_steps(period_ns, 1);

    // 3. Latch E-stop and hold for 80 releases (> 64-slot ReleaseTapBuffer).
    //    Because control_loop.rs:785-786 gates off the shadow slot while E-stop is latched,
    //    this measures directly whether 1.6.6 already overflows the tap buffer / loses evidence.
    let estop_task = {
        let sup_estop = Arc::clone(&sup);
        tokio::spawn(async move { sup_estop.trigger_e_stop().await })
    };
    while !sup.test_estop_latched() {
        tokio::task::yield_now().await;
    }
    for _ in 0..80 {
        exec_clock.run_steps(period_ns, 1);
    }
    let _ = estop_task.await.unwrap();

    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "probed shadow_capture + latched E-stop releases must perform 0 heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "probed shadow_capture + latched E-stop releases must perform 0 RT lock attempts"
    );

    probe::disable();
    let _ = sup
        .emergency_process_exit_disable_until(std::time::Instant::now() + Duration::from_secs(2))
        .await;
    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0);
    assert_eq!(snap.records.len(), 85);

    let periodic: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Periodic)
        .collect();
    let stops: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Stop)
        .collect();
    let estops: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Estop)
        .collect();
    let estop_holds: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::EstopHold)
        .collect();

    assert!(periodic.len() >= 4, "expected >=4 periodic records, got {}", periodic.len());
    assert!(!stops.is_empty(), "expected stop event record");
    assert!(!estops.is_empty(), "expected E-stop event record");
    assert!(
        estop_holds.len() >= 15,
        "expected >=15 steady EstopHold records, got {}",
        estop_holds.len()
    );

    assert!(
        periodic.iter().all(|r| r.shadow_capture_calls > 0 && r.shadow_capture_items >= 6),
        "periodic releases must attribute shadow_capture calls and >=6 axis items"
    );
    assert!(
        stops[0].shadow_capture_calls > 0,
        "stop event release must attribute shadow_capture calls (got calls={}, items={}, ns={})",
        stops[0].shadow_capture_calls,
        stops[0].shadow_capture_items,
        stops[0].shadow_capture_ns
    );
    assert!(
        estops[0].shadow_capture_calls > 0,
        "E-stop event release must attribute shadow_capture"
    );
    assert!(
        estop_holds
            .iter()
            .all(|r| r.repeated_hold && !r.shadow_ran && (r.skip_reason_bits & SKIP_ESTOP_LATCHED) != 0),
        "steady latched E-stop ticks must classify as EstopHold with SKIP_ESTOP_LATCHED and shadow_ran=false"
    );

    // Baseline verification: while E-stop is latched for 80 releases on 6-axis Feetech,
    // ReleaseTapBuffer (cap 64) saturates and begins dropping records before E-stop clears.
    let max_fifo_depth = estop_holds.iter().map(|r| r.shadow_fifo_depth).max().unwrap_or(0);
    let max_tap_depth = estop_holds.iter().map(|r| r.shadow_tap_depth).max().unwrap_or(0);
    let max_tap_dropped = estop_holds
        .iter()
        .map(|r| r.shadow_tap_dropped_total)
        .max()
        .unwrap_or(0);
    let total_loss_delta: u64 = estop_holds.iter().map(|r| r.shadow_loss_records_delta).sum();
    let total_loss_events: u64 = estop_holds.iter().map(|r| r.shadow_loss_events_delta).sum();
    assert!(
        max_fifo_depth >= 70,
        "owner FIFO must accumulate Release inputs while E-stop is latched (max_fifo_depth={max_fifo_depth})"
    );
    assert_eq!(max_tap_depth, 64, "64-slot ReleaseTapBuffer saturates under latched E-stop");
    assert!(
        max_tap_dropped > 0 && total_loss_delta > 0 && total_loss_events > 0,
        "1.6.6 latched E-stop baseline must detect tap-buffer overflow loss (max_tap_dropped={max_tap_dropped}, loss_delta={total_loss_delta}, loss_events={total_loss_events})"
    );
    assert_eq!(
        total_loss_delta, max_tap_dropped,
        "per-release loss delta sum must conserve total tap-buffer drops"
    );
}

#[test]
fn probe_standalone_safe_hold_both_paths_slack_throughput_and_zero_alloc() {
    use armd::driver::{ArmDriver, FeetechArmDriver};
    use armd::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldControl, SafeHoldReason};
    use armd::torque::shadow::ShadowRuntime;
    use armd::torque::VendorKind;
    use std::sync::atomic::AtomicUsize;
    use std::time::Instant;

    probe::enable();
    probe::reset_for_test();

    let clock = Arc::new(armd::transport::MockClock::new());
    let mut cfg = ArmConfig::default();
    cfg.torque_shadow_enabled = true;
    let period = Duration::from_millis(20);

    // Path A: `run_loop_until_process_exit_with_shadow` (entry SafeHold + steady SafeHoldHold)
    let path_a_allocs = {
        let bus = ZeroAllocFeetechBus::new(Some(clock.clone()));
        let mut drv = FeetechArmDriver::new(bus, vec![1, 2, 3, 4, 5, 6])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        drv.read_joint_states().expect("initial feetech read");

        let mut bufs = SafeHoldBuffers::from_config(&cfg, period);
        let ctrl = Arc::new(SafeHoldControl::new());
        let ctrl_sleep = Arc::clone(&ctrl);
        let (mut shadow, _hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        let ticks_seen = AtomicUsize::new(0);
        let c_now = clock.clone();
        let c_sleep = clock.clone();

        let jh = thread::spawn(move || {
            alloc::time_this_thread();
            let lock_before = rt_gate::rt_lock_attempts();
            let alloc_before = alloc::snapshot_counts();
            let _ = bufs.run_loop_until_process_exit_with_shadow(
                &mut drv,
                &ctrl,
                SafeHoldReason::TeardownWhileEnergized,
                move || c_now.now(),
                move |_d| {
                    c_sleep.advance(period);
                    if ticks_seen.fetch_add(1, Ordering::Relaxed) + 1 >= 5 {
                        ctrl_sleep.request_process_exit_disable(Instant::now() + Duration::from_millis(50));
                    }
                },
                Some(&mut shadow),
            );
            let alloc_delta = alloc::snapshot_counts().delta_since(alloc_before);
            let lock_delta = rt_gate::rt_lock_attempts() - lock_before;
            (alloc_delta, lock_delta)
        });
        jh.join().unwrap()
    };
    assert_eq!(
        path_a_allocs.0,
        AllocCounts::ZERO,
        "standalone SAFE-HOLD main loop with rt-probe on must perform 0 heap ops"
    );
    assert_eq!(
        path_a_allocs.1, 0,
        "standalone SAFE-HOLD main loop with rt-probe on must perform 0 RT lock attempts"
    );

    // Path B: `run_post_exit_hold_forever` (steady SafeHoldPostExit ticks)
    let path_b_done = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let path_b_allocs = Arc::new((
        std::sync::atomic::AtomicU64::new(u64::MAX),
        std::sync::atomic::AtomicU64::new(u64::MAX),
    ));
    {
        let done_tx = Arc::clone(&path_b_done);
        let metrics_tx = Arc::clone(&path_b_allocs);
        let c_b = Arc::new(armd::transport::MockClock::new());
        let bus = ZeroAllocFeetechBus::new(Some(c_b.clone()));
        let mut drv = FeetechArmDriver::new(bus, vec![1, 2, 3, 4, 5, 6])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        drv.read_joint_states().expect("initial feetech read");

        let mut bufs = SafeHoldBuffers::from_config(&cfg, period);
        let ctrl = SafeHoldControl::new();
        let (mut shadow, _hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(c_b.clone()));
        let ticks_seen = AtomicUsize::new(0);
        let c_now = c_b.clone();
        let c_sleep = c_b.clone();

        thread::spawn(move || {
            alloc::time_this_thread();
            let lock_before = rt_gate::rt_lock_attempts();
            let alloc_before = alloc::snapshot_counts();
            bufs.run_post_exit_hold_forever(
                &mut drv,
                &ctrl,
                move || c_now.now(),
                move |_d| {
                    c_sleep.advance(period);
                    if ticks_seen.fetch_add(1, Ordering::Relaxed) + 1 >= 4 {
                        let delta = alloc::snapshot_counts().delta_since(alloc_before);
                        metrics_tx.0.store(delta.total(), Ordering::Release);
                        metrics_tx
                            .1
                            .store(rt_gate::rt_lock_attempts() - lock_before, Ordering::Release);
                        done_tx.store(true, Ordering::Release);
                        loop {
                            thread::park();
                        }
                    }
                },
                Some(&mut shadow),
            );
        });

        let wait_dl = Instant::now() + Duration::from_secs(5);
        while !path_b_done.load(Ordering::Acquire) {
            assert!(Instant::now() < wait_dl, "timed out waiting for Path B SAFE-HOLD ticks");
            thread::sleep(Duration::from_millis(5));
        }
    }
    assert_eq!(
        path_b_allocs.0.load(Ordering::Acquire),
        0,
        "standalone SAFE-HOLD post-exit loop with rt-probe on must perform 0 heap ops"
    );
    assert_eq!(
        path_b_allocs.1.load(Ordering::Acquire),
        0,
        "standalone SAFE-HOLD post-exit loop with rt-probe on must perform 0 RT lock attempts"
    );

    probe::disable();
    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0);

    let sh_entry: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::SafeHold)
        .collect();
    let sh_steady: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::SafeHoldHold)
        .collect();
    let sh_post_exit: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::SafeHoldPostExit)
        .collect();

    assert_eq!(sh_entry.len(), 1, "expected 1 entry SafeHold tick, got {}", sh_entry.len());
    assert_eq!(
        sh_steady.len(),
        4,
        "expected 4 steady SafeHoldHold ticks in Path A, got {}",
        sh_steady.len()
    );
    assert!(
        sh_post_exit.len() >= 4,
        "expected >=4 steady SafeHoldPostExit ticks in Path B, got {}",
        sh_post_exit.len()
    );
    for r in sh_steady.iter().chain(sh_post_exit.iter()) {
        assert!(r.repeated_hold);
        assert!(r.shadow_ran, "steady SAFE-HOLD tick must report shadow_ran=true");
        assert!(r.shadow_reducer_items > 0, "steady SAFE-HOLD tick must reduce shadow items");
        assert!(r.shadow_capture_calls > 0, "steady SAFE-HOLD tick must time shadow_capture");
        assert!(r.t_slot_enter_ns > 0 && r.t_slot_done_ns >= r.t_slot_enter_ns);
        assert!(
            r.t_next_planned_ns > r.t_release_end_ns,
            "steady SAFE-HOLD tick must have positive slack (planned={}, end={})",
            r.t_next_planned_ns,
            r.t_release_end_ns
        );
    }
    assert_ne!(
        sh_steady[0].session_id, sh_post_exit[0].session_id,
        "Path A and Path B SAFE-HOLD loops must have distinct session_ids"
    );
    assert!(
        sh_steady[0].t_next_wake_ns > 0 && sh_post_exit[0].t_next_wake_ns > 0,
        "consecutive ticks within each standalone SAFE-HOLD path must link t_next_wake_ns"
    );
}
