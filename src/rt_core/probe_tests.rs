use super::*;
use std::sync::Mutex;

/// Serializes unit tests that mutate the process-global `PROBE_ENABLED` / `GLOBAL_HUB`
/// so `cargo test --lib` (multi-threaded) is as deterministic as `cargo nextest`.
static TEST_PROBE_LOCK: Mutex<()> = Mutex::new(());

#[test]
fn ring_wrap_and_drop_count_are_exact() {
    let (mut prod, mut cons) = probe_ring(8);
    assert_eq!(prod.dropped(), 0);
    // Push 8 (full), then 3 overflow -> 3 drops
    for seq in 1..=11u64 {
        let ok = prod.try_push(ProbeRecord {
            release_seq: seq,
            ..ProbeRecord::default()
        });
        assert_eq!(ok, seq <= 8);
    }
    assert_eq!(prod.dropped(), 3);
    assert_eq!(cons.dropped(), 3);

    // Drain 4 to force ring wrap-around on subsequent pushes
    let mut got = Vec::new();
    for _ in 0..4 {
        got.push(cons.try_pop().unwrap().release_seq);
    }
    assert_eq!(got, vec![1, 2, 3, 4]);

    // Push 6 more: 4 succeed (wrapping), 2 drop
    for seq in 100..106u64 {
        let ok = prod.try_push(ProbeRecord {
            release_seq: seq,
            ..ProbeRecord::default()
        });
        assert_eq!(ok, seq < 104);
    }
    assert_eq!(prod.dropped(), 5);

    let mut rest = Vec::new();
    let n = cons.drain_into(&mut rest);
    assert_eq!(n, 8);
    let seqs: Vec<u64> = rest.iter().map(|r| r.release_seq).collect();
    assert_eq!(seqs, vec![5, 6, 7, 8, 100, 101, 102, 103]);
}

#[test]
fn default_ring_capacity_meets_design_minimum() {
    const { assert!(RING_CAPACITY >= 8192) };
    let (mut prod, mut cons) = probe_ring(RING_CAPACITY);
    for seq in 1..=(RING_CAPACITY as u64) {
        assert!(prod.try_push(ProbeRecord {
            release_seq: seq,
            ..ProbeRecord::default()
        }));
    }
    assert!(!prod.try_push(ProbeRecord::default()));
    assert_eq!(prod.dropped(), 1);
    assert_eq!(cons.try_pop().unwrap().release_seq, 1);
}

#[test]
fn event_class_escalation_and_jsonl_roundtrip() {
    assert_eq!(
        ProbeEventClass::Periodic.escalate(ProbeEventClass::Stop),
        ProbeEventClass::Stop
    );
    assert_eq!(
        ProbeEventClass::Stop.escalate(ProbeEventClass::Urgent),
        ProbeEventClass::Stop
    );
    assert_eq!(
        ProbeEventClass::Stop.escalate(ProbeEventClass::StopLeaseLoss),
        ProbeEventClass::StopLeaseLoss
    );
    assert_eq!(
        ProbeEventClass::StopLeaseLoss.escalate(ProbeEventClass::Estop),
        ProbeEventClass::Estop
    );
    assert_eq!(
        ProbeEventClass::Estop.escalate(ProbeEventClass::SafeHold),
        ProbeEventClass::SafeHold
    );
    assert_eq!(
        ProbeEventClass::SafeHoldHold.escalate(ProbeEventClass::SafeHoldPostExit),
        ProbeEventClass::SafeHoldPostExit
    );
    assert_eq!(
        ProbeEventClass::SafeHoldPostExit.escalate(ProbeEventClass::SafeHold),
        ProbeEventClass::SafeHold
    );
    assert!(!ProbeEventClass::SafeHoldPostExit.is_event());
    assert_eq!(ProbeEventClass::SafeHoldPostExit.as_str(), "safe_hold_post_exit");

    let rec = ProbeRecord {
        session_id: 7,
        release_seq: 42,
        period_ns: 20_000_000,
        event_class: ProbeEventClass::Stop,
        skip_reason_bits: SKIP_STOPPED_THIS_RELEASE,
        tx_flags: TX_SENT,
        t_urgent_accepted_ns: 1_000,
        t_last_tx_done_ns: 2_500,
        t_slot_enter_ns: 3_000,
        t_slot_done_ns: 3_000,
        t_release_end_ns: 4_000,
        t_next_planned_ns: 20_000_000,
        t_next_wake_ns: 20_100_000,
        shadow_capture_ns: 12_345,
        shadow_capture_calls: 2,
        shadow_capture_items: 7,
        shadow_fifo_depth: 11,
        shadow_tap_depth: 6,
        shadow_tap_dropped_total: 3,
        shadow_staging_overflow_events_total: 1,
        shadow_staging_dropped_total: 4,
        shadow_driver_staging_dropped_total: 2,
        shadow_ring_overflow_events_total: 0,
        shadow_interval_unverifiable: true,
        shadow_loss_records_delta: 3,
        shadow_loss_events_delta: 1,
        ..ProbeRecord::default()
    };
    let snap = ProbeSnapshot {
        enabled: true,
        session_id: 7,
        ring_capacity: RING_CAPACITY,
        ring_dropped: 2,
        store_evicted: 0,
        total_drained: 1,
        records: vec![rec],
    };
    let body = format_jsonl(&snap);
    let lines: Vec<&str> = body.lines().collect();
    assert_eq!(lines.len(), 2);
    let meta: serde_json::Value = serde_json::from_str(lines[0]).unwrap();
    assert_eq!(meta["type"], "meta");
    assert_eq!(meta["session_id"], 7);
    assert_eq!(meta["drops"], 2);
    assert_eq!(meta["count"], 1);
    let decoded: ProbeRecord = serde_json::from_str(lines[1]).unwrap();
    assert_eq!(decoded, rec);
}

#[test]
fn toggle_off_marks_evaluate_zero_argument_clock_reads_and_mid_release_toggle_stays_coherent() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    disable();
    reset_for_test();
    let mut sess = ProbeSession::enter();

    // 1. Toggle OFF: mark macros must NOT evaluate argument expressions (zero clock reads).
    let clock_reads = AtomicUsize::new(0);
    let counting_clock = || -> u64 {
        clock_reads.fetch_add(1, Ordering::Relaxed);
        123_456
    };
    sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
    assert!(!sess.is_recording());
    assert!(!is_release_active());
    crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
    crate::rt_core::probe::mark!(sub_wake_done, counting_clock(), true);
    crate::rt_core::probe::mark!(shadow_capture, counting_clock(), 3);
    crate::rt_core::probe::mark!(finish_release, &mut sess, counting_clock(), counting_clock(), 20_000_000);
    assert_eq!(
        clock_reads.load(Ordering::Relaxed),
        0,
        "toggle-off release must evaluate zero clock arguments at mark sites"
    );
    assert_eq!(status().records, 0);

    // 2. Toggle OFF -> ON mid-release: current release still records nothing, never half-publishes.
    sess.begin_release(2, 20_000_000, 20_001_000, 20_001_020, 0, 40_001_000);
    assert!(!sess.is_recording());
    enable();
    crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
    assert_eq!(clock_reads.load(Ordering::Relaxed), 0);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);
    assert_eq!(status().records, 0, "OFF->ON mid-release must not half-publish");

    // 3. Toggle ON -> OFF mid-release: started record completes cleanly with t_release_end_ns > 0.
    sess.begin_release(3, 20_000_000, 40_001_000, 40_001_050, 0, 60_001_000);
    assert!(sess.is_recording());
    disable();
    crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
    assert_eq!(clock_reads.load(Ordering::Relaxed), 1);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 60_001_000, 60_001_000, 20_000_000);

    // Next release is OFF -> emits nothing and does not push anything.
    sess.begin_release(4, 20_000_000, 60_001_000, 60_001_060, 0, 80_001_000);
    assert!(!sess.is_recording());
    crate::rt_core::probe::mark!(finish_release, &mut sess, 80_001_000, 80_001_000, 20_000_000);
    drop(sess);

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 1);
    assert_eq!(snap.records[0].release_seq, 3);
    assert!(snap.records[0].t_release_end_ns > 0, "ON->OFF mid-release must finish completely");
    assert_eq!(snap.records[0].t_sub_wake_enter_ns, 123_456);
}

#[test]
fn transport_tx_attribution_and_sub_wake_distinction() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();
    let mut sess = ProbeSession::enter();

    // Release 1: periodic release (even a hold/disable frame) + non-urgent transition wake
    // -> stays Periodic, TX_PERIODIC_SENT only, t_last_tx_done_ns == 0.
    sess.begin_release(10, 20_000_000, 1000, 1010, 0, 20_001_000);
    crate::rt_core::probe::mark!(transport_tx_ok);
    crate::rt_core::probe::mark!(sub_wake_enter, 4000);
    {
        let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, false);
        crate::rt_core::probe::mark!(transport_tx_ok);
    }
    crate::rt_core::probe::mark!(sub_wake_done, 5000, false);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);

    // Release 2: urgent sub-wake guard -> TX_URGENT_SENT + t_last_tx_done_ns > 0,
    // and cleared immediately when guard drops.
    sess.begin_release(11, 20_000_000, 20_001_000, 20_001_010, 0, 40_001_000);
    crate::rt_core::probe::mark!(sub_wake_enter, 24_000_000);
    {
        let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, true);
        crate::rt_core::probe::mark!(transport_tx_ok);
    }
    crate::rt_core::probe::mark!(sub_wake_done, 25_000_000, true);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);

    // Release 3: stop-class release (urgent_accepted) -> transport TX stamped urgent.
    sess.begin_release(12, 20_000_000, 40_001_000, 40_001_010, 0, 60_001_000);
    crate::rt_core::probe::mark!(urgent_accepted, Stop);
    crate::rt_core::probe::mark!(transport_tx_ok);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 60_001_000, 60_001_000, 20_000_000);
    drop(sess);
    disable();

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 3);
    let r1 = snap.records[0];
    assert_eq!(r1.event_class, ProbeEventClass::Periodic);
    assert_ne!(r1.tx_flags & TX_PERIODIC_SENT, 0);
    assert_eq!(r1.tx_flags & TX_URGENT_SENT, 0);
    assert_eq!(r1.tx_flags & TX_SUB_WAKE_URGENT_STOP, 0);
    assert_eq!(r1.t_last_tx_done_ns, 0);

    let r2 = snap.records[1];
    assert_eq!(r2.event_class, ProbeEventClass::Urgent);
    assert_ne!(r2.tx_flags & TX_URGENT_SENT, 0);
    assert_ne!(r2.tx_flags & TX_SUB_WAKE_URGENT_STOP, 0);
    assert!(r2.t_last_tx_done_ns > 0);

    let r3 = snap.records[2];
    assert_eq!(r3.event_class, ProbeEventClass::Stop);
    assert_ne!(r3.tx_flags & TX_URGENT_SENT, 0);
    assert!(r3.t_last_tx_done_ns > 0);
}

#[test]
fn session_id_monotonic_and_drain_does_not_pair_across_sessions() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();

    let mut s1 = ProbeSession::enter();
    let id1 = s1.session_id();
    s1.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
    crate::rt_core::probe::mark!(finish_release, &mut s1, 20_001_000, 20_001_000, 20_000_000);
    s1.begin_release(2, 20_000_000, 20_001_000, 20_001_050, 0, 40_001_000);
    crate::rt_core::probe::mark!(finish_release, &mut s1, 40_001_000, 40_001_000, 20_000_000);
    drop(s1);

    // Simulated executor restart: release_seq restarts at 3 (or 1), but session_id increments.
    // Even if the new session emits seq == prev_seq + 1 (3), drain must NOT link t_next_wake_ns.
    let mut s2 = ProbeSession::enter();
    let id2 = s2.session_id();
    assert!(id2 > id1, "session_id must be strictly monotonic across restarts");
    s2.begin_release(3, 20_000_000, 100_000_000, 100_000_090, 0, 120_000_000);
    crate::rt_core::probe::mark!(finish_release, &mut s2, 120_000_000, 120_000_000, 20_000_000);
    s2.begin_release(4, 20_000_000, 120_000_000, 120_000_120, 0, 140_000_000);
    crate::rt_core::probe::mark!(finish_release, &mut s2, 140_000_000, 140_000_000, 20_000_000);
    drop(s2);
    disable();

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 4);
    assert_eq!(snap.records[0].session_id, id1);
    assert_eq!(snap.records[0].t_next_wake_ns, 20_001_050); // paired within session 1
    assert_eq!(snap.records[1].session_id, id1);
    assert_eq!(snap.records[1].t_next_wake_ns, 0); // NOT paired across session boundary
    assert_eq!(snap.records[2].session_id, id2);
    assert_eq!(snap.records[2].t_next_wake_ns, 120_000_120); // paired within session 2
    assert_eq!(snap.records[3].session_id, id2);
    assert_eq!(snap.records[3].t_next_wake_ns, 0);
}

#[test]
fn goal_protection_torque_off_on_periodic_release_records_protection_tx_and_no_tx_missing() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();
    let mut sess = ProbeSession::enter();

    // Normal periodic release where neither `stopped` nor `progress.tripped()` is set,
    // yet Feetech goal-drift protection sends a protective torque-off in the driver tail
    // before returning `FeetechGoalMismatch` (which later classifies the release SafeHold).
    sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
    crate::rt_core::probe::mark!(driver_tail_enter);
    {
        let _tail_g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, false);
        {
            let _prot_g = crate::rt_core::probe::urgent_tx_guard!(protection);
            crate::rt_core::probe::mark!(transport_tx_ok);
        }
    }
    crate::rt_core::probe::mark!(driver_tail_done);
    // Simulate `post_output_failure = Some(FeetechGoalMismatch)` escalating release to SafeHold.
    crate::rt_core::probe::mark!(urgent_accepted, SafeHold);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);

    // Next periodic release must NOT inherit protection context.
    sess.begin_release(2, 20_000_000, 20_001_000, 20_001_010, 0, 40_001_000);
    crate::rt_core::probe::mark!(transport_tx_ok);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);
    drop(sess);
    disable();

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 2);
    let r1 = snap.records[0];
    assert_eq!(r1.event_class, ProbeEventClass::SafeHold);
    assert_ne!(r1.tx_flags & TX_URGENT_SENT, 0);
    assert_ne!(r1.tx_flags & TX_PROTECTION_SENT, 0);
    assert_eq!(r1.tx_flags & TX_MISSING, 0, "successful goal-protection TX must not set TX_MISSING");
    assert!(r1.t_last_tx_done_ns > 0);

    let r2 = snap.records[1];
    assert_eq!(r2.event_class, ProbeEventClass::Periodic);
    assert_ne!(r2.tx_flags & TX_PERIODIC_SENT, 0);
    assert_eq!(r2.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT), 0);
    assert_eq!(r2.t_last_tx_done_ns, 0);
}

#[test]
fn urgent_tx_guard_clears_context_on_caught_panic() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();
    let mut sess = ProbeSession::enter();

    sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
    let res_urgent = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, true);
        panic!("simulated panic inside urgent guarded scope");
    }));
    assert!(res_urgent.is_err());

    let res_prot = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _g = crate::rt_core::probe::urgent_tx_guard!(protection);
        panic!("simulated panic inside protection guarded scope");
    }));
    assert!(res_prot.is_err());

    // After both caught panics, TLS context must be cleared so a periodic write stays periodic.
    crate::rt_core::probe::mark!(transport_tx_ok);
    crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);
    drop(sess);
    disable();

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 1);
    let r = snap.records[0];
    assert_eq!(r.event_class, ProbeEventClass::Periodic);
    assert_ne!(r.tx_flags & TX_PERIODIC_SENT, 0);
    assert_eq!(r.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT), 0);
    assert_eq!(r.t_last_tx_done_ns, 0);
}

#[test]
fn event_class_first_episode_vs_repeated_hold_separation() {
    // 1. Stop episode: first release is Stop (not repeated_hold), next held release is StopHold.
    let mut r1 = ProbeRecord::default();
    classify_release_episode(&mut r1, None, false, false, false, true, true, true);
    assert_eq!(r1.event_class, ProbeEventClass::Stop);
    assert!(!r1.repeated_hold);
    let h1 = next_episode_hold_state(r1.event_class, None, true, true, false);
    assert_eq!(h1, Some(ProbeEventClass::StopHold));

    let mut r2 = ProbeRecord::default();
    classify_release_episode(&mut r2, h1, false, false, false, false, true, true);
    assert_eq!(r2.event_class, ProbeEventClass::StopHold);
    assert!(r2.repeated_hold);

    // Resuming motion clears active hold episode back to Periodic.
    let h_moving = next_episode_hold_state(ProbeEventClass::Periodic, h1, false, true, false);
    assert_eq!(h_moving, None);

    // 2. E-stop episode: first release with estop_applied_now is Estop; subsequent latched
    //    releases are EstopHold (never inflating Estop event count).
    let mut e1 = ProbeRecord::default();
    classify_release_episode(&mut e1, None, false, true, true, true, true, true);
    assert_eq!(e1.event_class, ProbeEventClass::Estop);
    assert!(!e1.repeated_hold);
    let eh1 = next_episode_hold_state(e1.event_class, None, true, true, true);
    assert_eq!(eh1, Some(ProbeEventClass::EstopHold));

    let mut e2 = ProbeRecord::default();
    classify_release_episode(&mut e2, eh1, false, false, true, false, true, true);
    assert_eq!(e2.event_class, ProbeEventClass::EstopHold);
    assert!(e2.repeated_hold);

    // 3. Safe-hold episode: triggering release is SafeHold; subsequent is SafeHoldHold.
    let mut s1 = ProbeRecord::default();
    classify_release_episode(&mut s1, None, true, false, false, false, true, true);
    assert_eq!(s1.event_class, ProbeEventClass::SafeHold);
    assert!(!s1.repeated_hold);
    let sh1 = next_episode_hold_state(s1.event_class, None, true, true, false);
    assert_eq!(sh1, Some(ProbeEventClass::SafeHoldHold));

    let mut s2 = ProbeRecord::default();
    classify_release_episode(&mut s2, sh1, true, false, false, false, true, true);
    assert_eq!(s2.event_class, ProbeEventClass::SafeHoldHold);
    assert!(s2.repeated_hold);
}

#[test]
fn shadow_capture_phase_attributed_across_all_release_classes() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();

    let mut ctrl_sess = ProbeSession::enter();
    let cases = [
        (1u64, ProbeEventClass::Periodic, false, 6usize),
        (2, ProbeEventClass::Stop, false, 7),
        (3, ProbeEventClass::StopLeaseLoss, false, 8),
        (4, ProbeEventClass::Estop, false, 5),
        (5, ProbeEventClass::EstopHold, true, 6),
        (6, ProbeEventClass::SafeHold, false, 4),
    ];
    for (seq, cls, rep, items) in cases {
        ctrl_sess.begin_release(seq, 20_000_000, seq * 20_000_000, seq * 20_000_000 + 100, 0, (seq + 1) * 20_000_000);
        let t0 = crate::rt_core::probe::phase_start!();
        // Force a non-zero monotonic interval across capture calls.
        std::hint::black_box(t0);
        crate::rt_core::probe::mark!(shadow_capture, t0.saturating_sub(1_500), items);
        crate::rt_core::probe::mark!(shadow_capture, t0.saturating_sub(500), 2);
        if cls.is_event() {
            mark_urgent_accepted(cls);
        } else if rep {
            set_release_class_for_safe_hold(cls, true);
        }
        crate::rt_core::probe::mark!(
            finish_release,
            &mut ctrl_sess,
            (seq + 1) * 20_000_000,
            (seq + 1) * 20_000_000,
            20_000_000
        );
    }
    drop(ctrl_sess);

    // Also verify both standalone SAFE-HOLD paths push through the dedicated SAFE-HOLD ring.
    let mut sh_sess = ProbeSession::enter_safe_hold();
    let sh_id_main = sh_sess.session_id();
    for seq in 1..=2u64 {
        let t_wake = mono_ns();
        sh_sess.begin_release(seq, 20_000_000, t_wake, t_wake, 0, t_wake + 20_000_000);
        let t0 = crate::rt_core::probe::phase_start!();
        crate::rt_core::probe::mark!(shadow_capture, t0.saturating_sub(2_000), 3);
        let cls = if seq == 1 {
            ProbeEventClass::SafeHold
        } else {
            ProbeEventClass::SafeHoldHold
        };
        set_release_class_for_safe_hold(cls, seq > 1);
        crate::rt_core::probe::mark!(finish_release, &mut sh_sess, t_wake + 20_000_000, t_wake + 20_000_000, 20_000_000);
    }
    sh_sess.advance_session_id();
    let sh_id_post = sh_sess.session_id();
    assert!(sh_id_post > sh_id_main);
    for seq in 3..=4u64 {
        let t_wake = mono_ns();
        sh_sess.begin_release(seq, 20_000_000, t_wake, t_wake, 0, t_wake + 20_000_000);
        let t0 = crate::rt_core::probe::phase_start!();
        crate::rt_core::probe::mark!(shadow_capture, t0.saturating_sub(3_000), 4);
        set_release_class_for_safe_hold(ProbeEventClass::SafeHoldPostExit, true);
        crate::rt_core::probe::mark!(finish_release, &mut sh_sess, t_wake + 20_000_000, t_wake + 20_000_000, 20_000_000);
    }
    drop(sh_sess);
    disable();

    let snap = snapshot(true);
    assert_eq!(snap.records.len(), 10);
    for (idx, (_, expected_cls, expected_rep, items)) in cases.iter().enumerate() {
        let r = snap.records[idx];
        assert_eq!(r.event_class, *expected_cls);
        assert_eq!(r.repeated_hold, *expected_rep);
        assert_eq!(r.shadow_capture_calls, 2);
        assert_eq!(r.shadow_capture_items, (*items + 2) as u32);
        assert!(r.shadow_capture_ns >= 2_000, "expected >=2000 ns capture time, got {}", r.shadow_capture_ns);
    }
    assert_eq!(snap.records[6].event_class, ProbeEventClass::SafeHold);
    assert_eq!(snap.records[6].session_id, sh_id_main);
    assert_eq!(snap.records[6].shadow_capture_calls, 1);
    assert_eq!(snap.records[6].shadow_capture_items, 3);
    assert!(snap.records[6].t_next_wake_ns > 0, "main SAFE-HOLD seq 1->2 must link");
    assert_eq!(snap.records[7].event_class, ProbeEventClass::SafeHoldHold);
    assert!(snap.records[7].repeated_hold);
    assert_eq!(snap.records[7].t_next_wake_ns, 0, "main -> post_exit session boundary must NOT link");
    assert_eq!(snap.records[8].event_class, ProbeEventClass::SafeHoldPostExit);
    assert!(snap.records[8].repeated_hold);
    assert_eq!(snap.records[8].session_id, sh_id_post);
    assert_eq!(snap.records[8].shadow_capture_items, 4);
    assert!(snap.records[8].t_next_wake_ns > 0, "post_exit seq 3->4 must link");
    assert_eq!(snap.records[9].event_class, ProbeEventClass::SafeHoldPostExit);
}

#[test]
fn shadow_overflow_delta_conserves_counts_across_tap_commit() {
    use crate::torque::shadow_tap::ShadowProbeOverflowSnapshot;

    let before = ShadowProbeOverflowSnapshot {
        fifo_len: 10,
        tap_len: 64,
        tap_dropped: 0,
        staging_overflow_events: 0,
        staging_dropped_records: 0,
        driver_staging_dropped: 0,
        ring_overflow_events: 0,
        ring_dropped_records: 0,
        interval_unverifiable: false,
    };
    // Release 1 (E-stop latched, slot skipped): tap buffer overflows by 6.
    let mid = ShadowProbeOverflowSnapshot {
        fifo_len: 11,
        tap_len: 64,
        tap_dropped: 6,
        staging_overflow_events: 0,
        staging_dropped_records: 0,
        driver_staging_dropped: 0,
        ring_overflow_events: 0,
        ring_dropped_records: 0,
        interval_unverifiable: false,
    };
    let mut rec1 = ProbeRecord::default();
    apply_shadow_overflow_snapshot(&mut rec1, before, mid);
    assert_eq!(rec1.shadow_tap_dropped_total, 6);
    assert_eq!(rec1.shadow_loss_records_delta, 6);
    assert_eq!(rec1.shadow_loss_events_delta, 1);

    // Release 2 (slot runs and commits tap drops into staging_dropped_records): 0 new loss!
    let after_commit = ShadowProbeOverflowSnapshot {
        fifo_len: 0,
        tap_len: 0,
        tap_dropped: 0,
        staging_overflow_events: 1,
        staging_dropped_records: 6,
        driver_staging_dropped: 0,
        ring_overflow_events: 0,
        ring_dropped_records: 0,
        interval_unverifiable: true,
    };
    let mut rec2 = ProbeRecord::default();
    apply_shadow_overflow_snapshot(&mut rec2, mid, after_commit);
    assert_eq!(rec2.shadow_tap_dropped_total, 0);
    assert_eq!(rec2.shadow_staging_dropped_total, 6);
    assert_eq!(rec2.shadow_staging_overflow_events_total, 1);
    assert_eq!(rec2.shadow_loss_records_delta, 0, "commit moves tap drops to staging without double counting");
    assert_eq!(rec2.shadow_loss_events_delta, 0, "commit of already-counted tap drops must not double count event");
    assert!(rec2.shadow_interval_unverifiable);
}

#[test]
fn active_release_clear_guard_clears_tls_on_caught_panic() {
    let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    enable();
    reset_for_test();
    let mut sess = ProbeSession::enter_safe_hold();
    sess.begin_release(1, 20_000_000, 1_000, 1_000, 0, 20_001_000);
    assert!(is_release_active());
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _guard = ActiveReleaseClearGuard::new();
        panic!("simulated panic during SAFE-HOLD tick");
    }));
    assert!(res.is_err());
    assert!(!is_release_active(), "ActiveReleaseClearGuard must clear ACTIVE_ON on unwind");
    drop(sess);
    disable();
}
