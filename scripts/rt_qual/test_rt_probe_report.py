#!/usr/bin/env python3
"""Unit tests for scripts/rt_qual/rt_probe_report.py (qualification matrix, on-blocks, seq gaps, session_id)."""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rt_probe_report as rep  # noqa: E402


def _make_record(
    seq: int,
    event_class: str = "periodic",
    *,
    session_id: int = 1,
    period_ns: int = 20_000_000,
    wake_ns: int = 1_000_000_000,
    urgent_offset_ns: int = 0,
    tx_offset_ns: int = 0,
    slot_offset_ns: int = 5_000_000,
    end_offset_ns: int = 6_000_000,
    next_planned_offset_ns: int = 20_000_000,
    next_wake_offset_ns: int = 20_100_000,
    shadow_ran: bool = False,
    reducer_items: int = 0,
    reducer_ns: int = 0,
    reducer_max_item_ns: int = 0,
    tap_items: int = 0,
    tap_ns: int = 0,
    feetech_shutdown_proof: bool = False,
    tx_flags: int = 1,
    overrun_skipped: int = 0,
    next_wake_skipped: int = 0,
    repeated_hold: bool = False,
    skip_reason_bits: int = 0,
    slot_done_offset_ns: int | None = None,
    shadow_capture_ns: int = 0,
    shadow_capture_calls: int = 0,
    shadow_capture_items: int = 0,
    shadow_fifo_depth: int = 0,
    shadow_tap_depth: int = 0,
    shadow_tap_dropped_total: int = 0,
    shadow_staging_overflow_events_total: int = 0,
    shadow_staging_dropped_total: int = 0,
    shadow_driver_staging_dropped_total: int = 0,
    shadow_ring_overflow_events_total: int = 0,
    shadow_interval_unverifiable: bool = False,
    shadow_loss_records_delta: int = 0,
    shadow_loss_events_delta: int = 0,
) -> dict:
    eff_skip_bits = skip_reason_bits | (rep.SKIP_FEETECH_SHUTDOWN_PROOF if feetech_shutdown_proof else 0)
    eff_slot_done = slot_offset_ns if slot_done_offset_ns is None else slot_done_offset_ns
    return {
        "session_id": session_id,
        "release_seq": seq,
        "period_ns": period_ns,
        "event_class": event_class,
        "skip_reason_bits": eff_skip_bits,
        "tx_flags": tx_flags,
        "repeated_hold": repeated_hold,
        "feetech_shutdown_proof": feetech_shutdown_proof,
        "shadow_ran": shadow_ran,
        "t_scheduled_ns": wake_ns,
        "t_wake_ns": wake_ns,
        "t_urgent_accepted_ns": (wake_ns + urgent_offset_ns) if urgent_offset_ns else 0,
        "t_last_tx_done_ns": (wake_ns + tx_offset_ns) if tx_offset_ns else 0,
        "t_sub_wake_enter_ns": 0,
        "t_sub_wake_done_ns": 0,
        "t_driver_tail_enter_ns": 0,
        "t_driver_tail_done_ns": 0,
        "t_slot_enter_ns": wake_ns + slot_offset_ns,
        "t_slot_done_ns": wake_ns + eff_slot_done,
        "t_release_end_ns": wake_ns + end_offset_ns,
        "t_next_planned_ns": wake_ns + next_planned_offset_ns,
        "t_next_wake_ns": (wake_ns + next_wake_offset_ns) if next_wake_offset_ns else 0,
        "wake_skipped": 0,
        "overrun_skipped": overrun_skipped,
        "next_wake_skipped": next_wake_skipped,
        "shadow_queue_depth_before": reducer_items,
        "shadow_queue_depth_after": 0,
        "shadow_staging_drain_ns": 0,
        "shadow_staging_drain_items": 0,
        "shadow_tap_commit_ns": tap_ns,
        "shadow_tap_commit_items": tap_items,
        "shadow_latch_scan_ns": 0,
        "shadow_latch_scan_items": 0,
        "shadow_reducer_ns": reducer_ns,
        "shadow_reducer_cpu_ns": reducer_ns,
        "shadow_reducer_items": reducer_items,
        "shadow_reducer_max_item_ns": reducer_max_item_ns,
        "shadow_total_cpu_ns": reducer_ns,
        "shadow_capture_ns": shadow_capture_ns,
        "shadow_capture_calls": shadow_capture_calls,
        "shadow_capture_items": shadow_capture_items,
        "shadow_fifo_depth": shadow_fifo_depth,
        "shadow_tap_depth": shadow_tap_depth,
        "shadow_tap_dropped_total": shadow_tap_dropped_total,
        "shadow_staging_overflow_events_total": shadow_staging_overflow_events_total,
        "shadow_staging_dropped_total": shadow_staging_dropped_total,
        "shadow_driver_staging_dropped_total": shadow_driver_staging_dropped_total,
        "shadow_ring_overflow_events_total": shadow_ring_overflow_events_total,
        "shadow_interval_unverifiable": shadow_interval_unverifiable,
        "shadow_loss_records_delta": shadow_loss_records_delta,
        "shadow_loss_events_delta": shadow_loss_events_delta,
    }


def _write_jsonl(
    path: Path,
    recs: list[dict],
    *,
    drops: int = 0,
    store_evicted: int = 0,
    boundaries: list[dict] | None = None,
    session_id: int = 1,
) -> None:
    lines: list[str] = []
    if boundaries:
        for b in boundaries:
            lines.append(json.dumps({"type": "run_boundary", **b}))
    lines.append(
        json.dumps({
            "type": "meta",
            "enabled": True,
            "session_id": session_id,
            "ring_capacity": 8192,
            "drops": drops,
            "store_evicted": store_evicted,
            "total_drained": len(recs),
            "count": len(recs),
        })
    )
    lines.extend(json.dumps(r) for r in recs)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _build_qualified_load_recs(
    seq_start: int,
    n_stops: int,
    *,
    session_id: int = 1,
    stop_end_offset_ns: int = 8_000_000,
    include_extras: bool = False,
) -> list[dict]:
    recs: list[dict] = []
    seq = seq_start
    recs.append(
        _make_record(
            seq,
            "periodic",
            session_id=session_id,
            shadow_ran=True,
            reducer_items=4,
            reducer_ns=800_000,
            reducer_max_item_ns=250_000,
            tap_items=4,
            tap_ns=80_000,
        )
    )
    seq += 1
    for _ in range(n_stops):
        recs.append(
            _make_record(
                seq,
                "stop",
                session_id=session_id,
                urgent_offset_ns=200_000,
                tx_offset_ns=1_500_000,
                slot_offset_ns=stop_end_offset_ns - 500_000,
                end_offset_ns=stop_end_offset_ns,
            )
        )
        seq += 1
    if include_extras:
        recs.append(_make_record(seq, "stop_hold", session_id=session_id, repeated_hold=True, end_offset_ns=6_000_000))
        seq += 1
        recs.append(
            _make_record(
                seq,
                "stop",
                session_id=session_id,
                urgent_offset_ns=100_000,
                tx_offset_ns=500_000,
                end_offset_ns=19_500_000,
                feetech_shutdown_proof=True,
            )
        )
    return recs


def test_r2_counterexample_single_stop_arbitrary_tag_and_seq_gap_is_invalid() -> None:
    """Codex r2 counterexample: 1 stop, missing seqs, arbitrary load tag -> MUST be invalid with budget 0."""
    recs = [
        _make_record(1, "periodic", shadow_ran=True, reducer_items=4, reducer_ns=400_000, reducer_max_item_ns=100_000),
        # Seq 2..4 missing (seq gap!), only 1 stop, arbitrary load tag "foo_arbitrary"
        _make_record(5, "stop", urgent_offset_ns=100_000, tx_offset_ns=500_000, slot_offset_ns=5_500_000, end_offset_ns=6_000_000),
    ]
    meta = {"type": "meta", "enabled": True, "session_id": 1, "drops": 0, "store_evicted": 0}
    boundary = [
        {
            "run_id": "r2-counter",
            "load_tag": "foo_arbitrary",
            "session_id": 1,
            "block_id": 0,
            "probe_enabled": True,
            "expected_on_blocks": [0],
            "seq_start": 1,
            "seq_end": 5,
        }
    ]
    out = rep.analyze_runs([("in-memory", meta, boundary, recs)])
    assert out["valid"] is False, out
    assert out["seq_gap_count"] > 0
    assert out["candidate_budgets"]["stop"]["evaluated"] is False
    assert out["candidate_budgets"]["stop"]["budget_units"] == 0
    assert any("vision" in issue for issue in out["validity_issues"])
    assert any("vision+policy_shadow" in issue for issue in out["validity_issues"])
    assert any("sequence gaps" in issue for issue in out["validity_issues"])


def test_qualified_matrix_default_300_stops_and_budget_formula() -> None:
    with tempfile.TemporaryDirectory() as td:
        p1 = Path(td) / "vision.jsonl"
        p2 = Path(td) / "vision_shadow.jsonl"

        # Pre-run stale record (seq=0) must be excluded by block boundary [1..303].
        vis_recs = [
            _make_record(0, "stop", urgent_offset_ns=100_000, tx_offset_ns=500_000, end_offset_ns=25_000_000),
            *_build_qualified_load_recs(1, 300, session_id=1, stop_end_offset_ns=9_000_000, include_extras=True),
        ]
        # Interleaved run for vision+policy_shadow: two on-blocks (1 and 3) totaling 300 stops,
        # plus one exploratory stop_lease_loss (not required for qualification).
        sh_b1 = _build_qualified_load_recs(1000, 150, session_id=2, stop_end_offset_ns=10_000_000)
        sh_b3 = _build_qualified_load_recs(2000, 150, session_id=2, stop_end_offset_ns=10_000_000)
        sh_b3.append(
            _make_record(
                2151,
                "stop_lease_loss",
                session_id=2,
                urgent_offset_ns=100_000,
                tx_offset_ns=1_100_000,
                end_offset_ns=19_500_000,
                next_planned_offset_ns=19_000_000,
            )
        )

        _write_jsonl(
            p1,
            vis_recs,
            session_id=1,
            boundaries=[
                {
                    "run_id": "run-vis",
                    "load_tag": "vision",
                    "session_id": 1,
                    "block_id": 0,
                    "probe_enabled": True,
                    "expected_on_blocks": [0],
                    "seq_start": 1,
                    "seq_end": 303,
                }
            ],
        )
        _write_jsonl(
            p2,
            sh_b1 + sh_b3,
            session_id=2,
            boundaries=[
                {
                    "run_id": "run-sh",
                    "load_tag": "vision+policy_shadow",
                    "session_id": 2,
                    "block_id": 0,
                    "probe_enabled": False,
                    "expected_on_blocks": [1, 3],
                    "seq_start": 500,
                    "seq_end": 999,
                },
                {
                    "run_id": "run-sh",
                    "load_tag": "vision+policy_shadow",
                    "session_id": 2,
                    "block_id": 1,
                    "probe_enabled": True,
                    "expected_on_blocks": [1, 3],
                    "seq_start": 1000,
                    "seq_end": 1150,
                },
                {
                    "run_id": "run-sh",
                    "load_tag": "vision+policy_shadow",
                    "session_id": 2,
                    "block_id": 2,
                    "probe_enabled": False,
                    "expected_on_blocks": [1, 3],
                    "seq_start": 1151,
                    "seq_end": 1999,
                },
                {
                    "run_id": "run-sh",
                    "load_tag": "vision+policy_shadow",
                    "session_id": 2,
                    "block_id": 3,
                    "probe_enabled": True,
                    "expected_on_blocks": [1, 3],
                    "seq_start": 2000,
                    "seq_end": 2151,
                },
            ],
        )

        runs = [(str(p), *rep.load_jsonl(p)) for p in (p1, p2)]
        out = rep.analyze_runs(runs, probe_overhead_us=200.0)

        assert out["valid"] is True, out
        assert out["filtered_out_of_boundary"] == 1
        assert out["excluded_feetech_shutdown_proof"] == 1
        assert out["seq_gap_count"] == 0
        assert out["stops_by_load"] == {"vision": 300, "vision+policy_shadow": 300}
        assert out["classes"]["stop"]["count"] == 600
        assert out["classes"]["stop_hold"]["count"] == 1

        stop_b = out["candidate_budgets"]["stop"]
        assert stop_b["evaluated"] is True
        assert stop_b["min_d_minus_end_us"] == 10000.0
        assert stop_b["tail_spread_us"] == 1000.0
        assert stop_b["effective_reserve_us"] == 6000.0
        assert stop_b["budget_us"] == 4000.0
        assert stop_b["max_atomic_unit_us"] == 250.0
        assert stop_b["budget_units"] == 16

        # Exploratory stop_lease_loss still computed when present, floored at 0
        assert out["candidate_budgets"]["stop_lease_loss"]["budget_units"] == 0


def test_qualification_gate_zeros_budget_on_every_invalid_condition() -> None:
    vis_recs = _build_qualified_load_recs(1, 2, session_id=1)
    sh_recs = _build_qualified_load_recs(10, 2, session_id=1)
    vis_b = [
        {
            "run_id": "r1",
            "load_tag": "vision",
            "session_id": 1,
            "block_id": 0,
            "probe_enabled": True,
            "expected_on_blocks": [0],
            "seq_start": 1,
            "seq_end": 3,
        }
    ]
    sh_b = [
        {
            "run_id": "r2",
            "load_tag": "vision+policy_shadow",
            "session_id": 1,
            "block_id": 0,
            "probe_enabled": True,
            "expected_on_blocks": [0],
            "seq_start": 10,
            "seq_end": 12,
        }
    ]
    meta_ok = {"type": "meta", "enabled": True, "session_id": 1, "drops": 0, "store_evicted": 0}

    # Baseline with min_stops=2 passes
    ok_out = rep.analyze_runs([("v", meta_ok, vis_b, vis_recs), ("s", meta_ok, sh_b, sh_recs)], min_stops=2)
    assert ok_out["valid"] is True, ok_out
    assert ok_out["candidate_budgets"]["stop"]["budget_units"] > 0

    invalid_cases: list[tuple[str, list]] = [
        # 1. Missing required load tag (only vision present, no vision+policy_shadow)
        ("missing_required_load", [("v", meta_ok, vis_b, vis_recs)]),
        # 2. Insufficient counted stops (< min_stops=2)
        ("insufficient_stops", [("v", meta_ok, vis_b, vis_recs), ("s", meta_ok, sh_b, sh_recs)]),
        # 3. Missing expected on-block (declared [0, 2], only block 0 present)
        (
            "missing_on_block",
            [
                ("v", meta_ok, [{**vis_b[0], "expected_on_blocks": [0, 2]}], vis_recs),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 4. Sequence gap inside on-block
        (
            "seq_gap",
            [
                ("v", meta_ok, vis_b, [vis_recs[0], vis_recs[2]]),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 5. Cross-session records inside a single on-block (executor restart mid-block)
        (
            "cross_session",
            [
                (
                    "v",
                    meta_ok,
                    [{**vis_b[0], "session_id": None}],
                    [vis_recs[0], {**vis_recs[1], "session_id": 2}, {**vis_recs[2], "session_id": 2}],
                ),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 6. Non-zero store eviction
        (
            "evicted",
            [
                ("v", {**meta_ok, "store_evicted": 1}, vis_b, vis_recs),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 7. Overrun skip
        (
            "skip",
            [
                ("v", meta_ok, vis_b, [vis_recs[0], {**vis_recs[1], "overrun_skipped": 1}, vis_recs[2]]),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 8. Unlinked event (t_next_wake_ns == 0)
        (
            "unlinked",
            [
                ("v", meta_ok, vis_b, [vis_recs[0], {**vis_recs[1], "t_next_wake_ns": 0}, vis_recs[2]]),
                ("s", meta_ok, sh_b, sh_recs),
            ],
        ),
        # 9. Missing measured max atomic unit (no fallback to batch mean)
        (
            "no_max_atomic",
            [
                ("v", meta_ok, vis_b, [{**vis_recs[0], "shadow_reducer_max_item_ns": 0}, vis_recs[1], vis_recs[2]]),
                ("s", meta_ok, sh_b, [{**sh_recs[0], "shadow_reducer_max_item_ns": 0}, sh_recs[1], sh_recs[2]]),
            ],
        ),
    ]

    for name, runs in invalid_cases:
        min_s = 3 if name == "insufficient_stops" else 2
        out = rep.analyze_runs(runs, min_stops=min_s)
        assert out["valid"] is False, f"{name}: expected valid=False, got {out}"
        assert out["candidate_budgets"]["stop"]["evaluated"] is False, f"{name}: expected evaluated=False"
        assert out["candidate_budgets"]["stop"]["budget_units"] == 0, f"{name}: expected 0 units"
        if name == "no_max_atomic":
            assert out["candidate_budgets"]["stop"]["max_atomic_unit_us"] is None


def test_shadow_capture_steady_hold_throughput_and_estop_overflow_baseline() -> None:
    """PR4a-2 step 1: per-class shadow_capture, steady-hold slack/throughput, and E-stop overflow baseline."""
    recs = [
        _make_record(
            1,
            "periodic",
            shadow_ran=True,
            slot_offset_ns=4_000_000,
            slot_done_offset_ns=4_500_000,
            end_offset_ns=5_000_000,
            reducer_items=10,
            reducer_ns=400_000,
            reducer_max_item_ns=80_000,
            shadow_capture_ns=15_000,
            shadow_capture_calls=2,
            shadow_capture_items=6,
        ),
        _make_record(
            2,
            "stop",
            urgent_offset_ns=100_000,
            tx_offset_ns=1_000_000,
            slot_offset_ns=5_000_000,
            end_offset_ns=6_000_000,
            shadow_capture_ns=22_000,
            shadow_capture_calls=3,
            shadow_capture_items=7,
        ),
        _make_record(
            3,
            "stop_lease_loss",
            urgent_offset_ns=100_000,
            tx_offset_ns=1_200_000,
            slot_offset_ns=5_200_000,
            end_offset_ns=6_200_000,
            shadow_capture_ns=30_000,
            shadow_capture_calls=3,
            shadow_capture_items=8,
        ),
        _make_record(
            4,
            "estop",
            urgent_offset_ns=100_000,
            tx_offset_ns=1_100_000,
            slot_offset_ns=5_100_000,
            end_offset_ns=6_100_000,
            skip_reason_bits=rep.SKIP_ESTOP_LATCHED,
            shadow_capture_ns=28_000,
            shadow_capture_calls=2,
            shadow_capture_items=6,
            shadow_fifo_depth=12,
            shadow_tap_depth=64,
        ),
        _make_record(
            5,
            "estop_hold",
            repeated_hold=True,
            skip_reason_bits=rep.SKIP_ESTOP_LATCHED,
            slot_offset_ns=3_000_000,
            end_offset_ns=3_500_000,
            shadow_capture_ns=18_000,
            shadow_capture_calls=2,
            shadow_capture_items=6,
            shadow_fifo_depth=13,
            shadow_tap_depth=64,
            shadow_tap_dropped_total=6,
            shadow_loss_records_delta=6,
            shadow_loss_events_delta=1,
        ),
        _make_record(
            6,
            "estop_hold",
            repeated_hold=True,
            skip_reason_bits=rep.SKIP_ESTOP_LATCHED,
            slot_offset_ns=3_000_000,
            end_offset_ns=3_600_000,
            shadow_capture_ns=24_000,
            shadow_capture_calls=2,
            shadow_capture_items=6,
            shadow_fifo_depth=1024,
            shadow_tap_depth=64,
            shadow_tap_dropped_total=12,
            shadow_staging_overflow_events_total=1,
            shadow_staging_dropped_total=1,
            shadow_interval_unverifiable=True,
            shadow_loss_records_delta=7,
            shadow_loss_events_delta=2,
        ),
        _make_record(
            7,
            "safe_hold",
            slot_offset_ns=4_000_000,
            slot_done_offset_ns=4_400_000,
            end_offset_ns=5_000_000,
            shadow_ran=True,
            reducer_items=8,
            reducer_ns=320_000,
            reducer_max_item_ns=70_000,
            shadow_capture_ns=40_000,
            shadow_capture_calls=4,
            shadow_capture_items=8,
        ),
        _make_record(
            8,
            "safe_hold_hold",
            repeated_hold=True,
            slot_offset_ns=4_000_000,
            slot_done_offset_ns=4_500_000,
            end_offset_ns=5_500_000,
            shadow_ran=True,
            reducer_items=12,
            reducer_ns=420_000,
            reducer_max_item_ns=60_000,
            shadow_capture_ns=12_000,
            shadow_capture_calls=3,
            shadow_capture_items=5,
        ),
        _make_record(
            9,
            "safe_hold_post_exit",
            repeated_hold=True,
            slot_offset_ns=4_000_000,
            slot_done_offset_ns=4_250_000,
            end_offset_ns=5_250_000,
            shadow_ran=True,
            reducer_items=10,
            reducer_ns=200_000,
            reducer_max_item_ns=50_000,
            shadow_capture_ns=10_000,
            shadow_capture_calls=3,
            shadow_capture_items=4,
        ),
    ]
    meta = {"type": "meta", "enabled": True, "session_id": 1, "drops": 0, "store_evicted": 0}
    boundary = [
        {
            "run_id": "step1-dry",
            "load_tag": "vision",
            "session_id": 1,
            "block_id": 0,
            "probe_enabled": True,
            "expected_on_blocks": [0],
            "seq_start": 1,
            "seq_end": 9,
        }
    ]
    out = rep.analyze_runs(
        [("dry-run.jsonl", meta, boundary, recs)],
        required_loads=("vision",),
        min_stops=1,
    )
    assert out["valid"] is True, out

    # Per-class shadow_capture summaries
    assert out["classes"]["periodic"]["shadow_capture_us"]["p50"] == 15.0
    assert out["classes"]["stop"]["shadow_capture_us"]["max"] == 22.0
    assert out["classes"]["stop_lease_loss"]["shadow_capture_us"]["max"] == 30.0
    assert out["classes"]["estop"]["shadow_capture_us"]["max"] == 28.0
    assert out["classes"]["estop_hold"]["shadow_capture_us"] == {
        "count": 2,
        "p50": 18.0,
        "p95": 24.0,
        "p99": 24.0,
        "max": 24.0,
    }
    assert out["classes"]["safe_hold"]["shadow_capture_us"]["max"] == 40.0
    assert out["classes"]["safe_hold_hold"]["shadow_capture_us"]["max"] == 12.0
    assert out["classes"]["safe_hold_post_exit"]["shadow_capture_us"]["max"] == 10.0

    # Steady-hold slack & shadow-work throughput
    sh_main = out["steady_hold"]["safe_hold_hold"]
    assert sh_main["count"] == 1
    assert sh_main["slack_us"]["min"] == 14500.0
    assert sh_main["shadow_throughput"]["shadow_ran_count"] == 1
    assert sh_main["shadow_throughput"]["reducer_items_total"] == 12
    assert sh_main["shadow_throughput"]["slot_wall_us"]["p50"] == 500.0
    assert sh_main["shadow_throughput"]["aggregate_items_per_ms"] == 24.0

    sh_post = out["steady_hold"]["safe_hold_post_exit"]
    assert sh_post["count"] == 1
    assert sh_post["slack_us"]["min"] == 14750.0
    assert sh_post["shadow_throughput"]["aggregate_items_per_ms"] == 40.0

    # E-stop latched overflow baseline (includes seq 4 estop with SKIP_ESTOP_LATCHED + seq 5..6 estop_hold)
    eb = out["estop_latched_overflow_baseline"]
    assert eb["estop_latched_releases"] == 3
    assert eb["releases_with_loss"] == 2
    assert eb["loss_records_delta_total"] == 13
    assert eb["loss_events_delta_total"] == 3
    assert eb["max_fifo_depth"] == 1024
    assert eb["max_tap_depth"] == 64
    assert eb["max_tap_dropped_total"] == 12
    assert eb["max_staging_dropped_total"] == 1
    assert eb["interval_unverifiable_observed"] is True
    assert eb["evidence_lost_while_estop_latched"] is True

    text = rep.format_text(out)
    assert "Shadow Capture Cost per Event Class (us):" in text
    assert "Steady-Hold Slack & Shadow Throughput:" in text
    assert "E-stop Latched Overflow Baseline (1.6.6):" in text
    assert "safe_hold_post_exit" in text


def run_all() -> None:
    test_r2_counterexample_single_stop_arbitrary_tag_and_seq_gap_is_invalid()
    test_qualified_matrix_default_300_stops_and_budget_formula()
    test_qualification_gate_zeros_budget_on_every_invalid_condition()
    test_shadow_capture_steady_hold_throughput_and_estop_overflow_baseline()
    print("rt_probe_report.py unit tests PASSED (4/4)")


if __name__ == "__main__":
    run_all()
