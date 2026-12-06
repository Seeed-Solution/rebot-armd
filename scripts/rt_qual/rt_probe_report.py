#!/usr/bin/env python3
"""Analyzer for PR4a-2 RT probe JSONL dumps (`GET /api/v1/diagnostics/rt-probe`).

Computes codex item-1/item-3 quantities per event class:
  - urgent -> TX latency: p50 / p95 / p99 / max (us)
  - TX -> release end latency: p50 / p95 / p99 / max (us)
  - slot enter -> release end necessary tail: p50 / p95 / p99 / max (us)
  - signed slack (t_next_planned - t_release_end): min / p1 / p5 / p50 (us) and non-positive share
  - bounded slack D - end where D = min(t_next_planned, t_wake + 20 ms): min / p1 / p5 / p50
  - shadow phase costs and cost per item (p50 / p95 / p99 / max us) on normal releases
  - SPSC ring drops + non-RT store evictions within run/block boundaries
  - qualification-gated candidate shadow budget per stop-class event:
        D = min(t_next_planned, t_wake + 20 ms)
        reserve = max(min(6 ms, period / 2), probe_overhead + run_to_run_tail_spread)
        budget_ns = max(0, min_observed(D - end) - reserve)
        budget_units = floor(budget_ns / max_observed_atomic_shadow_unit_ns)
    excluding Feetech shutdown-proof releases.

Positive budget units are emitted ONLY when qualification passes (`valid == True`):
  - zero drops and zero non-RT store evictions in the analysed window
  - zero releases >= 20 ms and zero overrun/wake skips in the analysed window
  - run_boundary headers present for every run with valid `run_id`, `load_tag`, `seq_start..seq_end`
  - every expected on-block present with contiguous sequence coverage (no seq gaps, single session_id)
  - every required load tag in the matrix (`vision`, `vision+policy_shadow` by default) reaches
    `--min-stops` (default 300) counted `stop` events (`stop_lease_loss` exploratory, not required)
  - every non-excluded stop-class event has complete begin -> finish timestamp linkage
  - measured per-item atomic max (`shadow_reducer_max_item_ns > 0`) present (never batch mean)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

SKIP_ESTOP_LATCHED = 1 << 8
SKIP_FEETECH_SHUTDOWN_PROOF = 1 << 12
TX_MISSING = 1 << 1
TX_REFUSED = 1 << 2

TWENTY_MS_NS = 20_000_000
SIX_MS_NS = 6_000_000
DEFAULT_REQUIRED_LOADS = ("vision", "vision+policy_shadow")
DEFAULT_MIN_STOPS = 300
STOP_CLASSES = ("stop", "stop_lease_loss", "estop", "urgent", "safe_hold")
URGENT_ACCEPT_REQUIRED_CLASSES = frozenset(("stop", "stop_lease_loss", "estop"))
HOLD_CLASSES = ("stop_hold", "stop_lease_loss_hold", "estop_hold", "safe_hold_hold", "safe_hold_post_exit")
STEADY_HOLD_CLASSES = ("estop_hold", "safe_hold_hold", "safe_hold_post_exit")
ALL_CLASSES = ("periodic",) + STOP_CLASSES + HOLD_CLASSES


def percentile(values: list[float], p: float) -> float | None:
    """Nearest-rank percentile over `values` (p in [0, 100])."""
    if not values:
        return None
    s = sorted(values)
    if p <= 0.0:
        return s[0]
    if p >= 100.0:
        return s[-1]
    idx = max(1, math.ceil(len(s) * p / 100.0)) - 1
    return s[min(idx, len(s) - 1)]


def latency_summary(values_us: list[float]) -> dict[str, Any]:
    if not values_us:
        return {"count": 0, "p50": None, "p95": None, "p99": None, "max": None}
    return {
        "count": len(values_us),
        "p50": round(percentile(values_us, 50.0), 3),  # type: ignore[arg-type]
        "p95": round(percentile(values_us, 95.0), 3),  # type: ignore[arg-type]
        "p99": round(percentile(values_us, 99.0), 3),  # type: ignore[arg-type]
        "max": round(max(values_us), 3),
    }


def slack_summary(values_us: list[float]) -> dict[str, Any]:
    if not values_us:
        return {
            "count": 0,
            "min": None,
            "p1": None,
            "p5": None,
            "p50": None,
            "non_positive_count": 0,
            "non_positive_share": None,
        }
    non_pos = sum(1 for v in values_us if v <= 0.0)
    return {
        "count": len(values_us),
        "min": round(min(values_us), 3),
        "p1": round(percentile(values_us, 1.0), 3),  # type: ignore[arg-type]
        "p5": round(percentile(values_us, 5.0), 3),  # type: ignore[arg-type]
        "p50": round(percentile(values_us, 50.0), 3),  # type: ignore[arg-type]
        "non_positive_count": non_pos,
        "non_positive_share": round(non_pos / len(values_us), 6),
    }


def is_feetech_shutdown_proof(rec: dict[str, Any]) -> bool:
    if rec.get("feetech_shutdown_proof"):
        return True
    bits = int(rec.get("skip_reason_bits") or 0)
    return (bits & SKIP_FEETECH_SHUTDOWN_PROOF) != 0


def is_event_linked(ev_class: str, rec: dict[str, Any]) -> bool:
    """Verify complete begin -> finish timestamp linkage for a stop-class event."""
    t_wake = int(rec.get("t_wake_ns") or 0)
    t_slot = int(rec.get("t_slot_enter_ns") or 0)
    t_end = int(rec.get("t_release_end_ns") or 0)
    t_next = int(rec.get("t_next_planned_ns") or 0)
    t_nwake = int(rec.get("t_next_wake_ns") or 0)
    if not (t_wake > 0 and t_slot > 0 and t_end >= t_slot and t_next > 0 and t_nwake > 0):
        return False
    if ev_class in URGENT_ACCEPT_REQUIRED_CLASSES:
        t_urg = int(rec.get("t_urgent_accepted_ns") or 0)
        if not (0 < t_urg <= t_end):
            return False
    return True


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def load_jsonl(path: Path) -> tuple[dict[str, Any], list[dict[str, Any]], list[dict[str, Any]]]:
    """Load `meta`, all `run_boundary` headers, and `ProbeRecord` rows from a JSONL file."""
    meta: dict[str, Any] = {}
    boundaries: list[dict[str, Any]] = []
    records: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fp:
        for line_no, raw in enumerate(fp, 1):
            line = raw.strip()
            if not line:
                continue
            obj = json.loads(line)
            kind = obj.get("type")
            if kind == "meta":
                meta = obj
            elif kind == "run_boundary":
                boundaries.append(obj)
            else:
                if "release_seq" not in obj:
                    raise ValueError(f"{path}:{line_no}: expected ProbeRecord with release_seq")
                records.append(obj)
    return meta, boundaries, records


def _parse_run_boundaries(
    label: str,
    raw_boundaries: list[dict[str, Any]] | dict[str, Any] | None,
    validity_issues: list[str],
    run_id_filter: str | None = None,
) -> tuple[str | None, str | None, list[dict[str, Any]], int, int]:
    """Validate per-block run_boundary records for one run.

    Returns `(run_id, load_tag, on_blocks, drops_start_min, evicted_start_min)` where each
    entry in `on_blocks` is `{block_id, seq_start, seq_end, session_id, drops_start, drops_end,
    store_evicted_start, store_evicted_end}`.
    """
    if raw_boundaries is None:
        blist: list[dict[str, Any]] = []
    elif isinstance(raw_boundaries, dict):
        blist = [raw_boundaries]
    else:
        blist = [b for b in raw_boundaries if isinstance(b, dict)]

    if not blist:
        validity_issues.append(f"{label}: missing run_boundary header")
        return None, None, [], 0, 0

    run_ids_seen: set[str] = set()
    load_tags_seen: set[str] = set()
    expected_on_sets: list[set[int]] = []
    on_blocks_by_id: dict[int, dict[str, Any]] = {}
    drops_starts: list[int] = []
    evicted_starts: list[int] = []

    for idx, b in enumerate(blist):
        rid = b.get("run_id")
        if not isinstance(rid, str) or not rid.strip():
            validity_issues.append(f"{label}: run_boundary[{idx}] missing non-empty run_id")
        else:
            run_ids_seen.add(rid.strip())

        lt = b.get("load_tag")
        if not isinstance(lt, str) or not lt.strip():
            validity_issues.append(f"{label}: run_boundary[{idx}] missing non-empty load_tag")
        else:
            load_tags_seen.add(lt.strip())

        if "expected_on_blocks" in b and b["expected_on_blocks"] is not None:
            raw_exp = b["expected_on_blocks"]
            if not isinstance(raw_exp, list) or not all(_is_int(x) for x in raw_exp):
                validity_issues.append(f"{label}: run_boundary[{idx}] has invalid expected_on_blocks")
            else:
                expected_on_sets.append(set(int(x) for x in raw_exp))

        drops_starts.append(int(b.get("drops_start") or 0))
        evicted_starts.append(int(b.get("store_evicted_start") or 0))

        probe_on = b.get("probe_enabled", True)
        if not isinstance(probe_on, bool):
            validity_issues.append(f"{label}: run_boundary[{idx}] has non-bool probe_enabled")
            continue
        if not probe_on:
            continue

        bid = b.get("block_id", idx)
        if not _is_int(bid) or int(bid) < 0:
            validity_issues.append(f"{label}: run_boundary[{idx}] has invalid block_id")
            continue
        bid_int = int(bid)
        if bid_int in on_blocks_by_id:
            validity_issues.append(f"{label}: duplicate on-block run_boundary for block_id={bid_int}")
            continue

        seq_start = b.get("seq_start")
        seq_end = b.get("seq_end")
        if not (_is_int(seq_start) and _is_int(seq_end) and int(seq_start) >= 0 and int(seq_end) >= int(seq_start)):
            validity_issues.append(f"{label}: on-block {bid_int} missing valid seq_start..seq_end")
            continue

        sess_raw = b.get("session_id")
        session_id = int(sess_raw) if _is_int(sess_raw) and int(sess_raw) > 0 else None
        on_blocks_by_id[bid_int] = {
            "block_id": bid_int,
            "seq_start": int(seq_start),
            "seq_end": int(seq_end),
            "session_id": session_id,
            "drops_start": int(b.get("drops_start") or 0),
            "drops_end": int(b["drops_end"]) if _is_int(b.get("drops_end")) else None,
            "store_evicted_start": int(b.get("store_evicted_start") or 0),
            "store_evicted_end": int(b["store_evicted_end"]) if _is_int(b.get("store_evicted_end")) else None,
        }

    run_id: str | None = None
    if len(run_ids_seen) == 1:
        run_id = next(iter(run_ids_seen))
        if run_id_filter is not None and run_id != run_id_filter:
            validity_issues.append(f"{label}: run_id {run_id!r} != expected {run_id_filter!r}")
    elif len(run_ids_seen) > 1:
        validity_issues.append(f"{label}: conflicting run_id values across run_boundary records: {sorted(run_ids_seen)}")

    load_tag: str | None = None
    if len(load_tags_seen) == 1:
        load_tag = next(iter(load_tags_seen))
    elif len(load_tags_seen) > 1:
        validity_issues.append(f"{label}: conflicting load_tag values across run_boundary records: {sorted(load_tags_seen)}")

    if expected_on_sets:
        first_exp = expected_on_sets[0]
        if any(s != first_exp for s in expected_on_sets[1:]):
            validity_issues.append(f"{label}: conflicting expected_on_blocks declarations across boundaries")
        if not first_exp:
            validity_issues.append(f"{label}: expected_on_blocks is empty")
        missing_blocks = sorted(first_exp - set(on_blocks_by_id.keys()))
        if missing_blocks:
            validity_issues.append(f"{label}: missing expected on-block(s): {missing_blocks}")
    elif not on_blocks_by_id:
        validity_issues.append(f"{label}: no probe-on block boundary present")

    on_blocks = [on_blocks_by_id[k] for k in sorted(on_blocks_by_id)]
    return (
        run_id,
        load_tag,
        on_blocks,
        min(drops_starts) if drops_starts else 0,
        min(evicted_starts) if evicted_starts else 0,
    )


def analyze_runs(
    runs: list[tuple[str, dict[str, Any], list[dict[str, Any]] | dict[str, Any] | None, list[dict[str, Any]]]],
    probe_overhead_us: float = 0.0,
    tail_spread_us_override: float | None = None,
    run_id_filter: str | None = None,
    required_loads: tuple[str, ...] | list[str] = DEFAULT_REQUIRED_LOADS,
    min_stops: int = DEFAULT_MIN_STOPS,
) -> dict[str, Any]:
    validity_issues: list[str] = []
    total_drops = 0
    total_store_evicted = 0
    total_records = 0
    filtered_out_of_boundary = 0
    excluded_feetech_proof = 0
    releases_ge_20ms = 0
    overrun_skips_total = 0
    next_wake_skips_total = 0
    unlinked_events = 0
    seq_gap_count = 0
    cross_session_blocks = 0

    run_ids: list[str] = []
    load_tags: list[str] = []
    stops_by_load: dict[str, int] = defaultdict(int)

    by_class: dict[str, list[dict[str, Any]]] = defaultdict(list)
    estop_latched_recs: list[dict[str, Any]] = []
    per_run_d_slack_min_ns: dict[str, list[int]] = defaultdict(list)

    # Shadow cost accumulators across normal releases
    shadow_runs = 0
    staging_total_us: list[float] = []
    staging_per_item_us: list[float] = []
    tap_total_us: list[float] = []
    tap_per_item_us: list[float] = []
    latch_total_us: list[float] = []
    latch_per_item_us: list[float] = []
    reducer_total_us: list[float] = []
    reducer_cpu_us: list[float] = []
    reducer_per_item_us: list[float] = []
    reducer_max_item_ns_values: list[int] = []
    shadow_combined_per_item_us: list[float] = []

    periods_ns: list[int] = []

    for label, meta, raw_boundaries, records in runs:
        run_id, load_tag, on_blocks, drops_start_min, evicted_start_min = _parse_run_boundaries(
            label, raw_boundaries, validity_issues, run_id_filter=run_id_filter
        )
        if run_id is not None:
            run_ids.append(run_id)
        if load_tag is not None:
            load_tags.append(load_tag)

        # Compute drops/evictions over the run/blocks
        if on_blocks and all(b["drops_end"] is not None for b in on_blocks):
            run_drops = sum(max(0, b["drops_end"] - b["drops_start"]) for b in on_blocks)
        else:
            run_drops = max(0, int(meta.get("drops") or 0) - drops_start_min)
        if on_blocks and all(b["store_evicted_end"] is not None for b in on_blocks):
            run_evicted = sum(max(0, b["store_evicted_end"] - b["store_evicted_start"]) for b in on_blocks)
        else:
            run_evicted = max(0, int(meta.get("store_evicted") or 0) - evicted_start_min)
        total_drops += run_drops
        total_store_evicted += run_evicted

        # Partition records into on-blocks; exclude anything outside declared on-block windows
        matched_indices: set[int] = set()
        selected_records: list[dict[str, Any]] = []

        if on_blocks:
            for blk in on_blocks:
                bid = blk["block_id"]
                s0 = blk["seq_start"]
                s1 = blk["seq_end"]
                req_sess = blk["session_id"]
                blk_recs: list[dict[str, Any]] = []
                for idx, rec in enumerate(records):
                    seq = int(rec.get("release_seq") or 0)
                    if not (s0 <= seq <= s1):
                        continue
                    rec_sess = int(rec.get("session_id") or 0)
                    if req_sess is not None and rec_sess != req_sess:
                        continue
                    blk_recs.append(rec)
                    matched_indices.add(idx)

                if not blk_recs:
                    validity_issues.append(f"{label}: on-block {bid} has 0 records in seq [{s0}..{s1}]")
                    continue

                sessions_in_block = {int(r.get("session_id") or 0) for r in blk_recs}
                if len(sessions_in_block) > 1:
                    cross_session_blocks += 1
                    validity_issues.append(
                        f"{label}: on-block {bid} spans multiple session_ids {sorted(sessions_in_block)}"
                    )

                # Verify contiguous sequence coverage [s0..s1] with zero gaps and zero duplicates
                seqs = [int(r.get("release_seq") or 0) for r in blk_recs]
                expected_len = s1 - s0 + 1
                unique_seqs = sorted(set(seqs))
                if len(seqs) != len(unique_seqs):
                    seq_gap_count += 1
                    validity_issues.append(f"{label}: on-block {bid} has duplicate release_seq entries")
                elif len(unique_seqs) != expected_len or unique_seqs[0] != s0 or unique_seqs[-1] != s1:
                    missing = expected_len - len(unique_seqs)
                    seq_gap_count += max(1, missing)
                    validity_issues.append(
                        f"{label}: on-block {bid} has sequence gaps in [{s0}..{s1}] "
                        f"(expected {expected_len}, observed {len(unique_seqs)})"
                    )

                selected_records.extend(blk_recs)
            filtered_out_of_boundary += len(records) - len(matched_indices)
        else:
            # No valid on-block boundary: still scan records for diagnostics, run already invalid
            selected_records = list(records)

        run_class_d_min: dict[str, int] = {}

        for rec in selected_records:
            total_records += 1
            period_ns = int(rec.get("period_ns") or 0)
            if period_ns > 0:
                periods_ns.append(period_ns)
            t_wake = int(rec.get("t_wake_ns") or 0)
            t_end = int(rec.get("t_release_end_ns") or 0)
            t_next = int(rec.get("t_next_planned_ns") or 0)
            if t_end > 0 and t_wake > 0 and (t_end - t_wake) >= TWENTY_MS_NS:
                releases_ge_20ms += 1
            overrun_skips_total += int(rec.get("overrun_skipped") or 0)
            next_wake_skips_total += int(rec.get("next_wake_skipped") or 0)

            if is_feetech_shutdown_proof(rec):
                excluded_feetech_proof += 1
                continue

            ev_class = str(rec.get("event_class") or "periodic")
            by_class[ev_class].append(rec)
            skip_bits = int(rec.get("skip_reason_bits") or 0)
            if ev_class == "estop_hold" or (skip_bits & SKIP_ESTOP_LATCHED) != 0:
                estop_latched_recs.append(rec)
            if ev_class == "stop" and load_tag is not None:
                stops_by_load[load_tag] += 1

            if ev_class in STOP_CLASSES and not is_event_linked(ev_class, rec):
                unlinked_events += 1

            if t_end > 0 and t_next > 0 and t_wake > 0:
                d_ns = min(t_next, t_wake + TWENTY_MS_NS)
                d_slack_ns = d_ns - t_end
                prev_min = run_class_d_min.get(ev_class)
                if prev_min is None or d_slack_ns < prev_min:
                    run_class_d_min[ev_class] = d_slack_ns

            if rec.get("shadow_ran"):
                shadow_runs += 1
                st_ns = int(rec.get("shadow_staging_drain_ns") or 0)
                st_n = int(rec.get("shadow_staging_drain_items") or 0)
                if st_ns > 0 or st_n > 0:
                    staging_total_us.append(st_ns / 1000.0)
                    if st_n > 0:
                        staging_per_item_us.append((st_ns / st_n) / 1000.0)

                tp_ns = int(rec.get("shadow_tap_commit_ns") or 0)
                tp_n = int(rec.get("shadow_tap_commit_items") or 0)
                if tp_ns > 0 or tp_n > 0:
                    tap_total_us.append(tp_ns / 1000.0)
                    if tp_n > 0:
                        tap_per_item_us.append((tp_ns / tp_n) / 1000.0)

                la_ns = int(rec.get("shadow_latch_scan_ns") or 0)
                la_n = int(rec.get("shadow_latch_scan_items") or 0)
                if la_ns > 0 or la_n > 0:
                    latch_total_us.append(la_ns / 1000.0)
                    if la_n > 0:
                        latch_per_item_us.append((la_ns / la_n) / 1000.0)

                rd_ns = int(rec.get("shadow_reducer_ns") or 0)
                rd_cpu = int(rec.get("shadow_reducer_cpu_ns") or 0)
                rd_n = int(rec.get("shadow_reducer_items") or 0)
                rd_max = int(rec.get("shadow_reducer_max_item_ns") or 0)
                if rd_n > 0:
                    reducer_total_us.append(rd_ns / 1000.0)
                    reducer_cpu_us.append(rd_cpu / 1000.0)
                    reducer_per_item_us.append((rd_ns / rd_n) / 1000.0)
                    combined_ns = tp_ns + la_ns + rd_ns
                    shadow_combined_per_item_us.append((combined_ns / rd_n) / 1000.0)
                if rd_max > 0:
                    reducer_max_item_ns_values.append(rd_max)

        for ev_class, d_min in run_class_d_min.items():
            per_run_d_slack_min_ns[ev_class].append(d_min)

    if total_drops > 0:
        validity_issues.append(f"probe ring dropped {total_drops} record(s) in window")
    if total_store_evicted > 0:
        validity_issues.append(f"non-RT store evicted {total_store_evicted} record(s) in window")
    if releases_ge_20ms > 0:
        validity_issues.append(f"{releases_ge_20ms} release(s) reached >= 20 ms")
    if overrun_skips_total > 0 or next_wake_skips_total > 0:
        validity_issues.append(
            f"skipped releases observed (overrun={overrun_skips_total}, next_wake={next_wake_skips_total})"
        )
    if unlinked_events > 0:
        validity_issues.append(f"{unlinked_events} stop-class event(s) missing begin->finish linkage")

    # Required load-matrix qualification gate (stop_lease_loss is exploratory, not required).
    req_load_list = [t.strip() for t in required_loads if isinstance(t, str) and t.strip()]
    for req_tag in req_load_list:
        got = stops_by_load.get(req_tag, 0)
        if got < min_stops:
            validity_issues.append(
                f"required load {req_tag!r} has {got} counted stop(s) (< --min-stops {min_stops})"
            )

    # Measured per-item atomic max ONLY (never fall back to batch mean).
    if reducer_max_item_ns_values:
        max_atomic_unit_ns = max(reducer_max_item_ns_values)
        max_atomic_unit_us: float | None = round(max_atomic_unit_ns / 1000.0, 3)
    else:
        max_atomic_unit_ns = 0
        max_atomic_unit_us = None
        validity_issues.append("no measured per-item max shadow cost (shadow_reducer_max_item_ns)")

    valid = len(validity_issues) == 0

    nominal_period_ns = int(percentile([float(p) for p in periods_ns], 50.0) or TWENTY_MS_NS)
    base_reserve_ns = min(SIX_MS_NS, nominal_period_ns // 2)
    probe_overhead_ns = int(round(max(0.0, probe_overhead_us) * 1000.0))

    class_reports: dict[str, Any] = {}
    budgets: dict[str, Any] = {}

    def _overflow_summary(recs_list: list[dict[str, Any]]) -> dict[str, Any]:
        releases_with_loss = 0
        loss_records_delta_total = 0
        loss_events_delta_total = 0
        max_fifo_depth = 0
        max_tap_depth = 0
        max_tap_dropped_total = 0
        max_staging_overflow_events_total = 0
        max_staging_dropped_total = 0
        max_driver_staging_dropped_total = 0
        max_ring_overflow_events_total = 0
        interval_unverifiable_observed = False

        for r in recs_list:
            ld_rec = int(r.get("shadow_loss_records_delta") or 0)
            ld_ev = int(r.get("shadow_loss_events_delta") or 0)
            if ld_rec > 0 or ld_ev > 0:
                releases_with_loss += 1
            loss_records_delta_total += ld_rec
            loss_events_delta_total += ld_ev
            max_fifo_depth = max(max_fifo_depth, int(r.get("shadow_fifo_depth") or 0))
            max_tap_depth = max(max_tap_depth, int(r.get("shadow_tap_depth") or 0))
            max_tap_dropped_total = max(max_tap_dropped_total, int(r.get("shadow_tap_dropped_total") or 0))
            max_staging_overflow_events_total = max(
                max_staging_overflow_events_total, int(r.get("shadow_staging_overflow_events_total") or 0)
            )
            max_staging_dropped_total = max(
                max_staging_dropped_total, int(r.get("shadow_staging_dropped_total") or 0)
            )
            max_driver_staging_dropped_total = max(
                max_driver_staging_dropped_total, int(r.get("shadow_driver_staging_dropped_total") or 0)
            )
            max_ring_overflow_events_total = max(
                max_ring_overflow_events_total, int(r.get("shadow_ring_overflow_events_total") or 0)
            )
            if r.get("shadow_interval_unverifiable"):
                interval_unverifiable_observed = True

        return {
            "releases_with_loss": releases_with_loss,
            "loss_records_delta_total": loss_records_delta_total,
            "loss_events_delta_total": loss_events_delta_total,
            "max_fifo_depth": max_fifo_depth,
            "max_tap_depth": max_tap_depth,
            "max_tap_dropped_total": max_tap_dropped_total,
            "max_staging_overflow_events_total": max_staging_overflow_events_total,
            "max_staging_dropped_total": max_staging_dropped_total,
            "max_driver_staging_dropped_total": max_driver_staging_dropped_total,
            "max_ring_overflow_events_total": max_ring_overflow_events_total,
            "interval_unverifiable_observed": interval_unverifiable_observed,
        }

    for ev_class in ALL_CLASSES:
        recs = by_class.get(ev_class, [])
        urgent_to_tx_us: list[float] = []
        tx_to_end_us: list[float] = []
        slot_to_end_us: list[float] = []
        signed_slack_us: list[float] = []
        d_slack_us: list[float] = []
        next_wake_late_us: list[float] = []
        capture_us: list[float] = []
        capture_per_item_us: list[float] = []
        capture_calls_total = 0
        capture_items_total = 0
        cls_shadow_ran_count = 0
        cls_reducer_items_total = 0
        cls_reducer_items_per_tick: list[float] = []
        cls_slot_wall_us: list[float] = []
        cls_slot_wall_ns_total = 0
        cls_reducer_wall_us: list[float] = []
        cls_reducer_cpu_us: list[float] = []
        cls_reducer_max_item_us: list[float] = []
        cls_items_per_ms: list[float] = []
        cls_q_before: list[float] = []
        cls_q_after: list[float] = []
        repeated_hold_count = 0
        tx_missing_count = 0
        tx_refused_count = 0
        skipped_after_total = 0

        for r in recs:
            if r.get("repeated_hold"):
                repeated_hold_count += 1
            tx_flags = int(r.get("tx_flags") or 0)
            if tx_flags & TX_MISSING:
                tx_missing_count += 1
            if tx_flags & TX_REFUSED:
                tx_refused_count += 1

            t_wake = int(r.get("t_wake_ns") or 0)
            t_urg = int(r.get("t_urgent_accepted_ns") or 0)
            t_tx = int(r.get("t_last_tx_done_ns") or 0)
            t_slot = int(r.get("t_slot_enter_ns") or 0)
            t_slot_done = int(r.get("t_slot_done_ns") or 0)
            t_end = int(r.get("t_release_end_ns") or 0)
            t_next = int(r.get("t_next_planned_ns") or 0)
            t_nwake = int(r.get("t_next_wake_ns") or 0)

            if t_urg > 0 and t_tx >= t_urg:
                urgent_to_tx_us.append((t_tx - t_urg) / 1000.0)
            if t_tx > 0 and t_end >= t_tx:
                tx_to_end_us.append((t_end - t_tx) / 1000.0)
            if t_slot > 0 and t_end >= t_slot and not r.get("shadow_ran"):
                slot_to_end_us.append((t_end - t_slot) / 1000.0)
            if t_end > 0 and t_next > 0:
                signed_slack_us.append((t_next - t_end) / 1000.0)
                if t_wake > 0:
                    d_ns = min(t_next, t_wake + TWENTY_MS_NS)
                    d_slack_us.append((d_ns - t_end) / 1000.0)
            if t_nwake > 0 and t_next > 0:
                next_wake_late_us.append(max(0, t_nwake - t_next) / 1000.0)
            skipped_after_total += int(r.get("overrun_skipped") or 0) + int(r.get("next_wake_skipped") or 0)

            cap_ns = int(r.get("shadow_capture_ns") or 0)
            cap_calls = int(r.get("shadow_capture_calls") or 0)
            cap_items = int(r.get("shadow_capture_items") or 0)
            capture_calls_total += cap_calls
            capture_items_total += cap_items
            if cap_calls > 0 or cap_ns > 0:
                capture_us.append(cap_ns / 1000.0)
                if cap_items > 0:
                    capture_per_item_us.append((cap_ns / cap_items) / 1000.0)

            cls_q_before.append(float(int(r.get("shadow_queue_depth_before") or 0)))
            cls_q_after.append(float(int(r.get("shadow_queue_depth_after") or 0)))
            if r.get("shadow_ran"):
                cls_shadow_ran_count += 1
                rd_n = int(r.get("shadow_reducer_items") or 0)
                rd_ns = int(r.get("shadow_reducer_ns") or 0)
                rd_cpu = int(r.get("shadow_reducer_cpu_ns") or 0)
                rd_max = int(r.get("shadow_reducer_max_item_ns") or 0)
                cls_reducer_items_total += rd_n
                cls_reducer_items_per_tick.append(float(rd_n))
                cls_reducer_wall_us.append(rd_ns / 1000.0)
                cls_reducer_cpu_us.append(rd_cpu / 1000.0)
                if rd_max > 0:
                    cls_reducer_max_item_us.append(rd_max / 1000.0)
                slot_wall_ns = (t_slot_done - t_slot) if (t_slot > 0 and t_slot_done >= t_slot) else 0
                if slot_wall_ns > 0:
                    cls_slot_wall_us.append(slot_wall_ns / 1000.0)
                    cls_slot_wall_ns_total += slot_wall_ns
                    if rd_n > 0:
                        cls_items_per_ms.append(rd_n / (slot_wall_ns / 1_000_000.0))

        agg_items_per_ms = (
            round(cls_reducer_items_total / (cls_slot_wall_ns_total / 1_000_000.0), 3)
            if (cls_slot_wall_ns_total > 0 and cls_reducer_items_total > 0)
            else None
        )

        class_reports[ev_class] = {
            "count": len(recs),
            "sufficient_p99_samples": len(recs) >= min_stops,
            "repeated_hold_count": repeated_hold_count,
            "tx_missing_count": tx_missing_count,
            "tx_refused_count": tx_refused_count,
            "skipped_releases_after": skipped_after_total,
            "urgent_to_tx_us": latency_summary(urgent_to_tx_us),
            "tx_to_end_us": latency_summary(tx_to_end_us),
            "slot_to_end_tail_us": latency_summary(slot_to_end_us),
            "slack_us": slack_summary(signed_slack_us),
            "d_minus_end_us": slack_summary(d_slack_us),
            "next_wake_lateness_us": latency_summary(next_wake_late_us),
            "shadow_capture_us": latency_summary(capture_us),
            "shadow_capture_calls_total": capture_calls_total,
            "shadow_capture_items_total": capture_items_total,
            "shadow_capture_per_item_us": latency_summary(capture_per_item_us),
            "shadow_throughput": {
                "shadow_ran_count": cls_shadow_ran_count,
                "reducer_items_total": cls_reducer_items_total,
                "reducer_items_per_tick": latency_summary(cls_reducer_items_per_tick),
                "slot_wall_us": latency_summary(cls_slot_wall_us),
                "reducer_wall_us": latency_summary(cls_reducer_wall_us),
                "reducer_cpu_us": latency_summary(cls_reducer_cpu_us),
                "reducer_max_item_us": latency_summary(cls_reducer_max_item_us),
                "items_per_ms": latency_summary(cls_items_per_ms),
                "aggregate_items_per_ms": agg_items_per_ms,
                "queue_depth_before": latency_summary(cls_q_before),
                "queue_depth_after": latency_summary(cls_q_after),
            },
            "shadow_overflow": _overflow_summary(recs),
        }

        if ev_class in STOP_CLASSES:
            run_mins = per_run_d_slack_min_ns.get(ev_class, [])
            if tail_spread_us_override is not None:
                tail_spread_ns = int(round(max(0.0, tail_spread_us_override) * 1000.0))
            elif len(run_mins) >= 2:
                tail_spread_ns = max(run_mins) - min(run_mins)
            else:
                tail_spread_ns = 0

            reserve_ns = max(base_reserve_ns, probe_overhead_ns + tail_spread_ns)
            min_d_ns = int(round(min(d_slack_us) * 1000.0)) if d_slack_us else None
            if valid and min_d_ns is not None and max_atomic_unit_ns > 0:
                budget_ns = max(0, min_d_ns - reserve_ns)
                units = budget_ns // max_atomic_unit_ns
                evaluated = True
            else:
                budget_ns = 0
                units = 0
                evaluated = False

            budgets[ev_class] = {
                "evaluated": evaluated,
                "count": len(recs),
                "min_d_minus_end_us": round(min_d_ns / 1000.0, 3) if min_d_ns is not None else None,
                "base_reserve_us": round(base_reserve_ns / 1000.0, 3),
                "probe_overhead_us": round(probe_overhead_ns / 1000.0, 3),
                "tail_spread_us": round(tail_spread_ns / 1000.0, 3),
                "effective_reserve_us": round(reserve_ns / 1000.0, 3),
                "budget_us": round(budget_ns / 1000.0, 3),
                "max_atomic_unit_us": max_atomic_unit_us,
                "budget_units": int(units),
            }

    steady_hold: dict[str, Any] = {
        cls: {
            "count": class_reports[cls]["count"],
            "slack_us": class_reports[cls]["slack_us"],
            "d_minus_end_us": class_reports[cls]["d_minus_end_us"],
            "shadow_capture_us": class_reports[cls]["shadow_capture_us"],
            "shadow_throughput": class_reports[cls]["shadow_throughput"],
            "shadow_overflow": class_reports[cls]["shadow_overflow"],
        }
        for cls in STEADY_HOLD_CLASSES
    }
    estop_ov = _overflow_summary(estop_latched_recs)
    estop_latched_overflow_baseline = {
        "estop_latched_releases": len(estop_latched_recs),
        **estop_ov,
        "evidence_lost_while_estop_latched": bool(
            estop_ov["loss_records_delta_total"] > 0
            or estop_ov["loss_events_delta_total"] > 0
            or estop_ov["max_tap_dropped_total"] > 0
        ),
    }

    reducer_max_item_us = [v / 1000.0 for v in reducer_max_item_ns_values]
    return {
        "valid": valid,
        "validity_issues": validity_issues,
        "runs": len(runs),
        "run_ids": run_ids,
        "load_tags": load_tags,
        "required_loads": req_load_list,
        "min_stops": min_stops,
        "stops_by_load": dict(stops_by_load),
        "total_records": total_records,
        "filtered_out_of_boundary": filtered_out_of_boundary,
        "excluded_feetech_shutdown_proof": excluded_feetech_proof,
        "drops": total_drops,
        "store_evicted": total_store_evicted,
        "unlinked_events": unlinked_events,
        "seq_gap_count": seq_gap_count,
        "cross_session_blocks": cross_session_blocks,
        "nominal_period_us": round(nominal_period_ns / 1000.0, 3),
        "releases_ge_20ms": releases_ge_20ms,
        "overrun_skips_total": overrun_skips_total,
        "next_wake_skips_total": next_wake_skips_total,
        "classes": class_reports,
        "steady_hold": steady_hold,
        "estop_latched_overflow_baseline": estop_latched_overflow_baseline,
        "shadow_costs_us": {
            "normal_shadow_releases": shadow_runs,
            "staging_drain_total": latency_summary(staging_total_us),
            "staging_drain_per_item": latency_summary(staging_per_item_us),
            "tap_commit_total": latency_summary(tap_total_us),
            "tap_commit_per_item": latency_summary(tap_per_item_us),
            "latch_scan_total": latency_summary(latch_total_us),
            "latch_scan_per_item": latency_summary(latch_per_item_us),
            "reducer_total": latency_summary(reducer_total_us),
            "reducer_cpu_total": latency_summary(reducer_cpu_us),
            "reducer_per_item": latency_summary(reducer_per_item_us),
            "reducer_max_item": latency_summary(reducer_max_item_us),
            "combined_per_item": latency_summary(shadow_combined_per_item_us),
        },
        "candidate_budgets": budgets,
    }


def format_text(report: dict[str, Any]) -> str:
    lines: list[str] = []
    lines.append(
        f"RT Probe Report | valid={report['valid']} runs={report['runs']} "
        f"records={report['total_records']} out_of_boundary={report['filtered_out_of_boundary']} "
        f"excluded_feetech_proof={report['excluded_feetech_shutdown_proof']} "
        f"drops={report['drops']} store_evicted={report['store_evicted']} "
        f"seq_gaps={report['seq_gap_count']} loads={report['stops_by_load']} "
        f"period={report['nominal_period_us']:.1f} us"
    )
    if report["validity_issues"]:
        lines.append("VALIDITY ISSUES: " + "; ".join(report["validity_issues"]))
    lines.append("")
    lines.append("Per Event Class (us):")
    for cls in ALL_CLASSES:
        c = report["classes"][cls]
        if c["count"] == 0:
            continue
        utx = c["urgent_to_tx_us"]
        slk = c["slack_us"]
        tail = c["slot_to_end_tail_us"]
        lines.append(
            f"  {cls:20s} n={c['count']:5d} rep_hold={c['repeated_hold_count']:4d} "
            f"tx_miss={c['tx_missing_count']} tx_ref={c['tx_refused_count']} | "
            f"urg->tx p50={utx['p50']} p95={utx['p95']} p99={utx['p99']} max={utx['max']} | "
            f"slack min={slk['min']} p1={slk['p1']} p5={slk['p5']} p50={slk['p50']} nonpos={slk['non_positive_share']} | "
            f"tail p99={tail['p99']} max={tail['max']}"
        )
    sc = report["shadow_costs_us"]
    lines.append("")
    lines.append(f"Shadow Phase Costs on Normal Releases (n={sc['normal_shadow_releases']}, us):")
    for key in ("staging_drain_per_item", "tap_commit_per_item", "latch_scan_per_item", "reducer_per_item", "reducer_max_item", "combined_per_item"):
        s = sc[key]
        lines.append(f"  {key:24s} n={s['count']:5d} p50={s['p50']} p95={s['p95']} p99={s['p99']} max={s['max']}")
    lines.append("")
    lines.append("Shadow Capture Cost per Event Class (us):")
    for cls in ALL_CLASSES:
        c = report["classes"][cls]
        if c["count"] == 0:
            continue
        cap = c["shadow_capture_us"]
        lines.append(
            f"  {cls:20s} n={cap['count']:5d}/{c['count']:5d} calls={c['shadow_capture_calls_total']:6d} "
            f"items={c['shadow_capture_items_total']:6d} | "
            f"p50={cap['p50']} p99={cap['p99']} max={cap['max']}"
        )
    lines.append("")
    lines.append("Steady-Hold Slack & Shadow Throughput:")
    for cls in STEADY_HOLD_CLASSES:
        sh = report["steady_hold"][cls]
        if sh["count"] == 0:
            continue
        slk = sh["slack_us"]
        dslk = sh["d_minus_end_us"]
        tp = sh["shadow_throughput"]
        ov = sh["shadow_overflow"]
        ipt = tp["reducer_items_per_tick"]
        sw = tp["slot_wall_us"]
        lines.append(
            f"  {cls:20s} n={sh['count']:5d} shadow_ran={tp['shadow_ran_count']:5d} | "
            f"slack min={slk['min']} p50={slk['p50']} D-end min={dslk['min']} | "
            f"items/tick p50={ipt['p50']} p99={ipt['p99']} max={ipt['max']} "
            f"slot_us p50={sw['p50']} p99={sw['p99']} max={sw['max']} "
            f"agg_items/ms={tp['aggregate_items_per_ms']} | "
            f"loss_recs={ov['loss_records_delta_total']} loss_ev={ov['loss_events_delta_total']}"
        )
    eb = report["estop_latched_overflow_baseline"]
    lines.append("")
    lines.append(
        "E-stop Latched Overflow Baseline (1.6.6): "
        f"n={eb['estop_latched_releases']} evidence_lost={eb['evidence_lost_while_estop_latched']} "
        f"releases_with_loss={eb['releases_with_loss']} loss_recs={eb['loss_records_delta_total']} "
        f"loss_ev={eb['loss_events_delta_total']} max_fifo={eb['max_fifo_depth']} "
        f"max_tap={eb['max_tap_depth']} max_tap_drop={eb['max_tap_dropped_total']} "
        f"max_staging_drop={eb['max_staging_dropped_total']} "
        f"max_drv_drop={eb['max_driver_staging_dropped_total']} "
        f"unverifiable={eb['interval_unverifiable_observed']}"
    )
    lines.append("")
    lines.append("Candidate Budgets (D = min(next_planned, wake + 20ms)):")
    for cls in STOP_CLASSES:
        b = report["candidate_budgets"][cls]
        lines.append(
            f"  {cls:15s} eval={str(b['evaluated']):5s} n={b['count']:4d} "
            f"min(D-end)={b['min_d_minus_end_us']} us reserve={b['effective_reserve_us']} us "
            f"budget={b['budget_us']} us max_unit={b['max_atomic_unit_us']} us -> units={b['budget_units']}"
        )
    return "\n".join(lines)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Analyze PR4a-2 RT probe JSONL files and compute candidate budgets.")
    p.add_argument("jsonl", nargs="+", type=Path, help="One or more rt_probe.jsonl files (e.g. across loads/runs)")
    p.add_argument("--probe-overhead-us", type=float, default=0.0, help="Measured probe overhead (us)")
    p.add_argument("--tail-spread-us", type=float, default=None, help="Explicit run-to-run tail spread override (us)")
    p.add_argument("--run-id", default=None, help="Require every input file's run_boundary to match this run_id")
    p.add_argument(
        "--required-loads",
        default=",".join(DEFAULT_REQUIRED_LOADS),
        help="Comma-separated required load tags in the qualification matrix",
    )
    p.add_argument(
        "--min-stops",
        type=int,
        default=DEFAULT_MIN_STOPS,
        help="Minimum counted `stop` events required per load tag (default: 300)",
    )
    p.add_argument("--json", action="store_true", help="Emit JSON report")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    req_loads = tuple(t.strip() for t in args.required_loads.split(",") if t.strip())
    runs = []
    for path in args.jsonl:
        meta, boundaries, recs = load_jsonl(path)
        runs.append((str(path), meta, boundaries, recs))
    report = analyze_runs(
        runs,
        probe_overhead_us=args.probe_overhead_us,
        tail_spread_us_override=args.tail_spread_us,
        run_id_filter=args.run_id,
        required_loads=req_loads,
        min_stops=args.min_stops,
    )
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(format_text(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
