#!/usr/bin/env python3
"""
3D Pivot TCP Offset Calibration Helper for rebot-armd Suction Tools (Stage 3).

Collects N >= 5 multi-tilt end_link poses (p_i, R_i) while the operator touches the
dual-cup midpoint to a fixed physical reference tip (e.g. needle / corner post) from
diverse J4/J5 tilt orientations (>= 20 deg tilt variation, NOT J6-only rotation),
solves the full-rank linear least-squares system:

    [R_i  -I_3] [t_tcp; P_ref] = -p_i

enforces min_singular_value >= 0.25 (matching armd's solve_pivot_tcp_3d), reports
RMS / max residual error, and prints the ready-to-paste `tcp_offset` JSON for tool.json.

Zero external dependencies (Python 3 stdlib only).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import urllib.error
import urllib.request
from typing import List, Sequence, Tuple

PIVOT_MIN_SINGULAR_VALUE = 0.25
RECOMMENDED_RMS_LIMIT_M = 0.002


def quat_wxyz_to_rot(q: Sequence[float]) -> List[List[float]]:
    w, x, y, z = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        raise ValueError("zero-norm quaternion")
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def mat_vec(r: Sequence[Sequence[float]], v: Sequence[float]) -> List[float]:
    return [
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    ]


def jacobi_eigen_6x6(a_in: List[List[float]]) -> Tuple[List[float], List[List[float]]]:
    a = [row[:] for row in a_in]
    v = [[1.0 if i == j else 0.0 for j in range(6)] for i in range(6)]
    for _ in range(100):
        max_off = 0.0
        p, q = 0, 1
        for i in range(6):
            for j in range(i + 1, 6):
                val = abs(a[i][j])
                if val > max_off:
                    max_off = val
                    p, q = i, j
        if max_off < 1e-14:
            break
        app = a[p][p]
        aqq = a[q][q]
        apq = a[p][q]
        tau = (aqq - app) / (2.0 * apq)
        if tau >= 0.0:
            t = 1.0 / (tau + math.sqrt(1.0 + tau * tau))
        else:
            t = -1.0 / (-tau + math.sqrt(1.0 + tau * tau))
        c = 1.0 / math.sqrt(1.0 + t * t)
        s = t * c
        a[p][p] = app - t * apq
        a[q][q] = aqq + t * apq
        a[p][q] = 0.0
        a[q][p] = 0.0
        for k in range(6):
            if k != p and k != q:
                akp = a[k][p]
                akq = a[k][q]
                a[k][p] = c * akp - s * akq
                a[p][k] = a[k][p]
                a[k][q] = s * akp + c * akq
                a[q][k] = a[k][q]
            vkp = v[k][p]
            vkq = v[k][q]
            v[k][p] = c * vkp - s * vkq
            v[k][q] = s * vkp + c * vkq
    eigvals = [a[i][i] for i in range(6)]
    return eigvals, v


def solve_pivot_tcp_3d(
    samples: Sequence[Tuple[Sequence[float], Sequence[Sequence[float]]]]
) -> dict:
    if len(samples) < 4:
        raise ValueError(f"need at least 4 multi-tilt poses (got {len(samples)})")

    m = [[0.0] * 6 for _ in range(6)]
    rhs = [0.0] * 6
    for p, r in samples:
        for row in range(3):
            a_row = [
                float(r[row][0]),
                float(r[row][1]),
                float(r[row][2]),
                -1.0 if row == 0 else 0.0,
                -1.0 if row == 1 else 0.0,
                -1.0 if row == 2 else 0.0,
            ]
            b_val = -float(p[row])
            for j in range(6):
                rhs[j] += a_row[j] * b_val
                for k in range(6):
                    m[j][k] += a_row[j] * a_row[k]

    eigvals, eigvecs = jacobi_eigen_6x6(m)
    min_eig = min(eigvals)
    min_sv = math.sqrt(max(min_eig, 0.0))
    if not math.isfinite(min_sv) or min_sv < PIVOT_MIN_SINGULAR_VALUE:
        raise ValueError(
            f"rank-deficient pose set (min_singular_value={min_sv:.4f} < {PIVOT_MIN_SINGULAR_VALUE:.2f}): "
            "vary J4/J5 tilt >= 20 deg across poses instead of rotating J6 alone"
        )

    x = [0.0] * 6
    for k in range(6):
        vt_rhs = sum(eigvecs[i][k] * rhs[i] for i in range(6))
        coeff = vt_rhs / eigvals[k]
        for i in range(6):
            x[i] += eigvecs[i][k] * coeff

    tcp = x[:3]
    pref = x[3:]
    sum_sq = 0.0
    max_err = 0.0
    for p, r in samples:
        rt = mat_vec(r, tcp)
        pred = [float(p[i]) + rt[i] for i in range(3)]
        err = math.sqrt(sum((pred[i] - pref[i]) ** 2 for i in range(3)))
        sum_sq += err * err
        max_err = max(max_err, err)
    rms = math.sqrt(sum_sq / len(samples))

    return {
        "tcp_offset_m": tcp,
        "ref_point_base_m": pref,
        "rms_error_m": rms,
        "max_error_m": max_err,
        "min_singular_value": min_sv,
        "sample_count": len(samples),
    }


def http_get_json(url: str, timeout: float = 3.0) -> dict:
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def fetch_active_tcp_offset(base_url: str) -> List[float]:
    schema = http_get_json(f"{base_url.rstrip('/')}/api/v1/observation/schema")
    tool = schema.get("active_tool") or {}
    off = tool.get("tcp_offset_m")
    if isinstance(off, list) and len(off) == 3 and all(isinstance(v, (int, float)) for v in off):
        return [float(v) for v in off]
    return [0.0, 0.0, 0.0]


def fetch_end_link_pose(base_url: str, active_tcp_offset: Sequence[float]) -> Tuple[List[float], List[List[float]]]:
    obs = http_get_json(f"{base_url.rstrip('/')}/api/v1/observation")
    tcp = obs.get("tcp")
    if not isinstance(tcp, dict):
        raise RuntimeError("observation missing 'tcp' pose (check kinematics profile)")
    p_tcp = [float(v) for v in tcp["xyz_m"]]
    r_end = quat_wxyz_to_rot(tcp["quat_wxyz"])
    rt = mat_vec(r_end, active_tcp_offset)
    # p_tcp = p_end + R_end * active_tcp_offset  =>  p_end = p_tcp - R_end * active_tcp_offset
    p_end = [p_tcp[i] - rt[i] for i in range(3)]
    return p_end, r_end


def print_result(res: dict) -> None:
    tcp = [round(v, 5) for v in res["tcp_offset_m"]]
    pref = [round(v, 5) for v in res["ref_point_base_m"]]
    rms_mm = res["rms_error_m"] * 1000.0
    max_mm = res["max_error_m"] * 1000.0
    print("\n=== Pivot 3D TCP Calibration Result ===")
    print(f"Samples            : {res['sample_count']}")
    print(f"min_singular_value : {res['min_singular_value']:.4f} (gate >= {PIVOT_MIN_SINGULAR_VALUE:.2f})")
    print(f"RMS residual error : {rms_mm:.2f} mm (recommended <= {RECOMMENDED_RMS_LIMIT_M * 1000.0:.1f} mm)")
    print(f"Max residual error : {max_mm:.2f} mm")
    print(f"Ref point (base)   : {pref} m")
    if res["rms_error_m"] > RECOMMENDED_RMS_LIMIT_M:
        print(
            "WARNING: RMS residual exceeds 2.0 mm! Re-check tip alignment or record additional tilted poses.",
            file=sys.stderr,
        )
    print("\nPaste into tool.json:")
    print(json.dumps({"tcp_offset": tcp}, indent=2))


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Interactive 3D Pivot TCP offset calibrator for rebot-armd suction tools."
    )
    parser.add_argument(
        "--url",
        default="http://127.0.0.1:8080",
        help="Base URL of armd HTTP API (default: http://127.0.0.1:8080)",
    )
    parser.add_argument(
        "--from-json",
        help="Offline solve from a JSON file containing [{'p_end': [x,y,z], 'r_end': [[...]]}, ...]",
    )
    parser.add_argument(
        "--save-samples",
        help="Optional path to save recorded raw end_link poses as JSON",
    )
    args = parser.parse_args(argv)

    if args.from_json:
        with open(args.from_json, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
        samples = [(item["p_end"], item["r_end"]) for item in raw]
        res = solve_pivot_tcp_3d(samples)
        print_result(res)
        return 0

    try:
        active_tcp = fetch_active_tcp_offset(args.url)
    except (urllib.error.URLError, RuntimeError, KeyError) as exc:
        print(f"Failed to connect to armd at {args.url}: {exc}", file=sys.stderr)
        return 1

    print(f"Connected to {args.url} (current active tcp_offset_m = {active_tcp})")
    print("Instructions:")
    print("  1. Touch the dual-cup midpoint to a fixed sharp reference point.")
    print("  2. Record N >= 5 poses with diverse J4/J5 tilts (>= 20 deg tilt variation, NOT J6 alone).")
    print("  Commands: [Enter] record pose | 'd' delete last | 's' solve | 'q' quit")

    samples: List[Tuple[List[float], List[List[float]]]] = []
    while True:
        try:
            cmd = input(f"[samples={len(samples)}] > ").strip().lower()
        except EOFError:
            cmd = "s"
        if cmd == "q":
            return 0
        if cmd == "d":
            if samples:
                samples.pop()
                print(f"Deleted last pose (remaining={len(samples)})")
            else:
                print("No poses to delete.")
            continue
        if cmd == "s":
            if len(samples) < 4:
                print("Need at least 4 multi-tilt poses (5+ recommended) before solving.")
                continue
            try:
                res = solve_pivot_tcp_3d(samples)
            except ValueError as exc:
                print(f"Solve rejected: {exc}", file=sys.stderr)
                continue
            if args.save_samples:
                with open(args.save_samples, "w", encoding="utf-8") as fh:
                    json.dump(
                        [{"p_end": p, "r_end": r} for p, r in samples],
                        fh,
                        indent=2,
                    )
                print(f"Saved {len(samples)} samples to {args.save_samples}")
            print_result(res)
            return 0
        if cmd == "":
            try:
                p_end, r_end = fetch_end_link_pose(args.url, active_tcp)
            except Exception as exc:  # noqa: BLE001
                print(f"Failed to read pose: {exc}", file=sys.stderr)
                continue
            samples.append((p_end, r_end))
            p_mm = [round(v * 1000.0, 1) for v in p_end]
            print(f"  Recorded #{len(samples)}: p_end = {p_mm} mm")
        else:
            print("Unknown command. Press [Enter] to record, 'd' delete, 's' solve, 'q' quit.")


if __name__ == "__main__":
    raise SystemExit(main())
