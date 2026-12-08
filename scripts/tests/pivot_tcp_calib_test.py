#!/usr/bin/env python3
"""Unit tests for scripts/pivot_tcp_calib.py."""

from __future__ import annotations

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import pivot_tcp_calib as ptc  # noqa: E402


def rot_xyz(rx: float, ry: float, rz: float):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return [
        [cy * cz, cz * sx * sy - cx * sz, cx * cz * sy + sx * sz],
        [cy * sz, cx * cz + sx * sy * sz, cx * sy * sz - cz * sx],
        [-sy, cy * sx, cx * cy],
    ]


class PivotTcpCalibTest(unittest.TestCase):
    def test_recovers_exact_tcp_and_reference_point(self) -> None:
        true_tcp = [0.067, -0.004, 0.012]
        true_ref = [0.28, -0.05, 0.04]
        eulers = [
            (0.0, 0.0, 0.0),
            (0.45, 0.25, 0.1),
            (-0.4, 0.35, -0.2),
            (0.2, -0.45, 0.35),
            (-0.35, -0.3, -0.45),
        ]
        samples = []
        for rx, ry, rz in eulers:
            r = rot_xyz(rx, ry, rz)
            rt = ptc.mat_vec(r, true_tcp)
            p_end = [true_ref[i] - rt[i] for i in range(3)]
            samples.append((p_end, r))

        res = ptc.solve_pivot_tcp_3d(samples)
        for i in range(3):
            self.assertAlmostEqual(res["tcp_offset_m"][i], true_tcp[i], places=9)
            self.assertAlmostEqual(res["ref_point_base_m"][i], true_ref[i], places=9)
        self.assertLess(res["rms_error_m"], 1e-9)
        self.assertGreaterEqual(res["min_singular_value"], ptc.PIVOT_MIN_SINGULAR_VALUE)

    def test_rejects_fewer_than_four_samples(self) -> None:
        r = rot_xyz(0.0, 0.0, 0.0)
        with self.assertRaisesRegex(ValueError, "at least 4"):
            ptc.solve_pivot_tcp_3d([([0.0, 0.0, 0.0], r)] * 3)

    def test_rejects_single_axis_j6_only_rotation(self) -> None:
        true_tcp = [0.067, 0.0, 0.0]
        true_ref = [0.25, 0.0, 0.05]
        samples = []
        for deg in (0, 30, 60, 90, 120):
            r = rot_xyz(0.0, 0.0, math.radians(deg))
            rt = ptc.mat_vec(r, true_tcp)
            samples.append(([true_ref[i] - rt[i] for i in range(3)], r))
        with self.assertRaisesRegex(ValueError, "rank-deficient"):
            ptc.solve_pivot_tcp_3d(samples)


if __name__ == "__main__":
    unittest.main()
