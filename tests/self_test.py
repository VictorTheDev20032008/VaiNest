"""Self-verification unittest suite for validator, fairness harness, and all 72 fixtures."""

from __future__ import annotations

import contextlib
import io
import json
import math
import os
from pathlib import Path
import stat
import sys
import tempfile
import unittest

TESTS_DIR = Path(__file__).resolve().parent
VAINEST_ROOT = TESTS_DIR.parent
if str(VAINEST_ROOT) not in sys.path:
    sys.path.insert(0, str(VAINEST_ROOT))

from tests.fairness import audit_solver_binary, probe_solver_flags, run_with_fairness_checks
from tests.fixtures import get_case_input
from tests.run_e2e import main as run_e2e_main
from tests.suites import TIER_SPECS
from tests.validator import (
    DEFAULT_L,
    DEFAULT_W,
    fit_rigid_so2,
    parse_and_check_precision,
    validate_input,
    validate_output,
)


def _fmt_verts(pts):
    return [[f"{x:.9f}", f"{y:.9f}"] for x, y in pts]


def _dump_9f(obj) -> str:
    """Serialize placement dict ensuring all float coords inside vertices/center use >=9 decimals."""
    def _conv(v):
        if isinstance(v, float):
            return float(f"{v:.9f}")
        return v

    # Custom deterministic serializer for exact 9-decimal output strings
    def _ser(x):
        if isinstance(x, dict):
            items = []
            for k, v in x.items():
                if k in ("vertices", "center"):
                    items.append(f"{json.dumps(k)}: {_ser_coords(v)}")
                else:
                    items.append(f"{json.dumps(k)}: {_ser(v)}")
            return "{" + ", ".join(items) + "}"
        if isinstance(x, list):
            return "[" + ", ".join(_ser(e) for e in x) + "]"
        return json.dumps(x)

    def _ser_coords(v):
        if isinstance(v, list):
            return "[" + ", ".join(_ser_coords(e) for e in v) + "]"
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return f"{float(v):.9f}"
        return json.dumps(v)

    return _ser(_conv(obj))


def _rot_trans(pts, deg, dx, dy):
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return [[c * x - s * y + dx, s * x + c * y + dy] for x, y in pts]


class ValidatorPositiveTests(unittest.TestCase):
    def test_st_pos_01_rotated_chiral_poly_and_circle(self):
        l_pts = [[0, 0], [80, 0], [80, 20], [20, 20], [20, 80], [0, 80]]
        inp = {
            "L": 500,
            "W": 300,
            "pieces": [
                {"id": "L", "quantity": 1, "vertices": l_pts},
                {"id": "C", "quantity": 1, "radius": 20},
            ],
        }
        placed_l = _rot_trans(l_pts, 37.5, 60.0, 10.0)
        # Shift so min_x >= 0 and min_y >= 0
        minx = min(p[0] for p in placed_l)
        miny = min(p[1] for p in placed_l)
        placed_l = [[p[0] - minx, p[1] - miny] for p in placed_l]
        out = {
            "placements": [
                {"set_id": 1, "piece_id": "L", "vertices": placed_l},
                {"set_id": 1, "piece_id": "C", "center": [250.0, 150.0]},
            ]
        }
        res = validate_output(inp, _dump_9f(out), runtime_s=0.5)
        self.assertTrue(res["valid"], res["errors"])
        self.assertEqual(res["n"], 1)
        self.assertLess(res["max_vertex_dev"], 1e-8)

    def test_st_pos_02_exact_1mm_gap_all_pairs(self):
        u_pts = [[0, 0], [200, 0], [200, 200], [160, 200], [160, 40], [40, 40], [40, 200], [0, 200]]
        inp = {
            "L": 500,
            "W": 300,
            "pieces": [
                {"id": "U", "quantity": 1, "vertices": u_pts},
                {"id": "C1", "quantity": 1, "radius": 20},
                {"id": "C2", "quantity": 1, "radius": 10},
                {"id": "R", "quantity": 1, "vertices": [[0, 0], [50, 0], [50, 50], [0, 50]]},
            ],
        }
        # U cavity is x in [40, 160], y in [40, 200].
        # C1 (r=20) at (61, 61): distance to x=40 and y=40 is 21 - 20 = 1.000000 mm!
        # C2 (r=10) at (92, 61): dist to C1 is 31 - 20 - 10 = 1.000000 mm!
        # R (50x50) at x in [201, 251], y in [0, 50]: dist to U is 1.000000 mm!
        out = {
            "placements": [
                {"set_id": 1, "piece_id": "U", "vertices": u_pts},
                {"set_id": 1, "piece_id": "C1", "center": [61.0, 61.0]},
                {"set_id": 1, "piece_id": "C2", "center": [92.0, 61.0]},
                {"set_id": 1, "piece_id": "R", "vertices": [[201, 0], [251, 0], [251, 50], [201, 50]]},
            ]
        }
        res = validate_output(inp, _dump_9f(out), runtime_s=1.0)
        self.assertTrue(res["valid"], res["errors"])
        self.assertAlmostEqual(res["min_gap"], 1.0, places=6)

    def test_st_pos_03_omitted_lw_and_256_vertices(self):
        pts = []
        for i in range(256):
            ang = 2.0 * math.pi * i / 256
            r = 70.0 + 10.0 * math.cos(5 * ang)
            pts.append([round(r * math.cos(ang), 6), round(r * math.sin(ang), 6)])
        inp = {"pieces": [{"id": "p256", "quantity": 1, "vertices": pts}]}
        placed = _rot_trans(pts, 123.456, 300.0, 300.0)
        out = {"placements": [{"set_id": 1, "piece_id": "p256", "vertices": placed}]}
        res = validate_output(inp, _dump_9f(out))
        self.assertTrue(res["valid"], res["errors"])
        self.assertEqual(res["n"], 1)
        self.assertAlmostEqual(res["WA"] + res["set_area"], DEFAULT_L * DEFAULT_W, places=4)

    def test_st_pos_04_valid_empty_n0(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "sq", "quantity": 1, "vertices": [[0, 0], [250, 0], [250, 250], [0, 250]]}]}
        res = validate_output(inp, '{"placements": []}', runtime_s=0.1)
        self.assertTrue(res["valid"], res["errors"])
        self.assertEqual(res["n"], 0)
        self.assertAlmostEqual(res["WA"], 40000.0)

    def test_st_pos_05_vertex_deviation_within_eps(self):
        sq = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]
        inp = {"L": 100, "W": 100, "pieces": [{"id": "sq", "quantity": 1, "vertices": sq}]}
        # Perturb diagonally opposite corners by +0.8e-6 / -0.8e-6 (symmetric scaling/shear dev = 0.8e-6 <= 1e-6)
        perturbed = [[0.0, 0.0], [10.0 + 0.8e-6, 0.0], [10.0 + 0.8e-6, 10.0 + 0.8e-6], [0.0, 10.0 + 0.8e-6]]
        out = {"placements": [{"set_id": 1, "piece_id": "sq", "vertices": perturbed}]}
        res = validate_output(inp, _dump_9f(out))
        self.assertTrue(res["valid"], res["errors"])
        self.assertLessEqual(res["max_vertex_dev"], 1e-6)


class ValidatorNegativeTests(unittest.TestCase):
    def _sq_inp(self, qty=1, L=200, W=200):
        return {"L": L, "W": W, "pieces": [{"id": "sq", "quantity": qty, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]}]}

    def test_st_neg_01_reflection(self):
        l_pts = [[0, 0], [80, 0], [80, 20], [20, 20], [20, 80], [0, 80]]
        inp = {"L": 200, "W": 200, "pieces": [{"id": "L", "quantity": 1, "vertices": l_pts}]}
        mirrored = [[x, 100.0 - y] for x, y in l_pts]
        res = validate_output(inp, _dump_9f({"placements": [{"set_id": 1, "piece_id": "L", "vertices": mirrored}]}))
        self.assertFalse(res["valid"])

    def test_st_neg_02_scaling(self):
        sq = [[0, 0], [10, 0], [10, 10], [0, 10]]
        scaled = [[x * 1.001, y * 1.001] for x, y in sq]
        res = validate_output(self._sq_inp(), _dump_9f({"placements": [{"set_id": 1, "piece_id": "sq", "vertices": scaled}]}))
        self.assertFalse(res["valid"])

    def test_st_neg_03_vertex_dev_over_eps(self):
        # Symmetric perturbation gives exact fit_rigid_so2 max_dev = 1.1e-6 > 1e-6
        perturbed = [[0.0, 0.0], [10.0 + 2.2e-6, 0.0], [10.0 + 2.2e-6, 10.0], [0.0, 10.0]]
        res = validate_output(self._sq_inp(), _dump_9f({"placements": [{"set_id": 1, "piece_id": "sq", "vertices": perturbed}]}))
        self.assertFalse(res["valid"])
        self.assertGreater(res["max_vertex_dev"], 1e-6)

    def test_st_neg_04_reordered_vertices(self):
        rect = [[0, 0], [20, 0], [20, 10], [0, 10]]
        inp = {"L": 200, "W": 200, "pieces": [{"id": "rect", "quantity": 1, "vertices": rect}]}
        placed = [[x + 50, y + 50] for x, y in rect]
        reordered = placed[1:] + placed[:1]
        res = validate_output(inp, _dump_9f({"placements": [{"set_id": 1, "piece_id": "rect", "vertices": reordered}]}))
        self.assertFalse(res["valid"])
        self.assertEqual(res["error_count"], 1, res["errors"])
        self.assertIn("non-rigid transform", res["errors"][0])

    def test_st_neg_05_oob_polygon(self):
        for dx in (-1.1e-6, 190.0 + 1.1e-6):
            verts = [[dx, 0], [10 + dx, 0], [10 + dx, 10], [dx, 10]]
            res = validate_output(self._sq_inp(), _dump_9f({"placements": [{"set_id": 1, "piece_id": "sq", "vertices": verts}]}))
            self.assertFalse(res["valid"])

    def test_st_neg_06_oob_circle(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "c", "quantity": 1, "radius": 10}]}
        for cx, cy in ((50.0, 10.0 - 1.1e-6), (190.0 + 1.1e-6, 50.0)):
            res = validate_output(inp, _dump_9f({"placements": [{"set_id": 1, "piece_id": "c", "center": [cx, cy]}]}))
            self.assertFalse(res["valid"])

    def test_st_neg_07_gap_poly_poly(self):
        p1 = [[0, 0], [10, 0], [10, 10], [0, 10]]
        p2 = [[10.999998, 0], [20.999998, 0], [20.999998, 10], [10.999998, 10]]
        res = validate_output(self._sq_inp(qty=2), _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "sq", "vertices": p1},
                {"set_id": 1, "piece_id": "sq", "vertices": p2},
            ]
        }))
        self.assertFalse(res["valid"])

    def test_st_neg_08_gap_circle_circle(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "c", "quantity": 2, "radius": 10}]}
        res = validate_output(inp, _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "c", "center": [20.0, 20.0]},
                {"set_id": 1, "piece_id": "c", "center": [40.999998, 20.0]},
            ]
        }))
        self.assertFalse(res["valid"])

    def test_st_neg_09_gap_circle_poly(self):
        inp = {
            "L": 200,
            "W": 200,
            "pieces": [
                {"id": "sq", "quantity": 1, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]},
                {"id": "c", "quantity": 1, "radius": 10},
            ],
        }
        res = validate_output(inp, _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "sq", "vertices": [[0, 10], [10, 10], [10, 20], [0, 20]]},
                {"set_id": 1, "piece_id": "c", "center": [20.999998, 15.0]},
            ]
        }))
        self.assertFalse(res["valid"])
        self.assertEqual(res["error_count"], 1, res["errors"])
        self.assertIn("clearance violation", res["errors"][0])

    def test_st_neg_10_overlap_circle_poly_enclosing(self):
        # 1) Circle center strictly inside polygon
        inp1 = {
            "L": 200,
            "W": 200,
            "pieces": [
                {"id": "sq", "quantity": 1, "vertices": [[0, 0], [20, 0], [20, 20], [0, 20]]},
                {"id": "c", "quantity": 1, "radius": 5},
            ],
        }
        res1 = validate_output(inp1, _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "sq", "vertices": [[10, 10], [30, 10], [30, 30], [10, 30]]},
                {"set_id": 1, "piece_id": "c", "center": [20.0, 20.0]},
            ]
        }))
        self.assertFalse(res1["valid"])
        self.assertLess(res1["min_gap"], -1.0)

        # 2) Small triangle strictly inside large circle whose center is outside the triangle
        inp2 = {
            "L": 200,
            "W": 200,
            "pieces": [
                {"id": "tri", "quantity": 1, "vertices": [[0, 0], [2, 0], [1, 2]]},
                {"id": "c", "quantity": 1, "radius": 20},
            ],
        }
        res2 = validate_output(inp2, _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "tri", "vertices": [[30, 30], [32, 30], [31, 32]]},
                {"set_id": 1, "piece_id": "c", "center": [25.0, 25.0]},
            ]
        }))
        self.assertFalse(res2["valid"])
        self.assertLess(res2["min_gap"], 0.0)

    def test_st_neg_11_overlap_poly_inside_poly(self):
        inp = {
            "L": 200,
            "W": 200,
            "pieces": [
                {"id": "big", "quantity": 1, "vertices": [[0, 0], [50, 0], [50, 50], [0, 50]]},
                {"id": "sml", "quantity": 1, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]},
            ],
        }
        res = validate_output(inp, _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "big", "vertices": [[0, 0], [50, 0], [50, 50], [0, 50]]},
                {"set_id": 1, "piece_id": "sml", "vertices": [[10, 10], [20, 10], [20, 20], [10, 20]]},
            ]
        }))
        self.assertFalse(res["valid"])

    def test_st_neg_12_incomplete_extra_unknown_set(self):
        p1 = [[0, 0], [10, 0], [10, 10], [0, 10]]
        p2 = [[20, 0], [30, 0], [30, 10], [20, 10]]
        p3 = [[40, 0], [50, 0], [50, 10], [40, 10]]
        # Missing 1 of qty=2
        r_miss = validate_output(self._sq_inp(qty=2), _dump_9f({"placements": [{"set_id": 1, "piece_id": "sq", "vertices": p1}]}))
        self.assertFalse(r_miss["valid"])
        # Extra piece (3 for qty=2)
        r_extra = validate_output(self._sq_inp(qty=2), _dump_9f({
            "placements": [
                {"set_id": 1, "piece_id": "sq", "vertices": p1},
                {"set_id": 1, "piece_id": "sq", "vertices": p2},
                {"set_id": 1, "piece_id": "sq", "vertices": p3},
            ]
        }))
        self.assertFalse(r_extra["valid"])
        # Unknown piece_id
        r_unk = validate_output(self._sq_inp(qty=1), _dump_9f({"placements": [{"set_id": 1, "piece_id": "bogus", "vertices": p1}]}))
        self.assertFalse(r_unk["valid"])

    def test_st_neg_13_bad_set_id_types(self):
        p1 = [[0, 0], [10, 0], [10, 10], [0, 10]]
        for bad_sid in (True, False, 1.0, 1.5, "1", None):
            res = validate_output(self._sq_inp(), _dump_9f({"placements": [{"set_id": bad_sid, "piece_id": "sq", "vertices": p1}]}))
            self.assertFalse(res["valid"], f"failed to reject set_id={bad_sid!r}")

    def test_st_neg_14_nonfinite_json_constants(self):
        for bad in ("NaN", "Infinity", "-Infinity"):
            raw = f'{{"placements": [{{"set_id": 1, "piece_id": "sq", "vertices": [[{bad}, 0.000000000], [10.000000000, 0.000000000], [10.000000000, 10.000000000], [0.000000000, 10.000000000]]}}]}}'
            res = validate_output(self._sq_inp(), raw)
            self.assertFalse(res["valid"], f"failed to reject {bad}")

    def test_st_neg_15_precision_lt_9_decimals(self):
        raw_8dec = '{"placements": [{"set_id": 1, "piece_id": "sq", "vertices": [[0.12345678, 0.000000000], [10.123456780, 0.000000000], [10.123456780, 10.000000000], [0.123456780, 10.000000000]]}]}'
        raw_int = '{"placements": [{"set_id": 1, "piece_id": "sq", "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]}]}'
        self.assertFalse(validate_output(self._sq_inp(), raw_8dec, require_9_decimals=True)["valid"])
        self.assertFalse(validate_output(self._sq_inp(), raw_int, require_9_decimals=True)["valid"])
        # Same int JSON passes only when require_9_decimals=False
        self.assertTrue(validate_output(self._sq_inp(), raw_int, require_9_decimals=False)["valid"])

    def test_st_neg_16_schema_violations(self):
        inp_c = {"L": 200, "W": 200, "pieces": [{"id": "c", "quantity": 1, "radius": 10}]}
        self.assertFalse(validate_output(inp_c, '{"placements": [{"set_id": 1, "piece_id": "c", "vertices": [[0.000000000, 0.000000000]]}]}')["valid"])
        self.assertFalse(validate_output(self._sq_inp(), '{"placements": [{"set_id": 1, "piece_id": "sq", "center": [5.000000000, 5.000000000]}]}')["valid"])
        self.assertFalse(validate_output(self._sq_inp(), '{"placements": [{"set_id": 1, "piece_id": "sq", "vertices": [[0.000000000, 0.000000000], [10.000000000, 0.000000000], [10.000000000, 10.000000000]]}]}')["valid"])
        self.assertFalse(validate_output(self._sq_inp(), "{}")["valid"])

    def test_st_neg_17_invalid_inputs_rejected(self):
        bad_inputs = [
            {"L": 100, "W": 100, "pieces": [{"id": "cw", "quantity": 1, "vertices": [[0, 0], [0, 10], [10, 10], [10, 0]]}]},
            {"L": 100, "W": 100, "pieces": [{"id": "bow", "quantity": 1, "vertices": [[0, 0], [14, 8], [10, 0], [0, 10]]}]},
            {"L": 100, "W": 100, "pieces": [{"id": "v2", "quantity": 1, "vertices": [[0, 0], [10, 0]]}]},
            {"L": 100, "W": 100, "pieces": [{"id": "v257", "quantity": 1, "vertices": [[round(math.cos(2*math.pi*i/257)*10, 6), round(math.sin(2*math.pi*i/257)*10, 6)] for i in range(257)]}]},
            {"L": 100, "W": 100, "pieces": [{"id": "r0", "quantity": 1, "radius": 0}]},
            {"L": 100, "W": 100, "pieces": [{"id": "rf", "quantity": 1, "radius": 1.5}]},
            {"L": 100, "W": 100, "pieces": [{"id": f"p{i}", "quantity": 1, "radius": 1} for i in range(31)]},
            {"L": 100, "W": 100, "pieces": [{"id": "p0", "quantity": 41, "radius": 1}]},
            {"L": 100, "W": 100, "pieces": [{"id": "dec7", "quantity": 1, "vertices": [[0, 0], [1.1234567, 0], [0, 1]]}]},
        ]
        for bi in bad_inputs:
            ok, _, _ = validate_input(bi)
            self.assertFalse(ok, f"validate_input failed to reject {bi['pieces'][0]['id']}")

    def test_st_neg_18_runner_timeout_enforcement(self):
        run = run_with_fairness_checks(
            sys.executable,
            self._sq_inp(),
            hard_timeout=0.5,
            custom_cmd_builder=lambda exe, _in, _out: [exe, "-c", "import time; time.sleep(5)"],
        )
        self.assertTrue(run["timed_out"])
        self.assertFalse(run["fairness_ok"])
        self.assertLess(run["runtime_s"], 3.0)

    def test_st_neg_19_anonymized_filename_verification(self):
        run = run_with_fairness_checks(
            sys.executable,
            self._sq_inp(),
            hard_timeout=5.0,
            custom_cmd_builder=lambda exe, in_p, out_p: [
                exe,
                "-c",
                "import json, sys; print(sys.argv[1]); open(sys.argv[2],'w').write('{\"placements\": []}')",
                in_p,
                out_p,
            ],
        )
        self.assertEqual(run["returncode"], 0)
        self.assertNotIn("set_000000", run["stdout"])
        self.assertRegex(Path(run["stdout"].strip()).name, r"^anon_[0-9a-f]{32}\.json$")
        self.assertTrue(run["fairness_ok"])


class FixtureAndBinarySanityTests(unittest.TestCase):
    def test_all_72_tier_inputs_valid(self):
        validated = 0
        for spec in TIER_SPECS:
            try:
                inp = get_case_input(spec.case_id)
            except FileNotFoundError:
                # External Tier-4 train cases from ITHackathon-main.zip are optional in CI
                if spec.tier == 4 and spec.case_id not in ("set_000000", "set_000003", "set_000004"):
                    continue
                raise
            ok, errs, _meta = validate_input(inp)
            self.assertTrue(ok, f"{spec.case_id} invalid input: {errs}")
            validated += 1
        self.assertGreaterEqual(validated, 63)

    def test_runtime_limit_rejection(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "sq", "quantity": 1, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]}]}
        res = validate_output(inp, '{"placements": []}', runtime_s=120.001, max_runtime_s=120.0)
        self.assertFalse(res["valid"])

    def test_existing_solver_binary_audit(self):
        solver = VAINEST_ROOT / "solver" / ("nester.exe" if sys.platform == "win32" else "nester")
        if solver.is_file():
            rep = audit_solver_binary(str(solver))
            self.assertTrue(rep["fair"], rep["errors"])


class RegressionTests(unittest.TestCase):
    @staticmethod
    def _write_mock_solver(td: Path, py_body: str) -> str:
        py_path = td / "mock_solver.py"
        py_path.write_text(py_body, encoding="utf-8")
        if sys.platform == "win32":
            cmd_path = td / "mock_solver.cmd"
            cmd_path.write_text(f'@echo off\r\n"{sys.executable}" "{py_path}" %*\r\n', encoding="utf-8")
            return str(cmd_path)
        sh_path = td / "mock_solver.sh"
        sh_path.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{py_path}" "$@"\n', encoding="utf-8")
        os.chmod(sh_path, os.stat(sh_path).st_mode | stat.S_IEXEC)
        return str(sh_path)

    def test_reg_01_non_utf8_output_no_crash(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "sq", "quantity": 1, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]}]}
        run = run_with_fairness_checks(
            sys.executable,
            inp,
            hard_timeout=5.0,
            custom_cmd_builder=lambda exe, _in, out_p: [
                exe,
                "-c",
                "import sys; open(sys.argv[1], 'wb').write(b'\\xff\\xfe\\x00\\x00invalid_utf8')",
                out_p,
            ],
        )
        self.assertEqual(run["returncode"], 0)
        self.assertIsInstance(run["raw_output"], bytes)
        val = validate_output(inp, run["raw_output"], runtime_s=run["runtime_s"])
        self.assertFalse(val["valid"])
        self.assertEqual(val["error_count"], 1)
        self.assertIn("invalid UTF-8 output", val["errors"][0])

    def test_reg_02_null_json_root_and_precision_scope_and_extreme_exp(self):
        inp = {"L": 200, "W": 200, "pieces": [{"id": "sq", "quantity": 1, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]}]}
        # JSON "null" root must include explicit diagnostic
        res_null = validate_output(inp, "null")
        self.assertFalse(res_null["valid"])
        self.assertEqual(res_null["error_count"], 1)
        self.assertIn("NoneType", res_null["errors"][0])

        # Root/meta non-placement "center" arrays must not trigger placement precision errors,
        # and extreme negative exponents must not overflow Decimal.
        raw_extra = (
            '{"placements": [{"set_id": 1, "piece_id": "sq", '
            '"vertices": [[1e-10000000000000000000, 0.000000000], [10.000000000, 0.000000000], '
            '[10.000000000, 10.000000000], [0.000000000, 10.000000000]], '
            '"meta": {"center": [5, 5]}}], "center": [0, 0]}'
        )
        res_ok = validate_output(inp, raw_extra)
        self.assertTrue(res_ok["valid"], res_ok["errors"])
        self.assertEqual(res_ok["n"], 1)

    def test_reg_03_min_gap_over_margin_exactness(self):
        # Two diagonal strips with overlapping bboxes at true distance ~63.64 mm,
        # plus two 10x10 squares at distance 1.5 mm (> margin 1.01 mm).
        diag = [[0, 0], [100, 100], [90, 110], [-10, 10]]
        inp = {
            "L": 500,
            "W": 500,
            "pieces": [
                {"id": "d", "quantity": 2, "vertices": diag},
                {"id": "s", "quantity": 2, "vertices": [[0, 0], [10, 0], [10, 10], [0, 10]]},
            ],
        }
        out = {
            "placements": [
                {"set_id": 1, "piece_id": "d", "vertices": [[10, 0], [110, 100], [100, 110], [0, 10]]},
                {"set_id": 1, "piece_id": "d", "vertices": [[110, 0], [210, 100], [200, 110], [100, 10]]},
                {"set_id": 1, "piece_id": "s", "vertices": [[300, 300], [310, 300], [310, 310], [300, 310]]},
                {"set_id": 1, "piece_id": "s", "vertices": [[311.5, 300], [321.5, 300], [321.5, 310], [311.5, 310]]},
            ]
        }
        res = validate_output(inp, _dump_9f(out))
        self.assertTrue(res["valid"], res["errors"])
        self.assertAlmostEqual(res["min_gap"], 1.5, places=6)

    def test_reg_04_t3_06_ignores_cli_time_override(self):
        with tempfile.TemporaryDirectory(prefix="vainest_reg_t306_") as td_str:
            td = Path(td_str)
            log_path = td / "invocations.jsonl"
            solver = self._write_mock_solver(
                td,
                f"""
import json, sys
if len(sys.argv) < 3:
    print("usage: solver in out [--time S] [--seed K] [--threads T] [--quiet]")
    sys.exit(1)
args = sys.argv[3:]
t = args[args.index("--time") + 1] if "--time" in args else None
with open({str(log_path)!r}, "a", encoding="utf-8") as f:
    f.write(json.dumps({{"time": float(t) if t is not None else None}}) + "\\n")
with open(sys.argv[2], "w", encoding="utf-8") as f:
    json.dump({{"placements": []}}, f)
""",
            )
            rep_path = td / "report.json"
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = run_e2e_main([
                    "--solver", solver, "--tier", "3", "--case", "T3_06",
                    "--time", "30", "--skip-binary-audit", "--json-report", str(rep_path),
                ])
            # Empty placements fails min_n=1, which is expected; what we verify is the --time budgets passed
            self.assertEqual(rc, 1)
            calls = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual([c["time"] for c in calls], [3.0, 10.0])

    def test_reg_05_t3_07_pins_single_thread_determinism_with_cli_threads(self):
        with tempfile.TemporaryDirectory(prefix="vainest_reg_t307_") as td_str:
            td = Path(td_str)
            log_path = td / "invocations.jsonl"
            solver = self._write_mock_solver(
                td,
                f"""
import json, sys
if len(sys.argv) < 3:
    print("usage: solver in out [--time S] [--seed K] [--threads T] [--quiet]")
    sys.exit(1)
args = sys.argv[3:]
th = int(args[args.index("--threads") + 1]) if "--threads" in args else None
with open({str(log_path)!r}, "a", encoding="utf-8") as f:
    f.write(json.dumps({{"threads": th}}) + "\\n")
with open(sys.argv[2], "w", encoding="utf-8") as f:
    json.dump({{"placements": []}}, f)
""",
            )
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                run_e2e_main([
                    "--solver", solver, "--tier", "3", "--case", "T3_07",
                    "--threads", "4", "--skip-binary-audit",
                ])
            calls = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual([c["threads"] for c in calls], [1, 1, 4])

    def test_reg_06_t1_e2_and_t1_e3_invariance_comparison(self):
        with tempfile.TemporaryDirectory(prefix="vainest_reg_inv_") as td_str:
            td = Path(td_str)
            # Mock solver packs T1_D2 / T1_E2 (4 sets) or T1_B3 / T1_E3 (4 sets),
            # and intentionally drops a set when input coordinates are shifted/rotated if FAIL_INV=1.
            solver = self._write_mock_solver(
                td,
                """
import json, os, sys
if len(sys.argv) < 3:
    print("usage: solver in out [--time S] [--seed K] [--threads T] [--quiet]")
    sys.exit(1)
inp = json.load(open(sys.argv[1], encoding="utf-8"))
pieces = inp["pieces"]
def fmt_v(pts):
    return [[round(p[0], 9), round(p[1], 9)] for p in pts]

# Serialize with >=9 decimals
def ser(obj):
    if isinstance(obj, dict):
        return "{" + ", ".join(
            f"{json.dumps(k)}: {ser(v)}" for k, v in obj.items()
        ) + "}"
    if isinstance(obj, list):
        return "[" + ", ".join(ser(e) for e in obj) + "]"
    if isinstance(obj, float):
        return f"{obj:.9f}"
    return json.dumps(obj)

placements = []
fail_inv = os.environ.get("MOCK_FAIL_INV") == "1"
if len(pieces) == 1 and pieces[0]["id"] in ("L", "L_rot"):
    verts = pieces[0]["vertices"]
    is_rot = pieces[0]["id"] == "L_rot"
    cnt = 5 if (fail_inv and is_rot) else 4
    slots = [(0.0, 0.0), (150.0, 0.0), (300.0, 0.0), (0.0, 150.0), (150.0, 150.0)]
    minx = min(p[0] for p in verts)
    miny = min(p[1] for p in verts)
    for s in range(1, cnt + 1):
        sx, sy = slots[s - 1]
        dx = sx - minx
        dy = sy - miny
        placements.append({"set_id": s, "piece_id": pieces[0]["id"], "vertices": [[float(x + dx), float(y + dy)] for x, y in verts]})
else:
    # T1_D2 / T1_E2: place 4 (or 5 when failing invariance) valid sets cleanly spaced in 800x400
    is_shifted = abs(pieces[0]["vertices"][0][0]) > 100.0
    cnt = 5 if (fail_inv and is_shifted) else 4
    slots = [(0.0, 0.0), (0.0, 95.0), (0.0, 190.0), (0.0, 285.0), (360.0, 0.0)]
    for s in range(1, cnt + 1):
        bx, y0 = slots[s - 1]
        for p in pieces:
            pid = p["id"]
            if pid == "t1":
                v = p["vertices"]
                dx, dy = bx - min(pt[0] for pt in v), y0 - min(pt[1] for pt in v)
                placements.append({"set_id": s, "piece_id": pid, "vertices": [[float(x + dx), float(y + dy)] for x, y in v]})
            elif pid == "t2":
                v = p["vertices"]
                for xoff in (bx + 100.0, bx + 170.0):
                    dx, dy = xoff - min(pt[0] for pt in v), y0 - min(pt[1] for pt in v)
                    placements.append({"set_id": s, "piece_id": pid, "vertices": [[float(x + dx), float(y + dy)] for x, y in v]})
            elif pid == "t3":
                for xoff in (bx + 250.0, bx + 280.0, bx + 310.0):
                    placements.append({"set_id": s, "piece_id": pid, "center": [float(xoff), float(y0 + 15.0)]})

open(sys.argv[2], "w", encoding="utf-8").write(ser({"placements": placements}))
""",
            )
            for case_id in ("T1_E2", "T1_E3"):
                buf = io.StringIO()
                os.environ["MOCK_FAIL_INV"] = "0"
                try:
                    with contextlib.redirect_stdout(buf):
                        rc_pass = run_e2e_main([
                            "--solver", solver, "--tier", "1", "--case", case_id, "--threads", "4", "--skip-binary-audit",
                        ])
                finally:
                    os.environ.pop("MOCK_FAIL_INV", None)
                self.assertEqual(rc_pass, 0, f"{case_id} should pass invariance: {buf.getvalue()}")

                buf_fail = io.StringIO()
                os.environ["MOCK_FAIL_INV"] = "1"
                try:
                    with contextlib.redirect_stdout(buf_fail):
                        rc_fail = run_e2e_main([
                            "--solver", solver, "--tier", "1", "--case", case_id, "--skip-binary-audit",
                        ])
                finally:
                    os.environ.pop("MOCK_FAIL_INV", None)
                self.assertEqual(rc_fail, 1, f"{case_id} must fail when n != ref n: {buf_fail.getvalue()}")
                self.assertIn("invariance mismatch", buf_fail.getvalue())

    def test_reg_07_probe_flags_help_fallback(self):
        with tempfile.TemporaryDirectory(prefix="vainest_reg_help_") as td_str:
            td = Path(td_str)
            solver = self._write_mock_solver(
                td,
                """
import sys
if "--help" in sys.argv:
    print("usage: solver in out --time S --threads T")
sys.exit(1)
""",
            )
            info = probe_solver_flags(solver)
            self.assertTrue(info["exists"])
            self.assertTrue(info["supports_threads"])
            self.assertTrue(info["supports_time"])


if __name__ == "__main__":
    unittest.main()
