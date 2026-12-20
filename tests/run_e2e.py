"""Opaque-box E2E test runner for IT Hackathon 2026 2D Fabric-Cutting Nesting Solver."""

from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple
import unittest

TESTS_DIR = Path(__file__).resolve().parent
VAINEST_ROOT = TESTS_DIR.parent
if str(VAINEST_ROOT) not in sys.path:
    sys.path.insert(0, str(VAINEST_ROOT))

from tests.fairness import (
    audit_solver_binary,
    probe_solver_flags,
    run_with_fairness_checks,
)
from tests.fixtures import get_case_input
from tests.suites import SPECS_BY_ID, TestCaseSpec, get_specs_for_tier
from tests.validator import validate_input, validate_output


def _rename_piece_ids(inp_dict: Dict[str, Any]) -> Dict[str, Any]:
    renamed = copy.deepcopy(inp_dict)
    for idx, p in enumerate(renamed.get("pieces", [])):
        p["id"] = f"r_{idx:03d}"
    return renamed


def _run_single_invocation(
    solver_path: str,
    inp_dict: Dict[str, Any],
    time_budget: float,
    hard_timeout: float,
    seed: int,
    threads: Optional[int],
    supports_threads: bool,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    eff_threads = threads if (threads is not None and supports_threads) else None
    run = run_with_fairness_checks(
        solver_path=solver_path,
        inp_dict=inp_dict,
        time_budget=time_budget,
        hard_timeout=hard_timeout,
        seed=seed,
        threads=eff_threads,
        quiet=True,
    )

    if run["timed_out"]:
        val = validate_output(inp_dict, '{"placements": []}', runtime_s=run["runtime_s"], max_runtime_s=hard_timeout)
        val["valid"] = False
        val["n"] = 0
        val["errors"] = list(val["errors"]) + ["process timed out"]
        val["error_count"] = len(val["errors"])
        return run, val

    if run["returncode"] != 0 or run["raw_output"] is None:
        _, _, meta = validate_input(inp_dict)
        L = float(meta.get("L", 6000.0))
        W = float(meta.get("W", 1500.0))
        val = {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": L * W,
            "WA_lenient": L * W,
            "utilization": 0.0,
            "set_area": meta.get("set_area", 0.0),
            "upper_bound_by_area": meta.get("upper_bound_by_area", 0),
            "pieces": 0,
            "min_gap": None,
            "max_vertex_dev": 0.0,
            "runtime_s": run["runtime_s"],
            "errors": [
                f"solver exited with rc={run['returncode']} (raw_output_present={run['raw_output'] is not None})"
            ],
            "error_count": 1,
        }
        return run, val

    val = validate_output(
        inp_dict,
        run["raw_output"],
        runtime_s=run["runtime_s"],
        max_runtime_s=hard_timeout,
        require_9_decimals=True,
    )
    return run, val


def _evaluate_spec(
    spec: TestCaseSpec,
    solver_path: str,
    supports_threads: bool,
    binary_fair: bool,
    args: argparse.Namespace,
) -> Dict[str, Any]:
    zip_p = Path(args.zip) if args.zip else None
    train_p = Path(args.train_dir) if args.train_dir else None
    inp = get_case_input(spec.case_id, zip_path=zip_p, train_dir=train_p)

    if spec.special_mode == "deadline":
        time_budget = spec.default_time
    else:
        time_budget = float(args.time) if args.time is not None else spec.default_time
    hard_timeout = min(float(args.timeout), 120.0)
    seed = int(args.seed) if args.seed is not None else spec.seed
    if spec.special_mode in (
        "determinism",
        "threads_and_seed",
        "anon_invariance",
        "shift_invariance",
        "rot_invariance",
    ):
        threads = spec.threads
    else:
        threads = int(args.threads) if args.threads is not None else spec.threads

    extra_notes: List[str] = []
    gate_failures: List[str] = []

    run, val = _run_single_invocation(
        solver_path, inp, time_budget, hard_timeout, seed, threads, supports_threads
    )

    if spec.special_mode == "anon_invariance":
        renamed_inp = _rename_piece_ids(inp)
        run2, val2 = _run_single_invocation(
            solver_path, renamed_inp, time_budget, hard_timeout, seed, threads, supports_threads
        )
        if not val2["valid"]:
            gate_failures.append(f"renamed-id run invalid: {val2['errors'][:2]}")
        elif val["valid"] and (val["n"] != val2["n"] or abs(val["WA"] - val2["WA"]) > 1e-6):
            gate_failures.append(
                f"anonymization invariance mismatch: orig n={val['n']} vs renamed n={val2['n']}"
            )
        else:
            extra_notes.append(f"anon_id_inv(n={val['n']}=={val2['n']})")
        if not run2["fairness_ok"]:
            gate_failures.extend(run2["fairness_errors"])

    elif spec.special_mode in ("shift_invariance", "rot_invariance"):
        ref_id = "T1_D2" if spec.special_mode == "shift_invariance" else "T1_B3"
        wa_tol = 1e-2 if spec.special_mode == "rot_invariance" else 1e-6
        ref_inp = get_case_input(ref_id, zip_path=zip_p, train_dir=train_p)
        run_ref, val_ref = _run_single_invocation(
            solver_path, ref_inp, time_budget, hard_timeout, seed, threads, supports_threads
        )
        if not val_ref["valid"]:
            gate_failures.append(f"reference {ref_id} run invalid: {val_ref['errors'][:2]}")
        elif val["valid"] and (val["n"] != val_ref["n"] or abs(val["WA"] - val_ref["WA"]) > wa_tol):
            gate_failures.append(
                f"{spec.special_mode} mismatch vs {ref_id}: n={val['n']} (WA={val['WA']:.4f}) vs ref n={val_ref['n']} (WA={val_ref['WA']:.4f})"
            )
        else:
            extra_notes.append(f"{spec.special_mode}_vs_{ref_id}(n={val['n']}=={val_ref['n']})")
        if not run_ref["fairness_ok"]:
            gate_failures.extend(run_ref["fairness_errors"])

    elif spec.special_mode == "determinism":
        run2, val2 = _run_single_invocation(
            solver_path, inp, time_budget, hard_timeout, seed, threads, supports_threads
        )
        if not val2["valid"]:
            gate_failures.append(f"repeat run invalid: {val2['errors'][:2]}")
        elif val["valid"] and (val["n"] != val2["n"] or abs(val["WA"] - val2["WA"]) > 1e-6):
            gate_failures.append(
                f"non-deterministic single-thread result: n1={val['n']} vs n2={val2['n']}"
            )
        else:
            extra_notes.append(f"det_ok(n={val['n']})")
        if not run2["fairness_ok"]:
            gate_failures.extend(run2["fairness_errors"])

    elif spec.special_mode == "cli_and_audit":
        if not binary_fair and not args.skip_binary_audit:
            gate_failures.append("binary fairness audit failed")
        with tempfile.TemporaryDirectory(prefix="vainest_badcli_") as td:
            bad_in = str(Path(td) / "does_not_exist.json")
            bad_out = str(Path(td) / "out.json")
            try:
                rc_bad = subprocess.run(
                    [solver_path, bad_in, bad_out], capture_output=True, text=True, timeout=10.0
                ).returncode
                if rc_bad == 0:
                    gate_failures.append("missing input file returned exit code 0 (expected non-zero)")
                else:
                    extra_notes.append(f"missing_in_rc={rc_bad}")
            except subprocess.TimeoutExpired:
                gate_failures.append("missing input file probe timed out after 10.0s")

    elif spec.special_mode == "deadline":
        # Check tight 3s run wall time AND a 10s run (ignoring args.time override)
        if run["runtime_s"] > time_budget + 3.0:
            gate_failures.append(
                f"deadline overrun on {time_budget}s run: {run['runtime_s']:.2f}s"
            )
        t2_budget = 10.0 if hard_timeout >= 11.0 else max(1.0, hard_timeout - 1.0)
        run2, val2 = _run_single_invocation(
            solver_path, inp, t2_budget, hard_timeout, seed, threads, supports_threads
        )
        if not val2["valid"]:
            gate_failures.append(f"{t2_budget}s run invalid: {val2['errors'][:2]}")
        if run2["runtime_s"] > t2_budget + 3.0:
            gate_failures.append(
                f"deadline overrun on {t2_budget}s run: {run2['runtime_s']:.2f}s"
            )
        if not run2["fairness_ok"]:
            gate_failures.extend(run2["fairness_errors"])
        extra_notes.append(f"t1={run['runtime_s']:.2f}s,t2={run2['runtime_s']:.2f}s")

    elif spec.special_mode == "threads_and_seed":
        run2, val2 = _run_single_invocation(
            solver_path, inp, time_budget, hard_timeout, seed, threads, supports_threads
        )
        if not val2["valid"]:
            gate_failures.append(f"seed repeat invalid: {val2['errors'][:2]}")
        elif val["valid"] and (val["n"] != val2["n"] or abs(val["WA"] - val2["WA"]) > 1e-6):
            gate_failures.append(
                f"seed determinism failed: n1={val['n']} vs n2={val2['n']}"
            )
        if not run2["fairness_ok"]:
            gate_failures.extend(run2["fairness_errors"])
        if supports_threads:
            mt_threads = max(2, int(args.threads)) if args.threads is not None else 4
            run_mt, val_mt = _run_single_invocation(
                solver_path, inp, time_budget, hard_timeout, seed, mt_threads, supports_threads
            )
            if not val_mt["valid"]:
                gate_failures.append(f"threads={mt_threads} invalid: {val_mt['errors'][:2]}")
            elif run_mt["runtime_s"] > time_budget + 3.0:
                gate_failures.append(f"threads={mt_threads} wall overrun: {run_mt['runtime_s']:.2f}s")
            if not run_mt["fairness_ok"]:
                gate_failures.extend(run_mt["fairness_errors"])
            extra_notes.append(f"mt_n={val_mt['n']}(t={mt_threads})")

    # Gate checks
    if not val["valid"]:
        gate_failures.extend(val["errors"][:3])
    if not run["fairness_ok"]:
        gate_failures.extend(run["fairness_errors"])
    if not binary_fair and not args.skip_binary_audit:
        gate_failures.append("binary fairness audit failed")
    if spec.exact_n is not None and val["n"] != spec.exact_n:
        gate_failures.append(f"expected exact n={spec.exact_n}, got n={val['n']}")
    elif spec.min_n is not None and val["n"] < spec.min_n:
        gate_failures.append(f"expected n>={spec.min_n}, got n={val['n']}")

    passed = len(gate_failures) == 0
    return {
        "case_id": spec.case_id,
        "tier": spec.tier,
        "group": spec.group,
        "features": list(spec.features),
        "description": spec.description,
        "passed": passed,
        "valid": val["valid"],
        "n": val["n"],
        "ub": val["upper_bound_by_area"],
        "WA": val["WA"],
        "utilization": val["utilization"],
        "min_gap": val["min_gap"],
        "max_vertex_dev": val["max_vertex_dev"],
        "runtime_s": run["runtime_s"],
        "fairness_ok": run["fairness_ok"] and (binary_fair or args.skip_binary_audit),
        "errors": gate_failures,
        "notes": extra_notes,
        "baseline": spec.baseline,
    }


def _run_self_tests() -> int:
    suite = unittest.defaultTestLoader.discover(
        start_dir=str(TESTS_DIR),
        pattern="self_test.py",
    )
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Opaque-box 4-tier E2E test runner for IT Hackathon 2026 nesting solver"
    )
    parser.add_argument("--self-test", action="store_true", help="Run validator/fairness self-tests")
    parser.add_argument(
        "--tier",
        choices=("1", "2", "3", "4", "all"),
        default="all",
        help="Tier to execute (default: all)",
    )
    parser.add_argument("--case", default=None, help="Run a single case_id (e.g. set_000000 or T1_B2)")
    parser.add_argument(
        "--solver",
        default=str(VAINEST_ROOT / "solver" / ("nester.exe" if sys.platform == "win32" else "nester")),
        help="Path to solver executable",
    )
    parser.add_argument("--time", type=float, default=None, help="Override --time budget (seconds)")
    parser.add_argument("--timeout", type=float, default=120.0, help="Hard per-case wall timeout (<=120s)")
    parser.add_argument("--seed", type=int, default=None, help="Override solver --seed")
    parser.add_argument("--threads", type=int, default=None, help="Explicitly pass --threads N")
    parser.add_argument("--zip", default=None, help="Path to ITHackathon-main.zip")
    parser.add_argument("--train-dir", default=None, help="Path to extracted train/ JSON directory")
    parser.add_argument("--json-report", default=None, help="Write full JSON report to this path")
    parser.add_argument(
        "--skip-binary-audit",
        action="store_true",
        help="Skip PE/ELF import & string audit (for non-binary test wrappers)",
    )
    args = parser.parse_args(argv)

    if args.self_test:
        rc = _run_self_tests()
        raw_argv = argv if argv is not None else sys.argv[1:]
        has_tier_flag = any(a == "--tier" or a.startswith("--tier=") for a in raw_argv)
        if args.case is None and not has_tier_flag:
            return rc
        if rc != 0:
            return rc

    solver_path = str(Path(args.solver).resolve())
    if not Path(solver_path).is_file():
        print(f"ERROR: solver executable not found: {solver_path}", file=sys.stderr)
        return 2

    if args.skip_binary_audit:
        bin_audit = {"fair": True, "format": "skipped", "errors": []}
    else:
        bin_audit = audit_solver_binary(solver_path)
    binary_fair = bool(bin_audit["fair"])
    flags_info = probe_solver_flags(solver_path)
    supports_threads = bool(flags_info.get("supports_threads", False)) or (args.threads is not None)

    print(
        f"Binary Audit ({bin_audit.get('format')}): fair={binary_fair} | "
        f"supports_threads={flags_info.get('supports_threads', False)}"
    )
    if not binary_fair:
        print(f"  Binary audit errors: {bin_audit['errors']}")

    if args.case is not None:
        if args.case not in SPECS_BY_ID:
            print(f"ERROR: unknown case_id {args.case!r}", file=sys.stderr)
            return 2
        specs = [SPECS_BY_ID[args.case]]
    else:
        specs = get_specs_for_tier(args.tier)

    header = (
        f"{'case_id':<12} | {'tier':>4} | {'valid':<5} | {'n/ub':>7} | "
        f"{'WA (mm^2)':>13} | {'util':>7} | {'min_gap':>9} | {'time_s':>7} | {'fair':<5} | status"
    )
    print(header)
    print("-" * len(header))

    results: List[Dict[str, Any]] = []
    for spec in specs:
        r = _evaluate_spec(spec, solver_path, supports_threads, binary_fair, args)
        results.append(r)
        gap_str = f"{r['min_gap']:.6f}" if r["min_gap"] is not None else "N/A"
        status = "PASS" if r["passed"] else f"FAIL: {'; '.join(r['errors'][:2])}"
        print(
            f"{r['case_id']:<12} | {r['tier']:>4} | {str(r['valid']):<5} | "
            f"{r['n']:>3}/{r['ub']:<3} | {r['WA']:>13.4f} | {r['utilization']*100:>6.2f}% | "
            f"{gap_str:>9} | {r['runtime_s']:>6.2f}s | {str(r['fairness_ok']):<5} | {status}"
        )

    # Explicit set_000000 baseline comparison
    for r in results:
        if r["case_id"] == "set_000000":
            print("\n--- Baseline Comparison: set_000000.json ---")
            print("  Baseline: n=28/35, util=78.067%, WA=1974007.2957 mm^2")
            print(
                f"  Measured: n={r['n']}/{r['ub']}, util={r['utilization']*100:.3f}%, "
                f"WA={r['WA']:.4f} mm^2, runtime={r['runtime_s']:.2f}s, valid={r['valid']}"
            )

    passed_cnt = sum(1 for r in results if r["passed"])
    valid_cnt = sum(1 for r in results if r["valid"])
    mean_util = (sum(r["utilization"] for r in results) / len(results) * 100.0) if results else 0.0
    total_wa = sum(r["WA"] for r in results)
    max_rt = max((r["runtime_s"] for r in results), default=0.0)

    print(
        f"\nSummary: passed={passed_cnt}/{len(results)}, valid={valid_cnt}/{len(results)}, "
        f"mean_util={mean_util:.3f}%, total_WA={total_wa:.2f}, max_runtime={max_rt:.2f}s"
    )

    if args.json_report:
        report_path = Path(args.json_report)
        report_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "solver": solver_path,
            "binary_audit": bin_audit,
            "summary": {
                "total": len(results),
                "passed": passed_cnt,
                "valid": valid_cnt,
                "mean_utilization": mean_util / 100.0,
                "total_WA": total_wa,
                "max_runtime_s": max_rt,
            },
            "results": results,
        }
        report_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"Wrote JSON report: {report_path}")

    return 0 if passed_cnt == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
