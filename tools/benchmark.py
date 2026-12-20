#!/usr/bin/env python3
"""Chạy solver trên nhiều file, kiểm tra bằng checker, tổng hợp CSV.

Dùng: python tools/benchmark.py --data path/to/train --count 40 --step 25 --time 20 --jobs 2
"""
import argparse
import concurrent.futures as cf
import csv
import json
import os
import subprocess
import sys
import tempfile
import time
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "checker"))
from check import check  # noqa: E402

BIN = os.path.join(ROOT, "solver", "nester.exe" if os.name == "nt" else "nester")
if not os.path.isfile(BIN):
    BIN = os.path.join(ROOT, "solver", "nester")


def run_one(path, tlim, extra, display_name=None):
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tf:
        out = tf.name
    t0 = time.time()
    p = subprocess.run([BIN, path, out, "--time", str(tlim)] + extra, capture_output=True, text=True)
    wall = time.time() - t0
    stderr_lines = [ln for ln in p.stderr.strip().splitlines() if ln.strip()]
    stats = json.loads(stderr_lines[-1]) if stderr_lines else {"evals": 0}
    with open(path, encoding="utf-8") as fi:
        inp = json.load(fi)
    with open(out, encoding="utf-8") as fo:
        sol = json.load(fo)
    res = check(inp, sol)
    os.unlink(out)
    return {
        "file": display_name or os.path.basename(path), "valid": res["valid"], "n": res["n"],
        "ub": res["upper_bound_by_area"], "WA": round(res["WA"], 4), "util": round(res["utilization"], 5),
        "min_gap": res["min_gap"], "time_s": round(wall, 2), "evals": stats.get("evals", 0),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="Thư mục chứa *.json hoặc file .zip chứa train/*.json")
    ap.add_argument("--count", type=int, default=20)
    ap.add_argument("--step", type=int, default=50)
    ap.add_argument("--time", type=float, default=20)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--csv", default=os.path.join(ROOT, "results", "benchmark.csv"))
    ap.add_argument("extra", nargs="*", help="tham số thêm cho solver, sau dấu --")
    a = ap.parse_args()

    tmp_dir = None
    work_items = []
    if os.path.isfile(a.data) and a.data.lower().endswith(".zip"):
        tmp_dir = tempfile.TemporaryDirectory(prefix="vainest_bench_")
        with zipfile.ZipFile(a.data) as zf:
            members = sorted(
                m for m in zf.namelist()
                if m.endswith(".json") and "/train/" in m.replace("\\", "/")
            )[::a.step][:a.count]
            for m in members:
                base = os.path.basename(m)
                dst = os.path.join(tmp_dir.name, base)
                with open(dst, "wb") as f_out:
                    f_out.write(zf.read(m))
                work_items.append((dst, base))
    else:
        files = sorted(f for f in os.listdir(a.data) if f.endswith(".json"))[::a.step][:a.count]
        work_items = [(os.path.join(a.data, f), f) for f in files]

    rows = []
    try:
        with cf.ThreadPoolExecutor(a.jobs) as ex:
            futs = {ex.submit(run_one, p, a.time, a.extra, name): name for p, name in work_items}
            for fu in cf.as_completed(futs):
                r = fu.result()
                rows.append(r)
                print(f"{r['file']}: valid={r['valid']} n={r['n']}/{r['ub']} util={r['util']:.4f} t={r['time_s']}s", flush=True)
    finally:
        if tmp_dir is not None:
            tmp_dir.cleanup()
    rows.sort(key=lambda r: r["file"])
    os.makedirs(os.path.dirname(a.csv), exist_ok=True)
    with open(a.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    nv = sum(r["valid"] for r in rows)
    print(f"\nHợp lệ: {nv}/{len(rows)} | util TB: {sum(r['util'] for r in rows) / len(rows):.4f} | "
          f"n/ub TB: {sum(r['n'] / r['ub'] for r in rows) / len(rows):.4f} | "
          f"tổng WA: {sum(r['WA'] for r in rows):.1f} | thời gian TB: {sum(r['time_s'] for r in rows) / len(rows):.1f}s")


if __name__ == "__main__":
    main()
