#!/usr/bin/env python3
"""Checker độc lập cho bài toán xếp sơ đồ cắt vải (IT Hackathon 2026).

Cài đặt lại đúng theo đặc tả trong đề (BTC chưa công bố checker chính thức):
  * Mỗi mảnh nộp phải là bản sao cứng (xoay + dời, không lật) của mảnh đầu vào:
    tìm phép xoay + dời khớp nhất bằng trung bình đỉnh và phép quay số phức,
    mọi đỉnh lệch bản khớp <= EPS = 1e-6 mm.
  * Mảnh (bản khớp) nằm trọn trong [-EPS, L+EPS] x [-EPS, W+EPS].
  * Khoảng cách Euclid giữa hai mảnh bất kỳ >= g - EPS (g = 1 mm).
  * Mỗi set_id phải đủ mọi loại mảnh với đúng quantity.

Báo hai cách tính n vì đề có hai câu chưa thống nhất:
  * n_strict : có bất kỳ lỗi nào thì n = 0 (câu "chỉ một vi phạm khe là lời giải bị tính n = 0").
  * n_lenient: trừ các bộ có mảnh vi phạm (câu "số bộ sau khi đã trừ các bộ bị vi phạm").
Solver của nhóm luôn nhắm tới n_strict == n_lenient (không có lỗi nào).

Dùng:  python checker/check.py input.json output.json [--json]
"""
import argparse
import cmath
import json
import math
import sys
from collections import Counter, defaultdict

try:
    from shapely.geometry import Point, Polygon
    from shapely.strtree import STRtree
except ImportError:  # pragma: no cover
    sys.exit("Cần cài shapely: pip install shapely")

EPS = 1e-6
GAP = 1.0
DEFAULT_L = 6000.0
DEFAULT_W = 1500.0


def _reject_nonfinite(c):
    raise ValueError(f"Non-finite JSON constant: {c}")


def _is_finite_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _is_strict_int(x):
    return isinstance(x, int) and not isinstance(x, bool)


def _is_valid_id(x):
    return isinstance(x, str) or _is_strict_int(x)


def shoelace_area(v):
    s = 0.0
    for i in range(len(v)):
        x1, y1 = v[i]
        x2, y2 = v[(i + 1) % len(v)]
        s += x1 * y2 - x2 * y1
    return s / 2.0


def piece_area(p):
    if "radius" in p and p["radius"] is not None:
        return math.pi * p["radius"] ** 2
    return abs(shoelace_area(p["vertices"]))


def fit_rigid(src, dst):
    """Phép xoay + dời khớp nhất (bình phương tối thiểu) từ src sang dst.
    Trả về (danh sách đỉnh bản khớp, độ lệch lớn nhất)."""
    P = [complex(x, y) for x, y in src]
    Q = [complex(x, y) for x, y in dst]
    mp = sum(P) / len(P)
    mq = sum(Q) / len(Q)
    s = sum((q - mq) * (p - mp).conjugate() for p, q in zip(P, Q))
    rot = cmath.exp(1j * cmath.phase(s)) if abs(s) > 0 else 1.0
    fitted = [mq + rot * (p - mp) for p in P]
    dev = max(abs(f - q) for f, q in zip(fitted, Q))
    return [(f.real, f.imag) for f in fitted], dev


def _validate_input(inp):
    if not isinstance(inp, dict):
        raise ValueError("Input JSON phải là object")

    raw_L = inp.get("L")
    raw_W = inp.get("W")
    L = DEFAULT_L if raw_L is None else float(raw_L) if _is_finite_num(raw_L) else None
    W = DEFAULT_W if raw_W is None else float(raw_W) if _is_finite_num(raw_W) else None
    if L is None or L <= 0 or W is None or W <= 0:
        raise ValueError("Kích thước tấm vải L, W phải là số hữu hạn dương")

    pieces = inp.get("pieces")
    if not isinstance(pieces, list) or not pieces:
        raise ValueError("Input JSON thiếu danh sách pieces hợp lệ")

    types = {}
    need = Counter()
    a_set = 0.0
    for idx, p in enumerate(pieces):
        if not isinstance(p, dict):
            raise ValueError(f"Piece #{idx} không phải object")
        pid = p.get("id")
        if not _is_valid_id(pid):
            raise ValueError(f"Piece #{idx} có id không hợp lệ")
        if pid in types:
            raise ValueError(f"Piece id bị trùng: {pid}")
        qty = p.get("quantity")
        if not _is_strict_int(qty) or qty <= 0:
            raise ValueError(f"Piece '{pid}' có quantity không hợp lệ")

        has_rad = "radius" in p and p["radius"] is not None
        has_verts = "vertices" in p and p["vertices"] is not None
        if has_rad and has_verts:
            raise ValueError(f"Piece '{pid}' không được khai báo đồng thời cả radius và vertices")
        if has_rad:
            r = p["radius"]
            if not _is_finite_num(r) or r < 1:
                raise ValueError(f"Piece '{pid}' có radius không hợp lệ")
        elif has_verts:
            verts = p["vertices"]
            if not isinstance(verts, list) or len(verts) < 3:
                raise ValueError(f"Piece '{pid}' phải có ít nhất 3 đỉnh")
            for vi, pt in enumerate(verts):
                if (
                    not isinstance(pt, (list, tuple))
                    or len(pt) != 2
                    or not _is_finite_num(pt[0])
                    or not _is_finite_num(pt[1])
                ):
                    raise ValueError(f"Piece '{pid}' đỉnh #{vi} không hợp lệ")
            if abs(shoelace_area(verts)) <= 1e-12:
                raise ValueError(f"Piece '{pid}' có diện tích bằng 0")
        else:
            raise ValueError(f"Piece '{pid}' thiếu vertices hoặc radius")

        types[pid] = p
        need[pid] = qty
        a_set += piece_area(p) * qty

    return float(L), float(W), types, need, a_set


def check(inp, out):
    L, W, types, need, a_set = _validate_input(inp)
    total = L * W
    ub = int(total // a_set) if a_set > 0 else 0

    if not isinstance(out, dict) or "placements" not in out or not isinstance(out["placements"], list):
        return {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": total,
            "WA_lenient": total,
            "utilization": 0.0,
            "set_area": a_set,
            "upper_bound_by_area": ub,
            "pieces": 0,
            "min_gap": None,
            "errors": ["Output JSON phải là object chứa danh sách 'placements'"],
            "error_count": 1,
        }

    errors = []
    bad_sets = set()
    shapes = []  # (index, set_id, kind, geom, extra)
    placements = out["placements"]
    by_set = defaultdict(Counter)

    for idx, pl in enumerate(placements):
        if not isinstance(pl, dict):
            errors.append(f"#{idx}: phần tử placement không phải object")
            continue

        sid = pl.get("set_id")
        sid_valid = _is_strict_int(sid) and sid >= 0
        if not sid_valid:
            errors.append(f"#{idx}: set_id '{sid}' không phải số nguyên không âm hợp lệ")

        pid = pl.get("piece_id")
        pid_valid = _is_valid_id(pid)
        if not pid_valid or pid not in types:
            errors.append(f"#{idx}: piece_id '{pid}' không có trong đầu vào")
            if sid_valid:
                bad_sets.add(sid)
            continue

        if sid_valid:
            by_set[sid][pid] += 1

        t = types[pid]
        if "radius" in t and t["radius"] is not None:
            c = pl.get("center")
            if (
                not isinstance(c, (list, tuple))
                or len(c) != 2
                or not _is_finite_num(c[0])
                or not _is_finite_num(c[1])
            ):
                errors.append(f"#{idx} ({pid}, set {sid}): hình tròn thiếu center hợp lệ")
                if sid_valid:
                    bad_sets.add(sid)
                continue
            r = float(t["radius"])
            cx, cy = float(c[0]), float(c[1])
            if cx - r < -EPS or cy - r < -EPS or cx + r > L + EPS or cy + r > W + EPS:
                errors.append(f"#{idx} ({pid}, set {sid}): hình tròn ra ngoài tấm vải")
                if sid_valid:
                    bad_sets.add(sid)
            shapes.append((idx, sid if sid_valid else None, "c", Point(cx, cy), r))
        else:
            v = pl.get("vertices")
            if not isinstance(v, list) or len(v) != len(t["vertices"]):
                vlen = len(v) if isinstance(v, list) else 0
                errors.append(f"#{idx} ({pid}, set {sid}): số đỉnh {vlen} khác {len(t['vertices'])}")
                if sid_valid:
                    bad_sets.add(sid)
                continue
            bad_v = False
            pts = []
            for pt in v:
                if (
                    not isinstance(pt, (list, tuple))
                    or len(pt) != 2
                    or not _is_finite_num(pt[0])
                    or not _is_finite_num(pt[1])
                ):
                    bad_v = True
                    break
                pts.append((float(pt[0]), float(pt[1])))
            if bad_v:
                errors.append(f"#{idx} ({pid}, set {sid}): đỉnh có toạ độ không hợp lệ")
                if sid_valid:
                    bad_sets.add(sid)
                continue

            fitted, dev = fit_rigid(t["vertices"], pts)
            if not math.isfinite(dev) or dev > EPS:
                errors.append(f"#{idx} ({pid}, set {sid}): không phải bản sao cứng (lệch {dev:.3e} mm)")
                if sid_valid:
                    bad_sets.add(sid)
                continue
            xs = [p[0] for p in fitted]
            ys = [p[1] for p in fitted]
            if min(xs) < -EPS or min(ys) < -EPS or max(xs) > L + EPS or max(ys) > W + EPS:
                errors.append(f"#{idx} ({pid}, set {sid}): ra ngoài tấm vải")
                if sid_valid:
                    bad_sets.add(sid)
            shapes.append((idx, sid if sid_valid else None, "p", Polygon(fitted), None))

    # Kiểm tra khe cắt bằng STRtree (chỉ xét các cặp có bbox gần nhau)
    boxes = []
    for s in shapes:
        if s[2] == "c":
            x, y = s[3].x, s[3].y
            r = s[4]
            boxes.append(Polygon([(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]))
        else:
            boxes.append(s[3].envelope)
    tree = STRtree(boxes)
    min_gap = math.inf
    for i, s in enumerate(shapes):
        query = boxes[i].buffer(GAP + 1e-3, join_style=2)
        for j in tree.query(query):
            j = int(j)
            if j <= i:
                continue
            o = shapes[j]
            if s[2] == "p" and o[2] == "p":
                d = s[3].distance(o[3])
            elif s[2] == "c" and o[2] == "c":
                d = s[3].distance(o[3]) - s[4] - o[4]
            elif s[2] == "c":
                d = -o[3].exterior.distance(s[3]) - s[4] if o[3].covers(s[3]) else o[3].distance(s[3]) - s[4]
            else:
                d = -s[3].exterior.distance(o[3]) - o[4] if s[3].covers(o[3]) else s[3].distance(o[3]) - o[4]
            min_gap = min(min_gap, d)
            if d < GAP - EPS:
                errors.append(
                    f"#{s[0]} (set {s[1]}) và #{o[0]} (set {o[1]}): khoảng cách {max(d, 0):.6f} < {GAP} mm")
                if s[1] is not None:
                    bad_sets.add(s[1])
                if o[1] is not None:
                    bad_sets.add(o[1])

    # Kiểm tra đủ bộ
    for sid, cnt in by_set.items():
        if cnt != need:
            errors.append(f"set {sid}: không đủ/thừa mảnh")
            bad_sets.add(sid)

    n_all = len(by_set)
    n_lenient = len([s for s in by_set if s not in bad_sets])
    valid = not errors
    n_strict = n_all if valid else 0
    return {
        "valid": valid,
        "n": n_strict,
        "n_lenient": n_lenient,
        "WA": total - n_strict * a_set,
        "WA_lenient": total - n_lenient * a_set,
        "utilization": n_strict * a_set / total,
        "set_area": a_set,
        "upper_bound_by_area": ub,
        "pieces": len(placements),
        "min_gap": None if min_gap == math.inf else round(min_gap, 6),
        "errors": errors[:50],
        "error_count": len(errors),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("--json", action="store_true", help="in kết quả dạng JSON")
    a = ap.parse_args()
    try:
        with open(a.input, encoding="utf-8-sig") as f:
            inp = json.load(f, parse_constant=_reject_nonfinite)
        with open(a.output, encoding="utf-8-sig") as f:
            out = json.load(f, parse_constant=_reject_nonfinite)
        r = check(inp, out)
    except Exception as exc:
        r = {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": None,
            "WA_lenient": None,
            "utilization": 0.0,
            "set_area": None,
            "upper_bound_by_area": None,
            "pieces": 0,
            "min_gap": None,
            "errors": [str(exc)],
            "error_count": 1,
        }
    if a.json:
        print(json.dumps(r, ensure_ascii=False))
    else:
        print(f"Hợp lệ        : {r['valid']}")
        print(f"n (số bộ)     : {r['n']}  (cận trên theo diện tích: {r['upper_bound_by_area']})")
        if r["WA"] is not None:
            print(f"WA            : {r['WA']:.4f} mm²")
        print(f"Tỉ lệ sử dụng : {r['utilization'] * 100:.3f} %")
        print(f"Khe nhỏ nhất  : {r['min_gap']} mm")
        if r["errors"]:
            print(f"Lỗi ({r['error_count']}):")
            for e in r["errors"]:
                print("  -", e)
    sys.exit(0 if r["valid"] else 1)


if __name__ == "__main__":
    main()
