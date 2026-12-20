"""Independent double-precision vector geometry validator for IT Hackathon 2026."""

from __future__ import annotations

import cmath
from collections import Counter, defaultdict
import json
import math
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from shapely import STRtree, box as shapely_box
from shapely.geometry import Point, Polygon

DEFAULT_L: float = 6000.0
DEFAULT_W: float = 1500.0
EPS: float = 1e-6
GAP: float = 1.0
MIN_DECIMALS: int = 9

MAX_PIECE_TYPES: int = 30
MAX_PIECES_PER_SET: int = 40
MIN_VERTICES: int = 3
MAX_VERTICES: int = 256
MAX_INPUT_DECIMALS: int = 6

# Precompiled JSON token regex for raw coordinate decimal precision auditing.
_JSON_TOKEN_RE = re.compile(
    r'\s*(?:'
    r'(?P<STRING>"(?:\\.|[^"\\])*")'
    r'|(?P<NUMBER>-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?)'
    r'|(?P<PUNCT>[{}\[\]:,])'
    r'|(?P<LITERAL>true|false|null)'
    r')'
)


def _is_finite_number(val: Any) -> bool:
    return (
        isinstance(val, (int, float))
        and not isinstance(val, bool)
        and math.isfinite(float(val))
    )


def _check_max_decimals(val: float, max_decimals: int) -> bool:
    if isinstance(val, int) and not isinstance(val, bool):
        return True
    f = float(val)
    if not math.isfinite(f):
        return False
    return abs(f - round(f, max_decimals)) <= 1e-9


def _shoelace_signed(pts: Sequence[Sequence[float]]) -> float:
    n = len(pts)
    s = 0.0
    for i in range(n):
        x1, y1 = float(pts[i][0]), float(pts[i][1])
        x2, y2 = float(pts[(i + 1) % n][0]), float(pts[(i + 1) % n][1])
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _check_recursive_finite(obj: Any, path: str = "$") -> List[str]:
    errs: List[str] = []
    stack: List[Tuple[Any, str]] = [(obj, path)]
    while stack:
        cur, p = stack.pop()
        if isinstance(cur, float):
            if not math.isfinite(cur):
                errs.append(f"non-finite float at {p}: {cur}")
        elif isinstance(cur, dict):
            for k, v in cur.items():
                stack.append((v, f"{p}.{k}"))
        elif isinstance(cur, (list, tuple)):
            for idx, v in enumerate(cur):
                stack.append((v, f"{p}[{idx}]"))
        if len(errs) >= 10:
            break
    return errs


def _count_decimal_places(num_str: str) -> int:
    if "e" in num_str or "E" in num_str:
        mant, exp_str = re.split(r"[eE]", num_str, maxsplit=1)
        try:
            exp_val = int(exp_str)
        except ValueError:
            return 0
        frac_len = len(mant.split(".", 1)[1]) if "." in mant else 0
        return max(0, frac_len - exp_val)
    if "." in num_str:
        return len(num_str.split(".", 1)[1])
    return 0


def parse_and_check_precision(
    raw_text: Union[str, bytes],
    min_decimals: int = MIN_DECIMALS,
) -> Tuple[Optional[Any], List[str]]:
    """Parse JSON rejecting NaN/Infinity and verify >= min_decimals on placement coordinates."""
    if isinstance(raw_text, bytes):
        try:
            text = raw_text.decode("utf-8")
        except UnicodeDecodeError as exc:
            return None, [f"invalid UTF-8 output: {exc}"]
    elif isinstance(raw_text, str):
        text = raw_text
    else:
        return None, [f"expected str/bytes output, got {type(raw_text).__name__}"]

    def _reject_constant(const_str: str) -> Any:
        raise ValueError(f"forbidden non-finite JSON constant: {const_str}")

    try:
        parsed = json.loads(text, parse_constant=_reject_constant)
    except (json.JSONDecodeError, ValueError) as exc:
        return None, [f"invalid JSON: {exc}"]

    errors = _check_recursive_finite(parsed)
    if errors:
        return parsed, errors

    if min_decimals > 0:
        # Walk JSON tokens to inspect numeric tokens strictly inside placements[*].(vertices|center).
        # Stack items: ["obj", expect_key_bool, current_key] or ["arr", inherited_key]
        stack: List[List[Any]] = []
        bad_tokens: List[str] = []
        total_bad = 0

        for m in _JSON_TOKEN_RE.finditer(text):
            kind = m.lastgroup
            tok = m.group(kind)
            top = stack[-1] if stack else None

            if kind == "PUNCT":
                if tok == "{":
                    stack.append(["obj", True, None])
                elif tok == "}":
                    if stack:
                        stack.pop()
                elif tok == "[":
                    inherited_key = top[2] if (top and top[0] == "obj") else (top[1] if top else None)
                    stack.append(["arr", inherited_key])
                elif tok == "]":
                    if stack:
                        stack.pop()
                elif tok == ":":
                    if top and top[0] == "obj":
                        top[1] = False
                elif tok == ",":
                    if top and top[0] == "obj":
                        top[1] = True
                        top[2] = None
            elif kind == "STRING":
                if top and top[0] == "obj" and top[1] is True:
                    top[2] = json.loads(tok)
            elif kind == "NUMBER":
                in_coord_array = (
                    len(stack) >= 4
                    and stack[0][0] == "obj"
                    and stack[0][2] == "placements"
                    and stack[1][0] == "arr"
                    and stack[2][0] == "obj"
                    and stack[2][2] in ("vertices", "center")
                    and all(frame[0] == "arr" for frame in stack[3:])
                )
                if in_coord_array:
                    decs = _count_decimal_places(tok)
                    if decs < min_decimals:
                        total_bad += 1
                        if len(bad_tokens) < 5:
                            bad_tokens.append(f"{tok} ({decs} dec)")

        if total_bad > 0:
            errors.append(
                f"coordinate precision < {min_decimals} decimal places on {total_bad} token(s): "
                + ", ".join(bad_tokens)
            )

    return parsed, errors


def validate_input(inp_dict: Any) -> Tuple[bool, List[str], Dict[str, Any]]:
    """Validate input JSON structure against official IT Hackathon 2026 specification."""
    errors: List[str] = []
    if not isinstance(inp_dict, dict):
        return False, [f"input must be dict, got {type(inp_dict).__name__}"], {}

    L_raw = inp_dict["L"] if "L" in inp_dict else DEFAULT_L
    W_raw = inp_dict["W"] if "W" in inp_dict else DEFAULT_W

    if not _is_finite_number(L_raw) or float(L_raw) <= 0.0:
        errors.append(f"invalid sheet L: {L_raw!r}")
        L = 0.0
    else:
        L = float(L_raw)

    if not _is_finite_number(W_raw) or float(W_raw) <= 0.0:
        errors.append(f"invalid sheet W: {W_raw!r}")
        W = 0.0
    else:
        W = float(W_raw)

    pieces = inp_dict.get("pieces")
    if not isinstance(pieces, list):
        errors.append("missing or non-list 'pieces'")
        return False, errors, {"L": L, "W": W}

    if not (1 <= len(pieces) <= MAX_PIECE_TYPES):
        errors.append(f"piece types count {len(pieces)} outside [1, {MAX_PIECE_TYPES}]")

    seen_ids = set()
    total_qty = 0
    set_area = 0.0
    types_map: Dict[str, Dict[str, Any]] = {}
    need_counts: Counter = Counter()

    for idx, p in enumerate(pieces):
        if not isinstance(p, dict):
            errors.append(f"piece[{idx}] is not a dict")
            continue

        pid = p.get("id")
        if not isinstance(pid, str) or not pid:
            errors.append(f"piece[{idx}] invalid id: {pid!r}")
            continue
        if pid in seen_ids:
            errors.append(f"duplicate piece id: {pid!r}")
            continue
        seen_ids.add(pid)

        qty = p.get("quantity")
        if type(qty) is not int or qty < 1:
            errors.append(f"piece {pid!r} invalid quantity: {qty!r}")
            continue
        total_qty += qty
        need_counts[pid] = qty

        has_verts = "vertices" in p
        has_rad = "radius" in p
        if has_verts == has_rad:
            errors.append(f"piece {pid!r} must have exclusively 'vertices' or 'radius'")
            continue

        if has_rad:
            rad = p["radius"]
            if type(rad) is not int or rad < 1:
                errors.append(f"circle {pid!r} radius must be integer >= 1, got {rad!r}")
                continue
            area = math.pi * float(rad) * float(rad)
            set_area += area * qty
            types_map[pid] = {"kind": "circle", "radius": rad, "area": area, "quantity": qty}
        else:
            verts = p["vertices"]
            if not isinstance(verts, list) or not (MIN_VERTICES <= len(verts) <= MAX_VERTICES):
                vlen = len(verts) if isinstance(verts, list) else type(verts).__name__
                errors.append(
                    f"polygon {pid!r} vertex count {vlen} outside [{MIN_VERTICES}, {MAX_VERTICES}]"
                )
                continue

            pts: List[Tuple[float, float]] = []
            vert_ok = True
            for vi, pt in enumerate(verts):
                if not isinstance(pt, (list, tuple)) or len(pt) != 2:
                    errors.append(f"polygon {pid!r} vertex[{vi}] invalid shape: {pt!r}")
                    vert_ok = False
                    break
                vx, vy = pt[0], pt[1]
                if not _is_finite_number(vx) or not _is_finite_number(vy):
                    errors.append(f"polygon {pid!r} vertex[{vi}] non-finite: {pt!r}")
                    vert_ok = False
                    break
                fx, fy = float(vx), float(vy)
                if not _check_max_decimals(fx, MAX_INPUT_DECIMALS) or not _check_max_decimals(
                    fy, MAX_INPUT_DECIMALS
                ):
                    errors.append(
                        f"polygon {pid!r} vertex[{vi}] exceeds {MAX_INPUT_DECIMALS} decimal places: {pt!r}"
                    )
                    vert_ok = False
                    break
                pts.append((fx, fy))

            if not vert_ok:
                continue

            dup_adj = False
            for vi in range(len(pts)):
                x1, y1 = pts[vi]
                x2, y2 = pts[(vi + 1) % len(pts)]
                if math.hypot(x2 - x1, y2 - y1) <= 1e-9:
                    errors.append(f"polygon {pid!r} consecutive duplicate vertex at index {vi}")
                    dup_adj = True
                    break
            if dup_adj:
                continue

            signed_area = _shoelace_signed(pts)
            if signed_area <= 0.0:
                errors.append(f"polygon {pid!r} not strictly CCW (signed_area={signed_area:.6g})")
                continue

            poly = Polygon(pts)
            if not poly.is_valid or poly.area <= 0.0:
                errors.append(f"polygon {pid!r} is not a valid simple polygon (area={poly.area:.6g})")
                continue

            set_area += signed_area * qty
            types_map[pid] = {
                "kind": "polygon",
                "vertices": pts,
                "signed_area": signed_area,
                "area": signed_area,
                "quantity": qty,
            }

    if total_qty > MAX_PIECES_PER_SET:
        errors.append(f"total pieces per set {total_qty} exceeds {MAX_PIECES_PER_SET}")

    ub_n = int((L * W) // set_area) if (L > 0 and W > 0 and set_area > 0) else 0
    meta = {
        "L": L,
        "W": W,
        "num_types": len(pieces),
        "total_pieces_per_set": total_qty,
        "set_area": set_area,
        "upper_bound_by_area": ub_n,
        "types": types_map,
        "need_counts": need_counts,
    }
    return len(errors) == 0, errors, meta


def fit_rigid_so2(
    src_verts: Sequence[Tuple[float, float]],
    dst_verts: Sequence[Tuple[float, float]],
) -> Tuple[List[Tuple[float, float]], float, float, float, float, float]:
    """Compute least-squares proper rigid transform SO(2) + translation (no reflection/scaling)."""
    n = len(src_verts)
    P = [complex(x, y) for x, y in src_verts]
    Q = [complex(x, y) for x, y in dst_verts]
    mp = sum(P) / n
    mq = sum(Q) / n

    S = sum((q - mq) * (p - mp).conjugate() for p, q in zip(P, Q))
    theta = cmath.phase(S) if abs(S) > 0.0 else 0.0
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    det_r = cos_t * cos_t + sin_t * sin_t
    u = complex(cos_t, sin_t)

    fitted = [((mq + u * (p - mp)).real, (mq + u * (p - mp)).imag) for p in P]
    max_dev = max(math.hypot(fx - q.real, fy - q.imag) for (fx, fy), q in zip(fitted, Q))
    area_src = _shoelace_signed(src_verts)
    area_dst = _shoelace_signed(dst_verts)
    return fitted, max_dev, theta, det_r, area_src, area_dst


def _exact_shape_distance(a: Tuple[Any, ...], b: Tuple[Any, ...]) -> float:
    kind_a = a[0]
    kind_b = b[0]
    if kind_a == "poly" and kind_b == "poly":
        return float(a[2].distance(b[2]))
    if kind_a == "circle" and kind_b == "circle":
        return math.hypot(a[2] - b[2], a[3] - b[3]) - a[4] - b[4]
    if kind_a == "poly" and kind_b == "circle":
        poly: Polygon = a[2]
        pt = Point(b[2], b[3])
        r = b[4]
        return (-float(poly.exterior.distance(pt)) - r) if poly.covers(pt) else (
            float(poly.exterior.distance(pt)) - r
        )
    # circle vs poly
    poly = b[2]
    pt = Point(a[2], a[3])
    r = a[4]
    return (-float(poly.exterior.distance(pt)) - r) if poly.covers(pt) else (
        float(poly.exterior.distance(pt)) - r
    )


def validate_output(
    inp_dict: Dict[str, Any],
    out_obj_or_raw_text: Union[str, bytes, Dict[str, Any], Any],
    runtime_s: Optional[float] = None,
    max_runtime_s: float = 120.0,
    require_9_decimals: bool = True,
) -> Dict[str, Any]:
    """Independently validate a solver output (raw JSON text or parsed object) against inp_dict."""
    inp_ok, inp_errors, meta = validate_input(inp_dict)
    L = float(meta.get("L", DEFAULT_L))
    W = float(meta.get("W", DEFAULT_W))
    set_area = float(meta.get("set_area", 0.0))
    ub_n = int(meta.get("upper_bound_by_area", 0))

    if not inp_ok:
        return {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": L * W,
            "WA_lenient": L * W,
            "utilization": 0.0,
            "set_area": set_area,
            "upper_bound_by_area": ub_n,
            "pieces": 0,
            "min_gap": None,
            "max_vertex_dev": 0.0,
            "runtime_s": runtime_s,
            "errors": [f"invalid input fixture: {e}" for e in inp_errors],
            "error_count": len(inp_errors),
        }

    errors: List[str] = []
    if runtime_s is not None:
        if not _is_finite_number(runtime_s) or float(runtime_s) < 0.0:
            errors.append(f"invalid runtime_s: {runtime_s!r}")
        elif float(runtime_s) > max_runtime_s:
            errors.append(f"runtime {float(runtime_s):.3f}s exceeds limit {max_runtime_s:.3f}s")

    if isinstance(out_obj_or_raw_text, (str, bytes)):
        out_obj, parse_errs = parse_and_check_precision(
            out_obj_or_raw_text,
            min_decimals=MIN_DECIMALS if require_9_decimals else 0,
        )
        errors.extend(parse_errs)
        if out_obj is None and parse_errs:
            return {
                "valid": False,
                "n": 0,
                "n_lenient": 0,
                "WA": L * W,
                "WA_lenient": L * W,
                "utilization": 0.0,
                "set_area": set_area,
                "upper_bound_by_area": ub_n,
                "pieces": 0,
                "min_gap": None,
                "max_vertex_dev": 0.0,
                "runtime_s": runtime_s,
                "errors": errors,
                "error_count": len(errors),
            }
    else:
        out_obj = out_obj_or_raw_text
        errors.extend(_check_recursive_finite(out_obj))

    if not isinstance(out_obj, dict):
        errors.append(f"output root must be JSON object, got {type(out_obj).__name__}")
        return {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": L * W,
            "WA_lenient": L * W,
            "utilization": 0.0,
            "set_area": set_area,
            "upper_bound_by_area": ub_n,
            "pieces": 0,
            "min_gap": None,
            "max_vertex_dev": 0.0,
            "runtime_s": runtime_s,
            "errors": errors,
            "error_count": len(errors),
        }

    if "placements" not in out_obj or not isinstance(out_obj["placements"], list):
        errors.append("output JSON must contain list 'placements'")
        return {
            "valid": False,
            "n": 0,
            "n_lenient": 0,
            "WA": L * W,
            "WA_lenient": L * W,
            "utilization": 0.0,
            "set_area": set_area,
            "upper_bound_by_area": ub_n,
            "pieces": 0,
            "min_gap": None,
            "max_vertex_dev": 0.0,
            "runtime_s": runtime_s,
            "errors": errors,
            "error_count": len(errors),
        }

    placements = out_obj["placements"]
    types_map: Dict[str, Dict[str, Any]] = meta["types"]
    need_counts: Counter = meta["need_counts"]

    if len(placements) == 0:
        valid = len(errors) == 0
        return {
            "valid": valid,
            "n": 0,
            "n_lenient": 0,
            "WA": L * W,
            "WA_lenient": L * W,
            "utilization": 0.0,
            "set_area": set_area,
            "upper_bound_by_area": ub_n,
            "pieces": 0,
            "min_gap": None,
            "max_vertex_dev": 0.0,
            "runtime_s": runtime_s,
            "errors": errors,
            "error_count": len(errors),
        }

    by_set: Dict[int, List[str]] = defaultdict(list)
    bad_sets = set()
    shapes: List[Tuple[Any, ...]] = []
    bboxes = []
    max_vertex_dev = 0.0

    for idx, pl in enumerate(placements):
        if not isinstance(pl, dict):
            errors.append(f"placement[{idx}] is not a dict")
            continue

        sid = pl.get("set_id")
        if type(sid) is not int:
            errors.append(f"placement[{idx}] set_id must be int (not bool/float/str), got {sid!r}")
            continue

        pid = pl.get("piece_id")
        if not isinstance(pid, str) or pid not in types_map:
            errors.append(f"placement[{idx}] unknown piece_id: {pid!r}")
            bad_sets.add(sid)
            continue

        by_set[sid].append(pid)
        spec = types_map[pid]

        if spec["kind"] == "circle":
            if "vertices" in pl or "center" not in pl:
                errors.append(
                    f"set {sid} circle {pid!r} must contain 'center' and not 'vertices'"
                )
                bad_sets.add(sid)
                continue
            center = pl["center"]
            if not isinstance(center, (list, tuple)) or len(center) != 2:
                errors.append(f"set {sid} circle {pid!r} invalid center: {center!r}")
                bad_sets.add(sid)
                continue
            if not _is_finite_number(center[0]) or not _is_finite_number(center[1]):
                errors.append(f"set {sid} circle {pid!r} non-finite center: {center!r}")
                bad_sets.add(sid)
                continue

            cx, cy = float(center[0]), float(center[1])
            r = float(spec["radius"])
            if cx - r < -EPS or cx + r > L + EPS or cy - r < -EPS or cy + r > W + EPS:
                errors.append(
                    f"set {sid} circle {pid!r} out of sheet bounds [0,{L}]x[0,{W}] (c=({cx:.6f},{cy:.6f}), r={r})"
                )
                bad_sets.add(sid)

            shapes.append(("circle", sid, cx, cy, r, pid))
            bboxes.append(shapely_box(cx - r, cy - r, cx + r, cy + r))
        else:
            if "center" in pl or "vertices" not in pl:
                errors.append(
                    f"set {sid} polygon {pid!r} must contain 'vertices' and not 'center'"
                )
                bad_sets.add(sid)
                continue
            verts = pl["vertices"]
            src_verts = spec["vertices"]
            if not isinstance(verts, list) or len(verts) != len(src_verts):
                vlen = len(verts) if isinstance(verts, list) else type(verts).__name__
                errors.append(
                    f"set {sid} polygon {pid!r} vertex count {vlen} != {len(src_verts)}"
                )
                bad_sets.add(sid)
                continue

            dst_pts: List[Tuple[float, float]] = []
            pts_ok = True
            for vi, pt in enumerate(verts):
                if not isinstance(pt, (list, tuple)) or len(pt) != 2:
                    errors.append(f"set {sid} polygon {pid!r} vertex[{vi}] invalid shape: {pt!r}")
                    pts_ok = False
                    break
                if not _is_finite_number(pt[0]) or not _is_finite_number(pt[1]):
                    errors.append(f"set {sid} polygon {pid!r} vertex[{vi}] non-finite: {pt!r}")
                    pts_ok = False
                    break
                dst_pts.append((float(pt[0]), float(pt[1])))
            if not pts_ok:
                bad_sets.add(sid)
                continue

            fitted, max_dev, _theta, det_r, area_src, area_dst = fit_rigid_so2(src_verts, dst_pts)
            max_vertex_dev = max(max_vertex_dev, max_dev)

            if det_r <= 0.0:
                errors.append(f"set {sid} polygon {pid!r} improper rotation det(R)={det_r:.6f}")
                bad_sets.add(sid)
            if area_src * area_dst <= 0.0:
                errors.append(
                    f"set {sid} polygon {pid!r} reflection/winding reversal (area_src={area_src:.3f}, area_dst={area_dst:.3f})"
                )
                bad_sets.add(sid)
            if max_dev > EPS:
                errors.append(
                    f"set {sid} polygon {pid!r} non-rigid transform max_dev={max_dev:.6e} > {EPS}"
                )
                bad_sets.add(sid)

            xs = [p[0] for p in fitted]
            ys = [p[1] for p in fitted]
            minx, maxx = min(xs), max(xs)
            miny, maxy = min(ys), max(ys)
            if minx < -EPS or maxx > L + EPS or miny < -EPS or maxy > W + EPS:
                errors.append(
                    f"set {sid} polygon {pid!r} out of bounds [{minx:.6f},{maxx:.6f}]x[{miny:.6f},{maxy:.6f}]"
                )
                bad_sets.add(sid)

            poly = Polygon(fitted)
            if not poly.is_valid or poly.area <= 0.0:
                errors.append(f"set {sid} polygon {pid!r} invalid geometry after rigid fit")
                bad_sets.add(sid)

            shapes.append(("poly", sid, poly, pid))
            bboxes.append(shapely_box(minx, miny, maxx, maxy))

    # Pairwise Euclidean cutter clearance check using STRtree
    min_gap = math.inf
    if len(shapes) >= 2:
        tree = STRtree(bboxes)
        margin = GAP + 1e-2
        for i in range(len(shapes)):
            b = bboxes[i]
            bx0, by0, bx1, by1 = b.bounds
            cand = tree.query(shapely_box(bx0 - margin, by0 - margin, bx1 + margin, by1 + margin))
            for j_raw in cand:
                j = int(j_raw)
                if j <= i:
                    continue
                d = _exact_shape_distance(shapes[i], shapes[j])
                if d < min_gap:
                    min_gap = d
                if d < GAP - EPS:
                    errors.append(
                        f"clearance violation: set {shapes[i][1]} ({shapes[i][-1]}) vs "
                        f"set {shapes[j][1]} ({shapes[j][-1]}), dist={d:.6f} < {GAP - EPS:.6f}"
                    )
                    bad_sets.add(shapes[i][1])
                    bad_sets.add(shapes[j][1])

        # If all pieces are > 1.01 mm apart, still determine exact min_gap cleanly.
        if min_gap > margin:
            if len(shapes) <= 200:
                for i in range(len(shapes)):
                    for j in range(i + 1, len(shapes)):
                        d = _exact_shape_distance(shapes[i], shapes[j])
                        if d < min_gap:
                            min_gap = d
            else:
                for expand in (10.0, 50.0, 200.0, 1000.0, max(L, W) + 10.0):
                    for i in range(len(shapes)):
                        bx0, by0, bx1, by1 = bboxes[i].bounds
                        cand = tree.query(
                            shapely_box(bx0 - expand, by0 - expand, bx1 + expand, by1 + expand)
                        )
                        for j_raw in cand:
                            j = int(j_raw)
                            if j <= i:
                                continue
                            d = _exact_shape_distance(shapes[i], shapes[j])
                            if d < min_gap:
                                min_gap = d
                    if min_gap <= expand:
                        break

    # Set completeness check
    for sid, pids in sorted(by_set.items()):
        got = Counter(pids)
        if got != need_counts:
            missing = {k: need_counts[k] - got[k] for k in need_counts if got[k] < need_counts[k]}
            extra = {k: got[k] - need_counts[k] for k in got if got[k] > need_counts[k]}
            errors.append(f"set {sid} incomplete/extra pieces: missing={missing}, extra={extra}")
            bad_sets.add(sid)

    valid = len(errors) == 0
    n_lenient = sum(1 for sid in by_set if sid not in bad_sets)
    n_strict = len(by_set) if valid else 0
    wa_strict = L * W - n_strict * set_area
    wa_lenient = L * W - n_lenient * set_area
    utilization = (n_strict * set_area) / (L * W) if (L > 0 and W > 0) else 0.0

    return {
        "valid": valid,
        "n": n_strict,
        "n_lenient": n_lenient,
        "WA": wa_strict,
        "WA_lenient": wa_lenient,
        "utilization": utilization,
        "set_area": set_area,
        "upper_bound_by_area": ub_n,
        "pieces": len(placements),
        "min_gap": None if min_gap == math.inf else min_gap,
        "max_vertex_dev": max_vertex_dev,
        "runtime_s": runtime_s,
        "errors": errors,
        "error_count": len(errors),
    }


def validate_output_text(
    inp_dict: Dict[str, Any],
    raw_text: Union[str, bytes],
    runtime_s: Optional[float] = None,
    max_runtime_s: float = 120.0,
    require_9_decimals: bool = True,
) -> Dict[str, Any]:
    """Convenience alias for validating raw JSON output text."""
    return validate_output(
        inp_dict,
        raw_text,
        runtime_s=runtime_s,
        max_runtime_s=max_runtime_s,
        require_9_decimals=require_9_decimals,
    )
