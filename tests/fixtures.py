"""Deterministic synthetic fixtures (Tiers 1-3), on-demand Tier 4 loader, and self-test builders."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import zipfile

TESTS_DIR = Path(__file__).resolve().parent
VAINEST_ROOT = TESTS_DIR.parent
WORKSPACE_ROOT = VAINEST_ROOT.parent
DEFAULT_ZIP_PATH = WORKSPACE_ROOT / "ITHackathon-main.zip"
SAMPLES_DIR = VAINEST_ROOT / "data" / "samples"

TIER4_CASE_IDS: Tuple[str, ...] = (
    "set_000000",
    "set_000003",
    "set_000004",
    "set_000225",
    "set_000250",
    "set_000536",
    "set_000749",
    "set_000382",
    "set_000808",
    "set_000043",
    "set_000443",
    "set_000849",
)


def _r6(x: float) -> float:
    return round(float(x), 6)


def _rect(w: float, h: float, x0: float = 0.0, y0: float = 0.0) -> List[List[float]]:
    return [
        [_r6(x0), _r6(y0)],
        [_r6(x0 + w), _r6(y0)],
        [_r6(x0 + w), _r6(y0 + h)],
        [_r6(x0), _r6(y0 + h)],
    ]


def _rotate_pts(
    pts: List[List[float]],
    deg: float,
    dx: float = 0.0,
    dy: float = 0.0,
) -> List[List[float]]:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return [[_r6(c * x - s * y + dx), _r6(s * x + c * y + dy)] for x, y in pts]


def _shift_pts(pts: List[List[float]], dx: float, dy: float) -> List[List[float]]:
    return [[_r6(x + dx), _r6(y + dy)] for x, y in pts]


def _l_shape(w: float = 100.0, h: float = 100.0, leg: float = 30.0) -> List[List[float]]:
    return [
        [0.0, 0.0],
        [_r6(w), 0.0],
        [_r6(w), _r6(leg)],
        [_r6(leg), _r6(leg)],
        [_r6(leg), _r6(h)],
        [0.0, _r6(h)],
    ]


def _u_shape(
    outer_w: float,
    outer_h: float,
    leg_w: float,
    base_h: float,
) -> List[List[float]]:
    return [
        [0.0, 0.0],
        [_r6(outer_w), 0.0],
        [_r6(outer_w), _r6(outer_h)],
        [_r6(outer_w - leg_w), _r6(outer_h)],
        [_r6(outer_w - leg_w), _r6(base_h)],
        [_r6(leg_w), _r6(base_h)],
        [_r6(leg_w), _r6(outer_h)],
        [0.0, _r6(outer_h)],
    ]


def _t_shape(w: float = 100.0, stem_w: float = 28.0, top_h: float = 25.0, total_h: float = 90.0) -> List[List[float]]:
    x_l = (w - stem_w) / 2.0
    x_r = (w + stem_w) / 2.0
    return [
        [_r6(x_l), 0.0],
        [_r6(x_r), 0.0],
        [_r6(x_r), _r6(total_h - top_h)],
        [_r6(w), _r6(total_h - top_h)],
        [_r6(w), _r6(total_h)],
        [0.0, _r6(total_h)],
        [0.0, _r6(total_h - top_h)],
        [_r6(x_l), _r6(total_h - top_h)],
    ]


def _notch_rect(w: float = 120.0, h: float = 80.0, nw: float = 40.0, nh: float = 35.0) -> List[List[float]]:
    x0 = (w - nw) / 2.0
    x1 = (w + nw) / 2.0
    return [
        [0.0, 0.0],
        [_r6(w), 0.0],
        [_r6(w), _r6(h)],
        [_r6(x1), _r6(h)],
        [_r6(x1), _r6(h - nh)],
        [_r6(x0), _r6(h - nh)],
        [_r6(x0), _r6(h)],
        [0.0, _r6(h)],
    ]


def _chevron(w: float = 110.0, h: float = 70.0, indent: float = 30.0) -> List[List[float]]:
    return [
        [0.0, 0.0],
        [_r6(w - indent), 0.0],
        [_r6(w), _r6(h / 2.0)],
        [_r6(w - indent), _r6(h)],
        [0.0, _r6(h)],
        [_r6(indent), _r6(h / 2.0)],
    ]


def _regular_ngon(n: int, r: float, cx: float = 0.0, cy: float = 0.0) -> List[List[float]]:
    pts: List[List[float]] = []
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        pts.append([_r6(cx + r * math.cos(ang)), _r6(cy + r * math.sin(ang))])
    return pts


def _cam_64gon() -> List[List[float]]:
    pts: List[List[float]] = []
    n = 64
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        r = 55.0 + 12.0 * math.cos(ang) + 8.0 * math.sin(2.0 * ang) + 4.0 * math.cos(3.0 * ang)
        pts.append([_r6(r * math.cos(ang)), _r6(r * math.sin(ang))])
    return pts


def _lobed_256gon(r_base: float = 70.0, amp: float = 10.0, lobes: int = 6) -> List[List[float]]:
    pts: List[List[float]] = []
    n = 256
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        r = r_base + amp * math.cos(lobes * ang)
        pts.append([_r6(r * math.cos(ang)), _r6(r * math.sin(ang))])
    return pts


def _subdivided_rect(w: float, h: float, total_verts: int) -> List[List[float]]:
    """Build an axis-aligned rectangle with exact collinear intermediate vertices."""
    assert total_verts >= 4
    extra = total_verts - 4
    per_edge = [extra // 4] * 4
    for i in range(extra % 4):
        per_edge[i] += 1

    corners = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    pts: List[List[float]] = []
    for edge_idx in range(4):
        x0, y0 = corners[edge_idx]
        x1, y1 = corners[(edge_idx + 1) % 4]
        pts.append([_r6(x0), _r6(y0)])
        k = per_edge[edge_idx]
        for j in range(1, k + 1):
            t = j / (k + 1)
            pts.append([_r6(x0 + t * (x1 - x0)), _r6(y0 + t * (y1 - y0))])
    return pts


def _subdivided_u_256(outer_w: float = 300.0, outer_h: float = 200.0, leg_w: float = 40.0, base_h: float = 50.0) -> List[List[float]]:
    """Build an axis-aligned concave U-shape subdivided to exactly 256 collinear vertices."""
    corners = _u_shape(outer_w, outer_h, leg_w, base_h)
    extra = 256 - len(corners)  # 248
    per_edge = [extra // len(corners)] * len(corners)  # 31 per edge
    pts: List[List[float]] = []
    for idx in range(len(corners)):
        x0, y0 = corners[idx]
        x1, y1 = corners[(idx + 1) % len(corners)]
        pts.append([_r6(x0), _r6(y0)])
        k = per_edge[idx]
        for j in range(1, k + 1):
            t = j / (k + 1)
            pts.append([_r6(x0 + t * (x1 - x0)), _r6(y0 + t * (y1 - y0))])
    return pts


def load_tier4_case(
    case_id: str,
    zip_path: Optional[Path] = None,
    train_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Load one of the 12 Tier-4 real-world cases on-demand without mutating workspace files."""
    filename = case_id if case_id.endswith(".json") else f"{case_id}.json"

    if train_dir is not None:
        candidate = Path(train_dir) / filename
        if candidate.is_file():
            return json.loads(candidate.read_text(encoding="utf-8"))

    zp = Path(zip_path) if zip_path is not None else DEFAULT_ZIP_PATH
    sample_path = SAMPLES_DIR / filename

    if zp.is_file():
        member = f"ITHackathon-main/train/{filename}"
        with zipfile.ZipFile(zp, "r") as zf:
            if member in zf.namelist():
                raw = zf.read(member)
                if sample_path.is_file():
                    h_zip = hashlib.sha256(raw).hexdigest()
                    h_smp = hashlib.sha256(sample_path.read_bytes()).hexdigest()
                    if h_zip != h_smp:
                        raise ValueError(
                            f"SHA-256 mismatch between {sample_path} and {zp}!/{member}"
                        )
                return json.loads(raw.decode("utf-8"))

    if sample_path.is_file():
        return json.loads(sample_path.read_text(encoding="utf-8"))

    raise FileNotFoundError(
        f"Tier-4 case {filename} not found in train_dir={train_dir}, zip={zp}, or {SAMPLES_DIR}"
    )


def build_synthetic_fixtures() -> Dict[str, Dict[str, Any]]:
    """Build all 60 deterministic Tier 1-3 synthetic input JSON dicts."""
    fx: Dict[str, Dict[str, Any]] = {}

    # ---------------- Tier 1: Feature Coverage (26 cases) ----------------
    fx["T1_A1"] = {"pieces": [{"id": "rect", "quantity": 1, "vertices": _rect(200, 100)}]}
    fx["T1_A2"] = {"W": 300, "pieces": [{"id": "sq", "quantity": 1, "vertices": _rect(100, 100)}]}
    fx["T1_A3"] = {"L": 400, "pieces": [{"id": "sq", "quantity": 1, "vertices": _rect(100, 100)}]}
    fx["T1_A4"] = {"L": 300, "W": 200, "pieces": [{"id": "sq95", "quantity": 1, "vertices": _rect(95, 95)}]}
    fx["T1_A5"] = {"L": 7000, "W": 2000, "pieces": [{"id": "big", "quantity": 1, "vertices": _rect(500, 400)}]}

    fx["T1_B1"] = {"L": 400, "W": 200, "pieces": [{"id": "tri", "quantity": 1, "vertices": [[0, 0], [80, 0], [0, 60]]}]}
    fx["T1_B2"] = {"L": 500, "W": 300, "pieces": [{"id": "rect", "quantity": 1, "vertices": _rect(120, 50)}]}
    fx["T1_B3"] = {"L": 500, "W": 300, "pieces": [{"id": "L", "quantity": 1, "vertices": _l_shape(100, 100, 30)}]}
    fx["T1_B4"] = {"L": 500, "W": 300, "pieces": [{"id": "hex16", "quantity": 1, "vertices": _regular_ngon(16, 40)}]}
    fx["T1_B5"] = {"L": 600, "W": 400, "pieces": [{"id": "cam64", "quantity": 1, "vertices": _cam_64gon()}]}
    fx["T1_B6"] = {"L": 500, "W": 60, "pieces": [{"id": "strip35", "quantity": 1, "vertices": _rotate_pts(_rect(180, 40), 35.0)}]}

    fx["T1_C1"] = {"L": 300, "W": 200, "pieces": [{"id": "c20", "quantity": 1, "radius": 20}]}
    fx["T1_C2"] = {
        "L": 400,
        "W": 200,
        "pieces": [
            {"id": "c10", "quantity": 2, "radius": 10},
            {"id": "c25", "quantity": 1, "radius": 25},
        ],
    }
    fx["T1_C3"] = {
        "L": 6000,
        "W": 1500,
        "pieces": [
            {"id": "R1", "quantity": 2, "vertices": _rect(60, 80)},
            {"id": "C1", "quantity": 1, "radius": 50},
        ],
    }
    fx["T1_C4"] = {
        "L": 800,
        "W": 400,
        "pieces": [
            {"id": "U1", "quantity": 1, "vertices": _u_shape(160, 140, 30, 35)},
            {"id": "C25", "quantity": 1, "radius": 25},
        ],
    }
    fx["T1_C5"] = {
        "L": 1500,
        "W": 600,
        "pieces": [
            {"id": "C200", "quantity": 1, "radius": 200},
            {"id": "R100", "quantity": 2, "vertices": _rect(100, 50)},
        ],
    }

    fx["T1_D1"] = {
        "L": 300,
        "W": 200,
        "pieces": [
            {"id": "p1", "quantity": 1, "vertices": _rect(40, 30)},
            {"id": "c1", "quantity": 1, "radius": 15},
        ],
    }
    fx["T1_D2"] = {
        "L": 800,
        "W": 400,
        "pieces": [
            {"id": "t1", "quantity": 1, "vertices": _rect(90, 50)},
            {"id": "t2", "quantity": 2, "vertices": _l_shape(60, 60, 20)},
            {"id": "t3", "quantity": 3, "radius": 12},
        ],
    }
    fx["T1_D3"] = {
        "L": 600,
        "W": 300,
        "pieces": [
            {"id": "sq50", "quantity": 1, "vertices": _rect(50, 50)},
            {"id": "sq30", "quantity": 2, "vertices": _rect(30, 30)},
        ],
    }
    fx["T1_D4"] = {"L": 200, "W": 200, "pieces": [{"id": "big250", "quantity": 1, "vertices": _rect(250, 250)}]}
    fx["T1_D5"] = {"L": 100, "W": 100, "pieces": [{"id": "sq45", "quantity": 4, "vertices": _rect(45, 45)}]}

    # T1_E1 uses set_000000 loaded cleanly at runtime; keep placeholder or load dynamically.
    fx["T1_E2"] = {
        "L": 800,
        "W": 400,
        "pieces": [
            {"id": "t1", "quantity": 1, "vertices": _shift_pts(_rect(90, 50), 1234.5, -678.25)},
            {"id": "t2", "quantity": 2, "vertices": _shift_pts(_l_shape(60, 60, 20), 1234.5, -678.25)},
            {"id": "t3", "quantity": 3, "radius": 12},
        ],
    }
    fx["T1_E3"] = {"L": 500, "W": 300, "pieces": [{"id": "L_rot", "quantity": 1, "vertices": _rotate_pts(_l_shape(100, 100, 30), 37.0)}]}
    fx["T1_E4"] = fx["T1_C3"]
    fx["T1_E5"] = {"L": 300, "W": 200, "pieces": [{"id": "sq", "quantity": 1, "vertices": _rect(50, 50)}]}

    # ---------------- Tier 2: Boundary & Corner Cases (26 cases) ----------------
    fx["T2_01"] = {"L": 305, "W": 100, "pieces": [{"id": "sq100", "quantity": 1, "vertices": _rect(100, 100)}]}
    fx["T2_02"] = {"L": 100, "W": 100, "pieces": [{"id": "sq100", "quantity": 1, "vertices": _rect(100, 100)}]}
    fx["T2_03"] = {"L": 201, "W": 100, "pieces": [{"id": "sq100", "quantity": 2, "vertices": _rect(100, 100)}]}
    fx["T2_04"] = {"L": 100, "W": 100, "pieces": [{"id": "sq150", "quantity": 1, "vertices": _rect(150, 150)}]}
    fx["T2_05"] = {"L": 200, "W": 100, "pieces": [{"id": "sq100", "quantity": 2, "vertices": _rect(100, 100)}]}
    fx["T2_06"] = {
        "L": 10000,
        "W": 5000,
        "pieces": [
            {"id": "big_rect", "quantity": 1, "vertices": _rect(1000, 800)},
            {"id": "c200", "quantity": 1, "radius": 200},
        ],
    }

    fx["T2_07"] = {"L": 600, "W": 200, "pieces": [{"id": "needle", "quantity": 2, "vertices": [[0, 0], [300, 0], [150, 12]]}]}
    fx["T2_08"] = {"L": 1000, "W": 500, "pieces": [{"id": "poly256", "quantity": 1, "vertices": _lobed_256gon(70.0, 10.0, 6)}]}
    fx["T2_09"] = {"L": 500, "W": 200, "pieces": [{"id": "col20", "quantity": 1, "vertices": _subdivided_rect(100, 60, 20)}]}
    fx["T2_10"] = {
        "L": 100,
        "W": 100,
        "pieces": [
            {
                "id": "tiny_tri",
                "quantity": 2,
                "vertices": [[0.123456, 0.654321], [2.123457, 0.654321], [1.123456, 1.654321]],
            }
        ],
    }
    fx["T2_11"] = {"L": 1200, "W": 300, "pieces": [{"id": "strip28", "quantity": 2, "vertices": _rect(560, 20)}]}

    fx["T2_12"] = {"L": 100, "W": 100, "pieces": [{"id": "c1", "quantity": 10, "radius": 1}]}
    fx["T2_13"] = {"L": 6000, "W": 1500, "pieces": [{"id": "c750", "quantity": 1, "radius": 750}]}
    fx["T2_14"] = {"L": 3000, "W": 1500, "pieces": [{"id": "c749", "quantity": 1, "radius": 749}]}
    fx["T2_15"] = {
        "L": 250,
        "W": 60,
        "pieces": [
            {"id": "strip", "quantity": 1, "vertices": _rect(200, 20)},
            {"id": "c1", "quantity": 5, "radius": 1},
        ],
    }
    fx["T2_16"] = {
        "L": 1500,
        "W": 700,
        "pieces": [
            {"id": "c300", "quantity": 1, "radius": 300},
            {"id": "c1", "quantity": 5, "radius": 1},
        ],
    }

    # T2_17: 30 distinct piece types, qty=1 each = 30 pcs/set
    t2_17_pieces: List[Dict[str, Any]] = []
    for i in range(25):
        w = 35.0 + (i % 5) * 12.0
        h = 25.0 + (i // 5) * 6.0
        verts = _l_shape(w, h, 10.0) if i % 3 == 0 else _rect(w, h)
        t2_17_pieces.append({"id": f"p_{i:02d}", "quantity": 1, "vertices": verts})
    for i in range(5):
        t2_17_pieces.append({"id": f"c_{i:02d}", "quantity": 1, "radius": 6 + i * 3})
    fx["T2_17"] = {"L": 2000, "W": 800, "pieces": t2_17_pieces}

    # T2_18: 10 types * qty=4 = 40 pcs/set
    t2_18_pieces: List[Dict[str, Any]] = []
    for i in range(8):
        verts = _notch_rect(80 + i * 5, 45 + (i % 3) * 8, 25, 18) if i % 2 == 0 else _rect(65 + i * 6, 35)
        t2_18_pieces.append({"id": f"p_{i:02d}", "quantity": 4, "vertices": verts})
    t2_18_pieces.append({"id": "c_a", "quantity": 4, "radius": 15})
    t2_18_pieces.append({"id": "c_b", "quantity": 4, "radius": 22})
    fx["T2_18"] = {"L": 2500, "W": 1000, "pieces": t2_18_pieces}

    # T2_19: 30 types AND 40 total pieces (20*1 + 10*2)
    t2_19_pieces: List[Dict[str, Any]] = []
    for i in range(20):
        verts = _chevron(60 + (i % 4) * 8, 36, 14) if i % 2 == 0 else _rect(50 + (i % 5) * 6, 30)
        t2_19_pieces.append({"id": f"s_{i:02d}", "quantity": 1, "vertices": verts})
    for i in range(7):
        t2_19_pieces.append({"id": f"d_{i:02d}", "quantity": 2, "vertices": _rect(40 + i * 4, 24)})
    for i in range(3):
        t2_19_pieces.append({"id": f"dc_{i:02d}", "quantity": 2, "radius": 8 + i * 4})
    fx["T2_19"] = {"L": 3000, "W": 1200, "pieces": t2_19_pieces}

    # T2_20: 500x piece area ratio (80,000 vs 160 mm^2)
    fx["T2_20"] = {
        "L": 2000,
        "W": 1000,
        "pieces": [
            {"id": "large", "quantity": 1, "vertices": _rect(400, 200)},
            {"id": "small", "quantity": 2, "vertices": _rect(16, 10)},
        ],
    }

    # T2_21: High placement multiplicity (>1200 pieces, ub ~= 57, n >= 40)
    t2_21_pieces: List[Dict[str, Any]] = [
        {"id": "p0", "quantity": 3, "vertices": _rect(90, 45)},
        {"id": "p1", "quantity": 3, "vertices": _rect(100, 40)},
        {"id": "p2", "quantity": 3, "vertices": _l_shape(80, 60, 22)},
        {"id": "p3", "quantity": 3, "vertices": _t_shape(80, 24, 20, 65)},
        {"id": "p4", "quantity": 3, "vertices": _rect(110, 42)},
        {"id": "p5", "quantity": 3, "vertices": _rect(75, 50)},
        {"id": "p6", "quantity": 3, "vertices": [[0, 0], [90, 0], [45, 55]]},
        {"id": "p7", "quantity": 3, "vertices": _chevron(85, 48, 20)},
        {"id": "c0", "quantity": 3, "radius": 24},
        {"id": "c1", "quantity": 3, "radius": 20},
    ]
    fx["T2_21"] = {"L": 6000, "W": 1500, "pieces": t2_21_pieces}

    fx["T2_22"] = {"L": 900, "W": 50, "pieces": [{"id": "strip17", "quantity": 1, "vertices": _rotate_pts(_rect(400, 45), 17.3)}]}
    fx["T2_23"] = {
        "L": 220,
        "W": 210,
        "pieces": [
            {"id": "U200", "quantity": 1, "vertices": _u_shape(200, 200, 40, 60)},
            {"id": "blk80", "quantity": 1, "vertices": _rect(80, 80)},
        ],
    }
    fx["T2_24"] = {
        "L": 106,
        "W": 106,
        "pieces": [{"id": "rtri", "quantity": 2, "vertices": [[0, 0], [100, 0], [0, 100]]}],
    }
    fx["T2_25"] = {
        "L": 300,
        "W": 200,
        "pieces": [{"id": "neg_sq", "quantity": 1, "vertices": [[-50, -50], [50, -50], [50, 50], [-50, 50]]}],
    }
    fx["T2_26"] = {
        "L": 230,
        "W": 230,
        "pieces": [
            {"id": "C220", "quantity": 1, "vertices": _u_shape(220, 220, 40, 80)},
            {"id": "c50", "quantity": 1, "radius": 50},
        ],
    }

    # ---------------- Tier 3: Cross-Feature Pairwise Combinations (8 cases) ----------------
    fx["T3_01"] = {
        "L": 1200,
        "W": 420,
        "pieces": [
            {"id": "deep_U", "quantity": 1, "vertices": _u_shape(200, 200, 25, 30)},
            {"id": "c45", "quantity": 1, "radius": 45},
            {"id": "c15", "quantity": 2, "radius": 15},
        ],
    }

    # T3_02: Custom L/W + 30 types (40 pcs) + 256v + circles + concave
    t3_02_pieces: List[Dict[str, Any]] = [
        {"id": "poly256", "quantity": 1, "vertices": _lobed_256gon(65.0, 12.0, 5)},
        {"id": "c05", "quantity": 2, "radius": 5},
        {"id": "c18", "quantity": 2, "radius": 18},
        {"id": "c45", "quantity": 1, "radius": 45},
    ]
    for i in range(26):
        qty = 2 if i < 8 else 1
        verts = _u_shape(100, 80, 20, 20) if i % 5 == 0 else (
            _l_shape(75 + i, 55, 20) if i % 2 == 0 else _rect(60 + i * 2, 35)
        )
        t3_02_pieces.append({"id": f"m_{i:02d}", "quantity": qty, "vertices": verts})
    fx["T3_02"] = {"L": 4500, "W": 1200, "pieces": t3_02_pieces}

    # T3_03: Deep concavities + 28:1 strips + small convex pieces (ub >= 35)
    fx["T3_03"] = {
        "L": 6000,
        "W": 1500,
        "pieces": [
            {"id": "deep_U1", "quantity": 1, "vertices": _u_shape(240, 220, 30, 35)},
            {"id": "deep_U2", "quantity": 1, "vertices": _u_shape(180, 180, 24, 28)},
            {"id": "strip28_a", "quantity": 1, "vertices": _rect(560, 20)},
            {"id": "strip28_b", "quantity": 1, "vertices": _rect(560, 20)},
            {"id": "blk1", "quantity": 2, "vertices": _rect(80, 60)},
            {"id": "blk2", "quantity": 2, "vertices": _rect(70, 50)},
            {"id": "tri1", "quantity": 2, "vertices": [[0, 0], [90, 0], [45, 55]]},
        ],
    }

    # T3_04: 23.7 deg pre-rotated complementary wedges + circle
    wedge = [[0, 0], [160, 0], [120, 60], [0, 60]]
    fx["T3_04"] = {
        "L": 3000,
        "W": 300,
        "pieces": [
            {"id": "w1", "quantity": 2, "vertices": _rotate_pts(wedge, 23.7)},
            {"id": "c12", "quantity": 1, "radius": 12},
        ],
    }

    # T3_05: 256-vert collinear concave polygon + r=1 circles + 270x poly / 8594x max area ratio
    fx["T3_05"] = {
        "L": 1800,
        "W": 600,
        "pieces": [
            {"id": "u256", "quantity": 1, "vertices": _subdivided_u_256(300, 200, 40, 50)},
            {"id": "c1", "quantity": 4, "radius": 1},
            {"id": "sq10", "quantity": 2, "vertices": _rect(10, 10)},
        ],
    }

    fx["T3_06"] = fx["T3_02"]
    fx["T3_07"] = fx["T3_03"]

    # T3_08: Omitted L/W + 256v + circles + 40 pcs/set
    t3_08_pieces: List[Dict[str, Any]] = [
        {"id": "u256", "quantity": 1, "vertices": _subdivided_u_256(280, 200, 35, 45)},
        {"id": "c10", "quantity": 3, "radius": 10},
        {"id": "c25", "quantity": 2, "radius": 25},
        {"id": "c50", "quantity": 1, "radius": 50},
        {"id": "c80", "quantity": 1, "radius": 80},
    ]
    for i in range(10):
        qty = 4 if i < 2 else 3
        if i == 9:
            qty = 3  # 1 + 3 + 2 + 1 + 1 + (2*4 + 8*3) = 8 + 8 + 24 = 40
        verts = _l_shape(90 + i * 5, 70, 22) if i % 2 == 0 else _rect(100 + i * 6, 48)
        t3_08_pieces.append({"id": f"p_{i:02d}", "quantity": qty, "vertices": verts})
    fx["T3_08"] = {"pieces": t3_08_pieces}

    return fx


def get_case_input(
    case_id: str,
    zip_path: Optional[Path] = None,
    train_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Retrieve input JSON dict for any Tier 1-4 case_id."""
    if case_id == "T1_E1":
        return load_tier4_case("set_000000", zip_path=zip_path, train_dir=train_dir)
    if case_id.startswith("set_"):
        return load_tier4_case(case_id, zip_path=zip_path, train_dir=train_dir)
    fx = build_synthetic_fixtures()
    if case_id not in fx:
        raise KeyError(f"Unknown case_id: {case_id!r}")
    return fx[case_id]
