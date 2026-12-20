"""Declarative 4-tier E2E test suite registry (72 cases across Features 1-21)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class TestCaseSpec:
    case_id: str
    tier: int
    group: str
    features: Tuple[str, ...]
    description: str
    default_time: float = 5.0
    min_n: Optional[int] = None
    exact_n: Optional[int] = None
    seed: int = 42
    threads: Optional[int] = None
    special_mode: Optional[str] = None
    baseline: Dict[str, float] = field(default_factory=dict)


TIER_SPECS: Tuple[TestCaseSpec, ...] = (
    # ---------------- Tier 1: Feature Coverage (26 cases) ----------------
    TestCaseSpec("T1_A1", 1, "A:Sheet", ("F1", "F6"), "Omitted L & W defaults (6000x1500)", 5.0, min_n=1),
    TestCaseSpec("T1_A2", 1, "A:Sheet", ("F1",), "Omitted L only (W=300)", 5.0, min_n=1),
    TestCaseSpec("T1_A3", 1, "A:Sheet", ("F1",), "Omitted W only (L=400)", 5.0, min_n=1),
    TestCaseSpec("T1_A4", 1, "A:Sheet", ("F1", "F6"), "Custom small sheet 300x200 with 95x95", 5.0, min_n=6, exact_n=6),
    TestCaseSpec("T1_A5", 1, "A:Sheet", ("F1", "F6"), "Custom large sheet 7000x2000", 8.0, min_n=4),

    TestCaseSpec("T1_B1", 1, "B:Polygon", ("F2", "F5"), "3-vertex right triangle", 5.0, min_n=4),
    TestCaseSpec("T1_B2", 1, "B:Polygon", ("F2", "F5"), "4-vertex rectangle 120x50", 5.0, min_n=10),
    TestCaseSpec("T1_B3", 1, "B:Polygon", ("F2", "F5"), "6-vertex chiral L-shape (no reflection)", 5.0, min_n=4),
    TestCaseSpec("T1_B4", 1, "B:Polygon", ("F2", "F5"), "16-vertex regular convex polygon", 5.0, min_n=6),
    TestCaseSpec("T1_B5", 1, "B:Polygon", ("F2", "F5", "F20"), "64-vertex smooth rounded cam", 8.0, min_n=4),
    TestCaseSpec("T1_B6", 1, "B:Polygon", ("F2", "F5", "F17"), "Pre-rotated 35 deg 180x40 strip on W=60", 5.0, min_n=2),

    TestCaseSpec("T1_C1", 1, "C:Circle", ("F3", "F7"), "Single circle r=20", 5.0, min_n=10),
    TestCaseSpec("T1_C2", 1, "C:Circle", ("F3", "F7"), "Two circle types r=10 (qty=2), r=25 (qty=1)", 5.0, min_n=6),
    TestCaseSpec("T1_C3", 1, "C:Circle", ("F3", "F7"), "Official spec example R1(60x80x2) + C1(r=50)", 8.0, min_n=100),
    TestCaseSpec("T1_C4", 1, "C:Circle", ("F3", "F7", "F14"), "Concave U-shape + circle r=25", 8.0, min_n=4),
    TestCaseSpec("T1_C5", 1, "C:Circle", ("F3", "F7"), "Large circle r=200 + 100x50 rects", 8.0, min_n=3),

    TestCaseSpec("T1_D1", 1, "D:Schema", ("F4", "F8"), "Schema & >=9 decimal formatting check", 5.0, min_n=1),
    TestCaseSpec("T1_D2", 1, "D:Schema", ("F7", "F8"), "Multi-type quantity integrity (1, 2, 3)", 8.0, min_n=4),
    TestCaseSpec("T1_D3", 1, "D:Schema", ("F8", "F16"), "Multi-set packing (50x50 + 2x 30x30)", 5.0, min_n=15),
    TestCaseSpec("T1_D4", 1, "D:Schema", ("F4", "F8"), "Valid unplaceable n=0 empty placements", 5.0, exact_n=0),
    TestCaseSpec("T1_D5", 1, "D:Schema", ("F7", "F13"), "Tight intra-set clearance 4x(45x45) on 100x100", 5.0, exact_n=1),

    TestCaseSpec("T1_E1", 1, "E:Fairness", ("F9", "F11"), "Filename & piece-ID anonymization invariance", 10.0, min_n=1, seed=1, threads=1, special_mode="anon_invariance"),
    TestCaseSpec("T1_E2", 1, "E:Fairness", ("F9",), "Coordinate-shift invariance (+1234.5, -678.25)", 8.0, min_n=4, seed=1, threads=1, special_mode="shift_invariance"),
    TestCaseSpec("T1_E3", 1, "E:Fairness", ("F9",), "Global input-rotation invariance (37 deg)", 5.0, min_n=4, seed=1, threads=1, special_mode="rot_invariance"),
    TestCaseSpec("T1_E4", 1, "E:Fairness", ("F19",), "Fixed-seed single-thread determinism", 5.0, min_n=100, seed=777, threads=1, special_mode="determinism"),
    TestCaseSpec("T1_E5", 1, "E:Fairness", ("F9", "F11"), "Static binary PE/ELF audit + invalid CLI exit check", 5.0, min_n=1, special_mode="cli_and_audit"),

    # ---------------- Tier 2: Boundary & Corner Cases (26 cases) ----------------
    TestCaseSpec("T2_01", 2, "SheetBVA", ("F1", "F6", "F13"), "Exact W=100 touching (3x 100x100 on 305x100)", 5.0, exact_n=3),
    TestCaseSpec("T2_02", 2, "SheetBVA", ("F1", "F6"), "Exact LxW 1-piece fit (100x100 on 100x100, WA=0)", 5.0, exact_n=1),
    TestCaseSpec("T2_03", 2, "SheetBVA", ("F7", "F13"), "Exact 1.0 mm cutter gap (100+1+100=201)", 5.0, exact_n=1),
    TestCaseSpec("T2_04", 2, "SheetBVA", ("F4", "F6"), "Oversized 150x150 on 100x100 -> n=0", 5.0, exact_n=0),
    TestCaseSpec("T2_05", 2, "SheetBVA", ("F4", "F7"), "Unplaceable by 1.0 mm (100+1+100=201 > 200) -> n=0", 5.0, exact_n=0),
    TestCaseSpec("T2_06", 2, "SheetBVA", ("F1", "F12"), "Large sheet 10000x5000 grid guard", 10.0, min_n=8),

    TestCaseSpec("T2_07", 2, "PolyBVA", ("F2",), "Min 3-vertex needle triangle (300x12)", 5.0, min_n=10),
    TestCaseSpec("T2_08", 2, "PolyBVA", ("F2", "F20"), "Max 256-vertex lobed polygon (6 decimals)", 10.0, min_n=4),
    TestCaseSpec("T2_09", 2, "PolyBVA", ("F2", "F5"), "Collinear vertices (20-vert subdivided rect)", 5.0, min_n=10),
    TestCaseSpec("T2_10", 2, "PolyBVA", ("F2",), "6-decimal coords & tiny ~1 mm^2 triangle", 5.0, min_n=10),
    TestCaseSpec("T2_11", 2, "PolyBVA", ("F2", "F17"), "Extreme 28:1 aspect strip (560x20)", 8.0, min_n=10),

    TestCaseSpec("T2_12", 2, "CircleBVA", ("F3", "F12"), "Min radius=1 (qty=10) on 100x100", 5.0, min_n=10),
    TestCaseSpec("T2_13", 2, "CircleBVA", ("F3", "F6"), "Large circle exact W/2 (r=750 on 6000x1500)", 8.0, exact_n=3),
    TestCaseSpec("T2_14", 2, "CircleBVA", ("F3", "F7"), "Near-W/2 circle (r=749 on 3000x1500)", 5.0, exact_n=2),
    TestCaseSpec("T2_15", 2, "CircleBVA", ("F3", "F12"), "Tiny r=1 circles + 200x20 strip on tight 250x60", 5.0, min_n=2),
    TestCaseSpec("T2_16", 2, "CircleBVA", ("F3",), "Extreme 90,000x circle area ratio (r=300 + r=1)", 8.0, min_n=2),

    TestCaseSpec("T2_17", 2, "ScaleBVA", ("F4", "F20"), "Max 30 piece types (qty=1 each)", 15.0, min_n=2),
    TestCaseSpec("T2_18", 2, "ScaleBVA", ("F4", "F20"), "Max 40 pieces per set (10 types * qty=4)", 15.0, min_n=3),
    TestCaseSpec("T2_19", 2, "ScaleBVA", ("F4", "F20"), "Combined max 30 types AND 40 total pcs/set", 20.0, min_n=2),
    TestCaseSpec("T2_20", 2, "ScaleBVA", ("F18",), "Extreme 500x piece area ratio (80,000 vs 160 mm^2)", 8.0, min_n=15),
    TestCaseSpec("T2_21", 2, "ScaleBVA", ("F16", "F19", "F20"), "High placement multiplicity (>=1200 pcs, n>=40)", 30.0, min_n=40),

    TestCaseSpec("T2_22", 2, "SearchBVA", ("F5", "F17"), "Off-axis 17.3 deg strip on W=50", 8.0, min_n=2),
    TestCaseSpec("T2_23", 2, "SearchBVA", ("F14",), "Deep U-bracket cavity + 80x80 block on 220x210", 10.0, exact_n=1),
    TestCaseSpec("T2_24", 2, "SearchBVA", ("F15",), "Complementary 180 deg pair-mating on 106x106", 8.0, exact_n=1),
    TestCaseSpec("T2_25", 2, "SearchBVA", ("F2", "F6"), "Negative input coordinates [-50, 50] square", 5.0, min_n=2),
    TestCaseSpec("T2_26", 2, "SearchBVA", ("F3", "F14"), "C-shape cavity + r=50 circle on 230x230", 10.0, exact_n=1),

    # ---------------- Tier 3: Cross-Feature Pairwise Combinations (8 cases) ----------------
    TestCaseSpec("T3_01", 3, "Pairwise", ("F3", "F7", "F14"), "Circles nested inside deep concavity (conv<0.4)", 15.0, min_n=4),
    TestCaseSpec("T3_02", 3, "Pairwise", ("F1", "F2", "F3", "F20"), "Custom 4500x1200 + 30 types/40 pcs + 256v + circles", 30.0, min_n=2),
    TestCaseSpec("T3_03", 3, "Pairwise", ("F14", "F15", "F16", "F20"), "Deep concavities + 28:1 strips + high ub", 30.0, min_n=22),
    TestCaseSpec("T3_04", 3, "Pairwise", ("F5", "F15", "F16", "F17"), "23.7 deg pre-rotated mating wedges + circle", 15.0, min_n=10),
    TestCaseSpec("T3_05", 3, "Pairwise", ("F2", "F3", "F7", "F13"), "256v collinear concave + r=1 circles + 270x poly / 8594x max ratio", 15.0, min_n=6),
    TestCaseSpec("T3_06", 3, "Pairwise", ("F19", "F20"), "Strict --time deadline compliance (3s and 10s)", 3.0, min_n=1, special_mode="deadline"),
    TestCaseSpec("T3_07", 3, "Pairwise", ("F19",), "Seed determinism (threads=1) + multi-thread (threads=4)", 8.0, min_n=10, seed=12345, threads=1, special_mode="threads_and_seed"),
    TestCaseSpec("T3_08", 3, "Pairwise", ("F1", "F2", "F3", "F20"), "Omitted L/W + 256v + circles + 40 pcs/set", 30.0, min_n=3),

    # ---------------- Tier 4: Real-World Application Scenarios (12 cases) ----------------
    TestCaseSpec(
        "set_000000", 4, "RealWorld", ("F1", "F2", "F5", "F6", "F7", "F8", "F15", "F16"),
        "Baseline reference sample (6 types, 12 pcs)", 30.0, min_n=28,
        baseline={"n": 28, "util": 0.78067, "WA": 1974007.2957, "ub": 35},
    ),
    TestCaseSpec(
        "set_000003", 4, "RealWorld", ("F14", "F15", "F16"),
        "Deep concavity (conv=0.417, 13 types, 25 pcs)", 30.0, min_n=16,
        baseline={"n": 16, "util": 0.77882, "WA": 1990662.4974, "ub": 20},
    ),
    TestCaseSpec(
        "set_000004", 4, "RealWorld", ("F17", "F18", "F20"),
        "Extreme strip aspect (26.55:1, 16 types, 30 pcs)", 30.0, min_n=14,
        baseline={"n": 14, "util": 0.80787, "WA": 1729175.8808, "ub": 17},
    ),
    TestCaseSpec(
        "set_000225", 4, "RealWorld", ("F17", "F18"),
        "Low baseline utilization regime (14 types, 28 pcs)", 30.0, min_n=8,
        baseline={"n": 8, "util": 0.70506, "WA": 2654474.6467, "ub": 11},
    ),
    TestCaseSpec(
        "set_000250", 4, "RealWorld", ("F14", "F16", "F20"),
        "Deep concavity + high ub=42 + 303.7x area ratio", 30.0, min_n=35,
        baseline={"n": 35, "util": 0.83318, "WA": 1501421.5395, "ub": 42},
    ),
    TestCaseSpec(
        "set_000536", 4, "RealWorld", ("F20",),
        "Largest set area (1.29M mm^2, 37 pcs/set, ub=6)", 30.0, min_n=4,
        baseline={"ub": 6},
    ),
    TestCaseSpec(
        "set_000749", 4, "RealWorld", ("F16", "F20"),
        "Max theoretical pieces (34 pcs/set, ub=42, 1428 pcs)", 30.0, min_n=30,
        baseline={"ub": 42},
    ),
    TestCaseSpec(
        "set_000382", 4, "RealWorld", ("F14", "F16", "F17"),
        "Max ub=44 + deep concavity + 19.1:1 aspect", 30.0, min_n=30,
        baseline={"ub": 44},
    ),
    TestCaseSpec(
        "set_000808", 4, "RealWorld", ("F14", "F20"),
        "Max 40 pcs/set + 96-vertex + 0.417 concavity", 30.0, min_n=20,
        baseline={"ub": 29},
    ),
    TestCaseSpec(
        "set_000043", 4, "RealWorld", ("F2", "F14"),
        "All high-vertex curved pieces (21..96v) + 0.417 conv", 30.0, min_n=20,
        baseline={"ub": 29},
    ),
    TestCaseSpec(
        "set_000443", 4, "RealWorld", ("F18",),
        "7 types, 15 pcs, 237.2x area ratio", 30.0, min_n=12,
        baseline={"ub": 17},
    ),
    TestCaseSpec(
        "set_000849", 4, "RealWorld", ("F17", "F18"),
        "Dataset max 452.4x area ratio + 18.0:1 aspect", 30.0, min_n=12,
        baseline={"ub": 18},
    ),
)

SPECS_BY_ID: Dict[str, TestCaseSpec] = {s.case_id: s for s in TIER_SPECS}


def get_specs_for_tier(tier: str) -> List[TestCaseSpec]:
    if tier == "all":
        return list(TIER_SPECS)
    t = int(tier)
    return [s for s in TIER_SPECS if s.tier == t]
