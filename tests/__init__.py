"""Opaque-box E2E test suite for IT Hackathon 2026 2D Fabric-Cutting Nesting Solver."""

from .validator import (
    DEFAULT_L,
    DEFAULT_W,
    EPS,
    GAP,
    MIN_DECIMALS,
    fit_rigid_so2,
    parse_and_check_precision,
    validate_input,
    validate_output,
    validate_output_text,
)

__all__ = [
    "DEFAULT_L",
    "DEFAULT_W",
    "EPS",
    "GAP",
    "MIN_DECIMALS",
    "fit_rigid_so2",
    "parse_and_check_precision",
    "validate_input",
    "validate_output",
    "validate_output_text",
]
