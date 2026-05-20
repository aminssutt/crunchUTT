"""Unit tests for ``ugv_supervisor.path_planner``.

Covers:
  * empty scenario -> shortest path length close to the straight A->B line
  * mountain_random produces non-empty paths for all 4 weight profiles
"""
from __future__ import annotations

import math
import os
import tempfile

import pytest

# Same trick as test_scenario_generator: pin the runtime dir before import.
_TMP = tempfile.mkdtemp(prefix="ugv_test_pp_")
os.environ.setdefault("UGV_RUNTIME_DIR", _TMP)

from ugv_supervisor import path_planner as pp  # noqa: E402
from ugv_supervisor import scenario_generator as sg  # noqa: E402


def _euclid_ab() -> float:
    """Straight-line A=(-8,-8) -> B=(8,8) distance."""
    return math.hypot(16.0, 16.0)  # = 22.627...


# ---------------------------------------------------------------------------
# 1. Empty scenario : shortest path approximates straight line
# ---------------------------------------------------------------------------
def test_shortest_finds_straight_line():
    """With no features, the A* shortest path should be ~ 22.6 m (the
    Euclidean A->B distance), within a small grid discretization tolerance.
    """
    scenario = {
        "scenario_type": "empty",
        "seed": 0,
        "start": [-8.0, -8.0],
        "goal": [8.0, 8.0],
        "world_size": 20.0,
        "features": [],
    }
    result = pp.compute_alternatives(scenario)
    paths = {p["name"]: p for p in result["paths"]}

    shortest = paths.get("shortest")
    assert shortest is not None, "shortest path missing from result"
    assert shortest["points"], "shortest path is empty"

    # Grid is 100x100 over 20m -> cell = 0.2m. 8-connected diagonal step is
    # ~0.2828m. A* over 80 diagonal steps gives ~22.6m. Tolerance 1.0m
    # covers discretization + endpoint snapping.
    expected = _euclid_ab()
    assert abs(shortest["length_m"] - expected) < 1.0, (
        f"shortest length {shortest['length_m']:.3f} m, expected ~"
        f"{expected:.3f} m (grid discretization tolerance 1.0)")


def test_shortest_total_cost_is_finite_on_empty():
    """With no features and ``shortest`` weights (all zero), A* total_cost
    must be a finite number (i.e. a path was found and the goal expanded).

    Note: ``total_cost`` is in grid-distance units while ``length_m`` is in
    metres, so the two differ by a factor ``1/resolution`` (=5 by default).
    We don't compare them directly.
    """
    scenario = {
        "features": [],
        "start": [-8.0, -8.0],
        "goal": [8.0, 8.0],
    }
    result = pp.compute_alternatives(scenario)
    shortest = next(p for p in result["paths"] if p["name"] == "shortest")
    assert math.isfinite(shortest["total_cost"])
    assert shortest["total_cost"] > 0.0


# ---------------------------------------------------------------------------
# 2. mountain_random : all 4 profiles return non-empty paths
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("seed", [1, 42, 1337, 2024])
def test_mountain_is_traversable(seed):
    """Generate a mountain_random scenario and verify the 4 weight profiles
    each return a non-empty path. Mountains are non-lethal (cf. severity
    range 0.80-0.85 < 0.85 threshold), so even ``shortest`` must find a
    route from A to B.
    """
    scenario = sg.generate("mountain_random", seed=seed)
    result = pp.compute_alternatives(scenario)

    names = {p["name"] for p in result["paths"]}
    assert names == {"shortest", "safest", "energy", "obstacles"}, (
        "compute_alternatives must return exactly 4 profiles, got "
        f"{names}")

    for p in result["paths"]:
        assert p["points"], (
            f"profile {p['name']} (seed={seed}) returned empty path -- "
            "mountain_random should always be traversable")
        # First & last points must reasonably match start / goal.
        first = p["points"][0]
        last = p["points"][-1]
        assert math.hypot(first[0] - (-8.0), first[1] - (-8.0)) < 0.5, (
            f"profile {p['name']}: first point {first} too far from start")
        assert math.hypot(last[0] - 8.0, last[1] - 8.0) < 0.5, (
            f"profile {p['name']}: last point {last} too far from goal")
        assert math.isfinite(p["length_m"]) and p["length_m"] > 0.0


def test_safest_is_at_least_as_long_as_shortest():
    """Geometric sanity: detour-friendly profiles should be >= shortest len."""
    scenario = sg.generate("mountain_random", seed=99)
    result = pp.compute_alternatives(scenario)
    by_name = {p["name"]: p for p in result["paths"]}
    shortest_len = by_name["shortest"]["length_m"]
    # Allow some tolerance: with low-density mountains, paths may coincide.
    for name in ("safest", "energy", "obstacles"):
        L = by_name[name]["length_m"]
        # Length cannot be smaller by more than a small tolerance (discrete A*)
        assert L >= shortest_len - 0.5, (
            f"{name} length {L:.3f} < shortest {shortest_len:.3f} -- bug?")
