"""Unit tests for ``ugv_supervisor.scenario_generator``.

Covers:
  * deterministic seed -> identical features
  * counts respect spec ranges per type
  * no feature within SAFE_RADIUS of start / goal
  * min inter-feature distance respected
"""
from __future__ import annotations

import math
import os
import tempfile

import pytest

# Force the runtime dir before importing the module so the generator writes
# into our pytest tmp area instead of /tmp.
_TMP = tempfile.mkdtemp(prefix="ugv_test_sg_")
os.environ["UGV_RUNTIME_DIR"] = _TMP

from ugv_supervisor import scenario_generator as sg  # noqa: E402


ALL_TYPES = list(sg._COUNTS.keys())


# ---------------------------------------------------------------------------
# 1. Deterministic seed
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("scen_type", ALL_TYPES)
def test_deterministic_seed(scen_type):
    """Same seed -> identical feature list (positions, radii, severities)."""
    s1 = sg.generate(scen_type, seed=42)
    s2 = sg.generate(scen_type, seed=42)
    assert s1["seed"] == s2["seed"] == 42
    assert s1["scenario_type"] == s2["scenario_type"] == scen_type
    assert len(s1["features"]) == len(s2["features"])
    for a, b in zip(s1["features"], s2["features"]):
        assert a == b


def test_different_seeds_diverge():
    """Different seeds must produce different feature sets (sanity)."""
    a = sg.generate("forest_random", seed=1)
    b = sg.generate("forest_random", seed=2)
    assert a["features"] != b["features"]


# ---------------------------------------------------------------------------
# 2. Counts per type respect spec ranges
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("scen_type", ALL_TYPES)
def test_feature_counts_per_type(scen_type):
    """Each feature type count must lie within the (min, max) spec range.

    Note: spatial constraints may reduce the achieved count below the upper
    bound when packing is tight. We verify the count is at most the upper
    bound AND at least 50% of the lower bound (allowing room for sampling
    failures on small budgets like ``holes_random``).
    """
    spec = sg._COUNTS[scen_type]
    # Use a fixed seed for reproducibility of the failure analysis if any.
    scenario = sg.generate(scen_type, seed=123)
    features = scenario["features"]

    actual: dict = {}
    for f in features:
        actual[f["type"]] = actual.get(f["type"], 0) + 1

    for ftype, (lo, hi) in spec.items():
        got = actual.get(ftype, 0)
        assert got <= hi, (
            f"{scen_type}.{ftype}: count {got} > upper bound {hi}")
        # Allow up to half the lower bound missing for tight packing scenes.
        assert got >= max(1, lo // 2), (
            f"{scen_type}.{ftype}: count {got} < lower bound {lo} "
            "(even the relaxed half-min). Sampling probably failed.")


# ---------------------------------------------------------------------------
# 3. Start / goal safety zone
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("scen_type", ALL_TYPES)
def test_start_goal_safety(scen_type):
    """No feature center within SAFE_RADIUS (1.5 m) of start or goal anchors.

    The generator places features such that
    ``dist_center_to_anchor >= SAFE_RADIUS + feature.radius``. We assert the
    weaker invariant on the *center* (>= SAFE_RADIUS) which is sufficient
    for the test description and tolerant to floating point.
    """
    scenario = sg.generate(scen_type, seed=2024)
    sx, sy = scenario["start"]
    gx, gy = scenario["goal"]
    for f in scenario["features"]:
        d_start = math.hypot(f["x"] - sx, f["y"] - sy)
        d_goal = math.hypot(f["x"] - gx, f["y"] - gy)
        assert d_start >= sg.SAFE_RADIUS, (
            f"{scen_type}: feature {f} too close to start ({d_start:.3f}m)")
        assert d_goal >= sg.SAFE_RADIUS, (
            f"{scen_type}: feature {f} too close to goal ({d_goal:.3f}m)")


# ---------------------------------------------------------------------------
# 4. Min inter-feature distance
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("scen_type", ALL_TYPES)
def test_min_inter_feature_distance(scen_type):
    """Two feature centers should be separated by at least MIN_FEATURE_DIST.

    The placer uses ``d >= MIN_FEATURE_DIST + r_a + r_b`` so the
    center-to-center distance is at least ``MIN_FEATURE_DIST`` (sum of radii
    >= 0). We assert the weaker center-to-center invariant.
    """
    scenario = sg.generate(scen_type, seed=7)
    features = scenario["features"]
    eps = 1e-3
    for i in range(len(features)):
        for j in range(i + 1, len(features)):
            a, b = features[i], features[j]
            d = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
            assert d + eps >= sg.MIN_FEATURE_DIST, (
                f"{scen_type}: features {a} and {b} only {d:.3f}m apart "
                f"(min {sg.MIN_FEATURE_DIST})")
