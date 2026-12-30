"""C4: utility-based assignment (Burgard et al. 2005) and the W1U contract; defaults unchanged."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import survey_mission as s16  # noqa: E402


def xy(**pts):
    return {k: np.asarray(v, float) for k, v in pts.items()}


def test_first_pick_maximises_utility_minus_normalised_cost():
    # Viewpoints a, b are 35 m apart (both pass the 30 m exclusion); c is 200 m away (beyond R).
    pos = {0: np.array([0.0, 0.0]), 1: np.array([35.0, 0.0]), 2: np.array([200.0, 0.0])}
    pairs = [(10.0, "u1", 0, True), (20.0, "u1", 1, True), (100.0, "u1", 2, True),
             (15.0, "u2", 0, True), (12.0, "u2", 1, True), (90.0, "u2", 2, True)]
    picks, infeasible = s16.utility_assignment(pairs, pos, 30.0, 1.0, 50.0)
    # Round 1 scores (route_max 100): u1-a 0.90, u1-b 0.80, u2-a 0.85, u2-b 0.88 -> u1 takes a.
    # Utilities after a: U_b = 1 - (1 - 35/50) = 0.30, U_c = 1. Round 2: u2-b 0.30 - 0.12 = 0.18 > u2-c 1 - 0.90.
    assert picks[0] == ("u1", 0)
    assert picks[1] == ("u2", 1) and not infeasible


def test_utility_prefers_far_target_when_the_near_one_is_already_covered():
    pos = {0: np.array([0.0, 0.0]), 1: np.array([31.0, 0.0]), 2: np.array([400.0, 0.0])}
    pairs = [(5.0, "u1", 0, True), (40.0, "u1", 1, True), (125.0, "u1", 2, True),
             (30.0, "u2", 0, True), (5.0, "u2", 1, True), (100.0, "u2", 2, True)]
    picks, _ = s16.utility_assignment(pairs, pos, 30.0, 1.0, 50.0)
    # u1-a and u2-b both score 1 - 5/125 = 0.96; tie broken by route then UAV order -> u1 takes a.
    # Then U_b = 1 - 0.38 = 0.62, U_c = 1 -> u2-b = 0.62 - 0.04 = 0.58 vs u2-c = 1 - 0.80 = 0.20: b.
    assert picks == [("u1", 0), ("u2", 1)]
    # With R = 200 m the covered target loses: U_b = 1 - (1 - 31/200) = 0.155, U_c = 1 (400 m > R),
    # so u2-b = 0.115 < u2-c = 0.20.
    picks, _ = s16.utility_assignment(pairs, pos, 30.0, 1.0, 200.0)
    assert picks[1] == ("u2", 2)


def test_infeasible_pairs_are_skipped_and_reported():
    pos = {0: np.array([0.0, 0.0])}
    picks, infeasible = s16.utility_assignment([(10.0, "u1", 0, False)], pos, 30.0, 1.0, 50.0)
    assert picks == [] and infeasible


def test_w1u_differs_from_w1_only_in_the_assignment_rule_and_defaults_are_untouched():
    assert s16.Contract016().assignment == "nearest_pair"
    w1, u = s16.CONTRACTS["W1"]("frontier_only"), s16.CONTRACTS["W1U"]("frontier_only")
    diff = {k for k in vars(w1) if getattr(w1, k) != getattr(u, k)}
    assert diff == {"assignment", "version"} and u.utility_beta == 1.0 and u.utility_range_m == 50.0
