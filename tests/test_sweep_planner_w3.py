"""W3: prior-driven sweep routes and the W3 contracts; defaults unchanged."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import survey_mission as s16  # noqa: E402
import sweep_planner_w3 as sw  # noqa: E402


class StraightPrior:
    """Centreline along +x from (0, 0) to (length_m, 0); normal +y; altitude 25 m."""
    length_m = 450.0
    altitude_m = 25.0

    def offset_point_at_s(self, s, off):
        return np.array([s, off])


def test_sweep_waypoints_follow_the_centreline_at_the_capture_spacing():
    prior = StraightPrior()
    wps = sw.sweep_waypoints(prior, 450.0, 25.0, 0.0, launch_xyz=[-10.0, 0.0, 25.0])
    assert wps.shape == (1 + 19, 3)                      # launch + 19 points from s = 0 to 450 every 25 m
    np.testing.assert_allclose(wps[0], [-10.0, 0.0, 25.0])
    np.testing.assert_allclose(wps[1], [0.0, 0.0, 25.0])
    np.testing.assert_allclose(wps[-1], [450.0, 0.0, 25.0])
    np.testing.assert_allclose(np.diff(wps[1:, 0]), 25.0)
    assert np.all(wps[:, 2] == 25.0)


def test_three_lane_sweep_assigns_offsets_to_uavs_in_order():
    prior = StraightPrior()
    launch = {"a": [-10.0, -30.0, 25.0], "b": [-10.0, 0.0, 25.0], "c": [-10.0, 30.0, 25.0]}
    routes = sw.sweep_routes(prior, 450.0, 25.0, sw.SWEEP_OFFSETS_M["centreline_sweep_3"], ["a", "b", "c"], launch)
    assert set(routes) == {"a", "b", "c"}
    assert np.allclose(routes["a"].waypoints_xyz_m[1:, 1], -30.0)
    assert np.allclose(routes["b"].waypoints_xyz_m[1:, 1], 0.0)
    assert np.allclose(routes["c"].waypoints_xyz_m[1:, 1], 30.0)
    single = sw.sweep_routes(prior, 450.0, 25.0, sw.SWEEP_OFFSETS_M["centreline_sweep"], ["a", "b", "c"], launch)
    assert set(single) == {"a"}                           # S1: one UAV flies, the others hold


def test_w3_contracts_are_w1_with_a_known_map_planner_and_defaults_are_untouched():
    assert s16.Contract016().planner == "frontier_only"
    w1 = s16.CONTRACTS["W1"]("frontier_only")
    for key, planner in (("W3L", "lanes_first"), ("W3S1", "centreline_sweep"), ("W3S3", "centreline_sweep_3")):
        c = s16.CONTRACTS[key]("frontier_only")
        assert c.planner == planner and c.version == "SUCCESSOR-W3"
        diff = {k for k in vars(w1) if getattr(w1, k) != getattr(c, k)}
        assert diff == {"planner", "version"}, (key, diff)


def test_c0_repair_planners_share_the_sweep_offsets_and_keep_the_frozen_planner_tuple():
    assert s16.PLANNERS == ("lanes_first", "frontier_only")
    assert sw.SWEEP_OFFSETS_M["centreline_sweep_repair"] == sw.SWEEP_OFFSETS_M["centreline_sweep"]
    assert sw.SWEEP_OFFSETS_M["centreline_sweep_3_repair"] == sw.SWEEP_OFFSETS_M["centreline_sweep_3"]
    w1 = s16.CONTRACTS["W1"]("frontier_only")
    for key, planner in (("C0S1R", "centreline_sweep_repair"), ("C0S3R", "centreline_sweep_3_repair")):
        c = s16.CONTRACTS[key]("frontier_only")
        assert c.planner == planner and planner in s16.SWEEP_PLANNERS
        assert {k for k in vars(w1) if getattr(w1, k) != getattr(c, k)} == {"planner", "version"}
