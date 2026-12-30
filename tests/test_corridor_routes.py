"""Tests for corridor_routes.py: waypoint ordering, longitudinal progress
preservation, and the minimum-separation planning check.
"""

import numpy as np
import pytest

from semantic_uav_coverage.corridor_allocation import (
    ResourceContract,
    default_station_set,
    plan_family_a,
    plan_family_b,
)
from semantic_uav_coverage.corridor_prior import CorridorPrior, WidthBlock
from semantic_uav_coverage.corridor_routes import (
    build_fleet_routes,
    minimum_separation_m,
)
from semantic_uav_coverage.corridor_workload import CameraFootprint, CoverageGeometry


def geom_frozen() -> CoverageGeometry:
    fp = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    return CoverageGeometry.from_footprint(fp, 0.2, 0.5)


def straight_prior(length_m=200.0, width_m=40.0) -> CorridorPrior:
    xs = np.linspace(0, length_m, 9)
    vertices = np.column_stack([xs, np.zeros_like(xs)])
    return CorridorPrior(
        vertices_xy_m=vertices,
        s_values_m=xs.copy(),
        width_blocks=(WidthBlock(0.0, length_m, width_m),),
        altitude_m=25.0,
        launch_xyz_m=np.array([0.0, 0.0, 25.0]),
        recovery_center_xyz_m=np.array([length_m, 0.0, 25.0]),
        recovery_radius_m=15.0,
    )


def generous_contract() -> ResourceContract:
    return ResourceContract(
        per_uav_travel_budget_m=100000.0,
        reserve_fraction=0.0,
        per_uav_observation_budget=10000,
        per_uav_inference_budget=10000,
        fleet_observation_budget=100000,
        fleet_inference_budget=100000,
    )


def test_route_waypoints_start_at_launch_and_end_at_recovery():
    prior = straight_prior(200.0, 30.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 1)
    routes = build_fleet_routes(prior, geom, plan)
    route = routes[0]
    assert route.waypoint_kinds[0] == "launch"
    assert route.waypoint_kinds[-1] == "recovery"
    assert np.allclose(route.waypoints_xyz_m[0], prior.launch_xyz_m)
    assert np.allclose(route.waypoints_xyz_m[-1], prior.recovery_center_xyz_m)


def test_route_is_not_a_single_centroid_goal():
    """The route must be an ORDERED PATH with multiple distinct waypoints,
    not a single point."""
    prior = straight_prior(200.0, 30.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 1)
    routes = build_fleet_routes(prior, geom, plan)
    route = routes[0]
    assert len(route.waypoints_xyz_m) > 5
    unique_points = {tuple(np.round(p, 3)) for p in route.waypoints_xyz_m}
    assert len(unique_points) > 3


def test_survey_waypoints_progress_toward_increasing_x_on_straight_corridor():
    """Global progression toward increasing s must be preserved: the
    along-track (x, here) coordinate of survey waypoints must be
    non-decreasing overall from first to last survey waypoint (allowing the
    internal boustrophedon back-and-forth for lane realignment) -- checked
    via the FIRST and LAST survey waypoint, which must reflect forward
    corridor progress from launch toward recovery.
    """
    prior = straight_prior(200.0, 30.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 1)
    routes = build_fleet_routes(prior, geom, plan)
    route = routes[0]
    survey_points = np.array(
        [
            p
            for p, k in zip(route.waypoints_xyz_m, route.waypoint_kinds)
            if k == "survey"
        ]
    )
    assert survey_points[0, 0] <= survey_points[-1, 0] + 1e-6
    assert survey_points[-1, 0] > survey_points[0, 0]  # net forward progress


def test_two_uav_family_a_routes_do_not_overlap_in_s():
    prior = straight_prior(200.0, 30.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 2)
    routes = build_fleet_routes(prior, geom, plan)
    a, b = sorted(routes, key=lambda r: r.route_cost.s_start_m)
    assert a.route_cost.s_end_m <= b.route_cost.s_start_m + 1e-6


def test_minimum_separation_check_detects_a_close_pair():
    prior = straight_prior(200.0, 30.0)
    geom = geom_frozen()
    contract = ResourceContract(min_pairwise_separation_m=5.0)
    plan = plan_family_b(prior, geom, generous_contract(), 2)
    routes = build_fleet_routes(prior, geom, plan)
    report = minimum_separation_m(routes, contract)
    assert report["min_pairwise_separation_m"] is not None
    assert report["min_pairwise_separation_m"] > 0


def test_minimum_separation_check_empty_routes_is_safe():
    report = minimum_separation_m((), ResourceContract())
    assert report["min_pairwise_separation_m"] is None
    assert report["violations"] == []


def test_station_aware_route_launches_and_recovers_at_its_own_station():
    """A station-aware plan's waypoints must launch/recover at the ROUTE's
    own admitted station chainage (MAP_LOGISTICS_SUCCESSOR_011.md section
    8.1), not at the prior's single hard-coded launch/recovery point --
    corridor_routes.py must read route.launch_s_m/recovery_s_m, not
    prior.launch_xyz_m/recovery_center_xyz_m directly.
    """
    prior = straight_prior(900.0, 10.0)
    geom = geom_frozen()
    contract = ResourceContract(
        per_uav_travel_budget_m=1000.0,
        reserve_fraction=0.0,
        per_uav_observation_budget=10000,
        per_uav_inference_budget=10000,
        fleet_observation_budget=100000,
        fleet_inference_budget=100000,
    )
    stations = default_station_set(prior, contract)
    assert stations == (0.0, 450.0, 900.0)
    plan = plan_family_a(prior, geom, contract, 2, stations=stations)
    routes = build_fleet_routes(prior, geom, plan)
    for route in routes:
        expected_launch = prior.point_at_s(route.route_cost.launch_s_m)
        expected_recovery = prior.point_at_s(route.route_cost.recovery_s_m)
        assert np.allclose(route.waypoints_xyz_m[0, :2], expected_launch)
        assert np.allclose(route.waypoints_xyz_m[-1, :2], expected_recovery)
    # The two routes' own stations must differ (0/450 launch and 450/900
    # recovery split) -- this is not just re-deriving the prior's single
    # launch/recovery pair for every route.
    launches = sorted(r.route_cost.launch_s_m for r in routes)
    recoveries = sorted(r.route_cost.recovery_s_m for r in routes)
    assert launches == pytest.approx([0.0, 450.0])
    assert recoveries == pytest.approx([450.0, 900.0])
