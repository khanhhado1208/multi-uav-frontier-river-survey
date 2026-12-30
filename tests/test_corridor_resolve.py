"""Generic online re-solve tests (reverse-science execution section 6):
completed-work removal, resource retention, reassignment, ordered routes,
recovery feasibility, infeasibility reporting, determinism, baseline
equivalence, safe workload insertion. No semantic rule (`g`) is exercised
here -- these are pure mechanics tests against synthetic corridors.
"""

import math

import numpy as np
import pytest

from semantic_uav_coverage.corridor_allocation import (
    ResourceContract,
    default_station_set,
    plan_family_a,
)
from semantic_uav_coverage.corridor_prior import CorridorPrior, WidthBlock
from semantic_uav_coverage.corridor_resolve import (
    ResolveError,
    UAVProgress,
    resolve_remaining_workload,
)
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
)


def geom_frozen() -> CoverageGeometry:
    fp = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    return CoverageGeometry.from_footprint(fp, 0.2, 0.5)


def straight_prior(length_m=900.0, width_m=10.0, n_vertices=37) -> CorridorPrior:
    xs = np.linspace(0, length_m, n_vertices)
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


def station_contract() -> ResourceContract:
    return ResourceContract(
        per_uav_travel_budget_m=1000.0,
        reserve_fraction=0.0,
        per_uav_observation_budget=10000,
        per_uav_inference_budget=10000,
        fleet_observation_budget=100000,
        fleet_inference_budget=100000,
    )


def test_1_completed_work_is_removed_from_remaining_demand():
    """A bin marked n=0 (fully covered) must never be re-surveyed."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    remaining = n_per_bin.copy()
    remaining[:18] = 0  # [0, 450) already fully covered
    stations = default_station_set(prior, contract)
    uav = (UAVProgress(0, 450.0, 450.0, 19),)  # already flew [0,450)
    result = resolve_remaining_workload(
        prior, geom, contract, edges, remaining, uav, stations
    )
    assert result.feasible
    route = result.routes[0]
    assert route.s_start_m >= 450.0 - 1e-6
    assert route.new_distance_m == pytest.approx(450.0)  # only [450,900) surveyed


def test_2_consumed_resource_is_retained_not_reset():
    """A route re-solved for a UAV that already spent distance/captures must
    charge total = consumed + new, never just `new` alone (no free reset)."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uav = (UAVProgress(0, 0.0, consumed_distance_m=300.0, consumed_captures=13),)
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uav, stations
    )
    route = result.routes[0]
    assert route.consumed_distance_m == 300.0
    assert route.total_charged_distance_m == pytest.approx(
        route.consumed_distance_m + route.new_distance_m
    )
    assert route.total_charged_captures == route.consumed_captures + route.new_captures
    # 300 consumed + the full 900 m reach survey must now exceed the 1000 m
    # budget -- the re-solve must REPORT that, not silently under-charge.
    assert not route.feasible
    assert any(
        "exceeds per-UAV budget" in reason for reason in route.infeasibility_reasons
    )


def test_3_remaining_work_can_be_reassigned_between_uavs():
    """With one UAV much closer to the outstanding work than another, the
    re-solve must not blindly preserve an index-order pairing -- it must
    assign ranges by actual cost."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    remaining = n_per_bin.copy()
    remaining[:18] = 0  # only [450, 900) remains
    stations = default_station_set(prior, contract)
    # UAV 0 is far from the outstanding work; UAV 1 is already there.
    uavs = (
        UAVProgress(0, 0.0, 0.0, 0),
        UAVProgress(1, 450.0, 0.0, 0),
    )
    result = resolve_remaining_workload(
        prior, geom, contract, edges, remaining, uavs, stations
    )
    assert result.feasible
    by_uav = {r.uav_index: r for r in result.routes}
    # UAV 1 (already at the work) must get the real survey range; UAV 0
    # (far away) must get the empty range with pure idle transit.
    assert by_uav[1].new_captures > 0
    assert by_uav[0].new_captures == 0


def test_4_ordered_routes_are_rebuilt_with_explicit_ranges():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uavs = (UAVProgress(0, 0.0, 0.0, 0), UAVProgress(1, 450.0, 0.0, 0))
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    ranges = sorted((r.s_start_m, r.s_end_m) for r in result.routes)
    assert ranges[0][1] == pytest.approx(ranges[1][0])  # contiguous, no gap/overlap
    assert ranges[0][0] == pytest.approx(0.0)
    assert ranges[-1][1] == pytest.approx(prior.length_m)


def test_5_recovery_remains_at_an_admitted_station():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uavs = (UAVProgress(0, 0.0, 0.0, 0), UAVProgress(1, 450.0, 0.0, 0))
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    for route in result.routes:
        assert any(math.isclose(route.recovery_s_m, s, abs_tol=1e-6) for s in stations)


def test_6_infeasibility_is_reported_not_hidden():
    """A UAV that has already consumed nearly its whole budget must be
    reported infeasible for any nonzero remaining demand, never silently
    passed."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uav = (UAVProgress(0, 0.0, consumed_distance_m=999.0, consumed_captures=0),)
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uav, stations
    )
    assert not result.feasible
    assert not result.routes[0].feasible
    assert result.infeasibility_reasons


def test_7_deterministic_across_repeated_calls():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uavs = (UAVProgress(0, 0.0, 0.0, 0), UAVProgress(1, 450.0, 0.0, 0))
    first = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    second = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    assert first.makespan_m == second.makespan_m
    assert [(r.uav_index, r.s_start_m, r.s_end_m) for r in first.routes] == [
        (r.uav_index, r.s_start_m, r.s_end_m) for r in second.routes
    ]


def test_8_resolving_unchanged_demand_reproduces_the_original_plan():
    """Zero consumption, UAVs positioned at their own original plan's
    station: re-solving unchanged demand must reproduce the SAME per-UAV
    ranges and the SAME makespan as the original stationed allocation."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    stations = default_station_set(prior, contract)
    original = plan_family_a(prior, geom, contract, 2, stations=stations)
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    uavs = tuple(
        UAVProgress(r.uav_index, r.launch_s_m, 0.0, 0) for r in original.routes
    )
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    assert result.makespan_m == pytest.approx(original.makespan_m)
    original_ranges = sorted((r.s_start_m, r.s_end_m) for r in original.routes)
    resolved_ranges = sorted((r.s_start_m, r.s_end_m) for r in result.routes)
    assert original_ranges == pytest.approx(resolved_ranges)


def test_9_additional_workload_can_be_inserted_without_corrupting_history():
    """Increasing a bin's remaining lane count above the ORIGINAL prior's
    static demand (newly discovered workload) must be picked up, while the
    untouched, already-consumed history of other UAVs is left exactly as
    given -- never re-derived or rewritten by this module."""
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    augmented = n_per_bin.copy()
    augmented[17] = 2  # newly discovered extra lane just before the midpoint
    uavs = (
        UAVProgress(0, 0.0, consumed_distance_m=123.4, consumed_captures=5),
        UAVProgress(1, 450.0, 0.0, 0),
    )
    result = resolve_remaining_workload(
        prior, geom, contract, edges, augmented, uavs, stations
    )
    assert result.feasible
    by_uav = {r.uav_index: r for r in result.routes}
    assert by_uav[0].consumed_distance_m == 123.4  # untouched history
    assert by_uav[0].consumed_captures == 5
    assert max(r.n_lanes for r in result.routes) >= 2  # extra lane picked up


def test_10_more_active_uavs_than_remaining_bins_is_a_clean_error():
    prior = straight_prior(length_m=50.0, n_vertices=3)
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uavs = tuple(UAVProgress(i, 0.0, 0.0, 0) for i in range(len(n_per_bin) + 5))
    result = resolve_remaining_workload(
        prior, geom, contract, edges, n_per_bin, uavs, stations
    )
    assert not result.feasible
    assert result.routes == ()


def test_uavprogress_rejects_negative_state():
    with pytest.raises(ResolveError):
        UAVProgress(0, -1.0, 0.0, 0)
    with pytest.raises(ResolveError):
        UAVProgress(0, 0.0, -1.0, 0)
    with pytest.raises(ResolveError):
        UAVProgress(0, 0.0, 0.0, -1)


def test_duplicate_uav_index_is_rejected():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    stations = default_station_set(prior, contract)
    uavs = (UAVProgress(0, 0.0, 0.0, 0), UAVProgress(0, 450.0, 0.0, 0))
    with pytest.raises(ResolveError):
        resolve_remaining_workload(
            prior, geom, contract, edges, n_per_bin, uavs, stations
        )
