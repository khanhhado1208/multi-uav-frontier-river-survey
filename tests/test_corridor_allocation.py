"""Tests for corridor_allocation.py: route-cost accounting (transit, survey,
recovery, reserve, sensing), infeasible-route rejection, exact family A/B/C
assignment on small synthetic corridors, minimum_feasible_uav_count, and
maximum_feasible_corridor_length_m.

All synthetic corridors here are small (<=8 bins) so the O(J^2) DP runs in
milliseconds -- exactness is checked against hand-derivable expected values,
not against the real ~79-bin corridor (which is covered separately by the
`map_geom --check/plan` CLI output, not by the fast unit-test suite).
"""

import math

import numpy as np
import pytest

from semantic_uav_coverage.corridor_allocation import (
    ResourceContract,
    best_feasible_plan,
    default_station_set,
    maximum_feasible_corridor_length_m,
    minimum_feasible_uav_count,
    plan_family_a,
    plan_family_b,
    plan_family_c,
    route_cost_for_lane,
    route_cost_for_segment,
)
from semantic_uav_coverage.corridor_prior import (
    CorridorPrior,
    WidthBlock,
    truncate_prior,
)
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
    max_lanes_in_interval,
)


def geom_frozen() -> CoverageGeometry:
    fp = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    return CoverageGeometry.from_footprint(fp, 0.2, 0.5)


def straight_prior(length_m=200.0, width_m=40.0, n_vertices=9) -> CorridorPrior:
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


def uneven_prior(length_m=200.0) -> CorridorPrior:
    """Narrow-wide-narrow: middle 100 m block needs 3 lanes, ends need 1."""
    xs = np.linspace(0, length_m, 9)
    vertices = np.column_stack([xs, np.zeros_like(xs)])
    return CorridorPrior(
        vertices_xy_m=vertices,
        s_values_m=xs.copy(),
        width_blocks=(
            WidthBlock(0.0, 50.0, 30.0),
            WidthBlock(50.0, 150.0, 180.0),
            WidthBlock(150.0, 200.0, 30.0),
        ),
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


def test_route_cost_for_segment_transit_survey_recovery_accounting():
    prior = straight_prior(length_m=100.0, width_m=30.0)
    geom = geom_frozen()
    contract = ResourceContract()
    cost = route_cost_for_segment(prior, geom, contract, 20.0, 60.0, 1)
    assert math.isclose(cost.transit_out_m, 20.0)
    assert math.isclose(cost.transit_back_m, 100.0 - 60.0)
    assert math.isclose(cost.survey_m, 40.0, rel_tol=1e-9)  # 1 lane, span 40m
    assert math.isclose(cost.total_distance_m, 20.0 + 40.0 + 40.0, rel_tol=1e-9)
    assert math.isclose(cost.reserve_m, contract.reserve_m)


def test_route_cost_for_segment_reports_infeasibility_reason_over_budget():
    prior = straight_prior(length_m=5000.0, width_m=30.0, n_vertices=3)
    geom = geom_frozen()
    contract = ResourceContract()
    cost = route_cost_for_segment(prior, geom, contract, 0.0, 5000.0, 1)
    assert not cost.feasible
    assert any("exceeds per-UAV budget" in r for r in cost.infeasibility_reasons)


def test_route_cost_for_segment_reports_observation_budget_violation():
    prior = straight_prior(length_m=100.0, width_m=30.0)
    geom = geom_frozen()
    contract = ResourceContract(
        per_uav_observation_budget=2, per_uav_inference_budget=2
    )
    cost = route_cost_for_segment(prior, geom, contract, 0.0, 100.0, 1)
    assert not cost.feasible
    assert any("observations" in r for r in cost.infeasibility_reasons)
    assert any("inferences" in r for r in cost.infeasibility_reasons)


def test_route_cost_for_lane_zero_transit_out_and_back():
    prior = straight_prior(length_m=100.0)
    geom = geom_frozen()
    contract = ResourceContract()
    cost = route_cost_for_lane(prior, geom, contract, 0.0, layout="B")
    assert cost.transit_out_m == 0.0
    assert cost.transit_back_m == 0.0
    assert math.isclose(cost.total_distance_m, 100.0, rel_tol=1e-9)


def test_family_a_two_uavs_exact_split_on_uniform_corridor():
    """A uniform corridor with 1 lane everywhere: 2 UAVs should split into
    two equal-ish halves (min-max makespan), each ~ L/2 transit-survey mix.
    """
    prior = straight_prior(length_m=200.0, width_m=30.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 2)
    assert not plan.rejected
    assert len(plan.routes) == 2
    # Progression preserved: segments are contiguous and increasing.
    assert plan.routes[0].s_end_m == plan.routes[1].s_start_m
    assert plan.routes[0].s_start_m == 0.0
    assert math.isclose(plan.routes[-1].s_end_m, prior.length_m, rel_tol=1e-6)
    # On a uniform 1-lane corridor, each UAV's cost is L - segment_length +
    # segment_length = L (transit_out + survey + transit_back == L exactly
    # for n_lanes=1), so BOTH should cost exactly L regardless of split.
    for route in plan.routes:
        assert math.isclose(route.total_distance_m, prior.length_m, rel_tol=1e-6)


def test_family_a_gives_a_valid_contiguous_covering_partition():
    """On the narrow-wide-narrow corridor, family A's 3-way split must be a
    valid, contiguous, full-coverage partition, and at least one resulting
    segment must correctly reflect the wide (3-lane) block (min-max ties
    between which exact boundary absorbs the wide block are legitimate DP
    outcomes -- not asserted to be one specific "clean" partition).
    """
    prior = uneven_prior(length_m=200.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_a(prior, geom, contract, 3)
    assert not plan.rejected
    routes = sorted(plan.routes, key=lambda r: r.s_start_m)
    assert routes[0].s_start_m == 0.0
    assert math.isclose(routes[-1].s_end_m, prior.length_m, rel_tol=1e-6)
    for a, b in zip(routes, routes[1:]):
        assert math.isclose(a.s_end_m, b.s_start_m, rel_tol=1e-6)
    assert any(r.n_lanes == 3 for r in routes)  # the wide block is reflected somewhere


def test_family_a_makespan_beats_the_single_naive_segment():
    """The 3-way DP split must never be WORSE than doing nothing (1 UAV
    covering the whole corridor) -- a basic sanity floor on the DP."""
    prior = uneven_prior(length_m=200.0)
    geom = geom_frozen()
    contract = generous_contract()
    naive = plan_family_a(prior, geom, contract, 1)
    split = plan_family_a(prior, geom, contract, 3)
    assert split.makespan_m <= naive.makespan_m + 1e-6


def test_family_b_requires_enough_uavs_for_widest_bin():
    # Uniform width needing 3 lanes everywhere: family B (one fixed-offset
    # lane over the WHOLE reach) is only admissible when n_j is constant
    # (defect D2, MAP_LOGISTICS_SUCCESSOR_011.md); a varying-width prior is
    # covered separately by test_family_b_rejected_when_lane_count_varies.
    prior = straight_prior(length_m=200.0, width_m=180.0)
    geom = geom_frozen()
    contract = generous_contract()
    plan_ok = plan_family_b(prior, geom, contract, 3)
    assert not plan_ok.rejected
    plan_short = plan_family_b(prior, geom, contract, 2)
    assert plan_short.rejected
    assert "required lanes" in plan_short.rejection_reason


def test_family_b_rejected_when_lane_count_varies():
    """Family B flies one fixed-offset lane the length of the WHOLE reach;
    over a bin whose own required lane count is smaller, that lane lies
    outside the effective width -- off the water, which freeze section 4.4
    forbids. MAP_LOGISTICS_SUCCESSOR_011.md records this as defect D2; family
    B must therefore be rejected outright on any corridor whose lane
    requirement is not constant, however many UAVs are offered.
    """
    prior = uneven_prior(length_m=200.0)  # widest bin needs 3 lanes, ends need 1
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_b(prior, geom, contract, 3)
    assert plan.rejected
    assert "D2" in plan.rejection_reason


def test_family_b_center_lane_shorter_than_outer_lanes_on_straight_corridor():
    """On a perfectly STRAIGHT synthetic corridor (no curvature), a lane's
    own geometric length is independent of its lateral offset -- only the
    entry/exit hop (2*|offset|) differs. So the center lane (offset 0, hop
    0) must be strictly shorter than the two outer, symmetric +/-offset
    lanes, and those two outer lanes -- being mirror images on a straight
    line -- must match each other exactly.
    """
    prior = straight_prior(length_m=200.0, width_m=180.0)  # uniform 3-lane width
    geom = geom_frozen()
    contract = generous_contract()
    plan = plan_family_b(prior, geom, contract, 3)
    totals = sorted(r.total_distance_m for r in plan.routes)
    assert math.isclose(
        totals[0], prior.length_m, rel_tol=1e-9
    )  # center lane: pure span, no hop
    assert math.isclose(
        totals[1], totals[2], rel_tol=1e-9
    )  # symmetric outer lanes match on a straight line
    assert totals[1] > totals[0]  # outer lanes pay the entry/exit hop, center does not


def test_family_c_never_duplicates_lane_offsets_within_a_segment():
    """Direct regression check for the bug found during implementation:
    when N UAVs share ONE segment that truly requires n>1 lanes, their
    individual n_lanes must SUM to (at least) the segment's true
    requirement, never each independently re-claim the full requirement
    (which would mean every UAV flies the SAME re-centered single lane,
    silently duplicating coverage instead of splitting it).
    """
    prior = uneven_prior(length_m=200.0)
    geom = geom_frozen()
    contract = generous_contract()
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    plan = plan_family_c(prior, geom, contract, 3)
    assert not plan.rejected
    from collections import defaultdict

    groups = defaultdict(list)
    for r in plan.routes:
        groups[(round(r.s_start_m, 3), round(r.s_end_m, 3))].append(r)
    for (s_start, s_end), routes in groups.items():
        if len(routes) <= 1:
            continue
        true_requirement = max_lanes_in_interval(edges, n_per_bin, s_start, s_end)
        if true_requirement <= 1:
            continue  # nothing to split; every sharer legitimately flies 1 lane
        assert not all(r.n_lanes == true_requirement for r in routes), (
            f"segment [{s_start},{s_end}) needs {true_requirement} lanes but "
            f"every one of its {len(routes)} sharing UAVs independently claims "
            f"{true_requirement} -- lanes are being duplicated, not split"
        )
        assert sum(r.n_lanes for r in routes) >= true_requirement


def test_best_feasible_plan_picks_minimum_makespan_among_feasible():
    prior = straight_prior(length_m=200.0, width_m=30.0)
    geom = geom_frozen()
    contract = generous_contract()
    result = best_feasible_plan(prior, geom, contract, 2)
    assert result.chosen.feasible
    for candidate in result.candidates:
        if not candidate.rejected and candidate.feasible:
            assert result.chosen.makespan_m <= candidate.makespan_m + 1e-6


def test_minimum_feasible_uav_count_finds_n_star_on_easy_corridor():
    prior = straight_prior(length_m=100.0, width_m=30.0)
    geom = geom_frozen()
    contract = ResourceContract()  # real frozen budget
    report = minimum_feasible_uav_count(prior, geom, contract, n_max=5)
    assert report["n_star"] is not None
    assert report["n_star"] >= 1
    for attempt in report["attempts"][: report["n_star"] - 1]:
        assert not attempt["feasible"]


def test_minimum_feasible_uav_count_reports_infeasible_when_truly_infeasible():
    # A coarse bin width keeps J small (here J=50) even for a long corridor,
    # so the O(N*J^2) search stays fast; the point under test is the
    # INFEASIBLE outcome/report shape, not fine-grained bin resolution.
    prior = straight_prior(
        length_m=5000.0, width_m=30.0, n_vertices=3
    )  # far beyond any UAV's one-way budget
    geom = geom_frozen()
    contract = ResourceContract(delta_s_bin_m=100.0)
    report = minimum_feasible_uav_count(prior, geom, contract, n_max=3)
    assert report["n_star"] is None
    assert "INFEASIBLE" in report["binding_constraint"]


def test_lane_accounting_exact_is_never_worse_than_conservative():
    """Gate E1 opt-in: 'exact' must never charge MORE than 'conservative'
    for the same n_uavs (it removes over-charging, never adds it), and on
    an uneven corridor with a genuine narrow/wide/narrow split it must
    charge strictly LESS for a single-segment (n_uavs=1) plan, since the
    conservative path charges the whole span at the widest bin's 3 lanes
    while exact charges each of the narrow ends at their own 1 lane."""
    prior = uneven_prior()
    geom = geom_frozen()
    contract = generous_contract()

    conservative = plan_family_a(prior, geom, contract, 1)
    exact = plan_family_a(prior, geom, contract, 1, lane_accounting="exact")
    assert not conservative.rejected and not exact.rejected
    assert exact.makespan_m < conservative.makespan_m

    with pytest.raises(ValueError):
        plan_family_a(prior, geom, contract, 1, lane_accounting="bogus")


def test_lane_accounting_default_is_unchanged_conservative_behaviour():
    """The default (omitted) lane_accounting must reproduce EXACTLY the
    same makespan as explicitly passing 'conservative' -- every existing
    citation of this function's output must stay reproducible."""
    prior = uneven_prior()
    geom = geom_frozen()
    contract = generous_contract()
    default = plan_family_a(prior, geom, contract, 2)
    explicit = plan_family_a(prior, geom, contract, 2, lane_accounting="conservative")
    assert default.makespan_m == explicit.makespan_m
    assert [r.total_distance_m for r in default.routes] == [
        r.total_distance_m for r in explicit.routes
    ]


def test_lane_accounting_exact_plumbs_through_best_feasible_plan_and_n_star():
    prior = uneven_prior()
    geom = geom_frozen()
    contract = generous_contract()
    result = best_feasible_plan(prior, geom, contract, 1, lane_accounting="exact")
    assert not result.chosen.rejected

    report = minimum_feasible_uav_count(
        prior, geom, contract, n_max=3, lane_accounting="exact"
    )
    assert report["lane_accounting"] == "exact"
    assert report["n_star"] is not None


def test_maximum_feasible_corridor_length_for_n3_is_bounded_and_monotone_sane():
    prior = straight_prior(length_m=3000.0, width_m=30.0, n_vertices=13)
    geom = geom_frozen()
    contract = ResourceContract(
        delta_s_bin_m=100.0
    )  # keep J small (~30) for a fast bisection

    def build(length_m):
        return truncate_prior(prior, length_m)

    result = maximum_feasible_corridor_length_m(
        build,
        geom,
        contract,
        3,
        length_hi_m=3000.0,
        length_lo_m=100.0,
        tolerance_m=25.0,
    )
    max_len = result["max_feasible_length_m"]
    assert 0.0 < max_len <= 3000.0
    # Sanity: just below the found max should be feasible; the result
    # itself is the boundary, not a further-refined feasible point, so we
    # only assert it is in a sane range relative to the per-UAV budget.
    assert (
        max_len < ResourceContract().per_uav_travel_budget_m * 3
    )  # loose upper sanity bound


def test_maximum_feasible_length_zero_when_even_shortest_bracket_infeasible():
    prior = straight_prior(
        length_m=100.0, width_m=500.0, n_vertices=3
    )  # absurdly wide -> many lanes required
    geom = geom_frozen()
    contract = ResourceContract(
        per_uav_observation_budget=1,
        per_uav_inference_budget=1,
        fleet_observation_budget=1,
        fleet_inference_budget=1,
    )

    def build(length_m):
        return truncate_prior(prior, length_m)

    result = maximum_feasible_corridor_length_m(
        build, geom, contract, 3, length_hi_m=100.0, length_lo_m=10.0
    )
    assert result["feasible_at_lo"] is False
    assert result["max_feasible_length_m"] == 0.0


def station_contract() -> ResourceContract:
    """R_usable = 1000 m, half_usable = 500 m -- picked so a 900 m corridor
    gets exactly 2 outcome-independent legs (K=ceil(900/500)=2), stations at
    0, 450, 900 m (MAP_LOGISTICS_SUCCESSOR_011.md section 8.1, rule L1)."""
    return ResourceContract(
        per_uav_travel_budget_m=1000.0,
        reserve_fraction=0.0,
        per_uav_observation_budget=10000,
        per_uav_inference_budget=10000,
        fleet_observation_budget=100000,
        fleet_inference_budget=100000,
    )


def test_default_station_set_depends_only_on_length_and_budget():
    contract = station_contract()
    narrow = straight_prior(length_m=900.0, width_m=10.0, n_vertices=37)
    wide = straight_prior(length_m=900.0, width_m=300.0, n_vertices=37)
    stations_narrow = default_station_set(narrow, contract)
    stations_wide = default_station_set(wide, contract)
    assert stations_narrow == pytest.approx((0.0, 450.0, 900.0))
    # Outcome-independence (rule L1): identical station set regardless of
    # width/lane demand, since it depends only on length and the budget.
    assert stations_narrow == pytest.approx(stations_wide)


def test_plan_family_a_with_stations_removes_far_end_transit():
    """Without stations, splitting a 900 m corridor into 2 contiguous
    segments still forces each UAV to transit the full 450 m to/from the
    single shared launch(0)/recovery(L) pair, so total_distance_m == 900 for
    both. With admitted mid-corridor stations at {0, 450, 900}, each segment
    can launch and recover at its OWN boundary, eliminating that far-end
    transit entirely (total_distance_m == pure survey length == 450).
    """
    prior = straight_prior(length_m=900.0, width_m=10.0, n_vertices=37)
    geom = geom_frozen()
    contract = station_contract()

    unstationed = plan_family_a(prior, geom, contract, 2)
    assert not unstationed.rejected
    assert unstationed.makespan_m == pytest.approx(900.0)

    stations = default_station_set(prior, contract)
    stationed = plan_family_a(prior, geom, contract, 2, stations=stations)
    assert not stationed.rejected
    assert stationed.makespan_m == pytest.approx(450.0)
    for route in stationed.routes:
        assert route.transit_out_m == pytest.approx(0.0, abs=1e-6)
        assert route.transit_back_m == pytest.approx(0.0, abs=1e-6)
        assert any(math.isclose(route.launch_s_m, s, abs_tol=1e-6) for s in stations)
        assert any(math.isclose(route.recovery_s_m, s, abs_tol=1e-6) for s in stations)


def test_plan_family_b_rejects_regardless_of_stations_when_lane_count_varies():
    prior = uneven_prior(length_m=200.0)
    geom = geom_frozen()
    contract = generous_contract()
    stations = default_station_set(prior, contract)
    plan = plan_family_b(prior, geom, contract, 3, stations=stations)
    assert plan.rejected
    assert "D2" in plan.rejection_reason
