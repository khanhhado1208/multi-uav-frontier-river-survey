"""Gate E3: engineering integration test only -- deterministic fixtures,
no live sensing, no simulator, no replay-from-RGB. Demonstrates that an
admissible evidence update (Gate E2's `bin_evidence`) can MECHANICALLY
produce an updated residual workload and invoke the existing, unmodified
`corridor_resolve.resolve_remaining_workload` -- nothing more.

This file does NOT exercise or claim anything about the preregistered
residual-demand rule `g` in `SEMANTIC_MECHANISM_PREREGISTRATION.md`. The
`g_placeholder_for_integration_test_only` function below is a trivial,
deliberately unnamed-as-"g" stand-in defined ONLY in this test module, for
wiring verification. It must never be cited as evidence of the candidate
mechanism's behavior or novelty, and (checked by
`test_placeholder_name_is_confined_to_this_test_file` below) its name
must never appear anywhere outside this one file.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np
import pytest

from semantic_uav_coverage.corridor_allocation import (
    ResourceContract,
    default_station_set,
)
from semantic_uav_coverage.corridor_prior import CorridorPrior, WidthBlock
from semantic_uav_coverage.corridor_resolve import UAVProgress, resolve_remaining_workload
from semantic_uav_coverage.corridor_semantic_evidence import (
    BinEvidence,
    bin_evidence,
    planned_lane_count_if_unresolved,
)
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
)
from semantic_uav_coverage.mapping import (
    ProjectedSemanticObservation,
    SharedSemanticMap2D,
    WorldGridSpec,
)

ROOT = Path(__file__).resolve().parents[1]


def g_placeholder_for_integration_test_only(
    evidence: tuple[BinEvidence, ...],
    prior: CorridorPrior,
    geometry: CoverageGeometry,
) -> tuple[np.ndarray, np.ndarray]:
    """Trivial placeholder residual-demand mapping for wiring verification
    ONLY. Not the preregistered g; carries no semantic-specific logic of
    its own beyond `corridor_semantic_evidence.planned_lane_count_if_
    unresolved`'s pure units bridge. See this module's own docstring."""
    edges = np.array([evidence[0].s_start_m] + [e.s_end_m for e in evidence])
    remaining = np.array(
        [
            planned_lane_count_if_unresolved(
                prior, geometry, (e.s_start_m + e.s_end_m) / 2.0, e
            )
            for e in evidence
        ]
    )
    return edges, remaining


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
        reserve_fraction=0.10,
        per_uav_observation_budget=10000,
        per_uav_inference_budget=10000,
        fleet_observation_budget=100000,
        fleet_inference_budget=100000,
    )


def grid_for(length_m=900.0) -> WorldGridSpec:
    return WorldGridSpec(
        x_min_m=0.0, x_max_m=length_m, y_min_m=-20.0, y_max_m=20.0,
        resolution_m=5.0, ground_plane_z_m=25.0,
    )


def _mark_fully_observed_up_to(shared_map: SharedSemanticMap2D, x_upper_m: float) -> None:
    """Mark every grid cell with world x < x_upper_m (plus one cell of
    margin, so a sample landing EXACTLY at x_upper_m -- e.g. a bin's own
    edge, when x_upper_m is chosen to equal it -- still falls in a marked
    column) as observed across the WHOLE lateral extent (not just the
    corridor's own envelope) -- generous by construction, since
    bin_evidence only ever samples within the corridor's own
    boundary_at_s envelope regardless."""
    grid = shared_map.grid
    col_upper = int(x_upper_m / grid.resolution_m) + 1
    rows, cols = [], []
    for row in range(grid.rows):
        for col in range(min(col_upper, grid.columns)):
            rows.append(row)
            cols.append(col)
    if not rows:
        return
    shared_map.update(
        ProjectedSemanticObservation(
            uav_id="uav0",
            semantic_query=shared_map.semantic_query,
            cell_rows=np.array(rows, dtype=np.int64),
            cell_columns=np.array(cols, dtype=np.int64),
            relevance_values=np.full(len(rows), 0.9, dtype=np.float64),
        )
    )


def _remaining_from_evidence(prior, geom, contract, shared_map):
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geom)
    evidence = bin_evidence(shared_map, prior, edges)
    return g_placeholder_for_integration_test_only(evidence, prior, geom)


def test_no_completed_work_is_re_awarded():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    _mark_fully_observed_up_to(shared_map, 450.0)
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uav = (UAVProgress(0, 450.0, 450.0, 19),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uav, stations
    )
    assert result.feasible
    route = result.routes[0]
    assert route.s_start_m >= 450.0 - 1e-6
    assert route.new_distance_m == pytest.approx(450.0)


def test_consumed_budget_is_retained_not_reset():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")  # nothing observed yet
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uav = (UAVProgress(0, 0.0, consumed_distance_m=300.0, consumed_captures=13),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uav, stations
    )
    route = result.routes[0]
    assert route.consumed_distance_m == 300.0
    assert route.consumed_captures == 13
    assert route.total_charged_distance_m == pytest.approx(
        route.consumed_distance_m + route.new_distance_m
    )


def test_current_uav_positions_are_retained():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    _mark_fully_observed_up_to(shared_map, 450.0)
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uav = (UAVProgress(0, 450.0, 450.0, 19),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uav, stations
    )
    assert result.routes[0].launch_s_m == pytest.approx(450.0)


def test_reserve_is_protected_when_feasible():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    _mark_fully_observed_up_to(shared_map, 450.0)
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uavs = (UAVProgress(0, 450.0, 450.0, 19), UAVProgress(1, 900.0, 450.0, 19))
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uavs, stations
    )
    assert result.feasible
    for route in result.routes:
        assert (
            route.total_charged_distance_m + contract.reserve_m
            <= contract.per_uav_travel_budget_m + 1e-6
        )


def test_recovery_remains_at_an_admitted_station():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    _mark_fully_observed_up_to(shared_map, 450.0)
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uav = (UAVProgress(0, 450.0, 450.0, 19),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uav, stations
    )
    assert any(
        abs(result.routes[0].recovery_s_m - s) < 1e-6 for s in stations
    )


def test_ordered_ranges_are_contiguous_and_valid():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")  # nothing observed
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uavs = (UAVProgress(0, 0.0, 0.0, 0), UAVProgress(1, 450.0, 0.0, 0))
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uavs, stations
    )
    ranges = sorted((r.s_start_m, r.s_end_m) for r in result.routes)
    for s_start, s_end in ranges:
        assert s_start <= s_end + 1e-6
    assert ranges[0][1] == pytest.approx(ranges[1][0])
    assert ranges[0][0] == pytest.approx(0.0)
    assert ranges[-1][1] == pytest.approx(prior.length_m)


def test_exhausted_uav_is_explicitly_absent_from_routes():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    # UAV 1 already recovered (exhausted) -- simply omitted, per
    # resolve_remaining_workload's own documented contract.
    active = (UAVProgress(0, 0.0, 0.0, 0),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, active, stations
    )
    assert {r.uav_index for r in result.routes} == {0}


def test_infeasibility_is_explicit_not_silently_forced_to_pass():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")  # nothing observed: full demand
    stations = default_station_set(prior, contract)

    remaining_edges, remaining_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    uav = (UAVProgress(0, 0.0, consumed_distance_m=899.0, consumed_captures=0),)
    result = resolve_remaining_workload(
        prior, geom, contract, remaining_edges, remaining_n, uav, stations
    )
    assert not result.feasible
    assert result.infeasibility_reasons
    assert not result.routes[0].feasible


def test_pipeline_is_deterministic_across_repeated_calls():
    prior = straight_prior()
    geom = geom_frozen()
    contract = station_contract()
    shared_map = SharedSemanticMap2D(grid_for(), "water")
    _mark_fully_observed_up_to(shared_map, 450.0)
    stations = default_station_set(prior, contract)
    uavs = (UAVProgress(0, 450.0, 450.0, 19), UAVProgress(1, 900.0, 450.0, 19))

    first_edges, first_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    second_edges, second_n = _remaining_from_evidence(prior, geom, contract, shared_map)
    assert np.array_equal(first_edges, second_edges)
    assert np.array_equal(first_n, second_n)

    first = resolve_remaining_workload(prior, geom, contract, first_edges, first_n, uavs, stations)
    second = resolve_remaining_workload(prior, geom, contract, second_edges, second_n, uavs, stations)
    assert first.makespan_m == second.makespan_m
    assert [(r.uav_index, r.s_start_m, r.s_end_m) for r in first.routes] == [
        (r.uav_index, r.s_start_m, r.s_end_m) for r in second.routes
    ]


def test_placeholder_name_is_confined_to_this_test_file():
    """Cheapest possible guard against the placeholder migrating into a
    novelty claim: its name must never appear in src/, docs/, or tools/."""
    result = subprocess.run(
        [
            "grep",
            "-rl",
            "g_placeholder_for_integration_test_only",
            "src",
            "docs",
            "tools",
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    # grep exit code 1 means "no matches" -- exactly what we want.
    assert result.returncode == 1, (
        "g_placeholder_for_integration_test_only must appear ONLY in this "
        f"test file, but grep found it in: {result.stdout}"
    )
