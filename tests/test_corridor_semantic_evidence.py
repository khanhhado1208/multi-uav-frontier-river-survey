"""Gate E2 tests: hand-verified bin-evidence aggregation on a synthetic
straight corridor with a hand-built SharedSemanticMap2D (no
projection pipeline -- observations are injected directly).
"""

import numpy as np
import pytest

from semantic_uav_coverage.corridor_prior import CorridorPrior, WidthBlock
from semantic_uav_coverage.corridor_semantic_evidence import (
    bin_evidence,
    planned_lane_count_if_unresolved,
)
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    lanes_required,
)
from semantic_uav_coverage.mapping import (
    ProjectedSemanticObservation,
    SharedSemanticMap2D,
    WorldGridSpec,
)


def straight_prior(length_m=100.0, width_m=20.0) -> CorridorPrior:
    xs = np.linspace(0, length_m, 5)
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


def grid_5m() -> WorldGridSpec:
    return WorldGridSpec(
        x_min_m=0.0, x_max_m=100.0, y_min_m=-50.0, y_max_m=50.0,
        resolution_m=5.0, ground_plane_z_m=25.0,
    )


def geom_frozen() -> CoverageGeometry:
    fp = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    return CoverageGeometry.from_footprint(fp, 0.2, 0.5)


def _mark_observed(shared_map: SharedSemanticMap2D, rows, columns, relevance: float) -> None:
    shared_map.update(
        ProjectedSemanticObservation(
            uav_id="uav0",
            semantic_query=shared_map.semantic_query,
            cell_rows=np.array(rows, dtype=np.int64),
            cell_columns=np.array(columns, dtype=np.int64),
            relevance_values=np.full(len(rows), relevance, dtype=np.float64),
        )
    )


def test_bin_evidence_upper_half_observed_matches_hand_computation():
    """Single bin [0,50): mark every grid cell with world y >= 0 (rows
    10..19 at resolution 5, y_min=-50) and x < 50 (bin0's own extent, cols
    0..9) as observed with relevance 0.8. The 3 default s-samples land at
    s=0,25,50 -> columns 0,5,10; the 5 default lateral samples land at
    y=10,5,0,-5,-10 -> rows 12,11,10,9,8. Column 10 (s=50, the bin's own
    far edge) falls just outside the marked col<50 region, so 2 of the 3
    columns are marked; of those, 3 of the 5 rows (12,11,10) are in the
    marked upper half, giving a hand-derivable 2x3=6 observed cells out of
    3x5=15 total distinct cells.
    """
    prior = straight_prior()
    shared_map = SharedSemanticMap2D(grid_5m(), "water")

    rows, cols = [], []
    for row in range(10, 20):
        for col in range(10):  # x < 50 only -- bin0's own extent
            rows.append(row)
            cols.append(col)
    _mark_observed(shared_map, rows, cols, relevance=0.8)

    edges = np.array([0.0, 50.0])
    evidence = bin_evidence(shared_map, prior, edges)
    assert len(evidence) == 1

    bin0 = evidence[0]
    assert bin0.geometric_observation_fraction == pytest.approx(6 / 15)
    assert bin0.admitted_survey_fraction == pytest.approx(6 / 15)
    assert bin0.mean_observed_relevance == pytest.approx(0.8)
    assert bin0.completed_survey_arc_length_m == pytest.approx((6 / 15) * 50.0)
    assert bin0.unresolved_arc_length_m == pytest.approx((9 / 15) * 50.0)
    assert bin0.completed_survey_arc_length_m + bin0.unresolved_arc_length_m == pytest.approx(50.0)


def test_bin_evidence_reports_none_relevance_and_full_unresolved_when_unobserved():
    prior = straight_prior()
    shared_map = SharedSemanticMap2D(grid_5m(), "water")
    edges = np.array([0.0, 100.0])
    evidence = bin_evidence(shared_map, prior, edges)
    assert len(evidence) == 1
    assert evidence[0].mean_observed_relevance is None
    assert evidence[0].geometric_observation_fraction == 0.0
    assert evidence[0].unresolved_arc_length_m == pytest.approx(100.0)


def test_bin_evidence_outside_grid_bounds_reports_zero_cells_not_an_error():
    """A prior extending outside the map grid's world bounds must not
    raise -- it must report the bin as having zero sampled cells (the
    "nothing observed here yet" state), never an error."""
    prior = straight_prior(length_m=1000.0)  # extends far past grid_5m()'s x_max=100
    shared_map = SharedSemanticMap2D(grid_5m(), "water")
    edges = np.array([900.0, 1000.0])
    evidence = bin_evidence(shared_map, prior, edges)
    assert evidence[0].geometric_observation_fraction == 0.0
    assert evidence[0].mean_observed_relevance is None
    assert evidence[0].unresolved_arc_length_m == pytest.approx(100.0)


def test_bin_evidence_observing_more_cells_never_decreases_fraction():
    prior = straight_prior()
    shared_map = SharedSemanticMap2D(grid_5m(), "water")
    edges = np.array([0.0, 50.0])
    before = bin_evidence(shared_map, prior, edges)[0].geometric_observation_fraction
    _mark_observed(shared_map, [10], [0], relevance=0.5)
    after = bin_evidence(shared_map, prior, edges)[0].geometric_observation_fraction
    assert after >= before


def test_bin_evidence_rejects_degenerate_sampling_parameters():
    prior = straight_prior()
    shared_map = SharedSemanticMap2D(grid_5m(), "water")
    edges = np.array([0.0, 100.0])
    with pytest.raises(ValueError):
        bin_evidence(shared_map, prior, edges, s_samples_per_bin=1)
    with pytest.raises(ValueError):
        bin_evidence(shared_map, prior, edges, lateral_samples=1)
    with pytest.raises(ValueError):
        bin_evidence(shared_map, prior, edges, min_valid_observation_count=0)


def test_planned_lane_count_if_unresolved_gates_on_evidence_not_relevance():
    prior = straight_prior(width_m=200.0)  # wide enough to need multiple lanes
    geom = geom_frozen()
    resolved = _fake_evidence(unresolved_m=0.0)
    unresolved = _fake_evidence(unresolved_m=10.0)

    assert planned_lane_count_if_unresolved(prior, geom, 50.0, resolved) == 0
    expected = lanes_required(prior.effective_width_at_s(50.0), geom.lane_spacing_m)
    assert planned_lane_count_if_unresolved(prior, geom, 50.0, unresolved) == expected


def _fake_evidence(unresolved_m: float):
    from semantic_uav_coverage.corridor_semantic_evidence import BinEvidence

    return BinEvidence(
        bin_index=0,
        s_start_m=0.0,
        s_end_m=50.0,
        mean_observed_relevance=0.99,  # deliberately irrelevant to the gate
        geometric_observation_fraction=1.0,
        admitted_survey_fraction=1.0 if unresolved_m == 0.0 else 0.0,
        completed_survey_arc_length_m=50.0 - unresolved_m,
        unresolved_arc_length_m=unresolved_m,
    )
