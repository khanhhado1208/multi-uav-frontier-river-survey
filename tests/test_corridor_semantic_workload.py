"""The successor workload estimator must never pass off a prior as a measurement.

The historical bridge could only return the prior's planned lane count, so a
wrong prior stayed wrong. These tests pin the replacement's contract: what it
measures, what it refuses to claim, and that the perception model's semantics
enter in exactly one injected place.
"""

import numpy as np
import pytest

from semantic_uav_coverage.corridor_semantic_workload import (
    COMPLETED,
    OBSERVED,
    PRIOR,
    UNKNOWN,
    BinSamples,
    bin_workload,
    effective_lane_vector,
    local_channel_width_m,
    workload_provenance,
)
from semantic_uav_coverage.corridor_workload import CameraFootprint, CoverageGeometry

GEOMETRY = CoverageGeometry.from_footprint(
    CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5
)
EDGES = np.array([0.0, 25.0, 50.0])
PRIOR_LANES = [1, 1]


def dense(lo, hi):
    """0.5 m spacing keeps at least three samples in every 2 m walk step."""
    return np.arange(lo, hi + 1e-9, 0.5)


def test_width_recovers_a_symmetric_band():
    offsets = dense(-40.0, 40.0)
    width, limited = local_channel_width_m(offsets, np.ones(len(offsets), dtype=bool))
    assert 75.0 < width < 82.0
    assert limited, "water running to the edge of support must be flagged"


def test_width_excludes_disconnected_water_beyond_a_gap():
    """A meander limb or pond past a dry gap must not widen the channel."""
    offsets = dense(-90.0, 90.0)
    is_target = (np.abs(offsets) <= 30.0) | (np.abs(offsets) >= 50.0)
    width, _ = local_channel_width_m(offsets, is_target)
    assert 55.0 < width < 66.0, width


def test_unobserved_bin_keeps_prior_and_claims_nothing():
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, {}, lambda e: e >= 0.5)
    for state in states:
        assert state.status == PRIOR
        assert state.effective_lanes == state.prior_lanes
        assert state.observed_width_m is None
        assert state.observed_lanes is None
        assert not state.corrects_prior
    assert workload_provenance(states)["corrections"] == 0


def test_evidence_without_a_channel_is_unknown_not_empty():
    """Absence of evidence must not become evidence of absence."""
    offsets = dense(-40.0, 40.0)
    samples = {0: BinSamples(offsets, np.full(len(offsets), 0.02))}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5)
    assert states[0].status == UNKNOWN
    assert states[0].effective_lanes == 1, "must keep the prior, not demand zero work"
    assert states[0].observed_lanes is None
    assert not states[0].corrects_prior


def test_channel_running_past_support_corrects_prior_and_stays_open():
    """Water to the edge of what was seen: width is a lower bound, work remains."""
    offsets = dense(-60.0, 60.0)
    samples = {0: BinSamples(offsets, np.full(len(offsets), 0.9))}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5)
    assert states[0].support_limited
    assert states[0].status == OBSERVED
    assert states[0].observed_width_m > GEOMETRY.lane_spacing_m
    assert states[0].observed_lanes == 2
    # both banks unobserved at 60 m: centred lanes must reach 60 + 35.6 m
    assert states[0].effective_lanes == 3
    assert states[0].corrects_prior
    assert workload_provenance(states)["corrections"] == 1


def test_fully_observed_bounded_channel_is_complete_but_still_a_correction():
    offsets = dense(-60.0, 60.0)
    evidence = np.where(np.abs(offsets) <= 45.0, 0.9, 0.05)
    samples = {0: BinSamples(offsets, evidence)}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5)
    assert not states[0].support_limited
    assert states[0].status == COMPLETED
    assert states[0].effective_lanes == 0
    assert states[0].observed_lanes == 2
    assert states[0].corrects_prior


def test_partially_observed_channel_is_not_complete():
    """A bank beyond the observed strip: the measured channel is not yet covered."""
    offsets = np.concatenate([dense(-60.0, 20.0), dense(55.0, 60.0)])
    evidence = np.where(np.abs(offsets) <= 45.0, 0.9, 0.05)
    samples = {0: BinSamples(offsets, evidence)}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5)
    # the observed part is fully covered, but the right bank lies across an
    # unobserved hole, so the reach stays open and still owes survey
    assert states[0].status == OBSERVED
    assert states[0].support_limited
    assert states[0].effective_lanes >= 2


def test_prior_envelope_coverage_never_completes_a_measured_bin():
    """Seeing the prior's narrow strip must not close a wider measured reach."""
    offsets = dense(-60.0, 60.0)
    samples = {0: BinSamples(offsets, np.full(len(offsets), 0.9))}
    states = bin_workload(
        GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5,
        completed_fraction_by_bin={0: 1.0},
    )
    assert states[0].status == OBSERVED
    assert states[0].effective_lanes == 3


def test_unmeasured_bin_completes_from_envelope_coverage():
    states = bin_workload(
        GEOMETRY, EDGES, PRIOR_LANES, {}, lambda e: e >= 0.5,
        completed_fraction_by_bin={0: 1.0},
    )
    assert states[0].status == COMPLETED
    assert states[0].effective_lanes == 0
    assert states[1].status == PRIOR


def test_binary_mask_and_soft_threshold_agree():
    """Perception semantics enter only through target_rule."""
    offsets = dense(-60.0, 60.0)
    soft = np.where(np.abs(offsets) <= 45.0, 0.9, 0.05)
    mask = (np.abs(offsets) <= 45.0).astype(float)
    a = bin_workload(
        GEOMETRY, EDGES, PRIOR_LANES, {0: BinSamples(offsets, soft)}, lambda e: e >= 0.5
    )
    b = bin_workload(
        GEOMETRY, EDGES, PRIOR_LANES, {0: BinSamples(offsets, mask)}, lambda e: e > 0.5
    )
    assert a[0].observed_lanes == b[0].observed_lanes == 2
    assert a[0].status == b[0].status
    assert a[0].observed_width_m == pytest.approx(b[0].observed_width_m)


def test_effective_lane_vector_matches_bin_order():
    offsets = dense(-60.0, 60.0)
    evidence = np.full(len(offsets), 0.9)  # runs past support: still owed
    states = bin_workload(
        GEOMETRY, EDGES, PRIOR_LANES, {0: BinSamples(offsets, evidence)},
        lambda e: e >= 0.5,
    )
    np.testing.assert_array_equal(effective_lane_vector(states), np.array([3, 1]))
    provenance = workload_provenance(states)
    assert provenance[OBSERVED] == 1 and provenance[PRIOR] == 1
    assert provenance["total_lanes"] == 4


def test_sparse_bin_is_prior_not_observed():
    offsets = np.array([-2.0, -1.0, 1.0, 2.0])
    samples = {0: BinSamples(offsets, np.full(4, 0.9))}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e >= 0.5)
    assert states[0].status == PRIOR, "too few samples must not become a measurement"


def test_edges_must_match_lane_count():
    with pytest.raises(ValueError):
        bin_workload(GEOMETRY, np.array([0.0, 25.0]), [1, 1], {}, lambda e: e >= 0.5)


def test_channel_leaving_view_through_a_sparse_edge_step_stays_open():
    """Regression: water to the edge of view must not be read as a bank."""
    from semantic_uav_coverage.corridor_semantic_workload import local_channel_extent

    offsets = np.concatenate([dense(-44.0, 44.0), [44.3, -44.3]])  # thin last step
    left, right, open_left, open_right = local_channel_extent(
        offsets, np.ones(len(offsets), dtype=bool)
    )
    assert open_left and open_right
    assert left > 40.0 and right > 40.0


def test_bank_seen_only_across_an_unobserved_hole_stays_open():
    from semantic_uav_coverage.corridor_semantic_workload import local_channel_extent

    offsets = np.concatenate([dense(0.5, 20.0), dense(55.0, 60.0)])
    is_target = offsets <= 20.0
    _, right, _, open_right = local_channel_extent(offsets, is_target)
    assert right == pytest.approx(20.0, abs=2.0)
    assert open_right, "the bank lies somewhere in an unobserved 35 m hole"


def test_bank_observed_directly_closes_the_side():
    from semantic_uav_coverage.corridor_semantic_workload import local_channel_extent

    offsets = dense(0.5, 60.0)
    _, right, _, open_right = local_channel_extent(offsets, offsets <= 30.0)
    assert right == pytest.approx(30.0, abs=2.0)
    assert not open_right


def test_symmetric_reach_matches_centred_lane_geometry():
    from semantic_uav_coverage.corridor_semantic_workload import symmetric_lanes_to_reach
    from semantic_uav_coverage.corridor_workload import lane_offsets_m

    half_fp = GEOMETRY.footprint.across_track_m / 2.0
    for n in range(1, 7):
        reach = max(abs(o) for o in lane_offsets_m(n, GEOMETRY.lane_spacing_m)) + half_fp
        assert symmetric_lanes_to_reach(reach - 0.1, GEOMETRY) <= n
        assert symmetric_lanes_to_reach(reach + 0.1, GEOMETRY) == n + 1


def test_off_centre_open_reach_demands_lanes_that_can_see_the_far_bank():
    """One bank 115 m out and still open, the other 15 m and closed."""
    offsets = dense(-115.0, 60.0)
    is_water = (offsets >= -115.0) & (offsets <= 15.0)
    samples = {0: BinSamples(offsets, is_water.astype(float))}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e > 0.5)
    assert states[0].status == OBSERVED and states[0].support_limited
    half_fp = GEOMETRY.footprint.across_track_m / 2.0
    n = states[0].effective_lanes
    reach = (n - 1) / 2.0 * GEOMETRY.lane_spacing_m + half_fp
    assert reach >= 115.0 + GEOMETRY.lane_spacing_m / 2.0


def test_off_centre_closed_reach_completes_on_its_own_extent():
    offsets = dense(-140.0, 40.0)
    is_water = (offsets >= -132.0) & (offsets <= 15.0)
    samples = {0: BinSamples(offsets, is_water.astype(float))}
    states = bin_workload(GEOMETRY, EDGES, PRIOR_LANES, samples, lambda e: e > 0.5)
    assert not states[0].support_limited
    assert states[0].status == COMPLETED
    assert states[0].observed_width_m == pytest.approx(147.0, abs=4.0)
