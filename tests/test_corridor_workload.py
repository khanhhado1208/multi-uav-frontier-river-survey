"""Tests for corridor_workload.py: camera footprint, lane spacing, waypoint
spacing, lanes-required, and offset/survey path length, tied to the frozen
camera numbers exactly (fx=fy=180, 640x360, 25 m altitude, overlaps 0.2/0.5).
"""

import math

import numpy as np
import pytest

from semantic_uav_coverage.corridor_prior import CorridorPrior, WidthBlock
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
    captures_for_run_m,
    lane_offsets_m,
    lanes_required,
    max_lanes_in_interval,
    offset_lane_length_m,
    single_lane_route_length_m,
    survey_path_length_for_offsets_m,
    survey_path_length_m,
)

FROZEN_ALTITUDE_M = 25.0
FROZEN_WIDTH_PX = 640
FROZEN_HEIGHT_PX = 360
FROZEN_FX = 180.0
FROZEN_FY = 180.0


def frozen_footprint() -> CameraFootprint:
    return CameraFootprint.from_camera(
        FROZEN_ALTITUDE_M, FROZEN_WIDTH_PX, FROZEN_HEIGHT_PX, FROZEN_FX, FROZEN_FY
    )


def test_camera_footprint_matches_hand_derivation():
    fp = frozen_footprint()
    # F_x = 2 * 25 * (640/2) / 180 = 2*25*320/180
    assert math.isclose(fp.across_track_m, 2 * 25.0 * 320.0 / 180.0, rel_tol=1e-12)
    # F_y = 2 * 25 * (360/2) / 180 = 2*25*180/180
    assert math.isclose(fp.along_track_m, 2 * 25.0 * 180.0 / 180.0, rel_tol=1e-12)
    assert math.isclose(fp.across_track_m, 88.888888888888888, rel_tol=1e-9)
    assert math.isclose(fp.along_track_m, 50.0, rel_tol=1e-9)


def test_camera_footprint_rejects_nonpositive_inputs():
    with pytest.raises(ValueError):
        CameraFootprint.from_camera(0.0, 640, 360, 180, 180)
    with pytest.raises(ValueError):
        CameraFootprint.from_camera(25.0, -1, 360, 180, 180)


def test_lane_and_waypoint_spacing_from_frozen_overlaps():
    geom = CoverageGeometry.from_footprint(
        frozen_footprint(), across_track_overlap=0.2, along_track_overlap=0.5
    )
    assert math.isclose(geom.lane_spacing_m, 88.888888888888888 * 0.8, rel_tol=1e-9)
    assert math.isclose(geom.waypoint_spacing_m, 50.0 * 0.5, rel_tol=1e-9)
    assert math.isclose(geom.lane_spacing_m, 71.11111111111111, rel_tol=1e-6)
    assert math.isclose(geom.waypoint_spacing_m, 25.0, rel_tol=1e-9)


def test_coverage_geometry_rejects_overlap_out_of_range():
    fp = frozen_footprint()
    with pytest.raises(ValueError):
        CoverageGeometry.from_footprint(fp, 1.0, 0.5)
    with pytest.raises(ValueError):
        CoverageGeometry.from_footprint(fp, -0.1, 0.5)


def test_lanes_required_matches_ceil_division():
    lane_spacing = 71.11111111111111
    assert lanes_required(30.0, lane_spacing) == 1
    assert lanes_required(71.11111111111111, lane_spacing) == 1
    assert lanes_required(71.2, lane_spacing) == 2
    assert lanes_required(180.0, lane_spacing) == 3  # ceil(180/71.111) = 3


def test_lane_offsets_are_centered_and_symmetric():
    offsets = lane_offsets_m(3, 10.0)
    assert offsets == [-10.0, 0.0, 10.0]
    offsets2 = lane_offsets_m(1, 10.0)
    assert offsets2 == [0.0]
    offsets4 = lane_offsets_m(4, 10.0)
    assert np.allclose(offsets4, [-15.0, -5.0, 5.0, 15.0])


def _straight_prior(length_m=200.0):
    xs = np.linspace(0, length_m, 9)
    vertices = np.column_stack([xs, np.zeros_like(xs)])
    return CorridorPrior(
        vertices_xy_m=vertices,
        s_values_m=xs.copy(),
        width_blocks=(WidthBlock(0.0, length_m, 40.0),),
        altitude_m=25.0,
        launch_xyz_m=np.array([0.0, 0.0, 25.0]),
        recovery_center_xyz_m=np.array([length_m, 0.0, 25.0]),
        recovery_radius_m=15.0,
    )


def test_single_lane_survey_length_on_straight_corridor():
    prior = _straight_prior(200.0)
    length = offset_lane_length_m(prior, 0.0, 0.0, 200.0)
    assert math.isclose(length, 200.0, rel_tol=1e-9)


def test_survey_path_length_single_lane_matches_span_plus_hops():
    prior = _straight_prior(200.0)
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    length = survey_path_length_m(prior, 0.0, 200.0, 1, geom)
    # n_lanes=1 -> offsets=[0.0], no lateral legs, no return leg, no hop.
    assert math.isclose(length, 200.0, rel_tol=1e-9)


def test_survey_path_length_two_lanes_includes_realignment_and_return_leg():
    prior = _straight_prior(100.0)
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    length = survey_path_length_m(prior, 0.0, 100.0, 2, geom)
    lane_spacing = geom.lane_spacing_m
    # 2 lanes at +/-lane_spacing/2: each lane 100m, one realignment leg
    # (lane_spacing), one even-return leg (100m), two entry/exit hops
    # (each lane_spacing/2).
    expected = 100.0 * 2 + lane_spacing + 100.0 + lane_spacing
    assert math.isclose(length, expected, rel_tol=1e-9)


def test_survey_path_length_for_explicit_offsets_is_order_dependent_and_correct():
    prior = _straight_prior(100.0)
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    # A single, off-center offset (as if this UAV owns just ONE lane of a
    # wider shared segment): length should be span + 2*|offset| (entry+exit hop).
    length = survey_path_length_for_offsets_m(prior, 0.0, 100.0, [50.0], geom)
    assert math.isclose(length, 100.0 + 2 * 50.0, rel_tol=1e-9)


def test_two_uavs_splitting_a_segments_lanes_do_not_duplicate_coverage():
    """Regression test for the exact bug found during implementation: each
    UAV sharing a segment must sweep a DISTINCT offset, not independently
    recompute a re-centered single lane at offset 0.
    """
    prior = _straight_prior(100.0)
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    full_offsets = lane_offsets_m(2, geom.lane_spacing_m)
    assert full_offsets[0] != full_offsets[1]
    length_a = survey_path_length_for_offsets_m(
        prior, 0.0, 100.0, [full_offsets[0]], geom
    )
    length_b = survey_path_length_for_offsets_m(
        prior, 0.0, 100.0, [full_offsets[1]], geom
    )
    # Different offsets -> different (non-overlapping) lane lines.
    assert not math.isclose(full_offsets[0], full_offsets[1])
    assert math.isclose(length_a, 100.0 + 2 * abs(full_offsets[0]), rel_tol=1e-9)
    assert math.isclose(length_b, 100.0 + 2 * abs(full_offsets[1]), rel_tol=1e-9)


def test_single_lane_route_length_includes_hops():
    prior = _straight_prior(150.0)
    length = single_lane_route_length_m(prior, 30.0, 0.0, 150.0)
    assert math.isclose(length, 150.0 + 2 * 30.0, rel_tol=1e-9)


def test_captures_for_run_scales_with_lanes_and_spacing():
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    # 100 m / 25 m spacing -> 5 waypoints per lane (0,25,50,75,100).
    captures = captures_for_run_m(0.0, 100.0, 1, geom)
    assert captures == 5
    captures2 = captures_for_run_m(0.0, 100.0, 3, geom)
    assert captures2 == 15


def test_bin_lane_counts_matches_width_profile():
    prior = CorridorPrior(
        vertices_xy_m=np.array([[0, 0], [50, 0], [100, 0]], dtype=float),
        s_values_m=np.array([0.0, 50.0, 100.0]),
        width_blocks=(WidthBlock(0.0, 50.0, 30.0), WidthBlock(50.0, 100.0, 180.0)),
        altitude_m=25.0,
        launch_xyz_m=np.zeros(3),
        recovery_center_xyz_m=np.array([100.0, 0.0, 25.0]),
        recovery_radius_m=15.0,
    )
    geom = CoverageGeometry.from_footprint(frozen_footprint(), 0.2, 0.5)
    edges, n_per_bin = bin_lane_counts(prior, 25.0, geom)
    assert len(n_per_bin) == 4  # 100/25
    assert n_per_bin[0] == 1  # width 30 -> 1 lane
    assert n_per_bin[1] == 1
    assert n_per_bin[2] == 3  # width 180 -> ceil(180/71.11) = 3
    assert n_per_bin[3] == 3


def test_max_lanes_in_interval():
    edges = np.array([0.0, 25.0, 50.0, 75.0, 100.0])
    n_per_bin = np.array([1, 1, 3, 2])
    assert max_lanes_in_interval(edges, n_per_bin, 0.0, 50.0) == 1
    assert max_lanes_in_interval(edges, n_per_bin, 0.0, 100.0) == 3
    assert max_lanes_in_interval(edges, n_per_bin, 50.0, 100.0) == 3
