"""Tests for corridor_prior.py: arc-length parameterization, CRS/local-frame
transforms, anchors, and width-block lookup.

Uses only small, hand-computed synthetic corridors (no real GIS data, no
simulator) so results can be verified exactly.
"""

import math

import numpy as np
import pytest

from semantic_uav_coverage.corridor_prior import (
    CorridorPrior,
    CorridorPriorError,
    WidthBlock,
    bins_from_spacing,
    left_normal,
    truncate_prior,
)


def straight_prior(
    length_m=100.0, width_m=40.0, origin=(1000.0, 2000.0)
) -> CorridorPrior:
    """A straight corridor along +x, 5 vertices, one width block."""
    xs = np.linspace(0, length_m, 5)
    vertices = np.column_stack([xs, np.zeros_like(xs)])
    s_values = xs.copy()
    return CorridorPrior(
        vertices_xy_m=vertices,
        s_values_m=s_values,
        width_blocks=(WidthBlock(0.0, length_m, width_m),),
        altitude_m=25.0,
        launch_xyz_m=np.array([0.0, 0.0, 25.0]),
        recovery_center_xyz_m=np.array([length_m, 0.0, 25.0]),
        recovery_radius_m=15.0,
        origin_epsg3067=origin,
        origin_height_n2000_m=280.0,
    )


def test_point_at_s_anchors_start_mid_end():
    prior = straight_prior(length_m=100.0)
    assert np.allclose(prior.point_at_s(0.0), [0.0, 0.0])
    assert np.allclose(prior.point_at_s(50.0), [50.0, 0.0])
    assert np.allclose(prior.point_at_s(100.0), [100.0, 0.0])


def test_tangent_and_normal_on_straight_east_corridor():
    prior = straight_prior()
    tangent = prior.tangent_at_s(25.0)
    assert np.allclose(tangent, [1.0, 0.0])
    normal = prior.normal_at_s(25.0)
    assert np.allclose(normal, [0.0, 1.0])  # left of +x heading is +y (grid north)


def test_left_normal_is_90_degree_rotation():
    assert np.allclose(left_normal(np.array([1.0, 0.0])), [0.0, 1.0])
    assert np.allclose(left_normal(np.array([0.0, 1.0])), [-1.0, 0.0])


def test_width_block_lookup():
    prior = CorridorPrior(
        vertices_xy_m=np.array([[0, 0], [50, 0], [100, 0]], dtype=float),
        s_values_m=np.array([0.0, 50.0, 100.0]),
        width_blocks=(WidthBlock(0.0, 50.0, 30.0), WidthBlock(50.0, 100.0, 60.0)),
        altitude_m=25.0,
        launch_xyz_m=np.array([0.0, 0.0, 25.0]),
        recovery_center_xyz_m=np.array([100.0, 0.0, 25.0]),
        recovery_radius_m=15.0,
    )
    assert prior.width_at_s(10.0) == 30.0
    assert prior.width_at_s(49.9) == 30.0
    assert prior.width_at_s(50.0) in (30.0, 60.0)  # boundary, either block's edge value
    assert prior.width_at_s(75.0) == 60.0
    assert prior.width_at_s(100.0) == 60.0


def test_width_blocks_must_tile_with_no_gaps():
    with pytest.raises(CorridorPriorError):
        CorridorPrior(
            vertices_xy_m=np.array([[0, 0], [100, 0]], dtype=float),
            s_values_m=np.array([0.0, 100.0]),
            width_blocks=(
                WidthBlock(0.0, 40.0, 10.0),
                WidthBlock(50.0, 100.0, 10.0),
            ),  # gap 40-50
            altitude_m=25.0,
            launch_xyz_m=np.zeros(3),
            recovery_center_xyz_m=np.array([100.0, 0.0, 25.0]),
            recovery_radius_m=15.0,
        )


def test_boundary_at_s_uses_effective_width():
    prior = straight_prior(width_m=40.0)
    left = prior.boundary_at_s(50.0, "left")
    right = prior.boundary_at_s(50.0, "right")
    assert np.allclose(left, [50.0, 20.0])
    assert np.allclose(right, [50.0, -20.0])


def test_offset_polyline_length_on_straight_line_equals_span():
    prior = straight_prior(length_m=100.0)
    points = prior.offset_polyline_xy_m(10.0, 0.0, 100.0)
    assert np.allclose(points[:, 1], 10.0)
    assert math.isclose(CorridorPrior.polyline_length_m(points), 100.0, rel_tol=1e-9)


def test_crs_round_trip_is_exact():
    prior = straight_prior(origin=(371711.0, 7590834.0))
    p_hado = prior.vertices_xy_m[2]
    geo = prior.to_geo(p_hado)
    back = prior.from_geo(geo)
    assert np.allclose(back, p_hado, atol=1e-9)


def test_bins_from_spacing_covers_length_with_no_gaps():
    edges = bins_from_spacing(107.0, 25.0)
    assert edges[0] == 0.0
    assert edges[-1] == 107.0
    assert np.all(np.diff(edges) > 0)


def test_bins_from_spacing_exact_multiple():
    edges = bins_from_spacing(100.0, 25.0)
    assert np.allclose(edges, [0, 25, 50, 75, 100])


def test_truncate_prior_shortens_and_relocates_recovery():
    prior = straight_prior(length_m=100.0, width_m=40.0)
    short = truncate_prior(prior, 60.0)
    assert math.isclose(short.length_m, 60.0, abs_tol=1e-6)
    assert np.allclose(short.recovery_center_xyz_m[:2], [60.0, 0.0])
    assert np.allclose(short.launch_xyz_m, prior.launch_xyz_m)
    assert short.width_at_s(30.0) == prior.width_at_s(30.0)


def test_truncate_prior_rejects_out_of_range_length():
    prior = straight_prior(length_m=100.0)
    with pytest.raises(CorridorPriorError):
        truncate_prior(prior, 0.0)
    with pytest.raises(CorridorPriorError):
        truncate_prior(prior, 200.0)


def test_s_values_must_be_strictly_increasing():
    with pytest.raises(CorridorPriorError):
        CorridorPrior(
            vertices_xy_m=np.array([[0, 0], [10, 0], [5, 0]], dtype=float),
            s_values_m=np.array([0.0, 10.0, 8.0]),
            width_blocks=(WidthBlock(0.0, 10.0, 10.0),),
            altitude_m=25.0,
            launch_xyz_m=np.zeros(3),
            recovery_center_xyz_m=np.array([10.0, 0.0, 25.0]),
            recovery_radius_m=15.0,
        )


def circular_arc_prior(
    radius_m=200.0, sweep_rad=math.pi / 2, n_vertices=400, width_m=40.0
):
    """A left-turning circular arc of the given radius: kappa == +1/radius
    everywhere (except the finite-difference zero at both endpoints)."""
    theta = np.linspace(0.0, sweep_rad, n_vertices)
    xy = np.column_stack([radius_m * np.sin(theta), radius_m * (1.0 - np.cos(theta))])
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
    return CorridorPrior(
        vertices_xy_m=xy,
        s_values_m=s,
        width_blocks=(WidthBlock(0.0, float(s[-1]), width_m),),
        altitude_m=25.0,
        launch_xyz_m=np.array([xy[0, 0], xy[0, 1], 25.0]),
        recovery_center_xyz_m=np.array([xy[-1, 0], xy[-1, 1], 25.0]),
        recovery_radius_m=15.0,
    )


def test_signed_curvature_matches_circular_arc_analytic_value():
    """Section 4.3's clipping rule is defined against kappa(s); the
    finite-difference estimator must reproduce the known analytic curvature
    (1/radius, positive for a left turn) of a circular arc to within the
    discretization error of a fine (400-vertex) sample.
    """
    radius = 200.0
    prior = circular_arc_prior(radius_m=radius)
    kappa = prior.signed_curvature_m_inv()
    interior = kappa[5:-5]  # avoid the exact-zero endpoints
    assert np.allclose(interior, 1.0 / radius, rtol=2e-2)


def test_signed_curvature_is_zero_on_a_straight_line():
    prior = straight_prior(length_m=100.0, width_m=40.0)
    assert np.allclose(prior.signed_curvature_m_inv(), 0.0)


def test_clip_offset_m_preserves_sign_and_caps_magnitude():
    # radius 100 m -> the 0.9-limit magnitude is 90 m.
    assert CorridorPrior.clip_offset_m(50.0, 1.0 / 100.0) == 50.0
    assert CorridorPrior.clip_offset_m(150.0, 1.0 / 100.0) == pytest.approx(90.0)
    assert CorridorPrior.clip_offset_m(-150.0, 1.0 / 100.0) == pytest.approx(-90.0)
    # zero curvature never clips, however large the offset.
    assert CorridorPrior.clip_offset_m(1000.0, 0.0) == 1000.0
    with pytest.raises(CorridorPriorError):
        CorridorPrior.clip_offset_m(10.0, 1.0 / 100.0, max_kappa_offset=1.0)


def test_offset_polyline_length_matches_analytic_arc_offset_when_unclipped():
    """A parallel curve offset by delta from a circular arc of radius R
    turning left has length (1 - delta/R) * L (freeze section 4.3's
    ell = integral |1 - kappa*delta| ds, closed-form for constant kappa),
    whenever |delta/R| stays under the 0.9 clip so no clipping engages.
    """
    radius, sweep = 200.0, math.pi / 2
    prior = circular_arc_prior(radius_m=radius, sweep_rad=sweep)
    arc_length = prior.length_m
    for delta in (-50.0, 50.0, -150.0, 150.0):
        assert abs(delta / radius) < 0.9
        length = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(delta))
        analytic = (1.0 - delta / radius) * arc_length
        assert length == pytest.approx(analytic, rel=1.5e-2)


def test_offset_polyline_stays_bounded_and_positive_beyond_the_clip_limit():
    """Without clipping, an offset at/beyond the local radius folds the lane
    into a self-intersecting loop (a naive straight-line offset can even go
    negative in raw Euclidean terms once delta passes the radius). With
    clipping, |kappa*delta| never reaches 1 at the arc's peak curvature, so
    the resulting lane stays a finite, strictly positive length however
    large the nominal (unclipped-elsewhere) offset is asked for -- clipping
    engages hardest right where curvature peaks and tapers off toward the
    arc's own (zero-curvature-by-construction) endpoints, so a much larger
    nominal offset can still add real length near those ends without ever
    reintroducing a fold at the high-curvature interior.
    """
    radius = 200.0
    prior = circular_arc_prior(radius_m=radius)
    arc_length = prior.length_m
    for delta in (195.0, -195.0, 500.0, -500.0):
        length = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(delta))
        assert 0.0 < length < 6.0 * arc_length
    # A larger nominal offset on the SAME side must never produce a shorter
    # lane than a smaller one -- clipping bounds the shrink/growth rate, it
    # never reverses its sign.
    inside_195 = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(195.0))
    inside_500 = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(500.0))
    outside_195 = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(-195.0))
    outside_500 = CorridorPrior.polyline_length_m(prior.offset_polyline_xy_m(-500.0))
    assert outside_500 > outside_195 > arc_length
    assert inside_500 > inside_195 > 0.0


def test_smoothed_curvature_suppresses_a_single_vertex_resample_spike():
    """A single interior vertex nudged sideways creates one artificially
    sharp turning angle surrounded by near-straight neighbours -- exactly
    the resample-noise pattern found on the real corridor's 180 m bend run
    (MAP_LOGISTICS_SUCCESSOR_011.md / SUCCESSOR_ARCHITECTURE_DECISION.md
    follow-up). The raw estimator must show a large spike; the default
    (half_window=1) smoothed estimator must reduce it by a large factor.
    """
    xs = np.linspace(0.0, 200.0, 17)
    ys = np.zeros_like(xs)
    ys[8] = 3.0  # one vertex nudged off the line
    vertices = np.column_stack([xs, ys])
    s = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(vertices, axis=0), axis=1))]
    )
    prior = CorridorPrior(
        vertices_xy_m=vertices,
        s_values_m=s,
        width_blocks=(WidthBlock(0.0, float(s[-1]), 40.0),),
        altitude_m=25.0,
        launch_xyz_m=np.array([vertices[0, 0], vertices[0, 1], 25.0]),
        recovery_center_xyz_m=np.array([vertices[-1, 0], vertices[-1, 1], 25.0]),
        recovery_radius_m=15.0,
    )
    raw = prior.signed_curvature_m_inv()
    smoothed = prior.smoothed_curvature_m_inv()
    spike_index = int(np.argmax(np.abs(raw)))
    assert abs(smoothed[spike_index]) < 0.4 * abs(raw[spike_index])
