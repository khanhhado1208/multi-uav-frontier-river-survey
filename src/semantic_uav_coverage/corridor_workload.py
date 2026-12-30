"""Camera-derived sensing workload for the MAP-GEOM survey: footprint, lane
spacing, waypoint spacing, lanes-required-per-bin, and offset-lane path
length -- the equations in
docs/research/survey/MAP_ASSISTED_SURVEY_FREEZE.md section 4.2-4.3,
using the already-qualified, frozen camera calibration
(configs/development/camera/camera_native_005.json) unchanged.

No hard-coded route spacing: every derived quantity here traces back to
(altitude, intrinsics, resolution, overlap).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .corridor_prior import CorridorPrior, bins_from_spacing


@dataclass(frozen=True)
class CameraFootprint:
    """Ground footprint of the frozen nadir camera at a given altitude.

    across_track_m corresponds to image width (the x/cx axis); along_track_m
    corresponds to image height (the y/cy axis). For the frozen DownCamera
    (640x360, fx=fy=180, nadir mount) at 25 m altitude these are NOT equal
    (640 != 360 px), so across- and along-track footprints differ.
    """

    altitude_m: float
    width_px: int
    height_px: int
    fx: float
    fy: float
    across_track_m: float  # F_x
    along_track_m: float  # F_y

    @classmethod
    def from_camera(
        cls, altitude_m: float, width_px: int, height_px: int, fx: float, fy: float
    ) -> CameraFootprint:
        if altitude_m <= 0 or width_px <= 0 or height_px <= 0 or fx <= 0 or fy <= 0:
            raise ValueError("altitude, resolution and focal lengths must be positive")
        across = 2.0 * altitude_m * (width_px / 2.0) / fx
        along = 2.0 * altitude_m * (height_px / 2.0) / fy
        return cls(altitude_m, width_px, height_px, fx, fy, across, along)


@dataclass(frozen=True)
class CoverageGeometry:
    """Lane spacing and along-lane waypoint spacing derived from the
    footprint and the frozen overlap fractions (section 4.2).
    """

    footprint: CameraFootprint
    across_track_overlap: float
    along_track_overlap: float
    lane_spacing_m: float  # Lambda
    waypoint_spacing_m: float  # Delta_y

    @classmethod
    def from_footprint(
        cls,
        footprint: CameraFootprint,
        across_track_overlap: float,
        along_track_overlap: float,
    ) -> CoverageGeometry:
        if not (0.0 <= across_track_overlap < 1.0) or not (
            0.0 <= along_track_overlap < 1.0
        ):
            raise ValueError("overlap fractions must be in [0, 1)")
        lane_spacing = footprint.across_track_m * (1.0 - across_track_overlap)
        waypoint_spacing = footprint.along_track_m * (1.0 - along_track_overlap)
        if lane_spacing <= 0 or waypoint_spacing <= 0:
            raise ValueError("degenerate lane/waypoint spacing")
        return cls(
            footprint,
            across_track_overlap,
            along_track_overlap,
            lane_spacing,
            waypoint_spacing,
        )


def lanes_required(effective_width_m: float, lane_spacing_m: float) -> int:
    """n = max(1, ceil(w_eff / Lambda)) -- section 4.2."""
    if effective_width_m <= 0:
        raise ValueError("effective_width_m must be positive")
    return max(1, int(math.ceil(effective_width_m / lane_spacing_m - 1e-9)))


def bin_lane_counts(
    prior: CorridorPrior, delta_s_m: float, geometry: CoverageGeometry
) -> tuple[np.ndarray, np.ndarray]:
    """n_j for each of the J = ceil(L/delta_s) bins (section 4.1/4.2).

    Returns (bin_edges (J+1,), n_per_bin (J,)); n_j uses the effective width
    at the bin's MIDPOINT arc length (the prior's width is already coarse
    per 200 m block, so bin-midpoint sampling is representative).
    """
    edges = bins_from_spacing(prior.length_m, delta_s_m)
    mids = (edges[:-1] + edges[1:]) / 2.0
    n = np.array(
        [
            lanes_required(
                prior.effective_width_at_s(float(s)), geometry.lane_spacing_m
            )
            for s in mids
        ]
    )
    return edges, n


def offset_lane_length_m(
    prior: CorridorPrior, lateral_offset_m: float, s_start: float, s_end: float
) -> float:
    """Length of ONE offset lane between s_start and s_end -- the discrete,
    resample-faithful implementation of section 4.3's offset-lane integral.
    """
    points = prior.offset_polyline_xy_m(lateral_offset_m, s_start, s_end)
    return CorridorPrior.polyline_length_m(points)


def lane_offsets_m(n_lanes: int, lane_spacing_m: float) -> list[float]:
    """delta_i = (i - (n-1)/2) * Lambda for i = 0..n-1 -- centered lane set."""
    if n_lanes < 1:
        raise ValueError("n_lanes must be >= 1")
    return [(i - (n_lanes - 1) / 2.0) * lane_spacing_m for i in range(n_lanes)]


def survey_path_length_for_offsets_m(
    prior: CorridorPrior,
    s_start: float,
    s_end: float,
    offsets: list[float],
    geometry: CoverageGeometry,
) -> float:
    """S(a,b) for a boustrophedon sweep of an EXPLICIT, ordered list of
    lateral offsets (not necessarily centered/symmetric -- this is what lets
    a segment's required lanes be SPLIT across several UAVs, each getting a
    disjoint contiguous subset of the real offsets, rather than each UAV
    independently recomputing its own centered single lane at offset 0):
    sum of each offset's lane length, plus the lateral realignment between
    consecutive offsets, plus one along-track return leg if the offset count
    is even (section 4.3), plus the entry hop (centerline -> first offset,
    at s=s_start) and exit hop (last offset -> centerline, at s=s_end) --
    the centerline being where transit legs to/from launch/recovery are
    measured (section 4.4's c(.)).
    """
    n = len(offsets)
    if n == 0:
        raise ValueError("offsets must be nonempty")
    lane_length_total = sum(
        offset_lane_length_m(prior, delta, s_start, s_end) for delta in offsets
    )
    lateral_legs = sum(abs(offsets[i + 1] - offsets[i]) for i in range(n - 1))
    even_return_leg = (s_end - s_start) if n % 2 == 0 and n > 1 else 0.0
    entry_hop = abs(offsets[0])
    exit_hop = abs(offsets[-1])
    return lane_length_total + lateral_legs + even_return_leg + entry_hop + exit_hop


def survey_path_length_m(
    prior: CorridorPrior,
    s_start: float,
    s_end: float,
    n_lanes: int,
    geometry: CoverageGeometry,
) -> float:
    """S(a,b) for ONE UAV covering ALL n_lanes of a contiguous [s_start,
    s_end] segment itself, using the centered lane-offset convention
    (lane_offsets_m). This is the workhorse for allocation family A (one
    UAV per segment). When a segment's lanes are split across several UAVs
    (family C), use survey_path_length_for_offsets_m directly with each
    UAV's own disjoint subset of lane_offsets_m(n_lanes, ...) instead of
    calling this function per UAV -- recentering a smaller lane count here
    would silently give every UAV the SAME lane(s) rather than complementary
    coverage.
    """
    if n_lanes < 1:
        raise ValueError("n_lanes must be >= 1")
    offsets = lane_offsets_m(n_lanes, geometry.lane_spacing_m)
    return survey_path_length_for_offsets_m(prior, s_start, s_end, offsets, geometry)


def single_lane_route_length_m(
    prior: CorridorPrior, lateral_offset_m: float, s_start: float, s_end: float
) -> float:
    """One UAV flying exactly ONE fixed-offset lane end to end (allocation
    family B: parallel longitudinal lanes), including the entry/exit hops
    between the centerline (where transit legs are measured) and that lane.
    """
    lane_length = offset_lane_length_m(prior, lateral_offset_m, s_start, s_end)
    return lane_length + 2.0 * abs(lateral_offset_m)


def captures_for_run_m(
    s_start: float, s_end: float, n_lanes: int, geometry: CoverageGeometry
) -> int:
    """Number of along-track capture waypoints across n_lanes covering
    [s_start, s_end], spaced at waypoint_spacing_m (Delta_y), each lane
    counted independently (captures are per-lane, per section 4.3's Q_req).
    """
    length = s_end - s_start
    per_lane = max(1, int(math.ceil(length / geometry.waypoint_spacing_m - 1e-9)) + 1)
    return per_lane * n_lanes


def max_lanes_in_interval(
    edges: np.ndarray, n_per_bin: np.ndarray, s_start: float, s_end: float
) -> int:
    """max n_j over bins whose midpoint lies in [s_start, s_end] -- the
    conservative per-segment lane count used by allocation family A/C: a
    UAV assigned a contiguous interval sweeps it at the widest requirement
    found anywhere inside, so no part of its own segment is under-covered.
    """
    mids = (edges[:-1] + edges[1:]) / 2.0
    mask = (mids >= s_start - 1e-6) & (mids <= s_end + 1e-6)
    if not np.any(mask):
        raise ValueError(f"No bins found in [{s_start}, {s_end}]")
    return int(np.max(n_per_bin[mask]))
