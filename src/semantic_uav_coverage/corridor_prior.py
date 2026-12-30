"""MAP-GEOM corridor prior representation: arc-length parameterized centerline
and coarse per-block width, exactly the fields admitted by
docs/research/survey/MAP_ASSISTED_SURVEY_FREEZE.md section 2.1.

Axis/unit convention (must match every other HADO module):
  - EPSG:3067 (ETRS-TM35FIN): (Easting E, Northing N) in metres.
  - HADO local frame (georeference.py convention, reused unchanged here):
    x = grid east (m), y = grid north (m), z = up (m); origin is the frozen
    EPSG:3067 point (origin_epsg3067, origin_height_N2000_m) recorded in the
    prior itself. This module receives HADO-local coordinates only; it does
    not perform its own CRS math (that happens once, offline, in
    tools/map_assisted/corridor_prior_build.py) -- but every prior carries
    its own origin so the transform is always explicit and invertible.

s is arc length in metres along the RESAMPLED (coarse) centerline, s=0 at
the launch end, s=L at the recovery end. s is a coordinate, not a claim
about river flow direction (the source network's flow direction was never
admitted -- see corridor_selection_01.json).

This module has no simulator, evaluator, or controller dependency: it is a
pure geometry library over an already-built prior dict.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


class CorridorPriorError(ValueError):
    """Raised for a malformed or out-of-range corridor prior query."""


def _unit(vector: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-9:
        raise CorridorPriorError("Cannot take a direction from a zero-length segment")
    return vector / norm


def left_normal(tangent_xy: np.ndarray) -> np.ndarray:
    """Rotate a unit tangent +90 degrees in the (x=east, y=north) plane."""
    return np.array([-tangent_xy[1], tangent_xy[0]])


@dataclass(frozen=True)
class WidthBlock:
    s_start_m: float
    s_end_m: float
    width_m: float


@dataclass(frozen=True)
class CorridorPrior:
    """Immutable, arc-length-parameterized coarse river corridor prior.

    `vertices_xy_m` are HADO-local (x=east, y=north) metres, resampled at a
    fixed arc-length spacing (see corridor_prior_build.py); `s_values_m` is
    the cumulative arc length at each vertex, s_values_m[0] == 0.
    """

    vertices_xy_m: np.ndarray  # (M, 2)
    s_values_m: np.ndarray  # (M,)
    width_blocks: tuple[WidthBlock, ...]
    altitude_m: float
    launch_xyz_m: np.ndarray  # (3,)
    recovery_center_xyz_m: np.ndarray  # (3,)
    recovery_radius_m: float
    bank_margin_m: float = 0.0
    registration_margin_m: float = 0.0
    origin_epsg3067: tuple[float, float] = field(default=(0.0, 0.0))
    origin_height_n2000_m: float = 0.0

    def __post_init__(self):
        vertices = np.asarray(self.vertices_xy_m, dtype=float)
        s_values = np.asarray(self.s_values_m, dtype=float)
        if vertices.ndim != 2 or vertices.shape[1] != 2 or len(vertices) < 2:
            raise CorridorPriorError("vertices_xy_m must be an (M>=2, 2) array")
        if s_values.shape != (len(vertices),):
            raise CorridorPriorError("s_values_m must have one entry per vertex")
        if abs(float(s_values[0])) > 1e-6:
            raise CorridorPriorError("s_values_m[0] must be 0")
        if np.any(np.diff(s_values) <= 0):
            raise CorridorPriorError("s_values_m must be strictly increasing")
        object.__setattr__(self, "vertices_xy_m", vertices)
        object.__setattr__(self, "s_values_m", s_values)
        if not self.width_blocks:
            raise CorridorPriorError("width_blocks must be nonempty")
        blocks = tuple(sorted(self.width_blocks, key=lambda b: b.s_start_m))
        for a, b in zip(blocks, blocks[1:]):
            if abs(a.s_end_m - b.s_start_m) > 1e-6:
                raise CorridorPriorError("width_blocks must tile [0, L] with no gaps")
        if abs(blocks[0].s_start_m) > 1e-6:
            raise CorridorPriorError("first width block must start at s=0")
        if abs(blocks[-1].s_end_m - float(s_values[-1])) > 1e-6:
            raise CorridorPriorError("last width block must end at s=L")
        object.__setattr__(self, "width_blocks", blocks)

    @property
    def length_m(self) -> float:
        return float(self.s_values_m[-1])

    def _segment_index(self, s: float) -> int:
        if s < -1e-6 or s > self.length_m + 1e-6:
            raise CorridorPriorError(f"s={s} outside [0, {self.length_m}]")
        s = min(max(s, 0.0), self.length_m)
        idx = int(np.searchsorted(self.s_values_m, s, side="right") - 1)
        return min(max(idx, 0), len(self.s_values_m) - 2)

    def point_at_s(self, s: float) -> np.ndarray:
        """HADO-local (x, y) point on the centerline at arc length s."""
        idx = self._segment_index(s)
        s0, s1 = self.s_values_m[idx], self.s_values_m[idx + 1]
        p0, p1 = self.vertices_xy_m[idx], self.vertices_xy_m[idx + 1]
        frac = 0.0 if s1 - s0 < 1e-9 else (min(max(s, s0), s1) - s0) / (s1 - s0)
        return p0 + frac * (p1 - p0)

    def tangent_at_s(self, s: float) -> np.ndarray:
        """Unit tangent (direction of increasing s) at arc length s."""
        idx = self._segment_index(s)
        return _unit(self.vertices_xy_m[idx + 1] - self.vertices_xy_m[idx])

    def normal_at_s(self, s: float) -> np.ndarray:
        """Unit left normal (tangent rotated +90 deg) at arc length s."""
        return left_normal(self.tangent_at_s(s))

    def width_at_s(self, s: float) -> float:
        s_clamped = min(max(s, 0.0), self.length_m)
        for block in self.width_blocks:
            if block.s_start_m - 1e-6 <= s_clamped <= block.s_end_m + 1e-6:
                return block.width_m
        raise CorridorPriorError(f"No width block covers s={s}")  # pragma: no cover

    def effective_width_at_s(self, s: float) -> float:
        """w_eff(s) = w(s) + 2*(bank margin + registration margin)."""
        return self.width_at_s(s) + 2.0 * (
            self.bank_margin_m + self.registration_margin_m
        )

    def boundary_at_s(self, s: float, side: str) -> np.ndarray:
        """Left/right survey-envelope boundary point at arc length s, using
        the coarse effective width (never an exact polygon edge)."""
        if side not in ("left", "right"):
            raise CorridorPriorError("side must be 'left' or 'right'")
        sign = 1.0 if side == "left" else -1.0
        half = self.effective_width_at_s(s) / 2.0
        return self.point_at_s(s) + sign * half * self.normal_at_s(s)

    def offset_point_at_s(self, s: float, lateral_offset_m: float) -> np.ndarray:
        """Point offset laterally by `lateral_offset_m` (positive = left) from
        the centerline at arc length s -- the basis for a survey lane."""
        return self.point_at_s(s) + lateral_offset_m * self.normal_at_s(s)

    def signed_curvature_m_inv(self) -> np.ndarray:
        """Per-vertex signed curvature estimate (1/m) of the resampled
        centerline, zero at both endpoints.

        kappa[i] = turning_angle[i] / mean(seg_len[i-1], seg_len[i]), where
        turning_angle is the signed angle (atan2 of the cross/dot product of
        the unit tangents before and after vertex i, positive = the path
        turns toward +left normal). This is the same finite-difference
        curvature estimator freeze section 4.3's offset clipping rule
        (|delta| * kappa(s) < 0.9) is defined against, per
        MAP_LOGISTICS_SUCCESSOR_011.md section 9 (gate G1): a circular arc of
        radius R turning left has kappa = +1/R, and a parallel curve offset
        by delta to the left then has length (1 - kappa*delta) times the
        centerline arc length -- consistent with a positive offset
        (left/inside of a left turn) being SHORTER, and negative offset
        (right/outside) being LONGER, matching the sign convention of
        normal_at_s (left normal).
        """
        vertices = self.vertices_xy_m
        n = len(vertices)
        kappa = np.zeros(n, dtype=float)
        segment_vectors = np.diff(vertices, axis=0)
        segment_lengths = np.linalg.norm(segment_vectors, axis=1)
        for i in range(1, n - 1):
            len_prev, len_next = segment_lengths[i - 1], segment_lengths[i]
            if len_prev < 1e-9 or len_next < 1e-9:
                continue
            u_prev = segment_vectors[i - 1] / len_prev
            u_next = segment_vectors[i] / len_next
            cross = u_prev[0] * u_next[1] - u_prev[1] * u_next[0]
            dot = float(np.clip(np.dot(u_prev, u_next), -1.0, 1.0))
            turning_angle = math.atan2(cross, dot)
            kappa[i] = turning_angle / (0.5 * (len_prev + len_next))
        return kappa

    def smoothed_curvature_m_inv(self, half_window: int = 1) -> np.ndarray:
        """Curvature (signed_curvature_m_inv) box-averaged over
        +/-half_window neighbouring vertices.

        The raw per-vertex turning-angle estimator is exact for a smooth
        curve (verified against a circular arc in
        tests/test_corridor_prior.py), but the real, coarsely resampled
        river centerline carries isolated single-vertex resample artifacts:
        one sharp kink (turning angle far larger than its neighbours,
        implying an unrealistically tight instantaneous radius) surrounded
        by near-zero curvature. Clipping a lane offset against that one raw
        sample and nowhere else would pull the offset sharply toward the
        centerline for one sample and immediately back out at the next,
        which is a genuine but spurious extra lateral jog driven by
        resample noise, not by the river's actual shape. A minimal 3-point
        box average (half_window=1) suppresses a single-vertex spike while
        leaving a curvature signal that spans several vertices (a real
        bend) essentially unchanged; this is the default used by every
        offset-length and offset-polyline computation in this module.
        """
        if half_window < 0:
            raise CorridorPriorError("half_window must be >= 0")
        kappa = self.signed_curvature_m_inv()
        if half_window == 0:
            return kappa
        n = len(kappa)
        return np.array(
            [
                float(
                    np.mean(
                        kappa[max(0, i - half_window) : min(n, i + half_window + 1)]
                    )
                )
                for i in range(n)
            ]
        )

    def curvature_at_vertex_index(self, index: int) -> float:
        """Signed curvature (1/m) at resampled vertex `index` -- a thin,
        cached-free accessor over signed_curvature_m_inv for single lookups.
        """
        kappa = self.signed_curvature_m_inv()
        if index < 0 or index >= len(kappa):
            raise CorridorPriorError(f"vertex index {index} out of range")
        return float(kappa[index])

    @staticmethod
    def clip_offset_m(
        lateral_offset_m: float, kappa_m_inv: float, max_kappa_offset: float = 0.9
    ) -> float:
        """Clip a lane's lateral offset so |delta * kappa| < max_kappa_offset
        (freeze section 4.3), preventing the offset curve from folding back
        on itself near a tight bend. Sign of lateral_offset_m is preserved;
        only magnitude is reduced. A straight run (kappa ~ 0) never clips.
        """
        if not math.isfinite(lateral_offset_m) or not math.isfinite(kappa_m_inv):
            raise CorridorPriorError("offset and curvature must be finite")
        if not (0.0 < max_kappa_offset < 1.0):
            raise CorridorPriorError("max_kappa_offset must be in (0, 1)")
        if abs(kappa_m_inv) < 1e-12:
            return lateral_offset_m
        limit = max_kappa_offset / abs(kappa_m_inv)
        if abs(lateral_offset_m) <= limit:
            return lateral_offset_m
        return math.copysign(limit, lateral_offset_m)

    def offset_polyline_xy_m(
        self, lateral_offset_m: float, s_start: float = 0.0, s_end: float | None = None
    ) -> np.ndarray:
        """A lane polyline offset from the centerline, sampled at every
        native resampled vertex within [s_start, s_end] plus the exact
        endpoints -- a direct, discretization-faithful implementation of the
        offset-lane length integral in the design freeze (section 4.3),
        using the SAME arc-length resolution the prior itself was built at.

        Each sample vertex uses its OWN curvature-clipped offset
        delta_eff(s) = clip_offset_m(lateral_offset_m, kappa(s)) (freeze
        section 4.3: "delta_i(s) = ..., clipped so |delta_i| kappa(s) <
        0.9"), so the lane hugs closer to the centerline exactly where the
        nominal offset would otherwise self-intersect near a tight bend, and
        sits at the full nominal offset everywhere else. This closes the
        MAP_LOGISTICS_SUCCESSOR_011.md defect D1 (unclipped offsets folding
        into loops on the 180 m bend and overstating the opposite lane's
        length) at the single point where every offset length in this
        module is computed.
        """
        s_end = self.length_m if s_end is None else s_end
        if s_end <= s_start:
            raise CorridorPriorError("s_end must exceed s_start")
        interior_mask = (self.s_values_m > s_start) & (self.s_values_m < s_end)
        interior_idx = np.flatnonzero(interior_mask)
        kappa = self.smoothed_curvature_m_inv()
        points = [
            self.point_at_s(s_start)
            + CorridorPrior.clip_offset_m(
                lateral_offset_m, float(np.interp(s_start, self.s_values_m, kappa))
            )
            * self.normal_at_s(s_start)
        ]
        for idx in interior_idx:
            s = float(self.s_values_m[idx])
            delta_eff = CorridorPrior.clip_offset_m(lateral_offset_m, float(kappa[idx]))
            points.append(self.point_at_s(s) + delta_eff * self.normal_at_s(s))
        points.append(
            self.point_at_s(s_end)
            + CorridorPrior.clip_offset_m(
                lateral_offset_m, float(np.interp(s_end, self.s_values_m, kappa))
            )
            * self.normal_at_s(s_end)
        )
        return np.array(points)

    @staticmethod
    def polyline_length_m(points_xy: np.ndarray) -> float:
        if len(points_xy) < 2:
            return 0.0
        return float(np.sum(np.linalg.norm(np.diff(points_xy, axis=0), axis=1)))

    def to_geo(self, xy_m: np.ndarray) -> tuple[float, float]:
        """HADO-local (x, y) -> EPSG:3067 (E, N), for reporting/GeoJSON only."""
        return float(self.origin_epsg3067[0] + xy_m[0]), float(
            self.origin_epsg3067[1] + xy_m[1]
        )

    def from_geo(self, en_3067: tuple[float, float]) -> np.ndarray:
        """EPSG:3067 (E, N) -> HADO-local (x, y); inverse of to_geo."""
        return np.array(
            [en_3067[0] - self.origin_epsg3067[0], en_3067[1] - self.origin_epsg3067[1]]
        )


def corridor_prior_from_dict(data: dict) -> CorridorPrior:
    """Load a CorridorPrior from the JSON structure written by
    tools/map_assisted/corridor_prior_build.py.
    """
    blocks = tuple(
        WidthBlock(s_start_m=b["s_start_m"], s_end_m=b["s_end_m"], width_m=b["width_m"])
        for b in data["width_blocks"]
    )
    return CorridorPrior(
        vertices_xy_m=np.asarray(data["vertices_hado_m"], dtype=float),
        s_values_m=np.asarray(data["s_values_m"], dtype=float),
        width_blocks=blocks,
        altitude_m=data["altitude_hado_z_m"],
        launch_xyz_m=np.asarray(data["launch_hado_m"], dtype=float),
        recovery_center_xyz_m=np.asarray(data["recovery_center_hado_m"], dtype=float),
        recovery_radius_m=data["recovery_radius_m"],
        bank_margin_m=data.get("bank_margin_m", 0.0),
        registration_margin_m=data.get("registration_margin_m", 0.0),
        origin_epsg3067=tuple(data["hado_local_frame"]["origin_epsg3067"]),
        origin_height_n2000_m=data["hado_local_frame"]["origin_height_N2000_m"],
    )


def truncate_prior(prior: CorridorPrior, new_length_m: float) -> CorridorPrior:
    """A shorter sub-corridor built from the SAME real vertices/width data,
    cut at arc length new_length_m, with recovery relocated to that new
    endpoint. Used for "what if this corridor were shorter" feasibility
    sweeps (e.g. maximum_feasible_corridor_length_m) without fabricating or
    extrapolating any new geometry -- every kept vertex and width block is
    real, unmodified data from the admitted prior.
    """
    if not (0 < new_length_m <= prior.length_m + 1e-6):
        raise CorridorPriorError(f"new_length_m must be in (0, {prior.length_m}]")
    new_length_m = min(new_length_m, prior.length_m)
    idx = int(np.searchsorted(prior.s_values_m, new_length_m, side="right"))
    kept_s = list(prior.s_values_m[:idx])
    kept_xy = [prior.vertices_xy_m[i] for i in range(idx)]
    if not kept_s or abs(kept_s[-1] - new_length_m) > 1e-6:
        kept_s.append(new_length_m)
        kept_xy.append(prior.point_at_s(new_length_m))
    new_blocks = []
    for block in prior.width_blocks:
        if block.s_start_m >= new_length_m - 1e-9:
            break
        new_blocks.append(
            WidthBlock(block.s_start_m, min(block.s_end_m, new_length_m), block.width_m)
        )
    new_vertices = np.asarray(kept_xy, dtype=float)
    new_recovery = np.array(
        [new_vertices[-1, 0], new_vertices[-1, 1], prior.altitude_m]
    )
    return CorridorPrior(
        vertices_xy_m=new_vertices,
        s_values_m=np.asarray(kept_s, dtype=float),
        width_blocks=tuple(new_blocks),
        altitude_m=prior.altitude_m,
        launch_xyz_m=prior.launch_xyz_m,
        recovery_center_xyz_m=new_recovery,
        recovery_radius_m=prior.recovery_radius_m,
        bank_margin_m=prior.bank_margin_m,
        registration_margin_m=prior.registration_margin_m,
        origin_epsg3067=prior.origin_epsg3067,
        origin_height_n2000_m=prior.origin_height_n2000_m,
    )


def reexpress_prior_to_origin(
    prior: CorridorPrior,
    origin_epsg3067: tuple[float, float],
    origin_height_n2000_m: float | None = None,
) -> CorridorPrior:
    """The SAME corridor, in a different HADO-local frame.

    A prior's local metres are only meaningful together with the EPSG:3067
    origin they are measured from. A simulated world built at a different
    origin expects the same physical corridor at different local
    coordinates, so a prior authored against one origin cannot be commanded
    into a world built against another without this re-expression -- the
    vehicle would fly to the right local numbers in the wrong place.

    Only the frame changes. Every absolute EPSG:3067 position is preserved
    exactly, and because the change is a pure translation, every
    arc length, width, curvature, lane count, route length and makespan
    derived from this prior is numerically unchanged.
    """
    if len(tuple(origin_epsg3067)) != 2:
        raise CorridorPriorError("origin_epsg3067 must be (east, north)")
    target = np.asarray(origin_epsg3067, dtype=float)
    if not np.isfinite(target).all():
        raise CorridorPriorError("origin_epsg3067 must be finite")
    # local_new = local_old + (origin_old - origin_new), so that
    # local_new + origin_new == local_old + origin_old (absolute EPSG:3067).
    shift = np.asarray(prior.origin_epsg3067, dtype=float) - target
    return CorridorPrior(
        vertices_xy_m=prior.vertices_xy_m + shift,
        s_values_m=prior.s_values_m,
        width_blocks=prior.width_blocks,
        altitude_m=prior.altitude_m,
        launch_xyz_m=prior.launch_xyz_m + np.array([shift[0], shift[1], 0.0]),
        recovery_center_xyz_m=(
            prior.recovery_center_xyz_m + np.array([shift[0], shift[1], 0.0])
        ),
        recovery_radius_m=prior.recovery_radius_m,
        bank_margin_m=prior.bank_margin_m,
        registration_margin_m=prior.registration_margin_m,
        origin_epsg3067=(float(target[0]), float(target[1])),
        origin_height_n2000_m=(
            prior.origin_height_n2000_m
            if origin_height_n2000_m is None
            else float(origin_height_n2000_m)
        ),
    )


def bins_from_spacing(length_m: float, delta_s_m: float) -> np.ndarray:
    """Bin edges 0, delta_s, 2*delta_s, ..., L (last bin possibly shorter)."""
    n_full = int(math.floor(length_m / delta_s_m))
    edges = list(np.arange(0, n_full + 1) * delta_s_m)
    if edges[-1] < length_m - 1e-9:
        edges.append(length_m)
    else:
        edges[-1] = length_m
    return np.asarray(edges, dtype=float)
