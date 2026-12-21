from __future__ import annotations

from dataclasses import dataclass

import numpy as np

NUMERICAL_TOLERANCE_M = 1e-8


def _fleet_array(value, name):
    array = np.asarray(value, dtype=float)
    if array.ndim != 2 or array.shape[1] != 2 or len(array) == 0 or not np.isfinite(array).all():
        raise ValueError(f"{name} must be a finite, nonempty N by 2 array.")
    return array


@np.errstate(over="raise", invalid="raise", divide="raise")
def minimum_segment_separation(start_xy, end_xy):
    """Minimum pairwise distance over synchronized linear segments, in metres.

    Evaluates the closest point of each relative-motion segment analytically;
    checking only start/end positions can miss a collision. Returns None for
    one vehicle. This does not certify an arbitrary simulator interpolation.
    """
    start = _fleet_array(start_xy, "start_xy")
    end = _fleet_array(end_xy, "end_xy")
    if start.shape != end.shape:
        raise ValueError("Fleet shapes must match.")
    minimum = None
    velocity = end - start
    for i in range(len(start)):
        for j in range(i):
            relative = start[i] - start[j]
            motion = velocity[i] - velocity[j]
            norm2 = float(motion @ motion)
            inner = float(relative @ motion)
            if not np.isfinite([norm2, inner]).all():
                raise ValueError("Nonfinite relative-motion arithmetic.")
            tau = 0.0 if norm2 == 0 else float(np.clip(-inner / norm2, 0.0, 1.0))
            distance = float(np.linalg.norm(relative + tau * motion))
            if not np.isfinite(distance):
                raise ValueError("Nonfinite segment distance.")
            minimum = distance if minimum is None else min(minimum, distance)
    return minimum


def _project_halfplanes(desired, normals, limits):
    """Numerical 2-D projection by enumerating active sets of size <=2.

    The feasible polyhedron must contain zero; all normals are unit vectors.
    Interior, single-edge and vertex optima exhaust the 2-D cases. Zero is a
    feasible fallback for degenerate cells. Near-parallel intersections are
    skipped; this may be conservative rather than the exact closest point.
    Subsequent separation and speed checks are mandatory. This helper is local
    to the small centralized prototype; it is not a scalable QP implementation.
    """
    if not len(normals):
        return desired.copy()

    def admissible(candidate):
        return bool(np.all(normals @ candidate <= limits + 1e-10))

    if admissible(desired):
        return desired.copy()
    candidates = [np.zeros(2)]
    for normal, limit in zip(normals, limits):
        point = desired - (normal @ desired - limit) * normal
        if admissible(point):
            candidates.append(point)
    for i in range(len(normals)):
        for j in range(i):
            matrix = normals[[i, j]]
            if abs(np.linalg.det(matrix)) <= 1e-12:
                continue
            point = np.linalg.solve(matrix, limits[[i, j]])
            if admissible(point):
                candidates.append(point)
    return min(candidates, key=lambda point: float(np.sum((point - desired) ** 2)))


@dataclass(frozen=True)
class BufferedStep:
    """One checked nominal joint step; status may be SAFE_HOLD without progress."""

    targets_xy: np.ndarray
    raw_targets_xy: np.ndarray
    modified: np.ndarray
    minimum_nominal_separation_m: float | None
    required_nominal_separation_m: float
    status: str
    numerical_tolerance_m: float = NUMERICAL_TOLERANCE_M


@np.errstate(over="raise", invalid="raise", divide="raise")
def buffered_step(positions_xy, desired_targets_xy, *, max_step_m, separation_m, tracking_error_m=0.0):
    """Filter any joint target operator through the SAME old-position BVCs.

    Inputs are actual position estimates and arbitrary goals, in world metres.
    Initial nominal separation must be >= separation_m+2*tracking_error_m.
    The requested displacement is speed-capped then projected into the BVC.
    Projection onto a convex set containing zero cannot increase its norm.
    Invalid initial separation raises; holding does not repair an unsafe start.
    A SAFE_HOLD is safety-only and must never be interpreted as task completion.
    """
    positions = _fleet_array(positions_xy, "positions_xy")
    desired = _fleet_array(desired_targets_xy, "desired_targets_xy")
    if positions.shape != desired.shape:
        raise ValueError("Fleet shapes must match.")
    if not (
        np.isfinite(max_step_m)
        and max_step_m > 0
        and np.isfinite(separation_m)
        and separation_m > 0
        and np.isfinite(tracking_error_m)
        and tracking_error_m >= 0
    ):
        raise ValueError("Invalid step, separation or tracking bound.")
    required = separation_m + 2 * tracking_error_m
    if not np.isfinite(required):
        raise ValueError("Nonfinite derived separation.")
    initial = minimum_segment_separation(positions, positions)
    if initial is not None and initial < required:
        raise ValueError("INVALID_INITIAL_SEPARATION: no safety certificate.")
    displacement = desired - positions
    lengths = np.linalg.norm(displacement, axis=1)
    capped = displacement * np.minimum(1.0, max_step_m / np.maximum(lengths, 1e-15))[:, None]
    if not np.isfinite(capped).all():
        raise ValueError("Nonfinite capped displacement.")
    filtered = np.empty_like(capped)
    for i in range(len(positions)):
        other = np.arange(len(positions)) != i
        relative = positions[other] - positions[i]
        distances = np.linalg.norm(relative, axis=1)
        normals = relative / distances[:, None]
        limits = (distances - required) / 2
        filtered[i] = _project_halfplanes(capped[i], normals, limits)
    targets = positions + filtered
    if not (np.isfinite(filtered).all() and np.isfinite(targets).all()):
        raise ValueError("Nonfinite execution command; do not execute.")
    minimum = minimum_segment_separation(positions, targets)
    if minimum is not None and minimum < required - NUMERICAL_TOLERANCE_M:
        raise RuntimeError("BVC numerical validation failed; do not execute.")
    if np.any(np.linalg.norm(filtered, axis=1) > max_step_m + 1e-8):
        raise RuntimeError("Step limit validation failed; do not execute.")
    moved = np.linalg.norm(filtered, axis=1) > 1e-8
    return BufferedStep(
        targets.copy(),
        desired.copy(),
        np.linalg.norm(targets - desired, axis=1) > 1e-8,
        minimum,
        required,
        "SAFE_MOVE" if moved.any() else "SAFE_HOLD",
    )


def joint_filter(positions_xy, desired_xy, separation_m, tracking_error_m=0.0):
    """Filter desired XY targets through buffered Voronoi cells built on the current positions.

    Returns (filtered_xy (N, 2), modified (N,) bool, segment_separation_m or None). The speed cap
    inside `buffered_step` is set to the largest requested displacement so that only the cell
    projection acts; the frozen executor has already applied its own step limits.
    """
    p = np.asarray(positions_xy, float).reshape(-1, 2)
    d = np.asarray(desired_xy, float).reshape(-1, 2)
    if len(p) < 2:
        return d.copy(), np.zeros(len(p), bool), None
    max_step = float(np.linalg.norm(d - p, axis=1).max()) + 1e-6
    # Amendment A2 (2026-10-13): a previous filtered step can leave two UAVs exactly on the buffer
    # (measured 9.99999999999999 m, a 1e-14 m floating-point deficit), and `buffered_step` refuses any
    # start below the required separation. Within NUMERICAL_TOLERANCE_M the current separation is
    # used as the requirement, so the guarantee is separation_m - 1e-8 m; a larger deficit is a
    # real violation and still raises.
    initial = minimum_segment_separation(p, p)
    required = separation_m
    if initial is not None and separation_m - NUMERICAL_TOLERANCE_M <= initial < separation_m:
        required = float(initial)
    step = buffered_step(
        p, d, max_step_m=max_step, separation_m=required, tracking_error_m=tracking_error_m
    )
    return step.targets_xy.copy(), step.modified.copy(), minimum_segment_separation(p, step.targets_xy)
