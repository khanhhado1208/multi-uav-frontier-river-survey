"""W1 joint-safety helpers for the frontier executor (pure functions; no state, no I/O).

Protocol: docs/research/survey/SEPARATION_SUCCESSOR_PROTOCOL_W1.md. The frozen
executor `survey_mission.run_016` commands per-UAV straight synchronized moves at one altitude and
never checks the distance between UAVs. These helpers add, behind default-off contract fields:

* `joint_filter` — pass the fleet's desired XY targets through the shared buffered Voronoi cells
  (Zhou, Wang, Bandyopadhyay, Schwager, RA-L 2017; `buffered_voronoi_execution.buffered_step`).
  Each UAV's move is projected into its own cell shrunk by half the required separation, so two
  straight synchronized moves stay >= separation_m apart (single-integrator argument; the
  guarantee is for the kinematic model only). UAVs without a goal are present at their position.
* `recovery_slots` — distinct recovery points at one station: the station plus each UAV's own
  lateral offset along the corridor normal, so the fleet does not converge on one point.
* `yield_targets` — the fixed-priority deadlock rule: the lowest-id blocked UAV keeps its goal, the
  others step away from it along the corridor normal by the separation distance.

All coordinates are world XY metres; arrays are in fleet order (UAV ids sorted as the caller
passes them). Nothing here reads a map or a truth file.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from semantic_uav_coverage.buffered_voronoi_execution import (  # noqa: E402
    NUMERICAL_TOLERANCE_M,
    buffered_step,
    minimum_segment_separation,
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
    step = buffered_step(p, d, max_step_m=max_step, separation_m=required, tracking_error_m=tracking_error_m)
    return step.targets_xy.copy(), step.modified.copy(), minimum_segment_separation(p, step.targets_xy)


def recovery_slots(station_xyz, normal_xy, offsets_m):
    """Distinct recovery points: station + offset * unit normal, altitude kept. (N, 3) array."""
    s = np.asarray(station_xyz, float)
    n = np.asarray(normal_xy, float)
    n = n / np.linalg.norm(n)
    return np.array([[s[0] + o * n[0], s[1] + o * n[1], s[2]] for o in offsets_m])


def yield_targets(positions_xy, blocked, normal_xy, separation_m):
    """Fixed-priority deadlock rule for the UAVs flagged `blocked` (bool, fleet order).

    The lowest-index blocked UAV keeps its goal (returned target = its own position, meaning
    "unchanged"); every other blocked UAV gets a one-step yield target: its position moved
    `separation_m` along the corridor normal, in the direction away from the keeper. Non-blocked
    UAVs are returned unchanged. Deterministic; no randomness.
    """
    p = np.asarray(positions_xy, float).reshape(-1, 2)
    out = p.copy()
    idx = np.flatnonzero(np.asarray(blocked, bool))
    if len(idx) < 2:
        return out, None
    keeper = int(idx[0])
    n = np.asarray(normal_xy, float)
    n = n / np.linalg.norm(n)
    for i in idx[1:]:
        side = np.sign(float(np.dot(p[i] - p[keeper], n))) or 1.0
        out[i] = p[i] + side * separation_m * n
    return out, keeper
