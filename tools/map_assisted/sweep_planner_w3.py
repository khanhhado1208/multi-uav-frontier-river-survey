"""W3 prior-driven sweep routes for the frontier executor (arms S1 and S3; pure functions).

Protocol: docs/research/survey/KNOWN_MAP_BASELINES_PROTOCOL_W3.md. A sweep arm flies
the GIS corridor centreline from s = 0 to the span end at the executor's capture spacing, at fixed
lateral offsets (one UAV at 0 m for S1; three UAVs at (-30, 0, +30) m for S3), senses as the
frontier survey does, and stops after the pass: no frontier phase follows, so the certificate is
*evaluated*, not pursued. It uses the prior only (centreline, altitude, spacing), never the truth.
Coordinates: world XY metres; z = flight altitude.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SweepRoute:
    """Duck-typed stand-in for `corridor_routes.UAVRoute`: the executor's lane phase reads only
    `waypoints_xyz_m` ((K, 3), flight order)."""

    uav_index: int
    waypoints_xyz_m: np.ndarray
    waypoint_kinds: tuple


def sweep_waypoints(prior, span_m, spacing_m, offset_m, launch_xyz):
    """Launch pose, then centreline points every `spacing_m` from s = 0 to the span end at `offset_m`."""
    n = max(1, int(np.ceil(span_m / spacing_m)))
    s_values = np.linspace(0.0, min(span_m, float(prior.length_m)), n + 1)
    pts = [np.asarray(launch_xyz, float)]
    for s in s_values:
        xy = prior.offset_point_at_s(float(s), float(offset_m))
        pts.append(np.array([xy[0], xy[1], prior.altitude_m]))
    return np.asarray(pts)


def sweep_routes(prior, span_m, spacing_m, offsets_m, uav_ids, launch_positions):
    """One SweepRoute per offset, assigned to the first len(offsets_m) UAV ids in order."""
    routes = {}
    for i, (u, off) in enumerate(zip(uav_ids, offsets_m)):
        wps = sweep_waypoints(prior, span_m, spacing_m, off, launch_positions[u])
        routes[u] = SweepRoute(uav_index=i, waypoints_xyz_m=wps,
                               waypoint_kinds=("launch",) + ("survey",) * (len(wps) - 1))
    return routes


SWEEP_OFFSETS_M = {"centreline_sweep": (0.0,), "centreline_sweep_3": (-30.0, 0.0, 30.0),
                   # C0 (SWEEP_THEN_REPAIR_PROTOCOL_C0.md): the same sweeps, followed by the frontier phase
                   "centreline_sweep_repair": (0.0,), "centreline_sweep_3_repair": (-30.0, 0.0, 30.0)}
REPAIR_PLANNERS = ("centreline_sweep_repair", "centreline_sweep_3_repair")
