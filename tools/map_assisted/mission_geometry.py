#!/usr/bin/env python3
"""Corridor attitude, nadir footprint geometry and candidate viewpoints for the frontier survey."""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

import mission_context as pm  # noqa: E402
from semantic_uav_coverage.corridor_allocation import best_feasible_plan  # noqa: E402
from semantic_uav_coverage.corridor_resolve import (  # noqa: E402
    UAVProgress,
    resolve_remaining_workload,
)
from semantic_uav_coverage.corridor_routes import build_fleet_routes  # noqa: E402
from semantic_uav_coverage.corridor_semantic_workload import (  # noqa: E402
    COMPLETED,
    OBSERVED,
    bin_workload,
    effective_lane_vector,
    workload_provenance,
)
from semantic_uav_coverage.observations import (  # noqa: E402
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (  # noqa: E402
    PixelSampling,
    project_semantic_relevance,
)
from semantic_uav_coverage.spatial_task_map import (  # noqa: E402
    SpatialTaskMap,
    TaskContract,
)

VERSION = "SUCCESSOR-015"
OUT_ROOT = ROOT / "results/analysis/SUCCESSOR-015"
UAV_IDS = pm.UAV_IDS
LATERAL_LIMIT_M = 300.0
TASK_CELL_M = 2.0
MIN_FRONTIER_CELLS = 3
ATTITUDE_TOLERANCE_DEG = 0.5
FOOTPRINT_CORNER_TOLERANCE_M = 1.0
# Flight is at a fixed height above the water plane (the frozen camera
# geometry). Clearance to terrain and canopy is measured, not assumed: the
# nearest valid depth in every admitted image must be at least this.
MIN_CLEARANCE_M = 2.0
OVERLAP_TOLERANCE = 0.02
VIEWPOINT_MARGIN_M = 10.0
VIEWPOINT_SEPARATION_M = 30.0
MAX_VIEWPOINT_ATTEMPTS = 2
MAX_STEPS = 400
# Offline representation study only: False starts in the residual (frontier)
# phase without the lane plan. The frozen successor uses lanes first.
USE_LANE_PHASE = True
TERMINAL_STATES = (
    "TASK_COMPLETE_UNDER_DECLARED_CONTRACT",
    "TARGET_EXTENT_UNRESOLVED",
    "RESOURCE_LIMIT_REACHED_AND_RECOVERED",
    "NO_FEASIBLE_CONTINUATION_FOUND",
    "STEP_BUDGET_REACHED_AND_RECOVERED",
    "EXECUTION_FAILURE",
)


# --------------------------------------------------------------------------
# geometry: attitude, footprint
# --------------------------------------------------------------------------
def rot_z(psi):
    c, s = np.cos(psi), np.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def yaw_for_travel(direction_xy):
    """Yaw with body y along `direction_xy` (image width across it)."""
    d = np.asarray(direction_xy, float)
    d = d / np.linalg.norm(d)
    return float(np.arctan2(-d[0], d[1]))


def yaw_for_across(axis_xy):
    """Yaw with body x (image width) along `axis_xy`."""
    a = np.asarray(axis_xy, float)
    return float(np.arctan2(a[1], a[0]))


class CorridorAttitude:
    """Corridor-tangent attitude, signed by the direction of travel."""

    def __init__(self, prior):
        self.prior = prior
        self.verts = np.asarray(prior.vertices_xy_m, float)
        self.svals = np.asarray(prior.s_values_m, float)
        self.sign = {}

    def chainage(self, xy):
        s, _ = pm.project_to_centreline(np.asarray(xy, float)[None, :2], self.verts, self.svals)
        return float(np.clip(s[0], 0.0, self.prior.length_m))

    def yaw(self, uav, from_xyz, to_xyz):
        s0, s1 = self.chainage(from_xyz), self.chainage(to_xyz)
        if s1 > s0 + 0.5:
            self.sign[uav] = 1.0
        elif s1 < s0 - 0.5:
            self.sign[uav] = -1.0
        sign = self.sign.get(uav, 1.0)
        return yaw_for_travel(sign * self.prior.tangent_at_s(s1))


def camera_model():
    calib = json.loads(pm.CAMERA_PATH.read_text())
    intr = CameraIntrinsics(**calib["intrinsics"])
    extr = CameraExtrinsics(calib["rotation_body_from_camera"], calib["translation_body_from_camera_m"])
    return intr, extr


def image_corners_world(intr, extr, position, rotation):
    """Ground-plane (z = 0) points of the four outer image corners.

    Array index i is a pixel centre, so the image edges lie at -0.5 and
    size - 0.5 (camera_native_005 pixel convention).
    """
    w, h = intr.width_px - 0.5, intr.height_px - 0.5
    uv = np.array([[-0.5, -0.5], [w, -0.5], [w, h], [-0.5, h]])
    rbc = np.asarray(extr.rotation_body_from_camera, float)
    tbc = np.asarray(extr.translation_body_from_camera_m, float)
    cam_pos = np.asarray(position, float) + rotation @ tbc
    r_wc = rotation @ rbc
    out = []
    for u, v in uv:
        ray = r_wc @ np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0])
        t = -cam_pos[2] / ray[2]
        out.append((cam_pos + t * ray)[:2])
    return np.array(out)


def declared_rectangle(geometry, position, yaw):
    """The planner's footprint: across-track along body x, along-track along body y."""
    r = rot_z(yaw)
    bx, by = r[:2, 0], r[:2, 1]
    a = geometry.footprint.across_track_m / 2.0
    b = geometry.footprint.along_track_m / 2.0
    c = np.asarray(position, float)[:2]
    return np.array([c - a * bx + b * by, c + a * bx + b * by, c + a * bx - b * by, c - a * bx - b * by])


def rectangle_overlap(p, q):
    from shapely.geometry import Polygon
    a, b = Polygon(p), Polygon(q)
    return float(a.intersection(b).area / a.area) if a.area > 0 else 0.0


def angle_between_deg(r_a, r_b):
    c = (np.trace(r_a.T @ r_b) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


# --------------------------------------------------------------------------
# residual tasking (frontier viewpoints, greedy assignment)
# --------------------------------------------------------------------------
@dataclasses.dataclass
class Viewpoint:
    xyz: np.ndarray
    yaw: float
    cells: tuple  # (rows, cols) this viewpoint is meant to resolve
    kind: str


def owed_clusters(task_map):
    """Significant frontier clusters plus unobserved centreline cells."""
    clusters = [("frontier", c) for c in task_map.frontier_clusters()
                if len(c[0]) >= task_map.contract.min_frontier_cells]
    missing = task_map.centreline_cells & ~task_map.observed() & task_map.region
    from semantic_uav_coverage.spatial_task_map import label_components
    labels, n = label_components(missing)
    for k in range(1, n + 1):
        rr, cc = np.nonzero(labels == k)
        clusters.append(("centreline", (rr, cc)))
    return clusters


def make_viewpoints(task_map, prior, geometry, altitude):
    half_across = geometry.footprint.across_track_m / 2.0
    viewpoints = []
    for kind, (rr, cc) in owed_clusters(task_map):
        remaining = np.ones(len(rr), bool)
        while remaining.any():
            i = int(np.flatnonzero(remaining)[0])
            centre = task_map.centres[rr[i], cc[i]]
            near = remaining & (np.hypot(task_map.centres[rr, cc][:, 0] - centre[0],
                                         task_map.centres[rr, cc][:, 1] - centre[1]) <= 12.0)
            if kind == "frontier":
                u = task_map.unobserved_neighbour_direction(rr[near], cc[near])
                if u is None:
                    remaining[i] = False
                    continue
                xy = centre + u * (half_across - VIEWPOINT_MARGIN_M)
                yaw = yaw_for_across(u)
            else:
                xy = centre
                s = float(np.clip(task_map.chainage[rr[i], cc[i]], 0.0, prior.length_m))
                yaw = yaw_for_travel(prior.tangent_at_s(s))
            rect = declared_rectangle(geometry, np.array([*xy, altitude]), yaw)
            from shapely import contains_xy
            from shapely.geometry import Polygon
            poly = Polygon(rect).buffer(-2.0)
            pts = task_map.centres[rr, cc]
            inside = contains_xy(poly, pts[:, 0], pts[:, 1])
            covered = remaining & inside
            covered[i] = True
            viewpoints.append(Viewpoint(np.array([*xy, altitude]), yaw,
                                        (rr[covered], cc[covered]), kind))
            remaining &= ~covered
    return viewpoints


def station_points(prior, stations):
    return [np.array([*prior.point_at_s(s), prior.altitude_m]) for s in stations]


def return_cost(xyz, stations_xyz):
    return min(float(np.linalg.norm(np.asarray(xyz) - s)) for s in stations_xyz)


# --------------------------------------------------------------------------
# the successor loop
# --------------------------------------------------------------------------
def command(backend, targets, yaws, commands_attitude):
    if commands_attitude:
        backend.command_targets(targets, increment_m=10.0,
                                rotations={u: rot_z(yaws[u]) for u in targets})
    else:
        backend.command_targets(targets, increment_m=10.0)


def geometry_acceptance(frames, geometry):
    """Attitude, footprint and overlap checks on the admitted captures."""
    if not frames:
        return dict(status="NO_FRAMES")
    att = [f["attitude_error_deg"] for f in frames]
    clearances = [f["clearance_m"] for f in frames if f.get("clearance_m") is not None]
    corner = [f["corner_error_m"] for f in frames]
    overlaps = []
    by_uav = {}
    for f in frames:
        by_uav.setdefault(f["uav"], []).append(f)
    for u, seq in by_uav.items():
        for a, b in zip(seq, seq[1:]):
            if a["phase"] != "LANES" or b["phase"] != "LANES":
                continue
            if a["step"] + 1 != b["step"] or abs(a["commanded_yaw_deg"] - b["commanded_yaw_deg"]) > 20:
                continue
            ya, yb = np.radians(a["commanded_yaw_deg"]), np.radians(b["commanded_yaw_deg"])
            ra = declared_rectangle(geometry, np.asarray(a["position"]), ya)
            rb = declared_rectangle(geometry, np.asarray(b["position"]), yb)
            along = rot_z(ya)[:2, 1]
            step_vec = np.asarray(b["position"])[:2] - np.asarray(a["position"])[:2]
            if abs(step_vec @ rot_z(ya)[:2, 0]) > 5.0:
                continue  # a lane change, not an along-track step
            if abs(step_vec @ along) < 1e-3:
                continue
            overlaps.append(rectangle_overlap(ra, rb))
    required = geometry.along_track_overlap - OVERLAP_TOLERANCE
    return dict(
        attitude_error_deg_max=max(att), attitude_ok=max(att) <= ATTITUDE_TOLERANCE_DEG,
        corner_error_m_max=max(corner), footprint_ok=max(corner) <= FOOTPRINT_CORNER_TOLERANCE_M,
        along_track_pairs=len(overlaps),
        along_track_overlap_min=min(overlaps) if overlaps else None,
        overlap_ok=bool(overlaps) and min(overlaps) >= required,
        overlap_required=required,
        clearance_min_m=min(clearances) if clearances else None,
        clearance_violations=sum(c < MIN_CLEARANCE_M for c in clearances),
        clearance_ok=bool(clearances) and min(clearances) >= MIN_CLEARANCE_M,
    )


# --------------------------------------------------------------------------
# live entry
# --------------------------------------------------------------------------
