"""Portable W1G planning operations. Distances are in metres."""

from __future__ import annotations
import dataclasses
from dataclasses import dataclass
import numpy as np
from .spatial import label_components

UAV_IDS = ("quadrotor0", "quadrotor1", "quadrotor2")


@dataclass(frozen=True)
class SurveySettings:
    pixel_stride: int = 12
    plane_band_m: float = 1.5
    pose_tolerance_m: float = 1.0
    attitude_tolerance_deg: float = 0.5
    height_band_m: tuple = (23.0, 27.0)
    lateral_limit_m: float = 300.0
    cell_m: float = 2.0
    min_frontier_cells: int = 3
    height_stride: int = 2
    min_clearance_m: float = 2.0
    prediction_margin_m: float = 1.0
    safety_radius_m: float = 3.0
    min_known_cells: int = 3
    viewpoint_margin_m: float = 10.0
    viewpoint_separation_m: float = 30.0
    max_viewpoint_attempts: int = 2
    viewpoint_offsets_m: tuple = (34.4, 24.0, 14.0, 4.0, -10.0, -20.0, -30.0)
    rotated_offsets_m: tuple = (15.0, 5.0)
    record_below_plane: bool = True
    joint_separation_m: float = 10.0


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
    footprint and the frozen overlap fractions.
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
        if not (0.0 <= across_track_overlap < 1.0) or not (0.0 <= along_track_overlap < 1.0):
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


def declared_rectangle(geometry, position, yaw):
    """The planner's footprint: across-track along body x, along-track along body y."""
    r = rot_z(yaw)
    bx, by = r[:2, 0], r[:2, 1]
    a = geometry.footprint.across_track_m / 2.0
    b = geometry.footprint.along_track_m / 2.0
    c = np.asarray(position, float)[:2]
    return np.array([c - a * bx + b * by, c + a * bx + b * by, c + a * bx - b * by, c - a * bx - b * by])


@dataclasses.dataclass
class Viewpoint:
    xyz: np.ndarray
    yaw: float
    cells: tuple  # (rows, cols) this viewpoint is meant to resolve
    kind: str


def return_cost(xyz, stations_xyz):
    return min(float(np.linalg.norm(np.asarray(xyz) - s)) for s in stations_xyz)


def angle_between_deg(r_a, r_b):
    c = (np.trace(r_a.T @ r_b) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def project_with_depth(evidence, depth, intr, extr, state, stride):
    """Back-project sampled pixels with measured planar depth (optical-axis depth)."""
    u = np.arange(0, intr.width_px, stride)
    v = np.arange(0, intr.height_px, stride)
    uu, vv = np.meshgrid(u, v)
    uu, vv = uu.ravel(), vv.ravel()
    d = np.asarray(depth, float)[vv, uu]
    ok = np.isfinite(d) & (d > 0.0)
    uu, vv, d = uu[ok], vv[ok], d[ok]
    rays = np.column_stack(((uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones(len(uu))))
    r_wb = np.asarray(state.rotation_world_from_body, float)
    r_wc = r_wb @ np.asarray(extr.rotation_body_from_camera, float)
    cam = np.asarray(state.position_world_m, float) + r_wb @ np.asarray(
        extr.translation_body_from_camera_m, float
    )
    points = cam + (rays * d[:, None]) @ r_wc.T
    values = np.asarray(evidence, float)[vv, uu]
    return points, values, np.column_stack((uu, vv))


def measured_clearance(depth, intr, extr, state, c):
    """Vertical clearance to the highest measured surface within the safety radius.

    Uses every `height_stride`-th pixel of the full image: a tall surface near
    the vehicle can appear anywhere in this wide-angle image. Returns
    (clearance or None, nearest image depth, all back-projected points).
    """
    pts, _, _ = project_with_depth(np.zeros_like(depth), depth, intr, extr, state, c.height_stride)
    body = np.asarray(state.position_world_m, float)
    near = np.linalg.norm(pts[:, :2] - body[:2], axis=1) <= c.safety_radius_m
    finite = np.asarray(depth, float)
    finite = finite[np.isfinite(finite) & (finite > 0)]
    nearest = float(finite.min()) if finite.size else None
    clearance = float(body[2] - pts[near, 2].max()) if near.any() else None
    return clearance, nearest, pts


def capture_validity(c, state, commanded_xyz, commanded_yaw, clearance):
    reasons = []
    pos = np.asarray(state.position_world_m, float)
    if float(np.linalg.norm(pos - commanded_xyz)) > c.pose_tolerance_m:
        reasons.append("pose")
    if (
        angle_between_deg(rot_z(commanded_yaw), np.asarray(state.rotation_world_from_body, float))
        > c.attitude_tolerance_deg
    ):
        reasons.append("attitude")
    if not (c.height_band_m[0] <= pos[2] <= c.height_band_m[1]):
        reasons.append("height")
    if clearance is None or clearance < c.min_clearance_m:
        reasons.append("clearance")
    return reasons


class SafetySurface:
    def __init__(self, surface, origin_xy, cell_m, source="synthetic"):
        self.surface = np.asarray(surface, float)
        self.origin = np.asarray(origin_xy, float)
        self.cell_m = float(cell_m)
        self.source = source

    def max_within(self, xy, radius):
        c0 = int(np.floor((xy[0] - radius - self.origin[0]) / self.cell_m))
        c1 = int(np.floor((xy[0] + radius - self.origin[0]) / self.cell_m))
        r0 = int(np.floor((xy[1] - radius - self.origin[1]) / self.cell_m))
        r1 = int(np.floor((xy[1] + radius - self.origin[1]) / self.cell_m))
        rows, cols = self.surface.shape
        if r0 < 0 or c0 < 0 or r1 >= rows or c1 >= cols:
            return None
        return float(self.surface[r0 : r1 + 1, c0 : c1 + 1].max())


def predicted_clearance(task_map, target_xyz, c, surface=None, radius=None):
    """Predicted clearance at a target, or None when no surface height is known.

    The prior surface (when given) bounds heights everywhere inside the world.
    Onboard measured heights within the safety radius can only raise that
    bound. Without a prior, at least `min_known_cells` measured cells are
    required.
    """
    radius = c.safety_radius_m if radius is None else float(radius)
    r = int(np.ceil(radius / task_map.contract.cell_m))
    heights = []
    if surface is not None:
        prior = surface.max_within(np.asarray(target_xyz[:2], float), radius)
        if prior is None:
            return None, 0
        heights.append(prior)
    cell = task_map.cell_of(target_xyz[:2])
    known = np.array([])
    if cell is not None:
        row, col = cell
        window = task_map.z_max[max(0, row - r) : row + r + 1, max(0, col - r) : col + r + 1]
        known = window[np.isfinite(window)]
        if known.size:
            heights.append(float(known.max()))
    if surface is None and known.size < c.min_known_cells:
        return None, int(known.size)
    return float(target_xyz[2] - max(heights)), int(known.size)


class SafeRouter:
    """Windowed eight-neighbour A*. The start cell is forced free. Legs need separate clearance checks."""

    MARGIN_M = 120.0

    def __init__(self, surface, task_map, altitude, c):
        self.surface, self.task_map, self.altitude, self.c = surface, task_map, altitude, c
        self.limit = altitude - (c.min_clearance_m + c.prediction_margin_m)

    def _free(self, r0, r1, c0, c1):
        s = self.surface.surface
        k = int(np.ceil(self.c.safety_radius_m / self.surface.cell_m))
        rows, cols = s.shape
        padded = s[max(0, r0 - k) : min(rows, r1 + k + 1), max(0, c0 - k) : min(cols, c1 + k + 1)]
        height = padded.copy()
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                height = np.maximum(height, np.roll(np.roll(padded, dr, 0), dc, 1))
        oy, ox = r0 - max(0, r0 - k), c0 - max(0, c0 - k)
        height = height[oy : oy + (r1 - r0 + 1), ox : ox + (c1 - c0 + 1)]
        return height <= self.limit

    def route(self, start, goal):
        """List of xy points from start to goal (inclusive), or None."""
        import heapq

        sf = self.surface
        cell = lambda xy: (
            int(np.floor((xy[1] - sf.origin[1]) / sf.cell_m)),
            int(np.floor((xy[0] - sf.origin[0]) / sf.cell_m)),
        )
        (ra, ca), (rb, cb) = cell(start), cell(goal)
        m = int(self.MARGIN_M / sf.cell_m)
        rows, cols = sf.surface.shape
        r0, r1 = max(0, min(ra, rb) - m), min(rows - 1, max(ra, rb) + m)
        c0, c1 = max(0, min(ca, cb) - m), min(cols - 1, max(ca, cb) + m)
        if not (r0 <= ra <= r1 and c0 <= ca <= c1 and r0 <= rb <= r1 and c0 <= cb <= c1):
            return None
        free = self._free(r0, r1, c0, c1)
        start_rc, goal_rc = (ra - r0, ca - c0), (rb - r0, cb - c0)
        free[start_rc] = True  # the UAV is already here
        if not free[goal_rc]:
            return None
        h = lambda rc: np.hypot(rc[0] - goal_rc[0], rc[1] - goal_rc[1])
        best = {start_rc: 0.0}
        parent = {}
        heap = [(h(start_rc), start_rc)]
        steps = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == goal_rc:
                break
            for dr, dc in steps:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not (0 <= nxt[0] < free.shape[0] and 0 <= nxt[1] < free.shape[1]) or not free[nxt]:
                    continue
                g = best[cur] + np.hypot(dr, dc)
                if g < best.get(nxt, np.inf):
                    best[nxt] = g
                    parent[nxt] = cur
                    heapq.heappush(heap, (g + h(nxt), nxt))
        if goal_rc not in best:
            return None
        path = [goal_rc]
        while path[-1] != start_rc:
            path.append(parent[path[-1]])
        path.reverse()
        centre = lambda rc: np.array(
            [
                sf.origin[0] + (rc[1] + c0 + 0.5) * sf.cell_m,
                sf.origin[1] + (rc[0] + r0 + 0.5) * sf.cell_m,
            ]
        )
        pts = (
            [np.asarray(start[:2], float)]
            + [centre(rc) for rc in path[1:-1]]
            + [np.asarray(goal[:2], float)]
        )
        return pts

    @staticmethod
    def length(points):
        return float(sum(np.linalg.norm(b - a) for a, b in zip(points, points[1:])))


def return_distance(router, xyz, stations_xyz):
    """route length to the nearest reachable station (straight line without a router)."""
    if router is None:
        return return_cost(xyz, stations_xyz)
    best = np.inf
    for st in sorted(stations_xyz, key=lambda q: float(np.linalg.norm(q - xyz))):
        path = router.route(xyz, st)
        if path is not None:
            best = min(best, SafeRouter.length(path))
    return best


def safe_viewpoints(task_map, prior, geometry, altitude, clusters, c, surface):
    """Frontier viewpoint candidates: first safe pose whose footprint covers the cell.

    Returns (viewpoints, unreachable cell count). A cell with no safe covering
    candidate is unreachable under the safety contract and stays owed.
    """
    from shapely import contains_xy
    from shapely.geometry import Polygon

    half_across = geometry.footprint.across_track_m / 2.0
    viewpoints, unreachable = [], 0
    for kind, (rr, cc) in clusters:
        pts = task_map.centres[rr, cc]
        remaining = np.ones(len(rr), bool)
        while remaining.any():
            i = int(np.flatnonzero(remaining)[0])
            centre = pts[i]
            near = remaining & (np.hypot(pts[:, 0] - centre[0], pts[:, 1] - centre[1]) <= 12.0)
            if kind == "frontier":
                u = task_map.unobserved_neighbour_direction(rr[near], cc[near])
                if u is None:
                    remaining[i] = False
                    continue
                across = yaw_for_across(u)
                candidates = [
                    (centre + u * min(o, half_across - c.viewpoint_margin_m), across)
                    for o in c.viewpoint_offsets_m
                ]
                candidates += [(centre + u * o, across + np.pi / 2) for o in c.rotated_offsets_m]
            else:
                s = float(np.clip(task_map.chainage[rr[i], cc[i]], 0.0, prior.length_m))
                t = prior.tangent_at_s(s)
                nrm = np.array([-t[1], t[0]])
                yaw = yaw_for_travel(t)
                candidates = [(centre + nrm * o, yaw) for o in (0.0, 10.0, -10.0, 20.0, -20.0)]
            chosen = None
            for xy, yaw in candidates:
                xyz = np.array([*xy, altitude])
                poly = Polygon(declared_rectangle(geometry, xyz, yaw)).buffer(-2.0)
                if not contains_xy(poly, centre[0], centre[1]):
                    continue
                clearance, _ = predicted_clearance(task_map, xyz, c, surface)
                if clearance is None or clearance < c.min_clearance_m + c.prediction_margin_m:
                    continue
                chosen = (xyz, yaw, poly)
                break
            if chosen is None:
                unreachable += 1
                remaining[i] = False
                continue
            xyz, yaw, poly = chosen
            covered = remaining & contains_xy(poly, pts[:, 0], pts[:, 1])
            covered[i] = True
            viewpoints.append(Viewpoint(xyz, yaw, (rr[covered], cc[covered]), kind))
            remaining &= ~covered
    return viewpoints, unreachable


def owed_clusters(task_map, c):
    # same owed work as the certificate: frontiers and unseen centreline cells
    clusters = [
        ("frontier", cl) for cl in task_map.frontier_clusters() if len(cl[0]) >= c.min_frontier_cells
    ]
    missing = task_map.centreline_cells & ~task_map.seen() & task_map.region
    labels, n = label_components(missing)
    for k in range(1, n + 1):
        clusters.append(("centreline", np.nonzero(labels == k)))
    return clusters


def residual_assign(
    viewpoints,
    positions,
    consumed,
    stations_xyz,
    router,
    assignment,
    attempts,
    blacklist,
    retired,
    stranded_out,
    c,
    usable,
):
    """Update assignment in place for one nearest-pair round. Return budget flag and cost log."""

    def back_cost(xyz):
        return return_distance(router, xyz, stations_xyz)

    vps = [
        v
        for v in viewpoints
        if sum(np.linalg.norm(v.xyz[:2] - a) < 5.0 for a in attempts) < c.max_viewpoint_attempts
        and all(np.linalg.norm(v.xyz[:2] - b) >= 5.0 for b in blacklist)
    ]
    busy = [assignment[u].xyz for u in assignment]
    vps = [
        v
        for v in vps
        if all(np.linalg.norm(v.xyz[:2] - b[:2]) >= c.viewpoint_separation_m for b in busy)
    ]
    free = [u for u in UAV_IDS if u not in assignment and u not in retired and u not in stranded_out]
    pairs = []
    for u in free:
        for k, v in enumerate(vps):
            go = float(np.linalg.norm(v.xyz - positions[u]))
            pairs.append((go, u, k, v))
    ranked = []
    costs = []
    for go, u, k, v in sorted(pairs, key=lambda p: p[0]):
        if router is not None:
            path = router.route(positions[u], v.xyz)
            if path is None:
                costs.append(dict(uav=u, viewpoint=k, route_m=None, rejected="no safe route"))
                continue
            go = SafeRouter.length(path)
        back = back_cost(v.xyz)
        ranked.append((go, u, k, consumed[u] + go + back <= usable))
        costs.append(
            dict(
                uav=u,
                viewpoint=k,
                route_m=go,
                return_m=back,
                consumed_m=consumed[u],
                remaining_m=usable - consumed[u],
                feasible=ranked[-1][3],
                rejected=None if ranked[-1][3] else "budget: used + route + return > usable",
            )
        )
    pairs = ranked
    taken, chosen = set(), []
    infeasible = False
    for go, u, k, feasible in sorted(pairs, key=lambda p: p[0]):
        v = vps[k]
        if u in taken or any(
            np.linalg.norm(v.xyz[:2] - w.xyz[:2]) < c.viewpoint_separation_m for w in chosen
        ):
            continue
        if not feasible:
            infeasible = True
            continue
        assignment[u] = v
        taken.add(u)
        chosen.append(v)
    blocked_by_budget = infeasible and not chosen and not assignment
    return blocked_by_budget, costs


def integrate_capture(task_map, evidence, depth, intr, extr, state, c):
    """Apply one admitted frame. Evidence is the binary water mask aligned with depth."""
    points, values, _ = project_with_depth(evidence, depth, intr, extr, state, c.pixel_stride)
    elevated = points[:, 2] > c.plane_band_m
    low = points[:, 2] < -c.plane_band_m
    if c.record_below_plane:
        task_map.update_below_plane(points[low, :2], values[low] > 0.5)
    keep = ~low
    points, values, elevated = points[keep], values[keep], elevated[keep]
    is_target = np.asarray(values > 0.5, bool) & ~elevated
    task_map.update(points[:, :2], is_target, elevated=elevated)
