"""World-frame spatial task map and completion certificate for the successor.

Replaces the lossy per-bin lateral profile as the *completion* state. Each
projected sample is kept at its world position (HADO metres), so observing one
chainage never completes a neighbouring one.

Cell states (never collapsed):

  UNOBSERVED            no admitted sample landed in the cell
  OBSERVED_NON_TARGET   observed; the majority of its samples are not target
  OBSERVED_TARGET       observed; the majority of its samples are target
  INFERRED_TARGET       reserved; this successor never infers target cells
  SURVEY_COMPLETED      an OBSERVED_TARGET cell of the task component that has
                        no UNOBSERVED neighbour inside the declared region

Declared task coverage contract (`TaskContract`):

  region R   cells whose centreline chainage lies in [0, L] and whose lateral
             offset is within +-lateral_limit_m of the prior centreline;
  task T     8-connected OBSERVED_TARGET components that intersect the
             centreline section (the nearest component if none does);
  frontier   task cells with an UNOBSERVED 8-neighbour inside R;
  complete   no frontier cluster of at least min_frontier_cells cells and
             no unseen centreline cell inside R (the survey must see the
             whole prior centreline section).

  UNKNOWN_EXTENT is reported when T reaches the lateral limit of R: the task
  continues beyond what the contract asks the fleet to survey.

Depth-consistent use (SUCCESSOR-016): `update(..., elevated=...)`
records samples whose measured 3-D point lies above the water-plane band.
Such a cell is ELEVATED (canopy, high bank, structure): it is observed and
it bounds the task (it is not a frontier), but it is never target, because
the task is the water surface visible from the survey altitude. `z` feeds a
per-cell maximum surface height used by the safety predictor. Without these
arguments every count and state is exactly the SUCCESSOR-015 one.

Below-plane returns (SUCCESSOR-019): `update_below_plane(...)` records
samples whose measured point lies below the water-plane band. As in occupancy
mapping, a valid depth return is an observation of its cell: a cell seen only
below the band is BELOW_PLANE, bounds the task like ELEVATED and is never
target. If most of its returns look like target (water at another level), an
8-connected group of at least `min_frontier_cells` such cells touching the task
makes the extent UNKNOWN (`unknown_extent`), so the certificate cannot silently
cut a real target off at a level change. Smaller groups are tolerated and
counted, exactly as small frontier clusters are. Until
`update_below_plane` is first called, every count, state and certificate
field is exactly the SUCCESSOR-017 one.

Completion by the absence of frontiers is the standard frontier-based
criterion (Yamauchi, "A frontier-based approach for autonomous exploration",
CIRA 1997), applied here to the semantic task region rather than free space.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

UNOBSERVED = 0
OBSERVED_NON_TARGET = 1
OBSERVED_TARGET = 2
INFERRED_TARGET = 3
SURVEY_COMPLETED = 4
ELEVATED = 5
BELOW_PLANE = 6

STATE_NAMES = {
    UNOBSERVED: "UNOBSERVED",
    OBSERVED_NON_TARGET: "OBSERVED_NON_TARGET",
    OBSERVED_TARGET: "OBSERVED_TARGET",
    INFERRED_TARGET: "INFERRED_TARGET",
    SURVEY_COMPLETED: "SURVEY_COMPLETED",
    ELEVATED: "ELEVATED",
    BELOW_PLANE: "BELOW_PLANE",
}

_NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


@dataclass(frozen=True)
class TaskContract:
    span_m: float
    lateral_limit_m: float = 300.0
    cell_m: float = 2.0
    min_frontier_cells: int = 3


def project_to_polyline(points_xy, vertices_xy, s_values):
    """Chainage and signed (left-positive) offset of points against a polyline.

    Nearest segment by clipped distance; the first and last segments
    extrapolate chainage beyond the ends.
    """
    pts = np.asarray(points_xy, float)
    a = vertices_xy[:-1]
    b = vertices_xy[1:]
    ab = b - a
    denom = np.maximum((ab * ab).sum(1), 1e-12)
    s_best = np.zeros(len(pts))
    d_best = np.full(len(pts), np.inf)
    off_best = np.zeros(len(pts))
    last = len(a) - 1
    for k in range(len(a)):
        delta = pts - a[k]
        raw = (delta @ ab[k]) / denom[k]
        t = np.clip(raw, 0.0, 1.0)
        proj = a[k] + t[:, None] * ab[k]
        dist = np.linalg.norm(pts - proj, axis=1)
        # beyond either end the chainage is extrapolated (s < 0 or s > L), so
        # points past the span's end caps fall outside the declared region
        lo = 0.0 if k > 0 else -np.inf
        hi = 1.0 if k < last else np.inf
        t = np.clip(raw, lo, hi)
        proj = a[k] + t[:, None] * ab[k]
        better = dist < d_best
        tangent = ab[k] / np.sqrt(denom[k])
        normal = np.array([-tangent[1], tangent[0]])
        d_best = np.where(better, dist, d_best)
        s_best = np.where(better, s_values[k] + t * (s_values[k + 1] - s_values[k]), s_best)
        off_best = np.where(better, (pts - proj) @ normal, off_best)
    return s_best, off_best


def label_components(mask):
    """8-connected component labels of a boolean grid (0 = background)."""
    mask = np.asarray(mask, bool)
    labels = np.zeros(mask.shape, dtype=np.int32)
    current = 0
    rows, cols = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if labels[r0, c0]:
            continue
        current += 1
        stack = [(r0, c0)]
        labels[r0, c0] = current
        while stack:
            r, c = stack.pop()
            for dr, dc in _NEIGHBOURS:
                rr, cc = r + dr, c + dc
                if 0 <= rr < rows and 0 <= cc < cols and mask[rr, cc] and not labels[rr, cc]:
                    labels[rr, cc] = current
                    stack.append((rr, cc))
    return labels, current


class SpatialTaskMap:
    """Per-cell sample and target counts on a world-aligned grid."""

    def __init__(self, vertices_xy, s_values, contract: TaskContract):
        self.contract = contract
        self.vertices = np.asarray(vertices_xy, float)
        self.s_values = np.asarray(s_values, float)
        pad = contract.lateral_limit_m + 2 * contract.cell_m
        lo = self.vertices.min(axis=0) - pad
        hi = self.vertices.max(axis=0) + pad
        self.origin = np.floor(lo / contract.cell_m) * contract.cell_m
        size = np.ceil((hi - self.origin) / contract.cell_m).astype(int)
        self.cols, self.rows = int(size[0]), int(size[1])
        self.n_obs = np.zeros((self.rows, self.cols), dtype=np.int32)
        self.n_target = np.zeros((self.rows, self.cols), dtype=np.int32)
        self.n_elev = np.zeros((self.rows, self.cols), dtype=np.int32)
        self.z_max = np.full((self.rows, self.cols), -np.inf)
        self.n_low = np.zeros((self.rows, self.cols), dtype=np.int32)
        self.n_low_target = np.zeros((self.rows, self.cols), dtype=np.int32)
        self.tracks_below_plane = False
        cx = self.origin[0] + (np.arange(self.cols) + 0.5) * contract.cell_m
        cy = self.origin[1] + (np.arange(self.rows) + 0.5) * contract.cell_m
        gx, gy = np.meshgrid(cx, cy)
        self.centres = np.stack([gx, gy], axis=-1)
        s, off = project_to_polyline(self.centres.reshape(-1, 2), self.vertices, self.s_values)
        s = s.reshape(self.rows, self.cols)
        off = off.reshape(self.rows, self.cols)
        self.chainage = s
        self.offset = off
        self.region = (s >= 0.0) & (s <= contract.span_m) & (np.abs(off) <= contract.lateral_limit_m)
        # a cell is on the centreline section if the section passes through it
        self.centreline_cells = np.zeros_like(self.region)
        for s_i in np.arange(0.0, contract.span_m + 1e-9, contract.cell_m / 2):
            p = self._point_at(s_i)
            cell = self.cell_of(p)
            if cell is not None:
                self.centreline_cells[cell] = True
        self.lateral_edge = self.region & (np.abs(off) >= contract.lateral_limit_m - contract.cell_m)

    def _point_at(self, s):
        k = int(np.clip(np.searchsorted(self.s_values, s, side="right") - 1, 0, len(self.s_values) - 2))
        s0, s1 = self.s_values[k], self.s_values[k + 1]
        f = 0.0 if s1 - s0 < 1e-9 else (s - s0) / (s1 - s0)
        return self.vertices[k] + f * (self.vertices[k + 1] - self.vertices[k])

    def cell_of(self, xy):
        c = int(np.floor((xy[0] - self.origin[0]) / self.contract.cell_m))
        r = int(np.floor((xy[1] - self.origin[1]) / self.contract.cell_m))
        if 0 <= r < self.rows and 0 <= c < self.cols:
            return r, c
        return None

    def update(self, points_xy, is_target, *, elevated=None, z=None):
        """Plane-level samples count as observations; elevated ones as ELEVATED."""
        pts = np.asarray(points_xy, float)
        tgt = np.asarray(is_target, bool)
        elev = np.zeros(len(pts), bool) if elevated is None else np.asarray(elevated, bool)
        c = np.floor((pts[:, 0] - self.origin[0]) / self.contract.cell_m).astype(int)
        r = np.floor((pts[:, 1] - self.origin[1]) / self.contract.cell_m).astype(int)
        ok = (r >= 0) & (r < self.rows) & (c >= 0) & (c < self.cols)
        plane = ok & ~elev
        np.add.at(self.n_obs, (r[plane], c[plane]), 1)
        np.add.at(self.n_target, (r[plane], c[plane]), tgt[plane].astype(np.int32))
        up = ok & elev
        np.add.at(self.n_elev, (r[up], c[up]), 1)
        if z is not None:
            self.update_heights(pts, z)

    def update_below_plane(self, points_xy, is_target):
        """Samples below the water-plane band: observed, never target (SUCCESSOR-019)."""
        self.tracks_below_plane = True
        pts = np.asarray(points_xy, float).reshape(-1, 2)
        tgt = np.asarray(is_target, bool).reshape(-1)
        c = np.floor((pts[:, 0] - self.origin[0]) / self.contract.cell_m).astype(int)
        r = np.floor((pts[:, 1] - self.origin[1]) / self.contract.cell_m).astype(int)
        ok = (r >= 0) & (r < self.rows) & (c >= 0) & (c < self.cols)
        np.add.at(self.n_low, (r[ok], c[ok]), 1)
        np.add.at(self.n_low_target, (r[ok], c[ok]), tgt[ok].astype(np.int32))

    def update_heights(self, points_xy, z):
        """Per-cell maximum measured surface height (safety prediction only)."""
        pts = np.asarray(points_xy, float)
        zz = np.asarray(z, float)
        c = np.floor((pts[:, 0] - self.origin[0]) / self.contract.cell_m).astype(int)
        r = np.floor((pts[:, 1] - self.origin[1]) / self.contract.cell_m).astype(int)
        ok = (r >= 0) & (r < self.rows) & (c >= 0) & (c < self.cols) & np.isfinite(zz)
        np.maximum.at(self.z_max, (r[ok], c[ok]), zz[ok])

    # ------------------------------------------------------------------ states
    def observed(self):
        return self.n_obs > 0

    def elevated(self):
        """Seen only as elevated surface (never at the water plane)."""
        return (self.n_elev > 0) & (self.n_obs == 0)

    def below_plane(self):
        """Seen only below the water-plane band (SUCCESSOR-019)."""
        return (self.n_low > 0) & (self.n_obs == 0) & (self.n_elev == 0)

    def seen(self):
        if self.tracks_below_plane:
            return self.observed() | self.elevated() | self.below_plane()
        return self.observed() | self.elevated()

    def target(self):
        return self.observed() & (2 * self.n_target > self.n_obs)

    def task_component(self):
        labels, n = label_components(self.target())
        if n == 0:
            return np.zeros((self.rows, self.cols), bool)
        hit = np.unique(labels[self.centreline_cells & (labels > 0)])
        if hit.size == 0:
            ys, xs = np.nonzero(labels > 0)
            cy, cx = np.nonzero(self.centreline_cells)
            d = (ys[:, None] - cy[None, :]) ** 2 + (xs[:, None] - cx[None, :]) ** 2
            hit = np.array([labels[ys[np.argmin(d.min(axis=1))], xs[np.argmin(d.min(axis=1))]]])
        return np.isin(labels, hit)

    def frontier(self, task=None):
        task = self.task_component() if task is None else task
        unobserved_in_region = (~self.seen()) & self.region
        near_unobserved = np.zeros_like(task)
        padded = np.pad(unobserved_in_region, 1)
        for dr, dc in _NEIGHBOURS:
            near_unobserved |= padded[1 + dr:1 + dr + self.rows, 1 + dc:1 + dc + self.cols]
        return task & self.region & near_unobserved

    def state_grid(self):
        grid = np.full((self.rows, self.cols), UNOBSERVED, dtype=np.int8)
        grid[self.elevated()] = ELEVATED
        if self.tracks_below_plane:
            grid[self.below_plane()] = BELOW_PLANE
        grid[self.observed()] = OBSERVED_NON_TARGET
        grid[self.target()] = OBSERVED_TARGET
        task = self.task_component()
        grid[task & ~self.frontier(task)] = SURVEY_COMPLETED
        return grid

    def frontier_clusters(self, frontier=None):
        frontier = self.frontier() if frontier is None else frontier
        labels, n = label_components(frontier)
        clusters = []
        for k in range(1, n + 1):
            rr, cc = np.nonzero(labels == k)
            clusters.append((rr, cc))
        return clusters

    def certificate(self):
        task = self.task_component()
        frontier = self.frontier(task)
        clusters = self.frontier_clusters(frontier)
        significant = [c for c in clusters if len(c[0]) >= self.contract.min_frontier_cells]
        tolerated = sum(len(c[0]) for c in clusters if len(c[0]) < self.contract.min_frontier_cells)
        task_in_region = task & self.region
        centreline_unseen = int((self.centreline_cells & ~self.seen() & self.region).sum())
        grid = self.state_grid()
        unknown_extent = bool((task & self.lateral_edge).any())
        names = dict(STATE_NAMES)
        below_fields = {}
        if self.tracks_below_plane:
            wet_below = self.below_plane() & (2 * self.n_low_target > self.n_low) & self.region
            near_task = np.zeros_like(task)
            padded = np.pad(task, 1)
            for dr, dc in _NEIGHBOURS:
                near_task |= padded[1 + dr:1 + dr + self.rows, 1 + dc:1 + dc + self.cols]
            labels, n = label_components(wet_below)
            wet_groups = tolerated_wet = 0
            for k in range(1, n + 1):
                group = labels == k
                if not (group & near_task).any():
                    continue
                if int(group.sum()) >= self.contract.min_frontier_cells:
                    wet_groups += 1
                else:
                    tolerated_wet += int(group.sum())
            unknown_extent = unknown_extent or wet_groups > 0
            below_fields = dict(wet_below_plane_groups=wet_groups, tolerated_wet_below_plane_cells=tolerated_wet)
        else:
            names.pop(BELOW_PLANE)
        return dict(
            task_cells=int(task_in_region.sum()),
            task_area_m2=float(task_in_region.sum() * self.contract.cell_m ** 2),
            frontier_cells=int(frontier.sum()),
            frontier_clusters=len(significant),
            tolerated_frontier_cells=int(tolerated),
            unknown_extent=unknown_extent,
            centreline_unseen_cells=centreline_unseen,
            complete=len(significant) == 0 and centreline_unseen == 0 and bool(task_in_region.any()),
            state_counts={names[k]: int((grid[self.region] == k).sum()) for k in names},
            **below_fields,
        )

    def unobserved_neighbour_direction(self, rr, cc):
        """Mean unit direction from frontier cells to their unobserved in-region neighbours."""
        unobs = (~self.seen()) & self.region
        vec = np.zeros(2)
        for r, c in zip(rr, cc):
            for dr, dc in _NEIGHBOURS:
                r2, c2 = r + dr, c + dc
                if 0 <= r2 < self.rows and 0 <= c2 < self.cols and unobs[r2, c2]:
                    vec += np.array([dc, dr], float) / np.hypot(dc, dr)
        n = np.linalg.norm(vec)
        return vec / n if n > 1e-9 else None
