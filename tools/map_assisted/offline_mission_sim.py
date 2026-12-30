"""Synthetic camera and kinematic backend for survey_mission.run_016. The renderer holds the reference water footprint separately from the planner."""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import json
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import mission_context as pm  # noqa: E402
from semantic_uav_coverage.observations import (  # noqa: E402
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (  # noqa: E402
    PixelSampling,
    project_semantic_relevance,
)

WORLDS = {
    "ounasjoki": dict(
        descriptor=None,
        p_task=ROOT / "results/analysis/CORRIDOR-SCREEN-007/footprint_task_measure_01/P_TASK_3067.geojson",
        live=ROOT / "results/analysis/MAP-PROGRESSIVE/live_water_1789561313/result.json",
    ),
    "aurajoki": dict(
        descriptor=ROOT / "configs/development/transfer_aurajoki/world_013.json",
        p_task=ROOT / "results/analysis/TRANSFER-AURAJOKI/p_task_measure_01/P_TASK_3067.geojson",
        live=ROOT / "results/analysis/TRANSFER-AURAJOKI/live_water_1789564683/result.json",
    ),
    # DEVELOPMENT ONLY after the frozen GENERALIZATION-018 result (POST018_CAUSAL_DIAGNOSIS_019.md)
    "oulankajoki": dict(
        descriptor=ROOT / "configs/development/generalization_018/world_018.json",
        p_task=ROOT / "results/analysis/GENERALIZATION-018/world/p_task_measure_01/P_TASK_3067.geojson",
        live=ROOT / "results/analysis/SUCCESSOR-017/oulankajoki/frontier_only_20260916T195652_2120963_0/result.json",
    ),
    # Held-out test reach of GENERALIZATION-020 (spent: scored once, PASS). Registered 2026-10-13 for
    # evaluator-side scoring (W2) and offline development reruns; no longer held out for this engine.
    "lapuanjoki": dict(
        descriptor=ROOT / "configs/development/generalization_020/world.json",
        p_task=ROOT / "results/analysis/GENERALIZATION-020/world/pass2/p_task_measure_01/P_TASK_3067.geojson",
        live=ROOT / "results/analysis/SUCCESSOR-019/lapuanjoki/frontier_only_20260917T023529_2179490_0/result.json",
    ),
}
_DEFAULTS = (pm.PRIOR_PATH, pm.SCENE_CONFIG, pm.OUT_ROOT)


def select_world(name: str) -> dict:
    pm.PRIOR_PATH, pm.SCENE_CONFIG, pm.OUT_ROOT = _DEFAULTS
    world = WORLDS[name]
    if world["descriptor"] is not None:
        pm.apply_world(world["descriptor"])
    return world


def water_raster(p_task: Path, origin, res=0.5):
    raw = json.loads(p_task.read_text())
    geo = raw["geometry"]
    polys = geo["coordinates"] if geo["type"] == "MultiPolygon" else [geo["coordinates"]]
    rings = [(np.asarray(p[0], float)[:, :2] - origin, [np.asarray(h, float)[:, :2] - origin for h in p[1:]])
             for p in polys]
    allc = np.vstack([r for r, _ in rings])
    x0, y0 = allc.min(axis=0) - 1.0
    nx, ny = (np.ceil((allc.max(axis=0) + 1.0 - (x0, y0)) / res)).astype(int)
    canvas = Image.new("L", (int(nx), int(ny)), 0)
    draw = ImageDraw.Draw(canvas)
    for outer, holes in rings:
        draw.polygon([((x - x0) / res, (y - y0) / res) for x, y in outer], fill=1)
        for h in holes:
            draw.polygon([((x - x0) / res, (y - y0) / res) for x, y in h], fill=0)
    raster = np.asarray(canvas)

    def lookup(pts):
        ix = np.floor((pts[:, 0] - x0) / res).astype(int)
        iy = np.floor((pts[:, 1] - y0) / res).astype(int)
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        out = np.zeros(len(pts), bool)
        out[ok] = raster[iy[ok], ix[ok]] == 1
        return out

    return lookup


@dataclasses.dataclass
class Receipt:
    session_id: str
    camera_id: str
    rgb_time_ns: int


@dataclasses.dataclass
class Rgb:
    uav_id: str
    image: np.ndarray
    timestamp_s: float
    intrinsics: CameraIntrinsics
    extrinsics: CameraExtrinsics
    state: UAVState


@dataclasses.dataclass
class Item:
    rgb: Rgb
    receipt: Receipt
    depth_m: np.ndarray | None = None


def rot_z(psi):
    c, s_ = np.cos(psi), np.sin(psi)
    return np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])


class FakeBackend:
    """`yaw_fn(position_xyz) -> yaw rad` models a heading command; None = identity (as flown)."""

    def __init__(self, water, yaw_fn=None, elevation=None):
        self.yaw_fn = yaw_fn
        self.elevation = elevation
        self.captures = []
        self.moved = {}
        self.rotations = {}
        calib = json.loads(pm.CAMERA_PATH.read_text())
        self.intr = CameraIntrinsics(**calib["intrinsics"])
        self.extr = CameraExtrinsics(calib["rotation_body_from_camera"],
                                     calib["translation_body_from_camera_m"])
        self.water = water
        self.positions = {}
        self.clock_ns = 0
        self.commands = 0

    def command_targets(self, targets, increment_m=10.0, rotations=None):
        if set(targets) != set(pm.UAV_IDS):
            raise AssertionError(f"partial fleet command: {sorted(targets)}")
        self.commands += 1
        if rotations is not None:
            self.rotations.update({u: np.asarray(r, float) for u, r in rotations.items()})
        for u, t in targets.items():
            t = np.asarray(t, float).copy()
            if u in self.positions:
                self.moved[u] = self.moved.get(u, 0.0) + float(np.linalg.norm(t - self.positions[u]))
            self.positions[u] = t

    def measured_state(self):
        return {u: p.copy() for u, p in self.positions.items()}

    def _render_heightfield(self, state, rot, camera_z, step_m=0.5):
        """Geometrically consistent view of `elevation`: ray-march each 4x4 block
        to its first surface hit; planar depth and water mask at that hit."""
        intr = self.intr
        u = np.arange(0, intr.width_px, 4) + 1.5
        v = np.arange(0, intr.height_px, 4) + 1.5
        uu, vv = np.meshgrid(u, v)
        rays = np.stack([(uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones_like(uu)], -1).reshape(-1, 3)
        r_wc = rot @ np.asarray(self.extr.rotation_body_from_camera, float)
        cam = np.asarray(state.position_world_m, float) + rot @ np.asarray(self.extr.translation_body_from_camera_m, float)
        dirs = rays @ r_wc.T
        depth = np.full(len(dirs), np.nan)
        hit_xy = np.zeros((len(dirs), 2))
        remaining = np.ones(len(dirs), bool)
        for t in np.arange(step_m, camera_z + 60.0, step_m):
            pts = cam + t * dirs[remaining]
            h = np.asarray(self.elevation(pts[:, :2]), float)
            hit = pts[:, 2] <= h
            idx = np.flatnonzero(remaining)[hit]
            depth[idx] = t
            hit_xy[idx] = pts[hit, :2]
            remaining[idx] = False
            if not remaining.any():
                break
        ground = cam + np.nan_to_num(depth)[:, None] * dirs
        on_ground = np.asarray(self.elevation(hit_xy), float) <= 1e-9
        wet = self.water(hit_xy) & on_ground
        shape = uu.shape
        block = (wet.reshape(shape) * 255).astype(np.uint8)
        image = np.repeat(np.repeat(block, 4, 0), 4, 1)[..., None].repeat(3, axis=2)
        depth_img = np.repeat(np.repeat(depth.reshape(shape), 4, 0), 4, 1)
        del ground
        return image, depth_img

    def acquire(self, positions):
        self.clock_ns += 1_000_000
        batch = []
        for u, p in positions.items():
            if u in self.rotations:
                rot = self.rotations[u]
            elif self.yaw_fn is not None:
                rot = rot_z(self.yaw_fn(np.asarray(p, float)))
            else:
                rot = np.eye(3)
            state = UAVState(u, np.asarray(p, float), rot, timestamp_s=self.clock_ns / 1e9)
            self.captures.append((u, np.asarray(p, float).copy(), rot, self.moved.get(u, 0.0)))
            s = project_semantic_relevance(
                np.zeros((self.intr.height_px, self.intr.width_px)), self.intr, self.extr,
                state, 0.0, PixelSampling(stride_u=4, stride_v=4))
            small = np.zeros((self.intr.height_px // 4, self.intr.width_px // 4), np.uint8)
            uv = s.pixel_uv.astype(int) // 4
            small[uv[:, 1], uv[:, 0]] = 255 * self.water(s.world_points_m[:, :2])
            image = np.repeat(small.repeat(4, 0).repeat(4, 1)[..., None], 3, axis=2)
            # the fake world is the flat plane z = 0: planar depth is camera height
            camera_z = float(p[2]) + float((rot @ np.asarray(self.extr.translation_body_from_camera_m))[2])
            depth = np.full((self.intr.height_px, self.intr.width_px), camera_z)
            if self.elevation is not None:
                image, depth = self._render_heightfield(state, rot, camera_z)
            batch.append(Item(Rgb(u, image, self.clock_ns / 1e9, self.intr, self.extr, state),
                              Receipt("fake-session", "DownCamera", self.clock_ns), depth))
        return batch


class ReadBackProvider:
    name = "readback"
    target_rule = staticmethod(pm.water_rule)
    identity = dict(model="readback-oracle-perception")

    def evidence(self, rgb_path, identity, timestamp_s, uav_id, out_path):
        mask = (np.asarray(Image.open(rgb_path))[..., 0] > 127).astype(np.float32)
        np.save(out_path, mask)
        return mask

    def close(self):
        pass


def heading_aligned_yaw(prior):
    """Yaw putting the image width (body x) across the lane at the nearest chainage."""
    verts = np.asarray(prior.vertices_xy_m, float)
    svals = np.asarray(prior.s_values_m, float)

    def yaw(position):
        s, _ = pm.project_to_centreline(position[None, :2], verts, svals)
        t = prior.tangent_at_s(float(np.clip(s[0], 0.0, prior.length_m)))
        return float(np.arctan2(t[1], t[0]) + np.pi / 2)

    return yaw


def simulate_016(world_name: str, out_dir: Path, *, planner="frontier_only", contract=None,
                 resource_contract=None, extra_water=None, elevation=None, provider=None,
                 surface="none", water=None):
    """`surface`: "none" (no prior), "world" (the world's GIS prior surface,
    which describes the real world, not this flat fake), or a SafetySurface."""
    """The 016 loop against the fake renderer (flat world unless `elevation` is given)."""
    import survey_mission as s16
    world = select_world(world_name)
    ctx = pm.setup_mission(450.0)
    if resource_contract is not None:
        ctx = dataclasses.replace(ctx, contract=resource_contract)
    raw = json.loads(pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    # W4: `water` replaces the world's water callable (e.g. the calibrated label-noise wrapper);
    # None keeps the native raster exactly.
    water = water_raster(world["p_task"], np.asarray(sel["origin_epsg3067"], float)) if water is None else water
    if extra_water is not None:
        native = water
        water = lambda pts: native(pts) | extra_water(pts)  # noqa: E731
    backend = FakeBackend(water, elevation=elevation)
    out_dir.mkdir(parents=True, exist_ok=True)
    c = contract or s16.Contract016(planner=planner)
    if isinstance(surface, str):
        surface = None if surface == "none" else s16.SafetySurface.load(world_name)
    report = s16.run_016(ctx, backend, provider or ReadBackProvider(), out_dir,
                         deadline=time.monotonic() + 3000, contract=c, surface=surface)
    report.update(span_m=450.0, perception="water", firewall_clean=True, planner=c.planner)
    (out_dir / "result.json").write_text(json.dumps(report, indent=1, default=str))
    return report
