from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

from semantic_uav_coverage.corridor_allocation import (  # noqa: E402
    ResourceContract,
    best_feasible_plan,
    default_station_set,
)
from semantic_uav_coverage.corridor_prior import (  # noqa: E402
    corridor_prior_from_dict,
    reexpress_prior_to_origin,
    truncate_prior,
)
from semantic_uav_coverage.corridor_resolve import (  # noqa: E402
    UAVProgress,
    resolve_remaining_workload,
)
from semantic_uav_coverage.corridor_routes import build_fleet_routes  # noqa: E402
from semantic_uav_coverage.corridor_semantic_evidence import bin_evidence  # noqa: E402
from semantic_uav_coverage.corridor_semantic_workload import (  # noqa: E402
    COMPLETED,
    OBSERVED,
    BinSamples,
    bin_workload,
    effective_lane_vector,
    workload_provenance,
)
from semantic_uav_coverage.corridor_workload import (  # noqa: E402
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
)
from semantic_uav_coverage.mapping import SharedSemanticMap2D, WorldGridSpec  # noqa: E402
from semantic_uav_coverage.observations import (  # noqa: E402
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (  # noqa: E402
    PixelSampling,
    aggregate_projected_samples,
    project_semantic_relevance,
)

PRIOR_PATH = ROOT / "configs/development/corridor_survey/corridor_prior_010.json"
CAMERA_PATH = ROOT / "configs/development/camera/camera_native_005.json"
SCENE_CONFIG = "configs/development/camera/candidate_3_007.json"
CORRIDOR = ROOT / "results/analysis/CORRIDOR-SCREEN-007"
M1_ROWS = ROOT / "results/analysis/MAP-M1-BANK-CONTEXT-STUDY/m1_rows.csv"
OUT_ROOT = ROOT / "results/analysis/MAP-PROGRESSIVE"
UAV_IDS = ("quadrotor0", "quadrotor1", "quadrotor2")
SEMANTIC_QUERY = "river"

SENSING_GRID_RESOLUTION_M = 5.0
PIXEL_STRIDE = 12
MAX_LIFETIME_SECONDS = 3600
POSE_TOLERANCE_M = 1.0
VISITED_TOLERANCE_M = 2.0
SPAWN_OFFSETS_M = (-5.0, 0.0, 5.0)
# Optional replan-admission policy (offline counterfactual screening only).
# None keeps the frozen trigger: every measured demand change re-plans.
REPLAN_ADMISSION = None
# Completion certificate: "lateral" (frozen) or "strip2d" (chainage x lateral).
COMPLETION_MODE = "lateral"
# Re-solve the remaining demand when routes run out with bins incomplete
# (0 = frozen behaviour: stop with ROUTES_EXHAUSTED).
RESOLVE_ON_EXHAUSTION = 0
# Skip a waypoint whose predicted footprint adds less than this share of
# unobserved map cells (None = frozen behaviour: fly every waypoint).
TRIM_NEW_FRACTION = None
# Yaw the executor will hold at a position, for footprint prediction
# (None = identity, as flown).
YAW_PREDICTOR = None


def apply_world(descriptor_path):
    """Point the mission at another world (prior, scene config, output root).

    Without a descriptor, the module constants above (the Ounasjoki
    development world) are used unchanged.
    """
    global PRIOR_PATH, SCENE_CONFIG, OUT_ROOT
    world = json.loads(Path(descriptor_path).read_text())
    PRIOR_PATH = ROOT / world["prior"]
    SCENE_CONFIG = world["scene_config"]
    OUT_ROOT = ROOT / world["out_root"]
    return world


# --------------------------------------------------------------------------
# perception -- the ONLY place a model's semantics enter
# --------------------------------------------------------------------------
def water_rule(evidence):
    return evidence > 0.5


PERCEPTION = {
    "water": dict(script="tools/water_segformer_worker.py", rule=water_rule),
}


class WorkerProvider:
    """Isolated perception worker speaking the shared JSON-line protocol."""

    def __init__(self, kind, worker_argv, env, log_path):
        spec = PERCEPTION[kind]
        self.name = kind
        self.target_rule = spec["rule"]
        self.identity = None
        self._log = open(log_path, "w")
        self._proc = subprocess.Popen(
            list(worker_argv) + [str(ROOT / spec["script"])],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._log,
            text=True, env=env,
        )

    def evidence(self, rgb_path, identity, timestamp_s, uav_id, out_path):
        request = dict(
            rgb_path=str(rgb_path), output_path=str(out_path), query=SEMANTIC_QUERY,
            uav_id=uav_id, timestamp_s=timestamp_s, capture_identity=identity,
        )
        self._proc.stdin.write(json.dumps(request) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            raise RuntimeError(f"{self.name} worker exited; see {self._log.name}")
        response = json.loads(line)
        if response["capture_identity"] != identity:
            raise RuntimeError("perception response identity mismatch")
        if self.identity is None:
            self.identity = {
                k: v for k, v in response.items()
                if k not in ("capture_identity", "inference_seconds", "water_fraction")
            }
        return np.load(out_path)

    def close(self):
        try:
            self._proc.stdin.close()
            self._proc.wait(timeout=10)
        except Exception:  # noqa: BLE001 -- best-effort shutdown
            self._proc.terminate()
        self._log.close()


# --------------------------------------------------------------------------
# geometry and state
# --------------------------------------------------------------------------
def build_grid(prior, span_m, resolution_m):
    samples = []
    for s in np.linspace(0.0, span_m, 16):
        samples.append(prior.boundary_at_s(float(s), "left"))
        samples.append(prior.boundary_at_s(float(s), "right"))
    samples = np.asarray(samples)
    margin = 120.0  # the prior understates width; the grid must hold the truth
    lo = np.floor((samples.min(axis=0) - margin) / resolution_m) * resolution_m
    hi = np.ceil((samples.max(axis=0) + margin) / resolution_m) * resolution_m
    return WorldGridSpec(
        x_min_m=float(lo[0]), x_max_m=float(hi[0]),
        y_min_m=float(lo[1]), y_max_m=float(hi[1]),
        resolution_m=resolution_m, ground_plane_z_m=0.0,
    )


def project_to_centreline(points_xy, vertices_xy, s_values):
    a = vertices_xy[:-1]
    b = vertices_xy[1:]
    ab = b - a
    denom = np.maximum((ab * ab).sum(1), 1e-12)
    delta = points_xy[:, None, :] - a[None, :, :]
    t = np.clip((delta * ab[None, :, :]).sum(2) / denom[None, :], 0.0, 1.0)
    proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
    dist = np.linalg.norm(points_xy[:, None, :] - proj, axis=2)
    k = np.argmin(dist, axis=1)
    rows = np.arange(len(points_xy))
    s = s_values[k] + t[rows, k] * (s_values[k + 1] - s_values[k])
    tangent = ab[k] / np.sqrt(denom[k])[:, None]
    normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)
    offset = ((points_xy - proj[rows, k]) * normal).sum(1)
    return s, offset


class EvidenceAccumulator:
    """Pooled per-bin lateral evidence, persisting across sensing cycles."""

    def __init__(self):
        self._offset = {}
        self._evidence = {}
        self._along = {}

    def add(self, bin_index, offsets, evidence, along_track=None):
        self._offset.setdefault(bin_index, []).append(np.asarray(offsets, float))
        self._evidence.setdefault(bin_index, []).append(np.asarray(evidence, float))
        if along_track is not None:
            self._along.setdefault(bin_index, []).append(np.asarray(along_track, float))

    def samples(self):
        return {
            b: BinSamples(
                np.concatenate(self._offset[b]), np.concatenate(self._evidence[b]),
                np.concatenate(self._along[b])
                if len(self._along.get(b, ())) == len(self._offset[b]) else None)
            for b in self._offset
        }

    def n_bins(self):
        return len(self._offset)


@dataclasses.dataclass
class MissionContext:
    full_prior: object
    prior: object
    geometry: object
    contract: object
    edges: np.ndarray
    prior_lanes: np.ndarray
    stations: tuple
    span_m: float


def setup_mission(span_m):
    raw = json.loads(PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    full_prior = reexpress_prior_to_origin(
        corridor_prior_from_dict(raw), tuple(sel["origin_epsg3067"])
    )
    prior = truncate_prior(full_prior, span_m)
    geometry = CoverageGeometry.from_footprint(
        CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5
    )
    contract = ResourceContract()
    edges, prior_lanes = bin_lane_counts(prior, contract.delta_s_bin_m, geometry)
    # Stations must lie inside the planned span; truncate_prior relocates
    # recovery to the new endpoint, so that endpoint is a station too.
    stations = tuple(sorted(
        {0.0, float(prior.length_m)}
        | {float(s) for s in default_station_set(full_prior, contract)
           if s <= prior.length_m + 1e-6}
    ))
    return MissionContext(full_prior, prior, geometry, contract, edges,
                          np.asarray(prior_lanes, dtype=int), stations, span_m)


def sense_cycle(provider, batch, shared_map, accumulator, ctx, out_dir, cycle):
    """One real sense / perceive / project / accumulate pass over the fleet."""
    sampling = PixelSampling(stride_u=PIXEL_STRIDE, stride_v=PIXEL_STRIDE)
    verts = np.asarray(ctx.prior.vertices_xy_m, dtype=float)
    svals = np.asarray(ctx.prior.s_values_m, dtype=float)
    observed_cells, frames = 0, []
    for item in batch:
        uav = item.rgb.uav_id
        stem = f"cycle{cycle:03d}_{uav}"
        rgb_path = out_dir / f"{stem}_rgb.png"
        evidence_path = out_dir / f"{stem}_evidence.npy"
        Image.fromarray(item.rgb.image).save(rgb_path)
        receipt = dataclasses.asdict(item.receipt)
        identity = (
            f"{receipt['session_id']}:{uav}:{receipt['camera_id']}:{receipt['rgb_time_ns']}"
        )
        evidence = provider.evidence(rgb_path, identity, item.rgb.timestamp_s, uav,
                                     evidence_path)
        samples = project_semantic_relevance(
            evidence, item.rgb.intrinsics, item.rgb.extrinsics, item.rgb.state,
            0.0, sampling,
        )
        if len(samples.relevance_values) == 0:
            continue
        observation = aggregate_projected_samples(
            samples, shared_map.grid, uav, SEMANTIC_QUERY, timestamp_s=item.rgb.timestamp_s,
        )
        shared_map.update(observation)
        observed_cells += observation.observed_cell_count
        pts = samples.world_points_m[:, :2]
        s_proj, offset = project_to_centreline(pts, verts, svals)
        b_idx = np.clip(
            np.searchsorted(ctx.edges, s_proj, side="right") - 1, 0, len(ctx.edges) - 2
        )
        is_target = np.asarray(provider.target_rule(samples.relevance_values), bool)
        for b in np.unique(b_idx):
            m = b_idx == b
            if m.sum() >= 5:
                accumulator.add(int(b), offset[m], samples.relevance_values[m], s_proj[m])
        frames.append(dict(uav=uav, rgb=rgb_path.name, evidence=evidence_path.name,
                           target_fraction=round(float(is_target.mean()), 4)))
    return observed_cells, frames


def completed_fraction_by_bin(shared_map, prior, edges):
    """Semantics-free coverage of the prior envelope, for unmeasured bins."""
    return {e.bin_index: float(e.admitted_survey_fraction)
            for e in bin_evidence(shared_map, prior, edges)}


def _signature(routes):
    return {u: (round(float(r.route_cost.s_start_m), 1),
                round(float(r.route_cost.s_end_m), 1), int(r.route_cost.n_lanes))
            for u, r in routes.items()}


# --------------------------------------------------------------------------
# the mission loop (backend and provider injected, so it is testable)
# --------------------------------------------------------------------------
