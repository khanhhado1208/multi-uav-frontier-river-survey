#!/usr/bin/env python3
"""SUCCESSOR-016: planner-independent observation, safety and completion contracts.

Uses the retained geometry helpers in mission_geometry.py. The attitude,
capture cadence, spatial task map and residual viewpoint helpers are
reused. What 016 adds or changes (docs/research/survey/
VIEWPOINT_OBSERVATION_CONTRACT_016.md and SAFETY_CONTRACT_016.md):

* Planner is a switch. `lanes_first` flies the prior lanes, then residual
  viewpoints. `frontier_only` flies residual viewpoints from the start.
  Completion, observation validity, safety and resource checks are the same
  code for both.
* Capture validity. A capture updates the task map only if its measured
  position is within 1 m of the command, its measured attitude within 0.5 deg,
  its height within the declared band, and its measured clearance at least
  2 m. Other captures are logged as INVALID and change nothing.
* Depth-consistent projection. Each sampled pixel is back-projected with its
  measured planar depth. A point within +-1.5 m of the water plane is a
  plane-level observation of the cell it lands in (TARGET or NON_TARGET by the
  frozen rule). A higher point is ELEVATED at its true position: observed,
  never target, and a boundary rather than a frontier. This replaces the
  flat-plane assumption, which moves elevated surfaces by height x tan(angle)
  (up to about 1.8 x height at this camera's image edge).
* Predicted safety before every move. An onboard surface-height map (maximum
  measured point height per 2 m cell) predicts clearance at each commanded
  target. The step is shortened while the target's neighbourhood is unknown,
  and rejected if the predicted clearance is below 2 m + 1 m margin. Measured
  clearance is then checked on arrival; a violation is an EXECUTION_FAILURE.
* Prospective resources. Before every move, for every UAV:
  used + step + return-from-target <= budget - reserve. Otherwise the UAV holds
  and returns.
"""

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

import joint_safety_w1 as js  # noqa: E402
import mission_context as pm  # noqa: E402
import sweep_planner_w3 as sw  # noqa: E402
import mission_geometry as s15  # noqa: E402
from semantic_uav_coverage.corridor_allocation import best_feasible_plan  # noqa: E402
from semantic_uav_coverage.corridor_resolve import (  # noqa: E402
    UAVProgress,
    resolve_remaining_workload,
)
from semantic_uav_coverage.corridor_routes import build_fleet_routes  # noqa: E402
from semantic_uav_coverage.corridor_semantic_workload import (  # noqa: E402
    OBSERVED,
    bin_workload,
    effective_lane_vector,
    workload_provenance,
)
from semantic_uav_coverage.spatial_task_map import (  # noqa: E402
    SpatialTaskMap,
    TaskContract,
    label_components,
)

VERSION = "SUCCESSOR-016"
OUT_ROOTS = {"SUCCESSOR-016": ROOT / "results/analysis/SUCCESSOR-016",
             "SUCCESSOR-017": ROOT / "results/analysis/SUCCESSOR-017",
             "SUCCESSOR-019": ROOT / "results/analysis/SUCCESSOR-019",
             "SUCCESSOR-W6": ROOT / "results/analysis/SUCCESSOR-W6",
             "SUCCESSOR-W1": ROOT / "results/analysis/SUCCESSOR-W1",
             "SUCCESSOR-W1-LIVE": ROOT / "results/analysis/SUCCESSOR-W1-LIVE",
             "SUCCESSOR-W3": ROOT / "results/analysis/SUCCESSOR-W3",
             "SUCCESSOR-C0": ROOT / "results/analysis/SUCCESSOR-C0"}
OUT_ROOT = OUT_ROOTS[VERSION]
UAV_IDS = pm.UAV_IDS
PLANNERS = ("lanes_first", "frontier_only")
# W3 known-map sweep arms (KNOWN_MAP_BASELINES_PROTOCOL_W3.md); kept apart from the frozen planner tuple
SWEEP_PLANNERS = ("centreline_sweep", "centreline_sweep_3") + sw.REPAIR_PLANNERS
TERMINAL_STATES = s15.TERMINAL_STATES


@dataclasses.dataclass(frozen=True)
class Contract016:
    """Every threshold of the 016 observation, safety and task contracts."""
    planner: str = "frontier_only"
    # observation (VIEWPOINT_OBSERVATION_CONTRACT_016)
    pixel_stride: int = 12
    plane_band_m: float = 1.5
    pose_tolerance_m: float = 1.0
    attitude_tolerance_deg: float = 0.5
    height_band_m: tuple = (23.0, 27.0)
    # task (unchanged from 015)
    lateral_limit_m: float = 300.0
    cell_m: float = 2.0
    min_frontier_cells: int = 3
    # safety (SAFETY_CONTRACT_016)
    height_stride: int = 2
    min_clearance_m: float = 2.0
    prediction_margin_m: float = 1.0
    safety_radius_m: float = 3.0
    min_known_cells: int = 3
    min_step_m: float = 5.0
    # residual tasking (unchanged from 015)
    viewpoint_margin_m: float = 10.0
    viewpoint_separation_m: float = 30.0
    max_viewpoint_attempts: int = 2
    max_steps: int = 400
    # SUCCESSOR-017 repairs (None / 0 keeps the 016 behaviour)
    version: str = "SUCCESSOR-016"
    viewpoint_offsets_m: tuple | None = None          # outward offsets tried in order
    rotated_offsets_m: tuple | None = None            # offsets with the footprint turned 90 deg
    path_check_step_m: float = 0.0                    # predicted clearance along each step
    # SUCCESSOR-019 repair (False keeps the 017 behaviour)
    record_below_plane: bool = False                  # below-band returns observe their cell
    # instrumentation only (no effect on decisions): depth per admitted frame, per-step frontier clusters
    record_diagnostics: bool = False
    # W1 joint safety (SEPARATION_SUCCESSOR_PROTOCOL_W1.md); defaults keep the 016-019 behaviour exactly
    spawn_offsets_m: tuple | None = None              # None -> pm.SPAWN_OFFSETS_M
    joint_separation_m: float = 0.0                   # > 0: buffered-Voronoi filter on every joint command
    recovery_slots: bool = False                      # distinct recovery points per UAV at the station
    deadlock_yield_steps: int = 0                     # > 0: fixed-priority yield after this many blocked steps
    hold_release_steps: int = 0                       # > 0: a filter-held UAV releases its viewpoint after this
    # W4 perturbation campaign (PERTURBATION_CAMPAIGN_PROTOCOL_W4.md): launch chainage along the centreline
    spawn_chainage_m: float = 0.0                     # 0.0 keeps the 016-019 launch at s = 0
    # W1 amendment A3 (LIVE_RUN_PREFLIGHT_PLAN_2026-10-14.md, item A4): a live simulator reads poses back
    # in single precision, so a UAV left exactly on the 10 m buffer can read 9.999999 m and the filter
    # would refuse the start. With a tolerance > 0 the filter starts from the last COMMANDED poses when
    # every readback is within the tolerance of its command; a larger error ends the run with a status.
    joint_readback_tolerance_m: float = 0.0           # 0.0 = start the filter from measured poses (offline)
    # C4 (UTILITY_ASSIGNMENT_PROTOCOL_C4.md): published assignment baseline, Burgard et al. (T-RO 2005).
    assignment: str = "nearest_pair"                  # "nearest_pair" (016-W1) or "utility"
    utility_beta: float = 1.0                         # weight of the normalised route cost against utility
    utility_range_m: float = 50.0                     # R in P(d) = max(0, 1 - d / R)
    # F5 (SAFETY_COMPOSITION_PROTOCOL_F5.md): re-check terrain/canopy clearance of every target the joint
    # filter or the yield rule moved; an unsafe moved target becomes a hold (always inside the own cell).
    joint_clearance_check: bool = False
    # F8 (STRANDED_UAV_DIAGNOSIS_F8.md): a failed step blacklists its goal only when the goal itself is
    # unsafe; a UAV whose own moves keep failing is withdrawn from residual assignment after 3 steps.
    stranded_rule: bool = False
    # F9 (LAUNCH_GUARD_PROTOCOL_F9.md): move a UAV whose launch pose is below the clearance margin toward
    # the centreline (1 m steps, <= 15 m) before the first step; the move is flown and counted.
    launch_guard: bool = False
    # F10 (CONSERVATIVE_PROBES_PROTOCOL_F10.md): probes every 1 m with window r + 0.5 m (provable path
    # cover), two-sided launch search up to launch_search_m with "not launched" withdrawal, and a
    # clearance-checked direct recovery fallback.
    conservative_probes: bool = False
    launch_search_m: float = 15.0
    launch_two_sided: bool = False
    # F11 (SAFETY_CLOSURE_PROTOCOL_F11.md); defaults keep W1G exactly
    launch_relocation: bool = False      # select launch sites before spawn; no flown guard move; parked UAVs
    router_leg_probes: bool = False      # recovery: checked router + every moving UAV probed from its start
    recovery_replans: int = 0            # > 0: replans per UAV after a clearance hold during recovery
    hold_at_goal_is_arrival: bool = False  # a zero-distance hold on a viewpoint counts as an arrival attempt
    safety_trace: bool = False           # instrumentation only (no decision effect)
    # TE (TRACKING_ERROR_MARGIN_PROTOCOL_TE.md): bounded position-tracking error e of the real vehicle around its
    # commanded path. Every separation requirement becomes joint_separation_m + 2 e (buffered_voronoi_execution:
    # two vehicles each within e of nominal paths that stay >= s + 2e apart are >= s apart). 0 keeps W1G exactly.
    tracking_error_m: float = 0.0


def contract_017(planner="frontier_only"):
    """016 contracts plus safety-aware viewpoint candidates and path checks."""
    return Contract016(planner=planner, version="SUCCESSOR-017",
                       viewpoint_offsets_m=(34.4, 24.0, 14.0, 4.0, -10.0, -20.0, -30.0),
                       rotated_offsets_m=(15.0, 5.0),
                       path_check_step_m=2.0)


def contract_019(planner="frontier_only"):
    """017 plus below-plane returns recorded as observations (POST018_CAUSAL_DIAGNOSIS_019.md)."""
    return dataclasses.replace(contract_017(planner), version="SUCCESSOR-019", record_below_plane=True,
                               record_diagnostics=True)


def contract_w6(planner="frontier_only"):
    """019 with the sampling lattice tightened from 12 px to 8 px (SAMPLING_LATTICE_PROTOCOL_W6.md).

    At 25.03 m the 12-px lattice has a 1.65 m ground pitch; measured along a cell axis the yawed
    lattice pitch is 1.65 / cos(yaw), above the 2 m cell between about 34 and 56 degrees, so
    footprint-interior cells can go unsampled (2.4-4.2 % at 30-60 degrees). An 8-px lattice has a
    1.10 m pitch (1.56 m diagonal), below 2 m at every yaw across the 23-27 m height band.
    Nothing else differs from 019.
    """
    return dataclasses.replace(contract_019(planner), version="SUCCESSOR-W6", pixel_stride=8)


def contract_w1(planner="frontier_only"):
    """019 plus the W1 joint-safety package: 15 m launch spacing, 10 m buffered-Voronoi separation on
    every joint command, distinct recovery slots, fixed-priority deadlock yield after 3 blocked steps,
    viewpoint release after 3 filter holds (SEPARATION_SUCCESSOR_PROTOCOL_W1.md). Lattice as 019."""
    return dataclasses.replace(contract_019(planner), version="SUCCESSOR-W1",
                               spawn_offsets_m=(-15.0, 0.0, 15.0), joint_separation_m=10.0,
                               recovery_slots=True, deadlock_yield_steps=3, hold_release_steps=3)


def contract_w3(planner):
    """W1 package with a known-map planner: lanes_first (arm L), centreline_sweep (S1) or
    centreline_sweep_3 (S3); KNOWN_MAP_BASELINES_PROTOCOL_W3.md."""
    return dataclasses.replace(contract_w1("frontier_only"), planner=planner, version="SUCCESSOR-W3")


def contract_c0(planner):
    """W1 package with a sweep-then-repair planner (SWEEP_THEN_REPAIR_PROTOCOL_C0.md)."""
    return dataclasses.replace(contract_w1("frontier_only"), planner=planner, version="SUCCESSOR-C0")


def contract_w1_live(planner="frontier_only"):
    """W1 for a live simulator: identical decisions, filter started from commanded poses within 1 cm."""
    return dataclasses.replace(contract_w1(planner), version="SUCCESSOR-W1-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1s(planner="frontier_only"):
    """W1 with clearance composed with separation (SAFETY_COMPOSITION_PROTOCOL_F5.md)."""
    return dataclasses.replace(contract_w1(planner), version="SUCCESSOR-W1S", joint_clearance_check=True)


def contract_w1s_live(planner="frontier_only"):
    """W1S for a live simulator (filter starts from commanded poses within 1 cm, as W1L)."""
    return dataclasses.replace(contract_w1s(planner), version="SUCCESSOR-W1S-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1sr(planner="frontier_only"):
    """W1S with the stranded-UAV rule (STRANDED_UAV_DIAGNOSIS_F8.md)."""
    return dataclasses.replace(contract_w1s(planner), version="SUCCESSOR-W1SR", stranded_rule=True)


def contract_w1sr_live(planner="frontier_only"):
    """W1SR for a live simulator (filter starts from commanded poses within 1 cm)."""
    return dataclasses.replace(contract_w1sr(planner), version="SUCCESSOR-W1SR-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1f(planner="frontier_only"):
    """Candidate final configuration: W1 + clearance composition (F5) + stranded rule (F8) + launch guard
    (F9). LAUNCH_GUARD_PROTOCOL_F9.md."""
    return dataclasses.replace(contract_w1sr(planner), version="SUCCESSOR-W1F", launch_guard=True)


def contract_w1f_live(planner="frontier_only"):
    """W1F for a live simulator (filter starts from commanded poses within 1 cm)."""
    return dataclasses.replace(contract_w1f(planner), version="SUCCESSOR-W1F-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1g(planner="frontier_only"):
    """W1F + provable path probes, two-sided 30 m launch search with not-launched withdrawal, and a checked
    recovery fallback (CONSERVATIVE_PROBES_PROTOCOL_F10.md)."""
    return dataclasses.replace(contract_w1f(planner), version="SUCCESSOR-W1G", conservative_probes=True,
                               launch_search_m=30.0, launch_two_sided=True)


def contract_w1g_tracking(error_m, planner="frontier_only"):
    """W1G with a declared tracking-error bound e: separation requirements inflated to 10 + 2e m
    (TRACKING_ERROR_MARGIN_PROTOCOL_TE.md). Decisions otherwise identical to W1G."""
    return dataclasses.replace(contract_w1g(planner), version=f"SUCCESSOR-W1G-TE{error_m:g}",
                               tracking_error_m=float(error_m))


def contract_w1g_live(planner="frontier_only"):
    """W1G for a live simulator (filter starts from commanded poses within 1 cm)."""
    return dataclasses.replace(contract_w1g(planner), version="SUCCESSOR-W1G-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1h(planner="frontier_only"):
    """Safety closure (SAFETY_CLOSURE_PROTOCOL_F11.md): W1G + launch relocation, checked recovery legs,
    hold-at-goal arrival and the safety trace."""
    return dataclasses.replace(contract_w1g(planner), version="SUCCESSOR-W1H", launch_relocation=True,
                               router_leg_probes=True, recovery_replans=3, hold_at_goal_is_arrival=True,
                               safety_trace=True)


def contract_w1h_live(planner="frontier_only"):
    """W1H for a live simulator (filter starts from commanded poses within 1 cm)."""
    return dataclasses.replace(contract_w1h(planner), version="SUCCESSOR-W1H-LIVE",
                               joint_readback_tolerance_m=0.01)


def contract_w1_utility(planner="frontier_only"):
    """W1 with the utility-based assignment of Burgard et al. 2005 (UTILITY_ASSIGNMENT_PROTOCOL_C4.md)."""
    return dataclasses.replace(contract_w1(planner), version="SUCCESSOR-C4", assignment="utility",
                               utility_beta=1.0, utility_range_m=50.0)


def utility_assignment(pairs, positions_xy, separation_m, beta, range_m):
    """Burgard et al. (2005) coordinated assignment over one round's candidate pairs.

    pairs: [(route_m, uav, k, feasible)]; positions_xy: {k: viewpoint xy (m)}. Utilities start at 1;
    the pair maximising U_k - beta * route / route_max is taken, then every U_k is reduced by
    P(d) = max(0, 1 - d / range_m) with d its distance to the chosen viewpoint. Viewpoints closer than
    separation_m to a chosen one are excluded, as in the nearest-pair rule. Returns ([(uav, k)], infeasible).
    """
    feasible = [p for p in pairs if p[3]]
    infeasible = len(feasible) < len(pairs)
    route_max = max((p[0] for p in feasible), default=1.0) or 1.0
    utility = {k: 1.0 for _, _, k, _ in pairs}
    taken, chosen, out = set(), [], []
    while True:
        best = None
        for go, u, k, _ in feasible:
            if u in taken or any(np.linalg.norm(positions_xy[k] - positions_xy[j]) < separation_m for j in chosen):
                continue
            key = (-(utility[k] - beta * go / route_max), go, u)
            if best is None or key < best[0]:
                best = (key, u, k)
        if best is None:
            return out, infeasible
        _, u, k = best
        taken.add(u)
        chosen.append(k)
        out.append((u, k))
        for j in utility:
            utility[j] -= max(0.0, 1.0 - float(np.linalg.norm(positions_xy[j] - positions_xy[k])) / range_m)


CONTRACTS = {"016": lambda planner: Contract016(planner=planner), "017": contract_017, "019": contract_019,
             "W6": contract_w6, "W1": contract_w1, "W1L": contract_w1_live,
             "W3L": lambda planner: contract_w3("lanes_first"),
             "W3S1": lambda planner: contract_w3("centreline_sweep"),
             "W3S3": lambda planner: contract_w3("centreline_sweep_3"),
             "C0S1R": lambda planner: contract_c0("centreline_sweep_repair"),
             "C0S3R": lambda planner: contract_c0("centreline_sweep_3_repair"),
             "W1U": contract_w1_utility, "W1S": contract_w1s, "W1SL": contract_w1s_live,
             "W1SR": contract_w1sr, "W1SRL": contract_w1sr_live, "W1F": contract_w1f, "W1FL": contract_w1f_live,
             "W1G": contract_w1g, "W1GL": contract_w1g_live, "W1H": contract_w1h, "W1HL": contract_w1h_live,
             "W1GT1": lambda planner: contract_w1g_tracking(1.0, planner),
             "W1GT2": lambda planner: contract_w1g_tracking(2.0, planner),
             "W1HU": lambda planner: dataclasses.replace(contract_w1h(planner), version="SUCCESSOR-W1HU",
                                                         assignment="utility", utility_beta=1.0, utility_range_m=50.0)}
# The W3/C0 planners on the clearance-composed package W1S (PAIRED_BASELINES_PROTOCOL_P1.md, amendment P1-A1).
for _key, _planner in (("W3LS", "lanes_first"), ("W3S1S", "centreline_sweep"), ("W3S3S", "centreline_sweep_3"),
                       ("C0S1RS", "centreline_sweep_repair"), ("C0S3RS", "centreline_sweep_3_repair")):
    CONTRACTS[_key] = (lambda planner, _p=_planner, _k=_key: dataclasses.replace(
        contract_w1s("frontier_only"), planner=_p, version=f"SUCCESSOR-{_k}"))
# The same planners on the frozen package W1G (CONFIGURATION_FREEZE_W1G.md; re-run campaign, P1-A2).
for _key, _planner in (("W3LG", "lanes_first"), ("W3S1G", "centreline_sweep"), ("W3S3G", "centreline_sweep_3"),
                       ("C0S1RG", "centreline_sweep_repair"), ("C0S3RG", "centreline_sweep_3_repair")):
    CONTRACTS[_key] = (lambda planner, _p=_planner, _k=_key: dataclasses.replace(
        contract_w1g("frontier_only"), planner=_p, version=f"SUCCESSOR-{_k}"))
# The same planners on the frozen-candidate package W1H (re-run campaign, P1-A2).
for _key, _planner in (("W3LH", "lanes_first"), ("W3S1H", "centreline_sweep"), ("W3S3H", "centreline_sweep_3"),
                       ("C0S1RH", "centreline_sweep_repair"), ("C0S3RH", "centreline_sweep_3_repair")):
    CONTRACTS[_key] = (lambda planner, _p=_planner, _k=_key: dataclasses.replace(
        contract_w1h("frontier_only"), planner=_p, version=f"SUCCESSOR-{_k}"))


# --------------------------------------------------------------------------
# observation: depth-consistent projection and capture validity
# --------------------------------------------------------------------------
def project_with_depth(evidence, depth, intr, extr, state, stride):
    """Back-project sampled pixels with measured planar depth (projection.py convention)."""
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
    cam = np.asarray(state.position_world_m, float) + r_wb @ np.asarray(extr.translation_body_from_camera_m, float)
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
    if s15.angle_between_deg(s15.rot_z(commanded_yaw), np.asarray(state.rotation_world_from_body, float)) \
            > c.attitude_tolerance_deg:
        reasons.append("attitude")
    if not (c.height_band_m[0] <= pos[2] <= c.height_band_m[1]):
        reasons.append("height")
    if clearance is None or clearance < c.min_clearance_m:
        reasons.append("clearance")
    return reasons


# --------------------------------------------------------------------------
# safety: predicted clearance from the prior surface (+ measured heights)
# --------------------------------------------------------------------------
SURFACE_ROOT = ROOT / "configs/development/safety_surface"


class SafetySurface:
    """Prior maximum surface height above the water plane (4 m grid, HADO frame).

    A nadir camera cannot see obstacle tops at flight height ahead of it, so
    predicted clearance must come from a surface known in advance
    (SAFETY_CONTRACT_016). Built by tools/map_assisted/safety_surface_016.py.
    """

    def __init__(self, surface, origin_xy, cell_m, source="synthetic"):
        self.surface = np.asarray(surface, float)
        self.origin = np.asarray(origin_xy, float)
        self.cell_m = float(cell_m)
        self.source = source

    @classmethod
    def load(cls, world_name):
        path = SURFACE_ROOT / f"{world_name}_surface_4m.npz"
        data = np.load(path)
        return cls(data["surface"], data["origin_hado"], float(data["cell_m"]), source=str(path.relative_to(ROOT)))

    def max_within(self, xy, radius):
        c0 = int(np.floor((xy[0] - radius - self.origin[0]) / self.cell_m))
        c1 = int(np.floor((xy[0] + radius - self.origin[0]) / self.cell_m))
        r0 = int(np.floor((xy[1] - radius - self.origin[1]) / self.cell_m))
        r1 = int(np.floor((xy[1] + radius - self.origin[1]) / self.cell_m))
        rows, cols = self.surface.shape
        if r0 < 0 or c0 < 0 or r1 >= rows or c1 >= cols:
            return None
        return float(self.surface[r0:r1 + 1, c0:c1 + 1].max())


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
        window = task_map.z_max[max(0, row - r):row + r + 1, max(0, col - r):col + r + 1]
        known = window[np.isfinite(window)]
        if known.size:
            heights.append(float(known.max()))
    if surface is None and known.size < c.min_known_cells:
        return None, int(known.size)
    return float(target_xyz[2] - max(heights)), int(known.size)


def safe_step(task_map, position, goal, spacing, c, surface=None):
    """Largest safe step toward goal: (target, verdict)."""
    d = goal - position
    dist = float(np.linalg.norm(d))
    if dist < 1e-6:
        return position.copy(), "hold"
    step = min(spacing, dist)
    while step >= min(c.min_step_m, dist) - 1e-9:
        target = goal.copy() if step >= dist - 1e-9 else position + d * (step / dist)
        if c.conservative_probes:
            # F10: spacing h = 1 m, window r + h/2: every point within r of the path is inside a window.
            n = max(1, int(np.ceil(step / 1.0)))
            # the start itself was the previous move's last probe (or passed the launch guard)
            probes = [position + d * (step * k / n / dist) for k in range(1, n + 1)]
            values = [predicted_clearance(task_map, q, c, surface, c.safety_radius_m + 0.5)[0] for q in probes]
        else:
            if c.path_check_step_m > 0:
                n = max(1, int(np.ceil(step / c.path_check_step_m)))
                probes = [position + d * (step * k / n / dist) for k in range(1, n + 1)]
            else:
                probes = [target]
            values = [predicted_clearance(task_map, q, c, surface)[0] for q in probes]
        if any(v is None for v in values):
            step /= 2.0
            continue
        if min(values) < c.min_clearance_m + c.prediction_margin_m:
            return None, "unsafe"
        return target, "ok"
    return None, "unknown"


class SafeRouter:
    """8-connected A* on the prior safety surface (4 m cells), windowed.

    A cell is free when the prior surface within the safety radius leaves the
    predicted clearance margin at the flight altitude (measured heights are not
    read here; ERRATA_2026-10-15 E8.3). Used by the 017 contract to move, cost and
    recover around obstacles instead of through them. `route` forces the start
    cell free and does not check its legs; `route_checked` (F11) does both.
    """

    MARGIN_M = 120.0

    def __init__(self, surface, task_map, altitude, c):
        self.surface, self.task_map, self.altitude, self.c = surface, task_map, altitude, c
        self.limit = altitude - (c.min_clearance_m + c.prediction_margin_m)

    def _free(self, r0, r1, c0, c1):
        s = self.surface.surface
        k = int(np.ceil(self.c.safety_radius_m / self.surface.cell_m))
        rows, cols = s.shape
        padded = s[max(0, r0 - k):min(rows, r1 + k + 1), max(0, c0 - k):min(cols, c1 + k + 1)]
        height = padded.copy()
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                height = np.maximum(height, np.roll(np.roll(padded, dr, 0), dc, 1))
        oy, ox = r0 - max(0, r0 - k), c0 - max(0, c0 - k)
        height = height[oy:oy + (r1 - r0 + 1), ox:ox + (c1 - c0 + 1)]
        return height <= self.limit

    def route(self, start, goal):
        """List of xy points from start to goal (inclusive), or None."""
        import heapq
        sf = self.surface
        cell = lambda xy: (int(np.floor((xy[1] - sf.origin[1]) / sf.cell_m)),
                           int(np.floor((xy[0] - sf.origin[0]) / sf.cell_m)))
        (ra, ca), (rb, cb) = cell(start), cell(goal)
        m = int(self.MARGIN_M / sf.cell_m)
        rows, cols = sf.surface.shape
        r0, r1 = max(0, min(ra, rb) - m), min(rows - 1, max(ra, rb) + m)
        c0, c1 = max(0, min(ca, cb) - m), min(cols - 1, max(ca, cb) + m)
        if not (r0 <= ra <= r1 and c0 <= ca <= c1 and r0 <= rb <= r1 and c0 <= cb <= c1):
            return None
        free = self._free(r0, r1, c0, c1)
        start_rc, goal_rc = (ra - r0, ca - c0), (rb - r0, cb - c0)
        free[start_rc] = True                      # the UAV is already here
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
        centre = lambda rc: np.array([sf.origin[0] + (rc[1] + c0 + 0.5) * sf.cell_m,
                                      sf.origin[1] + (rc[0] + r0 + 0.5) * sf.cell_m])
        pts = [np.asarray(start[:2], float)] + [centre(rc) for rc in path[1:-1]] + [np.asarray(goal[:2], float)]
        return pts

    def route_checked(self, start, goal, clear, retries=3):
        """F11 recovery router: [start, cell centres..., goal] with every leg passing `clear(a, b)`, or None.

        Unlike `route`, the start cell is not forced free: A* is seeded from free cells of the 3x3 block
        around the start whose connection leg passes `clear`, and ends at a free cell of the goal's 3x3
        block whose connection leg passes. Interior legs between cell centres are validated afterwards
        (the free grid ignores measured heights); a failing leg blocks both its cells and the search
        retries, at most `retries` times. The A* of `route` is duplicated on purpose so that `route`, used
        by the survey, stays bit-identical.
        """
        import heapq
        sf = self.surface
        start_xy, goal_xy = np.asarray(start[:2], float), np.asarray(goal[:2], float)

        def cell(xy):
            return (int(np.floor((xy[1] - sf.origin[1]) / sf.cell_m)),
                    int(np.floor((xy[0] - sf.origin[0]) / sf.cell_m)))

        (ra, ca), (rb, cb) = cell(start_xy), cell(goal_xy)
        m = int(self.MARGIN_M / sf.cell_m)
        rows, cols = sf.surface.shape
        r0, r1 = max(0, min(ra, rb) - m), min(rows - 1, max(ra, rb) + m)
        c0, c1 = max(0, min(ca, cb) - m), min(cols - 1, max(ca, cb) + m)
        if not (r0 <= ra <= r1 and c0 <= ca <= c1 and r0 <= rb <= r1 and c0 <= cb <= c1):
            return None
        base_free = self._free(r0, r1, c0, c1)

        def centre(rc):
            return np.array([sf.origin[0] + (rc[1] + c0 + 0.5) * sf.cell_m,
                             sf.origin[1] + (rc[0] + r0 + 0.5) * sf.cell_m])

        if clear(start_xy, goal_xy):
            return [start_xy, goal_xy]
        start_rc, goal_rc = (ra - r0, ca - c0), (rb - r0, cb - c0)
        blocked = set()
        steps = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        for _ in range(retries + 1):
            free = base_free.copy()
            for rc in blocked:
                free[rc] = False
            inside = lambda rc: 0 <= rc[0] < free.shape[0] and 0 <= rc[1] < free.shape[1]  # noqa: E731
            block = lambda rc: [(rc[0] + dr, rc[1] + dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1)]  # noqa: E731
            ends = {rc for rc in block(goal_rc) if inside(rc) and free[rc] and clear(centre(rc), goal_xy)}
            if not ends:
                return None
            h = lambda rc: np.hypot(rc[0] - goal_rc[0], rc[1] - goal_rc[1])  # noqa: E731
            best, parent, heap = {}, {}, []
            for rc in block(start_rc):
                if inside(rc) and free[rc] and clear(start_xy, centre(rc)):
                    g = float(np.linalg.norm(centre(rc) - start_xy)) / sf.cell_m
                    best[rc] = g
                    heapq.heappush(heap, (g + h(rc), rc))
            end = None
            while heap:
                _, cur = heapq.heappop(heap)
                if cur in ends:
                    end = cur
                    break
                for dr, dc in steps:
                    nxt = (cur[0] + dr, cur[1] + dc)
                    if not inside(nxt) or not free[nxt]:
                        continue
                    g = best[cur] + np.hypot(dr, dc)
                    if g < best.get(nxt, np.inf):
                        best[nxt] = g
                        parent[nxt] = cur
                        heapq.heappush(heap, (g + h(nxt), nxt))
            if end is None:
                return None
            chain = [end]
            while chain[-1] in parent:
                chain.append(parent[chain[-1]])
            chain.reverse()
            pts = [start_xy] + [centre(rc) for rc in chain] + [goal_xy]
            bad = [i for i in range(len(pts) - 1) if not clear(pts[i], pts[i + 1])]
            if not bad:
                return pts
            for i in bad:                      # interior legs only can fail here; block both cells
                for rc in chain[max(0, i - 1):i + 1]:
                    blocked.add(rc)
        return None

    @staticmethod
    def length(points):
        return float(sum(np.linalg.norm(b - a) for a, b in zip(points, points[1:])))


def leg_clear(task_map, a, b, z, c, surface):
    """F11: the conservative probe predicate of `safe_step` on the straight leg a -> b at altitude z.

    Probes k = 1..n every 1 m with window r + 0.5 m; an unknown value counts as unsafe. Returns
    (ok, minimum probe clearance or None).
    """
    a, b = np.asarray(a, float)[:2], np.asarray(b, float)[:2]
    d = b - a
    n = max(1, int(np.ceil(float(np.linalg.norm(d)) / 1.0)))
    values = [predicted_clearance(task_map, np.array([*(a + d * k / n), z]), c, surface, c.safety_radius_m + 0.5)[0]
              for k in range(1, n + 1)]
    if any(v is None for v in values):
        return False, None
    low = min(values)
    return low >= c.min_clearance_m + c.prediction_margin_m, low


def routed_step(task_map, router, position, goal, spacing, c, surface):
    """017: the farthest safe point along a safe route within one spacing."""
    target, verdict = safe_step(task_map, position, goal, spacing, c, surface)
    if verdict != "unsafe" or router is None:
        return target, verdict
    path = router.route(position, goal)
    if path is None:
        return None, "unsafe"
    walked, prev = 0.0, np.asarray(position[:2], float)
    best = None
    for q in path[1:]:
        seg = float(np.linalg.norm(q - prev))
        if walked + seg > spacing:
            q = prev + (q - prev) * ((spacing - walked) / seg)
            seg = spacing - walked
        cand = np.array([q[0], q[1], goal[2]])
        t, v = safe_step(task_map, position, cand, spacing, c, surface)
        if v == "ok" and np.linalg.norm(t - cand) < 1e-6:
            best = cand
        walked += seg
        prev = q
        if walked >= spacing - 1e-9:
            break
    if best is None:
        return None, "unsafe"
    return best, "ok"


def return_distance(router, xyz, stations_xyz):
    """017: route length to the nearest reachable station (straight line without a router)."""
    if router is None:
        return s15.return_cost(xyz, stations_xyz)
    best = np.inf
    for st in sorted(stations_xyz, key=lambda q: float(np.linalg.norm(q - xyz))):
        path = router.route(xyz, st)
        if path is not None:
            best = min(best, SafeRouter.length(path))
    return best


def safe_viewpoints(task_map, prior, geometry, altitude, clusters, c, surface):
    """017 viewpoint candidates: first safe pose whose footprint covers the cell.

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
                across = s15.yaw_for_across(u)
                candidates = [(centre + u * min(o, half_across - c.viewpoint_margin_m), across)
                              for o in c.viewpoint_offsets_m]
                candidates += [(centre + u * o, across + np.pi / 2) for o in c.rotated_offsets_m]
            else:
                s = float(np.clip(task_map.chainage[rr[i], cc[i]], 0.0, prior.length_m))
                t = prior.tangent_at_s(s)
                nrm = np.array([-t[1], t[0]])
                yaw = s15.yaw_for_travel(t)
                candidates = [(centre + nrm * o, yaw) for o in (0.0, 10.0, -10.0, 20.0, -20.0)]
            chosen = None
            for xy, yaw in candidates:
                xyz = np.array([*xy, altitude])
                poly = Polygon(s15.declared_rectangle(geometry, xyz, yaw)).buffer(-2.0)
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
            viewpoints.append(s15.Viewpoint(xyz, yaw, (rr[covered], cc[covered]), kind))
            remaining &= ~covered
    return viewpoints, unreachable


# --------------------------------------------------------------------------
# the 016 loop
# --------------------------------------------------------------------------
def _jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer, np.bool_)):
        return value.item()
    raise TypeError(type(value))


def run_016(ctx, backend, provider, out_dir, *, deadline, contract: Contract016 = Contract016(),
            surface: SafetySurface | None = None):
    from live_qualify import _build_route_for_resolved

    c = contract
    if c.planner not in PLANNERS and c.planner not in SWEEP_PLANNERS:
        raise ValueError(f"planner must be one of {PLANNERS + SWEEP_PLANNERS}")
    prior, geometry, resources = ctx.prior, ctx.geometry, ctx.contract
    verts = np.asarray(prior.vertices_xy_m, float)
    svals = np.asarray(prior.s_values_m, float)
    intr, extr = s15.camera_model()
    spacing = float(geometry.waypoint_spacing_m)
    attitude = s15.CorridorAttitude(prior)
    stations_xyz = s15.station_points(prior, ctx.stations)
    usable = resources.max_route_distance_m
    report = dict(version=c.version, status="RUNNING", steps=[], replans=[], residual=[], safety_events=[],
                  invalid_captures=[], contract=dataclasses.asdict(c),
                  declared=dict(capture_spacing_m=spacing, usable_m=usable, reserve_m=resources.reserve_m,
                                projection="depth-consistent back-projection; plane band +-%.1f m" % c.plane_band_m,
                                completion="SpatialTaskMap certificate (planner-independent)",
                                safety_surface=None if surface is None else surface.source))

    task_map = SpatialTaskMap(verts, svals, TaskContract(ctx.span_m, c.lateral_limit_m, c.cell_m,
                                                         c.min_frontier_cells))
    events_path = out_dir / "mission_events.jsonl"
    events_t0 = time.monotonic()

    def emit(kind, **payload):
        """Mission-side event stream (record_diagnostics only; never read back by the mission)."""
        if not c.record_diagnostics:
            return
        row = dict(kind=kind, wall_s=round(time.monotonic() - events_t0, 3), **payload)
        with events_path.open("a") as fh:
            fh.write(json.dumps(row, default=_jsonable) + "\n")
    router = (SafeRouter(surface, task_map, prior.altitude_m, c)
              if (surface is not None and c.path_check_step_m > 0) else None)
    back_cost = lambda xyz: return_distance(router, xyz, stations_xyz)  # noqa: E731
    accumulator = pm.EvidenceAccumulator()
    routes, index, planned = {}, {}, ctx.prior_lanes.copy()
    phase = "RESIDUAL"
    if c.planner == "lanes_first":
        plan = best_feasible_plan(prior, geometry, resources, len(UAV_IDS), stations=ctx.stations,
                                  lane_accounting="exact")
        if plan.chosen.rejected:
            report.update(status="NO_FEASIBLE_CONTINUATION_FOUND", detail=plan.chosen.rejection_reason)
            return report
        routes = {UAV_IDS[r.route_cost.uav_index]: r for r in build_fleet_routes(prior, geometry, plan.chosen)}
        index = {u: 1 for u in routes}
        report["initial_plan"] = dict(layout=plan.chosen.layout, routes=pm._signature(routes))
        phase = "LANES"

    origin_xy, normal = prior.point_at_s(c.spawn_chainage_m), prior.normal_at_s(c.spawn_chainage_m)
    spawn_offsets = pm.SPAWN_OFFSETS_M if c.spawn_offsets_m is None else tuple(c.spawn_offsets_m)
    # TE: the distance every separation rule enforces on commanded (nominal) paths. Passing it as the filter's
    # separation with tracking 0 is the same requirement as buffered_step(separation_m=s, tracking_error_m=e)
    # (required = s + 2e) and keeps the W1-A2 floating-point tolerance on the inflated value.
    effective_sep = c.joint_separation_m + 2.0 * c.tracking_error_m
    positions = {u: np.array([*(origin_xy + off * normal), prior.altitude_m])
                 for u, off in zip(UAV_IDS, spawn_offsets)}
    yaws = {u: s15.yaw_for_travel(prior.tangent_at_s(c.spawn_chainage_m)) for u in UAV_IDS}
    def launch_search(base):
        """F9/F10 launch guard search on the poses `base`: (selected poses, guard record)."""
        # F9: a launch pose below the clearance margin is moved along the normal toward the centreline
        # (1 m steps, <= launch_search_m) to the first pose that is safe and >= joint_separation_m from the others.
        margin = c.min_clearance_m + c.prediction_margin_m
        g_radius = c.safety_radius_m + 0.5 if c.conservative_probes else None
        guard = dict(moves=[], nominal_positions={u: base[u].round(3).tolist() for u in UAV_IDS})
        moved = {u: base[u].copy() for u in UAV_IDS}
        for u, off in zip(UAV_IDS, spawn_offsets):
            clear = predicted_clearance(task_map, moved[u], c, surface, g_radius)[0]
            if clear is not None and clear >= margin:
                continue
            toward = -np.sign(off) if off != 0 else 1.0
            signs = [toward, -toward] if (c.launch_two_sided or off == 0) else [toward]
            chosen = None
            for k in range(1, int(c.launch_search_m) + 1):
                for sgn in signs:
                    cand = moved[u] + np.array([*(sgn * k * normal), 0.0])
                    ok = predicted_clearance(task_map, cand, c, surface, g_radius)[0]
                    apart = all(np.linalg.norm(cand[:2] - moved[w][:2]) >= effective_sep
                                for w in UAV_IDS if w != u)
                    if ok is not None and ok >= margin and apart:
                        chosen = cand
                        break
                if chosen is not None:
                    break
            guard["moves"].append(dict(uav=u, launch_clearance_m=clear,
                                       moved_m=None if chosen is None else float(np.linalg.norm(chosen - moved[u])),
                                       new_clearance_m=None if chosen is None else
                                       predicted_clearance(task_map, chosen, c, surface, g_radius)[0]))
            if chosen is not None:
                moved[u] = chosen
            elif c.launch_two_sided:
                guard.setdefault("not_launched", []).append(u)     # F10: never takes off
        return moved, guard

    relocation = None
    if c.launch_guard and c.launch_relocation:
        # F11 rule 1: select launch sites before the spawn; the placement is the only command, nothing is flown.
        positions, relocation = launch_search(positions)
        relocation["relocated"] = True
    s15.command(backend, positions, yaws, True)
    commanded = {u: positions[u].copy() for u in UAV_IDS}
    positions = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
    consumed = {u: 0.0 for u in UAV_IDS}
    if relocation is not None:
        report["launch_guard"] = relocation
    elif c.launch_guard:
        moved, guard = launch_search(positions)
        if any(m["moved_m"] for m in guard["moves"]):
            s15.command(backend, moved, yaws, True)
            commanded = {u: moved[u].copy() for u in UAV_IDS}
            new_positions = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
            for u in UAV_IDS:
                consumed[u] += float(np.linalg.norm(new_positions[u] - positions[u]))
            positions = new_positions
        report["launch_guard"] = guard
    inferences = {u: 0 for u in UAV_IDS}
    emit("start", version=c.version, planner=c.planner, usable_m=usable, reserve_m=resources.reserve_m,
         budget_per_uav_m=resources.per_uav_travel_budget_m,
         inference_budget_per_uav=resources.per_uav_inference_budget, span_m=ctx.span_m,
         positions=positions, yaw_deg={u: float(np.degrees(yaws[u])) for u in UAV_IDS},
         stations=stations_xyz, task_map_grid=dict(origin=task_map.origin, cell_m=c.cell_m,
                                                   rows=task_map.rows, cols=task_map.cols),
         min_clearance_m=c.min_clearance_m, prediction_margin_m=c.prediction_margin_m,
         prior_span=dict(vertices_xy_m=verts, s_values_m=svals, altitude_m=prior.altitude_m,
                         lateral_limit_m=c.lateral_limit_m),
         capture_spacing_m=spacing)
    if c.planner in sw.SWEEP_OFFSETS_M:
        # W3 arms S1/S3: prior-driven centreline sweep as a lane plan; no frontier phase afterwards
        routes = sw.sweep_routes(prior, ctx.span_m, spacing, sw.SWEEP_OFFSETS_M[c.planner], UAV_IDS, positions)
        index = {u: 1 for u in routes}
        report["initial_plan"] = dict(layout=c.planner, routes={u: len(r.waypoints_xyz_m) for u, r in routes.items()})
        phase = "LANES"
    retired = set()
    stranded_out, stranded_count = set(), {}       # F8: withdrawn from assignment (not a budget retirement)
    not_launched = set(report.get("launch_guard", {}).get("not_launched", []))
    stranded_out |= not_launched                    # F10: a UAV that never takes off is never assigned
    blocked_steps = {}
    joint_safety = dict(separation_m=effective_sep, min_survey_segment_m=float("inf"),
                        min_recovery_segment_m=float("inf"), filter_modified_steps=0,
                        deadlock_events=[], hold_releases=[])
    if c.tracking_error_m > 0:        # new keys only when the TE bound is on (identity of W1G records)
        joint_safety.update(nominal_separation_m=c.joint_separation_m, tracking_error_m=c.tracking_error_m)
    joint_safety.update(max_readback_error_m=0.0, min_measured_endpoint_m=float("inf"))

    def joint_start_xy():
        """XY poses the separation filter starts from, or None when a readback exceeds the tolerance."""
        measured = np.array([positions[u][:2] for u in UAV_IDS])
        if c.joint_readback_tolerance_m <= 0:
            return measured
        declared = np.array([commanded[u][:2] for u in UAV_IDS])
        error = float(np.linalg.norm(measured - declared, axis=1).max())
        joint_safety["max_readback_error_m"] = max(joint_safety["max_readback_error_m"], error)
        return declared if error <= c.joint_readback_tolerance_m else None

    def note_measured_separation():
        xy = np.array([positions[u][:2] for u in UAV_IDS])
        gaps = [float(np.linalg.norm(xy[a] - xy[b])) for a in range(len(xy)) for b in range(a + 1, len(xy))]
        joint_safety["min_measured_endpoint_m"] = min(joint_safety["min_measured_endpoint_m"], min(gaps))

    if c.joint_clearance_check:
        joint_safety["clearance_holds"] = 0

    # F11 rule 4 (safety_trace): decision-free instrumentation.
    f64_log, idle = [], dict(run=0)
    if c.safety_trace:
        report["unchecked_moves"], report["idle_iterations"], report["longest_idle_run"] = [], 0, 0

    def trace_command(before, after, phase_name, index):
        """Independently re-check every commanded non-zero move with the conservative probe predicate."""
        if not c.safety_trace:
            return
        for u in UAV_IDS:
            a, b = np.asarray(before[u], float), np.asarray(after[u], float)
            if float(np.linalg.norm(b[:2] - a[:2])) > 1e-9:
                ok, low = leg_clear(task_map, a, b, b[2], c, surface)
                if not ok:
                    report["unchecked_moves"].append(dict(phase=phase_name, index=int(index), uav=u,
                                                          min_probe_clearance_m=low))

    def record_f64():
        if c.safety_trace:
            f64_log.append(np.array([positions[u] for u in UAV_IDS], dtype=np.float64))

    def compose_clearance(p_xy, approved_xy, f_xy, z, seg_sep):
        """F5: a target moved by the joint filter or the yield rule must pass the same clearance probes
        as safe_step (prior surface + measured heights, every path_check_step_m along the straight move
        at the commanded altitude); otherwise that UAV holds. A hold stays inside the UAV's own buffered
        cell, so separation is preserved; the segment separation is re-measured after any hold."""
        f = np.array(f_xy, float)
        threshold = c.min_clearance_m + c.prediction_margin_m
        spacing = 1.0 if c.conservative_probes else (c.path_check_step_m if c.path_check_step_m > 0 else 2.0)
        probe_radius = c.safety_radius_m + 0.5 if c.conservative_probes else None
        held = []
        for i in range(len(UAV_IDS)):
            if np.linalg.norm(f[i] - approved_xy[i]) < 1e-6 or np.linalg.norm(f[i] - p_xy[i]) < 1e-9:
                continue                      # unmoved (already approved) or already a hold
            d = f[i] - p_xy[i]
            n = max(1, int(np.ceil(float(np.linalg.norm(d)) / spacing)))
            for k in range(1, n + 1):
                q = p_xy[i] + d * (k / n)
                value = predicted_clearance(task_map, np.array([q[0], q[1], z[i]]), c, surface, probe_radius)[0]
                if value is None or value < threshold:
                    f[i] = p_xy[i]
                    held.append(i)
                    break
        if held:
            joint_safety["clearance_holds"] += len(held)
            _, _, seg_sep = js.joint_filter(p_xy, f, effective_sep)
        return f, seg_sep

    last_pose = {}
    trajectory = {u: [positions[u][:2].round(2).tolist()] for u in UAV_IDS}
    frames_log = []
    assignment, attempts, blacklist = {}, [], []
    blocked_by_budget = False
    states = None
    safety_failure = None

    def sense(step, phase_name):
        nonlocal safety_failure
        new = []
        for item in backend.acquire(positions):
            u = item.rgb.uav_id
            if c.launch_relocation and u in not_launched:
                continue                     # F11 rule 1: a parked UAV is on the ground and captures nothing
            state = item.rgb.state
            key = (tuple(np.round(state.position_world_m, 2)), round(float(yaws[u]), 4))
            if last_pose.get(u) == key:
                continue
            last_pose[u] = key
            if inferences[u] >= resources.per_uav_inference_budget:
                retired.add(u)
                continue
            depth = np.asarray(item.depth_m, float)
            clearance, nearest, height_pts = measured_clearance(depth, intr, extr, state, c)
            reasons = capture_validity(c, state, commanded[u], yaws[u], clearance)
            if "clearance" in reasons:
                safety_failure = dict(step=step, uav=u, clearance_m=clearance)
            if reasons:
                report["invalid_captures"].append(dict(step=step, uav=u, reasons=reasons, clearance_m=clearance,
                                                       nearest_depth_m=nearest))
                emit("capture", step=step, uav=u, accepted=False, reasons=reasons,
                     position=state.position_world_m, measured_clearance_m=clearance,
                     threshold_m=c.min_clearance_m, nearest_depth_m=nearest)
                continue
            task_map.update_heights(height_pts[:, :2], height_pts[:, 2])
            inferences[u] += 1
            stem = f"step{step:03d}_{u}"
            rgb_path, ev_path = out_dir / f"{stem}_rgb.png", out_dir / f"{stem}_evidence.npy"
            Image.fromarray(item.rgb.image).save(rgb_path)
            receipt = dataclasses.asdict(item.receipt)
            identity = f"{receipt['session_id']}:{u}:{receipt['camera_id']}:{receipt['rgb_time_ns']}"
            evidence = provider.evidence(rgb_path, identity, item.rgb.timestamp_s, u, ev_path)
            if c.record_diagnostics:
                np.save(out_dir / f"{stem}_depth_m.npy", depth.astype(np.float16))
            points, values, _ = project_with_depth(evidence, depth, intr, extr, state, c.pixel_stride)
            elevated = points[:, 2] > c.plane_band_m
            low = points[:, 2] < -c.plane_band_m
            if c.record_below_plane:
                task_map.update_below_plane(points[low, :2], provider.target_rule(values[low]))
            keep = ~low
            points, values, elevated = points[keep], values[keep], elevated[keep]
            is_target = np.asarray(provider.target_rule(values), bool) & ~elevated
            task_map.update(points[:, :2], is_target, elevated=elevated)
            plane = ~elevated
            if plane.sum():
                s_proj, offset = pm.project_to_centreline(points[plane, :2], verts, svals)
                b_idx = np.clip(np.searchsorted(ctx.edges, s_proj, side="right") - 1, 0, len(ctx.edges) - 2)
                for b in np.unique(b_idx):
                    m = b_idx == b
                    if m.sum() >= 5:
                        accumulator.add(int(b), offset[m], values[plane][m], s_proj[m])
            rot = np.asarray(state.rotation_world_from_body, float)
            corners = s15.image_corners_world(intr, extr, state.position_world_m, rot)
            declared = s15.declared_rectangle(geometry, state.position_world_m, yaws[u])
            record = dict(step=step, uav=u, phase=phase_name, rgb=rgb_path.name, evidence=ev_path.name,
                          position=np.asarray(state.position_world_m).tolist(), rotation=rot.tolist(),
                          commanded_yaw_deg=float(np.degrees(yaws[u])),
                          attitude_error_deg=s15.angle_between_deg(s15.rot_z(yaws[u]), rot),
                          corner_error_m=float(np.max(np.linalg.norm(corners - declared, axis=1))),
                          clearance_m=clearance, nearest_depth_m=nearest,
                          plane_fraction=float(plane.mean()) if len(plane) else None,
                          low_fraction=float(low.mean()) if len(low) else None,
                          samples=int(len(points)),
                          target_fraction=float(is_target.mean()) if len(is_target) else None)
            frames_log.append(record)
            new.append(record)
            emit("capture", step=step, uav=u, accepted=True, reasons=[], position=record["position"],
                 yaw_deg=record["commanded_yaw_deg"], measured_clearance_m=clearance,
                 threshold_m=c.min_clearance_m, nearest_depth_m=nearest, rgb=record["rgb"],
                 evidence=record["evidence"], samples=record["samples"],
                 target_fraction=record["target_fraction"], plane_fraction=record["plane_fraction"],
                 low_fraction=record["low_fraction"], inferences=inferences[u])
        return new

    def owed_clusters():
        # same owed work as the certificate: frontiers and unseen centreline cells
        clusters = [("frontier", cl) for cl in task_map.frontier_clusters()
                    if len(cl[0]) >= c.min_frontier_cells]
        missing = task_map.centreline_cells & ~task_map.seen() & task_map.region
        labels, n = label_components(missing)
        for k in range(1, n + 1):
            clusters.append(("centreline", np.nonzero(labels == k)))
        return clusters

    def viewpoints_for_owed():
        if c.viewpoint_offsets_m is not None:
            vps, unreachable = safe_viewpoints(task_map, prior, geometry, prior.altitude_m,
                                               owed_clusters(), c, surface)
            report["unreachable_owed_cells"] = unreachable
            return vps
        original = s15.owed_clusters
        s15.owed_clusters = lambda _map: owed_clusters()
        try:
            vps = s15.make_viewpoints(task_map, prior, geometry, prior.altitude_m)
        finally:
            s15.owed_clusters = original
        return vps

    def still_owed(v):
        frontier = task_map.frontier()
        missing = task_map.centreline_cells & ~task_map.seen()
        rr, cc = v.cells
        return bool((frontier[rr, cc] | missing[rr, cc]).any())

    def residual_assign(step):
        nonlocal blocked_by_budget
        vps = [v for v in viewpoints_for_owed()
               if sum(np.linalg.norm(v.xyz[:2] - a) < 5.0 for a in attempts) < c.max_viewpoint_attempts
               and all(np.linalg.norm(v.xyz[:2] - b) >= 5.0 for b in blacklist)]
        busy = [assignment[u].xyz for u in assignment]
        vps = [v for v in vps if all(np.linalg.norm(v.xyz[:2] - b[:2]) >= c.viewpoint_separation_m for b in busy)]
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
            costs.append(dict(uav=u, viewpoint=k, route_m=go, return_m=back, consumed_m=consumed[u],
                              remaining_m=usable - consumed[u], feasible=ranked[-1][3],
                              rejected=None if ranked[-1][3] else "budget: used + route + return > usable"))
        pairs = ranked
        taken, chosen = set(), []
        infeasible = False
        if c.assignment == "utility":
            picks, infeasible = utility_assignment(pairs, {k: v.xyz[:2] for k, v in enumerate(vps)},
                                                   c.viewpoint_separation_m, c.utility_beta, c.utility_range_m)
            for u, k in picks:
                assignment[u] = vps[k]
                chosen.append(vps[k])
            pairs = []                                # the nearest-pair loop below is not used
        elif c.assignment != "nearest_pair":
            raise ValueError(f"unknown assignment rule {c.assignment!r}")
        for go, u, k, feasible in sorted(pairs, key=lambda p: p[0]):
            v = vps[k]
            if u in taken or any(np.linalg.norm(v.xyz[:2] - w.xyz[:2]) < c.viewpoint_separation_m for w in chosen):
                continue
            if not feasible:
                infeasible = True
                continue
            assignment[u] = v
            taken.add(u)
            chosen.append(v)
        blocked_by_budget = infeasible and not chosen and not assignment
        report["residual"].append(dict(step=step, owed_viewpoints=len(vps),
                                       assigned={u: v.xyz.round(2).tolist() for u, v in assignment.items()},
                                       budget_blocked=bool(infeasible)))
        if c.record_diagnostics:
            emit("planning", step=step,
                 frontier_clusters=[dict(cells=int(len(rr)), centre=task_map.centres[rr, cc].mean(axis=0))
                                    for rr, cc in task_map.frontier_clusters()],
                 candidates=[dict(xyz=v.xyz, yaw_deg=float(np.degrees(v.yaw)), kind=v.kind,
                                  cells=int(len(v.cells[0]))) for v in vps],
                 unreachable_owed_cells=report.get("unreachable_owed_cells"), costs=costs,
                 selected={u: dict(xyz=v.xyz, yaw_deg=float(np.degrees(v.yaw))) for u, v in assignment.items()},
                 free_uavs=free, budget_blocked=bool(infeasible))

    def replan(step, changed, demand, chainage):
        nonlocal routes, index, planned
        progress = tuple(UAVProgress(i, max(chainage[u], 0.0), consumed[u], inferences[u])
                         for i, u in enumerate(UAV_IDS))
        resolved = resolve_remaining_workload(prior, geometry, resources, ctx.edges, demand, progress, ctx.stations)
        event = dict(step=step, bins=[s.bin_index for s in changed], feasible=bool(resolved.feasible))
        if resolved.feasible:
            routes = {UAV_IDS[r.uav_index]: _build_route_for_resolved(prior, geometry, r) for r in resolved.routes}
            index = {}
            for u, route in routes.items():
                visited = np.asarray(trajectory[u], float)
                k = 1
                while k < len(route.waypoints_xyz_m) - 1 and np.min(np.linalg.norm(
                        visited - np.asarray(route.waypoints_xyz_m[k][:2], float), axis=1)) < pm.VISITED_TOLERANCE_M:
                    k += 1
                index[u] = k
        planned = demand.copy()
        report["replans"].append(event)

    # initial capture at the spawn: the safety map needs a first view
    sense(-1, phase)
    certificate = task_map.certificate()
    if safety_failure is not None:
        report.update(status="EXECUTION_FAILURE", detail=f"measured clearance violation {safety_failure}")
    step = -1
    if c.stranded_rule:
        # F8 item 3: record (not change) launch clearance against the margin, for the report.
        report["launch_clearance_m"] = {u: predicted_clearance(task_map, positions[u], c, surface)[0] for u in UAV_IDS}
    for step in range(c.max_steps):
        if report["status"] != "RUNNING" or time.monotonic() > deadline:
            break
        goals = {}
        if phase == "LANES":
            for u in UAV_IDS:
                if u in routes and u not in retired and u not in not_launched and index[u] < len(
                        routes[u].waypoints_xyz_m):
                    goals[u] = ("lane", np.asarray(routes[u].waypoints_xyz_m[index[u]], float))
            if not goals:
                report["lane_phase_end_step"] = step
                if c.planner in sw.SWEEP_OFFSETS_M and c.planner not in sw.REPAIR_PLANNERS:
                    report["status"] = ("TASK_COMPLETE_UNDER_DECLARED_CONTRACT" if certificate["complete"]
                                        and not certificate["unknown_extent"] else "SWEEP_PASS_COMPLETE_UNCERTIFIED")
                    break
                phase = "RESIDUAL"
        if phase == "RESIDUAL":
            for u in list(assignment):
                if not still_owed(assignment[u]):
                    del assignment[u]
            if len(assignment) + len(retired) + len(stranded_out) < len(UAV_IDS):
                residual_assign(step)
            if not assignment:
                break
            goals = {u: ("viewpoint", v.xyz) for u, v in assignment.items()}

        targets, new_yaws = {}, {}
        for u, (kind, goal) in goals.items():
            target, verdict = routed_step(task_map, router, positions[u], goal, spacing, c, surface)
            if verdict in ("unsafe", "unknown"):
                report["safety_events"].append(dict(step=step, uav=u, kind=kind, verdict=verdict,
                                                    goal=np.round(goal, 2).tolist()))
                if c.record_diagnostics:
                    emit("safety", step=step, uav=u, goal=goal, accepted=False, verdict=verdict,
                         predicted_clearance_m=predicted_clearance(task_map, goal, c, surface)[0],
                         threshold_m=c.min_clearance_m + c.prediction_margin_m,
                         reason="goal blacklisted" if kind != "lane" else "lane waypoint skipped")
                if kind == "lane":
                    index[u] += 1            # skip the unsafe waypoint
                elif c.stranded_rule and (predicted_clearance(task_map, goal, c, surface)[0] or -np.inf) >= (
                        c.min_clearance_m + c.prediction_margin_m):
                    # F8: the goal is safe, so the failure lies at this UAV's start: keep the goal for the
                    # others, count the UAV as stranded, and withdraw it after 3 consecutive such steps.
                    del assignment[u]
                    stranded_count[u] = stranded_count.get(u, 0) + 1
                    if stranded_count[u] >= 3 and u not in stranded_out:
                        stranded_out.add(u)
                        report.setdefault("stranded", []).append(dict(step=step, uav=u))
                else:
                    blacklist.append(goal[:2].copy())
                    del assignment[u]
                continue
            if c.stranded_rule:
                stranded_count[u] = 0
            if verdict == "hold":
                if kind == "lane":
                    index[u] += 1
                elif c.hold_at_goal_is_arrival and u in assignment:
                    # F11 rule 3: the UAV already stands on its viewpoint. Same yaw: book the arrival attempt
                    # (as the arrival rule would after a command). Other yaw: rotate in place, so the command,
                    # the capture and the arrival rule happen this step.
                    dyaw = float(np.arctan2(np.sin(yaws[u] - assignment[u].yaw), np.cos(yaws[u] - assignment[u].yaw)))
                    if abs(dyaw) < 1e-3:
                        attempts.append(assignment[u].xyz[:2].copy())
                        del assignment[u]
                        if c.record_diagnostics:
                            emit("safety", step=step, uav=u, goal=goal, accepted=True, verdict="hold",
                                 reason="at goal: counted as arrival")
                    else:
                        targets[u] = positions[u].copy()
                        new_yaws[u] = assignment[u].yaw
                continue
            back = back_cost(target)
            if consumed[u] + float(np.linalg.norm(target - positions[u])) + back > usable:
                retired.add(u)
                assignment.pop(u, None)
                report["safety_events"].append(dict(step=step, uav=u, kind=kind, verdict="budget_retire"))
                continue
            if kind == "lane" and np.linalg.norm(target - goal) < 1e-6:
                index[u] += 1
            targets[u] = target
            if c.record_diagnostics:
                emit("safety", step=step, uav=u, goal=goal, target=target, accepted=True, verdict=verdict,
                     predicted_clearance_m=predicted_clearance(task_map, target, c, surface)[0],
                     threshold_m=c.min_clearance_m + c.prediction_margin_m,
                     reason=None if np.linalg.norm(target[:2] - goal[:2]) < 1e-6 else "partial step toward goal")
            new_yaws[u] = (attitude.yaw(u, positions[u], target) if kind == "lane" else assignment[u].yaw)
        if not targets:
            if c.safety_trace:
                report["idle_iterations"] += 1
                idle["run"] += 1
                report["longest_idle_run"] = max(report["longest_idle_run"], idle["run"])
            continue  # every goal was held, skipped or rejected; re-plan next step
        idle["run"] = 0
        full = {u: targets.get(u, positions[u]) for u in UAV_IDS}
        yaws.update(new_yaws)
        previous = positions
        if c.joint_separation_m > 0:
            # W1: every joint command passes through the shared buffered Voronoi cells of the
            # current positions; held, retired and goal-less UAVs are obstacles at their pose.
            approved_xy = np.array([full[u][:2] for u in UAV_IDS])
            p_xy = joint_start_xy()
            if p_xy is None:
                report.update(status="JOINT_READBACK_ERROR",
                              detail=f"step {step}: readback error {joint_safety['max_readback_error_m']:.4f} m")
                break
            d_xy = np.array([full[u][:2] for u in UAV_IDS])
            try:
                f_xy, modified, seg_sep = js.joint_filter(p_xy, d_xy, effective_sep)
            except ValueError as exc:
                report.update(status="JOINT_SEPARATION_VIOLATION", detail=f"step {step}: {exc}")
                break
            if c.joint_clearance_check:
                f_xy, seg_sep = compose_clearance(p_xy, approved_xy, f_xy, [full[u][2] for u in UAV_IDS], seg_sep)
            stalled = [u for i, u in enumerate(UAV_IDS)
                       if u in targets and np.linalg.norm(f_xy[i] - p_xy[i]) < 1e-6]
            for u in UAV_IDS:
                blocked_steps[u] = blocked_steps.get(u, 0) + 1 if u in stalled else 0
            if c.deadlock_yield_steps and len(stalled) >= 2 and all(
                    blocked_steps[u] >= c.deadlock_yield_steps for u in stalled):
                blocked = np.array([u in stalled for u in UAV_IDS])
                s_mid = attitude.chainage(positions[stalled[0]])
                y_xy, keeper = js.yield_targets(p_xy, blocked, prior.normal_at_s(s_mid), effective_sep)
                f_xy, modified, seg_sep = js.joint_filter(p_xy, y_xy, effective_sep)
                if c.joint_clearance_check:
                    f_xy, seg_sep = compose_clearance(p_xy, approved_xy, f_xy, [full[u][2] for u in UAV_IDS],
                                                      seg_sep)
                joint_safety["deadlock_events"].append(dict(step=step, blocked=stalled, keeper=UAV_IDS[keeper]))
                for u in stalled:
                    blocked_steps[u] = 0
            if c.hold_release_steps:
                for u in list(assignment):
                    if blocked_steps.get(u, 0) >= c.hold_release_steps:
                        del assignment[u]
                        joint_safety["hold_releases"].append(dict(step=step, uav=u))
                        blocked_steps[u] = 0
            for i, u in enumerate(UAV_IDS):
                full[u] = np.array([f_xy[i][0], f_xy[i][1], full[u][2]])
            joint_safety["filter_modified_steps"] += int(modified.any())
            if seg_sep is not None:
                joint_safety["min_survey_segment_m"] = min(joint_safety["min_survey_segment_m"], float(seg_sep))
                if seg_sep < effective_sep - 1e-6:
                    report.update(status="JOINT_SEPARATION_VIOLATION", detail=f"step {step}: {seg_sep:.3f} m")
                    break
        trace_command(previous, full, "survey", step)
        s15.command(backend, full, yaws, True)
        commanded = {u: full[u].copy() for u in UAV_IDS}
        positions = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
        record_f64()
        if c.joint_separation_m > 0:
            note_measured_separation()
        for u in UAV_IDS:
            consumed[u] += float(np.linalg.norm(positions[u] - previous[u]))
            if u in targets:
                trajectory[u].append(positions[u][:2].round(2).tolist())
        if any(float(np.linalg.norm(positions[u] - full[u])) > c.pose_tolerance_m for u in UAV_IDS):
            report.update(status="EXECUTION_FAILURE", detail="pose readback")
            break
        if phase == "RESIDUAL":
            for u in list(assignment):
                if np.linalg.norm(positions[u] - assignment[u].xyz) < 0.5:
                    attempts.append(assignment[u].xyz[:2].copy())
                    del assignment[u]
        chainage = {u: attitude.chainage(positions[u]) for u in UAV_IDS}
        new = sense(step, phase)
        if safety_failure is not None:
            report.update(status="EXECUTION_FAILURE", detail=f"measured clearance violation {safety_failure}")
            break
        states = bin_workload(geometry, ctx.edges, ctx.prior_lanes, accumulator.samples(),
                              provider.target_rule, completion="strip2d")
        demand = effective_lane_vector(states)
        certificate = task_map.certificate()
        if phase == "LANES" and c.planner == "lanes_first":
            changed = [s for s in states if s.status == OBSERVED and demand[s.bin_index] != planned[s.bin_index]]
            if changed:
                replan(step, changed, demand, chainage)
        report["steps"].append(dict(
            step=step, phase=phase, positions={u: positions[u].round(2).tolist() for u in UAV_IDS},
            yaw_deg={u: round(float(np.degrees(yaws[u])), 2) for u in UAV_IDS},
            consumed_distance_m={u: round(consumed[u], 1) for u in UAV_IDS},
            inferences=dict(inferences), frames=[f["rgb"] for f in new],
            provenance=workload_provenance(states),
            certificate={k: v for k, v in certificate.items() if k != "state_counts"}))
        if c.record_diagnostics:
            report["steps"][-1]["frontier_clusters"] = [
                dict(cells=int(len(rr)), centre=task_map.centres[rr, cc].mean(axis=0).round(1).tolist(),
                     chainage_m=[round(float(task_map.chainage[rr, cc].min()), 1),
                                 round(float(task_map.chainage[rr, cc].max()), 1)])
                for rr, cc in task_map.frontier_clusters()]
            emit("step", **report["steps"][-1], retired=sorted(retired),
                 assignment={u: v.xyz for u, v in assignment.items()},
                 state_counts=certificate["state_counts"])
        if certificate["complete"]:
            break

    if report["status"] == "RUNNING":
        if certificate["complete"]:
            report["status"] = ("TARGET_EXTENT_UNRESOLVED" if certificate["unknown_extent"]
                                else "TASK_COMPLETE_UNDER_DECLARED_CONTRACT")
        elif time.monotonic() > deadline:
            report.update(status="EXECUTION_FAILURE", detail="lifetime budget")
        elif step >= c.max_steps - 1:
            report["status"] = "STEP_BUDGET_REACHED_AND_RECOVERED"
        elif blocked_by_budget or retired:
            report["status"] = "RESOURCE_LIMIT_REACHED_AND_RECOVERED"
        else:
            report["status"] = "NO_FEASIBLE_CONTINUATION_FOUND"
            if report.get("unreachable_owed_cells"):
                report["detail"] = ("owed cells with no safe covering viewpoint under SAFETY_CONTRACT_016: "
                                    f"{report['unreachable_owed_cells']}")
            elif c.hold_at_goal_is_arrival:
                report["detail"] = "owed cells remain after max_viewpoint_attempts"

    # recovery at the nearest station; along safe routes under the 017 contract
    recovery = {u: min(stations_xyz, key=lambda s: float(np.linalg.norm(s - positions[u]))) for u in UAV_IDS}
    if c.recovery_slots:
        # W1: one slot per UAV at its station, offset along the corridor normal by its launch offset
        for i, u in enumerate(UAV_IDS):
            st = recovery[u]
            s_st = attitude.chainage(st)
            recovery[u] = js.recovery_slots(st, prior.normal_at_s(s_st), spawn_offsets)[i]
    for u in not_launched:
        recovery[u] = positions[u].copy()           # F10: it never left its launch pose
    if c.router_leg_probes:
        # F11 rule 2: recovery planned with probe-checked legs and executed with every moving UAV probed from
        # its actual start (composition with approved = start); a clearance-held UAV replans, then holds.
        def clear_at(z):
            return lambda a, b: leg_clear(task_map, a, b, z, c, surface)[0]

        def plan_recovery(u, start):
            z = recovery[u][2]
            if router is not None:
                pts = router.route_checked(start, recovery[u], clear_at(z))
                if pts is not None:
                    return [np.array([q[0], q[1], z]) for q in pts[1:]], "router"
            if leg_clear(task_map, start, recovery[u], z, c, surface)[0]:
                return [recovery[u].copy()], "direct"
            return [np.asarray(start, float).copy()], "held"

        legs, cursor, replans, plans = {}, {}, {}, {}
        for u in UAV_IDS:
            if u in not_launched:
                legs[u], source = [positions[u].copy()], "parked"
            else:
                legs[u], source = plan_recovery(u, positions[u])
            cursor[u], replans[u] = 0, 0
            plans[u] = dict(source=source, replans=0, n_legs=len(legs[u]))
        report["recovery_plan"] = plans
        budget = sum(len(v) for v in legs.values()) + 10
        stages, still = 0, 0
        while stages < budget:
            if all(float(np.linalg.norm(positions[u][:2] - recovery[u][:2])) < pm.POSE_TOLERANCE_M for u in UAV_IDS):
                break
            target = {u: legs[u][cursor[u]] for u in UAV_IDS}
            previous = positions
            p_xy = joint_start_xy()
            if p_xy is None:
                report.update(status="JOINT_READBACK_ERROR",
                              detail=(f"recovery stage {stages}: readback error "
                                      f"{joint_safety['max_readback_error_m']:.4f} m"))
                break
            try:
                f_pre, _, seg_sep = js.joint_filter(p_xy, np.array([target[u][:2] for u in UAV_IDS]),
                                                    effective_sep)
            except ValueError as exc:
                report.update(status="JOINT_SEPARATION_VIOLATION", detail=f"recovery stage {stages}: {exc}")
                break
            f_xy, seg_sep = compose_clearance(p_xy, p_xy, f_pre, [target[u][2] for u in UAV_IDS], seg_sep)
            stage = {u: np.array([f_xy[i][0], f_xy[i][1], target[u][2]]) for i, u in enumerate(UAV_IDS)}
            if seg_sep is not None:
                joint_safety["min_recovery_segment_m"] = min(joint_safety["min_recovery_segment_m"], float(seg_sep))
            trace_command(previous, stage, "recovery", stages)
            s15.command(backend, stage, yaws, True)
            commanded = {u: np.asarray(stage[u], float).copy() for u in UAV_IDS}
            positions = {u: np.asarray(q, float) for u, q in backend.measured_state().items()}
            note_measured_separation()
            moved_any = False
            for i, u in enumerate(UAV_IDS):
                d = float(np.linalg.norm(positions[u] - previous[u]))
                consumed[u] += d
                moved_any |= d > 1e-9
                trajectory[u].append(positions[u][:2].round(2).tolist())
                clearance_held = (np.linalg.norm(f_pre[i] - p_xy[i]) > 1e-9
                                  and np.linalg.norm(f_xy[i] - p_xy[i]) < 1e-9)
                if np.linalg.norm(positions[u][:2] - legs[u][cursor[u]][:2]) < 1e-6:
                    cursor[u] = min(cursor[u] + 1, len(legs[u]) - 1)
                elif clearance_held and replans[u] < c.recovery_replans:
                    replans[u] += 1
                    legs[u], source = plan_recovery(u, positions[u])
                    cursor[u] = 0
                    plans[u].update(source=source, replans=replans[u], n_legs=len(legs[u]))
            record_f64()
            emit("recovery_leg", leg=stages, positions=positions, consumed_distance_m=dict(consumed))
            still = 0 if moved_any else still + 1
            stages += 1
            if still >= 2:
                break
        joint_safety["recovery_stages"] = stages
    else:
        legs = {u: [recovery[u]] for u in UAV_IDS}
        if router is not None:
            for u in UAV_IDS:
                if u in not_launched:
                    continue
                path = router.route(positions[u], recovery[u])
                if path is not None:
                    legs[u] = [np.array([q[0], q[1], recovery[u][2]]) for q in path[1:]]
                elif c.conservative_probes:
                    # F10 item 3: the direct fallback leg is flown only if its path probes pass.
                    d = recovery[u][:2] - positions[u][:2]
                    n = max(1, int(np.ceil(float(np.linalg.norm(d)) / 1.0)))
                    values = [predicted_clearance(task_map, np.array([*(positions[u][:2] + d * k / n), recovery[u][2]]),
                                                  c, surface, c.safety_radius_m + 0.5)[0] for k in range(1, n + 1)]
                    if any(v is None or v < c.min_clearance_m + c.prediction_margin_m for v in values):
                        legs[u] = [positions[u].copy()]
                        report.setdefault("recovery_held", []).append(u)
        for k in range(max(len(v) for v in legs.values())):
            stage = {u: legs[u][min(k, len(legs[u]) - 1)] for u in UAV_IDS}
            previous = positions
            if c.joint_separation_m > 0:
                p_xy = joint_start_xy()
                if p_xy is None:
                    report.update(status="JOINT_READBACK_ERROR",
                                  detail=(f"recovery leg {k}: readback error "
                                          f"{joint_safety['max_readback_error_m']:.4f} m"))
                    break
                try:
                    f_xy, _, seg_sep = js.joint_filter(p_xy, np.array([stage[u][:2] for u in UAV_IDS]),
                                                       effective_sep)
                except ValueError as exc:
                    report.update(status="JOINT_SEPARATION_VIOLATION", detail=f"recovery leg {k}: {exc}")
                    break
                if c.joint_clearance_check:
                    f_xy, seg_sep = compose_clearance(p_xy, np.array([stage[u][:2] for u in UAV_IDS]), f_xy,
                                                      [stage[u][2] for u in UAV_IDS], seg_sep)
                stage = {u: np.array([f_xy[i][0], f_xy[i][1], stage[u][2]]) for i, u in enumerate(UAV_IDS)}
                if seg_sep is not None:
                    joint_safety["min_recovery_segment_m"] = min(joint_safety["min_recovery_segment_m"], float(seg_sep))
            s15.command(backend, stage, yaws, True)
            commanded = {u: np.asarray(stage[u], float).copy() for u in UAV_IDS}
            positions = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
            if c.joint_separation_m > 0:
                note_measured_separation()
            for u in UAV_IDS:
                consumed[u] += float(np.linalg.norm(positions[u] - previous[u]))
                trajectory[u].append(positions[u][:2].round(2).tolist())
            emit("recovery_leg", leg=k, positions=positions, consumed_distance_m=dict(consumed))
        if c.recovery_slots and c.joint_separation_m > 0:
            # W1 amendment A1: the joint filter can shorten a recovery leg, so one leg per waypoint no
            # longer guarantees arrival. Re-command the slots for up to 10 extra legs while any UAV is
            # outside the pose tolerance and still making progress; recorded, never silent.
            extra = 0
            while extra < 10 and any(float(np.linalg.norm(positions[u][:2] - recovery[u][:2])) >= pm.POSE_TOLERANCE_M
                                     for u in UAV_IDS):
                previous = positions
                p_xy = joint_start_xy()
                if p_xy is None:
                    report.update(status="JOINT_READBACK_ERROR",
                                  detail=f"recovery: readback error {joint_safety['max_readback_error_m']:.4f} m")
                    break
                try:
                    f_xy, _, seg_sep = js.joint_filter(p_xy, np.array([recovery[u][:2] for u in UAV_IDS]),
                                                       effective_sep)
                except ValueError as exc:
                    report.update(status="JOINT_SEPARATION_VIOLATION", detail=f"recovery: {exc}")
                    break
                if c.joint_clearance_check:
                    f_xy, seg_sep = compose_clearance(p_xy, np.array([recovery[u][:2] for u in UAV_IDS]), f_xy,
                                                      [recovery[u][2] for u in UAV_IDS], seg_sep)
                stage = {u: np.array([f_xy[i][0], f_xy[i][1], recovery[u][2]]) for i, u in enumerate(UAV_IDS)}
                if seg_sep is not None:
                    joint_safety["min_recovery_segment_m"] = min(joint_safety["min_recovery_segment_m"], float(seg_sep))
                s15.command(backend, stage, yaws, True)
                commanded = {u: np.asarray(stage[u], float).copy() for u in UAV_IDS}
                positions = {u: np.asarray(q, float) for u, q in backend.measured_state().items()}
                note_measured_separation()
                moved = 0.0
                for u in UAV_IDS:
                    d = float(np.linalg.norm(positions[u] - previous[u]))
                    consumed[u] += d
                    moved += d
                    trajectory[u].append(positions[u][:2].round(2).tolist())
                extra += 1
                emit("recovery_leg", leg=k + extra, positions=positions, consumed_distance_m=dict(consumed), extra=True)
                if moved < 1e-6:
                    break
            joint_safety["recovery_extra_legs"] = extra
    final = positions
    recovered = all(float(np.linalg.norm(final[u][:2] - recovery[u][:2])) < pm.POSE_TOLERANCE_M for u in UAV_IDS)
    if not recovered and report["status"] not in ("JOINT_READBACK_ERROR", "JOINT_SEPARATION_VIOLATION"):
        report.update(status="EXECUTION_FAILURE", detail="recovery not confirmed")
    certificate = task_map.certificate()
    report["final"] = dict(
        consumed_distance_m={u: round(consumed[u], 1) for u in UAV_IDS},
        budget_per_uav_m=resources.per_uav_travel_budget_m, reserve_m=resources.reserve_m,
        within_budget=all(consumed[u] <= resources.per_uav_travel_budget_m for u in UAV_IDS),
        reserve_untouched=all(consumed[u] <= usable + 1e-6 for u in UAV_IDS),
        inferences=dict(inferences), inference_budget_per_uav=resources.per_uav_inference_budget,
        recovery_confirmed=recovered, trajectory=trajectory, n_replans=len(report["replans"]),
        certificate=certificate, retired=sorted(retired))
    report["frames"] = frames_log
    if c.joint_separation_m > 0:
        report["joint_safety"] = {k: (None if isinstance(v, float) and not np.isfinite(v) else v)
                                  for k, v in joint_safety.items()}
    report["acceptance"] = acceptance_016(report, c)
    emit("terminal", status=report["status"], detail=report.get("detail"), recovery_confirmed=recovered,
         consumed_distance_m=report["final"]["consumed_distance_m"], inferences=dict(inferences),
         certificate={k: v for k, v in certificate.items() if k != "state_counts"},
         state_counts=certificate["state_counts"])
    np.save(out_dir / "task_state_grid.npy", task_map.state_grid())
    np.save(out_dir / "task_n_obs.npy", task_map.n_obs)
    np.save(out_dir / "task_n_target.npy", task_map.n_target)
    np.save(out_dir / "task_n_elev.npy", task_map.n_elev)
    np.save(out_dir / "task_z_max.npy", task_map.z_max)
    if c.safety_trace and f64_log:
        np.save(out_dir / "positions_f64.npy", np.stack(f64_log))     # full precision, per step / recovery stage
    if c.record_below_plane:
        np.save(out_dir / "task_n_low.npy", task_map.n_low)
        np.save(out_dir / "task_n_low_target.npy", task_map.n_low_target)
    report["task_map_grid"] = dict(origin=task_map.origin.tolist(), cell_m=c.cell_m,
                                   rows=task_map.rows, cols=task_map.cols)
    report["perception_identity"] = getattr(provider, "identity", None)
    return report


def acceptance_016(report, c):
    """Planner-independent observation and safety acceptance of a finished run."""
    frames = report["frames"]
    if not frames:
        return dict(ok=False, reason="no valid captures")
    att = max(f["attitude_error_deg"] for f in frames)
    corner = max(f["corner_error_m"] for f in frames)
    clearance = min(f["clearance_m"] for f in frames)
    steps = report["steps"]
    max_step = max((float(np.linalg.norm(np.subtract(b["positions"][u], a["positions"][u])))
                    for a, b in zip(steps, steps[1:]) for u in UAV_IDS), default=0.0)
    safety_invalid = [e for e in report["invalid_captures"] if "clearance" in e["reasons"]]
    out = dict(
        attitude_error_deg_max=att, attitude_ok=att <= c.attitude_tolerance_deg,
        corner_error_m_max=corner, footprint_ok=corner <= s15.FOOTPRINT_CORNER_TOLERANCE_M,
        capture_step_m_max=max_step, cadence_ok=max_step <= report["declared"]["capture_spacing_m"] + 0.05,
        clearance_min_m=clearance, clearance_ok=clearance >= c.min_clearance_m and not safety_invalid,
        invalid_captures=len(report["invalid_captures"]),
        safety_events=len(report["safety_events"]),
    )
    out["ok"] = all(out[k] for k in ("attitude_ok", "footprint_ok", "cadence_ok", "clearance_ok"))
    return out


# --------------------------------------------------------------------------
# live entry
# --------------------------------------------------------------------------
def apply_draw(contract: Contract016, draw: int) -> Contract016:
    """The W4 start-pose perturbation `draw` (configs/development/w4/draws.json): a rigid lateral shift of the
    launch offsets and a launch chainage. Pure configuration; the same rule as w4_campaign.perturbed_contract,
    repeated here so that a live mission never imports the evaluator side."""
    draws = json.loads((ROOT / "configs/development/w4/draws.json").read_text())["draws"]
    d = next(x for x in draws if int(x["draw"]) == int(draw))
    base = pm.SPAWN_OFFSETS_M if contract.spawn_offsets_m is None else contract.spawn_offsets_m
    return dataclasses.replace(contract, spawn_offsets_m=tuple(float(o) + d["lateral_m"] for o in base),
                               spawn_chainage_m=float(d["chainage_m"]))


def run_live(args):
    from live_qualify import _water_worker_argv, _load_launch_helpers
    from semantic_uav_coverage.backend_contract import ResourceLedger
    from semantic_uav_coverage.projectairsim_render_settled import ProjectAirSimRenderSettledBackend

    global OUT_ROOT
    start = time.monotonic()
    helpers = _load_launch_helpers()
    admitted, available_mib, required_mib = helpers["check_prelaunch_admission"]()
    contract = CONTRACTS[args.contract](args.planner)
    if getattr(args, "draw", None) is not None:            # LIVE_HELDOUT_PROTOCOL_LH.md: perturbed start pose
        contract = apply_draw(contract, args.draw)
    if getattr(args, "scene", None):                       # a scene whose spawn origins equal the launch poses
        pm.SCENE_CONFIG = str(Path(args.scene).resolve().relative_to(ROOT))
    if getattr(args, "out_root", None):                    # raw outputs outside the repository
        OUT_ROOT = Path(args.out_root).resolve()
    out_dir = unique_run_dir(args.world_name, args.planner, contract.version)
    print(f"RUN_DIR {out_dir}", flush=True)
    report = dict(status="RUNNING", version=contract.version, planner=args.planner, span_m=args.span_m,
                  world=dict(prior=str(pm.PRIOR_PATH.relative_to(ROOT)), scene_config=pm.SCENE_CONFIG),
                  prelaunch=dict(admitted=admitted, available_mib=available_mib, required_mib=required_mib))
    if not admitted:
        report.update(status="EXECUTION_FAILURE", detail="prelaunch admission")
        return finish(report, out_dir, start)
    native = Path(os.environ["SURVEY_RENDERER_LOG"])
    while not (native.exists() and "Engine is initialized." in native.read_text(errors="replace")
               and helpers["port_open"](8990)):
        if time.monotonic() - start > pm.MAX_LIFETIME_SECONDS:
            report.update(status="EXECUTION_FAILURE", detail="renderer not ready")
            return finish(report, out_dir, start)
        time.sleep(2)
    ctx = pm.setup_mission(args.span_m)
    intr, extr = s15.camera_model()
    env = dict(os.environ, HF_HUB_OFFLINE="1", TRANSFORMERS_OFFLINE="1", PYTHONPATH=str(ROOT / "src"),
               SURVEY_WATER_CHECKPOINT=args.water_checkpoint)
    backend = provider = None
    try:
        backend = ProjectAirSimRenderSettledBackend(ROOT / pm.SCENE_CONFIG, UAV_IDS, intr, extr,
                                                    native_log_path=str(native))
        backend.ledger = ResourceLedger(ctx.contract.per_uav_travel_budget_m * len(UAV_IDS), 5000, 5000)
        backend.start()
        provider = pm.WorkerProvider("water", _water_worker_argv(), env, out_dir / "perception.log")
        report.update(run_016(ctx, backend, provider, out_dir, deadline=start + pm.MAX_LIFETIME_SECONDS,
                              contract=contract,
                              surface=SafetySurface.load(args.world_name)))
    except Exception as error:  # noqa: BLE001 -- recorded
        import traceback
        report.update(status="EXECUTION_FAILURE", error=f"{type(error).__name__}: {error}",
                      traceback=traceback.format_exc())
    finally:
        if provider is not None:
            provider.close()
        if backend is not None:
            try:
                backend.stop()
            except Exception:  # noqa: BLE001
                pass
    return finish(report, out_dir, start)


def unique_run_dir(world_name, planner, version=VERSION):
    base = (OUT_ROOTS[version] if OUT_ROOT == OUT_ROOTS[VERSION] else OUT_ROOT) / world_name
    base.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%dT%H%M%S")
    for k in range(100):
        path = base / f"{planner}_{stamp}_{os.getpid()}_{k}"
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise RuntimeError("could not create a unique run directory")


def finish(report, out_dir, start):
    report["evaluator_modules_imported"] = sorted(m for m in sys.modules if "evaluator_truth" in m)
    report["firewall_clean"] = report["evaluator_modules_imported"] == []
    report["wall_seconds"] = round(time.monotonic() - start, 2)
    (out_dir / "result.json").write_text(json.dumps(report, indent=1, default=str))
    print(json.dumps({k: v for k, v in report.items()
                      if k not in ("steps", "frames", "replans", "residual", "safety_events",
                                   "invalid_captures")}, indent=1, default=str))
    print(out_dir)
    ok = report["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
    return 0 if ok and report.get("firewall_clean") else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--span-m", type=float, default=450.0)
    parser.add_argument("--world", default=None)
    parser.add_argument("--planner", choices=PLANNERS + SWEEP_PLANNERS, default="frontier_only")
    parser.add_argument("--contract", choices=sorted(CONTRACTS), default="017")
    parser.add_argument("--water-checkpoint", default=os.environ.get("SURVEY_WATER_CHECKPOINT", ""))
    parser.add_argument("--draw", type=int, default=None, help="W4 start-pose draw applied to the contract")
    parser.add_argument("--scene", default=None, help="scene configuration overriding the world descriptor's")
    parser.add_argument("--out-root", default=None, help="directory for the run (default: the world's out_root)")
    args = parser.parse_args()
    args.world_name = "ounasjoki"
    if args.world:
        args.world_name = pm.apply_world(args.world)["name"].split("_")[0]
    if not args.water_checkpoint:
        raise SystemExit("--water-checkpoint (or SURVEY_WATER_CHECKPOINT) is required")
    return run_live(args)


if __name__ == "__main__":
    raise SystemExit(main())
