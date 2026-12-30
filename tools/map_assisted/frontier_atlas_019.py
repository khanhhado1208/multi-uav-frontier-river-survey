"""Post-018 frontier failure atlas and layer-by-layer causal diagnosis (offline, evaluator side).

Reads only the frozen GENERALIZATION-018 artifacts (task-map arrays, frame
poses, frozen SegFormer evidence, route and residual logs), the world build
inputs and the evaluator P_TASK. Nothing here is ever imported by a mission.

Depth images were not stored by the scored run. They are reconstructed by
ray-marching each frame's recorded pose over a "rendered surface" model:
  native water (P_TASK)   -> DEM water level (the rendered water surface)
  everything else         -> the modelled landscape (terrain_modeled, which
                             is deepened by up to 1.5 m inside every GIS
                             water polygon, rendered or not)
The model is validated against every frame's recorded below-plane fraction
(`depth_model_validation`), which the scored run did store.

    python tools/map_assisted/frontier_atlas_019.py --out DIR
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString, Point

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import mission_context as pm  # noqa: E402
import survey_mission as s16  # noqa: E402
import survey_evaluate as se  # noqa: E402
import mission_geometry as sm  # noqa: E402
import transfer_evaluate as te  # noqa: E402
from semantic_uav_coverage.spatial_task_map import (  # noqa: E402
    STATE_NAMES,
    SpatialTaskMap,
    TaskContract,
    label_components,
)

WORLD = ROOT / "configs/development/generalization_018/world_018.json"
RUN = ROOT / "results/analysis/SUCCESSOR-017/oulankajoki/frontier_only_20260916T195652_2120963_0"
INPUTS = ROOT / "results/analysis/GENERALIZATION-018/world/inputs_01"
P_TASK = ROOT / "results/analysis/GENERALIZATION-018/world/p_task_measure_01/P_TASK_3067.geojson"
SELECTION = ROOT / "results/analysis/GENERALIZATION-018/selection/selection_result.json"
PLANE_BAND_M = 1.5
STRIDE = 12


class RenderedSurface:
    """Height (m above z = 0) of the first surface a camera ray meets."""

    def __init__(self, water):
        inp = json.loads((INPUTS / "inputs.json").read_text())
        self.bounds = inp["bounds_epsg3067"]
        self.origin = np.asarray(inp["origin_epsg3067"], float)
        z0 = inp["origin_height_N2000_m"]
        self.size = inp["landscape_size"]
        self.step = (self.bounds[2] - self.bounds[0]) / (self.size - 1)
        self.bed = np.load(INPUTS / "terrain_modeled_N2000_m.npy") - z0
        self.dem = np.load(INPUTS / "dem_source_N2000_m.npy") - z0
        xs = np.linspace(self.bounds[0], self.bounds[2], self.size) - self.origin[0]
        ys = np.linspace(self.bounds[1], self.bounds[3], self.size) - self.origin[1]
        gx, gy = np.meshgrid(xs, ys)
        self.native = contains_xy(water, gx, gy)
        self.surface = np.where(self.native, np.maximum(self.dem, self.bed), self.bed)

    def index(self, x, y):
        i = np.clip(np.round((x + self.origin[0] - self.bounds[0]) / self.step).astype(int), 0, self.size - 1)
        j = np.clip(np.round((y + self.origin[1] - self.bounds[1]) / self.step).astype(int), 0, self.size - 1)
        return j, i

    def __call__(self, xy):
        xy = np.asarray(xy, float)
        j, i = self.index(xy[..., 0], xy[..., 1])
        return self.surface[j, i]

    def at(self, name, xy):
        xy = np.asarray(xy, float)
        j, i = self.index(xy[..., 0], xy[..., 1])
        return getattr(self, name)[j, i]


def ray_hits(surface, position, rotation, intr, extr, stride=STRIDE):
    """First-hit world points of the mission's sampled pixels (same pixel grid as project_with_depth)."""
    u = np.arange(0, intr.width_px, stride)
    v = np.arange(0, intr.height_px, stride)
    uu, vv = np.meshgrid(u, v)
    uu, vv = uu.ravel(), vv.ravel()
    rays = np.column_stack(((uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones(len(uu))))
    r_wc = rotation @ np.asarray(extr.rotation_body_from_camera, float)
    cam = position + rotation @ np.asarray(extr.translation_body_from_camera_m, float)
    dirs = rays @ r_wc.T
    ts = np.arange(10.0, 70.0, 0.05)
    pts = cam[None, None, :] + ts[None, :, None] * dirs[:, None, :]
    hit = pts[..., 2] <= surface(pts[..., :2])
    k = np.argmax(hit, axis=1)
    ok = hit.any(axis=1)
    return pts[np.arange(len(k)), k], ok, np.column_stack((uu, vv))


def load_map(prior):
    tm = SpatialTaskMap(np.asarray(prior.vertices_xy_m, float), np.asarray(prior.s_values_m, float),
                        TaskContract(450.0, 300.0, 2.0, 3))
    for name in ("n_obs", "n_target", "n_elev", "z_max"):
        setattr(tm, name, np.load(RUN / f"task_{name}.npy"))
    return tm


def neighbours(mask_fn, rr, cc, shape):
    out = set()
    for r, c in zip(rr, cc):
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                a, b = r + dr, c + dc
                if 0 <= a < shape[0] and 0 <= b < shape[1] and mask_fn(a, b):
                    out.add((a, b))
    return sorted(out)


def attempts_from_log(report):
    """Viewpoint arrivals (the mission's `attempts`): assigned goal reached within 0.5 m."""
    steps = {s["step"]: s for s in report["steps"]}
    out = []
    for entry in report["residual"]:
        k = entry["step"]
        if k not in steps:
            continue
        for u, xyz in entry["assigned"].items():
            pos = np.asarray(steps[k]["positions"][u], float)
            if np.linalg.norm(pos - np.asarray(xyz, float)) < 0.5:
                out.append(dict(step=k, uav=u, xyz=xyz))
    uniq = {}
    for a in out:
        uniq.setdefault((a["step"], a["uav"]), a)
    return list(uniq.values())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    pm.apply_world(WORLD)
    ctx = pm.setup_mission(450.0)
    prior, geometry = ctx.prior, ctx.geometry
    report = json.loads((RUN / "result.json").read_text())
    inp = json.loads((INPUTS / "inputs.json").read_text())
    origin = np.asarray(inp["origin_epsg3067"], float)
    water = te.load_p_task(P_TASK, origin)
    gis_water = te.load_p_task(INPUTS / "water_3067.geojson", origin)
    surface = RenderedSurface(water)
    intr, extr = sm.camera_model()
    c = s16.contract_017()
    tm = load_map(prior)
    cert = tm.certificate()
    assert cert["frontier_cells"] == report["final"]["certificate"]["frontier_cells"]
    frontier = tm.frontier()
    clusters = tm.frontier_clusters(frontier)
    unobserved = (~tm.seen()) & tm.region
    grid = tm.state_grid()

    # --- depth-model validation against the recorded per-frame below-plane fraction
    frames = report["frames"]
    hits = []
    rec, pred = [], []
    for f in frames:
        rot = np.asarray(f["rotation"], float)
        pos = np.asarray(f["position"], float)
        pts, ok, uv = ray_hits(surface, pos, rot, intr, extr)
        hits.append((pts, ok, uv))
        rec.append(f["low_fraction"])
        pred.append(float((pts[ok, 2] < -PLANE_BAND_M).mean()))
    rec, pred = np.asarray(rec), np.asarray(pred)
    validation = dict(frames=len(frames), recorded_low_mean=float(rec.mean()), predicted_low_mean=float(pred.mean()),
                      pearson_r=float(np.corrcoef(rec, pred)[0, 1]), mae=float(np.abs(rec - pred).mean()),
                      frames_low_recorded=int((rec > 0.01).sum()), frames_low_predicted=int((pred > 0.01).sum()),
                      frames_low_both=int(((rec > 0.01) & (pred > 0.01)).sum()))

    # per-cell reconstructed sample classes (all frames)
    low_hits = np.zeros((tm.rows, tm.cols), np.int32)
    plane_hits = np.zeros((tm.rows, tm.cols), np.int32)
    elev_hits = np.zeros((tm.rows, tm.cols), np.int32)
    evidence_at_low = {}
    per_frame_cells = []
    for f, (pts, ok, uv) in zip(frames, hits):
        ev = np.load(RUN / f["evidence"])
        cells = {}
        for cls, m in (("low", ok & (pts[:, 2] < -PLANE_BAND_M)),
                       ("plane", ok & (np.abs(pts[:, 2]) <= PLANE_BAND_M)),
                       ("elev", ok & (pts[:, 2] > PLANE_BAND_M))):
            col = np.floor((pts[m, 0] - tm.origin[0]) / 2.0).astype(int)
            row = np.floor((pts[m, 1] - tm.origin[1]) / 2.0).astype(int)
            inside = (row >= 0) & (row < tm.rows) & (col >= 0) & (col < tm.cols)
            arr = dict(low=low_hits, plane=plane_hits, elev=elev_hits)[cls]
            np.add.at(arr, (row[inside], col[inside]), 1)
            cells[cls] = (row[inside], col[inside], uv[m][inside])
            if cls == "low":
                for r_, c_, (u_, v_) in zip(row[inside], col[inside], uv[m][inside]):
                    evidence_at_low.setdefault((int(r_), int(c_)), []).append(
                        dict(step=f["step"], uav=f["uav"], evidence=float(ev[v_, u_]),
                             edge_px=int(min(u_, v_, intr.width_px - 1 - u_, intr.height_px - 1 - v_))))
        per_frame_cells.append(cells)

    # region-level consistency: the reconstructed "never plane/elevated" cells vs the frozen UNOBSERVED cells
    recon_unseen = tm.region & (plane_hits == 0) & (elev_hits == 0)
    agreement = dict(frozen_unobserved=int(unobserved.sum()), reconstructed_unseen=int(recon_unseen.sum()),
                     both=int((unobserved & recon_unseen).sum()))

    attempts = attempts_from_log(report)
    proposed, unreachable = s16.safe_viewpoints(tm, prior, geometry, prior.altitude_m,
                                                [("frontier", cl) for cl in clusters
                                                 if len(cl[0]) >= c.min_frontier_cells], c,
                                                s16.SafetySurface.load("oulankajoki"))
    last = report["steps"][-1]
    usable = report["declared"]["usable_m"]
    remaining = {u: round(usable - v, 1) for u, v in last["consumed_distance_m"].items()}
    cl_line = LineString(prior.vertices_xy_m)
    stem = json.loads(SELECTION.read_text())["selected"]["stem_geometry_epsg3067"]

    atlas = []
    for k, (rr, cc) in enumerate(clusters):
        pts_c = tm.centres[rr, cc]
        centre = pts_c.mean(axis=0)
        nb = neighbours(lambda a, b: True, rr, cc, grid.shape)
        nb_states = {}
        for a, b in nb:
            if (a, b) in set(zip(rr.tolist(), cc.tolist())):
                continue
            name = STATE_NAMES[int(grid[a, b])]
            nb_states[name] = nb_states.get(name, 0) + 1
        un = neighbours(lambda a, b: bool(unobserved[a, b]), rr, cc, grid.shape)
        un_xy = np.array([tm.centres[a, b] for a, b in un])
        un_info = []
        for (a, b), xy in zip(un, un_xy):
            un_info.append(dict(
                cell=[int(a), int(b)], xy=np.round(xy, 1).tolist(),
                chainage_m=round(float(tm.chainage[a, b]), 1), offset_m=round(float(tm.offset[a, b]), 1),
                in_gis_water=bool(gis_water.contains(Point(xy))), in_p_task=bool(water.contains(Point(xy))),
                rendered_surface_z_m=round(float(surface(xy)), 2), landscape_z_m=round(float(surface.at("bed", xy)), 2),
                dem_z_m=round(float(surface.at("dem", xy)), 2),
                reconstructed_samples=dict(low=int(low_hits[a, b]), plane=int(plane_hits[a, b]),
                                           elevated=int(elev_hits[a, b])),
                evidence_at_low_samples=evidence_at_low.get((int(a), int(b)), [])[:12]))
        viewed_by = []
        for f, cells in zip(frames, per_frame_cells):
            r_, c_, _ = cells["low"]
            n = sum(1 for a, b in un if np.any((r_ == a) & (c_ == b)))
            if n:
                viewed_by.append(dict(step=f["step"], uav=f["uav"], position=np.round(f["position"], 2).tolist(),
                                      yaw_deg=round(f["commanded_yaw_deg"], 1),
                                      footprint=np.round(sm.image_corners_world(
                                          intr, extr, np.asarray(f["position"]),
                                          se.nearest_rotation(f["rotation"])), 1).tolist(),
                                      unobserved_cells_hit_below_plane=n,
                                      frame_low_fraction=f["low_fraction"],
                                      frame_plane_fraction=f["plane_fraction"],
                                      measured_clearance_m=f["clearance_m"],
                                      nearest_depth_m=f["nearest_depth_m"]))
        vps = []
        for v in proposed:
            vr, vc = v.cells
            if np.any(np.isin(vr * 10000 + vc, rr * 10000 + cc)):
                clearance, _ = s16.predicted_clearance(tm, v.xyz, c, s16.SafetySurface.load("oulankajoki"))
                arrivals = [a for a in attempts if np.linalg.norm(np.asarray(a["xyz"][:2]) - v.xyz[:2]) < 5.0]
                vps.append(dict(xyz=np.round(v.xyz, 2).tolist(), yaw_deg=round(float(np.degrees(v.yaw)), 1),
                                predicted_clearance_m=None if clearance is None else round(clearance, 2),
                                attempts=len(arrivals), attempt_steps=[(a["step"], a["uav"]) for a in arrivals],
                                excluded_by_attempt_cap=len(arrivals) >= c.max_viewpoint_attempts))
        atlas.append(dict(
            cluster=k, cells=int(len(rr)), significant=bool(len(rr) >= c.min_frontier_cells),
            centre_xy=np.round(centre, 1).tolist(), centre_epsg3067=np.round(centre + origin, 1).tolist(),
            chainage_m=[round(float(tm.chainage[rr, cc].min()), 1), round(float(tm.chainage[rr, cc].max()), 1)],
            offset_m=[round(float(tm.offset[rr, cc].min()), 1), round(float(tm.offset[rr, cc].max()), 1)],
            distance_to_centreline_m=round(float(cl_line.distance(Point(centre))), 1),
            semantic_state="OBSERVED_TARGET (task-component frontier)",
            n_obs=[int(x) for x in tm.n_obs[rr, cc]], n_target=[int(x) for x in tm.n_target[rr, cc]],
            frontier_cells_in_p_task=int(sum(water.contains(Point(q)) for q in pts_c)),
            neighbour_states=nb_states, unobserved_neighbours=un_info,
            frames_viewing_unobserved_neighbours=viewed_by,
            viewpoints_proposed_now=vps,
            abandonment=dict(terminal_step=last["step"], remaining_usable_m=remaining,
                             inferences=report["final"]["inferences"],
                             reason="all proposed viewpoints reached the 2-attempt cap (owed_viewpoints = 0)")))

    # layer answers
    all_un = [u for a in atlas for u in a["unobserved_neighbours"]]
    layers = dict(
        A_task_relevance=dict(
            unobserved_neighbours=len(all_un),
            in_p_task=sum(u["in_p_task"] for u in all_un),
            in_gis_water_not_rendered=sum(u["in_gis_water"] and not u["in_p_task"] for u in all_un),
            landscape_below_minus_1p5=sum(u["landscape_z_m"] < -PLANE_BAND_M for u in all_un),
            frontier_cells_in_p_task=sum(a["frontier_cells_in_p_task"] for a in atlas),
            frontier_cells=sum(a["cells"] for a in atlas)),
        B_observability=dict(
            unobserved_neighbours_hit_by_some_frame=sum(sum(u["reconstructed_samples"].values()) > 0 for u in all_un),
            only_below_plane_hits=sum(u["reconstructed_samples"]["low"] > 0 and u["reconstructed_samples"]["plane"] == 0
                                      and u["reconstructed_samples"]["elevated"] == 0 for u in all_un)),
        C_safety=dict(predicted_safety_rejections=len(report["safety_events"]),
                      unreachable_owed_cells=report.get("unreachable_owed_cells"),
                      invalid_captures=len(report["invalid_captures"]),
                      min_measured_clearance_m=min(f["clearance_m"] for f in frames)),
        D_projection=dict(rule="samples with z < -1.5 m are discarded and leave no cell state",
                          depth_model_validation=validation, region_unseen_agreement=agreement),
        E_perception=dict(
            low_sample_evidence_n=sum(len(v) for v in evidence_at_low.values()),
            low_sample_evidence_water_share=float(np.mean([e["evidence"] > 0.5 for v in evidence_at_low.values()
                                                           for e in v])) if evidence_at_low else None),
    )
    out = dict(status="POST-HOC DIAGNOSTIC ONLY (GENERALIZATION-018 classification unchanged)",
               run=str(RUN.relative_to(ROOT)), certificate=cert, clusters=atlas, layers=layers,
               stem_geometry_source=str(SELECTION.relative_to(ROOT)), stem_present=bool(stem))
    (args.out / "FRONTIER_FAILURE_ATLAS_019.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(dict(layers=layers, clusters=[(a["cluster"], a["cells"], a["chainage_m"], a["offset_m"],
                                                    len(a["unobserved_neighbours"]), len(a["viewpoints_proposed_now"]),
                                                    [v["attempts"] for v in a["viewpoints_proposed_now"]])
                                                   for a in atlas]), indent=1))


if __name__ == "__main__":
    main()
