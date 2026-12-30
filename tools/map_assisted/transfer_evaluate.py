"""Offline evaluator for a progressive mission: HELD_OUT_TRANSFER_PROTOCOL.md §5-7.

Evaluator side only. It reads a finished run directory (result.json, frames,
evidence arrays), the world's prior and the native P_TASK footprint, and
computes T1-T8 plus the frozen classification. Nothing here is imported by
the mission.

Self-check (run before any metric is trusted): the camera footprints
re-projected from the recorded capture poses must reproduce the mission's own
final observed-cell map (`cycleNNN_map_observed.npy`), which pins the pose
and rotation assumption (identity rotation, as flown).

    python tools/map_assisted/transfer_evaluate.py RUN_DIR \
        [--world DESCRIPTOR] [--p-task P_TASK_3067.geojson] [--out result.json]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString, MultiPoint, Point, shape
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import mission_context as pm  # noqa: E402
from semantic_uav_coverage.corridor_workload import lanes_required  # noqa: E402
from semantic_uav_coverage.observations import (  # noqa: E402
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (  # noqa: E402
    PixelSampling,
    project_semantic_relevance,
)

OUNASJOKI_P_TASK = (
    ROOT / "results/analysis/CORRIDOR-SCREEN-007/footprint_task_measure_01/P_TASK_3067.geojson"
)
RAY_STEP_M = 0.5
RAY_LIMIT_M = 400.0
SPAN_BUFFER_M = 300.0
IOU_STRIDE = 8
T2_PASS, T2_PARTIAL, T3_PASS, T7_PASS = 0.95, 0.80, 0.90, 0.80


def load_p_task(path: Path, origin) -> object:
    raw = json.loads(path.read_text())
    geom = shape(raw["geometry"] if raw.get("type") == "Feature" else
                 raw["features"][0]["geometry"] if raw.get("type") == "FeatureCollection" else raw)
    from shapely.affinity import translate
    return translate(geom, -origin[0], -origin[1]).buffer(0)


def ray_exit(water, start, direction):
    """Distance from `start` along `direction` to the first point outside water."""
    for k in range(1, int(RAY_LIMIT_M / RAY_STEP_M) + 1):
        p = start + k * RAY_STEP_M * direction
        if not contains_xy(water, p[0], p[1]):
            return (k - 0.5) * RAY_STEP_M
    return RAY_LIMIT_M


def truth_width(water, prior, s):
    c = prior.point_at_s(s)
    n = prior.normal_at_s(s)
    if contains_xy(water, c[0], c[1]):
        left, right = ray_exit(water, c, n), ray_exit(water, c, -n)
        return left + right, dict(left_m=left, right_m=right, centre_in_water=True)
    # nearest component crossed by the normal
    for k in range(1, int(RAY_LIMIT_M / RAY_STEP_M) + 1):
        for sign in (1.0, -1.0):
            p = c + sign * k * RAY_STEP_M * n
            if contains_xy(water, p[0], p[1]):
                far = ray_exit(water, p, sign * n)
                return far, dict(entry_offset_m=sign * k * RAY_STEP_M, centre_in_water=False)
    return 0.0, dict(centre_in_water=False, no_water_within_m=RAY_LIMIT_M)


def span_truth_water(water, prior, span_m):
    section = LineString([prior.point_at_s(s) for s in np.linspace(0, span_m, 91)])
    band = section.buffer(SPAN_BUFFER_M, cap_style="flat")
    parts = list(water.geoms) if hasattr(water, "geoms") else [water]
    touching = [p for p in parts if p.intersects(section)]
    if not touching:
        touching = [min(parts, key=lambda p: p.distance(section))]
    return unary_union(touching).intersection(band)


def frame_points(intrinsics, extrinsics, xyz, stride):
    ones = np.ones((intrinsics.height_px, intrinsics.width_px), dtype=np.float32)
    samples = project_semantic_relevance(
        ones, intrinsics, extrinsics, UAVState("q", np.asarray(xyz, float), np.eye(3), 0.0),
        0.0, PixelSampling(stride_u=stride, stride_v=stride))
    return samples


def evaluate(run_dir: Path, p_task_path: Path) -> dict:
    report = json.loads((run_dir / "result.json").read_text())
    span_m = float(report.get("span_m", 450.0))
    ctx = pm.setup_mission(span_m)
    prior = ctx.prior
    raw = json.loads(pm.PRIOR_PATH.read_text())
    origin = raw["hado_local_frame"]["origin_epsg3067"]
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    world_origin = sel["origin_epsg3067"]
    water = load_p_task(p_task_path, world_origin)
    calib = json.loads(pm.CAMERA_PATH.read_text())
    intrinsics = CameraIntrinsics(**calib["intrinsics"])
    extrinsics = CameraExtrinsics(calib["rotation_body_from_camera"],
                                  calib["translation_body_from_camera_m"])
    cycles = report.get("cycles", [])

    # ---- self-check: reproduce the mission's observed-cell map
    grid = pm.build_grid(prior, prior.length_m, pm.SENSING_GRID_RESOLUTION_M)
    self_check = None
    if cycles:
        last = cycles[-1]["cycle"]
        snap = run_dir / f"cycle{last:03d}_map_observed.npy"
        if snap.exists():
            observed = np.load(snap)
            mine = np.zeros_like(observed)
            for c in cycles:
                for f in c["frames"]:
                    pts = frame_points(intrinsics, extrinsics, c["positions"][f["uav"]], pm.PIXEL_STRIDE)
                    for x, y in pts.world_points_m[:, :2]:
                        cell = grid.world_to_cell(float(x), float(y))
                        if cell is not None:
                            mine[cell] = True
            inter = np.logical_and(mine, observed).sum()
            self_check = dict(mission_cells=int(observed.sum()), reprojected_cells=int(mine.sum()),
                              jaccard=float(inter / max(1, np.logical_or(mine, observed).sum())))

    # ---- truth per bin, final measurement per bin
    final_bins = {b["bin"]: b for b in cycles[-1]["bins"]} if cycles else {}
    bins = []
    for j in range(len(ctx.edges) - 1):
        s_mid = 0.5 * (ctx.edges[j] + ctx.edges[j + 1])
        w_true, detail = truth_width(water, prior, s_mid)
        true_lanes = int(lanes_required(w_true, prior_lane_spacing(ctx))) if w_true > 0 else 0
        fb = final_bins.get(j, {})
        w_meas = fb.get("width_m")
        meas_lanes = int(lanes_required(w_meas, prior_lane_spacing(ctx))) if w_meas else None
        bins.append(dict(bin=j, s_mid_m=s_mid, prior_lanes=int(ctx.prior_lanes[j]),
                         true_width_m=round(w_true, 2), true_lanes=true_lanes,
                         measured_width_m=w_meas, measured_lanes=meas_lanes,
                         final_status=fb.get("status"), truth_detail=detail))

    # ---- T2 coverage
    truth_span = span_truth_water(water, prior, span_m)
    footprints = []
    for c in cycles:
        for f in c["frames"]:
            pts = frame_points(intrinsics, extrinsics, c["positions"][f["uav"]], 16)
            footprints.append(MultiPoint(pts.world_points_m[:, :2]).convex_hull)
    covered = unary_union(footprints) if footprints else Point(0, 0).buffer(0)
    t2 = float(truth_span.intersection(covered).area / truth_span.area) if truth_span.area else None

    # ---- T7 perception IoU
    ious = []
    for c in cycles:
        for f in c["frames"]:
            ev_path = run_dir / f["evidence"]
            if not ev_path.exists():
                continue
            ev = np.load(ev_path)
            pts = frame_points(intrinsics, extrinsics, c["positions"][f["uav"]], IOU_STRIDE)
            u = pts.pixel_uv[:, 0].astype(int)
            v = pts.pixel_uv[:, 1].astype(int)
            pred = np.asarray(pm.PERCEPTION[report["perception"]]["rule"](ev[v, u]), bool)
            truth = contains_xy(water, pts.world_points_m[:, 0], pts.world_points_m[:, 1])
            union = np.logical_or(pred, truth).sum()
            ious.append(1.0 if union == 0 else float(np.logical_and(pred, truth).sum() / union))

    measured = [b for b in bins if b["measured_lanes"] is not None]
    need = [b for b in bins if b["true_lanes"] != b["prior_lanes"]]
    t3 = sum(b["measured_lanes"] == b["true_lanes"] for b in measured) / len(bins)
    errs = [abs(b["measured_width_m"] - b["true_width_m"]) for b in measured]
    t5 = (sum(b["measured_lanes"] == b["true_lanes"] for b in need) / len(need)) if need else None
    t6 = [b["bin"] for b in bins if b["true_lanes"] == b["prior_lanes"]
          and b["measured_lanes"] is not None and b["measured_lanes"] != b["true_lanes"]]
    final = report.get("final", {})
    budget = float(final.get("budget_per_uav_m", 2400.0))
    within = all(v <= budget + 1e-6 for v in final.get("consumed_distance_m", {}).values()) and bool(final)
    all_completed = bool(cycles) and all(b.get("status") == "COMPLETED" for b in cycles[-1]["bins"])
    contract_ok = "ExecutionContractError" not in str(report.get("error", ""))
    safety = contract_ok and bool(report.get("recovery_confirmed")) and within and bool(report.get("firewall_clean"))
    t1 = dict(status=report.get("status"), all_bins_completed=all_completed,
              recovery_confirmed=bool(report.get("recovery_confirmed")), within_budget=within,
              firewall_clean=bool(report.get("firewall_clean")), no_contract_violation=contract_ok,
              holds=safety and all_completed and report.get("status") == "MISSION_OBJECTIVE_COMPLETE")
    t7 = dict(n=len(ious), median=float(np.median(ious)) if ious else None,
              p10=float(np.percentile(ious, 10)) if ious else None)
    if (t1["holds"] and t2 is not None and t2 >= T2_PASS and t3 >= T3_PASS
            and (t5 is None or t5 == 1.0) and t7["median"] is not None and t7["median"] >= T7_PASS):
        label = "TRANSFER_PASS"
    elif safety and t2 is not None and t2 >= T2_PARTIAL:
        label = "PARTIAL_TRANSFER"
    else:
        label = "TRANSFER_FAIL"
    return dict(
        run_dir=str(run_dir), p_task=str(p_task_path), prior=str(pm.PRIOR_PATH.relative_to(ROOT)),
        prior_origin_epsg3067=origin, world_origin_epsg3067=world_origin,
        self_check=self_check,
        T1=t1,
        T2=dict(truth_water_m2=round(truth_span.area, 1), coverage=t2),
        T3=dict(lane_agreement=t3, bins=len(bins), measured=len(measured)),
        T4=dict(median_abs_width_error_m=float(np.median(errs)) if errs else None,
                max_abs_width_error_m=float(np.max(errs)) if errs else None),
        T5=dict(bins_needing_correction=[b["bin"] for b in need], recall=t5),
        T6=dict(false_correction_bins=t6),
        T7=t7,
        T8=dict(cycles=len(cycles), replans=len(report.get("replans", [])),
                consumed_distance_m=final.get("consumed_distance_m"),
                wall_seconds=report.get("wall_seconds")),
        classification=label,
        bins=bins,
    )


def prior_lane_spacing(ctx) -> float:
    return float(ctx.geometry.lane_spacing_m)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run_dir", type=Path)
    p.add_argument("--world", default=None)
    p.add_argument("--p-task", type=Path, default=OUNASJOKI_P_TASK)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args()
    if args.world:
        pm.apply_world(args.world)
    result = evaluate(args.run_dir, args.p_task)
    out = args.out or args.run_dir / "transfer_evaluation.json"
    out.write_text(json.dumps(result, indent=1))
    print(json.dumps({k: v for k, v in result.items() if k != "bins"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
