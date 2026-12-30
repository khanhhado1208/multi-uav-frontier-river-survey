"""Independent evaluator for successor runs (evaluator side; never imported by a mission).

Uses each admitted capture's recorded position and measured rotation, the
world's native P_TASK, and the same span-truth definition as
HELD_OUT_TRANSFER_PROTOCOL.md section 5.

Frozen engineering acceptance (COVERAGE_CORRECT_SUCCESSOR_BASELINE):
  E1  terminal status TASK_COMPLETE_UNDER_DECLARED_CONTRACT, recovery
      confirmed, every UAV within budget with the reserve untouched,
      evaluator firewall clean
  E2  truth-water coverage by the admitted capture footprints >= 0.99
      (the evaluator agrees with the declared completion)
  E3  execution geometry: attitude error <= 0.5 deg, footprint corner error
      <= 1.0 m, along-track overlap >= declared overlap - 0.02, and
      measured clearance >= 2 m in every admitted image
  E4  perception: per-frame IoU median >= 0.80 (reported for oracle runs too)

    python tools/map_assisted/survey_evaluate.py RUN_DIR --world W --p-task P
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from shapely import contains_xy
from shapely.geometry import Polygon
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import mission_context as pm  # noqa: E402
import mission_geometry as sm  # noqa: E402
import transfer_evaluate as te  # noqa: E402
from semantic_uav_coverage.observations import UAVState  # noqa: E402
from semantic_uav_coverage.projection import PixelSampling, project_semantic_relevance  # noqa: E402

E2_MIN = 0.99
E4_MIN = 0.80


def nearest_rotation(m):
    u, _, vt = np.linalg.svd(np.asarray(m, float))
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vt
    return r


def evaluate(run_dir: Path, p_task: Path) -> dict:
    report = json.loads((run_dir / "result.json").read_text())
    ctx = pm.setup_mission(float(report.get("span_m", 450.0)))
    raw = json.loads(pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    water = te.load_p_task(p_task, sel["origin_epsg3067"])
    truth = te.span_truth_water(water, ctx.prior, float(report.get("span_m", 450.0)))
    intr, extr = sm.camera_model()
    frames = report.get("frames", [])
    polys, ious = [], []
    for f in frames:
        rot = nearest_rotation(f["rotation"])
        pos = np.asarray(f["position"], float)
        polys.append(Polygon(sm.image_corners_world(intr, extr, pos, rot)))
        ev_path = run_dir / f["evidence"]
        if ev_path.exists():
            ev = np.load(ev_path)
            pts = project_semantic_relevance(np.ones((intr.height_px, intr.width_px), np.float32), intr, extr,
                                             UAVState("e", pos, rot, 0.0), 0.0,
                                             PixelSampling(stride_u=8, stride_v=8))
            u = pts.pixel_uv[:, 0].astype(int)
            v = pts.pixel_uv[:, 1].astype(int)
            pred = ev[v, u] > 0.5
            gt = contains_xy(water, pts.world_points_m[:, 0], pts.world_points_m[:, 1])
            union = np.logical_or(pred, gt).sum()
            ious.append(1.0 if union == 0 else float(np.logical_and(pred, gt).sum() / union))
    seen = unary_union(polys) if polys else Polygon()
    coverage = float(truth.intersection(seen).area / truth.area) if truth.area else None
    missed = truth.difference(seen)
    final = report.get("final", {})
    geom = report.get("geometry_acceptance") or report.get("acceptance", {})
    e1 = dict(
        status=report.get("status"),
        recovery_confirmed=final.get("recovery_confirmed"),
        within_budget=final.get("within_budget"),
        reserve_untouched=final.get("reserve_untouched"),
        firewall_clean=report.get("firewall_clean"),
    )
    e1["ok"] = (e1["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
                and all(e1[k] for k in ("recovery_confirmed", "within_budget", "reserve_untouched", "firewall_clean")))
    e2 = dict(truth_water_m2=round(truth.area, 1), coverage=coverage, missed_m2=round(missed.area, 1),
              declared_task_area_m2=final.get("certificate", {}).get("task_area_m2"),
              ok=coverage is not None and coverage >= E2_MIN)
    if "acceptance" in report:   # SUCCESSOR-016: planner-independent contract
        e3 = dict(geom, ok=bool(geom.get("ok")))
    else:
        e3 = dict(geom, ok=bool(geom.get("attitude_ok") and geom.get("footprint_ok")
                                and geom.get("overlap_ok") and geom.get("clearance_ok")))
    e4 = dict(n=len(ious), median=float(np.median(ious)) if ious else None,
              p10=float(np.percentile(ious, 10)) if ious else None)
    e4["ok"] = e4["median"] is not None and e4["median"] >= E4_MIN
    fleet = final.get("consumed_distance_m", {})
    return dict(
        run_dir=str(run_dir), version=report.get("version"), p_task=str(p_task),
        E1=e1, E2=e2, E3=e3, E4=e4,
        resources=dict(consumed_distance_m=fleet, fleet_distance_m=round(sum(fleet.values()), 1),
                       inferences=final.get("inferences"), steps=len(report.get("steps", [])),
                       replans=len(report.get("replans", [])),
                       lane_phase_end_step=report.get("lane_phase_end_step")),
        certificate=final.get("certificate"),
        accepted=bool(e1["ok"] and e2["ok"] and e3["ok"] and e4["ok"]),
    )


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run_dir", type=Path)
    p.add_argument("--world", default=None)
    p.add_argument("--p-task", type=Path, required=True)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args()
    if args.world:
        pm.apply_world(args.world)
    result = evaluate(args.run_dir, args.p_task)
    (args.out or args.run_dir / "successor_evaluation.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))
    return 0 if result["accepted"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
