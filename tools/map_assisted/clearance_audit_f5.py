"""F5: post-hoc terrain/canopy clearance audit of every executed path (review panel, theory lens).

The W1 joint filter projects targets onto buffered Voronoi cells and the yield rule substitutes
targets; neither re-runs `safe_step`, so separation and clearance are two guarantees that are not
composed by construction. This audit measures, for stored runs, the clearance actually flown:

    clearance(x) = z_survey - max( surface.max_within(x, r_s), max measured z in the final task map
                                   within r_s of x )

sampled every 2 m along each UAV's recorded trajectory (router waypoints included), with r_s the
contract's safety radius. The measured heights come from the run's final `task_z_max.npy` (a superset
of what was known during flight, so this is conservative). Reported against the contract's
min_clearance_m and min_clearance_m + prediction_margin_m.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import survey_mission as s16  # noqa: E402

STEP_M = 2.0


def run_clearance(run: Path, surface, step_m: float = STEP_M, include_launch: bool = False) -> dict:
    r = json.loads((run / "result.json").read_text())
    c = r["contract"]
    radius = float(c["safety_radius_m"])
    z = min(p[2] for s in r["steps"] for p in s["positions"].values())
    grid = r["task_map_grid"]
    zmax = np.load(run / "task_z_max.npy") if (run / "task_z_max.npy").exists() else None
    origin, cell = np.asarray(grid["origin"], float), float(grid["cell_m"])
    k = int(np.ceil(radius / cell))
    worst, unknown, samples = np.inf, 0, 0

    def point_clearance(x):
        heights = []
        prior = surface.max_within(x, radius) if surface is not None else None
        if prior is not None:
            heights.append(prior)
        if zmax is not None:
            col, row = int((x[0] - origin[0]) // cell), int((x[1] - origin[1]) // cell)
            win = zmax[max(0, row - k):row + k + 1, max(0, col - k):col + k + 1]
            win = win[np.isfinite(win)]
            if win.size:
                heights.append(float(win.max()))
        return None if not heights else z - max(heights)

    def segment_min(a, b):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step_m)))
        values = [point_clearance(a + t * (b - a)) for t in np.linspace(0.0, 1.0, n + 1)]
        values = [v for v in values if v is not None]
        return min(values) if values else None
    skip = set(r.get("launch_guard", {}).get("not_launched", []))     # F10: never took off
    for uav, path in r["final"]["trajectory"].items():
        if uav in skip:
            continue
        pts = np.asarray(path, float)[:, :2]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / step_m)))
            for t in np.linspace(0.0, 1.0, n + 1):
                x = a + t * (b - a)
                samples += 1
                heights = []
                prior = surface.max_within(x, radius) if surface is not None else None
                if prior is not None:
                    heights.append(prior)
                if zmax is not None:
                    col, row = int((x[0] - origin[0]) // cell), int((x[1] - origin[1]) // cell)
                    win = zmax[max(0, row - k):row + k + 1, max(0, col - k):col + k + 1]
                    win = win[np.isfinite(win)]
                    if win.size:
                        heights.append(float(win.max()))
                if not heights:
                    unknown += 1
                    continue
                worst = min(worst, z - max(heights))
    out = dict(run=str(run), status=r["status"], samples=samples, unknown=unknown, not_launched=sorted(skip),
               min_clearance_m=None if not np.isfinite(worst) else round(float(worst), 3),
               below_min=bool(np.isfinite(worst) and worst < c["min_clearance_m"]),
               below_margin=bool(np.isfinite(worst) and worst < c["min_clearance_m"] + c["prediction_margin_m"]))
    if include_launch:
        # AC-1 (SAFETY_CLOSURE_PROTOCOL_F11.md): A placement poses, B flown launch-guard moves, C mission (above).
        guard = r.get("launch_guard") or {}
        nominal = guard.get("nominal_positions") or {}
        moved = {m["uav"]: m for m in guard.get("moves", [])}
        placement, flights = {}, {}
        for uav, path in r["final"]["trajectory"].items():
            start = np.asarray(path[0], float)[:2]
            site = np.asarray(nominal[uav], float)[:2] if uav in nominal and not guard.get("relocated") else start
            placement[uav] = point_clearance(site)
            if (uav in moved and moved[uav].get("moved_m") and not guard.get("relocated")
                    and uav not in skip):
                flights[uav] = segment_min(site, start)
        margin = c["min_clearance_m"] + c["prediction_margin_m"]
        flown = [v for v in flights.values() if v is not None]
        out.update(placement_clearance_m={u: None if v is None else round(v, 3) for u, v in placement.items()},
                   placement_below_margin=sorted(u for u, v in placement.items() if v is not None and v < margin),
                   guard_flight_min_m=round(min(flown), 3) if flown else None,
                   guard_flight_below_margin=bool(flown and min(flown) < margin),
                   guard_flight_below_min=bool(flown and min(flown) < c["min_clearance_m"]))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--summaries", nargs="+", type=Path, required=True, help="campaign summary.json files")
    ap.add_argument("--arms", nargs="*", default=None, help="only these arms")
    ap.add_argument("--step-m", type=float, default=STEP_M, help="sampling step along paths (F10: 0.5)")
    ap.add_argument("--include-launch", action="store_true",
                    help="AC-1: also report placement poses (A) and flown launch-guard moves (B)")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    surfaces, rows = {}, []
    for summary in args.summaries:
        for row in json.loads(summary.read_text()):
            if args.arms and row["arm"] not in args.arms:
                continue
            world = row["world"]
            if world not in surfaces:
                try:
                    surfaces[world] = s16.SafetySurface.load(world)
                except FileNotFoundError:
                    surfaces[world] = None
            run_dir = row.get("out") or row["run_dir"]       # campaign drivers name the run directory either way
            res = run_clearance(Path(run_dir), surfaces[world], args.step_m, args.include_launch)
            res.update(world=world, arm=row["arm"], stratum=row.get("stratum"), draw=row.get("draw"))
            rows.append(res)
    known = [x["min_clearance_m"] for x in rows if x["min_clearance_m"] is not None]
    report = dict(runs=len(rows), min_clearance_m=min(known) if known else None,
                  below_min=sum(x["below_min"] for x in rows), below_margin=sum(x["below_margin"] for x in rows),
                  unknown_samples=sum(x["unknown"] for x in rows), rows=rows)
    if args.include_launch:
        flights = [x["guard_flight_min_m"] for x in rows if x.get("guard_flight_min_m") is not None]
        report.update(ac1=dict(
            placement_runs_below_margin=sum(bool(x["placement_below_margin"]) for x in rows),
            placement_uavs_below_margin=sum(len(x["placement_below_margin"]) for x in rows),
            guard_flight_runs=len(flights), guard_flight_min_m=min(flights) if flights else None,
            guard_flight_runs_below_margin=sum(x["guard_flight_below_margin"] for x in rows),
            guard_flight_runs_below_min=sum(x["guard_flight_below_min"] for x in rows)))
    args.out.write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "rows"}))


if __name__ == "__main__":
    main()
