"""C6a: pose-error tolerance of the delivered map and the certificate (offline engine, CPU).

Protocol: docs/research/survey/POSE_ERROR_PROTOCOL_C6A.md. World-side model: the
mission believes pose p; the camera truly is at p + e with yaw error dpsi. On the flat offline
world the mission's projected ground point x then shows the world at

    x_true = R(dpsi) (x - xbar) + xbar + e,      xbar = centre of the frame's ground points,
    e = b_u + n,  b_u ~ N(0, sigma_b^2 I) per UAV per run,  n ~ N(0, sigma_n^2 I) per capture,
    sigma_b = sigma_n = sigma / sqrt(2)  (total per-axis SD sigma),  dpsi ~ N(0, sigma_yaw^2).

`PoseErrorWater` wraps the renderer's water callable, which the offline backend calls once per
UAV capture in fleet order; the mission never sees the error. Units: metres, degrees.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for sub in ("src", "tools/map_assisted", "tools/map_assisted"):
    sys.path.insert(0, str(ROOT / sub))
import offline_mission_sim as sim  # noqa: E402
import mission_context as pm  # noqa: E402
import survey_mission as s16  # noqa: E402
import w4_campaign as w4  # noqa: E402

LEVELS = {"L1": (0.5, 1.0), "L2": (1.0, 2.0), "L3": (2.0, 5.0)}
SEEDS = (20261101, 20261102, 20261103, 20261104, 20261105)


class PoseErrorWater:
    """Water lookup as seen through a pose error (see the module docstring). Identity at sigma = 0."""

    def __init__(self, water, sigma_m, sigma_yaw_deg, seed, n_uavs=3):
        self.water, self.sigma_m, self.sigma_yaw = water, float(sigma_m), float(sigma_yaw_deg)
        self.n_uavs, self.k = int(n_uavs), 0
        self.rng = np.random.default_rng(int(seed))
        self.bias = self.rng.normal(0.0, self.sigma_m / np.sqrt(2.0), size=(self.n_uavs, 2))
        self.applied = []

    def transform(self, pts, e, dpsi_rad):
        pts = np.asarray(pts, float)
        centre = pts.mean(axis=0)
        c, s = np.cos(dpsi_rad), np.sin(dpsi_rad)
        rot = np.array([[c, -s], [s, c]])
        return (pts - centre) @ rot.T + centre + e

    def __call__(self, pts):
        if self.sigma_m == 0.0 and self.sigma_yaw == 0.0:
            return self.water(pts)
        u = self.k % self.n_uavs
        self.k += 1
        e = self.bias[u] + self.rng.normal(0.0, self.sigma_m / np.sqrt(2.0), size=2)
        dpsi = np.radians(self.rng.normal(0.0, self.sigma_yaw))
        self.applied.append((u, float(e[0]), float(e[1]), float(np.degrees(dpsi))))
        return self.water(self.transform(pts, e, dpsi))


def native_water(world):
    w = sim.select_world(world)
    raw = json.loads(pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    return sim.water_raster(w["p_task"], np.asarray(sel["origin_epsg3067"], float))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=ROOT / "runs" / "c6a-pose-error-001")   # raw outputs: never committed
    ap.add_argument("--worlds", nargs="*", default=["ounasjoki", "aurajoki", "lapuanjoki"])
    ap.add_argument("--contract", default="W1", help="contract key (frozen configuration: W1G)")
    args = ap.parse_args()
    if args.root.resolve().is_relative_to(ROOT):
        raise ValueError("raw outputs must be external")
    args.root.mkdir(parents=True, exist_ok=True)
    summary = args.root / "summary.json"
    rows = json.loads(summary.read_text()) if summary.exists() else []
    done = {r["out"] for r in rows}
    cells = [("L0", 0.0, 0.0, 0)] + [(lv, s, y, seed) for lv, (s, y) in LEVELS.items() for seed in SEEDS]
    for world in args.worlds:
        for level, sigma, yaw, seed in cells:
            out = args.root / f"{world}_{level}_s{seed}"
            if str(out) in done:
                continue
            t0 = time.monotonic()
            water = PoseErrorWater(native_water(world), sigma, yaw, seed)
            sim.simulate_016(world, out, contract=s16.CONTRACTS[args.contract]("frontier_only"),
                             surface="world", water=water)
            row = dict(world=world, level=level, sigma_m=sigma, sigma_yaw_deg=yaw, seed=seed, out=str(out),
                       wall_s=round(time.monotonic() - t0, 1), captures_perturbed=len(water.applied))
            try:
                row.update(w4.score(out, world))
                import map_scoring_w2 as w2
                bl = w2.score_run(out, world, "band")["scores"]["bank_line_distance_m"] or {}
                row["bank_p90_m"], row["bank_median_m"] = bl.get("p90"), bl.get("median")
            except Exception as exc:  # recorded, never hidden
                row["score_error"] = repr(exc)
            rows.append(row)
            summary.write_text(json.dumps(rows, indent=1, default=str))
            keys = ("world", "level", "seed", "status", "complete", "observation_coverage", "map_iou", "bank_p90_m",
                    "fleet_distance_m", "captures")
            print(json.dumps({k: row.get(k) for k in keys}), flush=True)
    print("done")


if __name__ == "__main__":
    main()
