"""C9 GIS-only predictor of sweep sufficiency (REACH_BENCHMARK_PROTOCOL_C9.md).

For a reach, T is the truth water inside the evaluator's span band on the 2 m mission grid (the W2
scorer's own construction) and n(x) the distance of a cell centre from the GIS centreline over the
surveyed span (metres, mission frame). A sweep with lanes at offsets O and an across-track
half-footprint h = 44.5 m covers |n| <= max|O| + h, so

    f_out(a) = |{x in T : n(x) > a}| / |T|,   a = 44.5 m (S1), 74.5 m (S3)
    C        = number of 8-connected components of T with more than 25 cells

Prediction: a sweep certifies iff f_out(a) <= 0.005 and C == 1. Nothing here runs a mission.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage
from shapely import distance as shp_distance
from shapely import points as shp_points
from shapely.geometry import LineString

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import map_scoring_w2 as ms  # noqa: E402

HALF_FOOTPRINT_M = 44.5
SWEEP_REACH_M = {"S1": HALF_FOOTPRINT_M, "S3": 30.0 + HALF_FOOTPRINT_M}
F_OUT_MAX = 0.005
MIN_COMPONENT_CELLS = 25


def band_truth(world: str, span_m: float = 450.0, p_task: Path | None = None):
    """(truth grid, cell centres (rows, cols, 2), GIS centreline LineString) in the mission frame."""
    ms.sim.select_world(world)
    w = ms.sim.select_world(world)
    ctx = ms.pm.setup_mission(span_m)
    raw = json.loads(ms.pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    origin = np.asarray(sel["origin_epsg3067"], float)
    water_all = ms.te.load_p_task(p_task or w["p_task"], origin)
    band_water = ms.te.span_truth_water(water_all, ctx.prior, span_m)
    line = LineString([ctx.prior.point_at_s(x)[:2] for x in np.linspace(0.0, span_m, 181)])
    minx, miny, maxx, maxy = band_water.bounds
    cell = 2.0
    gx0, gy0 = np.floor(minx / cell) * cell - cell, np.floor(miny / cell) * cell - cell
    cols, rows = int(np.ceil((maxx - gx0) / cell)) + 2, int(np.ceil((maxy - gy0) / cell)) + 2
    truth = ms.truth_grid(band_water, np.array([gx0, gy0]), cell, rows, cols)
    centres = ms.cell_centres(np.array([gx0, gy0]), cell, rows, cols)
    return truth, centres, line


def predict(truth: np.ndarray, centres: np.ndarray, line: LineString) -> dict:
    """Predictor values and the per-arm prediction for one reach."""
    xy = centres[truth]
    n = np.asarray(shp_distance(shp_points(xy), line), float)
    labels, k = ndimage.label(truth, structure=np.ones((3, 3), int))
    sizes = np.bincount(labels.ravel())[1:]
    components = int((sizes > MIN_COMPONENT_CELLS).sum())
    out = dict(truth_cells=int(truth.sum()), components=components,
               max_lateral_m=float(n.max()) if n.size else 0.0)
    for arm, a in SWEEP_REACH_M.items():
        f = float((n > a).mean()) if n.size else 0.0
        out[arm] = dict(reach_m=a, f_out=f, predicted_certifies=bool(f <= F_OUT_MAX and components == 1))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--worlds", nargs="+", required=True)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    report = {}
    for world in args.worlds:
        truth, centres, line = band_truth(world)
        report[world] = predict(truth, centres, line)
        print(world, json.dumps(report[world]))
    if args.out:
        args.out.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
