"""W2 (evaluator side): score the delivered semantic task map against reach truth.

Protocol: docs/research/survey/MAP_SCORING_PROTOCOL_W2.md. This module is never
imported by a mission; it reads a finished run's task-map arrays and the world's truth water mask.

Inputs (per run directory): `task_state_grid.npy` (int8 states of `spatial_task_map`),
`task_n_obs.npy`, `result.json` (`task_map_grid`: origin [x, y] of the lower-left corner in world
metres, `cell_m`, `rows`, `cols`; `span_m`). Truth: the evaluator's p_task water polygon in the
same world frame (metres, EPSG:3067 shifted to the mission origin), rasterised by cell-centre
membership on the run's own grid, restricted to the span band the frozen evaluator uses.

Metrics (all on 2 m cells inside the truth band unless stated):
  * map IoU / precision / recall of TARGET cells against truth water;
  * observation coverage: share of truth-water cells with n_obs > 0 (to sit next to the frozen
    evaluator's footprint coverage E2);
  * state confusion: truth-water cells per map state; truth-land cells labelled TARGET;
  * bank-line distance: for every truth bank cell, distance to the nearest map bank cell (m);
  * width error at 25 m stations along the corridor centreline (truth width minus map width,
    both measured by ray exit along the station normal on the respective grids);
  * hidden water: truth-water cells whose only map evidence is ELEVATED;
  * area error of the map's TARGET set.
Coordinates: world XY metres, grid row = y index, col = x index, cell (r, c) centre at
origin + (c + 0.5, r + 0.5) * cell_m. Nothing here changes a run or a mission.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage
from shapely import contains_xy
from shapely.geometry import LineString
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import offline_mission_sim as sim  # noqa: E402
import mission_context as pm  # noqa: E402
import transfer_evaluate as te  # noqa: E402

from semantic_uav_coverage import spatial_task_map as stm  # noqa: E402

TARGET_STATES = (stm.OBSERVED_TARGET, stm.INFERRED_TARGET, stm.SURVEY_COMPLETED)
STATION_STEP_M = 25.0
RAY_LIMIT_M = 400.0


def cell_centres(origin, cell_m, rows, cols):
    """(rows, cols, 2) world XY of cell centres."""
    xs = origin[0] + (np.arange(cols) + 0.5) * cell_m
    ys = origin[1] + (np.arange(rows) + 0.5) * cell_m
    gx, gy = np.meshgrid(xs, ys)
    return np.stack([gx, gy], axis=-1)


def truth_grid(water, origin, cell_m, rows, cols):
    """Boolean grid: cell centre inside the truth water polygon."""
    c = cell_centres(origin, cell_m, rows, cols).reshape(-1, 2)
    return contains_xy(water, c[:, 0], c[:, 1]).reshape(rows, cols)


def bank_cells(mask):
    """Cells of `mask` with at least one 4-neighbour outside `mask` (the bank line, one cell wide)."""
    eroded = ndimage.binary_erosion(mask, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]), border_value=0)
    return mask & ~eroded


def score_grids(state, n_obs, truth, cell_m, region=None):
    """Pure array scoring. `region` restricts every count (e.g. the truth span band); None = whole grid."""
    region = np.ones_like(truth, bool) if region is None else region.astype(bool)
    target = np.isin(state, TARGET_STATES) & region
    truth = truth.astype(bool) & region
    tp, fp, fn = int((target & truth).sum()), int((target & ~truth).sum()), int((~target & truth).sum())
    union = tp + fp + fn
    confusion = {stm.STATE_NAMES.get(int(s), str(int(s))): int(((state == s) & truth).sum())
                 for s in np.unique(state[region])}
    hidden = int(((state == stm.ELEVATED) & truth).sum())
    observed_truth = int(((np.asarray(n_obs) > 0) & truth).sum())
    out = dict(
        truth_cells=int(truth.sum()), target_cells=int(target.sum()), tp=tp, fp=fp, fn=fn,
        iou=tp / union if union else None, precision=tp / (tp + fp) if tp + fp else None,
        recall=tp / (tp + fn) if tp + fn else None,
        observation_coverage=observed_truth / truth.sum() if truth.sum() else None,
        truth_land_labelled_target=fp, hidden_water_cells=hidden,
        area_error_m2=(int(target.sum()) - int(truth.sum())) * cell_m ** 2,
        area_error_pct=100.0 * (target.sum() - truth.sum()) / truth.sum() if truth.sum() else None,
        state_confusion_on_truth_water=confusion,
    )
    tb, mb = bank_cells(truth), bank_cells(target)
    if tb.any() and mb.any():
        dist_to_map_bank = ndimage.distance_transform_edt(~mb) * cell_m
        d = dist_to_map_bank[tb]
        out["bank_line_distance_m"] = dict(median=float(np.median(d)), p90=float(np.percentile(d, 90)),
                                           max=float(d.max()), n=int(tb.sum()))
    else:
        out["bank_line_distance_m"] = None
    return out


def width_along_normal(mask, origin, cell_m, centre, normal):
    """Width of `mask` crossed by the line through `centre` along `normal` (ray exit both ways, metres)."""
    rows, cols = mask.shape

    def inside(p):
        c = int(np.floor((p[0] - origin[0]) / cell_m))
        r = int(np.floor((p[1] - origin[1]) / cell_m))
        return 0 <= r < rows and 0 <= c < cols and bool(mask[r, c])

    step = cell_m / 2
    if not inside(centre):
        # nearest crossing of the normal line within the ray limit
        for k in range(1, int(RAY_LIMIT_M / step)):
            for sign in (1.0, -1.0):
                p = centre + sign * k * step * normal
                if inside(p):
                    return width_along_normal(mask, origin, cell_m, p, normal)
        return 0.0
    ext = []
    for sign in (1.0, -1.0):
        k = 0
        while k < int(RAY_LIMIT_M / step) and inside(centre + sign * (k + 1) * step * normal):
            k += 1
        ext.append(k * step)
    return float(ext[0] + ext[1] + step)   # the centre cell itself contributes one half-step each way


def width_stations(truth, target, origin, cell_m, prior, span_m, step_m=STATION_STEP_M):
    rows = []
    for s in np.arange(0.0, span_m + 1e-9, step_m):
        s = min(s, prior.length_m)
        c, n = prior.point_at_s(s), prior.normal_at_s(s)
        wt = width_along_normal(truth, origin, cell_m, c, n)
        wm = width_along_normal(target, origin, cell_m, c, n)
        rows.append(dict(s_m=float(s), truth_width_m=wt, map_width_m=wm, error_m=wm - wt))
    err = np.abs([r["error_m"] for r in rows])
    return dict(stations=rows, abs_error_m=dict(median=float(np.median(err)), p90=float(np.percentile(err, 90)),
                                                max=float(err.max()), n=len(rows)))


def score_run(run_dir: Path, world: str, truth_mode: str = "band"):
    """Score one recorded run against the world's truth. `truth_mode`: "band" (frozen-evaluator span
    band) or "reach" (every truth component touching the band, no band clipping)."""
    run_dir = Path(run_dir)
    report = json.loads((run_dir / "result.json").read_text())
    grid = report["task_map_grid"]
    origin, cell_m, rows, cols = np.asarray(grid["origin"], float), float(grid["cell_m"]), grid["rows"], grid["cols"]
    state = np.load(run_dir / "task_state_grid.npy")
    n_obs = np.load(run_dir / "task_n_obs.npy")
    assert state.shape == (rows, cols) == n_obs.shape
    span_m = float(report.get("span_m", 450.0))
    w = sim.select_world(world)
    ctx = pm.setup_mission(span_m)
    raw = json.loads(pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    water_all = te.load_p_task(w["p_task"], np.asarray(sel["origin_epsg3067"], float))
    band_water = te.span_truth_water(water_all, ctx.prior, span_m)
    # The scoring region is the frozen evaluator's span band itself (centreline buffered by
    # SPAN_BUFFER_M, flat caps): water the mission legitimately sees beyond the span ends or
    # outside the band is not a false positive against a truth that was clipped to the band.
    section = LineString([ctx.prior.point_at_s(x) for x in np.linspace(0.0, span_m, 91)])
    band_poly = section.buffer(te.SPAN_BUFFER_M, cap_style="flat")
    region = truth_grid(band_poly, origin, cell_m, rows, cols)
    if truth_mode == "reach":
        parts = list(water_all.geoms) if hasattr(water_all, "geoms") else [water_all]
        truth = truth_grid(unary_union([p for p in parts if p.intersects(band_water)]), origin, cell_m, rows, cols)
        region = ndimage.binary_dilation(region, iterations=int(25.0 / cell_m))
    else:
        truth = truth_grid(band_water, origin, cell_m, rows, cols)
    scores = score_grids(state, n_obs, truth, cell_m, region=region)
    target = np.isin(state, TARGET_STATES)
    widths = width_stations(truth, target, origin, cell_m, ctx.prior, span_m)
    arrays_sha = {f: hashlib.sha256((run_dir / f).read_bytes()).hexdigest()
                  for f in ("task_state_grid.npy", "task_n_obs.npy", "result.json")}
    return dict(run_dir=str(run_dir), world=world, truth_mode=truth_mode, span_m=span_m,
                status=report.get("status"), version=report.get("version"), scores=scores,
                width=dict(abs_error_m=widths["abs_error_m"], stations=widths["stations"]),
                sha256=arrays_sha, label="POST-HOC W2 map scoring; evaluator side; not a mission input")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", help="WORLD=run_dir")
    ap.add_argument("--truth", choices=("band", "reach"), default="band")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = []
    for item in args.runs:
        world, path = item.split("=", 1)
        rows.append(score_run(Path(path), world, args.truth))
        s = rows[-1]["scores"]
        bl = s["bank_line_distance_m"] or {}
        width_med = rows[-1]["width"]["abs_error_m"]["median"]
        print(f"{world:12s} {rows[-1]['version'] or '':22s} IoU {s['iou']:.4f} P {s['precision']:.4f} "
              f"R {s['recall']:.4f} obs-cov {s['observation_coverage']:.4f} "
              f"bank med {bl.get('median', float('nan')):.2f} m p90 {bl.get('p90', float('nan')):.2f} m "
              f"width |err| med {width_med:.2f} m hidden {s['hidden_water_cells']} | {Path(path).name}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
