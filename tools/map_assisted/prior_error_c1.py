"""C1: the frontier survey and the three-lane sweep under a laterally shifted GIS prior (offline, CPU).

Protocol: docs/research/survey/PRIOR_ERROR_PROTOCOL_C1.md. `shifted_prior` moves the
corridor prior's centreline vertices, launch point and recovery centre by a constant delta along the
local left normal (tangent rotated +90 degrees; units metres, frame = the prior's own local XY).
Arc-length values, width blocks and altitude are kept: the corridor is the same shape, displaced.
The shifted prior is injected for the mission run only; scoring uses the world's unshifted prior,
truth and span band.
"""
from __future__ import annotations

import argparse
import contextlib
import copy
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

SHIFTS_M = (-30.0, -20.0, -10.0, 10.0, 20.0, 30.0)
ARMS = {"F-W1": "W1", "S3": "W3S3"}


def vertex_normals(vertices_xy):
    """Unit left normals at each polyline vertex (central differences; one-sided at the ends)."""
    v = np.asarray(vertices_xy, float)
    tangent = np.gradient(v, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    return np.column_stack([-tangent[:, 1], tangent[:, 0]])


def shifted_prior(raw: dict, delta_m: float) -> dict:
    """A copy of the prior dict with centreline, launch and recovery displaced by delta along the normal."""
    out = copy.deepcopy(raw)
    v = np.asarray(raw["vertices_hado_m"], float)
    n = vertex_normals(v[:, :2])
    moved = v.copy()
    moved[:, :2] = v[:, :2] + delta_m * n
    out["vertices_hado_m"] = moved.tolist()
    for key, normal in (("launch_hado_m", n[0]), ("recovery_center_hado_m", n[-1])):
        p = np.asarray(raw[key], float)
        p[:2] = p[:2] + delta_m * normal
        out[key] = p.tolist()
    out["c1_prior_shift_m"] = float(delta_m)
    return out


@contextlib.contextmanager
def injected_prior(world, delta_m, scratch: Path):
    """Within the block, `sim.select_world(world)` points the mission at the shifted prior."""
    original = sim.select_world
    sim.select_world(world)
    raw = json.loads(pm.PRIOR_PATH.read_text())
    path = scratch / f"{world}_prior_shift_{delta_m:+.0f}.json"
    path.write_text(json.dumps(shifted_prior(raw, delta_m)))

    def patched(name):
        w = original(name)
        pm.PRIOR_PATH = path
        return w

    sim.select_world = patched
    try:
        yield path
    finally:
        sim.select_world = original
        original(world)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=ROOT / "runs" / "c1-prior-error-001")   # raw outputs: never committed
    ap.add_argument("--worlds", nargs="*", default=["ounasjoki", "aurajoki", "lapuanjoki"])
    ap.add_argument("--frontier-contract", default="W1", help="contract key of arm F (frozen: W1G)")
    ap.add_argument("--sweep-contract", default="W3S3", help="contract key of arm S3 (frozen package: W3S3G)")
    args = ap.parse_args()
    if args.root.resolve().is_relative_to(ROOT):
        raise ValueError("raw outputs must be external")
    (args.root / "priors").mkdir(parents=True, exist_ok=True)
    summary = args.root / "summary.json"
    rows = json.loads(summary.read_text()) if summary.exists() else []
    done = {r["out"] for r in rows}
    for world in args.worlds:
        for arm, key in {"F-W1": args.frontier_contract, "S3": args.sweep_contract}.items():
            for delta in SHIFTS_M:
                out = args.root / f"{world}_{arm}_shift{delta:+.0f}"
                if str(out) in done:
                    continue
                t0 = time.monotonic()
                row = dict(world=world, arm=arm, shift_m=delta, out=str(out))
                try:
                    with injected_prior(world, delta, args.root / "priors"):
                        sim.simulate_016(world, out, contract=s16.CONTRACTS[key]("frontier_only"), surface="world")
                    row.update(w4.score(out, world))
                except Exception as exc:  # a launch or routing failure under a wrong prior is an outcome
                    row["error"] = repr(exc)
                row["wall_s"] = round(time.monotonic() - t0, 1)
                rows.append(row)
                summary.write_text(json.dumps(rows, indent=1, default=str))
                keys = ("world", "arm", "shift_m", "status", "complete", "observation_coverage", "map_iou",
                        "fleet_distance_m", "captures", "error")
                print(json.dumps({k: row.get(k) for k in keys}), flush=True)
    print("done")


if __name__ == "__main__":
    main()
