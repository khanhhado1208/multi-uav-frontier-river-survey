"""DEVELOPMENT diagnostics on Oulankajoki after the frozen GENERALIZATION-018 result.

Closed-loop offline replays of the 016/017 loop on a heightfield Oulankajoki
(`frontier_atlas_019.RenderedSurface`, validated against the scored run's
per-frame below-plane fractions, with native water flattened to z = 0 and no
canopy), read-back perception from P_TASK, the world's prior safety surface.
Oulankajoki is development evidence here, never held-out.

    python tools/map_assisted/post018_offline_019.py --contract 017|019 --out DIR
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import frontier_atlas_019 as fa  # noqa: E402
import offline_mission_sim as sim  # noqa: E402
import mission_context as pm  # noqa: E402
import survey_mission as s16  # noqa: E402
import survey_evaluate as se  # noqa: E402
import transfer_evaluate as te  # noqa: E402


def elevation_fn(fill_pits=False):
    sim.select_world("oulankajoki")
    inp = json.loads((fa.INPUTS / "inputs.json").read_text())
    water = te.load_p_task(fa.P_TASK, np.asarray(inp["origin_epsg3067"], float))
    surf = fa.RenderedSurface(water)
    height = np.where(surf.native, 0.0, surf.bed)
    if fill_pits:
        # ORACLE-PROJECTION-CLASS world: nothing below the plane band. -0.5 m, not -1.4 m:
        # the fake renderer's 0.5 m ray-march step overshoots a surface by up to 0.5 m.
        height = np.maximum(height, -0.5)
    surf.surface = height
    return lambda xy: surf(np.asarray(xy, float))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--contract", choices=sorted(s16.CONTRACTS), required=True)
    p.add_argument("--world", default="oulankajoki")
    p.add_argument("--fill-pits", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    elevation = elevation_fn(args.fill_pits) if args.world == "oulankajoki" else None
    report = sim.simulate_016(args.world, args.out, contract=s16.CONTRACTS[args.contract]("frontier_only"),
                              elevation=elevation, surface="world")
    world = sim.select_world(args.world)
    ev = se.evaluate(args.out, world["p_task"])
    summary = dict(world=args.world, contract=args.contract, fill_pits=args.fill_pits, status=report["status"],
                   detail=report.get("detail"), certificate=report["final"]["certificate"] if "final" in report else None,
                   coverage_band=ev["E2"]["coverage"], fleet_m=ev["resources"]["fleet_distance_m"],
                   inferences=ev["resources"]["inferences"], steps=ev["resources"]["steps"],
                   unreachable=report.get("unreachable_owed_cells"), safety_events=len(report["safety_events"]))
    (args.out / "summary.json").write_text(json.dumps(summary, indent=1, default=str))
    print(json.dumps(summary, indent=1, default=str))


if __name__ == "__main__":
    main()
