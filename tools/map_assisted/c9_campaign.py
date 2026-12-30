"""C9 campaign (REACH_BENCHMARK_PROTOCOL_C9.md): predictions first, then runs.

    predict   compute the GIS predictor for every built C9 world and write predictions.json
    run       refuse unless predictions.json is committed; then arms W1, W3S3, W3S1 x the first
              10 W4 draws x ideal labels on every C9 world, through the unchanged W4 driver

New worlds are registered in the offline engine at runtime from worlds.json (built by
c9_world_build.py); the engine's own WORLDS entries are not changed.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import offline_mission_sim as sim  # noqa: E402
import reach_predictor_c9 as rp  # noqa: E402

BENCH = ROOT / "results/analysis/C9-REACH-BENCHMARK"
PREDICTIONS = BENCH / "predictions.json"
ARMS = ("W1", "W3S3", "W3S1")
DRAWS = 10


def register():
    worlds = json.loads((BENCH / "worlds.json").read_text())
    for key, w in worlds.items():
        sim.WORLDS[key] = dict(descriptor=ROOT / w["descriptor"], p_task=ROOT / w["p_task"], live=None)
    return worlds


def predict():
    worlds = register()
    out = {}
    for key in sorted(worlds):
        truth, centres, line = rp.band_truth(key)
        p = rp.predict(truth, centres, line)
        p["S1"]["predicted_certifies_mechanism"] = False      # amendment C9-A1: single coverage leaves holes
        p["W1"] = dict(predicted_certifies_at_least=9, false_completion_expected=p["components"] > 1)
        out[key] = dict(name=worlds[key]["name"], lat=worlds[key]["lat"], **p)
        print(key, json.dumps(out[key]), flush=True)
    PREDICTIONS.write_text(json.dumps(out, indent=1) + "\n")


def run(root: Path, arms=ARMS, draws=DRAWS, first_draw=1):
    rel = PREDICTIONS.relative_to(ROOT)
    tracked = subprocess.run(["git", "ls-files", "--error-unmatch", str(rel)], cwd=ROOT, capture_output=True)
    dirty = subprocess.run(["git", "diff", "--quiet", "HEAD", "--", str(rel)], cwd=ROOT)
    if tracked.returncode or dirty.returncode:
        raise SystemExit("predictions.json must be committed, unchanged, before any C9 run")
    worlds = register()
    import w4_campaign as w4
    sys.argv = ["w4_campaign.py", "--root", str(root), "--arms", *arms, "--worlds", *sorted(worlds),
                "--strata", "ideal", "--draws", str(draws), "--first-draw", str(first_draw)]
    w4.main()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step", choices=("predict", "run"))
    ap.add_argument("--root", type=Path, default=ROOT / "runs" / "c9-reach-benchmark-001")   # raw outputs: never committed
    ap.add_argument("--arms", nargs="*", default=list(ARMS))
    ap.add_argument("--draws", type=int, default=DRAWS)
    ap.add_argument("--first-draw", type=int, default=1)
    args = ap.parse_args()
    predict() if args.step == "predict" else run(args.root, args.arms, args.draws, args.first_draw)


if __name__ == "__main__":
    main()
