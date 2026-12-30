"""W4 perturbation campaign driver (offline engine, CPU): arms x reaches x strata x 20 fixed draws.

Protocol: docs/research/survey/PERTURBATION_CAMPAIGN_PROTOCOL_W4.md. Draws come from
`configs/development/w4/draws.json` (fixed before any run). Each run applies the draw's rigid start
shift through the contract (`spawn_offsets_m` shifted laterally, `spawn_chainage_m`) and, in the
noise stratum, wraps the world's water callable with the frozen WLN-001 calibrated bank-band
noise model at lambda = 1 (ground-fixed field per draw seed). Resumable: finished runs (a
`result.json` present) are skipped. Raw outputs are external; a `summary.json` accumulates one row
per run with terminal state, travel, captures, steps, certificate, E2 coverage, W2 map scores,
E9 separation and W10 time.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for sub in ("src", "tools/map_assisted", "tools/map_assisted"):
    sys.path.insert(0, str(ROOT / sub))
import frontier_atlas_019 as fa  # noqa: E402
import map_scoring_w2 as w2  # noqa: E402
import offline_mission_sim as sim  # noqa: E402
import post018_offline_019 as p018  # noqa: E402
import mission_context as pm  # noqa: E402
import separation_audit_e9 as e9  # noqa: E402
import survey_mission as s16  # noqa: E402
import survey_evaluate as se  # noqa: E402
import time_replay_w10 as w10  # noqa: E402
import label_noise as wn  # noqa: E402

DRAWS = ROOT / "configs/development/w4/draws.json"
NOISE_MODEL = ROOT / "results/analysis/label_noise/noise_model.json"


def perturbed_contract(key, draw, base_offsets):
    c = s16.CONTRACTS[key]("frontier_only")
    offsets = tuple(float(o) + draw["lateral_m"] for o in base_offsets)
    return dataclasses.replace(c, spawn_offsets_m=offsets, spawn_chainage_m=float(draw["chainage_m"]))


NOISE_LAMBDA = 1.0          # W4 level; C8-S sensitivity runs set --noise-lambda


def noisy_water(world, seed):
    w = sim.select_world(world)
    raw = json.loads(pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    truth = wn.TruthRaster(w["p_task"], np.asarray(sel["origin_epsg3067"], float))
    return wn.NoisyWater(truth, wn.load_model(NOISE_MODEL), lam=NOISE_LAMBDA, seed=int(seed))


def score(out, world):
    r = json.loads((out / "result.json").read_text())
    ev = se.evaluate(out, sim.select_world(world)["p_task"])
    sep = e9.audit_run(out / "result.json")
    maps = w2.score_run(out, world, "band")["scores"]
    tm = w10.replay(out, w10.SETTINGS["conservative"])
    cert = r["final"]["certificate"]
    obs_cov = maps["observation_coverage"]
    return dict(status=r["status"], steps=len(r["steps"]),
                fleet_distance_m=round(sum(r["final"]["consumed_distance_m"].values()), 1),
                captures=len(r.get("frames", [])), complete=bool(cert["complete"]),
                unknown_extent=bool(cert.get("unknown_extent")),
                e2_coverage=ev["E2"]["coverage"], observation_coverage=obs_cov,
                map_iou=maps["iou"], map_recall=maps["recall"], map_precision=maps["precision"],
                # protocol W4 §C (amendment A1): a false completion is a complete certificate while the
                # fleet never observed >= 1 % of the truth water; label errors are reported separately
                false_completion=bool(cert["complete"] and obs_cov is not None and obs_cov < 0.99),
                min_segment_m=sep.get("min_segment_m"), mission_time_s=tm["mission_time_s"],
                joint_safety=r.get("joint_safety"))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=ROOT / "runs" / "w4-perturbation-001")   # raw outputs: never committed
    ap.add_argument("--arms", nargs="*", default=["W1"])
    ap.add_argument("--worlds", nargs="*", default=["ounasjoki", "aurajoki", "lapuanjoki", "oulankajoki"])
    ap.add_argument("--strata", nargs="*", default=["ideal", "noise"])
    ap.add_argument("--draws", type=int, default=20)
    ap.add_argument("--first-draw", type=int, default=1, help="first draw number (21 = confirmatory set d21-d40)")
    ap.add_argument("--oulankajoki-inputs", type=Path, default=None)
    ap.add_argument("--noise-lambda", type=float, default=1.0,
                    help="label-noise level for the noise stratum (1.0 = W4; NOISE_SENSITIVITY_PROTOCOL_C8S.md)")
    args = ap.parse_args()
    global NOISE_LAMBDA
    NOISE_LAMBDA = args.noise_lambda
    if args.root.resolve().is_relative_to(ROOT):
        raise ValueError("raw outputs must be external")
    if args.oulankajoki_inputs is not None:
        fa.INPUTS = args.oulankajoki_inputs
    spec = json.loads(DRAWS.read_text())
    base = spec["base_offsets_m"]
    args.root.mkdir(parents=True, exist_ok=True)
    summary_path = args.root / "summary.json"
    rows = json.loads(summary_path.read_text()) if summary_path.exists() else []
    done = {r["out"] for r in rows}
    for world in args.worlds:
        for arm in args.arms:
            for stratum in args.strata:
                for draw in spec["draws"][args.first_draw - 1: args.first_draw - 1 + args.draws]:
                    out = args.root / f"{world}_{arm}_{stratum}_d{draw['draw']:02d}"
                    if str(out) in done:
                        continue
                    t0 = time.monotonic()
                    contract = perturbed_contract(arm, draw, base)
                    elevation = p018.elevation_fn(False) if world == "oulankajoki" else None
                    water = noisy_water(world, draw["noise_seed"]) if stratum == "noise" else None
                    sim.simulate_016(world, out, contract=contract, elevation=elevation, surface="world", water=water)
                    row = dict(world=world, arm=arm, stratum=stratum, draw=draw["draw"], lateral_m=draw["lateral_m"],
                               chainage_m=draw["chainage_m"], out=str(out), wall_s=round(time.monotonic() - t0, 1))
                    try:
                        row.update(score(out, world))
                    except Exception as exc:  # scoring failures are recorded, never hidden
                        row["score_error"] = repr(exc)
                    if water is not None:
                        row["noise_lambda"] = NOISE_LAMBDA
                        row["noise_flipped_samples"] = int(water.flipped)
                        row["noise_samples"] = int(water.samples)
                    rows.append(row)
                    summary_path.write_text(json.dumps(rows, indent=1, default=str))
                    keys = ("world", "arm", "stratum", "draw", "status", "fleet_distance_m", "captures", "complete",
                            "observation_coverage", "map_recall", "false_completion", "min_segment_m")
                    print(json.dumps({k: row[k] for k in keys if k in row}), flush=True)
    print("done")


if __name__ == "__main__":
    main()
