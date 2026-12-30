"""Analysis of the tracking-error margin experiment (TRACKING_ERROR_MARGIN_PROTOCOL_TE.md): summaries -> JSON.

    python tools/map_assisted/tracking_error_analysis.py [--raw RAW_ROOT] [--out DIR]

Reads the experiment's `summary.json` (one row per run, written by w4_campaign.py; the committed byte copy under
results/analysis/tracking-error-margin/ by default) and the committed W1G reference summary (same reaches and
poses), and writes `te_analysis.json` with, per arm and reach:
certified / false completions (Wilson 95 %), the minimum closest approach (two records: the E9 audit on the stored
trajectory, which is rounded to 1 cm, and the executor's full-precision minimum from `joint_safety`), the paired
travel ratio against W1G (draw as unit, 95 % CI), exact McNemar on certification, and the median filter-modified
steps (every row carries the run's `joint_safety` record, so nothing is read from raw run directories).
Predictions TE-1 to TE-4 are evaluated here; TE-5 comes from the clearance audit.
"""

from __future__ import annotations

import argparse
import json
import statistics as st
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import campaign_statistics as cs  # noqa: E402

CERTIFIED = "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
REACHES = ("ounasjoki", "aurajoki", "lapuanjoki")
ARMS = {"W1GT1": 1.0, "W1GT2": 2.0}
REFERENCE = ROOT / "results/analysis/RERUN-W1G/summaries/rerun-w4-g-001/summary.json"
SUMMARY = ROOT / "results/analysis/tracking-error-margin/summary.json"
COST_BOUNDS = {"W1GT1": (0.97, 1.10), "W1GT2": (0.97, 1.20)}


def analyse(summary: Path = SUMMARY) -> dict:
    rows = json.loads(summary.read_text())
    ref = {(x["world"], x["draw"]): x for x in json.loads(REFERENCE.read_text())
           if x["arm"] == "W1G" and x["stratum"] == "ideal" and x["draw"] >= 21}
    out = {"arms": {}, "predictions": {}}
    te1 = te2 = te3 = te4 = True
    for arm, e in ARMS.items():
        out["arms"][arm] = {"tracking_error_m": e, "effective_separation_m": 10 + 2 * e, "reaches": {}}
        for w in REACHES:
            mine = {x["draw"]: x for x in rows if x["arm"] == arm and x["world"] == w}
            keys = sorted(d for d in mine if (w, d) in ref)
            cert = sum(mine[d]["status"] == CERTIFIED for d in keys)
            only_ref = sum(ref[(w, d)]["status"] == CERTIFIED and mine[d]["status"] != CERTIFIED for d in keys)
            only_arm = sum(mine[d]["status"] == CERTIFIED and ref[(w, d)]["status"] != CERTIFIED for d in keys)
            travel = cs.paired_ratio_ci([mine[d]["fleet_distance_m"] for d in keys],
                                        [ref[(w, d)]["fleet_distance_m"] for d in keys])
            required = 10 + 2 * e
            min_sep = min(mine[d]["min_segment_m"] for d in keys)
            js = [mine[d]["joint_safety"] for d in keys]          # the executor's own record, per run
            exec_min = min(min(j["min_survey_segment_m"], j["min_recovery_segment_m"]) for j in js)
            mods = [j["filter_modified_steps"] for j in js]
            ref_js = [ref[(w, d)]["joint_safety"] for d in keys]
            r = dict(n=len(keys), certified=cert, wilson=cs.wilson(cert, len(keys)),
                     ref_certified=sum(ref[(w, d)]["status"] == CERTIFIED for d in keys),
                     false=sum(bool(mine[d]["false_completion"]) for d in keys),
                     min_segment_m_e9_stored_1cm=min_sep,
                     runs_below_required_e9_stored_1cm=sum(mine[d]["min_segment_m"] < required - 1e-8 for d in keys),
                     min_segment_m_executor=exec_min, travel=travel, mcnemar_p=cs.mcnemar_exact(only_ref, only_arm),
                     filter_modified_steps_median=st.median(mods) if mods else None,
                     ref_filter_modified_steps_median=st.median(j["filter_modified_steps"] for j in ref_js)
                     if ref_js else None)
            out["arms"][arm]["reaches"][w] = r
            te1 &= min_sep >= required - 1e-8
            te2 &= cert >= 18 and r["false"] == 0
            lo, hi = COST_BOUNDS[arm]
            te3 &= lo <= travel["ratio"] <= hi
    for w in REACHES:
        r1, r2 = (out["arms"][a]["reaches"][w] for a in ("W1GT1", "W1GT2"))
        te3 &= r2["travel"]["ratio"] >= r1["travel"]["ratio"]
        m0, m1, m2 = (r1["ref_filter_modified_steps_median"], r1["filter_modified_steps_median"],
                      r2["filter_modified_steps_median"])
        te4 &= (m0 is not None and m1 is not None and m2 is not None and m0 < m1 < m2)
    te1_executor = all(r["min_segment_m_executor"] >= 10 + 2 * ARMS[a] - 1e-8
                       for a in ARMS for r in out["arms"][a]["reaches"].values())
    out["predictions"] = {"TE-1_separation_as_written_e9_stored_1cm": te1,
                          "TE-1_separation_executor_full_precision": te1_executor,
                          "TE-2_certification": te2, "TE-3_cost": te3, "TE-4_mechanism_W1G_lt_T1_lt_T2": te4}
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", type=Path, default=None, help="raw root with summary.json (default: committed copy)")
    ap.add_argument("--out", type=Path, default=ROOT / "results/analysis/tracking-error-margin")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    result = analyse(args.raw / "summary.json" if args.raw else SUMMARY)
    (args.out / "te_analysis.json").write_text(json.dumps(result, indent=1) + "\n")
    for arm, a in result["arms"].items():
        for w, r in a["reaches"].items():
            t = r["travel"]
            print(f"{arm} {w:11s} cert {r['certified']:2d}/{r['n']} (W1G {r['ref_certified']}) false {r['false']} "
                  f"min sep e9/1cm {r['min_segment_m_e9_stored_1cm']:.4f} ({r['runs_below_required_e9_stored_1cm']} "
                  f"runs below) executor {r['min_segment_m_executor']:.6f} travel {t['ratio']:.3f} "
                  f"[{t['lower']:.3f},{t['upper']:.3f}] mod-steps W1G {r['ref_filter_modified_steps_median']} "
                  f"T {r['filter_modified_steps_median']}")
    print(result["predictions"])


if __name__ == "__main__":
    main()
