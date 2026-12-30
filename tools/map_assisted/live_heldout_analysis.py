"""Analysis of the live held-out campaign (LIVE_HELDOUT_PROTOCOL_LH.md): summaries -> lh_analysis.json.

    python tools/map_assisted/live_heldout_analysis.py [--raw RAW_ROOT] [--out DIR]

Reads the campaign's `summary.json` (one scored row per valid live run) and `launches.json` (every launch,
valid or not), and the committed offline reference (W1G, ideal labels, same reaches and draws). Per reach:
certified / false completions with a Wilson 95 % interval, median map IoU and recall, the smallest commanded
closest approach and measured endpoint separation, the largest pose readback error, and the per-draw live /
offline ratios of fleet travel and captures (median and range). Predictions LH-1 to LH-5 are evaluated here;
LH-6 comes from the clearance audit.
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
REACHES = ("lapuanjoki", "aurajoki")
REFERENCE = ROOT / "results/analysis/RERUN-W1G/summaries/rerun-w4-g-001/summary.json"
COMMITTED = ROOT / "results/analysis/live-heldout"          # byte copies of summary.json and launches.json


def analyse(raw: Path) -> dict:
    rows = json.loads((raw / "summary.json").read_text())
    launches = json.loads((raw / "launches.json").read_text()) if (raw / "launches.json").exists() else []
    ref = {(x["world"], x["draw"]): x for x in json.loads(REFERENCE.read_text())
           if x["arm"] == "W1G" and x["stratum"] == "ideal"}
    out = {"launches": len(launches), "valid_runs": len(rows),
           "invalid_launches": [dict(world=x["world"], draw=x["draw"], reason=x.get("reason"))
                                for x in launches if not x.get("valid")],
           "reaches": {}}
    lh2 = lh3 = lh4 = lh5 = True
    for w in REACHES:
        mine = [x for x in rows if x["world"] == w and "scoring_error" not in x]
        if not mine:
            out["reaches"][w] = None
            lh2 = lh3 = lh4 = lh5 = False
            continue
        cert = sum(x["status"] == CERTIFIED for x in mine)
        certified_rows = [x for x in mine if x["status"] == CERTIFIED]
        travel = [x["fleet_distance_m"] / ref[(w, x["draw"])]["fleet_distance_m"] for x in mine if (w, x["draw"]) in ref]
        caps = [x["captures"] / ref[(w, x["draw"])]["captures"] for x in mine if (w, x["draw"]) in ref]
        r = dict(n=len(mine), certified=cert, wilson=cs.wilson(cert, len(mine)),
                 false=sum(bool(x["false_completion"]) for x in mine),
                 min_coverage_certified=min((x["observation_coverage"] for x in certified_rows), default=None),
                 map_iou_median=st.median(x["map_iou"] for x in mine),
                 map_recall_median=st.median(x["map_recall"] for x in mine),
                 min_commanded_segment_m=min(x["min_segment_m"] for x in mine),
                 min_measured_endpoint_m=min(x["min_measured_endpoint_m"] for x in mine),
                 max_readback_error_m=max(x["max_readback_error_m"] for x in mine),
                 travel_ratio=dict(median=st.median(travel), min=min(travel), max=max(travel)),
                 captures_ratio=dict(median=st.median(caps), min=min(caps), max=max(caps)),
                 per_draw=[dict(draw=x["draw"], status=x["status"], coverage=x["observation_coverage"],
                                iou=x["map_iou"], travel_m=x["fleet_distance_m"],
                                offline_travel_m=ref.get((w, x["draw"]), {}).get("fleet_distance_m"),
                                captures=x["captures"]) for x in sorted(mine, key=lambda x: x["draw"])],
                 ref_certified=sum(ref[(w, x["draw"])]["status"] == CERTIFIED for x in mine if (w, x["draw"]) in ref))
        out["reaches"][w] = r
        lh2 &= cert >= 4 and r["false"] == 0 and (r["min_coverage_certified"] or 0) >= 0.99
        lh3 &= r["map_iou_median"] >= 0.85 and r["map_recall_median"] >= 0.95
        lh4 &= (r["min_commanded_segment_m"] >= 10 - 1e-8 and r["min_measured_endpoint_m"] >= 9.99
                and r["max_readback_error_m"] <= 0.01)
        lh5 &= all(0.9 <= t <= 1.4 for t in travel) and all(0.9 <= c <= 1.6 for c in caps)
    out["predictions"] = {"LH-1_liveness": len(rows) >= 10 and len(launches) <= 12, "LH-2_certification": lh2,
                          "LH-3_map": lh3, "LH-4_separation_readback": lh4, "LH-5_cost": lh5}
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", type=Path, default=COMMITTED, help="root with summary.json and launches.json")
    ap.add_argument("--out", type=Path, default=ROOT / "results/analysis/live-heldout")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    result = analyse(args.raw)
    (args.out / "lh_analysis.json").write_text(json.dumps(result, indent=1) + "\n")
    for w, r in result["reaches"].items():
        if r:
            print(f"{w:11s} cert {r['certified']}/{r['n']} (offline {r['ref_certified']}) false {r['false']} "
                  f"IoU {r['map_iou_median']:.3f} recall {r['map_recall_median']:.3f} "
                  f"sep {r['min_commanded_segment_m']:.2f}/{r['min_measured_endpoint_m']:.2f} m "
                  f"readback {r['max_readback_error_m']:.2e} travel x{r['travel_ratio']['median']:.3f} "
                  f"[{r['travel_ratio']['min']:.3f},{r['travel_ratio']['max']:.3f}]")
    print(result["predictions"])


if __name__ == "__main__":
    main()
