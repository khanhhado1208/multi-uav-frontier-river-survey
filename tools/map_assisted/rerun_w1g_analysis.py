"""Analysis of the re-run on the frozen configuration W1G (RERUN_ON_W1G_PROTOCOL.md): raw summaries -> JSON.

    python tools/map_assisted/rerun_w1g_analysis.py [--raw DIR] [--out DIR]

Reads only each campaign's `summary.json` (one row per run, written by w4_campaign.py and the C1/C6a/C9 drivers).
Byte copies of the six summaries are committed under results/analysis/RERUN-W1G/summaries/ (their sha256
is in that folder's MANIFEST.json, which hashes every raw output), so the analysis runs without the raw outputs.
It writes the four files under results/analysis/RERUN-W1G/:

  w4g_analysis.json         certification per reach and stratum (W4-G), Wilson 95 % intervals
  p1g_analysis.json         each planner arm paired with W1G by start pose (P1-G): certified, McNemar, travel ratio
  c9g_analysis.json         six GIS-truth reaches (C9-G) against the committed predictions
  c8s_c6a_c1_analysis.json  label noise 2.5x (C8S-G), pose error (C6a-G), shifted GIS prior (C1-G)

Definitions (unchanged from the protocols):
- certified  = status TASK_COMPLETE_UNDER_DECLARED_CONTRACT;
- false      = the run's `false_completion` flag (certified with band-water observation coverage below threshold);
- false under the label-recall definition = certified with map recall < 0.99 (ERRATA_2026-10-14 E3);
- travel ratio = paired geometric-mean ratio of fleet distance, draw as the unit (campaign_statistics).

This is the committed form of the inline analysis run on 2026-10-15; it reproduces the committed files byte for
byte (tests/test_rerun_w1g_analysis.py).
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
CONNECTED = ("ounasjoki", "aurajoki", "lapuanjoki")
PLANNER_ARMS = ("019", "W3LG", "W3S1G", "W3S3G", "C0S1RG", "C0S3RG")


def load(raw: Path, campaign: str) -> list[dict]:
    return json.loads((raw / campaign / "summary.json").read_text())


def w4g(raw: Path) -> dict:
    """Certified / false per reach for ideal confirmatory (d21-d40), ideal development (d01-d20), noise (d01-d40)."""
    s = load(raw, "rerun-w4-g-001")
    out = {}
    for stratum, lo, hi in (("ideal", 21, 40), ("ideal", 1, 20), ("noise", 1, 40)):
        for w in (*CONNECTED, "oulankajoki"):
            rows = [x for x in s if x["world"] == w and x["stratum"] == stratum and lo <= x["draw"] <= hi]
            if not rows:      # connected reaches' ideal d01-d20 were flown in F10, not in this re-run
                continue
            cert = sum(x["status"] == CERTIFIED for x in rows)
            out[f"{w}_{stratum}_d{lo:02d}-d{hi:02d}"] = dict(
                n=len(rows), certified=cert, wilson=cs.wilson(cert, len(rows)),
                false_cov=sum(bool(x["false_completion"]) for x in rows),
                false_recall_def=sum(x["status"] == CERTIFIED and x["map_recall"] < 0.99 for x in rows),
                statuses=sorted({x["status"] for x in rows if x["status"] != CERTIFIED}))
    return out


def p1g(raw: Path) -> dict:
    """Each planner arm against the W1G reference on the same confirmatory start pose."""
    ref = {(x["world"], x["draw"]): x for x in load(raw, "rerun-w4-g-001")
           if x["arm"] == "W1G" and x["stratum"] == "ideal" and x["draw"] >= 21}
    p1 = load(raw, "rerun-p1-g-001")
    out = {}
    for arm in PLANNER_ARMS:
        out[arm] = {}
        for w in CONNECTED:
            rows = {x["draw"]: x for x in p1 if x["arm"] == arm and x["world"] == w}
            keys = sorted(d for d in rows if (w, d) in ref)
            cert = sum(rows[d]["status"] == CERTIFIED for d in keys)
            only_ref = sum(ref[(w, d)]["status"] == CERTIFIED and rows[d]["status"] != CERTIFIED for d in keys)
            only_arm = sum(rows[d]["status"] == CERTIFIED and ref[(w, d)]["status"] != CERTIFIED for d in keys)
            out[arm][w] = dict(
                n=len(keys), certified=cert,
                ref_certified=sum(ref[(w, d)]["status"] == CERTIFIED for d in keys),
                wilson=cs.wilson(cert, len(keys)),
                false=sum(bool(rows[d]["false_completion"]) for d in keys),
                travel=cs.paired_ratio_ci([rows[d]["fleet_distance_m"] for d in keys],
                                          [ref[(w, d)]["fleet_distance_m"] for d in keys]),
                mcnemar_p=cs.mcnemar_exact(only_ref, only_arm),
                coverage_median=st.median(rows[d]["observation_coverage"] for d in keys),
                min_sep_audit=min(rows[d]["min_segment_m"] for d in keys))
    return out


def c9g(raw: Path) -> dict:
    """Six GIS-truth reaches: certified / false / median travel and coverage per arm, with the committed prediction."""
    s = load(raw, "rerun-c9-g-001")
    p = json.loads((ROOT / "results/analysis/C9-REACH-BENCHMARK/predictions.json").read_text())
    out = {}
    for w in sorted(p):
        line = {}
        for arm in ("W1G", "W3S3G", "W3S1G"):
            rows = [x for x in s if x["world"] == w and x["arm"] == arm]
            line[arm] = dict(n=len(rows), certified=sum(x["status"] == CERTIFIED for x in rows),
                             false=sum(bool(x["false_completion"]) for x in rows),
                             travel=st.median(x["fleet_distance_m"] for x in rows),
                             coverage=round(st.median(x["observation_coverage"] for x in rows), 3))
        out[w] = dict(predicted_S3=p[w]["S3"]["predicted_certifies"], components=p[w]["components"], **line)
    return out


def c8s_c6a_c1(raw: Path) -> dict:
    out = {}
    # C8S-G: label noise lambda 2.5, paired by draw with W4-G noise (lambda 1).
    s = load(raw, "rerun-c8s-g-001")
    base = {(x["world"], x["draw"]): x for x in load(raw, "rerun-w4-g-001") if x["stratum"] == "noise"}
    for w in CONNECTED:
        rows = [x for x in s if x["world"] == w]
        draws = [x["draw"] for x in rows]
        out[f"c8s_{w}"] = dict(
            n=len(rows), certified=sum(x["status"] == CERTIFIED for x in rows),
            false=sum(bool(x["false_completion"]) for x in rows),
            travel=cs.paired_ratio_ci([x["fleet_distance_m"] for x in rows],
                                      [base[(w, d)]["fleet_distance_m"] for d in draws]),
            recall=st.median(x["map_recall"] for x in rows))
    # C6a-G: pose error levels L0-L3.
    c6 = load(raw, "rerun-c6a-g-001")
    for lvl in sorted({x["level"] for x in c6}):
        rows = [x for x in c6 if x["level"] == lvl]
        out[f"c6a_{lvl}"] = dict(
            n=len(rows), certified=sum(x["status"] == CERTIFIED for x in rows),
            false=sum(bool(x.get("false_completion")) for x in rows), iou=st.median(x["map_iou"] for x in rows),
            by_world={w: sum(x["status"] == CERTIFIED for x in rows if x["world"] == w) for w in CONNECTED})
    # C1-G: GIS centreline shifted +/-10, 20, 30 m; frontier ("F-W1" = W1G here) and three-lane sweep ("S3" = W3S3G).
    c1 = load(raw, "rerun-c1-g-001")
    for arm in ("F-W1", "S3"):
        rows = [x for x in c1 if x["arm"] == arm]
        out[f"c1_{arm}"] = dict(
            n=len(rows), certified=sum(x["status"] == CERTIFIED for x in rows),
            false=sum(bool(x.get("false_completion")) for x in rows),
            by_world={w: sum(x["status"] == CERTIFIED for x in rows if x["world"] == w) for w in CONNECTED},
            le20=sum(x["status"] == CERTIFIED for x in rows if abs(x["shift_m"]) <= 20),
            n_le20=sum(abs(x["shift_m"]) <= 20 for x in rows))
    return out


BUILDERS = {"w4g_analysis.json": w4g, "p1g_analysis.json": p1g, "c9g_analysis.json": c9g,
            "c8s_c6a_c1_analysis.json": c8s_c6a_c1}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw", type=Path, default=ROOT / "results/analysis/RERUN-W1G/summaries")
    ap.add_argument("--out", type=Path, default=ROOT / "results/analysis/RERUN-W1G")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for name, build in BUILDERS.items():
        with open(args.out / name, "w") as f:      # json.dump without trailing newline, as committed
            json.dump(build(args.raw), f, indent=1)
        print(args.out / name)


if __name__ == "__main__":
    main()
