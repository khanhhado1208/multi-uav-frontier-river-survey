"""C4 analysis (UTILITY_ASSIGNMENT_PROTOCOL_C4.md): arm W1U against the stored W4 runs of W1.

Pairs runs by (reach, stratum, draw). Per reach, pooled over the two strata (40 pairs): certified
counts with Wilson 95 % intervals, false completions (W4-A1), and the paired geometric-mean ratio
W1U / W1 of fleet travel and captures with a one-sided 95 % t upper bound. Separation is taken from
the mission's full-precision record (`joint_safety`), not from the 1 cm-rounded step positions.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import campaign_statistics as cs  # noqa: E402

CERTIFIED = "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"


def load(paths):
    rows = []
    for p in paths:
        rows += json.loads(Path(p).read_text())
    return rows


def analyse(base_rows, test_rows, base_arm="W1", test_arm="W1U"):
    key = lambda r: (r["world"], r["stratum"], r["draw"])  # noqa: E731
    base = {key(r): r for r in base_rows if r["arm"] == base_arm}
    test = {key(r): r for r in test_rows if r["arm"] == test_arm}
    out = {}
    for world in sorted({k[0] for k in test}):
        pairs = [(base[k], test[k]) for k in sorted(test) if k[0] == world and k in base]
        if not pairs:
            continue
        cert_b = sum(b["status"] == CERTIFIED for b, _ in pairs)
        cert_t = sum(t["status"] == CERTIFIED for _, t in pairs)
        sep = [t["joint_safety"]["min_survey_segment_m"] for _, t in pairs if isinstance(t.get("joint_safety"), dict)]
        out[world] = dict(
            pairs=len(pairs),
            certified=dict(W1=cert_b, W1U=cert_t, W1_wilson=cs.wilson(cert_b, len(pairs)),
                           W1U_wilson=cs.wilson(cert_t, len(pairs))),
            false_completions=dict(W1=sum(bool(b.get("false_completion")) for b, _ in pairs),
                                   W1U=sum(bool(t.get("false_completion")) for _, t in pairs)),
            travel_ratio=cs.paired_log_ratio([t["fleet_distance_m"] for _, t in pairs],
                                             [b["fleet_distance_m"] for b, _ in pairs]),
            captures_ratio=cs.paired_log_ratio([t["captures"] for _, t in pairs], [b["captures"] for b, _ in pairs]),
            W1U_min_survey_separation_m=min(sep) if sep else None,
            status_changes=[dict(stratum=b["stratum"], draw=b["draw"], W1=b["status"], W1U=t["status"])
                            for b, t in pairs if b["status"] != t["status"]])
    return out


def draw_unit(base_rows, test_rows, world, base_arm, test_arm):
    """Travel ratio with the draw as unit (strata averaged), two-sided 95 % CI, TOST ±5 %, McNemar."""
    b = cs.by_draw([r for r in base_rows if r["arm"] == base_arm and r["world"] == world],
                   lambda r: r["fleet_distance_m"])
    t = cs.by_draw([r for r in test_rows if r["arm"] == test_arm and r["world"] == world],
                   lambda r: r["fleet_distance_m"])
    keys = sorted(set(b) & set(t))
    if len(keys) < 2:
        return None
    a_cert = {(r["stratum"], r["draw"]): r["status"] == CERTIFIED for r in base_rows
              if r["arm"] == base_arm and r["world"] == world}
    t_cert = {(r["stratum"], r["draw"]): r["status"] == CERTIFIED for r in test_rows
              if r["arm"] == test_arm and r["world"] == world}
    common = set(a_cert) & set(t_cert)
    only_base = sum(a_cert[k] and not t_cert[k] for k in common)
    only_test = sum(t_cert[k] and not a_cert[k] for k in common)
    return dict(travel=cs.paired_ratio_ci([t[k] for k in keys], [b[k] for k in keys]),
                tost_5pct=cs.tost_ratio([t[k] for k in keys], [b[k] for k in keys], margin=0.05),
                certified_only_base=only_base, certified_only_test=only_test,
                mcnemar_p=cs.mcnemar_exact(only_base, only_test))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--base", nargs="+", required=True, help="W4 summary.json file(s)")
    ap.add_argument("--test", nargs="+", required=True, help="C4 summary.json file(s)")
    ap.add_argument("--base-arm", default="W1")
    ap.add_argument("--test-arm", default="W1U")
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    result = analyse(load(args.base), load(args.test), args.base_arm, args.test_arm)
    result = {w: {**r, "draw_unit": draw_unit(load(args.base), load(args.test), w, args.base_arm, args.test_arm)}
              for w, r in result.items()}
    text = json.dumps(result, indent=2)
    print(text)
    if args.out:
        args.out.write_text(text + "\n")


if __name__ == "__main__":
    main()
