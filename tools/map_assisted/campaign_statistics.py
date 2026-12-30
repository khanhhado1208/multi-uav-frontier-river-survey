"""Summary statistics for the perturbation campaigns (W4, C6a, C1): per-cell tables with intervals.

Estimators (PERTURBATION_CAMPAIGN_PROTOCOL_W4.md, section C): Wilson score interval for a
binomial proportion (completion, false completion); five-number summary and coefficient of
variation for costs; the paired mean log-ratio between two strata of the same draws with a
one-sided 95 % Student-t upper bound. Pure functions; reads only a campaign `summary.json`.
"""
from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy import stats


def wilson(k, n, z=1.959963984540054):
    """Wilson score interval for k successes in n trials (two-sided 95 % by default)."""
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    denom = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    return (max(0.0, centre - half), min(1.0, centre + half))


def five_numbers(x):
    x = np.asarray(x, float)
    q = np.percentile(x, [0, 25, 50, 75, 100])
    return dict(min=float(q[0]), q1=float(q[1]), median=float(q[2]), q3=float(q[3]), max=float(q[4]),
                cv=float(x.std(ddof=1) / x.mean()) if len(x) > 1 and x.mean() else float("nan"))


def paired_log_ratio(a, b):
    """Mean of log(a_i / b_i) with a one-sided 95 % t upper bound, returned as ratios."""
    d = np.log(np.asarray(a, float) / np.asarray(b, float))
    n = len(d)
    mean = float(d.mean())
    upper = mean + float(stats.t.ppf(0.95, n - 1)) * float(d.std(ddof=1)) / math.sqrt(n) if n > 1 else float("nan")
    return dict(n=n, ratio_mean=math.exp(mean), ratio_upper95=math.exp(upper) if n > 1 else float("nan"),
                ratio_median=float(np.exp(np.median(d))))


def summarise(rows, group_keys):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r.get(k) for k in group_keys)].append(r)
    out = []
    for key, g in groups.items():
        ok = [r for r in g if "status" in r]
        n = len(ok)
        complete = sum(bool(r.get("complete")) for r in ok)
        false_c = sum(bool(r.get("false_completion")) for r in ok)
        done = [r for r in ok if r.get("complete")]
        statuses = {name: sum(r["status"] == name for r in ok) for name in sorted({r["status"] for r in ok})}
        row = dict(zip(group_keys, key), n=n, errors=len(g) - n, complete=complete,
                   completion_wilson=wilson(complete, n), false_completion=false_c,
                   false_completion_wilson=wilson(false_c, n), statuses=statuses)
        for field in ("fleet_distance_m", "captures", "steps", "mission_time_s", "map_iou", "map_recall",
                      "observation_coverage", "min_segment_m", "bank_p90_m"):
            vals = [r[field] for r in done if r.get(field) is not None]
            if vals:
                row[field] = five_numbers(vals)
        out.append(row)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("summary", type=Path)
    ap.add_argument("--group", nargs="+", required=True)
    ap.add_argument("--pair", nargs=3, metavar=("FIELD", "A", "B"), default=None,
                    help="paired log-ratio of FIELD between strata A and B of the key 'stratum', matched on world+draw")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = json.loads(args.summary.read_text())
    table = summarise(rows, args.group)
    result = dict(source=str(args.summary), group=args.group, table=table)
    nan = float("nan")
    for t in table:
        fd = t.get("fleet_distance_m", {})
        lo, hi = t["completion_wilson"]
        label = " | ".join(f"{k}={t[k]}" for k in args.group)
        print(f"{label} | n {t['n']} complete {t['complete']} [{lo:.2f}, {hi:.2f}] "
              f"false-compl {t['false_completion']} (upper {t['false_completion_wilson'][1]:.3f}) "
              f"| travel med {fd.get('median', nan):.0f} [{fd.get('min', nan):.0f}, {fd.get('max', nan):.0f}] "
              f"cv {fd.get('cv', nan):.3f} | min sep {t.get('min_segment_m', {}).get('min', nan):.2f} "
              f"| IoU med {t.get('map_iou', {}).get('median', nan):.4f}")
    if args.pair:
        field, a, b = args.pair
        pairs = defaultdict(dict)
        for r in rows:
            if r.get("complete") and r.get(field) is not None:
                pairs[(r["world"], r["draw"])][r["stratum"]] = r[field]
        result["paired"] = {}
        for world in sorted({k[0] for k in pairs}):
            xs = [(v[a], v[b]) for k, v in pairs.items() if k[0] == world and a in v and b in v]
            if len(xs) > 1:
                pr = paired_log_ratio([x[0] for x in xs], [x[1] for x in xs])
                result["paired"][world] = pr
                print(f"paired {field} {a}/{b} {world}: n {pr['n']} mean ratio {pr['ratio_mean']:.3f} "
                      f"upper95 {pr['ratio_upper95']:.3f} median {pr['ratio_median']:.3f}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=1, default=str))


if __name__ == "__main__":
    main()


# ---- review-panel fixes (ERRATA_2026-10-14 / PAIRED_BASELINES_PROTOCOL_P1): draw as the unit,
# two-sided intervals, equivalence (TOST) and exact McNemar.

def paired_ratio_ci(a, b, level=0.95):
    """Geometric-mean ratio a/b over paired units with a two-sided t interval (df = n - 1)."""
    d = np.log(np.asarray(a, float) / np.asarray(b, float))
    n = len(d)
    mean = float(d.mean())
    half = float(stats.t.ppf(0.5 + level / 2, n - 1)) * float(d.std(ddof=1)) / math.sqrt(n) if n > 1 else float("nan")
    return dict(n=n, ratio=math.exp(mean), lower=math.exp(mean - half), upper=math.exp(mean + half))


def tost_ratio(a, b, margin=0.05, alpha=0.05):
    """Two one-sided t tests on log(a/b): equivalent within ±margin (ratio in [1/(1+m), 1+m]) at level alpha."""
    d = np.log(np.asarray(a, float) / np.asarray(b, float))
    n = len(d)
    se = float(d.std(ddof=1)) / math.sqrt(n)
    lo, hi = -math.log(1 + margin), math.log(1 + margin)
    p_lower = 1 - float(stats.t.cdf((d.mean() - lo) / se, n - 1)) if se > 0 else 0.0
    p_upper = float(stats.t.cdf((d.mean() - hi) / se, n - 1)) if se > 0 else 0.0
    p = max(p_lower, p_upper)
    return dict(n=n, margin=margin, p=p, equivalent=bool(p < alpha))


def mcnemar_exact(only_a, only_b):
    """Exact two-sided McNemar p-value from the discordant counts (binomial, p = 0.5)."""
    k, n = min(only_a, only_b), only_a + only_b
    return 1.0 if n == 0 else min(1.0, 2 * float(stats.binom.cdf(k, n, 0.5)))


def by_draw(rows, value):
    """Average `value(row)` over the strata of each draw: {(world, draw): mean} (draw = unit)."""
    acc = defaultdict(list)
    for r in rows:
        acc[(r["world"], r["draw"])].append(value(r))
    return {k: float(np.mean(v)) for k, v in acc.items()}
