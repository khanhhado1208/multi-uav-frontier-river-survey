"""E9 (POST-HOC): minimum inter-UAV horizontal separation in recorded frontier survey runs.

Gap W1 of the frontier-core audit (docs/research/survey/FRONTIER_CORE_GAP_AUDIT_2026-10-13.md):
the 016/017/019 executors check terrain and canopy clearance (E7) but never the distance between
UAVs, which all fly at the same altitude. This tool measures, after the fact, from each run's
`result.json`:

* `min_step_m`   — minimum pairwise horizontal distance between UAV positions recorded at the
                   same survey step (`steps[k].positions`), i.e. the configurations the executor
                   actually commanded;
* `min_segment_m`— minimum distance between the straight segments two UAVs fly during the same
                   step (positions k-1 -> k), the quantity the buffered-Voronoi filter of the
                   021 package bounds (`minimum_segment_separation`);
* `min_path_m`   — minimum over the full recorded 2-D trajectories including recovery
                   (`final.trajectory`), taken point-to-point at the same index;
* `recovery_coincident` — whether two UAVs end at the same recovery point (< 1 m apart).

All distances are horizontal (world XY, metres); altitude is reported separately. The numbers
describe recorded runs; they are not a safety guarantee and are labelled POST-HOC in every
output. Nothing is re-simulated.
"""
import argparse
import json
from pathlib import Path

import numpy as np

# Default roots of the standalone audit (historical 017/019 runs, kept in the research archive); the campaign
# drivers call audit_run() per run directory and never use these.
ROOTS = (
    "results/analysis/SUCCESSOR-017",
    "results/analysis/SUCCESSOR-019",
)


def segment_distance(p0, p1, q0, q1, samples=33):
    """Minimum distance between two straight segments traversed synchronously (same tau).

    Both UAVs move from their old to their new position during one step; the executors command
    straight synchronized moves, so the relevant quantity is min over tau of |p(tau) - q(tau)|,
    which is the minimum of a convex function of tau and is sampled densely here.
    """
    tau = np.linspace(0.0, 1.0, samples)[:, None]
    p = p0 + tau * (p1 - p0)
    q = q0 + tau * (q1 - q0)
    return float(np.linalg.norm(p - q, axis=1).min())


def audit_run(result_path):
    r = json.loads(Path(result_path).read_text())
    ids = sorted(r["final"]["trajectory"]) if "trajectory" in r.get("final", {}) else sorted(r["steps"][0]["positions"])
    out = dict(path=str(result_path), status=r.get("status"), mode=r.get("mode"),
               world=r.get("world") or r.get("contract", {}).get("world"),
               n_uavs=len(ids), steps=len(r.get("steps", [])))
    S = np.asarray([[s["positions"][u] for u in ids] for s in r.get("steps", [])], float)
    if S.size:
        out["altitude_m"] = dict(min=float(S[:, :, 2].min()), max=float(S[:, :, 2].max())) if S.shape[2] > 2 else None
        best_step, best_seg = (np.inf, None, None), (np.inf, None, None)
        for a in range(len(ids)):
            for b in range(a + 1, len(ids)):
                d = np.linalg.norm(S[:, a, :2] - S[:, b, :2], axis=1)
                k = int(d.argmin())
                if d[k] < best_step[0]:
                    best_step = (float(d[k]), k, f"{ids[a]}-{ids[b]}")
                for k in range(1, len(S)):
                    ds = segment_distance(S[k - 1, a, :2], S[k, a, :2], S[k - 1, b, :2], S[k, b, :2])
                    if ds < best_seg[0]:
                        best_seg = (ds, k, f"{ids[a]}-{ids[b]}")
        out.update(min_step_m=best_step[0], min_step_at=dict(step=best_step[1], pair=best_step[2]),
                   min_segment_m=best_seg[0], min_segment_at=dict(step=best_seg[1], pair=best_seg[2]))
    traj = r.get("final", {}).get("trajectory")
    if traj:
        T = {u: np.asarray(traj[u], float)[:, :2] for u in ids}
        n = min(len(t) for t in T.values())
        best = np.inf
        for a in range(len(ids)):
            for b in range(a + 1, len(ids)):
                best = min(best, float(np.linalg.norm(T[ids[a]][:n] - T[ids[b]][:n], axis=1).min()))
        ends = np.asarray([T[u][-1] for u in ids])
        out.update(min_path_m=best,
                   recovery_coincident=bool(any(np.linalg.norm(ends[a] - ends[b]) < 1.0
                                                for a in range(len(ids)) for b in range(a + 1, len(ids)))))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path,
                    default=Path("results/analysis/SEPARATION-E9/separation_e9_posthoc.json"))
    ap.add_argument("--roots", nargs="*", default=list(ROOTS))
    ap.add_argument("--required-separation-m", type=float, default=10.0,
                    help="the 021 joint-safety separation, used only to count violations in the summary")
    args = ap.parse_args()
    rows, seen = [], set()
    for root in args.roots:
        for p in sorted(Path(root).glob("*/*/result.json")):
            key = p.parent.name
            if key in seen:      # the same run copied to several trees
                continue
            seen.add(key)
            try:
                rows.append(audit_run(p))
            except Exception as exc:  # a malformed record is reported, not skipped silently
                rows.append(dict(path=str(p), error=repr(exc)))
    ok = [x for x in rows if "min_step_m" in x]
    summary = dict(
        label="POST-HOC E9: inter-UAV separation measured from recorded runs; not a guarantee",
        runs=len(rows), measured=len(ok),
        runs_below_required_step=sum(x["min_step_m"] < args.required_separation_m for x in ok),
        runs_below_required_segment=sum(x["min_segment_m"] < args.required_separation_m for x in ok),
        runs_with_coincident_recovery=sum(bool(x.get("recovery_coincident")) for x in ok),
        required_separation_m=args.required_separation_m,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(summary=summary, runs=rows), indent=1))
    print(json.dumps(summary, indent=1))
    for x in sorted(ok, key=lambda x: x["min_step_m"]):
        path_m = x.get("min_path_m", float("nan"))
        print(f"{x['min_step_m']:7.2f} m step | {x['min_segment_m']:7.2f} m segment | {path_m:7.2f} m path "
              f"| recov-coincident {str(x.get('recovery_coincident')):5s} | {x['status']} "
              f"| {Path(x['path']).parent.name}")


if __name__ == "__main__":
    main()
