"""Build the paper/thesis figures from committed evidence (no hand-typed numbers).

Usage:  python tools/paper/build_figures.py           # writes docs/paper/figures/F*.pdf and F*.png

Figures (numbered in paper order):
  F1  Certification reliability per reach, with Wilson 95 % intervals            (W4-G)
  F2  Cost against reliability: every planner under the same certificate          (P1-G)
  F3  Clearance-safety history of the configuration, audited every 0.5 m           (AC-1, F5-F11)
  F4  Map quality and certification under pose error                               (C6a-G)

PDF (vector) for the thesis/paper, PNG (200 dpi) for the repository. Colours are colour-blind safe (Okabe-Ito).
"""

from __future__ import annotations

import sys
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import paper_sources as ps  # noqa: E402

FIGURES = ps.OUT / "figures"
OKABE_ITO = ("#0072B2", "#E69F00", "#009E73", "#D55E00", "#CC79A7", "#56B4E9", "#F0E442", "#000000")
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "savefig.bbox": "tight", "pdf.fonttype": 42})


def save(fig, stem: str) -> None:
    FIGURES.mkdir(parents=True, exist_ok=True)
    # Fixed metadata so that rebuilding unchanged evidence gives byte-identical PDFs.
    fig.savefig(FIGURES / f"{stem}.pdf", metadata={"CreationDate": None, "Producer": None})
    fig.savefig(FIGURES / f"{stem}.png", dpi=200, metadata={"Software": None})
    plt.close(fig)


def f1_reliability() -> None:
    """Certified fraction per reach and condition; Oulankajoki's certified runs are all false (hatched)."""
    d = ps.load("reliability")
    reaches = (*ps.CONNECTED_REACHES, ps.DISCONNECTED_REACH)
    conditions = (("ideal_d21-d40", "ideal labels, confirmatory poses"), ("noise_d01-d40", "label noise λ = 1"))
    fig, ax = plt.subplots(figsize=(6.4, 2.8))
    width = 0.38
    for j, (suffix, label) in enumerate(conditions):
        for i, reach in enumerate(reaches):
            r = d[f"{reach}_{suffix}"]
            x = i + (j - 0.5) * width
            rate = r["certified"] / r["n"]
            lo, hi = r["wilson"]
            false = r["false_cov"] == r["certified"] and r["certified"] > 0
            ax.bar(x, rate, width, color=OKABE_ITO[j], hatch="///" if false else None,
                   edgecolor="white" if false else OKABE_ITO[j], label=label if i == 0 else None)
            ax.errorbar(x, rate, yerr=[[rate - lo], [hi - rate]], color="black", capsize=2, lw=0.8)
            ax.text(x, 0.03, f"{r['certified']}/{r['n']}", ha="center", va="bottom", fontsize=7, color="white",
                    rotation=90)
    ax.set_xticks(range(len(reaches)), [ps.reach_name(r) + ("\n(disconnected water)" if r == ps.DISCONNECTED_REACH
                                                            else "") for r in reaches])
    ax.set_ylim(0, 1.05)
    ax.set_ylabel("certified fraction")
    ax.bar(0, 0, color="white", edgecolor="grey", hatch="///", label="every certificate false")
    ax.legend(frameon=False, fontsize=7, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=3)
    save(fig, "F1_certification_reliability")


def f2_planner_tradeoff() -> None:
    """Paired travel ratio vs the frozen frontier survey (x) against certified fraction (y), one point per reach.

    Markers are offset vertically by +/-0.02 per reach so that coincident points stay visible (stated in the axis
    label); the plotted value is otherwise the measured fraction.
    """
    d = ps.load("planners")
    markers = {"ounasjoki": "o", "aurajoki": "s", "lapuanjoki": "^"}
    offset = {"ounasjoki": 0.02, "aurajoki": 0.0, "lapuanjoki": -0.02}
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    for c, (key, name, _) in enumerate(ps.PLANNERS):
        for reach in ps.CONNECTED_REACHES:
            r = d[key][reach]
            t = r["travel"]
            xerr = [[t["ratio"] - t["lower"]], [t["upper"] - t["ratio"]]]
            ax.errorbar(t["ratio"], r["certified"] / r["n"] + offset[reach], xerr=xerr,
                        fmt=markers[reach], color=OKABE_ITO[c], ms=5, lw=0.8,
                        label=name if reach == "ounasjoki" else None)
    for reach in ps.CONNECTED_REACHES:
        ref = d["019"][reach]["ref_certified"] / 20
        ax.plot(1.0, ref + offset[reach], markers[reach], color="black", ms=6, mfc="none")
    ax.plot([], [], "o", color="black", mfc="none", label="frozen frontier survey (reference)")
    for reach, m in markers.items():
        ax.plot([], [], m, color="grey", label=ps.reach_name(reach))
    ax.axvline(1.0, color="grey", lw=0.5, ls=":")
    ax.set_xscale("log")
    ax.set_xticks([0.25, 0.5, 1, 2], ["0.25", "0.5", "1", "2"])
    ax.set_xlabel("fleet travel relative to the frozen frontier survey (paired, 95 % CI)")
    ax.set_ylabel("certified fraction (20 poses)\nreaches offset ±0.02")
    ax.set_ylim(-0.05, 1.08)
    ax.legend(frameon=False, fontsize=6.5, loc="center left", bbox_to_anchor=(1.01, 0.5))
    save(fig, "F2_planner_cost_vs_reliability")


def f3_safety_history() -> None:
    """Runs whose flown mission path came within the margin / minimum of the prior surface, per configuration."""
    rows = [(ident, ps.load(name)) for name, ident, _ in ps.SAFETY_HISTORY]
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(6.4, 2.6), gridspec_kw={"width_ratios": (1.3, 1)})
    x = range(len(rows))
    ax.bar([i - 0.2 for i in x], [a["below_margin"] for _, a in rows], 0.4, color=OKABE_ITO[1],
           label=f"below {ps.MARGIN_M:.0f} m margin")
    ax.bar([i + 0.2 for i in x], [a["below_min"] for _, a in rows], 0.4, color=OKABE_ITO[3],
           label=f"below {ps.MINIMUM_M:.0f} m minimum")
    ax.set_xticks(list(x), [i for i, _ in rows])
    ax.set_ylabel("runs (of 60)")
    ax.legend(frameon=False, fontsize=7)
    ax.set_title("mission flight, audited every 0.5 m", fontsize=8)
    ax2.plot(list(x), [a["min_clearance_m"] for _, a in rows], "o-", color=OKABE_ITO[0], label="worst clearance")
    ax2.axhline(ps.MARGIN_M, color=OKABE_ITO[1], ls="--", lw=0.8)
    ax2.axhline(ps.MINIMUM_M, color=OKABE_ITO[3], ls="--", lw=0.8)
    ax2.axhline(0, color="grey", lw=0.5)
    completed = [Counter(r["status"] for r in a["rows"])[ps.CERTIFIED_STATUS] for _, a in rows]
    for i, (c, (_, a)) in enumerate(zip(completed, rows)):
        ax2.annotate(f"{c}/60", (i, a["min_clearance_m"]), textcoords="offset points", xytext=(0, 6), ha="center",
                     fontsize=6.5)
    ax2.set_xticks(list(x), [i for i, _ in rows])
    ax2.set_ylabel("worst clearance (m)")
    ax2.set_title("worst clearance; label = runs completed", fontsize=8)
    w1g = dict(rows)["W1G"]["ac1"]
    fig.text(0.0, -0.04, f"Not shown: launch-guard moves (W1G: {w1g['guard_flight_runs_below_min']} of 60 runs below "
             f"{ps.MINIMUM_M:.0f} m, worst {w1g['guard_flight_min_m']:.2f} m), the declared residual of the frozen "
             "configuration.", fontsize=7)
    save(fig, "F3_clearance_safety_history")


def f4_pose_error() -> None:
    """Median map IoU and certified count at each pose-error level."""
    d = ps.load("robustness")
    levels = (("L0", "none"), ("L1", "0.5 m, 1°"), ("L2", "1 m, 2°"), ("L3", "2 m, 5°"))
    fig, ax = plt.subplots(figsize=(3.4, 2.6))
    iou = [d[f"c6a_{k}"]["iou"] for k, _ in levels]
    ax.plot(range(len(levels)), iou, "o-", color=OKABE_ITO[0])
    for i, (k, _) in enumerate(levels):
        r = d[f"c6a_{k}"]
        ax.annotate(f"{r['certified']}/{r['n']}\ncertified", (i, iou[i]), textcoords="offset points", xytext=(0, -22),
                    ha="center", fontsize=6.5)
    ax.set_xlim(-0.5, len(levels) - 0.5)
    ax.set_xticks(range(len(levels)), [label for _, label in levels])
    ax.set_xlabel("pose error (position, attitude)")
    ax.set_ylabel("map IoU (median)")
    ax.set_ylim(0.9, 1.0)
    save(fig, "F4_pose_error_robustness")


def main() -> None:
    for build in (f1_reliability, f2_planner_tradeoff, f3_safety_history, f4_pose_error):
        build()
    print(ps.write_provenance())
    for p in sorted(FIGURES.glob("*.png")):
        print(p)


if __name__ == "__main__":
    main()
