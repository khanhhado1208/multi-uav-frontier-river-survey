"""Before/after replay of inter-UAV separation on one reach (presentation, not evidence).

Reads two finished run directories. Per step k >= 1 the closest pair is the E9 measure

    d_k = min over pairs (i, j) of min_{tau in [0, 1]} || p_i(tau) - p_j(tau) ||,

with p(tau) the straight synchronized move from step k-1 to step k (separation_audit_e9.segment_distance).
The recovery end points come from the run's final trajectory. Top: recorded endpoints with the
closest pair joined in black when d_k is below the separation radius. Bottom: d_k against step.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
sys.path.insert(0, str(ROOT / "tools/live"))
import replay_comparison_video as rv  # noqa: E402
import separation_audit_e9 as e9  # noqa: E402
from survey_dashboard import COLOURS, UAVS  # noqa: E402


def closest_pairs(steps):
    """[(d_k, (i, j), point_i, point_j)] for k = 1..n-1, using the E9 segment distance."""
    out = []
    for k in range(1, len(steps)):
        best = None
        for a in range(len(UAVS)):
            for b in range(a + 1, len(UAVS)):
                pa0, pa1 = (np.asarray(steps[k - 1]["positions"][UAVS[a]][:2]),
                            np.asarray(steps[k]["positions"][UAVS[a]][:2]))
                pb0, pb1 = (np.asarray(steps[k - 1]["positions"][UAVS[b]][:2]),
                            np.asarray(steps[k]["positions"][UAVS[b]][:2]))
                d = e9.segment_distance(pa0, pa1, pb0, pb1)
                if best is None or d < best[0]:
                    best = (d, (a, b), pa1, pb1)
        out.append(best)
    return out


def recovery_ends(report):
    traj = report.get("final", {}).get("trajectory") or {}
    return {u: np.asarray(traj[u][-1][:2]) for u in UAVS if u in traj}


def render(panels, k, final, view, radius, title, footer):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    fig = Figure(figsize=(16, 9), dpi=100, facecolor="white")
    FigureCanvasAgg(fig)
    fig.text(.02, .965, title, fontsize=17, weight="bold", va="top")
    fig.text(.02, .915, f"Closest pair of UAVs during each synchronized move; black line: closer than {radius:g} m. "
             "UAV 1 red, 2 purple, 3 green.", fontsize=10, va="top")
    fig.text(.02, .015, footer, fontsize=9, color="#444444", va="bottom")
    for i, p in enumerate(panels):
        ax = fig.add_axes([.03 + i * .49, .36, .45, .5])
        overlay = np.zeros(p["truth"].shape + (4,))
        overlay[p["truth"]] = rv.TRUTH_RGBA
        ax.imshow(overlay, origin="lower", extent=p["extent"], interpolation="nearest")
        kk = min(k, len(p["steps"]) - 1)
        for j, (u, track) in enumerate(rv.tracks_until(p["steps"], kk).items()):
            if len(track):
                ax.plot(track[:, 0], track[:, 1], "-", color=COLOURS[j], lw=1.4)
                end = p["ends"][u] if final and u in p["ends"] else track[-1]
                ax.plot(*end, "o", color=COLOURS[j], mec="black", ms=10, alpha=.85)
        pairs = p["pairs"][:max(kk, 1)]
        if final:
            ends = list(p["ends"].values())
            gap = min(np.linalg.norm(a - b) for n, a in enumerate(ends) for b in ends[n + 1:])
            state = f"recovery: closest end points {gap:.1f} m apart"
        elif kk >= 1:
            d, _, pa, pb = pairs[-1]
            if d < radius:
                ax.plot([pa[0], pb[0]], [pa[1], pb[1]], "-", color="black", lw=2.5)
            state = f"step {kk + 1}/{len(p['steps'])} · closest pair {d:.1f} m"
        else:
            state = "launch"
        ax.set_xlim(view[:2])
        ax.set_ylim(view[2:])
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        ax.set_title(p["label"], fontsize=13, loc="left", weight="bold")
        ax.text(.01, .985, state, transform=ax.transAxes, fontsize=11, va="top",
                bbox=dict(facecolor="white", edgecolor="#999999", alpha=.9))
        ts = fig.add_axes([.06 + i * .49, .09, .41, .2])
        d_all = [q[0] for q in p["pairs"]]
        ts.plot(range(2, len(d_all) + 2), d_all, color="#bbbbbb", lw=1)
        shown = [q[0] for q in pairs] if kk >= 1 else []
        ts.plot(range(2, len(shown) + 2), shown, color="black", lw=1.8)
        ts.axhline(radius, color="#c00000", ls="--", lw=1)
        ts.text(1.2, radius + 1, f"{radius:g} m", color="#c00000", fontsize=8)
        ts.set_xlim(1, max(len(q["steps"]) for q in panels))
        ts.set_ylim(0, max(40.0, 1.1 * max(q[0] for r in panels for q in r["pairs"])))   # one scale for both
        ts.set_xlabel("step", fontsize=8)
        ts.set_ylabel("closest pair (m)", fontsize=8)
        ts.tick_params(labelsize=7)
        ts.text(.99, .95, f"minimum {min(d_all):.2f} m", transform=ts.transAxes, ha="right", va="top", fontsize=10)
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--before", type=Path, required=True)
    ap.add_argument("--after", type=Path, required=True)
    ap.add_argument("--before-label", required=True)
    ap.add_argument("--after-label", required=True)
    ap.add_argument("--world", required=True)
    ap.add_argument("--radius-m", type=float, default=10.0)
    ap.add_argument("--title", required=True)
    ap.add_argument("--footer", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seconds-per-step", type=float, default=0.5)
    ap.add_argument("--final-seconds", type=float, default=5.0)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    frames = args.out / "frames"
    frames.mkdir()
    truth, extent, _, bounds = rv.truth_and_band(args.before, args.world)
    view = (bounds[0] - 60, bounds[2] + 60, bounds[1] - 60, bounds[3] + 60)
    panels, record = [], {}
    for run, label in ((args.before, args.before_label), (args.after, args.after_label)):
        report = json.loads((run / "result.json").read_text())
        pairs = closest_pairs(report["steps"])
        audit = e9.audit_run(run / "result.json")
        panels.append(dict(steps=report["steps"], truth=truth, extent=extent, label=label, pairs=pairs,
                           ends=recovery_ends(report)))
        # The replayed minimum must equal the E9 audit's segment minimum for the same run.
        assert abs(min(q[0] for q in pairs) - audit["min_segment_m"]) < 1e-9, (run, audit["min_segment_m"])
        record[label] = dict(run_dir=str(run), status=report["status"], min_segment_m=audit["min_segment_m"],
                             min_path_m=audit.get("min_path_m"), recovery_coincident=audit.get("recovery_coincident"))
    fps, index = 10, 0
    for k in range(max(len(p["steps"]) for p in panels)):
        fig = render(panels, k, False, view, args.radius_m, args.title, args.footer)
        for _ in range(max(1, round(args.seconds_per_step * fps))):
            fig.savefig(frames / f"f{index:05d}.png")
            index += 1
    fig = render(panels, 10 ** 6, True, view, args.radius_m, args.title, args.footer)
    fig.savefig(args.out / "final.png")
    for _ in range(round(args.final_seconds * fps)):
        fig.savefig(frames / f"f{index:05d}.png")
        index += 1
    subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-framerate", str(fps), "-i", str(frames / "f%05d.png"),
                    "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    str(args.out / "separation.mp4")], check=True)
    (args.out / "REPLAY.json").write_text(json.dumps(dict(
        role="PRESENTATION_REPLAY_OF_RECORDED_OFFLINE_RUNS", world=args.world, runs=record, frames=index, fps=fps),
        indent=2) + "\n")
    print(json.dumps(record, indent=2))


if __name__ == "__main__":
    main()
