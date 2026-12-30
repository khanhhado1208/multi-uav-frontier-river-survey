"""Side-by-side replay of two recorded offline runs on the same reach (presentation, not evidence).

Reads only finished run directories (result.json, task_state_grid.npy, task_n_obs.npy) and the
world's truth water through the W2 scorer's own functions; it never runs a mission. Each frame
shows, per run, the recorded UAV endpoints up to step k, the prior centreline the run was given,
and the true water in the evaluator's span band (evaluator-only: the UAVs never see this layer).
The last frames reveal each run's final map against that truth:

    seen water   = truth & (n_obs > 0)          (blue)
    missed water = truth & (n_obs == 0)         (red)
    observation coverage = |seen| / |truth|     (the W2/C1 'observation_coverage' definition)

No intermediate maps are drawn because the runs stored only their final map; the animation
therefore says "final map" on the reveal frames and shows tracks only before them.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import textwrap
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
sys.path.insert(0, str(ROOT / "tools/live"))
import map_scoring_w2 as ms  # noqa: E402
from survey_dashboard import COLOURS, UAVS  # noqa: E402

TRUTH_RGBA = (0.62, 0.79, 0.88, 1.0)
SEEN_RGBA = (0.03, 0.32, 0.61, 1.0)
MISSED_RGBA = (0.84, 0.15, 0.16, 1.0)


def truth_and_band(run_dir: Path, world: str):
    """(truth grid, extent, true prior XY) on the run's own grid, exactly as W2 scores it."""
    from shapely.geometry import LineString

    report = json.loads((run_dir / "result.json").read_text())
    grid = report["task_map_grid"]
    origin, cell_m, rows, cols = np.asarray(grid["origin"], float), float(grid["cell_m"]), grid["rows"], grid["cols"]
    span_m = float(report.get("span_m", 450.0))
    ms.sim.select_world(world)
    ctx = ms.pm.setup_mission(span_m)
    raw = json.loads(ms.pm.PRIOR_PATH.read_text())
    sel = json.loads((ROOT / raw["source_corridor_selection"]["path"]).read_text())
    water_all = ms.te.load_p_task(ms.sim.select_world(world)["p_task"], np.asarray(sel["origin_epsg3067"], float))
    band_water = ms.te.span_truth_water(water_all, ctx.prior, span_m)
    truth = ms.truth_grid(band_water, origin, cell_m, rows, cols)
    section = LineString([ctx.prior.point_at_s(x) for x in np.linspace(0.0, span_m, 91)])
    extent = (origin[0], origin[0] + cols * cell_m, origin[1], origin[1] + rows * cell_m)
    return truth, extent, np.asarray(section.coords), band_water.bounds


def prior_line(world: str, prior_path: Path, span_m: float = 450.0):
    """Centreline the run was given, in the mission frame: the prior file is in the corridor frame,
    and setup_mission re-expresses it, so the line is sampled from the mission's own prior object."""
    ms.sim.select_world(world)
    original = ms.pm.PRIOR_PATH
    try:
        ms.pm.PRIOR_PATH = Path(prior_path)
        prior = ms.pm.setup_mission(span_m).prior
        return np.asarray([prior.point_at_s(x)[:2] for x in np.linspace(0.0, span_m, 91)])
    finally:
        ms.pm.PRIOR_PATH = original
        ms.sim.select_world(world)


def final_coverage(run_dir: Path, truth: np.ndarray):
    """(seen, missed, observation coverage) of a run's final map against the truth grid."""
    n_obs = np.load(run_dir / "task_n_obs.npy")
    seen, missed = truth & (n_obs > 0), truth & (n_obs == 0)
    return seen, missed, float(seen.sum() / max(truth.sum(), 1))


def tracks_until(steps, k):
    """{uav: (n, 2) recorded endpoints of steps 0..k}."""
    return {u: np.asarray([s["positions"][u][:2] for s in steps[:k + 1] if u in s["positions"]]) for u in UAVS}


def fleet_travel(step):
    return sum(step.get("consumed_distance_m", {}).values())


def render_frame(panels, k, reveal, view, title, footer, figsize=(16, 9), note=None):
    """One frame; `panels` = list of dicts with steps, truth, extent, prior_xy, label, final, verdict."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    fig = Figure(figsize=figsize, dpi=100, facecolor="white")
    FigureCanvasAgg(fig)
    fig.text(.02, .965, title, fontsize=17, weight="bold", va="top")
    fig.text(.02, .02, footer, fontsize=9, color="#444444", va="bottom")
    for i, p in enumerate(panels):
        ax = fig.add_axes([.03 + i * .49, .1, .45, .74] if len(panels) > 1 else [.03, .1, .62, .74])
        overlay = np.zeros(p["truth"].shape + (4,))
        if reveal:
            overlay[p["final"][0]] = SEEN_RGBA
            overlay[p["final"][1]] = MISSED_RGBA
        else:
            overlay[p["truth"]] = TRUTH_RGBA
        ax.imshow(overlay, origin="lower", extent=p["extent"], interpolation="nearest")
        ax.plot(p["true_xy"][:, 0], p["true_xy"][:, 1], ":", color="#555555", lw=1)
        if p["prior_xy"] is not None:
            ax.plot(p["prior_xy"][:, 0], p["prior_xy"][:, 1], "--", color="black", lw=1.4)
        kk = min(k, len(p["steps"]) - 1)
        for j, (u, track) in enumerate(tracks_until(p["steps"], kk).items()):
            if len(track):
                ax.plot(track[:, 0], track[:, 1], "-", color=COLOURS[j], lw=1.6)
                ax.plot(*track[-1], "o", color=COLOURS[j], mec="black", ms=9)
        ax.set_xlim(view[:2])
        ax.set_ylim(view[2:])
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        ax.set_xlabel("World east (m)", fontsize=8)
        ax.set_ylabel("World north (m)", fontsize=8)
        step = p["steps"][kk]
        ax.set_title(p["label"], fontsize=13, loc="left", weight="bold")
        state = (p["verdict"] if reveal else
                 f"step {kk + 1}/{len(p['steps'])} · fleet travel {fleet_travel(step):,.0f} m")
        ax.text(.01, .985, state, transform=ax.transAxes, fontsize=11, va="top",
                bbox=dict(facecolor="white", edgecolor="#999999", alpha=.9))
    shifted = panels[0]["prior_xy"] is not None
    legend = ("Light blue: true water in the survey band (evaluator only) · "
              + ("dashed: centreline given to the planner (GIS, shifted) · " if shifted else "")
              + "dotted: GIS centreline · lines: recorded UAV endpoints (UAV 1 red, 2 purple, 3 green)"
              if not reveal else "Final map · blue: water the fleet observed · red: water no camera observed")
    fig.text(.02, .905, legend, fontsize=10, va="top")
    if note and reveal:
        fig.text(.6, .8, "\n".join(textwrap.wrap(note, 52)), fontsize=12, va="top", linespacing=1.4)
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--left", type=Path, required=True)
    ap.add_argument("--right", type=Path, help="omit for a single-run replay")
    ap.add_argument("--left-label", required=True)
    ap.add_argument("--right-label")
    ap.add_argument("--world", required=True)
    ap.add_argument("--shifted-prior", type=Path, help="prior JSON the runs were given, if not the GIS prior")
    ap.add_argument("--note", help="text shown beside a single-run final map")
    ap.add_argument("--title", required=True)
    ap.add_argument("--footer", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seconds-per-step", type=float, default=0.5)
    ap.add_argument("--reveal-seconds", type=float, default=5.0)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    frames = args.out / "frames"
    frames.mkdir()
    truth, extent, true_xy, bounds = truth_and_band(args.left, args.world)
    shifted = None
    if args.shifted_prior is not None:
        shifted = prior_line(args.world, args.shifted_prior)
        offset = np.linalg.norm(shifted - true_xy[:, :2], axis=1)
        if not np.allclose(offset, offset.mean(), atol=6.0):
            raise ValueError(f"shifted prior is not a parallel offset: {offset.min():.1f}-{offset.max():.1f} m")
    pad = 90.0
    view = (bounds[0] - pad, bounds[2] + pad, bounds[1] - pad, bounds[3] + pad)
    panels, record = [], {}
    runs = [(args.left, args.left_label)] + ([(args.right, args.right_label)] if args.right else [])
    for run, label in runs:
        report = json.loads((run / "result.json").read_text())
        seen, missed, coverage = final_coverage(run, truth)
        travel = sum(report["final"]["consumed_distance_m"].values())   # includes recovery legs
        certified = report["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
        verdict = (f"{'Certified complete' if certified else 'Not certified'} · water observed "
                   f"{100 * coverage:.0f} % · fleet travel {travel:,.0f} m")
        panels.append(dict(steps=report["steps"], truth=truth, extent=extent, prior_xy=shifted, true_xy=true_xy,
                           label=label, final=(seen, missed), verdict=verdict))
        record[label] = dict(run_dir=str(run), status=report["status"], observation_coverage=coverage,
                             fleet_travel_m=travel, steps=len(report["steps"]))
    fps = 10
    n_steps = max(len(p["steps"]) for p in panels)
    index = 0
    for k in range(n_steps):
        fig = render_frame(panels, k, False, view, args.title, args.footer, note=args.note)
        for _ in range(max(1, round(args.seconds_per_step * fps))):
            fig.savefig(frames / f"f{index:05d}.png")
            index += 1
    fig = render_frame(panels, n_steps - 1, True, view, args.title, args.footer, note=args.note)
    fig.savefig(args.out / "final_reveal.png")
    for _ in range(round(args.reveal_seconds * fps)):
        fig.savefig(frames / f"f{index:05d}.png")
        index += 1
    subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-framerate", str(fps), "-i", str(frames / "f%05d.png"),
                    "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    str(args.out / "comparison.mp4")], check=True)
    (args.out / "REPLAY.json").write_text(json.dumps(dict(
        role="PRESENTATION_REPLAY_OF_RECORDED_OFFLINE_RUNS", world=args.world, runs=record,
        shifted_prior=str(args.shifted_prior), frames=index, fps=fps,
        note="tracks are recorded step endpoints; only final maps exist and are shown on the reveal frames"),
        indent=2) + "\n")
    print(json.dumps(record, indent=2))


if __name__ == "__main__":
    main()
