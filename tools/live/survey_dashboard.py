"""Shared, read-only frontier dashboard in the mission's world frame.

Adapters expose recorded facts only. A missing ledger or phase stays unavailable;
capture poses never substitute for more recent executed endpoint telemetry.
This module imports no controller, simulator or evaluator.
"""

from __future__ import annotations

import json
import textwrap
from pathlib import Path

import numpy as np

UAVS = ("quadrotor0", "quadrotor1", "quadrotor2")
# UAV 2 was orange (#ff7f00) until recording R2, where its simulator marker rendered yellow.
COLOURS = ("#e41a1c", "#984ea3", "#1a9850")
PALETTE = ("#efefef", "#d8c7a0", "#9ecae1", "#fdd0a2", "#08519c", "#5a5a5a", "#6a51a3")
COLOUR_NAMES = ("red", "purple", "green")
TITLES = {"Frontier": "Frontier-based semantic river survey with three UAVs"}
SUBTITLE = ("Simulation only · Unreal Engine with Project AirSim · kinematic pose commands · "
            "SegFormer water segmentation · no hardware, no generated imagery")
LABELS = ("Unobserved", "Observed non-target", "Observed target", "Inferred target",
          "Survey completed", "Elevated", "Below plane")


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}


def last(events, kind):
    return next((e for e in reversed(events) if e.get("kind") == kind), {})


def tracks_from(events):
    """Recorded world east/north endpoints in metres, including recovery commands."""
    tracks = {u: [] for u in UAVS}
    for event in events:
        if event.get("kind") in ("start", "step", "recovery_leg", "terminal"):
            for u, position in (event.get("positions") or {}).items():
                if u in tracks:
                    tracks[u].append(position[:2])
    return tracks


def closest_pair_m(tracks):
    """Smallest horizontal distance (m) between the UAVs' latest recorded endpoints, or None."""
    latest = [np.asarray(t[-1], dtype=float) for t in tracks.values() if len(t)]
    pairs = [np.linalg.norm(a - b) for i, a in enumerate(latest) for b in latest[i + 1:]]
    return float(min(pairs)) if pairs else None


def mask_outline(mask):
    """Boolean image of the mask's boundary pixels, thickened to ~3 px for display.

    The water mask is drawn as an outline, not a tint: on a river image a blue tint over blue water
    is indistinguishable from the water itself.
    """
    m = np.asarray(mask, dtype=bool)
    p = np.pad(m, 1, mode="edge")
    interior = m & p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
    edge = m & ~interior
    q = np.pad(edge, 1)
    return edge | q[:-2, 1:-1] | q[2:, 1:-1] | q[1:-1, :-2] | q[1:-1, 2:]


def prior_view_extent(prior_xy, grid_extent, margin_m=120.0):
    """Fixed map limits from the declared prior centreline (known before any observation) + margin.

    Never fitted to observed cells or trajectories; clipped to the declared grid. None without a prior.
    """
    prior = np.asarray(prior_xy, dtype=float)
    if prior.ndim != 2 or len(prior) < 2 or grid_extent is None:
        return None
    x0, x1 = prior[:, 0].min() - margin_m, prior[:, 0].max() + margin_m
    y0, y1 = prior[:, 1].min() - margin_m, prior[:, 1].max() + margin_m
    gx0, gx1, gy0, gy1 = grid_extent
    return (max(x0, gx0), min(x1, gx1), max(y0, gy0), min(y1, gy1))


def markers_enabled(package):
    """True when the simulator view drew the coloured airframe markers (viewport status, run/live)."""
    return "markers" in read_json(Path(package) / "live" / "viewport_status.json")


def frontier_data(state):
    """Adapt the existing observer without changing snapshot selection or science."""
    reader = state.r
    events = reader.events
    start, step, terminal = (last(events, k) for k in ("start", "step", "terminal"))
    snap = state.snapshot()
    grid, meta = snap if snap else (None, start.get("task_map_grid", {}))
    captures = {}
    for e in events:
        if e.get("kind") == "capture" and e.get("accepted"):
            captures[e["uav"]] = e
    ledger = terminal or step
    phase = "TERMINAL" if terminal else "RECOVERY" if last(events, "recovery_leg") else step.get("phase")
    run_name = reader.package.parent.name if reader.package.name == "run" else reader.package.name
    return dict(method="Frontier", mission=reader.mission, run=run_name,
                grid=grid, meta=meta, certificate=meta.get("certificate", ledger.get("certificate", {})),
                tracks=tracks_from(events), frames=captures, capture_step=step.get("step"), phase=phase,
                execution_step=step.get("step"), status=terminal.get("status"),
                consumed=ledger.get("consumed_distance_m", {}), images=ledger.get("inferences", {}),
                usable=start.get("usable_m"), image_budget=start.get("inference_budget_per_uav"),
                ledger_source="Mission ledger", recovery=terminal.get("recovery_confirmed"),
                pose_source="Executed endpoints",
                plan={} if phase in ("TERMINAL", "RECOVERY") else last(events, "planning"),
                safety=[e for e in events if phase not in ("TERMINAL", "RECOVERY")
                        and e.get("kind") == "safety" and e.get("accepted")
                        and e.get("step") == step.get("step", -1) + 1],
                prior=start.get("prior_span", {}).get("vertices_xy_m", []), stations=start.get("stations", []),
                markers=markers_enabled(reader.package))


def figure_size(geometry=None, compact=False):
    if geometry:
        from re import match
        size = match(r"(\d+)x(\d+)", geometry)
        if size and int(size[1]) / int(size[2]) < 1.3:
            return (9, 9.5)
    return (16, 5) if compact else (16, 9)


def render(data, *, figsize=(16, 9), status=""):
    """Render both methods with identical geometry, metric scale and state colours.

    Map limits are the full declared grid, never fitted to observed cells or
    trajectory length. Camera overlays use the same >0.5 mask and opacity.
    """
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle
    from PIL import Image

    fig = Figure(figsize=figsize, dpi=100, facecolor="white")
    FigureCanvasAgg(fig)
    fig.survey_dashboard = True
    portrait = figsize[0] / figsize[1] < 1.3
    title = TITLES.get(data["method"], f"{data['method']} | Semantic multi-UAV survey")
    fig.text(.025, .975, title, fontsize=14, weight="bold", va="top")
    # Wrap to the pane: the figure follows the user's window, so a fixed one-line subtitle is clipped
    # on narrow (portrait) panes. Width in characters ~ figure pixels / (0.62 em at 100 dpi).
    chars = lambda pt: max(40, int(figsize[0] * 100 / (0.62 * pt * 100 / 72)))  # noqa: E731
    subtitle = textwrap.wrap(SUBTITLE, chars(9))
    fig.text(.025, .94, "\n".join(subtitle), fontsize=9, va="top", linespacing=1.2)
    fig.text(.025, .94 - .022 * len(subtitle) - .004, f"Run: {data['run']} · newest available mission data",
             fontsize=8, color="#555555", va="top")
    for i, u in enumerate(UAVS):
        box = [.025 + i * .325, .685, .30, .17] if portrait else [.015, .66 - i * .265, .25, .20]
        ax = fig.add_axes(box, label=u)
        ax.axis("off")
        frame = data["frames"].get(u)
        title = f"UAV {i + 1} · no admitted capture"
        if frame and data.get("mission"):
            try:
                with Image.open(Path(data["mission"]) / frame["rgb"]) as im:
                    rgb = np.asarray(im.convert("RGB"), dtype=float) / 255
                evidence = np.load(Path(data["mission"]) / frame["evidence"], allow_pickle=False)
                mask = evidence > .5
                if mask.shape != rgb.shape[:2]:
                    raise ValueError("Capture and evidence dimensions differ")
                rgb[mask_outline(mask)] = np.array([1., .84, 0.])
                ax.imshow(rgb, interpolation="nearest")
                title = f"UAV {i + 1} · predicted water: yellow outline"
            except (OSError, ValueError, KeyError):
                title = f"UAV {i + 1} · capture unavailable"
        ax.set_title(title, fontsize=8, loc="left", color=COLOURS[i], weight="bold")
    ax = fig.add_axes([.075, .16, .56, .49] if portrait else [.32, .12, .40, .71], label="task_map")
    grid, meta = data.get("grid"), data.get("meta", {})
    origin = meta.get("origin", meta.get("origin_xy_m"))
    extent = None
    if origin is not None and "cell_m" in meta and (grid is not None or {"rows", "cols"} <= meta.keys()):
        rows, cols = grid.shape if grid is not None else (meta["rows"], meta["cols"])
        ox, oy = origin
        cell = meta["cell_m"]
        extent = (ox, ox + cols * cell, oy, oy + rows * cell)
    if grid is not None and extent is not None:
        ax.imshow(grid, origin="lower", extent=extent, interpolation="nearest",
                  cmap=ListedColormap(PALETTE), norm=BoundaryNorm(np.arange(-.5, 7), 7))
    for i, u in enumerate(UAVS):
        track = np.asarray(data["tracks"].get(u, []))
        if len(track):
            ax.plot(track[:, 0], track[:, 1], color=COLOURS[i], lw=1)
            ax.plot(*track[-1], "o", color=COLOURS[i], mec="black", ms=9)
            ax.text(*track[-1], str(i + 1), color="white", ha="center", va="center", fontsize=6, weight="bold")
    prior = np.asarray(data.get("prior", []))
    if len(prior):
        ax.plot(prior[:, 0], prior[:, 1], "--", color="#333333", lw=.8)
    for station in data.get("stations", []):
        ax.plot(*station[:2], "s", mfc="white", mec="black", ms=5)
    for cluster in data.get("plan", {}).get("frontier_clusters", []):
        ax.plot(*cluster["centre"][:2], "x", color="#c00000", ms=5)
    for candidate in data.get("plan", {}).get("candidates", []):
        ax.plot(*candidate["xyz"][:2], ".", color="#555555", ms=2)
    for event in data.get("safety", []):
        track = data["tracks"].get(event["uav"], [])
        if track and event.get("target"):
            ax.annotate("", xy=event["target"][:2], xytext=track[-1],
                        arrowprops=dict(arrowstyle="->", color=COLOURS[UAVS.index(event["uav"])], lw=1))
    for u, selection in (data.get("plan", {}).get("selected") or {}).items():
        if u in UAVS:
            ax.plot(*selection["xyz"][:2], "*", color=COLOURS[UAVS.index(u)], mec="black", ms=10)
    view = prior_view_extent(data.get("prior", []), extent) if data["method"] == "Frontier" else None
    limits = view or extent
    if limits:
        ax.set_xlim(limits[:2])
        ax.set_ylim(limits[2:])
    ax.set_aspect("equal")
    ax.set_xlabel("World east (m)", fontsize=8)
    ax.set_ylabel("World north (m)", fontsize=8)
    ax.tick_params(labelsize=7)
    ax.set_title(("Shared task map · fixed extent around the prior centreline" if view else
                  "Shared task map · fixed extent") if grid is not None else "Waiting for shared task map",
                 fontsize=9, loc="left")
    x, y, dy = (.685, .657, .023) if portrait else (.76, .85, .025)
    font = 8 if portrait or figsize[1] > 5 else 7

    def line(value, bold=False, colour="black"):
        nonlocal y
        fig.text(x, y, str(value), fontsize=font, weight="bold" if bold else "normal", color=colour, va="top")
        y -= dy

    line("MISSION STATUS", True)
    line(f"Phase: {data.get('phase') or 'unavailable'}")
    execution_step, capture_step = data.get("execution_step"), data.get("capture_step")
    line(f"Execution step: {execution_step if execution_step is not None else 'unavailable'}")
    line(f"Map update: {capture_step if capture_step is not None else 'unavailable'}")
    line(f"Pose source: {data['pose_source'].lower()}")
    y -= dy * .3
    line(data["ledger_source"], True)
    for i, u in enumerate(UAVS):
        used, count = data["consumed"].get(u), data["images"].get(u)
        distance = "unavailable" if used is None else f"{used:,.0f} / {data.get('usable') or '?'} m"
        images = "unavailable" if count is None else f"{count} / {data.get('image_budget') or '?'}"
        line(f"UAV {i + 1}: {distance} flown", colour=COLOURS[i])
        line(f"   Images: {images}")
    closest = closest_pair_m(data["tracks"])
    line(f"Closest UAV pair: {'unavailable' if closest is None else f'{closest:,.1f} m'}")
    y -= dy * .3
    cert = data["certificate"]
    line("MAP CERTIFICATE", True)
    line(f"Complete: {cert.get('complete', 'unavailable')}")
    line(f"Frontier clusters: {cert.get('frontier_clusters', '?')}")
    line(f"Unseen centreline: {cert.get('centreline_unseen_cells', '?')}")
    line(f"Recovery confirmed: {data.get('recovery') if data.get('recovery') is not None else 'unavailable'}")
    y -= dy * .3
    line("TASK MAP STATES", True)
    for colour, label in zip(PALETTE, LABELS):
        fig.add_artist(Rectangle((x, y - .012), .013, .012, transform=fig.transFigure,
                                 facecolor=colour, edgecolor="#555555", lw=.4))
        fig.text(x + .02, y, label, fontsize=font, va="top")
        y -= dy * .8
    footer = data.get("status") or status or "Waiting for mission observations"
    footer = footer.replace("_", " ").capitalize()
    fig.text(.025, .075, "\n".join(textwrap.wrap(footer, 100 if portrait else 170)), fontsize=8, va="top")
    legend = "Lines: recorded endpoints · circles: latest pose · square: station · star: selected target"
    if data.get("markers"):
        names = ", ".join(f"UAV {i + 1} ({name})" for i, name in enumerate(COLOUR_NAMES))
        legend += f" · Simulator view: dots mark {names}; a display overlay, never in the UAV cameras"
    fig.text(.025, .012, "\n".join(textwrap.wrap(legend, chars(7))), fontsize=7, color="#555555", va="bottom")
    return fig
