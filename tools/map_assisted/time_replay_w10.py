"""W10 (analysis only): mission time of a recorded run under a declared kinematic model.

Protocol: docs/research/survey/PHYSICAL_TIME_REPLAY_PROTOCOL_W10.md. The executor is
kinematic stop-and-shoot; this module assigns time to its recorded straight synchronized moves:

  move time   t_move(d) for a trapezoidal profile with cruise v_max and acceleration a_max
              (triangular when d < v_max^2 / a_max): t = 2 sqrt(d / a) if triangular, else
              d / v + v / a;
  yaw time    |delta yaw| / omega_max;
  capture     t_cap per step in which the UAV captured, plus t_inf per accepted frame;
  fleet sync  the step takes the slowest UAV's time (synchronized command), recovery likewise.

Inputs: `result.json` (`steps[].positions`, `steps[].yaw_deg`, `steps[].frames`, `final.trajectory`,
`steps[].certificate.task_cells` as the coverage proxy for T90/T99) and, when present,
`mission_events.jsonl` recovery legs. Nothing here changes a run or a mission.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class MotionModel:
    name: str
    v_max: float        # m/s
    a_max: float        # m/s^2
    omega_max_deg: float  # deg/s
    t_capture: float    # s per capturing step (hover and shoot)
    t_inference: float  # s per accepted frame


SETTINGS = {
    "conservative": MotionModel("conservative", 5.0, 2.0, 60.0, 2.0, 1.0),
    "fast": MotionModel("fast", 10.0, 3.0, 90.0, 1.0, 0.5),
}


def trapezoid_time(d_m, v_max, a_max):
    """Rest-to-rest time for a straight move of length d (trapezoidal, or triangular when short)."""
    d = float(d_m)
    if d <= 0.0:
        return 0.0
    d_acc = v_max * v_max / a_max          # distance needed to accelerate and decelerate
    if d <= d_acc:
        return 2.0 * math.sqrt(d / a_max)
    return d / v_max + v_max / a_max


def step_time(d_m, dyaw_deg, captured, n_frames, m: MotionModel):
    return (trapezoid_time(d_m, m.v_max, m.a_max) + abs(float(dyaw_deg)) / m.omega_max_deg
            + (m.t_capture if captured else 0.0) + m.t_inference * int(n_frames))


def replay(run_dir: Path, m: MotionModel):
    r = json.loads((Path(run_dir) / "result.json").read_text())
    steps = r["steps"]
    ids = sorted(steps[0]["positions"])
    # launch pose = first trajectory point
    prev = {u: np.asarray(r["final"]["trajectory"][u][0], float) for u in ids}
    prev_yaw = {u: float(steps[0]["yaw_deg"][u]) for u in ids}
    busy = {u: 0.0 for u in ids}
    t = 0.0
    timeline = []
    for s in steps:
        per = {}
        frames_by_uav = {u: sum(1 for f in s.get("frames", []) if f"_{u}_" in f) for u in ids}
        for u in ids:
            p = np.asarray(s["positions"][u][:2], float)
            d = float(np.linalg.norm(p - prev[u][:2]))
            dyaw = (float(s["yaw_deg"][u]) - prev_yaw[u] + 180.0) % 360.0 - 180.0
            per[u] = step_time(d, dyaw, frames_by_uav[u] > 0, frames_by_uav[u], m)
            busy[u] += per[u]
            prev[u], prev_yaw[u] = p, float(s["yaw_deg"][u])
        t += max(per.values())
        cert = s.get("certificate", {})
        # coverage proxy available in every recorded step: the certificate's task-cell count
        timeline.append(dict(step=s["step"], t_s=t, complete=bool(cert.get("complete")),
                             seen_cells=cert.get("task_cells")))
    survey_time = t
    # recovery: remaining trajectory points after the survey, synchronized per leg
    rec_time = 0.0
    n_steps = len(steps)
    traj = {u: np.asarray(r["final"]["trajectory"][u], float) for u in ids}
    n_rec = max(len(traj[u]) for u in ids) - (n_steps + 1)
    for k in range(max(n_rec, 0)):
        per = []
        for u in ids:
            pts = traj[u]
            i0, i1 = min(n_steps + k, len(pts) - 1), min(n_steps + k + 1, len(pts) - 1)
            per.append(trapezoid_time(float(np.linalg.norm(pts[i1] - pts[i0])), m.v_max, m.a_max))
        rec_time += max(per)
    seen = [x["seen_cells"] for x in timeline if x["seen_cells"] is not None]
    t90 = t99 = None
    if seen:
        final_seen = seen[-1]
        for x in timeline:
            if t90 is None and x["seen_cells"] is not None and x["seen_cells"] >= 0.9 * final_seen:
                t90 = x["t_s"]
            if t99 is None and x["seen_cells"] is not None and x["seen_cells"] >= 0.99 * final_seen:
                t99 = x["t_s"]
    frames = len(r.get("frames", []))
    return dict(run_dir=str(run_dir), status=r.get("status"), version=r.get("version"), model=asdict(m),
                steps=n_steps, survey_time_s=round(survey_time, 1), recovery_time_s=round(rec_time, 1),
                mission_time_s=round(survey_time + rec_time, 1), t90_s=t90, t99_s=t99,
                busy_s={u: round(b, 1) for u, b in busy.items()},
                balance_max_over_mean=round(max(busy.values()) / (sum(busy.values()) / len(ids)), 3),
                fleet_travel_m=round(sum(r["final"]["consumed_distance_m"].values()), 1), frames=frames,
                label="POST-HOC W10 time replay under a declared kinematic model; not a measured flight time")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", help="LABEL=run_dir")
    ap.add_argument("--settings", nargs="*", default=list(SETTINGS))
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = []
    for item in args.runs:
        label, path = item.split("=", 1)
        for name in args.settings:
            row = replay(Path(path), SETTINGS[name])
            row["label"] = label
            rows.append(row)
            print(f"{label:28s} {name:12s} mission {row['mission_time_s']:7.1f} s (survey {row['survey_time_s']:7.1f}) "
                  f"T90 {row['t90_s']} T99 {row['t99_s']} balance {row['balance_max_over_mean']} "
                  f"travel {row['fleet_travel_m']:7.1f} m frames {row['frames']}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
