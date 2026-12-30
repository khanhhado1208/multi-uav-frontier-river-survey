"""E9 post-hoc separation audit: segment distance, same-step distance and coincident recovery."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import separation_audit_e9 as e9  # noqa: E402


def test_segment_distance_catches_a_crossing_between_steps():
    # two UAVs swap sides during one step: endpoints are 20 m apart, paths cross at tau = 0.5
    p0, p1 = np.array([0.0, 0.0]), np.array([20.0, 0.0])
    q0, q1 = np.array([20.0, 0.0]), np.array([0.0, 0.0])
    assert e9.segment_distance(p0, p1, q0, q1) == 0.0
    # parallel moves keep their lateral offset
    assert abs(e9.segment_distance(p0, p1, p0 + [0, 12.0], p1 + [0, 12.0]) - 12.0) < 1e-9


def test_audit_run_reports_minimum_step_segment_path_and_coincident_recovery(tmp_path):
    ids = ["quadrotor0", "quadrotor1", "quadrotor2"]
    steps = [
        dict(positions={ids[0]: [0.0, 0.0, 25.0], ids[1]: [0.0, 30.0, 25.0], ids[2]: [0.0, 60.0, 25.0]}),
        dict(positions={ids[0]: [25.0, 0.0, 25.0], ids[1]: [25.0, 0.5, 25.0], ids[2]: [25.0, 60.0, 25.0]}),
    ]
    traj = {u: [s["positions"][u][:2] for s in steps] + [[100.0, 100.0]] for u in ids}   # common recovery point
    record = dict(status="TASK_COMPLETE", steps=steps, final=dict(trajectory=traj))
    (tmp_path / "result.json").write_text(json.dumps(record))
    out = e9.audit_run(tmp_path / "result.json")
    assert abs(out["min_step_m"] - 0.5) < 1e-9 and out["min_step_at"] == dict(step=1, pair="quadrotor0-quadrotor1")
    assert out["min_segment_m"] <= 0.5 + 1e-9
    assert out["altitude_m"] == dict(min=25.0, max=25.0)
    assert out["min_path_m"] == 0.0 and out["recovery_coincident"] is True
