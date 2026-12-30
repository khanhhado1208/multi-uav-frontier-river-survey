"""W10: trapezoidal/triangular move time, step time components, and a two-step replay by hand."""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import time_replay_w10 as tr  # noqa: E402


def test_move_time_triangular_and_trapezoidal_and_zero():
    m = tr.SETTINGS["conservative"]            # v 5, a 2 -> d_acc = 12.5 m
    assert tr.trapezoid_time(0.0, m.v_max, m.a_max) == 0.0
    assert abs(tr.trapezoid_time(12.5, m.v_max, m.a_max) - 2 * math.sqrt(12.5 / 2.0)) < 1e-12   # = 5 s
    assert abs(tr.trapezoid_time(12.5, m.v_max, m.a_max) - (12.5 / 5 + 5 / 2)) < 1e-12          # continuous at d_acc
    assert abs(tr.trapezoid_time(25.0, m.v_max, m.a_max) - (25.0 / 5 + 5 / 2)) < 1e-12          # 7.5 s


def test_step_time_adds_yaw_capture_and_inference():
    m = tr.SETTINGS["fast"]                    # omega 90 deg/s, t_cap 1, t_inf 0.5
    assert abs(tr.step_time(0.0, 90.0, True, 1, m) - (1.0 + 1.0 + 0.5)) < 1e-12
    assert abs(tr.step_time(0.0, 0.0, False, 0, m)) < 1e-12


def test_replay_by_hand(tmp_path):
    m = tr.SETTINGS["conservative"]
    ids = ["quadrotor0", "quadrotor1"]
    launch = {ids[0]: [0.0, 0.0], ids[1]: [0.0, 30.0]}
    steps = [
        dict(step=0, positions={ids[0]: [25.0, 0.0, 25.0], ids[1]: [0.0, 30.0, 25.0]},
             yaw_deg={u: 0.0 for u in ids}, frames=["step000_quadrotor0_rgb.png"], certificate=dict(task_cells=50)),
        dict(step=1, positions={ids[0]: [25.0, 0.0, 25.0], ids[1]: [12.5, 30.0, 25.0]},
             yaw_deg={ids[0]: 0.0, ids[1]: 60.0}, frames=["step001_quadrotor1_rgb.png"],
             certificate=dict(task_cells=100)),
    ]
    traj = {ids[0]: [launch[ids[0]], [25.0, 0.0], [25.0, 0.0], [0.0, 0.0]],            # one recovery leg of 25 m
            ids[1]: [launch[ids[1]], [0.0, 30.0], [12.5, 30.0], [12.5, 30.0]]}
    r = dict(status="X", version="t", steps=steps, final=dict(trajectory=traj, consumed_distance_m={u: 0 for u in ids}),
             frames=[1, 2])
    (tmp_path / "result.json").write_text(json.dumps(r))
    out = tr.replay(tmp_path, m)
    # step 0: uav0 moves 25 m (7.5 s) + capture 2 + inference 1 = 10.5; uav1 idle -> 10.5
    # step 1: uav1 moves 12.5 m (5 s) + yaw 60 deg at 60 deg/s (1 s) + capture 2 + inference 1 = 9; uav0 0 -> 9
    assert abs(out["survey_time_s"] - 19.5) < 1e-9
    assert abs(out["recovery_time_s"] - 7.5) < 1e-9                       # 25 m leg, trapezoidal
    assert abs(out["mission_time_s"] - 27.0) < 1e-9
    assert out["t90_s"] == 19.5 and out["t99_s"] == 19.5                   # 100 cells reached at step 1
    assert out["busy_s"][ids[0]] == 10.5 and out["busy_s"][ids[1]] == 9.0
