"""Presentation replay of recorded offline runs: coverage arithmetic and track slicing only."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/map_assisted"))
import replay_comparison_video as rv  # noqa: E402


def test_final_coverage_matches_the_observation_coverage_definition(tmp_path):
    truth = np.zeros((4, 5), bool)
    truth[1:3, :] = True                       # 10 water cells
    n_obs = np.zeros((4, 5), int)
    n_obs[1, :] = 2                            # 5 observed
    n_obs[0, 0] = 1                            # observed land does not count
    np.save(tmp_path / "task_n_obs.npy", n_obs)
    seen, missed, coverage = rv.final_coverage(tmp_path, truth)
    assert coverage == 0.5 and seen.sum() == 5 and missed.sum() == 5 and not (seen & missed).any()


def test_tracks_stop_at_the_requested_step():
    steps = [{"positions": {"quadrotor0": [i, 0, 25], "quadrotor1": [i, 10, 25]}} for i in range(4)]
    tracks = rv.tracks_until(steps, 1)
    assert tracks["quadrotor0"].tolist() == [[0, 0], [1, 0]] and len(tracks["quadrotor2"]) == 0
    assert rv.fleet_travel({"consumed_distance_m": {"a": 1.5, "b": 2.5}}) == 4.0
    json.dumps(rv.TRUTH_RGBA)
