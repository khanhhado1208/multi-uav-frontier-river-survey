"""W2 map scoring: analytic channel, one-cell shift, missing stretch, confusion, firewall."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import map_scoring_w2 as w2  # noqa: E402

from semantic_uav_coverage import spatial_task_map as stm  # noqa: E402

CELL = 2.0


def channel(rows=40, cols=100, half_width_cells=5, row0=None):
    """Truth: a straight channel along x of width 2*half_width_cells cells, centred on row0."""
    g = np.zeros((rows, cols), bool)
    r0 = rows // 2 if row0 is None else row0
    g[r0 - half_width_cells:r0 + half_width_cells, :] = True
    return g


def state_from(target_mask):
    state = np.full(target_mask.shape, stm.OBSERVED_NON_TARGET, np.int8)
    state[target_mask] = stm.OBSERVED_TARGET
    return state


def test_identical_map_scores_perfectly():
    truth = channel()
    state = state_from(truth)
    n_obs = np.ones_like(truth, int)
    s = w2.score_grids(state, n_obs, truth, CELL)
    assert s["iou"] == 1.0 and s["precision"] == 1.0 and s["recall"] == 1.0
    assert s["observation_coverage"] == 1.0 and s["area_error_m2"] == 0
    assert s["bank_line_distance_m"]["median"] == 0.0 and s["bank_line_distance_m"]["max"] == 0.0
    assert s["hidden_water_cells"] == 0


def test_one_cell_sideways_shift_gives_hand_computed_iou_and_two_metre_bank_distance():
    truth = channel(half_width_cells=5)            # 10 rows wide
    shifted = channel(half_width_cells=5, row0=21)   # shifted by one row (2 m)
    s = w2.score_grids(state_from(shifted), np.ones_like(truth, int), truth, CELL)
    # overlap 9 rows, union 11 rows
    assert abs(s["iou"] - 9 / 11) < 1e-12
    assert abs(s["precision"] - 0.9) < 1e-12 and abs(s["recall"] - 0.9) < 1e-12
    assert s["bank_line_distance_m"]["median"] == 2.0 and s["bank_line_distance_m"]["max"] == 2.0
    assert s["area_error_m2"] == 0


def test_missing_stretch_lowers_recall_and_shows_in_width_stations():
    truth = channel()
    partial = truth.copy()
    partial[:, 40:45] = False                       # a 10 m stretch of the channel never mapped
    s = w2.score_grids(state_from(partial), np.ones_like(truth, int), truth, CELL)
    assert abs(s["recall"] - (95 / 100)) < 1e-12 and s["precision"] == 1.0
    assert s["state_confusion_on_truth_water"]["OBSERVED_NON_TARGET"] == 5 * 10

    class Prior:                                    # straight centreline along +x through the channel
        length_m = 198.0

        def point_at_s(self, s):
            return np.array([s + 1.0, 20 * CELL])

        def normal_at_s(self, s):
            return np.array([0.0, 1.0])

    origin = np.array([0.0, 0.0])
    w = w2.width_stations(truth, partial, origin, CELL, Prior(), 198.0, step_m=10.0)
    truth_w = [r["truth_width_m"] for r in w["stations"]]
    assert all(abs(t - 20.0) < 1e-9 for t in truth_w)              # 10 cells x 2 m
    gap = [r for r in w["stations"] if 80.0 <= r["s_m"] < 90.0]
    assert gap and gap[0]["map_width_m"] == 0.0 and abs(gap[0]["error_m"]) == 20.0
    assert w["abs_error_m"]["max"] == 20.0 and w["abs_error_m"]["median"] == 0.0


def test_hidden_water_and_land_labelled_target_are_counted():
    truth = channel()
    state = state_from(truth)
    state[20, :10] = stm.ELEVATED                   # canopy over 10 water cells
    state[0, :3] = stm.OBSERVED_TARGET              # 3 land cells called water
    s = w2.score_grids(state, np.ones_like(truth, int), truth, CELL)
    assert s["hidden_water_cells"] == 10 and s["truth_land_labelled_target"] == 3
    assert s["state_confusion_on_truth_water"]["ELEVATED"] == 10


def test_module_is_evaluator_side_only():
    text = (ROOT / "tools/map_assisted/map_scoring_w2.py").read_text()
    for forbidden in ("mission_intent", "survey_mission", "standard_frontier", "reactive_river"):
        assert forbidden not in text
