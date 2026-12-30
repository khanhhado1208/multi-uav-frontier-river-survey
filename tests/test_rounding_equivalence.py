"""rounding_equivalence accepts last-bit float rounding and rejects any different decision."""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "results/reference_runs/ounasjoki_W1G_ideal_d21"
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import rounding_equivalence as re_  # noqa: E402


def copy(tmp_path):
    out = tmp_path / "candidate"
    shutil.copytree(REF, out)
    return out


def edit_result(run, change):
    result = json.loads((run / "result.json").read_text())
    change(result)
    (run / "result.json").write_text(json.dumps(result))


def test_identical_copy_is_equivalent(tmp_path):
    assert re_.equivalent(REF, copy(tmp_path))[0]


def test_last_bit_rounding_is_equivalent(tmp_path):
    run = copy(tmp_path)
    edit_result(run, lambda r: r["frames"][8].__setitem__("corner_error_m", r["frames"][8]["corner_error_m"] * (1 + 1e-15)))
    assert re_.equivalent(REF, run)[0]


def test_different_status_is_not_equivalent(tmp_path):
    run = copy(tmp_path)
    edit_result(run, lambda r: r.__setitem__("status", "EXECUTION_FAILURE"))
    assert not re_.equivalent(REF, run)[0]


def test_different_task_map_cell_is_not_equivalent(tmp_path):
    run = copy(tmp_path)
    grid = np.load(run / "task_state_grid.npy")
    grid.flat[0] = (grid.flat[0] + 1) % 7
    np.save(run / "task_state_grid.npy", grid)
    assert not re_.equivalent(REF, run)[0]


def test_new_default_valued_contract_field_is_equivalent_but_a_changed_one_is_not(tmp_path):
    """A field added to Contract016 after the reference was recorded (default value) is not a difference."""
    import survey_mission as s16

    run = copy(tmp_path)
    field = "tracking_error_m"
    default = getattr(s16.Contract016(), field)
    edit_result(run, lambda r: r["contract"].__setitem__(field, default))
    edit_result(run, lambda r: r["frames"][8].__setitem__("corner_error_m", r["frames"][8]["corner_error_m"] * (1 + 1e-15)))
    assert re_.equivalent(REF, run)[0]
    edit_result(run, lambda r: r["contract"].__setitem__(field, default + 1.0))
    assert not re_.equivalent(REF, run)[0]
