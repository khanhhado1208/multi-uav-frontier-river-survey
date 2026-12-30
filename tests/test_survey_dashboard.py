"""Scientific display invariants; CPU-only, no controller or simulator runs."""

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/live"))
from survey_dashboard import figure_size, render

def test_portrait_dashboard_fits_side_by_side_monitor_geometry():
    assert figure_size("896x952+3544+72") == (9, 9.5)
    assert figure_size("1600x437+2600+72", compact=True) == (16, 5)


def test_academic_title_closest_pair_and_marker_legend(tmp_path):
    import survey_dashboard as sd

    assert sd.closest_pair_m({"quadrotor0": [[0, 0]], "quadrotor1": [[3, 4]], "quadrotor2": [[30, 0]]}) == 5.0
    assert sd.closest_pair_m({"quadrotor0": [[0, 0]], "quadrotor1": []}) is None
    assert not sd.markers_enabled(tmp_path)
    (tmp_path / "live").mkdir()
    (tmp_path / "live" / "viewport_status.json").write_text(json.dumps({"markers": {"draws": 1}}))
    assert sd.markers_enabled(tmp_path)
    data = dict(method="Frontier", run="r", frames={}, tracks={"quadrotor0": [[0, 0]], "quadrotor1": [[0, 12]]},
                consumed={}, images={}, certificate={}, pose_source="Executed endpoints",
                ledger_source="Mission ledger", markers=True)
    texts = [t.get_text() for t in render(data).texts]
    assert sd.TITLES["Frontier"] in texts and sd.SUBTITLE in texts
    assert "Closest UAV pair: 12.0 m" in texts
    assert any("dots mark UAV 1 (red), UAV 2 (purple), UAV 3 (green)" in t for t in texts)
    assert not any("DEMO" in t or "HADO" in t or "VLM" in t for t in texts)


def test_mask_outline_and_prior_view_extent_are_fixed_and_honest():
    import survey_dashboard as sd

    mask = np.zeros((9, 9), bool)
    mask[2:7, 2:7] = True
    outline = sd.mask_outline(mask)
    assert outline[2, 4] and outline[6, 4] and outline[1, 4]           # edge, thickened outward
    assert not outline[4, 4]                                           # interior water is left untouched
    grid = (-700.0, 100.0, -100.0, 700.0)
    assert sd.prior_view_extent([[-400, 200], [-200, 450]], grid) == (-520.0, -80.0, 80.0, 570.0)
    assert sd.prior_view_extent([[-690, 200], [-200, 690]], grid) == (-700.0, -80.0, 80.0, 700.0)
    assert sd.prior_view_extent([], grid) is None and sd.prior_view_extent([[0, 0], [1, 1]], None) is None
