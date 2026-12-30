"""C1: the prior shift moves every vertex exactly delta along its normal and is the identity at zero."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import prior_error_c1 as c1  # noqa: E402


def prior(vertices):
    return dict(vertices_hado_m=vertices, s_values_m=list(range(len(vertices))), launch_hado_m=[*vertices[0], 25.0],
                recovery_center_hado_m=[*vertices[-1], 25.0], width_blocks=[1], altitude_hado_z_m=25.0)


def test_straight_centreline_shifts_sideways_by_exactly_delta():
    raw = prior([[0.0, 0.0], [10.0, 0.0], [20.0, 0.0]])          # heading +x, left normal +y
    out = c1.shifted_prior(raw, 12.0)
    np.testing.assert_allclose(out["vertices_hado_m"], [[0.0, 12.0], [10.0, 12.0], [20.0, 12.0]])
    np.testing.assert_allclose(out["launch_hado_m"], [0.0, 12.0, 25.0])
    np.testing.assert_allclose(out["recovery_center_hado_m"], [20.0, 12.0, 25.0])
    assert out["s_values_m"] == raw["s_values_m"] and out["width_blocks"] == raw["width_blocks"]
    assert raw["vertices_hado_m"][0] == [0.0, 0.0]                # the input is not mutated


def test_zero_shift_is_the_identity_and_a_bend_moves_each_vertex_by_delta():
    raw = prior([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]])
    same = c1.shifted_prior(raw, 0.0)
    np.testing.assert_allclose(same["vertices_hado_m"], raw["vertices_hado_m"])
    out = np.asarray(c1.shifted_prior(raw, -5.0)["vertices_hado_m"])
    moved = np.linalg.norm(out - np.asarray(raw["vertices_hado_m"]), axis=1)
    np.testing.assert_allclose(moved, 5.0)
