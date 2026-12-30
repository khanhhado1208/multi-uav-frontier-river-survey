"""C6a: the pose-error wrapper is the identity at zero error, applies a bias, rotates about the frame centre."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import pose_error_c6a as pe  # noqa: E402


def water(pts):
    return np.asarray(pts, float)[:, 0] > 0.0          # water is the half-plane x > 0


def test_identity_at_zero_error_and_call_counter_untouched():
    w = pe.PoseErrorWater(water, 0.0, 0.0, seed=1)
    pts = np.array([[-1.0, 0.0], [1.0, 0.0]])
    np.testing.assert_array_equal(w(pts), [False, True])
    assert w.k == 0 and w.applied == []


def test_translation_and_yaw_transform_are_exact():
    w = pe.PoseErrorWater(water, 1.0, 1.0, seed=1)
    pts = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]])          # centre (1, 1)
    np.testing.assert_allclose(w.transform(pts, np.array([3.0, -1.0]), 0.0), pts + [3.0, -1.0])
    rotated = w.transform(pts, np.zeros(2), np.pi / 2)                          # 90 deg about (1, 1)
    np.testing.assert_allclose(rotated, [[2.0, 0.0], [2.0, 2.0], [0.0, 2.0], [0.0, 0.0]], atol=1e-12)


def test_bias_is_fixed_per_uav_and_jitter_changes_per_capture():
    w = pe.PoseErrorWater(water, 2.0, 0.0, seed=7, n_uavs=3)
    pts = np.array([[0.5, 0.0], [-0.5, 0.0]])
    for _ in range(6):
        w(pts)
    applied = np.array(w.applied)
    assert list(applied[:, 0]) == [0, 1, 2, 0, 1, 2]
    assert not np.allclose(applied[0, 1:3], applied[3, 1:3])                    # jitter differs between captures
    same = pe.PoseErrorWater(water, 2.0, 0.0, seed=7, n_uavs=3)
    np.testing.assert_array_equal(same.bias, w.bias)                            # deterministic in the seed
