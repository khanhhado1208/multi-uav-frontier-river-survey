"""W6: the 12-px sampling lattice leaves footprint-interior 2 m cells unsampled at some yaws; stride 8 does not.

Protocol: docs/research/survey/SAMPLING_LATTICE_PROTOCOL_W6.md, section C.
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import survey_mission as s16  # noqa: E402
import mission_geometry as s15  # noqa: E402

CELL_M = 2.0


def nominal_depth(intr, extr, altitude_m):
    """Per-pixel depth to the flat water plane at the given body altitude (same ray model as the engine)."""
    uu, vv = np.meshgrid(np.arange(intr.width_px), np.arange(intr.height_px))
    rays = np.stack(((uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones_like(uu, float)), -1)
    rays = rays @ np.asarray(extr.rotation_body_from_camera, float).T
    camera_z = altitude_m + extr.translation_body_from_camera_m[2]
    return -camera_z / rays[..., 2]


def hole_share(stride, yaw_rad, altitude_m):
    """Share of footprint-interior cells (all 8 neighbours inside the footprint) without a sample."""
    intr, extr = s15.camera_model()
    depth = nominal_depth(intr, extr, altitude_m)
    state = SimpleNamespace(position_world_m=np.array([0.0, 0.0, altitude_m]),
                            rotation_world_from_body=s15.rot_z(yaw_rad))
    sampled, _, _ = s16.project_with_depth(np.zeros_like(depth), depth, intr, extr, state, stride)
    full, _, _ = s16.project_with_depth(np.zeros_like(depth), depth, intr, extr, state, 1)
    cells_full = set(map(tuple, np.floor(full[:, :2] / CELL_M).astype(int)))
    cells_sampled = set(map(tuple, np.floor(sampled[:, :2] / CELL_M).astype(int)))
    interior = {c for c in cells_full
                if all((c[0] + dx, c[1] + dy) in cells_full for dx in (-1, 0, 1) for dy in (-1, 0, 1))}
    return len(interior - cells_sampled) / len(interior)


@pytest.mark.parametrize("yaw_deg", [38.4, 45.0])
def test_stride_12_leaves_holes_at_oblique_yaw(yaw_deg):
    # regression pin of the defect (protocol C.1): >= 2 % of interior cells unsampled near 45 degrees
    assert hole_share(12, np.radians(yaw_deg), 25.03) >= 0.02


@pytest.mark.parametrize("altitude_m", [23.0, 25.03, 27.0])
def test_stride_8_leaves_no_holes_across_the_height_band_and_all_yaws(altitude_m):
    for yaw_deg in range(0, 91, 5):
        assert hole_share(8, np.radians(yaw_deg), altitude_m) == 0.0, (yaw_deg, altitude_m)


def test_default_contract_is_unchanged_and_the_w6_successor_differs_only_in_stride():
    assert s16.Contract016().pixel_stride == 12
    assert "W6" in s16.CONTRACTS
    base = s16.CONTRACTS["019"]("frontier_only")
    w6 = s16.CONTRACTS["W6"]("frontier_only")
    assert w6.pixel_stride == 8
    diff = {k for k in vars(base) if getattr(base, k) != getattr(w6, k)}
    assert diff == {"pixel_stride", "version"}
