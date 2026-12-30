"""SUCCESSOR-019: below-plane returns are observations (POST018_CAUSAL_DIAGNOSIS_019.md).

The 018 stall: cells seen only below the water-plane band were never
recorded, so task cells next to them stayed frontiers forever.
"""

import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

import survey_mission as s16  # noqa: E402
from semantic_uav_coverage.spatial_task_map import (  # noqa: E402
    BELOW_PLANE,
    STATE_NAMES,
    SpatialTaskMap,
    TaskContract,
)


def corridor_map():
    verts = np.array([[0.0, 0.0], [100.0, 0.0]])
    return SpatialTaskMap(verts, np.array([0.0, 100.0]), TaskContract(100.0, 60.0, 2.0, 3))


def grid_points(lo=-80, hi=180, y=(-80, 80), step=0.5):
    xs, ys = np.meshgrid(np.arange(lo, hi, step), np.arange(y[0], y[1], step))
    return np.column_stack([xs.ravel(), ys.ravel()])


def pit_world(tmap, pit_is_water=False):
    """River |y| <= 20, a pit 20 < y <= 30 seen only below the plane, dry plane elsewhere."""
    pts = grid_points()
    pit = (pts[:, 1] > 20) & (pts[:, 1] <= 30)
    plane = pts[~pit]
    tmap.update(plane, np.abs(plane[:, 1]) <= 20)
    return pts[pit]


def test_017_map_is_unchanged_without_below_plane_updates():
    tmap = corridor_map()
    pit_world(tmap)
    cert = tmap.certificate()
    assert set(cert["state_counts"]) == {n for k, n in STATE_NAMES.items() if k != BELOW_PLANE}
    assert not tmap.tracks_below_plane
    assert cert["frontier_cells"] > 0 and not cert["complete"]      # the 018 stall


def test_dry_below_plane_cells_bound_the_task():
    tmap = corridor_map()
    pit = pit_world(tmap)
    tmap.update_below_plane(pit, np.zeros(len(pit), bool))
    cert = tmap.certificate()
    assert cert["frontier_cells"] == 0 and cert["complete"] and not cert["unknown_extent"], cert
    assert cert["state_counts"]["BELOW_PLANE"] > 0
    grid = tmap.state_grid()
    assert not ((grid == BELOW_PLANE) & tmap.target()).any()


def test_wet_below_plane_cells_make_the_extent_unknown():
    tmap = corridor_map()
    pit = pit_world(tmap)
    tmap.update_below_plane(pit, np.ones(len(pit), bool))
    cert = tmap.certificate()
    assert cert["complete"] and cert["unknown_extent"], cert       # -> TARGET_EXTENT_UNRESOLVED


def test_a_single_wet_below_plane_cell_is_tolerated():
    tmap = corridor_map()
    pit = pit_world(tmap)
    tmap.update_below_plane(pit, np.zeros(len(pit), bool))
    r, c = tmap.cell_of((50.0, 23.0))
    tmap.n_low_target[r, c] = tmap.n_low[r, c]            # one boundary-blurred cell
    cert = tmap.certificate()
    assert cert["complete"] and not cert["unknown_extent"], cert
    assert cert["wet_below_plane_groups"] == 0 and cert["tolerated_wet_below_plane_cells"] == 1


def test_below_plane_never_overrides_plane_or_elevated_observations():
    tmap = corridor_map()
    pts = grid_points(0, 10, (0, 10))
    tmap.update(pts, np.zeros(len(pts), bool))
    tmap.update_below_plane(pts, np.ones(len(pts), bool))
    r, c = tmap.cell_of((5.0, 5.0))
    assert not tmap.below_plane()[r, c] and tmap.observed()[r, c]


def test_contract_019_is_017_plus_one_flag():
    c17, c19 = s16.contract_017(), s16.contract_019()
    diff = {k for k, v in dataclasses.asdict(c19).items() if dataclasses.asdict(c17)[k] != v}
    assert diff == {"version", "record_below_plane", "record_diagnostics"}   # the last is logging only
    assert c19.version == "SUCCESSOR-019" and c19.record_below_plane
    assert not c17.record_below_plane
    assert s16.CONTRACTS["019"]("lanes_first").planner == "lanes_first"
