"""SUCCESSOR-016: observation, safety, resource and completion contracts.

Numbered cases follow the 016 validation brief:
 1 yaw/footprint            7 off-centre water           13 route exhaustion
 2 capture validity         8 rejected unsafe viewpoint  14 frontier disappearance
 3 edge-of-image cells      9 fixed altitude             15 residual side arm
 4 missing cells           10 travel budget              16 no-target image
 5 chainage contamination  11 inference budget           17 frontier false negative
 6 curved river            12 recovery reserve           18 output-path uniqueness
"""

import dataclasses
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

import offline_mission_sim as sim  # noqa: E402
import survey_mission as s16  # noqa: E402
import mission_geometry as s15  # noqa: E402
from semantic_uav_coverage.corridor_allocation import ResourceContract  # noqa: E402
from semantic_uav_coverage.observations import UAVState  # noqa: E402
from semantic_uav_coverage.spatial_task_map import (  # noqa: E402
    ELEVATED,
    OBSERVED_TARGET,
    SURVEY_COMPLETED,
    SpatialTaskMap,
    TaskContract,
)

AURAJOKI_P_TASK = ROOT / "results/analysis/TRANSFER-AURAJOKI/p_task_measure_01/P_TASK_3067.geojson"
C = s16.Contract016()


@pytest.fixture(autouse=True)
def _restore_world():
    yield
    sim.pm.PRIOR_PATH, sim.pm.SCENE_CONFIG, sim.pm.OUT_ROOT = sim._DEFAULTS


def corridor_map(vertices, span, lateral=60.0):
    verts = np.asarray(vertices, float)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(verts, axis=0), axis=1))])
    return SpatialTaskMap(verts, s, TaskContract(span, lateral, 2.0, 3))


def fill(tmap, water_fn, lo=-80, hi=180, step=0.5, elevated_fn=None, y=(-80, 180)):
    """Observe the box x in [lo, hi), y in [y0, y1)."""
    xs, ys = np.meshgrid(np.arange(lo, hi, step), np.arange(y[0], y[1], step))
    pts = np.column_stack([xs.ravel(), ys.ravel()])
    elev = None if elevated_fn is None else elevated_fn(pts)
    tmap.update(pts, water_fn(pts) & (True if elev is None else ~elev), elevated=elev)


# 1 ----------------------------------------------------------------------
@pytest.mark.parametrize("heading_deg", [0.0, 57.0, -140.0])
def test_1_projected_footprint_matches_declared(heading_deg):
    intr, extr = s15.camera_model()
    t = np.array([np.cos(np.radians(heading_deg)), np.sin(np.radians(heading_deg))])
    yaw = s15.yaw_for_travel(t)
    from semantic_uav_coverage.corridor_workload import CameraFootprint, CoverageGeometry
    geo = CoverageGeometry.from_footprint(CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5)
    pos = np.array([3.0, 4.0, 25.03])
    corners = s15.image_corners_world(intr, extr, pos, s15.rot_z(yaw))
    assert np.max(np.linalg.norm(corners - s15.declared_rectangle(geo, pos, yaw), axis=1)) < 1.0


# 2 ----------------------------------------------------------------------
def test_2_capture_validity_rejects_each_violation():
    rot = s15.rot_z(0.3)
    good = UAVState("u", np.array([0.0, 0.0, 25.0]), rot, 0.0)
    assert s16.capture_validity(C, good, np.array([0.0, 0.0, 25.0]), 0.3, 10.0) == []
    assert "pose" in s16.capture_validity(C, good, np.array([2.0, 0.0, 25.0]), 0.3, 10.0)
    assert "attitude" in s16.capture_validity(C, good, np.array([0.0, 0.0, 25.0]), 0.3 + np.radians(1), 10.0)
    high = UAVState("u", np.array([0.0, 0.0, 30.0]), rot, 0.0)
    assert "height" in s16.capture_validity(C, high, np.array([0.0, 0.0, 30.0]), 0.3, 10.0)
    assert "clearance" in s16.capture_validity(C, good, np.array([0.0, 0.0, 25.0]), 0.3, 1.5)
    assert "clearance" in s16.capture_validity(C, good, np.array([0.0, 0.0, 25.0]), 0.3, None)


def test_depth_projection_puts_plane_and_elevated_points_where_they_are():
    intr, extr = s15.camera_model()
    state = UAVState("u", np.array([10.0, -5.0, 25.03]), s15.rot_z(0.7), 0.0)
    cam_z = 25.03 - 0.2
    flat = np.full((intr.height_px, intr.width_px), cam_z)
    pts, _, uv = s16.project_with_depth(np.ones_like(flat), flat, intr, extr, state, 12)
    assert np.all(np.abs(pts[:, 2]) < 0.1)
    plane = s15.project_semantic_relevance(np.ones_like(flat), intr, extr, state, 0.0,
                                           s15.PixelSampling(stride_u=12, stride_v=12))
    assert np.max(np.abs(pts[:, :2] - plane.world_points_m[:, :2])) < 0.2
    canopy = flat - 20.0
    up, _, _ = s16.project_with_depth(np.ones_like(flat), canopy, intr, extr, state, 12)
    assert np.all(up[:, 2] > 19.0)
    # parallax: an elevated point lies closer to nadir than the flat projection says
    r_up = np.linalg.norm(up[:, :2] - state.position_world_m[:2], axis=1)
    r_flat = np.linalg.norm(pts[:, :2] - state.position_world_m[:2], axis=1)
    assert np.all(r_up <= r_flat + 1e-6)


# 3 / 4 --------------------------------------------------------------------
def test_3_4_edge_cells_are_sampled_and_unsampled_cells_stay_unobserved():
    intr, extr = s15.camera_model()
    state = UAVState("u", np.array([0.0, 0.0, 25.03]), np.eye(3), 0.0)
    depth = np.full((intr.height_px, intr.width_px), 24.83)
    pts, _, uv = s16.project_with_depth(np.ones_like(depth), depth, intr, extr, state, 12)
    assert (uv[:, 0] == 0).any() and (uv[:, 1] == 0).any()          # edge pixels contribute
    tmap = corridor_map([[-50, 0], [50, 0]], 100.0)
    tmap.update(pts[:, :2], np.ones(len(pts), bool))
    corners = s15.image_corners_world(intr, extr, state.position_world_m, np.eye(3))
    from shapely import contains_xy
    from shapely.geometry import Polygon
    footprint = Polygon(corners)
    # a flat nadir view samples the ground uniformly (1.66 m < 2 m cell):
    # every cell wholly inside the footprint is observed ...
    inner = contains_xy(footprint.buffer(-np.sqrt(2)), tmap.centres[..., 0], tmap.centres[..., 1])
    assert tmap.observed()[inner].all()
    # ... nothing outside it is, and water running out of view is never completion
    outer = ~contains_xy(footprint.buffer(np.sqrt(2)), tmap.centres[..., 0], tmap.centres[..., 1])
    assert not tmap.observed()[outer].any()
    assert not tmap.certificate()["complete"]


# 5 ----------------------------------------------------------------------
def test_5_half_seen_reach_is_not_complete():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-10, hi=50)
    assert not tmap.certificate()["complete"]


# 6 / 7 --------------------------------------------------------------------
def test_6_curved_river_fully_seen_is_complete():
    tmap = corridor_map([[0, 0], [60, 0], [100, 40], [100, 100]], 60 + 40 * np.sqrt(2) + 60)
    from shapely.geometry import LineString
    from shapely import contains_xy
    river = LineString([[0, 0], [60, 0], [100, 40], [100, 100]]).buffer(15)
    fill(tmap, lambda p: contains_xy(river, p[:, 0], p[:, 1]), lo=-80, hi=200)
    cert = tmap.certificate()
    assert cert["complete"] and cert["task_area_m2"] > 0.8 * river.area * 0.9


def test_7_off_centre_water_with_elevated_banks_is_complete():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: (p[:, 1] >= 25) & (p[:, 1] <= 55), lo=-80, hi=180,
         elevated_fn=lambda p: (p[:, 1] < 20) | (p[:, 1] > 60))
    cert = tmap.certificate()
    assert cert["complete"], cert
    assert cert["state_counts"]["ELEVATED"] > 0
    grid = tmap.state_grid()
    assert (grid == ELEVATED).any() and not ((grid == ELEVATED) & tmap.target()).any()


def test_elevated_cells_are_boundaries_not_frontiers():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180,
         elevated_fn=lambda p: np.abs(p[:, 1]) > 21)
    assert tmap.frontier().sum() == 0 and tmap.certificate()["complete"]


# 8 / 9 --------------------------------------------------------------------
def test_8_unsafe_or_unknown_targets_are_rejected_and_unknown_steps_shrink():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    tmap.z_max[:, :] = 0.0                                        # measured flat ground
    pos = np.array([10.0, 0.0, 25.0])
    target, verdict = s16.safe_step(tmap, pos, np.array([60.0, 0.0, 25.0]), 25.0, C)
    assert verdict == "ok" and np.isclose(np.linalg.norm(target - pos), 25.0)
    tmap.z_max[:, :] = 23.0                                       # canopy 2 m below the flight
    assert s16.safe_step(tmap, pos, np.array([60.0, 0.0, 25.0]), 25.0, C)[1] == "unsafe"
    unknown = corridor_map([[0, 0], [100, 0]], 100.0)
    near = unknown.cell_of(np.array([16.25, 0.0]))
    unknown.z_max[near[0] - 1:near[0] + 2, near[1] - 1:near[1] + 2] = 0.0   # only near cells measured
    target, verdict = s16.safe_step(unknown, pos, np.array([60.0, 0.0, 25.0]), 25.0, C)
    assert verdict == "ok" and np.linalg.norm(target - pos) < 25.0
    assert s16.safe_step(corridor_map([[0, 0], [100, 0]], 100.0), pos,
                         np.array([60.0, 0.0, 25.0]), 25.0, C)[1] == "unknown"


@pytest.fixture(scope="module")
def aurajoki_016(tmp_path_factory):
    out = {}
    for planner in s16.PLANNERS:
        d = tmp_path_factory.mktemp(planner)
        out[planner] = (d, sim.simulate_016("aurajoki", d, planner=planner))
    sim.pm.PRIOR_PATH, sim.pm.SCENE_CONFIG, sim.pm.OUT_ROOT = sim._DEFAULTS
    return out


def test_both_planners_complete_under_the_same_contract(aurajoki_016):
    import survey_evaluate as se
    for planner, (d, rep) in aurajoki_016.items():
        assert rep["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT", planner
        assert rep["acceptance"]["ok"], rep["acceptance"]
        sim.select_world("aurajoki")
        assert se.evaluate(d, AURAJOKI_P_TASK)["accepted"], planner


def test_9_12_fixed_altitude_cadence_and_reserve(aurajoki_016):
    for planner, (_, rep) in aurajoki_016.items():
        zs = {round(s["positions"][u][2], 3) for s in rep["steps"] for u in s16.UAV_IDS}
        assert len(zs) == 1, zs
        assert rep["acceptance"]["cadence_ok"]
        assert rep["final"]["reserve_untouched"] and rep["final"]["recovery_confirmed"]


def _canopy_world(radius=12.0, height=24.0):
    sim.select_world("aurajoki")
    ctx = sim.pm.setup_mission(450.0)
    blob = ctx.prior.point_at_s(150.0)

    def canopy(points):
        return np.where(np.linalg.norm(points - blob, axis=1) < radius, height, 0.0)

    xs = np.arange(-1500.0, 1500.0, 4.0)
    gx, gy = np.meshgrid(xs + 2.0, xs + 2.0)
    prior = s16.SafetySurface(canopy(np.column_stack([gx.ravel(), gy.ravel()])).reshape(gx.shape)
                              .astype(float), (-1500.0, -1500.0), 4.0)
    return blob, canopy, prior


@pytest.mark.parametrize("planner", s16.PLANNERS)
def test_canopy_known_to_the_prior_is_avoided_before_moving(tmp_path, planner):
    """A 24 m canopy on the centreline lane: its waypoints are rejected by the
    predicted-clearance check and no capture ever violates clearance."""
    blob, canopy, prior = _canopy_world()
    rep = sim.simulate_016("aurajoki", tmp_path, planner=planner, elevation=canopy, surface=prior)
    assert rep["acceptance"]["clearance_ok"], rep["acceptance"]
    assert not any("clearance" in e["reasons"] for e in rep["invalid_captures"])
    positions = np.array([s["positions"][u][:2] for s in rep["steps"] for u in s16.UAV_IDS])
    assert np.min(np.linalg.norm(positions - blob, axis=1)) >= 12.0
    assert rep["status"] in s16.TERMINAL_STATES and rep["final"]["recovery_confirmed"]
    if planner == "lanes_first":
        assert any(e["verdict"] == "unsafe" for e in rep["safety_events"])


def test_hazard_missing_from_the_prior_is_caught_on_arrival_and_fails_safe(tmp_path):
    """A nadir camera cannot see the canopy top ahead (SAFETY_CONTRACT_016):
    without it in the prior, the arrival check must stop the mission."""
    blob, canopy, _ = _canopy_world()
    rep = sim.simulate_016("aurajoki", tmp_path, planner="lanes_first", elevation=canopy, surface="none")
    assert rep["status"] == "EXECUTION_FAILURE"
    assert any("clearance" in e["reasons"] for e in rep["invalid_captures"])
    assert rep["final"]["recovery_confirmed"]


def test_world_prior_surfaces_cover_their_worlds():
    for world in ("ounasjoki", "aurajoki"):
        surface = s16.SafetySurface.load(world)
        sim.select_world(world)
        ctx = sim.pm.setup_mission(450.0)
        for s in np.linspace(0.0, ctx.prior.length_m, 10):
            assert surface.max_within(ctx.prior.point_at_s(s), 3.0) is not None


# 10 / 11 / 13 ---------------------------------------------------------------
def test_10_travel_budget_limit_is_honest(tmp_path):
    rep = sim.simulate_016("ounasjoki", tmp_path, planner="frontier_only",
                           resource_contract=ResourceContract(per_uav_travel_budget_m=500.0))
    assert rep["status"] == "RESOURCE_LIMIT_REACHED_AND_RECOVERED", rep["status"]
    assert rep["final"]["reserve_untouched"] and rep["final"]["recovery_confirmed"]


def test_11_inference_budget_limit_is_honest(tmp_path):
    rep = sim.simulate_016("ounasjoki", tmp_path, planner="frontier_only",
                           resource_contract=ResourceContract(per_uav_inference_budget=6))
    assert rep["status"] != "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
    assert all(v <= 6 for v in rep["final"]["inferences"].values())
    assert rep["final"]["recovery_confirmed"]


def test_13_route_exhaustion_with_owed_work_is_not_completion(tmp_path):
    c = dataclasses.replace(s16.Contract016(planner="lanes_first"), max_viewpoint_attempts=0)
    rep = sim.simulate_016("ounasjoki", tmp_path, contract=c)
    assert rep["status"] == "NO_FEASIBLE_CONTINUATION_FOUND"
    assert not rep["final"]["certificate"]["complete"]


# 14 / 15 / 16 / 17 ----------------------------------------------------------
def test_14_frontier_disappears_once_its_neighbours_are_seen():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180)
    assert tmap.certificate()["complete"]
    part = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(part, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=60)
    assert part.frontier_clusters()
    fill(part, lambda p: np.abs(p[:, 1]) <= 20, lo=50, hi=180)
    assert not [c for c in part.frontier_clusters() if len(c[0]) >= 3]


def test_15_connected_side_arm_is_surveyed_by_residual_viewpoints(tmp_path):
    sim.select_world("aurajoki")
    ctx = sim.pm.setup_mission(450.0)
    c, t = ctx.prior.point_at_s(200.0), ctx.prior.tangent_at_s(200.0)
    n = np.array([-t[1], t[0]])

    def arm(points):
        rel = points - c
        return (np.abs(rel @ t) <= 15.0) & (rel @ n >= 0.0) & (rel @ n <= 160.0)

    rep = sim.simulate_016("aurajoki", tmp_path, planner="lanes_first", extra_water=arm)
    assert rep["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT", rep["status"]
    grid = np.load(tmp_path / "task_state_grid.npy")
    g = rep["task_map_grid"]
    far = c + 150.0 * n
    assert grid[int((far[1] - g["origin"][1]) // 2), int((far[0] - g["origin"][0]) // 2)] in (
        OBSERVED_TARGET, SURVEY_COMPLETED)


def test_16_no_target_is_never_completion():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.zeros(len(p), bool))
    cert = tmap.certificate()
    assert cert["task_cells"] == 0 and not cert["complete"]


def test_17_frontier_false_negatives():
    """A false non-target band across the channel no longer closes the task:
    the unseen centreline beyond it is owed. A false band beside the channel
    still closes a lateral frontier: the limitation recorded in
    VIEWPOINT_OBSERVATION_CONTRACT_016 section 4 (update this test if the
    certificate is hardened against it)."""
    across = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(across, lambda p: (np.abs(p[:, 1]) <= 20) & (p[:, 0] < 60), lo=-80, hi=64)
    cert = across.certificate()
    assert cert["centreline_unseen_cells"] > 0 and cert["complete"] is False
    beside = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(beside, lambda p: (p[:, 1] <= 20) & (p[:, 1] >= -20) & (p[:, 1] < 16), lo=-80, hi=180, y=(-80, 18))
    assert beside.certificate()["complete"] is True   # the river continues past y = 18 unseen


# 18 ---------------------------------------------------------------------
def test_18_run_directories_are_unique(tmp_path, monkeypatch):
    monkeypatch.setattr(s16, "OUT_ROOT", tmp_path)
    dirs = {s16.unique_run_dir("ounasjoki", "frontier_only") for _ in range(5)}
    assert len(dirs) == 5 and all(d.is_dir() for d in dirs)


# SUCCESSOR-017 ----------------------------------------------------------
def test_017_path_check_rejects_a_step_that_crosses_canopy():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    xs = np.arange(-1500.0, 1500.0, 4.0)
    gx, gy = np.meshgrid(xs + 2.0, xs + 2.0)
    wall = np.where(np.abs(gx - 22.0) <= 2.0, 24.0, 0.0)          # a canopy strip across the path
    prior = s16.SafetySurface(wall, (-1500.0, -1500.0), 4.0)
    pos, goal = np.array([10.0, 0.0, 25.0]), np.array([35.0, 0.0, 25.0])
    assert s16.safe_step(tmap, pos, goal, 25.0, s16.Contract016(), prior)[1] == "ok"        # 016: endpoint only
    assert s16.safe_step(tmap, pos, goal, 25.0, s16.contract_017(), prior)[1] == "unsafe"   # 017: whole path


def test_017_viewpoint_candidates_fall_back_to_a_safe_covering_pose():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0, lateral=100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180, y=(-80, 18))   # far bank unseen
    clusters = [("frontier", cl) for cl in tmap.frontier_clusters() if len(cl[0]) >= 3]
    assert clusters
    xs = np.arange(-1500.0, 1500.0, 4.0)
    gx, gy = np.meshgrid(xs + 2.0, xs + 2.0)
    canopy = np.where(gy >= 40.0, 30.0, 0.0)                     # canopy from 40 m beyond the centre line
    prior = s16.SafetySurface(canopy, (-1500.0, -1500.0), 4.0)
    from semantic_uav_coverage.corridor_workload import CameraFootprint, CoverageGeometry
    geo = CoverageGeometry.from_footprint(CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5)
    vps, unreachable = s16.safe_viewpoints(tmap, None, geo, 25.0, clusters, s16.contract_017(), prior)
    assert vps and unreachable == 0
    assert all(v.xyz[1] < 40.0 - 3.0 for v in vps)               # every chosen pose is clear of canopy


def test_017_both_planners_complete_offline_with_the_aurajoki_prior(tmp_path):
    for planner in s16.PLANNERS:
        rep = sim.simulate_016("aurajoki", tmp_path / planner, contract=s16.contract_017(planner),
                               surface="world")
        assert rep["version"] == "SUCCESSOR-017"
        assert rep["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT", (planner, rep["status"], rep.get("detail"))
        assert rep["acceptance"]["ok"]
