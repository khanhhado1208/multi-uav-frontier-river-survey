import numpy as np
from river_survey import planning, evaluation, spatial, separation
from river_survey.spatial import SpatialTaskMap, TaskContract, ELEVATED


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


def test_half_seen_reach_is_not_complete():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-10, hi=50)
    assert not tmap.certificate()["complete"]


# 6 / 7 --------------------------------------------------------------------
def test_curved_river_fully_seen_is_complete():
    tmap = corridor_map([[0, 0], [60, 0], [100, 40], [100, 100]], 60 + 40 * np.sqrt(2) + 60)
    from shapely.geometry import LineString
    from shapely import contains_xy

    river = LineString([[0, 0], [60, 0], [100, 40], [100, 100]]).buffer(15)
    fill(tmap, lambda p: contains_xy(river, p[:, 0], p[:, 1]), lo=-80, hi=200)
    cert = tmap.certificate()
    assert cert["complete"] and cert["task_area_m2"] > 0.8 * river.area * 0.9


def test_off_centre_water_with_elevated_banks_is_complete():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(
        tmap,
        lambda p: (p[:, 1] >= 25) & (p[:, 1] <= 55),
        lo=-80,
        hi=180,
        elevated_fn=lambda p: (p[:, 1] < 20) | (p[:, 1] > 60),
    )
    cert = tmap.certificate()
    assert cert["complete"], cert
    assert cert["state_counts"]["ELEVATED"] > 0
    grid = tmap.state_grid()
    assert (grid == ELEVATED).any() and not ((grid == ELEVATED) & tmap.target()).any()


def test_elevated_cells_are_boundaries_not_frontiers():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(
        tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180, elevated_fn=lambda p: np.abs(p[:, 1]) > 21
    )
    assert tmap.frontier().sum() == 0 and tmap.certificate()["complete"]


def test_frontier_disappears_once_its_neighbours_are_seen():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180)
    assert tmap.certificate()["complete"]
    part = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(part, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=60)
    assert part.frontier_clusters()
    fill(part, lambda p: np.abs(p[:, 1]) <= 20, lo=50, hi=180)
    assert not [c for c in part.frontier_clusters() if len(c[0]) >= 3]


def test_no_target_is_never_completion():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(tmap, lambda p: np.zeros(len(p), bool))
    cert = tmap.certificate()
    assert cert["task_cells"] == 0 and not cert["complete"]


def test_frontier_false_negatives():
    """A lateral false negative can close a frontier prematurely."""
    across = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(across, lambda p: (np.abs(p[:, 1]) <= 20) & (p[:, 0] < 60), lo=-80, hi=64)
    cert = across.certificate()
    assert cert["centreline_unseen_cells"] > 0 and cert["complete"] is False
    beside = corridor_map([[0, 0], [100, 0]], 100.0)
    fill(
        beside,
        lambda p: (p[:, 1] <= 20) & (p[:, 1] >= -20) & (p[:, 1] < 16),
        lo=-80,
        hi=180,
        y=(-80, 18),
    )
    assert beside.certificate()["complete"] is True  # the river continues past y = 18 unseen


def test_viewpoint_candidates_fall_back_to_a_safe_covering_pose():
    tmap = corridor_map([[0, 0], [100, 0]], 100.0, lateral=100.0)
    fill(tmap, lambda p: np.abs(p[:, 1]) <= 20, lo=-80, hi=180, y=(-80, 18))  # far bank unseen
    clusters = [("frontier", cl) for cl in tmap.frontier_clusters() if len(cl[0]) >= 3]
    assert clusters
    xs = np.arange(-1500.0, 1500.0, 4.0)
    gx, gy = np.meshgrid(xs + 2.0, xs + 2.0)
    canopy = np.where(gy >= 40.0, 30.0, 0.0)  # canopy from 40 m beyond the centre line
    prior = planning.SafetySurface(canopy, (-1500.0, -1500.0), 4.0)
    from river_survey.planning import CameraFootprint, CoverageGeometry

    geo = CoverageGeometry.from_footprint(
        CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5
    )
    vps, unreachable = planning.safe_viewpoints(
        tmap, None, geo, 25.0, clusters, planning.SurveySettings(), prior
    )
    assert vps and unreachable == 0
    assert all(v.xyz[1] < 40.0 - 3.0 for v in vps)  # every chosen pose is clear of canopy


def test_crossing_moves_are_kept_apart_and_an_idle_uav_is_an_obstacle():
    positions = np.array([[0.0, 0.0], [0.0, 30.0], [40.0, 15.0]])  # third UAV idle at (40, 15)
    desired = np.array([[0.0, 30.0], [0.0, 0.0], [40.0, 15.0]])  # first two try to swap places
    filtered, modified, sep = separation.joint_filter(positions, desired, separation_m=10.0)
    assert modified[0] and modified[1] and not modified[2]
    assert sep is not None and sep >= 10.0 - 1e-6
    np.testing.assert_allclose(filtered[2], positions[2])  # the idle UAV never moves
    # a UAV heading toward the idle one stops outside its buffered cell
    filtered, modified, sep = separation.joint_filter(
        np.array([[0.0, 15.0], [40.0, 15.0]]), np.array([[40.0, 15.0], [40.0, 15.0]]), 10.0
    )
    assert modified[0] and sep >= 10.0 - 1e-6 and filtered[0][0] <= 40.0 - 5.0 + 1e-6


def test_filter_is_identity_when_moves_are_already_safe():
    positions = np.array([[0.0, 0.0], [0.0, 30.0], [0.0, 60.0]])
    desired = positions + np.array([20.0, 0.0])
    filtered, modified, sep = separation.joint_filter(positions, desired, 10.0)
    np.testing.assert_allclose(filtered, desired)
    assert not modified.any() and abs(sep - 30.0) < 1e-9


def test_a_start_exactly_on_the_buffer_within_float_tolerance_is_filtered_not_refused():
    # the configuration that stopped the W4 campaign: 9.99999999999999 m between two UAVs
    positions = np.array([[-385.2432, 336.7645], [-415.0, 305.0], [-389.4721, 327.7027]])
    gap = positions[2] - positions[0]
    positions[2] = positions[0] + gap / np.linalg.norm(gap) * (10.0 - 1e-14)
    desired = positions + np.array([5.0, 0.0])
    filtered, _, sep = separation.joint_filter(positions, desired, separation_m=10.0)
    assert sep >= 10.0 - 1e-8
    # a real violation (1 mm) is still refused
    positions[2] = positions[0] + gap / np.linalg.norm(gap) * 9.999
    try:
        separation.joint_filter(positions, desired, separation_m=10.0)
    except ValueError as exc:
        assert "INVALID_INITIAL_SEPARATION" in str(exc)
    else:
        raise AssertionError("a 1 mm deficit must be refused")


CELL = 2.0


def channel(rows=40, cols=100, half_width_cells=5, row0=None):
    """Truth: a straight channel along x of width 2*half_width_cells cells, centred on row0."""
    g = np.zeros((rows, cols), bool)
    r0 = rows // 2 if row0 is None else row0
    g[r0 - half_width_cells : r0 + half_width_cells, :] = True
    return g


def state_from(target_mask):
    state = np.full(target_mask.shape, spatial.OBSERVED_NON_TARGET, np.int8)
    state[target_mask] = spatial.OBSERVED_TARGET
    return state


def test_identical_map_scores_perfectly():
    truth = channel()
    state = state_from(truth)
    n_obs = np.ones_like(truth, int)
    s = evaluation.score_grids(state, n_obs, truth, CELL)
    assert s["iou"] == 1.0 and s["precision"] == 1.0 and s["recall"] == 1.0
    assert s["observation_coverage"] == 1.0 and s["area_error_m2"] == 0
    assert s["bank_line_distance_m"]["median"] == 0.0 and s["bank_line_distance_m"]["max"] == 0.0
    assert s["hidden_water_cells"] == 0


def test_one_cell_sideways_shift_gives_hand_computed_iou_and_two_metre_bank_distance():
    truth = channel(half_width_cells=5)  # 10 rows wide
    shifted = channel(half_width_cells=5, row0=21)  # shifted by one row (2 m)
    s = evaluation.score_grids(state_from(shifted), np.ones_like(truth, int), truth, CELL)
    # overlap 9 rows, union 11 rows
    assert abs(s["iou"] - 9 / 11) < 1e-12
    assert abs(s["precision"] - 0.9) < 1e-12 and abs(s["recall"] - 0.9) < 1e-12
    assert s["bank_line_distance_m"]["median"] == 2.0 and s["bank_line_distance_m"]["max"] == 2.0
    assert s["area_error_m2"] == 0


def test_hidden_water_and_land_labelled_target_are_counted():
    truth = channel()
    state = state_from(truth)
    state[20, :10] = spatial.ELEVATED  # canopy over 10 water cells
    state[0, :3] = spatial.OBSERVED_TARGET  # 3 land cells called water
    s = evaluation.score_grids(state, np.ones_like(truth, int), truth, CELL)
    assert s["hidden_water_cells"] == 10 and s["truth_land_labelled_target"] == 3
    assert s["state_confusion_on_truth_water"]["ELEVATED"] == 10


def test_depth_bands_and_observation_denominator():
    from types import SimpleNamespace as Record

    c = planning.SurveySettings()
    task = corridor_map([[0, 0], [100, 0]], 100)
    intr = Record(width_px=37, height_px=1, fx=25, fy=25, cx=0, cy=0)
    extr = Record(
        rotation_body_from_camera=np.diag([1, -1, -1]), translation_body_from_camera_m=np.zeros(3)
    )
    pose = Record(position_world_m=[0, 0, 25], rotation_world_from_body=np.eye(3))
    depth = np.zeros((1, 37))
    depth[0, ::12] = [25, 20, 30, np.nan]
    clearance, _, points = planning.measured_clearance(depth, intr, extr, pose, c)
    assert not planning.capture_validity(c, pose, pose.position_world_m, 0, clearance)
    task.update_heights(points[:, :2], points[:, 2])
    planning.integrate_capture(task, np.ones_like(depth), depth, intr, extr, pose, c)
    assert task.observed().sum() == task.target().sum() == 1
    assert task.elevated().sum() == task.below_plane().sum() == 1
    truth = task.seen()
    assert (
        evaluation.score_grids(task.state_grid(), task.n_obs, truth, 2)["observation_coverage"] == 1 / 3
    )
    assert (
        evaluation.score_grids(task.state_grid(), task.n_obs, truth, 2, ~truth)["observation_coverage"]
        is None
    )


def test_return_budget_boundary():
    c = planning.SurveySettings()
    origin = np.array([2.0, 2.0, 25.0])
    router = planning.SafeRouter(
        planning.SafetySurface(np.zeros((40, 40)), [-80, -80], 4.0), None, 25.0, c
    )
    vp = planning.Viewpoint(np.array([22.0, 2.0, 25.0]), 0.0, (), "frontier")
    u = planning.UAV_IDS[0]
    for used, expected in [(0.0, True), (0.01, False)]:
        assignment = {}
        blocked, _ = planning.residual_assign(
            [vp],
            {u: origin},
            {u: used},
            [origin],
            router,
            assignment,
            [],
            [],
            set(planning.UAV_IDS[1:]),
            set(),
            c,
            40.0,
        )
        # Both endpoints are cell centres, so the round trip is exactly 40 m.
        assert bool(assignment) == expected
        assert blocked != expected
