"""The corridor prior must be commanded in the frame of the world it flies in.

corridor_prior_010.json is authored against pilot_georeference_006's EPSG:3067
origin, but the world the MAP-SEM successor actually launches
(/Game/OunasjokiCandidate007) was built against the origin recorded in that
prior's own source corridor selection. The two differ by 314.25 m. Commanding
the prior's raw local metres into this world put the cameras ~200 m from the
nearest task water -- four times the camera's own footprint radius -- so no
frame could contain the river and the semantic measurement layer was never
actually exercised.

These tests pin both halves: the re-expression preserves every planning
quantity exactly, and the re-expressed survey geometry genuinely overlies the
independently measured native task-water footprint.
"""

import json
from pathlib import Path

import numpy as np
import pytest

from semantic_uav_coverage.corridor_allocation import (
    ResourceContract,
    best_feasible_plan,
    default_station_set,
)
from semantic_uav_coverage.corridor_prior import (
    corridor_prior_from_dict,
    reexpress_prior_to_origin,
    truncate_prior,
)
from semantic_uav_coverage.corridor_workload import (
    CameraFootprint,
    CoverageGeometry,
    bin_lane_counts,
)

ROOT = Path(__file__).resolve().parents[1]
PRIOR_PATH = ROOT / "configs/development/corridor_survey/corridor_prior_010.json"
WATER_PATH = (
    ROOT
    / "results/analysis/CORRIDOR-SCREEN-007"
    / "footprint_task_measure_01/P_TASK_3067.geojson"
)
QUALIFICATION_SPAN_M = 150.0


@pytest.fixture(scope="module")
def priors():
    raw = json.loads(PRIOR_PATH.read_text())
    authored = corridor_prior_from_dict(raw)
    selection = json.loads(
        (ROOT / raw["source_corridor_selection"]["path"]).read_text()
    )
    world = reexpress_prior_to_origin(
        authored, tuple(selection["origin_epsg3067"])
    )
    return authored, world


@pytest.fixture(scope="module")
def water_rings():
    geo = json.loads(WATER_PATH.read_text())["geometry"]
    polys = (
        geo["coordinates"]
        if geo["type"] == "MultiPolygon"
        else [geo["coordinates"]]
    )
    return [np.asarray(p[0], dtype=float)[:, :2] for p in polys]


def _distance_to_water_m(point_3067, rings):
    """0.0 when inside any ring, else the distance to the nearest edge."""
    from matplotlib.path import Path as MplPath

    best = np.inf
    for ring in rings:
        if MplPath(ring).contains_point(point_3067):
            return 0.0
        a, b = ring[:-1], ring[1:]
        ab = b - a
        t = np.clip(
            ((point_3067 - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12),
            0.0,
            1.0,
        )
        best = min(
            best,
            float(np.linalg.norm(a + t[:, None] * ab - point_3067, axis=1).min()),
        )
    return best


def test_reexpression_preserves_absolute_position(priors):
    authored, world = priors
    assert authored.origin_epsg3067 != world.origin_epsg3067
    for s in np.linspace(0.0, authored.length_m, 25):
        np.testing.assert_allclose(
            authored.to_geo(authored.point_at_s(float(s))),
            world.to_geo(world.point_at_s(float(s))),
            atol=1e-6,
        )


def test_reexpression_changes_no_planning_quantity(priors):
    """Pure translation: every resource/allocation number must be identical."""
    authored, world = priors
    footprint = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    geometry = CoverageGeometry.from_footprint(footprint, 0.2, 0.5)
    contract = ResourceContract()

    assert world.length_m == pytest.approx(authored.length_m)
    for s in np.linspace(0.0, authored.length_m, 25):
        assert world.width_at_s(float(s)) == pytest.approx(
            authored.width_at_s(float(s))
        )

    plans = []
    for prior in (authored, world):
        span = truncate_prior(prior, QUALIFICATION_SPAN_M)
        edges, lanes = bin_lane_counts(span, contract.delta_s_bin_m, geometry)
        plan = best_feasible_plan(
            span,
            geometry,
            contract,
            3,
            stations=default_station_set(prior, contract),
            lane_accounting="exact",
        )
        plans.append((edges, lanes, plan.chosen.layout, plan.chosen.makespan_m))

    np.testing.assert_allclose(plans[0][0], plans[1][0])
    np.testing.assert_array_equal(plans[0][1], plans[1][1])
    assert plans[0][2] == plans[1][2]
    assert plans[0][3] == pytest.approx(plans[1][3])


def test_world_frame_survey_geometry_lies_over_task_water(priors, water_rings):
    """The acceptance check whose absence let the fleet survey dry land.

    In the world frame the planned corridor must overlie the independently
    measured native task-water footprint; interpreting the authored frame's
    metres as world metres must not.
    """
    authored, world = priors
    footprint = CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0)
    camera_radius_m = float(
        np.hypot(footprint.across_track_m / 2.0, footprint.along_track_m / 2.0)
    )
    world_origin = np.asarray(world.origin_epsg3067, dtype=float)

    correct, misframed = [], []
    for s in np.linspace(0.0, QUALIFICATION_SPAN_M, 13):
        correct.append(
            _distance_to_water_m(
                np.asarray(world.point_at_s(float(s))) + world_origin, water_rings
            )
        )
        # the defect: authored-frame metres commanded into the world frame
        misframed.append(
            _distance_to_water_m(
                np.asarray(authored.point_at_s(float(s))) + world_origin,
                water_rings,
            )
        )

    assert max(correct) == 0.0, (
        "world-frame corridor must lie inside the native task water; "
        f"max distance {max(correct):.2f} m"
    )
    assert min(misframed) > camera_radius_m, (
        "the misframed corridor must be provably unobservable, not merely "
        f"offset; min distance {min(misframed):.2f} m vs camera radius "
        f"{camera_radius_m:.2f} m"
    )
