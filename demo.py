"""Recount archived outcomes and run one planning round on the canopy test fixture."""

import csv
from pathlib import Path
import numpy as np
from river_survey import planning as p
from river_survey.spatial import SpatialTaskMap, TaskContract


def canopy_round(usable=2160.0):
    c = p.SurveySettings()
    task = SpatialTaskMap([[0, 0], [100, 0]], [0, 100], TaskContract(100, 100))
    x, y = np.meshgrid(np.arange(-80, 180, 0.5), np.arange(-80, 18, 0.5))
    task.update(np.column_stack([x.ravel(), y.ravel()]), np.abs(y.ravel()) <= 20)
    xs = np.arange(-1500.0, 1500.0, 4.0)
    surface = p.SafetySurface(
        np.broadcast_to(np.where(xs[:, None] + 2 >= 40, 30.0, 0.0), (750, 750)), (-1500.0, -1500.0), 4.0
    )
    geometry = p.CoverageGeometry.from_footprint(
        p.CameraFootprint.from_camera(25.0, 640, 360, 180.0, 180.0), 0.2, 0.5
    )
    clusters = p.owed_clusters(task, c)
    candidates, unreachable = p.safe_viewpoints(task, None, geometry, 25.0, clusters, c, surface)
    router = p.SafeRouter(surface, task, 25.0, c)
    positions = {u: np.array([0.0, y, 25.0]) for u, y in zip(p.UAV_IDS, (-15.0, 0.0, 15.0))}
    assignments = {}
    blocked, costs = p.residual_assign(
        candidates,
        positions,
        dict.fromkeys(positions, 0.0),
        list(positions.values()),
        router,
        assignments,
        [],
        [],
        set(),
        set(),
        c,
        usable,
    )
    return task.certificate(), assignments, blocked, costs


def recount():
    with Path(__file__).with_name("runs.csv").open() as f:
        rows = list(csv.DictReader(f))
    for arm, world in sorted({(r["arm"], r["world"]) for r in rows}):
        group = [r for r in rows if (r["arm"], r["world"]) == (arm, world)]
        certified = sum(r["status"] == "TASK_COMPLETE_UNDER_DECLARED_CONTRACT" for r in group)
        premature = sum(
            r["complete"] == "True" and float(r["observation_coverage"]) < 0.99 for r in group
        )
        print(
            arm, world, certified, "/", len(group), "certified,", premature, "below threshold at closure"
        )


if __name__ == "__main__":
    recount()
    cert, assigned, blocked, costs = canopy_round()
    print(
        "Synthetic planning round · significant frontiers",
        cert["frontier_clusters"],
        "· closure",
        cert["complete"],
    )
    for u, v in assigned.items():
        print(u, "proposed viewpoint (m)", v.xyz)
