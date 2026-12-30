"""Actor lag fixtures exercise fail-closed execution, not native qualification."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from semantic_uav_coverage.backend_contract import CaptureAssociationError
from semantic_uav_coverage.projectairsim_render_settled import (
    ProjectAirSimRenderSettledBackend,
)


def pose(east):
    return dict(translation=dict(x=0, y=east, z=-25), rotation=dict(w=1, x=0, y=0, z=0))


def backend(samples):
    b = ProjectAirSimRenderSettledBackend.__new__(ProjectAirSimRenderSettledBackend)
    b.uav_ids = ("a", "b")
    b.drones = {
        u: SimpleNamespace(get_ground_truth_pose=lambda: pose(10)) for u in b.uav_ids
    }
    b.world = SimpleNamespace(
        get_object_poses=Mock(side_effect=samples),
        continue_for_sim_time=Mock(),
        get_sim_time=lambda: 20,
    )
    b.actor_acknowledgments = []
    return b


def test_one_lagging_actor_is_polled_without_advancing_sensor_time():
    b = backend([[pose(10), pose(0)], [pose(10), pose(10)]])
    b.step()
    assert b.world.continue_for_sim_time.call_count == 1
    assert [a["matched"] for a in b.actor_acknowledgments] == [False, True]


def test_unacknowledged_motion_stops_at_wall_deadline(monkeypatch):
    monkeypatch.setattr(
        "semantic_uav_coverage.projectairsim_render_settled.time.monotonic",
        Mock(side_effect=[0, 0.1, 0.5, 1, 1.5, 1.9, 2.1]),
    )
    b = backend([[pose(10), pose(0)]] * 5)
    with pytest.raises(CaptureAssociationError, match="did not acknowledge"):
        b.step()
    assert b.world.continue_for_sim_time.call_count == 1


def test_nonfinite_actor_pose_is_not_a_successful_acknowledgment():
    b = backend([[pose(10), pose(float("nan"))]])
    with pytest.raises(CaptureAssociationError, match="Nonfinite"):
        b.step()


def test_travel_measurement_uses_actual_actor_instead_of_requested_kinematics():
    b = backend([[pose(2), pose(3)]])
    np.testing.assert_array_equal(b.measured_state()["b"], [3, 0, 25])
