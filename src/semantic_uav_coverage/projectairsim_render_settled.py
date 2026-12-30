"""Pilot execution candidate: acknowledge native Unreal actor poses before sensing.

The SimRobot kinematics RPC can precede the game-thread actor transform. This
adapter checks the latter through the pinned native GetObjectPoses endpoint.
It retains the 005 packet identity and stationary-window admission rules.
"""

import time

import numpy as np

from .backend_contract import CaptureAssociationError
from .georeference import NED_FROM_HADO, backend_to_hado_world
from .projectairsim_backend import quaternion_rotation
from .projectairsim_stationary import ProjectAirSimStationaryBackend


class ProjectAirSimRenderSettledBackend(ProjectAirSimStationaryBackend):
    """Bounded non-physics execution; world poses are HADO metres and rotations.

    Native actors must acknowledge each 20 ms stage within two wall seconds.
    No image is discarded or modified to settle execution. Acknowledgment is an
    execution check, not a substitute for acquisition-bound sensor metadata.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.actor_acknowledgments = []

    def _actor_states(self):
        poses = self.world.get_object_poses(list(self.uav_ids))
        if len(poses) != len(self.uav_ids):
            raise CaptureAssociationError("Native actor fleet is incomplete")
        positions, rotations = {}, {}
        for u, pose in zip(self.uav_ids, poses, strict=True):
            native_position = [pose["translation"][a] for a in "xyz"]
            if not np.isfinite(native_position).all():
                raise CaptureAssociationError("Nonfinite native actor position")
            p = backend_to_hado_world(native_position)
            positions[u] = p
            rotations[u] = (
                NED_FROM_HADO.T
                @ quaternion_rotation([pose["rotation"][a] for a in "wxyz"])
                @ NED_FROM_HADO
            )
        return positions, rotations

    def measured_state(self):
        return self._actor_states()[0]

    def _measured_rotations(self):
        return self._actor_states()[1]

    def step(self):
        """Advance and acknowledge requested SimRobot poses on native UE actors."""
        expected = super().measured_state()
        expected_rotations = super()._measured_rotations()
        super().step()
        deadline = time.monotonic() + 2.0
        attempt = 0
        while time.monotonic() < deadline:
            attempt += 1
            actual, rotations = self._actor_states()
            matched = all(
                np.allclose(actual[u], expected[u], atol=0.01, rtol=0)
                and np.allclose(rotations[u], expected_rotations[u], atol=1e-5, rtol=0)
                for u in self.uav_ids
            )
            self.actor_acknowledgments.append(
                {
                    "step": attempt,
                    "native_time_ns": self.world.get_sim_time(),
                    "expected_hado_m": {u: p.tolist() for u, p in expected.items()},
                    "actual_hado_m": {u: p.tolist() for u, p in actual.items()},
                    "matched": matched,
                }
            )
            if matched:
                return
            # A paused native clock does not imply that the game-thread actor
            # tick has finished. Allow that tick without advancing sensor time.
            time.sleep(0.01)
        raise CaptureAssociationError("Native actors did not acknowledge held pose")
