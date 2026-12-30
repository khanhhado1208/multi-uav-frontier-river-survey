"""Pinned Project AirSim 1.0.1 / client 1.0.2 observation/execution adapter.

IMPLEMENTED, NOT LIVE QUALIFIED. Native packets contain camera pose and time;
the post-reboot diagnostic found that these fields alone do not certify current
pixel content. The strict acquisition gate remains closed. Native render-complete
association, water depth and camera calibration still require qualification.
"""

from __future__ import annotations

import threading
import time
import uuid
from pathlib import Path

import numpy as np

from .backend_contract import (
    CaptureAssociationError,
    CaptureGate,
    CaptureReceipt,
    HADOObservation,
    ResourceLedger,
)
from .execution import plan_fleet_interpolation
from .georeference import (
    NED_FROM_HADO,
    backend_to_hado_world,
    hado_world_to_backend,
)
from .observations import RGBObservation, UAVState

# Native camera pose axes: forward, right, down. Pinhole axes: right, down,
# forward. Both bases are right-handed; this permutation is a proper rotation.
FRD_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def quaternion_rotation(wxyz):
    """Unit quaternion wxyz -> proper active rotation, rejecting invalid packets."""
    q = np.asarray(wxyz, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise CaptureAssociationError("Invalid native camera quaternion")
    norm = np.linalg.norm(q)
    if abs(norm - 1) > 1e-5:
        raise CaptureAssociationError("Non-unit native camera quaternion")
    w, x, y, z = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def decode_capture_pair(
    rgb_packet,
    depth_packet,
    *,
    uav_id,
    session_id,
    camera_id,
    sim_time_ns,
    intrinsics,
    extrinsics,
):
    """Decode native BGR / little-endian 16FC1 optical metres, no scaling.

    Pose is the camera's captured NED transform. Recover the calibrated HADO
    body pose through R_WB=R_WC R_BC^T and p_WB=p_WC-R_WB t_BC.
    Sky/infinite depth remains invalid. Legacy 16UC1 is rejected, not guessed.
    Camera image origin/axis equivalence must still be qualified in the renderer.
    """
    if rgb_packet.get("encoding") != "BGR" or depth_packet.get("encoding") != "16FC1":
        raise CaptureAssociationError("Expected pinned BGR and metric 16FC1")
    rotations, positions = [], []
    for packet in (rgb_packet, depth_packet):
        if packet.get("big_endian") is not False:
            raise CaptureAssociationError(
                "Only declared little-endian packets supported"
            )
        if (packet["height"], packet["width"]) != (
            intrinsics.height_px,
            intrinsics.width_px,
        ):
            raise CaptureAssociationError("Native camera dimensions mismatch")
        positions.append(np.array([packet[f"pos_{a}"] for a in "xyz"], dtype=float))
        rotations.append(quaternion_rotation([packet[f"rot_{a}"] for a in "wxyz"]))
    if not np.allclose(
        positions[0], positions[1], atol=1e-6, rtol=0
    ) or not np.allclose(rotations[0], rotations[1], atol=1e-6, rtol=0):
        raise CaptureAssociationError("RGB and depth camera poses differ")

    def buffer(packet):
        data = packet["data"]
        return bytes(data) if isinstance(data, list) else data

    h, w = intrinsics.height_px, intrinsics.width_px
    rgb = np.frombuffer(buffer(rgb_packet), dtype=np.uint8).reshape(h, w, 3)[..., ::-1]
    depth = np.frombuffer(buffer(depth_packet), dtype="<f2").reshape(h, w).astype(float)
    rotation_world_camera = NED_FROM_HADO.T @ rotations[0] @ FRD_FROM_OPTICAL
    rotation_world_body = rotation_world_camera @ extrinsics.rotation_body_from_camera.T
    camera_world = backend_to_hado_world(positions[0])
    body_world = (
        camera_world - rotation_world_body @ extrinsics.translation_body_from_camera_m
    )
    t = rgb_packet["time_stamp"]
    state = UAVState(uav_id, body_world, rotation_world_body, timestamp_s=t / 1e9)
    observation = RGBObservation(
        uav_id, rgb, state, intrinsics, extrinsics, timestamp_s=t / 1e9
    )
    receipt = CaptureReceipt(
        session_id, uav_id, camera_id, t, depth_packet["time_stamp"], t, sim_time_ns
    )
    return HADOObservation(observation, depth, receipt)


def rotation_quaternion(rotation):
    """Proper rotation matrix -> unit quaternion (w, x, y, z), w >= 0."""
    r = np.asarray(rotation, dtype=float)
    if r.shape != (3, 3) or not np.allclose(r @ r.T, np.eye(3), atol=1e-6) or np.linalg.det(r) < 0:
        raise ValueError("rotation must be a proper 3x3 rotation matrix")
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def native_body_quaternion(rotation_world_body):
    """HADO world-from-body rotation -> native NED world-from-body quaternion.

    Inverse of the measured-rotation conversion used by the stationary and
    render-settled adapters: R_native = NED_FROM_HADO R_WB NED_FROM_HADO^T.
    """
    native = NED_FROM_HADO @ np.asarray(rotation_world_body, float) @ NED_FROM_HADO.T
    w, x, y, z = rotation_quaternion(native)
    return {"w": float(w), "x": float(x), "y": float(y), "z": float(z)}


class ProjectAirSimBackend:
    """Adapter for one exclusively owned, already-launched Project AirSim server.

    start/stop own the connection and subscriptions, not arbitrary host processes.
    Scene must use non-physics vehicles and matching 20ms camera capture intervals.
    Execution is bounded kinematic interpolation; no dynamics/safety claim.
    """

    def __init__(
        self, scene_path, uav_ids, intrinsics, extrinsics, *, camera_id="DownCamera"
    ):
        self.scene_path = Path(scene_path)
        self.uav_ids = tuple(uav_ids)
        self.intrinsics, self.extrinsics = intrinsics, extrinsics
        self.camera_id = camera_id
        self.client = None
        self.world = None
        self.packets = {}
        self.lock = threading.Lock()
        self.ledger = ResourceLedger(3000, 48, 0)  # smoke, no semantic inference

    def start(self):
        from importlib.metadata import version

        from projectairsim import Drone, ProjectAirSimClient, World

        if version("projectairsim") != "1.0.2":
            raise RuntimeError("Pinned Project AirSim client 1.0.2 required")
        self.session_id = str(uuid.uuid4())  # transport scope only, never frame time
        self.gate = CaptureGate(self.session_id, self.uav_ids, self.camera_id)
        self.client = ProjectAirSimClient()
        self.client.connect()
        self.world = World(
            self.client,
            self.scene_path.name,
            sim_config_path=str(self.scene_path.parent),
        )
        self.world.pause()
        self.drones = {u: Drone(self.client, self.world, u) for u in self.uav_ids}
        for u, drone in self.drones.items():
            for kind, topic in (
                ("rgb", "scene_camera"),
                ("depth", "depth_planar_camera"),
            ):
                self.client.subscribe(
                    drone.sensors[self.camera_id][topic],
                    lambda _, message, u=u, kind=kind: self._receive(u, kind, message),
                )

    def _receive(self, uav, kind, message):
        with self.lock:
            key = (uav, kind)
            samples = self.packets.setdefault(key, {})
            samples[message["time_stamp"]] = message
            for t in sorted(samples)[:-4]:
                del samples[t]
            if kind == "rgb":
                self.ledger.rgb_frames_received += 1
            else:
                self.ledger.depth_frames_received += 1

    def acquire(self, fleet_state=None):
        """Step/pause and await a full fleet at exactly the native paused time.

        fleet_state optionally supplies expected HADO body positions for the
        adversarial motion check. Native image poses remain the observation source.
        A missing/stale packet fails within a bounded five 20ms step attempts.
        """
        self.world.pause()
        barrier = self.world.get_sim_time()
        for _ in range(5):
            self.ledger.render_requests += 1
            self.world.continue_for_sim_time(20_000_000)
            target_time = self.world.get_sim_time()
            if not self.world.is_paused():
                raise CaptureAssociationError("Simulation did not pause after step")
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                with self.lock:
                    ready = all(
                        target_time in self.packets.get((u, k), {})
                        for u in self.uav_ids
                        for k in ("rgb", "depth")
                    )
                    if ready:
                        pairs = [
                            (
                                u,
                                self.packets[(u, "rgb")][target_time],
                                self.packets[(u, "depth")][target_time],
                            )
                            for u in self.uav_ids
                        ]
                        break
                time.sleep(0.01)
            else:
                self.ledger.timeouts += 1
                continue
            batch = [
                decode_capture_pair(
                    rgb,
                    depth,
                    uav_id=u,
                    session_id=self.session_id,
                    camera_id=self.camera_id,
                    sim_time_ns=target_time,
                    intrinsics=self.intrinsics,
                    extrinsics=self.extrinsics,
                )
                for u, rgb, depth in pairs
            ]
            if fleet_state is not None:
                for item in batch:
                    if not np.allclose(
                        item.rgb.state.position_world_m,
                        fleet_state[item.rgb.uav_id],
                        atol=0.01,
                        rtol=0,
                    ):
                        raise CaptureAssociationError(
                            "Image pose disagrees with motion"
                        )
            admitted = self.gate.admit(batch, after_time_ns=barrier)
            self.ledger.admit_observations(len(admitted))
            return admitted
        raise CaptureAssociationError(
            "No synchronized fresh fleet capture within budget"
        )

    def measured_state(self):
        """Read native body XYZ metres for execution accounting while paused."""
        result = {}
        for u, drone in self.drones.items():
            p = drone.get_ground_truth_pose()["translation"]
            result[u] = backend_to_hado_world([p[a] for a in "xyz"])
        return result

    def step(self):
        return self.world.continue_for_sim_time(20_000_000)

    def command_targets(self, targets, *, increment_m=10.0, rotations=None):
        """Issue complete native fleet stages, charge every measured partial stage.

        `rotations` optionally maps each UAV to its HADO world-from-body
        rotation, held from the first stage; without it every body is held at
        the historical identity attitude.
        """
        from projectairsim.types import Pose

        self.world.pause()
        initial = self.measured_state()
        plan = plan_fleet_interpolation(
            initial, targets, self.uav_ids, maximum_translation_increment_m=increment_m
        )
        cost = sum(
            np.linalg.norm(np.asarray(targets[u]) - initial[u]) for u in self.uav_ids
        )
        if self.ledger.total_travel_m + cost > self.ledger.travel_budget_m:
            raise ValueError("Command exceeds prospective travel budget")
        self.ledger.proposals += len(self.uav_ids)
        self.ledger.record_measured_state(initial)
        for stage in plan.stage_positions_world_m:
            try:
                for u, position in zip(self.uav_ids, stage, strict=True):
                    p = hado_world_to_backend(position)
                    rotation = (
                        {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}
                        if rotations is None
                        else native_body_quaternion(rotations[u])
                    )
                    # The pinned client's Pose adds the required frame_id field.
                    pose = Pose(
                        {
                            "translation": dict(zip("xyz", p, strict=True)),
                            "rotation": rotation,
                        }
                    )
                    self.ledger.command_attempts += 1
                    if not self.drones[u].set_pose(pose):
                        raise RuntimeError("Native SetPose rejected target")
                self.step()
            finally:
                self.ledger.record_measured_state(self.measured_state())

    def health(self):
        return {
            "paused": self.world.is_paused(),
            "sim_time_ns": self.world.get_sim_time(),
            "live_qualification": "NOT_YET_QUALIFIED",
        }

    def stop(self):
        if self.client is not None:
            self.client.disconnect()
            self.client = None

    def reset(self):
        self.stop()
        self.packets.clear()
        self.ledger.restarts += 1
        self.start()
