"""Stationary Project AirSim successor with native publication witnesses.

LIVE QUALIFIED for the pinned 005 package's stationary capture contract only.
Water, river scenery and mission behavior remain unqualified. New native builds
require independent qualification; hashes cannot prove rendering correctness.
This module never changes the frozen mapper or coverage policy.
"""

from __future__ import annotations

import hashlib
import json
import re
import threading
import time
from pathlib import Path

import numpy as np

from .backend_contract import CaptureAssociationError
from .capture_windows import StationaryBatchGate
from .georeference import NED_FROM_HADO
from .projectairsim_backend import (
    ProjectAirSimBackend,
    decode_capture_pair,
    quaternion_rotation,
)


class NativePublicationWitness:
    """Match native 005 immediate submissions and payloads after a log barrier.

    The supervisor owns the process and log; file identity and append position
    scope this witness to that lifetime. Native time, camera, NED pose and exact
    packed bytes provide association. The log is not a substitute for prior
    source-ordering and independent geometry qualification of the native build.
    """

    _submission = re.compile(
        r"\[HADO003\] submission camera=(\S+) immediate=(\d+) pose_ns=(\d+) "
        r"ned_m=\(([^)]+)\)"
    )
    _packed = re.compile(
        r"\[HADO004\] packed camera=(\S+) pose_ns=(\d+) type=(\d+) "
        r"bytes=(\d+) sha1=([0-9A-Fa-f]+) ned_m=\(([^)]+)\)"
    )

    def __init__(self, path):
        self.path = Path(path)
        stat = self.path.stat()
        self.file_identity = (stat.st_dev, stat.st_ino)
        self.offset = stat.st_size
        self.pending = b""
        self.submissions = {}
        self.publications = set()

    @staticmethod
    def _pose(text):
        return tuple(round(float(v), 6) for v in text.split(","))

    def refresh(self):
        stat = self.path.stat()
        if (
            stat.st_dev,
            stat.st_ino,
        ) != self.file_identity or stat.st_size < self.offset:
            raise CaptureAssociationError("Owned native log was replaced or truncated")
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            data = self.pending + stream.read()
            self.offset = stream.tell()
        lines = data.split(b"\n")
        self.pending = lines.pop()
        for raw in lines:
            line = raw.decode("utf-8", errors="replace")
            match = self._submission.search(line)
            if match:
                camera, mode, stamp, pose = match.groups()
                key = (int(stamp), camera, self._pose(pose))
                mode = int(mode)
                if key in self.submissions and self.submissions[key] != mode:
                    raise CaptureAssociationError("Conflicting native capture modes")
                self.submissions[key] = mode
            match = self._packed.search(line)
            if match:
                camera, stamp, channel, size, digest, pose = match.groups()
                self.publications.add(
                    (
                        int(stamp),
                        camera,
                        self._pose(pose),
                        int(channel),
                        int(size),
                        digest.lower(),
                    )
                )

    def matches(self, rgb, depth, camera_id):
        """Require both channels' exact native payloads and immediate submission."""
        for channel, packet in enumerate((rgb, depth)):
            pose = tuple(round(packet["pos_" + a], 6) for a in "xyz")
            key = (packet["time_stamp"], camera_id, pose)
            if self.submissions.get(key) != 1:
                return False
            raw = bytes(packet["data"])
            packed = (*key, channel, len(raw), hashlib.sha1(raw).hexdigest())
            if packed not in self.publications:
                return False
        return True

    def prune(self, through_ns):
        """Bound resident trace state after the atomic batch has been admitted."""
        self.submissions = {
            k: v for k, v in self.submissions.items() if k[0] > through_ns
        }
        self.publications = {k for k in self.publications if k[0] > through_ns}


class ProjectAirSimStationaryBackend(ProjectAirSimBackend):
    """Own stationary acquisitions and motion through one exclusive operation lock.

    Non-physics vehicles, a steppable clock, and calibrated rigid cameras are
    required. Every camera retains its own native sensing time. The native
    request-window endpoint is recorded separately from sensing-event receipts.
    This contract supports sense-then-move operation only, not moving sensing.
    """

    def __init__(self, *args, native_log_path, **kwargs):
        super().__init__(*args, **kwargs)
        self.native_log_path = Path(native_log_path)
        self.operation_lock = threading.RLock()
        self.last_window = None

    def start(self):
        scene = json.loads(self.scene_path.read_text())
        if scene.get("clock", {}).get("type") != "steppable":
            raise CaptureAssociationError(
                "Stationary profile requires a steppable clock"
            )
        robots = {a["name"]: a for a in scene["actors"] if a.get("type") == "robot"}
        for u in self.uav_ids:
            robot = json.loads(
                (self.scene_path.parent / robots[u]["robot-config"]).read_text()
            )
            if robot.get("physics-type") != "non-physics":
                raise CaptureAssociationError(
                    "Stationary profile requires non-physics bodies"
                )
        self.witness = NativePublicationWitness(self.native_log_path)
        super().start()
        self.gate = StationaryBatchGate(self.session_id, self.uav_ids, self.camera_id)

    def _measured_rotations(self):
        # Drone body coordinates are HADO right-handed XYZ; native world is NED.
        # SetPose(identity NED) is the existing adapter's HADO identity body hold.
        return {
            u: NED_FROM_HADO.T
            @ quaternion_rotation([pose["rotation"][a] for a in "wxyz"])
            @ NED_FROM_HADO
            for u, drone in self.drones.items()
            for pose in (drone.get_ground_truth_pose(),)
        }

    def command_targets(self, targets, *, increment_m=10.0, rotations=None):
        with self.operation_lock:
            return super().command_targets(
                targets, increment_m=increment_m, rotations=rotations
            )

    def acquire(self, fleet_state=None):
        """Admit one atomic stationary batch or fail within five 20 ms steps.

        RGB/depth time and acquisition-bound pose come from native packets.
        Sim receipt time is that same native SimClock sensing instant, never a
        fabricated epoch or the later paused endpoint. Before/after RPC poses
        check the hold; they are not substituted for acquisition-bound poses.
        """
        with self.operation_lock:
            if (
                self.ledger.admitted_observations + len(self.uav_ids)
                > self.ledger.observation_budget
            ):
                raise CaptureAssociationError(
                    "Prospective observation budget exhausted"
                )
            self.world.pause()
            before = self.measured_state()
            rotations_before = self._measured_rotations()
            if fleet_state is not None and (
                set(fleet_state) != set(self.uav_ids)
                or any(
                    not np.allclose(before[u], fleet_state[u], atol=0.01, rtol=0)
                    for u in self.uav_ids
                )
            ):
                raise CaptureAssociationError(
                    "Measured fleet differs from requested hold"
                )
            barrier = self.world.get_sim_time()
            for _ in range(5):
                self.ledger.render_requests += 1
                self.step()
                endpoint = self.world.get_sim_time()
                if not self.world.is_paused():
                    raise CaptureAssociationError("Simulation did not pause after step")
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline:
                    self.witness.refresh()
                    with self.lock:
                        pairs = []
                        for u in self.uav_ids:
                            rgb = self.packets.get((u, "rgb"), {})
                            depth = self.packets.get((u, "depth"), {})
                            eligible = sorted(
                                (
                                    t
                                    for t in rgb.keys() & depth.keys()
                                    if barrier < t <= endpoint
                                ),
                                reverse=True,
                            )
                            if not eligible:
                                break
                            t = eligible[0]
                            if not self.witness.matches(
                                rgb[t], depth[t], self.camera_id
                            ):
                                break
                            pairs.append((u, rgb[t], depth[t]))
                    if len(pairs) == len(self.uav_ids):
                        break
                    time.sleep(0.01)
                else:
                    self.ledger.timeouts += 1
                    continue
                after = self.measured_state()
                rotations_after = self._measured_rotations()
                batch = [
                    decode_capture_pair(
                        rgb,
                        depth,
                        uav_id=u,
                        session_id=self.session_id,
                        camera_id=self.camera_id,
                        sim_time_ns=rgb["time_stamp"],
                        intrinsics=self.intrinsics,
                        extrinsics=self.extrinsics,
                    )
                    for u, rgb, depth in pairs
                ]
                admitted = self.gate.admit(
                    batch,
                    after_time_ns=barrier,
                    through_time_ns=endpoint,
                    positions_before_m=before,
                    positions_after_m=after,
                    rotations_before=rotations_before,
                    rotations_after=rotations_after,
                )
                self.ledger.admit_observations(len(admitted))
                self.last_window = {
                    "after_time_ns": barrier,
                    "through_time_ns": endpoint,
                    "native_times_by_uav": {
                        item.rgb.uav_id: item.receipt.rgb_time_ns for item in admitted
                    },
                }
                self.witness.prune(endpoint)
                return admitted
            raise CaptureAssociationError("No witnessed stationary batch within budget")
