"""Strict backend-neutral capture admission and measured-resource accounting.

Passing these software checks is necessary, not proof of native synchronization.
An adapter must establish native timestamp semantics experimentally. A local
request counter or a Python-created timestamp cannot supply missing evidence.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from .observations import RGBObservation


class CaptureAssociationError(ValueError):
    """Reject missing, stale, cross-session, or inconsistent capture evidence."""


@dataclass(frozen=True)
class CaptureReceipt:
    """Native nanosecond stamps and transport session provenance.

    session_id scopes an owned connection; it is NOT a native frame identifier.
    Native sensor timestamps, not that session ID, establish event association.
    camera_id identifies the same calibrated physical camera for both channels.
    """

    session_id: str
    uav_id: str
    camera_id: str
    rgb_time_ns: int
    depth_time_ns: int
    pose_time_ns: int
    sim_time_ns: int


@dataclass(frozen=True)
class HADOObservation:
    """Existing RGB/pose/calibration contract plus optical-axis depth metres."""

    rgb: RGBObservation
    depth_m: np.ndarray
    receipt: CaptureReceipt


class CaptureGate:
    """All-or-nothing fleet admission with monotonic native sensing times."""

    def __init__(self, session_id, uav_ids, camera_id):
        if not session_id or not camera_id or not uav_ids:
            raise CaptureAssociationError("Session, camera and fleet are required")
        if len(set(uav_ids)) != len(uav_ids):
            raise CaptureAssociationError("Duplicate fleet identifiers")
        self.session_id = session_id
        self.uav_ids = tuple(uav_ids)
        self.camera_id = camera_id
        self.last_time_ns = -1

    def admit(self, batch, *, after_time_ns):
        """Admit a full fleet at one strictly newer native event, or nothing.

        after_time_ns must be a server clock reading AFTER the intended motion,
        not a Python-side timestamp. Invalid optical depths are masked to NaN;
        an entirely invalid depth frame is rejected. Mapping retains its own
        depth validity rules. Rejected batches do not advance admission state.
        """
        if not isinstance(after_time_ns, int) or after_time_ns < 0:
            raise CaptureAssociationError("Native post-command clock required")
        by_id = {item.rgb.uav_id: item for item in batch}
        if len(by_id) != len(batch) or set(by_id) != set(self.uav_ids):
            raise CaptureAssociationError("Missing, duplicate, or unexpected UAV")
        admitted, times = [], set()
        for uav in self.uav_ids:
            item = by_id[uav]
            r = item.receipt
            if (r.session_id, r.uav_id, r.camera_id) != (
                self.session_id,
                uav,
                self.camera_id,
            ):
                raise CaptureAssociationError("Session/UAV/camera association mismatch")
            stamps = (r.rgb_time_ns, r.depth_time_ns, r.pose_time_ns, r.sim_time_ns)
            if any(type(t) is not int or t < 0 for t in stamps):
                raise CaptureAssociationError(
                    "Native integer nanosecond stamps required"
                )
            if len(set(stamps)) != 1:
                raise CaptureAssociationError(
                    "RGB/depth/pose/simulation times disagree"
                )
            t = stamps[0]
            if t <= max(after_time_ns, self.last_time_ns):
                raise CaptureAssociationError(
                    "Stale capture at or before motion barrier"
                )
            if item.rgb.timestamp_s is None or not np.isclose(
                item.rgb.timestamp_s, t / 1e9, rtol=0, atol=1e-9
            ):
                raise CaptureAssociationError(
                    "Observation uses a fabricated epoch time"
                )
            depth = np.array(item.depth_m, dtype=float, copy=True)
            if depth.shape != item.rgb.image.shape[:2]:
                raise CaptureAssociationError("RGB/depth dimensions disagree")
            valid = np.isfinite(depth) & (depth > 0)
            if not valid.any():
                raise CaptureAssociationError("No valid optical depth")
            depth[~valid] = np.nan
            depth.flags.writeable = False
            times.add(t)
            admitted.append(HADOObservation(item.rgb, depth, r))
        if len(times) != 1:
            raise CaptureAssociationError("Fleet did not share a sensing event")
        self.last_time_ns = times.pop()
        return tuple(admitted)


class HADOObservationBackend(Protocol):
    """Renderer-specific acquisition; downstream mapping has no simulator import."""

    def start(self): ...
    def stop(self): ...
    def acquire(self, fleet_state) -> tuple[HADOObservation, ...]: ...
    def health(self) -> dict: ...
    def reset(self): ...


@dataclass
class ResourceLedger:
    """Prospective budgets charged by actual events, including failed attempts.

    Distance is the sum of measured stage-to-stage 3-D displacement, a sampled
    kinematic path length, NOT energy or a continuous flight-distance guarantee.
    Startup, intermediate and discarded frames still consume render resources.
    Proposed final targets are not executed commands.
    """

    travel_budget_m: float
    observation_budget: int
    inference_budget: int
    proposals: int = 0
    command_attempts: int = 0
    measured_stages: int = 0
    render_requests: int = 0
    rgb_frames_received: int = 0
    depth_frames_received: int = 0
    admitted_observations: int = 0
    inferences: int = 0
    timeouts: int = 0
    restarts: int = 0
    total_travel_m: float = 0.0
    per_uav_travel_m: dict = field(default_factory=dict)
    _last: dict = field(default_factory=dict, repr=False)

    def record_capture(self, *, rgb=0, depth=0, timeout=False):
        """One attempted native request; count all received channels, even rejected."""
        if min(rgb, depth) < 0:
            raise ValueError("Negative frame count")
        self.render_requests += 1
        self.rgb_frames_received += rgb
        self.depth_frames_received += depth
        self.timeouts += int(timeout)

    def admit_observations(self, count):
        if count < 0 or self.admitted_observations + count > self.observation_budget:
            raise ValueError("Prospective observation budget exceeded")
        self.admitted_observations += count

    def begin_inference(self):
        """Charge before inference; failed inference attempts are not free."""
        if self.inferences >= self.inference_budget:
            raise ValueError("Prospective inference budget exhausted")
        self.inferences += 1

    def record_measured_state(self, positions):
        """Charge every measured stage, including stages before an aborted command."""
        checked = {u: np.asarray(p, dtype=float) for u, p in positions.items()}
        if not checked or any(
            p.shape != (3,) or not np.isfinite(p).all() for p in checked.values()
        ):
            raise ValueError("Finite full-fleet XYZ measurements required")
        if self._last and set(checked) != set(self._last):
            raise ValueError("Measured fleet identity changed")
        if self._last:
            for u, p in checked.items():
                distance = float(np.linalg.norm(p - self._last[u]))
                self.per_uav_travel_m[u] = self.per_uav_travel_m.get(u, 0) + distance
                self.total_travel_m += distance
            self.measured_stages += 1
        self._last = {u: p.copy() for u, p in checked.items()}
        # Preserve an overrun as evidence before failing, never truncate its cost.
        if self.total_travel_m > self.travel_budget_m + 1e-9:
            raise ValueError("Measured travel exceeded prospective fleet budget")
