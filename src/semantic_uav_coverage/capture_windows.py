"""Atomic batches of individually synchronized observations during a pose hold.

This successor composes the existing strict single-camera gate. It does not
certify a renderer: native pixel/pose semantics must be qualified independently.
Distinct UAVs retain distinct native times; no timestamp is rounded or replaced.
"""

from __future__ import annotations

import copy

import numpy as np

from .backend_contract import CaptureAssociationError, CaptureGate


class StationaryBatchGate:
    """Validate a full batch in a measured, exclusively owned stationary window.

    The adapter must prevent commands during acquisition, use non-physics pose
    holds, and supply native clock endpoints and measured HADO XYZ metres.
    This contract does not cover moving acquisitions or general asynchronous
    fusion. Window endpoints describe the request; each receipt describes its
    own native sensing event, which need not equal the request's ending time.
    """

    def __init__(
        self, session_id, uav_ids, camera_id, *, maximum_window_ns=100_000_000
    ):
        # Reuse the original constructor's identifier validation.
        CaptureGate(session_id, uav_ids, camera_id)
        self.uav_ids = tuple(uav_ids)
        self.maximum_window_ns = maximum_window_ns
        self.gates = {u: CaptureGate(session_id, (u,), camera_id) for u in uav_ids}

    def admit(
        self,
        batch,
        *,
        after_time_ns,
        through_time_ns,
        positions_before_m,
        positions_after_m,
        rotations_before,
        rotations_after,
    ):
        """Admit all cameras or none, preserving per-UAV native time and depth.

        Each native event must lie in (after, through], strictly after the motion
        barrier and prior admission. Body positions before/after the window and
        acquisition-bound positions must agree within the inherited 1 cm pose
        check. Failed batches cannot advance any camera's admission state.
        """
        if any(type(t) is not int or t < 0 for t in (after_time_ns, through_time_ns)):
            raise CaptureAssociationError("Native integer window endpoints required")
        if not 0 < through_time_ns - after_time_ns <= self.maximum_window_ns:
            raise CaptureAssociationError("Invalid or over-budget stationary window")
        by_id = {item.rgb.uav_id: item for item in batch}
        if len(by_id) != len(batch) or set(by_id) != set(self.uav_ids):
            raise CaptureAssociationError("Missing, duplicate, or unexpected UAV")
        if any(
            set(p) != set(self.uav_ids)
            for p in (
                positions_before_m,
                positions_after_m,
                rotations_before,
                rotations_after,
            )
        ):
            raise CaptureAssociationError("Complete measured fleet poses required")
        candidates = {u: copy.copy(gate) for u, gate in self.gates.items()}
        admitted = []
        for uav in self.uav_ids:
            before = np.asarray(positions_before_m[uav], dtype=float)
            after = np.asarray(positions_after_m[uav], dtype=float)
            if any(
                p.shape != (3,) or not np.isfinite(p).all() for p in (before, after)
            ):
                raise CaptureAssociationError("Finite HADO XYZ positions required")
            if not np.allclose(before, after, atol=0.01, rtol=0):
                raise CaptureAssociationError("UAV moved during stationary window")
            item = by_id[uav]
            before_rotation = np.asarray(rotations_before[uav], dtype=float)
            after_rotation = np.asarray(rotations_after[uav], dtype=float)
            if any(
                r.shape != (3, 3)
                or not np.isfinite(r).all()
                or not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
                or not np.isclose(np.linalg.det(r), 1.0, atol=1e-6, rtol=0)
                for r in (before_rotation, after_rotation)
            ):
                raise CaptureAssociationError("Measured proper body rotations required")
            if not np.allclose(before_rotation, after_rotation, atol=1e-6, rtol=0):
                raise CaptureAssociationError("UAV rotated during stationary window")
            if not np.allclose(
                item.rgb.state.rotation_world_from_body,
                before_rotation,
                atol=1e-6,
                rtol=0,
            ):
                raise CaptureAssociationError(
                    "Capture orientation differs from held pose"
                )
            if not np.allclose(
                item.rgb.state.position_world_m, before, atol=0.01, rtol=0
            ):
                raise CaptureAssociationError("Capture pose differs from held pose")
            t = item.receipt.rgb_time_ns
            if t > through_time_ns:
                raise CaptureAssociationError("Capture lies beyond native window")
            if item.rgb.state.timestamp_s is None or not np.isclose(
                item.rgb.state.timestamp_s, t / 1e9, rtol=0, atol=1e-9
            ):
                raise CaptureAssociationError("Acquisition-bound state time differs")
            admitted.extend(candidates[uav].admit([item], after_time_ns=after_time_ns))
        self.gates = candidates
        return tuple(admitted)
