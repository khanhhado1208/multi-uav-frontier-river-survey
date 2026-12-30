"""Adversarial capture lineage and partial-execution resource checks."""

from dataclasses import replace

import numpy as np
import pytest

from semantic_uav_coverage.backend_contract import (
    CaptureAssociationError,
    CaptureGate,
    CaptureReceipt,
    HADOObservation,
    ResourceLedger,
)
from semantic_uav_coverage.observations import (
    CameraExtrinsics,
    CameraIntrinsics,
    RGBObservation,
    UAVState,
)


def observation(uav="a", t=100, session="boot1", x=0):
    state = UAVState(uav, [x, 0, 25], np.eye(3), timestamp_s=t / 1e9)
    rgb = RGBObservation(
        uav,
        np.zeros((2, 2, 3), dtype=np.uint8),
        state,
        CameraIntrinsics(2, 2, 1, 1, 1, 1),
        CameraExtrinsics(np.eye(3), np.zeros(3)),
        timestamp_s=t / 1e9,
    )
    return HADOObservation(
        rgb, np.full((2, 2), 25.0), CaptureReceipt(session, uav, "Down", t, t, t, t)
    )


def test_abab_old_native_frame_rejected_despite_new_local_call_and_delay():
    gate = CaptureGate("boot1", ["a"], "Down")
    for i, x in enumerate([0, 100, 0, 100], 1):
        t = i * 100
        gate.admit([observation(t=t, x=x)], after_time_ns=t - 1)
        with pytest.raises(CaptureAssociationError, match="Stale"):
            gate.admit([observation(t=t, x=x)], after_time_ns=t)


def test_rgb_depth_mismatch_does_not_advance_gate():
    item = observation()
    bad = replace(item, receipt=replace(item.receipt, depth_time_ns=99))
    gate = CaptureGate("boot1", ["a"], "Down")
    with pytest.raises(CaptureAssociationError, match="times disagree"):
        gate.admit([bad], after_time_ns=90)
    assert gate.last_time_ns == -1
    assert len(gate.admit([item], after_time_ns=90)) == 1


def test_restart_and_cross_vehicle_packets_rejected():
    gate = CaptureGate("boot2", ["a"], "Down")
    with pytest.raises(CaptureAssociationError, match="association"):
        gate.admit([observation(session="boot1")], after_time_ns=0)
    item = observation(session="boot2")
    item = replace(item, receipt=replace(item.receipt, uav_id="b"))
    with pytest.raises(CaptureAssociationError, match="association"):
        gate.admit([item], after_time_ns=0)


def test_fleet_admission_atomic_and_depth_immutable():
    gate = CaptureGate("boot1", ["a", "b", "c"], "Down")
    batch = [observation(uav=u) for u in "abc"]
    with pytest.raises(CaptureAssociationError, match="Missing"):
        gate.admit(batch[:2], after_time_ns=90)
    result = gate.admit(batch, after_time_ns=90)
    assert len(result) == 3
    assert not result[0].depth_m.flags.writeable


def test_failed_and_intermediate_acquisitions_are_not_free():
    ledger = ResourceLedger(100, 3, 3)
    ledger.record_capture(rgb=3, depth=3)  # startup/discarded
    ledger.record_capture(timeout=True)
    ledger.record_capture(rgb=3, depth=3)  # intermediate/discarded
    assert ledger.render_requests == 3
    assert ledger.rgb_frames_received == 6
    assert ledger.timeouts == 1
    assert ledger.admitted_observations == 0
    ledger.begin_inference()  # still charged if inference subsequently fails
    assert ledger.inferences == 1


def test_partial_execution_and_budget_overrun_preserved_not_clipped():
    ledger = ResourceLedger(5, 3, 3)
    ledger.proposals += 3  # proposed final targets alone execute nothing
    assert ledger.command_attempts == 0
    ledger.record_measured_state({"a": [0, 0, 25]})
    ledger.command_attempts += 1
    ledger.record_measured_state({"a": [3, 0, 25]})
    assert ledger.total_travel_m == 3  # charged even if next stage times out
    with pytest.raises(ValueError, match="travel exceeded"):
        ledger.record_measured_state({"a": [6, 0, 25]})
    assert ledger.total_travel_m == 6
    assert ledger.per_uav_travel_m["a"] == 6
