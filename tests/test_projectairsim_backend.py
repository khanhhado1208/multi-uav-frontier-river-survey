"""Analytical packet fixtures test decoding, not live renderer qualification."""

import numpy as np
import pytest

from semantic_uav_coverage.backend_contract import CaptureAssociationError, CaptureGate
from semantic_uav_coverage.observations import CameraExtrinsics, CameraIntrinsics
from semantic_uav_coverage.projectairsim_backend import decode_capture_pair


def pair():
    common = dict(
        time_stamp=100,
        height=2,
        width=2,
        big_endian=False,
        pos_x=20.0,
        pos_y=10.0,
        pos_z=-24.8,
        rot_w=2**-0.5,
        rot_x=0.0,
        rot_y=-(2**-0.5),
        rot_z=0.0,
    )
    rgb = dict(common, encoding="BGR", data=bytes([1, 2, 3] * 4))
    depth = dict(
        common, encoding="16FC1", data=np.full((2, 2), 25.25, dtype="<f2").tobytes()
    )
    kwargs = dict(
        uav_id="a",
        session_id="boot",
        camera_id="Down",
        sim_time_ns=100,
        intrinsics=CameraIntrinsics(2, 2, 1, 1, 1, 1),
        extrinsics=CameraExtrinsics(np.diag([1.0, -1.0, -1.0]), [0, 0, -0.2]),
    )
    return rgb, depth, kwargs


def test_native_camera_pose_reconstructs_hado_pose_and_optical_metric_depth():
    rgb, depth, kwargs = pair()
    item = decode_capture_pair(rgb, depth, **kwargs)
    np.testing.assert_allclose(item.rgb.state.position_world_m, [10, 20, 25])
    np.testing.assert_allclose(
        item.rgb.state.rotation_world_from_body, np.eye(3), atol=1e-14
    )
    np.testing.assert_array_equal(item.rgb.image[0, 0], [3, 2, 1])
    np.testing.assert_array_equal(item.depth_m, 25.25)
    assert len(CaptureGate("boot", ["a"], "Down").admit([item], after_time_ns=90)) == 1


def test_equal_timestamp_cannot_hide_different_camera_poses():
    rgb, depth, kwargs = pair()
    depth["pos_x"] += 100
    with pytest.raises(CaptureAssociationError, match="poses differ"):
        decode_capture_pair(rgb, depth, **kwargs)


def test_legacy_depth_units_are_never_guessed():
    rgb, depth, kwargs = pair()
    depth["encoding"] = "16UC1"
    with pytest.raises(CaptureAssociationError, match="16FC1"):
        decode_capture_pair(rgb, depth, **kwargs)


def test_later_server_time_does_not_relabel_an_old_capture():
    rgb, depth, kwargs = pair()
    kwargs["sim_time_ns"] = 200
    item = decode_capture_pair(rgb, depth, **kwargs)
    with pytest.raises(CaptureAssociationError, match="times disagree"):
        CaptureGate("boot", ["a"], "Down").admit([item], after_time_ns=90)
