import numpy as np
import pytest

from semantic_uav_coverage.geometry import PinholeCamera
from semantic_uav_coverage.observations import (
    ActiveSensingSet,
    CameraExtrinsics,
    CameraIntrinsics,
    RGBObservation,
    UAVState,
)


def valid_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(640, 360, 180.0, 180.0, 320.0, 180.0)


def valid_extrinsics() -> CameraExtrinsics:
    return CameraExtrinsics(np.diag([1.0, -1.0, -1.0]), [0.0, 0.0, -0.2])


def valid_state(uav_id: str = "uav-1", timestamp_s: float | None = 1.25) -> UAVState:
    return UAVState(
        uav_id=uav_id,
        position_world_m=[1.0, 2.0, 5.0],
        rotation_world_from_body=np.eye(3),
        timestamp_s=timestamp_s,
        linear_velocity_world_m_s=[0.1, 0.0, 0.0],
        angular_velocity_body_rad_s=[0.0, 0.0, 0.01],
    )


def test_camera_intrinsics_are_explicit_and_validated() -> None:
    intrinsics = valid_intrinsics()
    np.testing.assert_allclose(
        intrinsics.matrix,
        [[180.0, 0.0, 320.0], [0.0, 180.0, 180.0], [0.0, 0.0, 1.0]],
    )


def test_existing_pinhole_camera_adapts_without_api_changes() -> None:
    legacy_camera = PinholeCamera(640, 360, 90.0)
    intrinsics = CameraIntrinsics.from_pinhole_camera(legacy_camera)

    assert intrinsics.width_px == 640
    assert intrinsics.height_px == 360
    assert intrinsics.cx == pytest.approx(320.0)
    assert intrinsics.cy == pytest.approx(180.0)
    assert intrinsics.fx == pytest.approx(180.0)
    assert intrinsics.fy == pytest.approx(180.0)


@pytest.mark.parametrize(
    ("arguments", "message"),
    [
        ((0, 360, 180.0, 180.0, 0.0, 0.0), "width_px"),
        ((640, 360, 0.0, 180.0, 320.0, 180.0), "fx and fy"),
        ((640, 360, 180.0, -1.0, 320.0, 180.0), "fx and fy"),
        ((640, 360, 180.0, 180.0, 640.0, 180.0), "cx"),
        ((640, 360, 180.0, 180.0, 320.0, float("nan")), "cy"),
    ],
)
def test_camera_intrinsics_reject_invalid_values(
    arguments: tuple[object, ...],
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        CameraIntrinsics(*arguments)


def test_camera_extrinsics_validate_and_own_read_only_arrays() -> None:
    rotation = np.diag([1.0, -1.0, -1.0])
    translation = np.array([0.0, 0.0, -0.2])
    extrinsics = CameraExtrinsics(rotation, translation)
    rotation[0, 0] = 9.0
    translation[2] = 9.0

    np.testing.assert_allclose(
        extrinsics.rotation_body_from_camera,
        np.diag([1.0, -1.0, -1.0]),
    )
    np.testing.assert_allclose(
        extrinsics.translation_body_from_camera_m,
        [0.0, 0.0, -0.2],
    )
    assert extrinsics.rotation_body_from_camera.flags.writeable is False
    assert extrinsics.translation_body_from_camera_m.flags.writeable is False


@pytest.mark.parametrize(
    "rotation",
    [
        np.eye(2),
        np.full((3, 3), np.nan),
        np.diag([1.0, 1.0, -1.0]),
        np.array([[1.0, 0.1, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
    ],
)
def test_camera_extrinsics_reject_invalid_rotations(rotation: np.ndarray) -> None:
    with pytest.raises(ValueError):
        CameraExtrinsics(rotation, [0.0, 0.0, 0.0])


@pytest.mark.parametrize(
    "translation",
    [[0.0, 0.0], [0.0, 0.0, float("inf")], ["not", "numeric", "data"]],
)
def test_camera_extrinsics_reject_invalid_translation(translation: object) -> None:
    with pytest.raises(ValueError):
        CameraExtrinsics(np.eye(3), translation)


def test_uav_state_validates_identity_pose_motion_and_timestamp() -> None:
    position = np.array([1.0, 2.0, 5.0])
    state = UAVState(
        "vehicle-a",
        position,
        np.eye(3),
        timestamp_s=2.0,
        linear_velocity_world_m_s=[0.1, 0.2, 0.3],
        angular_velocity_body_rad_s=[0.01, 0.02, 0.03],
    )
    position[0] = 99.0

    assert state.uav_id == "vehicle-a"
    np.testing.assert_allclose(state.position_world_m, [1.0, 2.0, 5.0])
    assert state.position_world_m.flags.writeable is False
    assert state.timestamp_s == 2.0


@pytest.mark.parametrize(
    "state_kwargs",
    [
        {"uav_id": ""},
        {"uav_id": " padded "},
        {"position_world_m": [0.0, 1.0]},
        {"rotation_world_from_body": np.diag([1.0, 1.0, -1.0])},
        {"timestamp_s": -0.1},
        {"linear_velocity_world_m_s": [0.0, float("nan"), 0.0]},
        {"angular_velocity_body_rad_s": [0.0, 0.0]},
    ],
)
def test_uav_state_rejects_invalid_fields(state_kwargs: dict[str, object]) -> None:
    values: dict[str, object] = {
        "uav_id": "uav-1",
        "position_world_m": [0.0, 0.0, 5.0],
        "rotation_world_from_body": np.eye(3),
    }
    values.update(state_kwargs)
    with pytest.raises(ValueError):
        UAVState(**values)


def test_rgb_observation_validates_image_and_pose_reference() -> None:
    image = np.zeros((360, 640, 3), dtype=np.uint8)
    state = valid_state()
    observation = RGBObservation(
        "uav-1",
        image,
        state,
        valid_intrinsics(),
        valid_extrinsics(),
    )
    image[0, 0, 0] = 255

    assert observation.timestamp_s == state.timestamp_s
    assert observation.image[0, 0, 0] == 0
    assert observation.image.flags.writeable is False


@pytest.mark.parametrize(
    ("uav_id", "image", "timestamp_s"),
    [
        ("another-uav", np.zeros((360, 640, 3), dtype=np.uint8), 1.25),
        ("uav-1", np.zeros((360, 640), dtype=np.uint8), 1.25),
        ("uav-1", np.zeros((360, 640, 3), dtype=np.float32), 1.25),
        ("uav-1", np.zeros((360, 640, 3), dtype=np.uint8), 2.0),
    ],
)
def test_rgb_observation_rejects_inconsistent_data(
    uav_id: str,
    image: np.ndarray,
    timestamp_s: float,
) -> None:
    with pytest.raises(ValueError):
        RGBObservation(
            uav_id,
            image,
            valid_state(),
            valid_intrinsics(),
            valid_extrinsics(),
            timestamp_s,
        )


@pytest.mark.parametrize(
    "active_ids",
    [("uav-1",), ("uav-1", "uav-3"), ("uav-1", "uav-2", "uav-3")],
)
def test_active_sensing_supports_one_multiple_or_all_uavs(
    active_ids: tuple[str, ...],
) -> None:
    fleet = ("uav-1", "uav-2", "uav-3")
    sensing = ActiveSensingSet(fleet, active_ids)

    assert sensing.active_uav_ids == active_ids
    assert sensing.coverage_uav_ids == fleet
    assert sensing.all_uavs_active is (set(active_ids) == set(fleet))


def test_empty_sensing_set_is_conditional_on_semantic_update() -> None:
    fleet = ("uav-1", "uav-2")
    with pytest.raises(ValueError, match="must not be empty"):
        ActiveSensingSet(fleet, ())

    inactive = ActiveSensingSet(fleet, (), require_nonempty=False)
    assert inactive.active_uav_ids == ()
    assert inactive.coverage_uav_ids == fleet


@pytest.mark.parametrize(
    ("fleet", "active"),
    [
        (("uav-1", "uav-1"), ("uav-1",)),
        (("uav-1", "uav-2"), ("uav-1", "uav-1")),
        (("uav-1", "uav-2"), ("unknown",)),
    ],
)
def test_active_sensing_rejects_duplicate_or_unknown_ids(
    fleet: tuple[str, ...],
    active: tuple[str, ...],
) -> None:
    with pytest.raises(ValueError):
        ActiveSensingSet(fleet, active)
