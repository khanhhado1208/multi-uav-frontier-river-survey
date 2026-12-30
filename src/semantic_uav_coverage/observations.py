"""Simulator-independent observation and active-sensing contracts."""

from __future__ import annotations

import math
from dataclasses import InitVar, dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from .geometry import PinholeCamera

FloatArray = NDArray[np.float64]
UInt8Array = NDArray[np.uint8]


def _validate_uav_id(value: Any, name: str = "uav_id") -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise ValueError(f"{name} must be a nonempty string without edge whitespace.")
    return value


def _validate_uav_ids(values: Any, name: str) -> tuple[str, ...]:
    try:
        identifiers = tuple(
            _validate_uav_id(value, f"{name}[{index}]")
            for index, value in enumerate(values)
        )
    except TypeError as error:
        raise ValueError(f"{name} must be an iterable of UAV identifiers.") from error
    if len(set(identifiers)) != len(identifiers):
        raise ValueError(f"{name} must not contain duplicate UAV identifiers.")
    return identifiers


def _readonly_float_array(value: Any, shape: tuple[int, ...], name: str) -> FloatArray:
    try:
        array = np.array(value, dtype=np.float64, copy=True)
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"{name} must be a numeric array with shape {shape}."
        ) from error
    if array.shape != shape:
        raise ValueError(f"{name} must have shape {shape}, got {array.shape}.")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain only finite values.")
    array.flags.writeable = False
    return array


def _readonly_rotation(value: Any, name: str) -> FloatArray:
    rotation = _readonly_float_array(value, (3, 3), name)
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9, rtol=0.0):
        raise ValueError(f"{name} must be orthonormal.")
    if not math.isclose(
        float(np.linalg.det(rotation)),
        1.0,
        abs_tol=1e-9,
        rel_tol=0.0,
    ):
        raise ValueError(f"{name} must be a proper rotation with determinant +1.")
    return rotation


def _optional_nonnegative_float(value: Any, name: str) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a finite nonnegative number.")
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite nonnegative number.") from error
    if not math.isfinite(number) or number < 0.0:
        raise ValueError(f"{name} must be a finite nonnegative number.")
    return number


@dataclass(frozen=True)
class CameraIntrinsics:
    """Explicit pinhole calibration in source-image pixel coordinates."""

    width_px: int
    height_px: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        for name in ("width_px", "height_px"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
                raise ValueError(f"{name} must be a positive integer.")
            if int(value) <= 0:
                raise ValueError(f"{name} must be a positive integer.")
            object.__setattr__(self, name, int(value))

        for name in ("fx", "fy", "cx", "cy"):
            value = getattr(self, name)
            if isinstance(value, bool):
                raise ValueError(f"{name} must be finite.")
            try:
                number = float(value)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{name} must be finite.") from error
            if not math.isfinite(number):
                raise ValueError(f"{name} must be finite.")
            object.__setattr__(self, name, number)

        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError("fx and fy must be strictly positive.")
        if not 0.0 <= self.cx < self.width_px:
            raise ValueError("cx must lie within the image width.")
        if not 0.0 <= self.cy < self.height_px:
            raise ValueError("cy must lie within the image height.")

    @classmethod
    def from_pinhole_camera(cls, camera: PinholeCamera) -> CameraIntrinsics:
        """Adapt the existing vertical-FOV camera without changing its API."""

        if not isinstance(camera, PinholeCamera):
            raise ValueError("camera must be a PinholeCamera instance.")
        return cls(
            width_px=camera.width_px,
            height_px=camera.height_px,
            fx=camera.fx_px,
            fy=camera.fy_px,
            cx=camera.cx_px,
            cy=camera.cy_px,
        )

    @property
    def matrix(self) -> FloatArray:
        """Return the 3 x 3 intrinsic matrix ``K``."""

        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )


@dataclass(frozen=True)
class CameraExtrinsics:
    """Camera-to-body transform ``p_B = R_BC p_C + t_BC``.

    ``rotation_body_from_camera`` is ``R_BC``. The translation is the camera
    origin expressed in the body frame: the vector from the body origin to the
    camera origin, expressed in body coordinates.
    """

    rotation_body_from_camera: FloatArray
    translation_body_from_camera_m: FloatArray

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "rotation_body_from_camera",
            _readonly_rotation(
                self.rotation_body_from_camera,
                "rotation_body_from_camera",
            ),
        )
        object.__setattr__(
            self,
            "translation_body_from_camera_m",
            _readonly_float_array(
                self.translation_body_from_camera_m,
                (3,),
                "translation_body_from_camera_m",
            ),
        )


@dataclass(frozen=True)
class UAVState:
    """Pose and optional motion of one stably identified UAV.

    ``rotation_world_from_body`` is ``R_WB`` and maps body-frame vectors into
    the common world frame. Linear velocity is world-frame; angular velocity
    is body-frame.
    """

    uav_id: str
    position_world_m: FloatArray
    rotation_world_from_body: FloatArray
    timestamp_s: float | None = None
    linear_velocity_world_m_s: FloatArray | None = None
    angular_velocity_body_rad_s: FloatArray | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "uav_id", _validate_uav_id(self.uav_id))
        object.__setattr__(
            self,
            "position_world_m",
            _readonly_float_array(self.position_world_m, (3,), "position_world_m"),
        )
        object.__setattr__(
            self,
            "rotation_world_from_body",
            _readonly_rotation(
                self.rotation_world_from_body,
                "rotation_world_from_body",
            ),
        )
        object.__setattr__(
            self,
            "timestamp_s",
            _optional_nonnegative_float(self.timestamp_s, "timestamp_s"),
        )
        for name in (
            "linear_velocity_world_m_s",
            "angular_velocity_body_rad_s",
        ):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(
                    self,
                    name,
                    _readonly_float_array(value, (3,), name),
                )


@dataclass(frozen=True)
class RGBObservation:
    """One time-aligned uint8 RGB image, UAV state, and camera calibration."""

    uav_id: str
    image: UInt8Array
    state: UAVState
    intrinsics: CameraIntrinsics
    extrinsics: CameraExtrinsics
    timestamp_s: float | None = None

    def __post_init__(self) -> None:
        identifier = _validate_uav_id(self.uav_id)
        if identifier != self.state.uav_id:
            raise ValueError("RGBObservation uav_id must match state.uav_id.")
        if not isinstance(self.intrinsics, CameraIntrinsics):
            raise ValueError("intrinsics must be a CameraIntrinsics instance.")
        if not isinstance(self.extrinsics, CameraExtrinsics):
            raise ValueError("extrinsics must be a CameraExtrinsics instance.")

        image = np.asarray(self.image)
        expected_shape = (
            self.intrinsics.height_px,
            self.intrinsics.width_px,
            3,
        )
        if image.shape != expected_shape:
            raise ValueError(
                f"image must have shape {expected_shape}, got {image.shape}."
            )
        if image.dtype != np.uint8:
            raise ValueError("image must have dtype uint8.")
        image = np.array(image, copy=True)
        image.flags.writeable = False

        timestamp = _optional_nonnegative_float(self.timestamp_s, "timestamp_s")
        if timestamp is None:
            timestamp = self.state.timestamp_s
        elif self.state.timestamp_s is not None and not math.isclose(
            timestamp,
            self.state.timestamp_s,
            abs_tol=1e-9,
            rel_tol=0.0,
        ):
            raise ValueError("Observation and state timestamps must match.")

        object.__setattr__(self, "uav_id", identifier)
        object.__setattr__(self, "image", image)
        object.__setattr__(self, "timestamp_s", timestamp)


@dataclass(frozen=True)
class ActiveSensingSet:
    """Validated active sensing set ``S_t`` within a coverage fleet.

    ``active_uav_ids`` selects semantic-observation contributors only.
    ``coverage_uav_ids`` remains the complete configured coverage fleet.
    """

    coverage_uav_ids: tuple[str, ...]
    active_uav_ids: tuple[str, ...]
    require_nonempty: InitVar[bool] = True

    def __post_init__(self, require_nonempty: bool) -> None:
        coverage = _validate_uav_ids(self.coverage_uav_ids, "coverage_uav_ids")
        active = _validate_uav_ids(self.active_uav_ids, "active_uav_ids")
        if not coverage:
            raise ValueError("coverage_uav_ids must not be empty.")
        if require_nonempty and not active:
            raise ValueError("active_uav_ids must not be empty for a semantic update.")
        unknown = tuple(
            identifier for identifier in active if identifier not in coverage
        )
        if unknown:
            raise ValueError(f"Unknown active sensing UAV identifiers: {unknown}.")
        object.__setattr__(self, "coverage_uav_ids", coverage)
        object.__setattr__(self, "active_uav_ids", active)

    @property
    def all_uavs_active(self) -> bool:
        return set(self.active_uav_ids) == set(self.coverage_uav_ids)
