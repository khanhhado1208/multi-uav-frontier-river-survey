"""Camera-frame, body-frame, and world-frame geometry.

The conventions match the validated Flightmare nadir-camera experiment:

* world ``+z`` points upward;
* image ``u`` increases right and ``v`` increases downward;
* Euler input is ``[yaw, pitch, roll]``;
* ``R_WB = Rz(yaw) Ry(pitch) Rx(roll)``;
* the effective OpenCV camera-to-body mapping is ``diag(1, -1, -1)``.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]

NADIR_ROTATION_BODY_FROM_CAMERA: FloatArray = np.diag(
    np.array([1.0, -1.0, -1.0], dtype=np.float64)
)


def _vector3(value: Iterable[float], name: str) -> FloatArray:
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (3,):
        raise ValueError(f"{name} must have shape (3,), got {vector.shape}.")
    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain only finite values.")
    return vector


def _rotation3(value: Iterable[Iterable[float]], name: str) -> FloatArray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (3, 3):
        raise ValueError(f"{name} must have shape (3, 3), got {matrix.shape}.")
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must contain only finite values.")
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9):
        raise ValueError(f"{name} must be orthogonal.")
    if not math.isclose(float(np.linalg.det(matrix)), 1.0, abs_tol=1e-9):
        raise ValueError(f"{name} must be a proper rotation.")
    return matrix


@dataclass(frozen=True)
class PinholeCamera:
    """Pinhole intrinsics derived from image size and vertical FOV."""

    width_px: int
    height_px: int
    vertical_fov_deg: float

    def __post_init__(self) -> None:
        if self.width_px <= 0 or self.height_px <= 0:
            raise ValueError("Image dimensions must be positive.")
        if not 0.0 < self.vertical_fov_deg < 180.0:
            raise ValueError("Vertical FOV must lie strictly between 0 and 180.")

    @property
    def cx_px(self) -> float:
        return self.width_px / 2.0

    @property
    def cy_px(self) -> float:
        return self.height_px / 2.0

    @property
    def fy_px(self) -> float:
        half_angle = math.radians(self.vertical_fov_deg) / 2.0
        return (self.height_px / 2.0) / math.tan(half_angle)

    @property
    def fx_px(self) -> float:
        # Flightmare uses square pixels for this camera configuration.
        return self.fy_px

    @property
    def horizontal_fov_deg(self) -> float:
        half_angle = math.atan((self.width_px / 2.0) / self.fx_px)
        return math.degrees(2.0 * half_angle)

    @property
    def matrix(self) -> FloatArray:
        return np.array(
            [
                [self.fx_px, 0.0, self.cx_px],
                [0.0, self.fy_px, self.cy_px],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def ray_camera(self, pixel_u: float, pixel_v: float) -> FloatArray:
        """Return a normalized OpenCV camera-frame ray for one pixel."""

        if not math.isfinite(pixel_u) or not math.isfinite(pixel_v):
            raise ValueError("Pixel coordinates must be finite.")
        ray = np.array(
            [
                (pixel_u - self.cx_px) / self.fx_px,
                (pixel_v - self.cy_px) / self.fy_px,
                1.0,
            ],
            dtype=np.float64,
        )
        return ray / np.linalg.norm(ray)


def rotation_world_from_body(
    yaw_rad: float,
    pitch_rad: float,
    roll_rad: float,
) -> FloatArray:
    """Construct ``R_WB`` using the registered Z-Y-X Euler convention."""

    angles = np.asarray([yaw_rad, pitch_rad, roll_rad], dtype=np.float64)
    if not np.all(np.isfinite(angles)):
        raise ValueError("Euler angles must be finite.")

    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)

    rotation_z = np.array(
        [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    rotation_y = np.array(
        [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]],
        dtype=np.float64,
    )
    rotation_x = np.array(
        [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]],
        dtype=np.float64,
    )
    return rotation_z @ rotation_y @ rotation_x


def camera_pose_from_uav(
    uav_position_world_m: Iterable[float],
    euler_zyx_rad: Iterable[float],
    camera_offset_body_m: Iterable[float] = (0.0, 0.0, -0.2),
    rotation_body_from_camera: Iterable[Iterable[float]] = (
        (1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, -1.0),
    ),
) -> tuple[FloatArray, FloatArray]:
    """Return camera position ``p_WC`` and rotation ``R_WC``."""

    position = _vector3(uav_position_world_m, "uav_position_world_m")
    euler = _vector3(euler_zyx_rad, "euler_zyx_rad")
    offset = _vector3(camera_offset_body_m, "camera_offset_body_m")
    rotation_bc = _rotation3(
        rotation_body_from_camera,
        "rotation_body_from_camera",
    )

    rotation_wb = rotation_world_from_body(*euler)
    camera_position = position + rotation_wb @ offset
    rotation_wc = rotation_wb @ rotation_bc
    return camera_position, rotation_wc


def project_pixel_to_plane(
    camera: PinholeCamera,
    pixel_u: float,
    pixel_v: float,
    camera_position_world_m: Iterable[float],
    rotation_world_from_camera: Iterable[Iterable[float]],
    plane_z_m: float = 0.0,
) -> FloatArray:
    """Back-project a pixel and intersect its ray with ``z = plane_z_m``."""

    if not math.isfinite(plane_z_m):
        raise ValueError("plane_z_m must be finite.")

    camera_position = _vector3(
        camera_position_world_m,
        "camera_position_world_m",
    )
    rotation_wc = _rotation3(
        rotation_world_from_camera,
        "rotation_world_from_camera",
    )
    ray_world = rotation_wc @ camera.ray_camera(pixel_u, pixel_v)
    ray_world /= np.linalg.norm(ray_world)

    denominator = float(ray_world[2])
    if abs(denominator) <= 1e-12:
        raise ValueError("The pixel ray is parallel to the target plane.")

    distance = (plane_z_m - float(camera_position[2])) / denominator
    if distance <= 0.0:
        raise ValueError("The target-plane intersection is behind the camera.")

    point = camera_position + distance * ray_world
    point[2] = plane_z_m
    return point
