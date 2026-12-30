"""Vectorized semantic-image projection into the common world frame."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from .mapping import ProjectedSemanticObservation, WorldGridSpec
from .observations import CameraExtrinsics, CameraIntrinsics, UAVState

FloatArray = NDArray[np.float64]


@dataclass(frozen=True)
class PixelSampling:
    """Deterministic pixel sampling starting at image coordinate ``(0, 0)``.

    A value of one samples every pixel. ``stride_u`` advances through image
    columns and ``stride_v`` advances through image rows.
    """

    stride_u: int = 1
    stride_v: int = 1

    def __post_init__(self) -> None:
        for name in ("stride_u", "stride_v"):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, np.integer))
                or value <= 0
            ):
                raise ValueError(f"{name} must be a positive integer.")
            object.__setattr__(self, name, int(value))


@dataclass(frozen=True)
class ProjectedWorldSamples:
    """Valid sampled pixels and their ground-plane intersections."""

    pixel_uv: FloatArray
    world_points_m: FloatArray
    relevance_values: FloatArray

    def __post_init__(self) -> None:
        pixel_uv = _readonly_matrix(self.pixel_uv, 2, "pixel_uv")
        world_points = _readonly_matrix(
            self.world_points_m,
            3,
            "world_points_m",
        )
        relevance = _readonly_vector(
            self.relevance_values,
            "relevance_values",
        )
        if not (len(pixel_uv) == len(world_points) == len(relevance)):
            raise ValueError("Projected sample arrays must have equal length.")
        object.__setattr__(self, "pixel_uv", pixel_uv)
        object.__setattr__(self, "world_points_m", world_points)
        object.__setattr__(self, "relevance_values", relevance)

    @property
    def sample_count(self) -> int:
        return len(self.relevance_values)


def _readonly_matrix(value: Any, columns: int, name: str) -> FloatArray:
    try:
        array = np.array(value, dtype=np.float64, copy=True)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite N x {columns} array.") from error
    if array.ndim != 2 or array.shape[1] != columns:
        raise ValueError(f"{name} must have shape (N, {columns}).")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain only finite values.")
    array.flags.writeable = False
    return array


def _readonly_vector(value: Any, name: str) -> FloatArray:
    try:
        array = np.array(value, dtype=np.float64, copy=True)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite one-dimensional array.") from error
    if array.ndim != 1 or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be a finite one-dimensional array.")
    array.flags.writeable = False
    return array


def project_semantic_relevance(
    relevance_image: Any,
    intrinsics: CameraIntrinsics,
    extrinsics: CameraExtrinsics,
    state: UAVState,
    ground_plane_z_m: float,
    sampling: PixelSampling = PixelSampling(),
) -> ProjectedWorldSamples:
    """Project valid sampled relevance pixels onto a horizontal world plane.

    This preserves the validated transform convention
    ``R_WC = R_WB R_BC`` and ``p_WC = p_WB + R_WB t_BC``. Only rays with
    ``r_W,z < 0`` and a strictly positive intersection distance are returned.
    """

    if not isinstance(intrinsics, CameraIntrinsics):
        raise ValueError("intrinsics must be a CameraIntrinsics instance.")
    if not isinstance(extrinsics, CameraExtrinsics):
        raise ValueError("extrinsics must be a CameraExtrinsics instance.")
    if not isinstance(state, UAVState):
        raise ValueError("state must be a UAVState instance.")
    if not isinstance(sampling, PixelSampling):
        raise ValueError("sampling must be a PixelSampling instance.")
    if isinstance(ground_plane_z_m, bool):
        raise ValueError("ground_plane_z_m must be finite.")
    try:
        plane_z = float(ground_plane_z_m)
    except (TypeError, ValueError) as error:
        raise ValueError("ground_plane_z_m must be finite.") from error
    if not np.isfinite(plane_z):
        raise ValueError("ground_plane_z_m must be finite.")

    try:
        relevance = np.asarray(relevance_image, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError("relevance_image must be a finite numeric array.") from error
    expected_shape = (intrinsics.height_px, intrinsics.width_px)
    if relevance.shape != expected_shape:
        raise ValueError(
            f"relevance_image must have shape {expected_shape}, "
            f"got {relevance.shape}."
        )
    if not np.all(np.isfinite(relevance)):
        raise ValueError("relevance_image must contain only finite values.")

    sampled_u = np.arange(0, intrinsics.width_px, sampling.stride_u)
    sampled_v = np.arange(0, intrinsics.height_px, sampling.stride_v)
    pixel_u, pixel_v = np.meshgrid(sampled_u, sampled_v)
    flat_u = pixel_u.ravel().astype(np.float64)
    flat_v = pixel_v.ravel().astype(np.float64)
    sampled_relevance = relevance[pixel_v, pixel_u].ravel()

    rays_camera = np.column_stack(
        (
            (flat_u - intrinsics.cx) / intrinsics.fx,
            (flat_v - intrinsics.cy) / intrinsics.fy,
            np.ones_like(flat_u),
        )
    )
    rotation_world_from_camera = (
        state.rotation_world_from_body @ extrinsics.rotation_body_from_camera
    )
    camera_position_world = state.position_world_m + (
        state.rotation_world_from_body
        @ extrinsics.translation_body_from_camera_m
    )
    rays_world = rays_camera @ rotation_world_from_camera.T
    denominator = rays_world[:, 2]
    distance = np.full(denominator.shape, np.nan, dtype=np.float64)
    downward = denominator < -1e-12
    distance[downward] = (
        plane_z - float(camera_position_world[2])
    ) / denominator[downward]
    valid = downward & (distance > 0.0) & np.isfinite(distance)

    points = camera_position_world + distance[valid, None] * rays_world[valid]
    points[:, 2] = plane_z
    return ProjectedWorldSamples(
        pixel_uv=np.column_stack((flat_u[valid], flat_v[valid])),
        world_points_m=points,
        relevance_values=sampled_relevance[valid],
    )


def aggregate_projected_samples(
    samples: ProjectedWorldSamples,
    grid: WorldGridSpec,
    uav_id: str,
    semantic_query: str,
    timestamp_s: float | None = None,
) -> ProjectedSemanticObservation:
    """Aggregate in-bounds pixels to one mean value per frame/world-cell.

    Projected points outside the half-open grid bounds are ignored; they are
    never clipped into boundary cells.
    """

    if not isinstance(samples, ProjectedWorldSamples):
        raise ValueError("samples must be a ProjectedWorldSamples instance.")
    if not isinstance(grid, WorldGridSpec):
        raise ValueError("grid must be a WorldGridSpec instance.")
    x = samples.world_points_m[:, 0]
    y = samples.world_points_m[:, 1]
    in_bounds = (
        (x >= grid.x_min_m)
        & (x < grid.x_max_m)
        & (y >= grid.y_min_m)
        & (y < grid.y_max_m)
    )
    columns = np.floor(
        (x[in_bounds] - grid.x_min_m) / grid.resolution_m
    ).astype(np.int64)
    rows = np.floor(
        (y[in_bounds] - grid.y_min_m) / grid.resolution_m
    ).astype(np.int64)
    values = samples.relevance_values[in_bounds]

    linear_indices = rows * grid.columns + columns
    unique_indices, inverse = np.unique(linear_indices, return_inverse=True)
    value_sums = np.bincount(inverse, weights=values)
    pixel_counts = np.bincount(inverse)
    cell_means = value_sums / pixel_counts

    return ProjectedSemanticObservation(
        uav_id=uav_id,
        semantic_query=semantic_query,
        cell_rows=unique_indices // grid.columns,
        cell_columns=unique_indices % grid.columns,
        relevance_values=cell_means,
        timestamp_s=timestamp_s,
        projected_sample_count=samples.sample_count,
    )


def project_relevance_to_grid(
    relevance_image: Any,
    semantic_query: str,
    intrinsics: CameraIntrinsics,
    extrinsics: CameraExtrinsics,
    state: UAVState,
    grid: WorldGridSpec,
    sampling: PixelSampling = PixelSampling(),
) -> ProjectedSemanticObservation:
    """Project and aggregate one UAV frame into a sparse grid observation."""

    samples = project_semantic_relevance(
        relevance_image=relevance_image,
        intrinsics=intrinsics,
        extrinsics=extrinsics,
        state=state,
        ground_plane_z_m=grid.ground_plane_z_m,
        sampling=sampling,
    )
    return aggregate_projected_samples(
        samples=samples,
        grid=grid,
        uav_id=state.uav_id,
        semantic_query=semantic_query,
        timestamp_s=state.timestamp_s,
    )
