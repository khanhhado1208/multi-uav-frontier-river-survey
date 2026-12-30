import numpy as np
import pytest

from semantic_uav_coverage.geometry import (
    NADIR_ROTATION_BODY_FROM_CAMERA,
    PinholeCamera,
    project_pixel_to_plane,
)
from semantic_uav_coverage.mapping import WorldGridSpec
from semantic_uav_coverage.observations import (
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (
    PixelSampling,
    ProjectedWorldSamples,
    aggregate_projected_samples,
    project_relevance_to_grid,
    project_semantic_relevance,
)


def validated_calibration() -> tuple[CameraIntrinsics, CameraExtrinsics]:
    return (
        CameraIntrinsics(640, 360, 180.0, 180.0, 320.0, 180.0),
        CameraExtrinsics(
            NADIR_ROTATION_BODY_FROM_CAMERA,
            [0.0, 0.0, -0.2],
        ),
    )


def level_state(
    uav_id: str = "uav-1",
    position: tuple[float, float, float] = (0.0, 0.0, 5.0),
) -> UAVState:
    return UAVState(uav_id, position, np.eye(3), timestamp_s=2.0)


def test_vectorized_projection_matches_validated_scalar_pixels() -> None:
    intrinsics, extrinsics = validated_calibration()
    state = level_state()
    projected = project_semantic_relevance(
        np.zeros((360, 640)),
        intrinsics,
        extrinsics,
        state,
        ground_plane_z_m=0.0,
    )
    scalar_camera = PinholeCamera(640, 360, 90.0)
    camera_position = np.array([0.0, 0.0, 4.8])
    rotation_world_from_camera = NADIR_ROTATION_BODY_FROM_CAMERA

    for pixel in ((320, 180), (410, 180), (230, 180), (320, 270), (320, 90)):
        matches = np.all(projected.pixel_uv == pixel, axis=1)
        assert np.count_nonzero(matches) == 1
        vectorized_point = projected.world_points_m[matches][0]
        scalar_point = project_pixel_to_plane(
            scalar_camera,
            *pixel,
            camera_position,
            rotation_world_from_camera,
        )
        np.testing.assert_allclose(vectorized_point, scalar_point, atol=1e-12)


def test_center_and_off_center_pixels_have_expected_world_locations() -> None:
    intrinsics = CameraIntrinsics(7, 7, 3.0, 3.0, 3.0, 3.0)
    extrinsics = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    state = UAVState("uav-1", [2.0, 4.0, 3.0], np.eye(3))
    projected = project_semantic_relevance(
        np.zeros((7, 7)),
        intrinsics,
        extrinsics,
        state,
        ground_plane_z_m=0.0,
    )

    expected = {
        (3.0, 3.0): [2.0, 4.0, 0.0],
        (4.0, 3.0): [3.0, 4.0, 0.0],
        (3.0, 4.0): [2.0, 3.0, 0.0],
    }
    for pixel, point in expected.items():
        matches = np.all(projected.pixel_uv == pixel, axis=1)
        np.testing.assert_allclose(projected.world_points_m[matches][0], point)


def test_sampling_stride_is_explicit_and_deterministic() -> None:
    intrinsics = CameraIntrinsics(7, 5, 3.0, 3.0, 3.0, 2.0)
    extrinsics = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    projected = project_semantic_relevance(
        np.arange(35, dtype=np.float64).reshape(5, 7),
        intrinsics,
        extrinsics,
        UAVState("uav-1", [0.0, 0.0, 3.0], np.eye(3)),
        ground_plane_z_m=0.0,
        sampling=PixelSampling(stride_u=3, stride_v=2),
    )

    np.testing.assert_array_equal(
        projected.pixel_uv,
        [
            [0, 0],
            [3, 0],
            [6, 0],
            [0, 2],
            [3, 2],
            [6, 2],
            [0, 4],
            [3, 4],
            [6, 4],
        ],
    )
    np.testing.assert_array_equal(
        projected.relevance_values,
        [0, 3, 6, 14, 17, 20, 28, 31, 34],
    )


def test_upward_rays_and_intersections_behind_camera_are_excluded() -> None:
    intrinsics = CameraIntrinsics(3, 3, 2.0, 2.0, 1.0, 1.0)
    upward = CameraExtrinsics(np.eye(3), [0.0, 0.0, 0.0])
    samples = project_semantic_relevance(
        np.ones((3, 3)),
        intrinsics,
        upward,
        UAVState("uav-1", [0.0, 0.0, 2.0], np.eye(3)),
        ground_plane_z_m=0.0,
    )
    assert samples.sample_count == 0
    assert samples.world_points_m.shape == (0, 3)

    nadir = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    samples_below_plane = project_semantic_relevance(
        np.ones((3, 3)),
        intrinsics,
        nadir,
        UAVState("uav-1", [0.0, 0.0, -2.0], np.eye(3)),
        ground_plane_z_m=0.0,
    )
    assert samples_below_plane.sample_count == 0


def test_projection_rejects_wrong_shape_and_nonfinite_relevance() -> None:
    intrinsics = CameraIntrinsics(3, 3, 2.0, 2.0, 1.0, 1.0)
    extrinsics = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    state = UAVState("uav-1", [0.0, 0.0, 2.0], np.eye(3))
    with pytest.raises(ValueError, match="shape"):
        project_semantic_relevance(
            np.ones((2, 3)), intrinsics, extrinsics, state, 0.0
        )
    invalid = np.ones((3, 3))
    invalid[0, 0] = np.nan
    with pytest.raises(ValueError, match="finite"):
        project_semantic_relevance(invalid, intrinsics, extrinsics, state, 0.0)


def test_world_grid_indexing_centers_and_boundaries() -> None:
    grid = WorldGridSpec(-2.0, 2.0, 10.0, 13.0, 1.0, 0.0)
    assert grid.shape == (3, 4)
    assert grid.world_to_cell(-2.0, 10.0) == (0, 0)
    assert grid.world_to_cell(-0.01, 11.01) == (1, 1)
    assert grid.world_to_cell(1.999, 12.999) == (2, 3)
    assert grid.world_to_cell(2.0, 12.0) is None
    assert grid.world_to_cell(0.0, 13.0) is None
    assert grid.world_to_cell(-2.001, 11.0) is None
    assert grid.cell_center(0, 0) == (-1.5, 10.5)
    assert grid.cell_center(2, 3) == (1.5, 12.5)

    center_x, center_y = grid.cell_centers
    assert center_x.shape == grid.shape
    assert center_y.shape == grid.shape
    np.testing.assert_allclose(center_x[2, 3], 1.5)
    np.testing.assert_allclose(center_y[2, 3], 12.5)


@pytest.mark.parametrize(
    "arguments",
    [
        ((0.0, 0.0, 0.0, 1.0, 1.0, 0.0)),
        ((0.0, 1.0, 2.0, 1.0, 1.0, 0.0)),
        ((0.0, 1.0, 0.0, 1.0, 0.0, 0.0)),
        ((0.0, 1.1, 0.0, 1.0, 0.5, 0.0)),
    ],
)
def test_world_grid_rejects_invalid_geometry(
    arguments: tuple[float, ...],
) -> None:
    with pytest.raises(ValueError):
        WorldGridSpec(*arguments)


def test_out_of_map_points_are_ignored_not_clipped() -> None:
    samples = ProjectedWorldSamples(
        pixel_uv=[[0, 0], [1, 0], [2, 0]],
        world_points_m=[[0.2, 0.2, 0.0], [-0.01, 0.2, 0.0], [2.0, 0.2, 0.0]],
        relevance_values=[0.2, 0.8, 1.0],
    )
    grid = WorldGridSpec(0.0, 2.0, 0.0, 1.0, 1.0, 0.0)
    observation = aggregate_projected_samples(
        samples,
        grid,
        uav_id="uav-1",
        semantic_query="target region",
    )

    assert observation.observed_cell_count == 1
    np.testing.assert_array_equal(observation.cell_columns, [0])
    np.testing.assert_allclose(observation.relevance_values, [0.2])


def test_project_relevance_to_grid_preserves_source_metadata() -> None:
    intrinsics = CameraIntrinsics(3, 3, 2.0, 2.0, 1.0, 1.0)
    extrinsics = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    state = UAVState("vehicle-a", [0.0, 0.0, 2.0], np.eye(3), timestamp_s=4.5)
    grid = WorldGridSpec(-2.0, 2.0, -2.0, 2.0, 1.0, 0.0)
    observation = project_relevance_to_grid(
        np.ones((3, 3)),
        "inspection area",
        intrinsics,
        extrinsics,
        state,
        grid,
    )

    assert observation.uav_id == "vehicle-a"
    assert observation.semantic_query == "inspection area"
    assert observation.timestamp_s == pytest.approx(4.5)
    assert observation.projected_sample_count == 9
