import numpy as np
import pytest

from semantic_uav_coverage.geometry import NADIR_ROTATION_BODY_FROM_CAMERA
from semantic_uav_coverage.mapping import (
    ProjectedSemanticObservation,
    SharedSemanticMap2D,
    WorldGridSpec,
)
from semantic_uav_coverage.observations import (
    CameraExtrinsics,
    CameraIntrinsics,
    UAVState,
)
from semantic_uav_coverage.projection import (
    ProjectedWorldSamples,
    aggregate_projected_samples,
    project_relevance_to_grid,
)


def grid() -> WorldGridSpec:
    return WorldGridSpec(0.0, 3.0, 0.0, 2.0, 1.0, 0.0)


def observation(
    value: float,
    *,
    row: int = 0,
    column: int = 0,
    uav_id: str = "uav-1",
    query: str = "target region",
    timestamp: float | None = 1.0,
) -> ProjectedSemanticObservation:
    return ProjectedSemanticObservation(
        uav_id=uav_id,
        semantic_query=query,
        cell_rows=[row],
        cell_columns=[column],
        relevance_values=[value],
        timestamp_s=timestamp,
        projected_sample_count=1,
    )


def test_one_frame_averages_pixels_per_cell_before_fusion() -> None:
    samples = ProjectedWorldSamples(
        pixel_uv=[[0, 0], [1, 0], [2, 0]],
        world_points_m=[[0.1, 0.2, 0.0], [0.8, 0.4, 0.0], [1.2, 0.2, 0.0]],
        relevance_values=[0.2, 0.6, 0.9],
    )
    projected = aggregate_projected_samples(
        samples,
        grid(),
        uav_id="uav-1",
        semantic_query="target region",
    )
    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(projected)

    np.testing.assert_array_equal(projected.cell_columns, [0, 1])
    np.testing.assert_allclose(projected.relevance_values, [0.4, 0.9])
    assert shared_map.observation_count[0, 0] == 1
    assert shared_map.mean_relevance[0, 0] == pytest.approx(0.4)


def test_repeated_frames_use_equal_weight_accumulated_mean() -> None:
    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(observation(0.2, timestamp=1.0))
    shared_map.update(observation(0.8, timestamp=2.0))

    assert shared_map.relevance_sum[0, 0] == pytest.approx(1.0)
    assert shared_map.observation_count[0, 0] == 2
    assert shared_map.mean_relevance[0, 0] == pytest.approx(0.5)


def test_different_uavs_fuse_in_same_physical_cell() -> None:
    intrinsics = CameraIntrinsics(1, 1, 1.0, 1.0, 0.0, 0.0)
    extrinsics = CameraExtrinsics(
        NADIR_ROTATION_BODY_FROM_CAMERA,
        [0.0, 0.0, 0.0],
    )
    first = project_relevance_to_grid(
        [[0.25]],
        "target region",
        intrinsics,
        extrinsics,
        UAVState("uav-1", [0.2, 0.2, 2.0], np.eye(3)),
        grid(),
    )
    second = project_relevance_to_grid(
        [[0.75]],
        "target region",
        intrinsics,
        extrinsics,
        UAVState("uav-2", [0.8, 0.8, 3.0], np.eye(3)),
        grid(),
    )
    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(first)
    shared_map.update(second)

    assert shared_map.observation_count[0, 0] == 2
    assert shared_map.mean_relevance[0, 0] == pytest.approx(0.5)
    assert [record.uav_id for record in shared_map.update_log] == [
        "uav-1",
        "uav-2",
    ]


def test_nonoverlapping_uavs_populate_distinct_cells() -> None:
    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(observation(0.3, column=0, uav_id="uav-1"))
    shared_map.update(observation(0.7, row=1, column=2, uav_id="uav-2"))

    np.testing.assert_array_equal(
        shared_map.observed_mask,
        [[True, False, False], [False, False, True]],
    )
    assert shared_map.mean_relevance[0, 0] == pytest.approx(0.3)
    assert shared_map.mean_relevance[1, 2] == pytest.approx(0.7)


def test_updates_are_order_independent() -> None:
    updates = [
        observation(0.15, uav_id="uav-1"),
        observation(0.55, uav_id="uav-2"),
        observation(0.8, uav_id="uav-1", timestamp=2.0),
    ]
    forward = SharedSemanticMap2D(grid(), "target region")
    reverse = SharedSemanticMap2D(grid(), "target region")
    for item in updates:
        forward.update(item)
    for item in reversed(updates):
        reverse.update(item)

    np.testing.assert_allclose(forward.relevance_sum, reverse.relevance_sum)
    np.testing.assert_array_equal(
        forward.observation_count,
        reverse.observation_count,
    )
    np.testing.assert_allclose(forward.mean_relevance, reverse.mean_relevance)


def test_mixed_semantic_queries_are_rejected_without_mutation() -> None:
    shared_map = SharedSemanticMap2D(grid(), "target region")
    with pytest.raises(ValueError, match="semantic_query"):
        shared_map.update(observation(0.5, query="inspection area"))

    assert not np.any(shared_map.observed_mask)
    assert shared_map.update_log == ()


def test_observed_zero_is_distinct_from_unobserved() -> None:
    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(observation(0.0, row=0, column=0))

    assert shared_map.mean_relevance[0, 0] == 0.0
    assert shared_map.mean_relevance[0, 1] == 0.0
    assert shared_map.observed_mask[0, 0]
    assert not shared_map.observed_mask[0, 1]
    assert shared_map.observation_count[0, 0] == 1
    assert shared_map.observation_count[0, 1] == 0


def test_observation_and_map_views_are_defensive() -> None:
    rows = np.array([0])
    values = np.array([0.4])
    projected = ProjectedSemanticObservation(
        uav_id="uav-1",
        semantic_query="target region",
        cell_rows=rows,
        cell_columns=[0],
        relevance_values=values,
    )
    rows[0] = 1
    values[0] = 9.0
    assert projected.cell_rows[0] == 0
    assert projected.relevance_values[0] == pytest.approx(0.4)
    assert projected.cell_rows.flags.writeable is False

    shared_map = SharedSemanticMap2D(grid(), "target region")
    shared_map.update(projected)
    sums = shared_map.relevance_sum
    counts = shared_map.observation_count
    means = shared_map.mean_relevance
    sums[0, 0] = 99.0
    counts[0, 0] = 99
    means[0, 0] = 99.0
    assert shared_map.relevance_sum[0, 0] == pytest.approx(0.4)
    assert shared_map.observation_count[0, 0] == 1
    assert shared_map.mean_relevance[0, 0] == pytest.approx(0.4)


def test_projected_observation_rejects_duplicate_or_invalid_cells() -> None:
    with pytest.raises(ValueError, match="at most one"):
        ProjectedSemanticObservation(
            "uav-1",
            "target region",
            [0, 0],
            [1, 1],
            [0.2, 0.4],
        )
    with pytest.raises(ValueError, match="integers"):
        ProjectedSemanticObservation(
            "uav-1",
            "target region",
            [0.5],
            [1],
            [0.2],
        )


def test_map_rejects_out_of_range_sparse_indices() -> None:
    shared_map = SharedSemanticMap2D(grid(), "target region")
    with pytest.raises(ValueError, match="outside"):
        shared_map.update(observation(0.5, column=3))
    assert not np.any(shared_map.observed_mask)
