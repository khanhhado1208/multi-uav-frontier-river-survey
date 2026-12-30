"""Metric world-grid contracts and persistent semantic-map fusion."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]
IntArray = NDArray[np.int64]
CountArray = NDArray[np.uint64]
BoolArray = NDArray[np.bool_]


def _finite_float(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be finite.")
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be finite.") from error
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite.")
    return number


def _nonempty_string(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise ValueError(
            f"{name} must be a nonempty string without edge whitespace."
        )
    return value


def _readonly_array(
    value: Any,
    dtype: np.dtype[Any] | type[np.generic],
    name: str,
) -> NDArray[Any]:
    raw = np.asarray(value)
    if dtype is np.int64 and raw.size and raw.dtype.kind not in "iu":
        raise ValueError(f"{name} must contain only integers.")
    if dtype is np.int64 and raw.dtype.kind == "b":
        raise ValueError(f"{name} must contain only integers.")
    try:
        array = np.array(value, dtype=dtype, copy=True)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a one-dimensional numeric array.") from error
    if array.ndim != 1:
        raise ValueError(f"{name} must be one-dimensional.")
    array.flags.writeable = False
    return array


@dataclass(frozen=True)
class WorldGridSpec:
    """Regular metric grid over half-open world bounds.

    Cells cover ``[x_min_m, x_max_m) x [y_min_m, y_max_m)``. Array indexing
    is ``[row, column]``: columns increase with world ``x`` and rows increase
    with world ``y``. Cell ``(0, 0)`` therefore has the lowest ``x`` and
    lowest ``y`` bounds. The configured resolution must divide each extent.
    """

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    resolution_m: float
    ground_plane_z_m: float

    def __post_init__(self) -> None:
        for name in (
            "x_min_m",
            "x_max_m",
            "y_min_m",
            "y_max_m",
            "resolution_m",
            "ground_plane_z_m",
        ):
            object.__setattr__(self, name, _finite_float(getattr(self, name), name))
        if self.x_max_m <= self.x_min_m:
            raise ValueError("x_max_m must exceed x_min_m.")
        if self.y_max_m <= self.y_min_m:
            raise ValueError("y_max_m must exceed y_min_m.")
        if self.resolution_m <= 0.0:
            raise ValueError("resolution_m must be positive.")
        self._validated_cell_count(self.x_max_m - self.x_min_m, "x")
        self._validated_cell_count(self.y_max_m - self.y_min_m, "y")

    def _validated_cell_count(self, extent: float, axis: str) -> int:
        quotient = extent / self.resolution_m
        rounded = round(quotient)
        if rounded <= 0 or not math.isclose(
            quotient,
            rounded,
            rel_tol=1e-12,
            abs_tol=1e-12,
        ):
            raise ValueError(
                f"{axis}-extent must be an integer multiple of resolution_m."
            )
        return int(rounded)

    @property
    def rows(self) -> int:
        return self._validated_cell_count(self.y_max_m - self.y_min_m, "y")

    @property
    def columns(self) -> int:
        return self._validated_cell_count(self.x_max_m - self.x_min_m, "x")

    @property
    def shape(self) -> tuple[int, int]:
        return (self.rows, self.columns)

    def world_to_cell(self, x_m: float, y_m: float) -> tuple[int, int] | None:
        """Return ``(row, column)`` or ``None`` outside the half-open bounds."""

        x = _finite_float(x_m, "x_m")
        y = _finite_float(y_m, "y_m")
        if not (
            self.x_min_m <= x < self.x_max_m
            and self.y_min_m <= y < self.y_max_m
        ):
            return None
        column = int(math.floor((x - self.x_min_m) / self.resolution_m))
        row = int(math.floor((y - self.y_min_m) / self.resolution_m))
        return row, column

    def cell_center(self, row: int, column: int) -> tuple[float, float]:
        """Return the world ``(x, y)`` center of one array cell."""

        if isinstance(row, bool) or not isinstance(row, (int, np.integer)):
            raise IndexError("row must be an integer.")
        if isinstance(column, bool) or not isinstance(column, (int, np.integer)):
            raise IndexError("column must be an integer.")
        if not 0 <= row < self.rows:
            raise IndexError(f"row {row} is outside [0, {self.rows}).")
        if not 0 <= column < self.columns:
            raise IndexError(
                f"column {column} is outside [0, {self.columns})."
            )
        return (
            self.x_min_m + (int(column) + 0.5) * self.resolution_m,
            self.y_min_m + (int(row) + 0.5) * self.resolution_m,
        )

    @property
    def cell_centers(self) -> tuple[FloatArray, FloatArray]:
        """Return defensive ``(x, y)`` center arrays with ``self.shape``."""

        x = self.x_min_m + (
            np.arange(self.columns, dtype=np.float64) + 0.5
        ) * self.resolution_m
        y = self.y_min_m + (
            np.arange(self.rows, dtype=np.float64) + 0.5
        ) * self.resolution_m
        return np.meshgrid(x, y)


@dataclass(frozen=True)
class ProjectedSemanticObservation:
    """Sparse, query-scoped contribution from one UAV frame.

    Each ``(cell_rows[k], cell_columns[k])`` pair is unique, so a frame can
    contribute at most one value to a world cell. Values are per-cell means of
    all valid sampled pixels from that frame.
    """

    uav_id: str
    semantic_query: str
    cell_rows: IntArray
    cell_columns: IntArray
    relevance_values: FloatArray
    timestamp_s: float | None = None
    projected_sample_count: int | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "uav_id", _nonempty_string(self.uav_id, "uav_id"))
        object.__setattr__(
            self,
            "semantic_query",
            _nonempty_string(self.semantic_query, "semantic_query"),
        )
        rows = _readonly_array(self.cell_rows, np.int64, "cell_rows")
        columns = _readonly_array(self.cell_columns, np.int64, "cell_columns")
        values = _readonly_array(
            self.relevance_values,
            np.float64,
            "relevance_values",
        )
        if not (len(rows) == len(columns) == len(values)):
            raise ValueError(
                "Cell indices and relevance_values must have equal length."
            )
        if np.any(rows < 0) or np.any(columns < 0):
            raise ValueError("Cell indices must be nonnegative.")
        if not np.all(np.isfinite(values)):
            raise ValueError("relevance_values must contain only finite values.")
        if len(set(zip(rows.tolist(), columns.tolist()))) != len(rows):
            raise ValueError("A frame may contribute at most one value per cell.")
        timestamp = self.timestamp_s
        if timestamp is not None:
            timestamp = _finite_float(timestamp, "timestamp_s")
            if timestamp < 0.0:
                raise ValueError("timestamp_s must be nonnegative.")
        sample_count = self.projected_sample_count
        if sample_count is not None:
            if (
                isinstance(sample_count, bool)
                or not isinstance(sample_count, (int, np.integer))
                or sample_count < len(values)
            ):
                raise ValueError(
                    "projected_sample_count must be an integer no smaller than "
                    "the observed-cell count."
                )
            sample_count = int(sample_count)
        object.__setattr__(self, "cell_rows", rows)
        object.__setattr__(self, "cell_columns", columns)
        object.__setattr__(self, "relevance_values", values)
        object.__setattr__(self, "timestamp_s", timestamp)
        object.__setattr__(self, "projected_sample_count", sample_count)

    @property
    def observed_cell_count(self) -> int:
        return len(self.relevance_values)


@dataclass(frozen=True)
class MapUpdateRecord:
    """Lightweight provenance for one accepted frame-level map update."""

    uav_id: str
    timestamp_s: float | None
    observed_cell_count: int


class SharedSemanticMap2D:
    """Persistent query-scoped map using equal-weight frame means."""

    def __init__(self, grid: WorldGridSpec, semantic_query: str) -> None:
        if not isinstance(grid, WorldGridSpec):
            raise ValueError("grid must be a WorldGridSpec instance.")
        self._grid = grid
        self._semantic_query = _nonempty_string(semantic_query, "semantic_query")
        self._relevance_sum = np.zeros(grid.shape, dtype=np.float64)
        self._observation_count = np.zeros(grid.shape, dtype=np.uint64)
        self._update_log: list[MapUpdateRecord] = []

    @classmethod
    def from_accumulated_state(
        cls,
        grid: WorldGridSpec,
        semantic_query: str,
        relevance_sum: Any,
        observation_count: Any,
        update_log: tuple[MapUpdateRecord, ...] | list[MapUpdateRecord],
    ) -> SharedSemanticMap2D:
        """Restore an exact accumulated map state after strict validation.

        This intentionally accepts the accumulated sum and count rather than
        a derived mean.  It is the supported boundary for durable checkpoint
        loading; callers cannot silently lose floating-point accumulation
        history by reconstructing ``sum = mean * count``.
        """

        restored = cls(grid, semantic_query)
        sums = np.asarray(relevance_sum)
        counts = np.asarray(observation_count)
        if sums.dtype != np.dtype(np.float64):
            raise ValueError("relevance_sum must have dtype float64.")
        if counts.dtype != np.dtype(np.uint64):
            raise ValueError("observation_count must have dtype uint64.")
        if sums.shape != grid.shape or counts.shape != grid.shape:
            raise ValueError("Accumulated map arrays must match the grid shape.")
        if not np.all(np.isfinite(sums)):
            raise ValueError("relevance_sum must contain only finite values.")
        if np.any((counts == 0) & (sums != 0.0)):
            raise ValueError("Unobserved cells must have zero accumulated sum.")
        if not isinstance(update_log, (tuple, list)):
            raise ValueError("update_log must be a sequence of MapUpdateRecord.")
        records: list[MapUpdateRecord] = []
        for record in update_log:
            if not isinstance(record, MapUpdateRecord):
                raise ValueError("update_log must contain MapUpdateRecord values.")
            uav_id = _nonempty_string(record.uav_id, "update_log uav_id")
            timestamp = record.timestamp_s
            if timestamp is not None:
                timestamp = _finite_float(timestamp, "update_log timestamp_s")
                if timestamp < 0.0:
                    raise ValueError("update_log timestamp_s must be nonnegative.")
            observed = record.observed_cell_count
            if (
                isinstance(observed, bool)
                or not isinstance(observed, (int, np.integer))
                or observed < 0
                or observed > grid.rows * grid.columns
            ):
                raise ValueError(
                    "update_log observed_cell_count must fit the map grid."
                )
            records.append(MapUpdateRecord(uav_id, timestamp, int(observed)))
        restored._relevance_sum = np.array(sums, dtype=np.float64, copy=True)
        restored._observation_count = np.array(
            counts,
            dtype=np.uint64,
            copy=True,
        )
        restored._update_log = records
        return restored

    @property
    def grid(self) -> WorldGridSpec:
        return self._grid

    @property
    def semantic_query(self) -> str:
        return self._semantic_query

    @property
    def relevance_sum(self) -> FloatArray:
        return self._relevance_sum.copy()

    @property
    def observation_count(self) -> CountArray:
        return self._observation_count.copy()

    @property
    def observed_mask(self) -> BoolArray:
        return self._observation_count > 0

    @property
    def mean_relevance(self) -> FloatArray:
        result = np.zeros(self.grid.shape, dtype=np.float64)
        np.divide(
            self._relevance_sum,
            self._observation_count,
            out=result,
            where=self._observation_count > 0,
        )
        return result

    @property
    def update_log(self) -> tuple[MapUpdateRecord, ...]:
        return tuple(self._update_log)

    def update(self, observation: ProjectedSemanticObservation) -> None:
        """Fuse one frame, assigning equal weight to each frame-cell mean."""

        if not isinstance(observation, ProjectedSemanticObservation):
            raise ValueError("observation must be a ProjectedSemanticObservation.")
        if observation.semantic_query != self.semantic_query:
            raise ValueError("Observation semantic_query does not match the map.")
        if np.any(observation.cell_rows >= self.grid.rows) or np.any(
            observation.cell_columns >= self.grid.columns
        ):
            raise ValueError("Observation contains a cell outside the map grid.")

        indices = (observation.cell_rows, observation.cell_columns)
        self._relevance_sum[indices] += observation.relevance_values
        self._observation_count[indices] += 1
        self._update_log.append(
            MapUpdateRecord(
                uav_id=observation.uav_id,
                timestamp_s=observation.timestamp_s,
                observed_cell_count=observation.observed_cell_count,
            )
        )
