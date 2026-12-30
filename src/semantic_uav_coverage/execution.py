"""Simulator-independent world-position target execution contracts."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, Protocol

import numpy as np
from numpy.typing import NDArray

KINEMATIC_EXECUTION_MODE = "bounded_pose_interpolation_v1"


class ExecutionContractError(ValueError):
    """Raised when a target or execution result violates the public contract."""


def _identifier(value: Any, name: str = "uav_id") -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise ExecutionContractError(f"{name} must be a nonempty trimmed string.")
    return value


def _world_vector(value: Any, name: str) -> NDArray[np.float64]:
    try:
        vector = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ExecutionContractError(f"{name} must be a finite xyz vector.") from error
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ExecutionContractError(f"{name} must be a finite xyz vector.")
    result = vector.copy()
    result.setflags(write=False)
    return result


@dataclass(frozen=True)
class WorldPositionTarget:
    """A stable UAV identity and an uninterpreted world-frame xyz target."""

    uav_id: str
    target_world_m: NDArray[np.float64]

    def __post_init__(self) -> None:
        object.__setattr__(self, "uav_id", _identifier(self.uav_id))
        object.__setattr__(
            self,
            "target_world_m",
            _world_vector(self.target_world_m, "target_world_m"),
        )


@dataclass(frozen=True)
class UAVExecutionResult:
    """Final outcome for one stable UAV identity."""

    uav_id: str
    requested_target_world_m: NDArray[np.float64]
    initial_position_world_m: NDArray[np.float64]
    final_position_world_m: NDArray[np.float64]
    final_error_m: float
    success: bool

    def __post_init__(self) -> None:
        object.__setattr__(self, "uav_id", _identifier(self.uav_id))
        for name in (
            "requested_target_world_m",
            "initial_position_world_m",
            "final_position_world_m",
        ):
            object.__setattr__(self, name, _world_vector(getattr(self, name), name))
        if isinstance(self.final_error_m, bool) or not math.isfinite(
            float(self.final_error_m)
        ):
            raise ExecutionContractError(
                "final_error_m must be finite and nonnegative."
            )
        error = float(self.final_error_m)
        if error < 0.0:
            raise ExecutionContractError(
                "final_error_m must be finite and nonnegative."
            )
        if not isinstance(self.success, bool):
            raise ExecutionContractError("success must be boolean.")
        measured = float(
            np.linalg.norm(self.final_position_world_m - self.requested_target_world_m)
        )
        if not math.isclose(error, measured, rel_tol=1e-9, abs_tol=1e-9):
            raise ExecutionContractError(
                "final_error_m is inconsistent with final and requested positions."
            )
        object.__setattr__(self, "final_error_m", error)


@dataclass(frozen=True)
class FleetExecutionResult:
    """Ordered result for one complete fleet command."""

    command_sequence: int
    execution_mode: str
    interpolation_stages: int
    results: tuple[UAVExecutionResult, ...]
    minimum_pairwise_separation_m: float | None = None
    diagnostics: Mapping[str, float | int] = field(
        default_factory=lambda: MappingProxyType({})
    )

    def __post_init__(self) -> None:
        if (
            isinstance(self.command_sequence, bool)
            or not isinstance(self.command_sequence, int)
            or self.command_sequence < 0
        ):
            raise ExecutionContractError("command_sequence must be nonnegative.")
        if not isinstance(self.execution_mode, str) or not self.execution_mode:
            raise ExecutionContractError("execution_mode must be a nonempty string.")
        if (
            isinstance(self.interpolation_stages, bool)
            or not isinstance(self.interpolation_stages, int)
            or self.interpolation_stages < 1
        ):
            raise ExecutionContractError("interpolation_stages must be positive.")
        try:
            items = tuple(self.results)
        except TypeError as error:
            raise ExecutionContractError(
                "results must be a nonempty sequence."
            ) from error
        if not items or not all(isinstance(item, UAVExecutionResult) for item in items):
            raise ExecutionContractError(
                "results must contain UAVExecutionResult values."
            )
        identifiers = tuple(item.uav_id for item in items)
        if len(set(identifiers)) != len(identifiers):
            raise ExecutionContractError("results contain duplicate UAV IDs.")
        object.__setattr__(self, "results", items)
        separation = self.minimum_pairwise_separation_m
        if separation is not None:
            if isinstance(separation, bool) or not math.isfinite(float(separation)):
                raise ExecutionContractError(
                    "minimum_pairwise_separation_m must be finite and nonnegative."
                )
            separation = float(separation)
            if separation < 0.0:
                raise ExecutionContractError(
                    "minimum_pairwise_separation_m must be finite and nonnegative."
                )
            object.__setattr__(self, "minimum_pairwise_separation_m", separation)
        if not isinstance(self.diagnostics, Mapping):
            raise ExecutionContractError("diagnostics must be a mapping.")
        checked: dict[str, float | int] = {}
        for name, value in self.diagnostics.items():
            if (
                not isinstance(name, str)
                or isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                or float(value) < 0.0
            ):
                raise ExecutionContractError(
                    "diagnostics must contain finite nonnegative numeric values."
                )
            checked[name] = value
        object.__setattr__(self, "diagnostics", MappingProxyType(checked))

    @property
    def success(self) -> bool:
        return all(item.success for item in self.results)


class FleetTargetExecutor(Protocol):
    """Platform boundary for one validated stable-ID fleet target command."""

    @property
    def configured_uav_ids(self) -> tuple[str, ...]:
        """Return the authoritative configured fleet order."""

    def execute_targets(
        self,
        targets_by_uav: Mapping[str, Any] | Sequence[WorldPositionTarget],
        *,
        maximum_translation_increment_m: float,
        execution_altitude_m: float,
        safe_workspace_min_world_m: Sequence[float],
        safe_workspace_max_world_m: Sequence[float],
        final_position_tolerance_m: float = 1e-4,
    ) -> FleetExecutionResult:
        """Execute one complete target batch and report platform outcomes."""


@dataclass(frozen=True)
class FleetInterpolationPlan:
    """Stage-wise positions shared by every UAV in a fleet command."""

    uav_ids: tuple[str, ...]
    stage_positions_world_m: tuple[tuple[NDArray[np.float64], ...], ...]
    maximum_target_distance_m: float

    @property
    def stage_count(self) -> int:
        return len(self.stage_positions_world_m)


def normalize_world_position_targets(
    targets_by_uav: Mapping[str, Any] | Sequence[WorldPositionTarget],
    configured_uav_ids: Sequence[str],
    *,
    require_full_fleet: bool = True,
) -> tuple[WorldPositionTarget, ...]:
    """Validate and order targets by configured stable-ID fleet order."""

    configured = tuple(
        _identifier(value, "configured UAV ID") for value in configured_uav_ids
    )
    if not configured or len(set(configured)) != len(configured):
        raise ExecutionContractError("configured_uav_ids must be unique and nonempty.")
    if isinstance(targets_by_uav, Mapping):
        items = tuple(
            WorldPositionTarget(identifier, target)
            for identifier, target in targets_by_uav.items()
        )
    elif isinstance(targets_by_uav, (str, bytes)):
        raise ExecutionContractError(
            "targets_by_uav must be a mapping or target sequence."
        )
    else:
        try:
            items = tuple(targets_by_uav)
        except TypeError as error:
            raise ExecutionContractError(
                "targets_by_uav must be a mapping or target sequence."
            ) from error
        if not all(isinstance(item, WorldPositionTarget) for item in items):
            raise ExecutionContractError(
                "target sequences must contain WorldPositionTarget values."
            )
    by_id: dict[str, WorldPositionTarget] = {}
    for item in items:
        if item.uav_id in by_id:
            raise ExecutionContractError(f"Duplicate target for UAV {item.uav_id!r}.")
        by_id[item.uav_id] = item
    unknown = tuple(identifier for identifier in by_id if identifier not in configured)
    if unknown:
        raise ExecutionContractError(f"Unknown target UAV IDs: {unknown}.")
    missing = tuple(identifier for identifier in configured if identifier not in by_id)
    if require_full_fleet and missing:
        raise ExecutionContractError(f"Missing full-fleet target UAV IDs: {missing}.")
    return tuple(by_id[identifier] for identifier in configured if identifier in by_id)


def plan_fleet_interpolation(
    initial_positions_by_uav: Mapping[str, Any],
    targets_by_uav: Mapping[str, Any] | Sequence[WorldPositionTarget],
    configured_uav_ids: Sequence[str],
    *,
    maximum_translation_increment_m: float,
) -> FleetInterpolationPlan:
    """Return proportional, stage-wise fleet interpolation ending exactly at targets."""

    if isinstance(maximum_translation_increment_m, bool) or not math.isfinite(
        float(maximum_translation_increment_m)
    ):
        raise ExecutionContractError(
            "maximum_translation_increment_m must be finite and positive."
        )
    increment = float(maximum_translation_increment_m)
    if increment <= 0.0:
        raise ExecutionContractError(
            "maximum_translation_increment_m must be finite and positive."
        )
    targets = normalize_world_position_targets(targets_by_uav, configured_uav_ids)
    identifiers = tuple(item.uav_id for item in targets)
    if not isinstance(initial_positions_by_uav, Mapping):
        raise ExecutionContractError("initial_positions_by_uav must be a mapping.")
    if set(initial_positions_by_uav) != set(identifiers):
        raise ExecutionContractError(
            "Initial positions must exactly match the full target fleet."
        )
    initials = tuple(
        _world_vector(initial_positions_by_uav[identifier], "initial_position_world_m")
        for identifier in identifiers
    )
    distances = tuple(
        float(np.linalg.norm(target.target_world_m - initial))
        for target, initial in zip(targets, initials)
    )
    maximum_distance = max(distances)
    stage_count = max(1, int(math.ceil(maximum_distance / increment)))
    stages: list[tuple[NDArray[np.float64], ...]] = []
    for stage_index in range(1, stage_count + 1):
        fraction = float(stage_index) / float(stage_count)
        positions: list[NDArray[np.float64]] = []
        for target, initial in zip(targets, initials):
            if stage_index == stage_count:
                position = target.target_world_m.copy()
            else:
                position = initial + fraction * (target.target_world_m - initial)
            position.setflags(write=False)
            positions.append(position)
        stages.append(tuple(positions))
    return FleetInterpolationPlan(
        uav_ids=identifiers,
        stage_positions_world_m=tuple(stages),
        maximum_target_distance_m=maximum_distance,
    )
