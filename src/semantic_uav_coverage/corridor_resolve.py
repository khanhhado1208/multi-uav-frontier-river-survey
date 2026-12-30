"""Generic online re-solve for the MAP-GEOM/MAP-SEM global decision layer
(SUCCESSOR_ARCHITECTURE_DECISION.md section 4.4, "ADAPT" verdict): given a
live mid-mission state -- remaining per-bin demand, each active UAV's
current position and resource already consumed -- recompute a
resource-feasible reassignment of the OUTSTANDING workload, never a restart
from the original initial condition.

This module carries NO residual-demand rule (no `g`): it re-solves whatever
remaining per-bin lane count it is given. Freeze v2 section 5.2 explicitly
reserves the definition of `g` for a separate, later preregistration; this
module is the "generic online re-solve" required (per the reverse-science
execution instructions) to exist and be tested BEFORE any semantic rule is
chosen.

Invariants (checked, not merely assumed):
  - completed survey work is removed from remaining demand by the CALLER
    (this module never inspects history to infer it -- see
    remaining_n_per_bin's docstring);
  - resource already consumed is carried forward and never reset or
    discounted (UAVProgress.consumed_distance_m / consumed_captures);
  - already-completed work is never re-admitted or re-counted (a bin with
    remaining_n_per_bin == 0 contributes zero new survey/captures);
  - a route never raids the protected reserve to manufacture feasibility
    (the SAME contract.reserve_m accounting as corridor_allocation is
    reused unchanged);
  - every output route ends at an admitted recovery station (no teleport,
    no unresolved dangling UAV);
  - infeasibility is reported explicitly, never silently forced to pass.

Scope limitation (disclosed, matching the same convention already used by
corridor_allocation.plan_family_c's own docstring): the partition step below
chooses contiguous bin ranges using a station-only reference cost (ignoring
which specific UAV will fly which range), then optimally ASSIGNS active UAVs
to those fixed ranges by each UAV's own current position and remaining
budget. This two-stage design is exact within each stage but not a fully
joint global optimum over partition-and-assignment together; it is a
correct, deterministic, resource-feasible re-solve, not a claim of minimal
possible makespan.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from .corridor_allocation import ResourceContract
from .corridor_prior import CorridorPrior
from .corridor_workload import (
    CoverageGeometry,
    captures_for_run_m,
    survey_path_length_m,
)


class ResolveError(ValueError):
    """Raised for a malformed re-solve request (never for a merely
    infeasible one -- infeasibility is reported in ResolveResult, not
    raised)."""


@dataclass(frozen=True)
class UAVProgress:
    """Live state of one active UAV at the moment of a replanning event.

    `current_s_m` is where this UAV now is, expressed as a chainage on the
    SAME corridor centerline (freeze section 4.4: transit is measured along
    the centerline, so a replanning event is assumed to occur at a
    centerline chainage -- e.g. the end of a completed lane run or at a
    station -- not at an arbitrary off-centerline lateral offset).
    `consumed_distance_m` / `consumed_captures` are resource ALREADY spent
    by this UAV before this replanning event; they are carried forward
    unchanged, never reset and never discounted.
    """

    uav_index: int
    current_s_m: float
    consumed_distance_m: float
    consumed_captures: int

    def __post_init__(self):
        if not math.isfinite(self.current_s_m) or self.current_s_m < 0:
            raise ResolveError("current_s_m must be finite and non-negative")
        if not math.isfinite(self.consumed_distance_m) or self.consumed_distance_m < 0:
            raise ResolveError("consumed_distance_m must be finite and non-negative")
        if self.consumed_captures < 0:
            raise ResolveError("consumed_captures must be non-negative")


@dataclass(frozen=True)
class ResolvedRoute:
    """One active UAV's re-solved remaining route: NEW distance/captures
    only (`new_*`), plus the CHARGED totals against its whole-mission
    budget (`total_charged_*` = what it already consumed + what this route
    adds) -- the two are kept distinct so a re-solve can never be mistaken
    for a fresh-mission RouteCost.
    """

    uav_index: int
    s_start_m: float
    s_end_m: float
    n_lanes: int
    launch_s_m: float
    recovery_s_m: float
    new_distance_m: float
    new_captures: int
    consumed_distance_m: float
    consumed_captures: int
    total_charged_distance_m: float
    total_charged_captures: int
    feasible: bool
    infeasibility_reasons: tuple[str, ...] = field(default_factory=tuple)


@dataclass(frozen=True)
class ResolveResult:
    routes: tuple[ResolvedRoute, ...]
    feasible: bool
    infeasibility_reasons: tuple[str, ...] = field(default_factory=tuple)

    @property
    def makespan_m(self) -> float:
        return max(
            (r.total_charged_distance_m for r in self.routes),
            default=0.0,
        )

    @property
    def fleet_new_captures(self) -> int:
        return sum(r.new_captures for r in self.routes)


def _nearest_station(stations: tuple[float, ...], s: float) -> float:
    return min(stations, key=lambda station: abs(station - s))


def _merged_positive_runs(
    edges: np.ndarray, n_per_bin: np.ndarray, i: int, j: int
) -> list[tuple[float, float, int]]:
    """Maximal constant-n sub-runs of bins [i, j] (inclusive) with n > 0,
    in bin order -- freeze section 4.3's own "constant-n runs r of an
    interval [a, b]" unit, restricted to runs that still need surveying.
    A bin with n == 0 (already fully covered, or never demanded) is never
    included in a run and therefore never resurveyed; it only ever
    contributes plain transit distance between the runs on either side of
    it (see _range_cost_for_uav).
    """
    runs = []
    run_start = i
    for b in range(i + 1, j + 1):
        if n_per_bin[b] != n_per_bin[run_start]:
            if n_per_bin[run_start] > 0:
                runs.append(
                    (
                        float(edges[run_start]),
                        float(edges[b]),
                        int(n_per_bin[run_start]),
                    )
                )
            run_start = b
    if n_per_bin[run_start] > 0:
        runs.append(
            (float(edges[run_start]), float(edges[j + 1]), int(n_per_bin[run_start]))
        )
    return runs


def _survey_cost_over_runs(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    runs: list[tuple[float, float, int]],
) -> tuple[float, int]:
    """Sum of per-run survey length plus the plain transit gaps BETWEEN
    consecutive positive runs (e.g. an already-covered stretch sitting
    between two still-outstanding ones) -- never re-flying the gap's own
    lanes, only crossing it.
    """
    survey = 0.0
    captures = 0
    prev_end = runs[0][0]
    for a, b, n in runs:
        survey += abs(a - prev_end)  # transit across any intervening gap
        survey += survey_path_length_m(prior, a, b, n, geometry)
        captures += captures_for_run_m(a, b, n, geometry)
        prev_end = b
    return survey, captures


def _range_cost_for_uav(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    edges: np.ndarray,
    n_per_bin: np.ndarray,
    i: int,
    j: int,
    progress: UAVProgress,
    stations: tuple[float, ...],
) -> ResolvedRoute:
    runs = _merged_positive_runs(edges, n_per_bin, i, j)
    if not runs:
        # Nothing left to survey anywhere in this assigned range: the UAV
        # transits directly from its current position to the nearest
        # recovery station. It never "flies through" bins with no
        # remaining demand, and is never charged for re-surveying them.
        recovery_s = _nearest_station(stations, progress.current_s_m)
        new_distance = abs(recovery_s - progress.current_s_m)
        new_captures = 0
        transit_out, transit_back = new_distance, 0.0
        s_start = s_end = progress.current_s_m
        n_lanes = 0
    else:
        s_start, s_end = runs[0][0], runs[-1][1]
        recovery_s = _nearest_station(stations, s_end)
        transit_out = abs(s_start - progress.current_s_m)
        survey_and_gaps, new_captures = _survey_cost_over_runs(prior, geometry, runs)
        transit_back = abs(recovery_s - s_end)
        new_distance = transit_out + survey_and_gaps + transit_back
        n_lanes = max(n for _, _, n in runs)
    total_charged_distance = progress.consumed_distance_m + new_distance
    total_charged_captures = progress.consumed_captures + new_captures
    reasons = []
    if (
        total_charged_distance + contract.reserve_m
        > contract.per_uav_travel_budget_m + 1e-6
    ):
        charged_with_reserve = total_charged_distance + contract.reserve_m
        reasons.append(
            f"charged travel+reserve {charged_with_reserve:.2f} m exceeds "
            f"per-UAV budget {contract.per_uav_travel_budget_m:.2f} m "
            f"(already consumed {progress.consumed_distance_m:.2f} m)"
        )
    if total_charged_captures > contract.per_uav_observation_budget:
        reasons.append(
            f"charged observations {total_charged_captures} exceed per-UAV budget "
            f"{contract.per_uav_observation_budget} (already consumed "
            f"{progress.consumed_captures})"
        )
    if total_charged_captures > contract.per_uav_inference_budget:
        reasons.append(
            f"charged inferences {total_charged_captures} exceed per-UAV budget "
            f"{contract.per_uav_inference_budget} (already consumed "
            f"{progress.consumed_captures})"
        )
    return ResolvedRoute(
        uav_index=progress.uav_index,
        s_start_m=s_start,
        s_end_m=s_end,
        n_lanes=max(n_lanes, 0),
        launch_s_m=progress.current_s_m,
        recovery_s_m=recovery_s,
        new_distance_m=new_distance,
        new_captures=new_captures,
        consumed_distance_m=progress.consumed_distance_m,
        consumed_captures=progress.consumed_captures,
        total_charged_distance_m=total_charged_distance,
        total_charged_captures=total_charged_captures,
        feasible=not reasons,
        infeasibility_reasons=tuple(reasons),
    )


def _reference_partition_cost_table(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    edges: np.ndarray,
    remaining_n_per_bin: np.ndarray,
    stations: tuple[float, ...],
) -> dict:
    """O(J^2) reference cost per contiguous bin range, using the nearest
    admitted station (not any specific UAV's position) as a stand-in
    launch/recovery pair -- used ONLY to choose partition boundaries; the
    real per-UAV cost is computed afterwards in _range_cost_for_uav.
    """
    table = {}
    J = len(remaining_n_per_bin)
    for i in range(J):
        for j in range(i, J):
            runs = _merged_positive_runs(edges, remaining_n_per_bin, i, j)
            if not runs:
                table[(i, j)] = 0.0
                continue
            s0, s1 = runs[0][0], runs[-1][1]
            launch = _nearest_station(stations, s0)
            recovery = _nearest_station(stations, s1)
            survey_and_gaps, _ = _survey_cost_over_runs(prior, geometry, runs)
            table[(i, j)] = abs(s0 - launch) + survey_and_gaps + abs(recovery - s1)
    return table


def _partition_into_k_ranges(
    edges: np.ndarray, cost_table: dict, k: int
) -> list[tuple[int, int]]:
    """Exact min-max contiguous partition of J bins into exactly k ranges
    (identical DP shape to corridor_allocation.plan_family_a), returning the
    (bin_index_i, bin_index_j) INCLUSIVE bounds of each range in bin order.
    """
    J = len(edges) - 1
    INF = math.inf
    dp = [[INF] * (J + 1) for _ in range(k + 1)]
    back = [[-1] * (J + 1) for _ in range(k + 1)]
    dp[0][0] = 0.0
    for kk in range(1, k + 1):
        for j in range(kk, J + 1):
            best, best_i = INF, -1
            for i in range(kk - 1, j):
                if dp[kk - 1][i] == INF:
                    continue
                candidate = max(dp[kk - 1][i], cost_table[(i, j - 1)])
                if candidate < best:
                    best, best_i = candidate, i
            dp[kk][j] = best
            back[kk][j] = best_i
    if dp[k][J] == INF:
        raise ResolveError(
            f"no contiguous partition of {J} bins into {k} ranges is possible "
            "(more active UAVs than remaining bins)"
        )
    boundaries = []
    j, kk = J, k
    while kk > 0:
        i = back[kk][j]
        boundaries.append((i, j - 1))
        j, kk = i, kk - 1
    boundaries.reverse()
    return boundaries


def resolve_remaining_workload(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    remaining_edges: np.ndarray,
    remaining_n_per_bin: np.ndarray,
    active_uavs: tuple[UAVProgress, ...],
    stations: tuple[float, ...],
) -> ResolveResult:
    """Re-solve the OUTSTANDING workload across the currently active fleet.

    `remaining_edges` (J+1,) / `remaining_n_per_bin` (J,) describe what is
    STILL needed, in the caller's own bin grid (matching
    corridor_workload.bin_lane_counts's shape convention): a bin already
    fully covered is represented by n=0 there, never by omitting it. This
    module performs NO inference of what is "already done" -- that
    accounting is the caller's responsibility (e.g. the residual-demand rule
    `g`, once one is preregistered), keeping this module genuinely rule-
    agnostic.

    `active_uavs` are the UAVs still available for (re)assignment; a UAV
    that has already recovered must simply be omitted here -- its consumed
    resource is history, not part of this re-solve.
    """
    edges = np.asarray(remaining_edges, dtype=float)
    n_per_bin = np.asarray(remaining_n_per_bin, dtype=int)
    if edges.ndim != 1 or len(edges) != len(n_per_bin) + 1:
        raise ResolveError(
            "remaining_edges must have one more entry than remaining_n_per_bin"
        )
    if np.any(n_per_bin < 0):
        raise ResolveError("remaining_n_per_bin must be non-negative")
    if not active_uavs:
        raise ResolveError("active_uavs must be non-empty")
    if len(stations) == 0:
        raise ResolveError("stations must be non-empty")
    indices = [p.uav_index for p in active_uavs]
    if len(set(indices)) != len(indices):
        raise ResolveError("active_uavs must have unique uav_index values")

    k = len(active_uavs)
    j_bins = len(n_per_bin)
    if k > j_bins:
        return ResolveResult(
            routes=(),
            feasible=False,
            infeasibility_reasons=(
                f"{k} active UAVs exceed the {j_bins} remaining bins -- no contiguous "
                "partition can give every UAV its own range",
            ),
        )

    reference_table = _reference_partition_cost_table(
        prior, geometry, edges, n_per_bin, stations
    )
    bin_ranges = _partition_into_k_ranges(edges, reference_table, k)

    # Optimal (min-max) assignment of active UAVs to the fixed ranges, by
    # each UAV's OWN current position and consumed resource. Exact via
    # brute-force permutation search for the small fleets this planning
    # abstraction targets (freeze section 4.5's own N_max=12 reporting cap);
    # documented above as a scope limitation, not a joint global optimum
    # with the partition step.
    best_assignment = None
    best_cost = math.inf
    best_routes: list[ResolvedRoute] = []
    for perm in itertools.permutations(range(k)):
        routes = [
            _range_cost_for_uav(
                prior,
                geometry,
                contract,
                edges,
                n_per_bin,
                bin_ranges[r][0],
                bin_ranges[r][1],
                active_uavs[u],
                stations,
            )
            for r, u in enumerate(perm)
        ]
        cost = max(r.total_charged_distance_m for r in routes)
        if cost < best_cost:
            best_cost = cost
            best_assignment = perm
            best_routes = routes
    assert best_assignment is not None  # k <= j_bins guarantees >=1 permutation

    feasible = all(r.feasible for r in best_routes)
    reasons: list[str] = []
    if not feasible:
        reasons.append("one or more re-solved routes are infeasible")
    return ResolveResult(
        routes=tuple(sorted(best_routes, key=lambda r: r.uav_index)),
        feasible=feasible,
        infeasibility_reasons=tuple(reasons),
    )
