"""Resource-aware multi-UAV allocation over a CorridorPrior: the three
frozen ordinary layouts (A consecutive segments, B parallel lanes, C mixed),
exact per-family min-max solves, feasibility checks, and fleet sizing
(N* and maximum feasible corridor length for a fixed N) --
docs/research/survey/MAP_ASSISTED_SURVEY_FREEZE.md sections
4.4-4.6.

Resource model note (explicit, per the freeze and the implementation
instructions): this is a DISTANCE/TIME/SENSING planning abstraction, not a
validated battery model. No energy, wind, or endurance claim is made.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np

from .corridor_prior import CorridorPrior
from .corridor_workload import (
    CoverageGeometry,
    bin_lane_counts,
    captures_for_run_m,
    lane_offsets_m,
    max_lanes_in_interval,
    single_lane_route_length_m,
    survey_path_length_for_offsets_m,
    survey_path_length_m,
)


@dataclass(frozen=True)
class ResourceContract:
    """Distance/time/sensing budgets -- identical in magnitude to the
    historical mission_contract_ounasjoki_007.json envelope, for
    comparability, per freeze section 4.4. NOT a battery model.
    """

    per_uav_travel_budget_m: float = 2400.0
    reserve_fraction: float = 0.10
    per_uav_observation_budget: int = 96
    per_uav_inference_budget: int = 96
    fleet_observation_budget: int = 288
    fleet_inference_budget: int = 288
    min_pairwise_separation_m: float = 2.0
    delta_s_bin_m: float = 25.0  # section 4.1 bin width

    def __post_init__(self):
        if self.per_uav_travel_budget_m <= 0:
            raise ValueError("per_uav_travel_budget_m must be positive")
        if not (0.0 <= self.reserve_fraction < 1.0):
            raise ValueError("reserve_fraction must be in [0, 1)")

    @property
    def reserve_m(self) -> float:
        return self.reserve_fraction * self.per_uav_travel_budget_m

    @property
    def max_route_distance_m(self) -> float:
        """Distance budget AFTER setting aside the reserve -- section 4.4:
        transit + survey + recovery + reserve <= per_uav_travel_budget_m.
        """
        return self.per_uav_travel_budget_m - self.reserve_m


@dataclass(frozen=True)
class RouteCost:
    """Predicted cost and feasibility of one UAV's assignment.

    launch_s_m / recovery_s_m record WHERE this route's transit legs are
    measured from/to (MAP_LOGISTICS_SUCCESSOR_011.md section 8.1): the
    historical single-station model is launch_s_m=0.0, recovery_s_m=L
    (every route_cost_for_*  builder still defaults to exactly that), and a
    station-aware build (see `stations=` on the plan_family_* functions)
    fills in whichever admitted station chainage was actually cheapest.
    """

    uav_index: int
    layout: str
    s_start_m: float
    s_end_m: float
    n_lanes: int
    transit_out_m: float
    survey_m: float
    transit_back_m: float
    total_distance_m: float
    captures: int
    reserve_m: float
    feasible: bool
    infeasibility_reasons: tuple[str, ...] = field(default_factory=tuple)
    launch_s_m: float = 0.0
    recovery_s_m: float = 0.0

    @property
    def total_with_reserve_m(self) -> float:
        return self.total_distance_m + self.reserve_m


def _feasibility_reasons(
    total_distance_m: float, captures: int, contract: ResourceContract
) -> tuple[str, ...]:
    reasons = []
    total_with_reserve = total_distance_m + contract.reserve_m
    if total_with_reserve > contract.per_uav_travel_budget_m + 1e-6:
        reasons.append(
            f"travel+reserve {total_with_reserve:.2f} m exceeds per-UAV budget "
            f"{contract.per_uav_travel_budget_m:.2f} m"
        )
    if captures > contract.per_uav_observation_budget:
        budget = contract.per_uav_observation_budget
        reasons.append(f"observations {captures} exceed per-UAV budget {budget}")
    if captures > contract.per_uav_inference_budget:
        budget = contract.per_uav_inference_budget
        reasons.append(f"inferences {captures} exceed per-UAV budget {budget}")
    return tuple(reasons)


def route_cost_for_segment_at(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    s_start: float,
    s_end: float,
    n_lanes: int,
    launch_s: float,
    recovery_s: float,
    *,
    uav_index: int = 0,
    layout: str = "A",
) -> RouteCost:
    """Family A/C building block, generalised to an explicit admitted
    launch/recovery chainage pair (MAP_LOGISTICS_SUCCESSOR_011.md section
    8.1): one UAV sweeps ALL n_lanes across a contiguous [s_start, s_end]
    segment (boustrophedon), with centerline transit legs to/from whichever
    station chainages are passed in (never a straight-line shortcut off the
    centerline, per freeze section 4.4).
    """
    transit_out = abs(s_start - launch_s)
    survey = survey_path_length_m(prior, s_start, s_end, n_lanes, geometry)
    transit_back = abs(recovery_s - s_end)
    total = transit_out + survey + transit_back
    captures = captures_for_run_m(s_start, s_end, n_lanes, geometry)
    reasons = _feasibility_reasons(total, captures, contract)
    return RouteCost(
        uav_index=uav_index,
        layout=layout,
        s_start_m=s_start,
        s_end_m=s_end,
        n_lanes=n_lanes,
        transit_out_m=transit_out,
        survey_m=survey,
        transit_back_m=transit_back,
        total_distance_m=total,
        captures=captures,
        reserve_m=contract.reserve_m,
        feasible=not reasons,
        infeasibility_reasons=reasons,
        launch_s_m=launch_s,
        recovery_s_m=recovery_s,
    )


def route_cost_for_segment(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    s_start: float,
    s_end: float,
    n_lanes: int,
    *,
    uav_index: int = 0,
    layout: str = "A",
) -> RouteCost:
    """Family A/C building block: one UAV sweeps ALL n_lanes across a
    contiguous [s_start, s_end] segment (boustrophedon), launching from s=0
    and finishing to recovery at s=L (centerline transit legs, section 4.4).
    Thin wrapper over route_cost_for_segment_at with the historical single
    launch(0)/recovery(L) station pair -- unchanged behaviour.
    """
    return route_cost_for_segment_at(
        prior,
        geometry,
        contract,
        s_start,
        s_end,
        n_lanes,
        launch_s=0.0,
        recovery_s=prior.length_m,
        uav_index=uav_index,
        layout=layout,
    )


def route_cost_for_offsets_at(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    s_start: float,
    s_end: float,
    offsets: list[float],
    launch_s: float,
    recovery_s: float,
    *,
    uav_index: int = 0,
    layout: str = "C",
) -> RouteCost:
    """Family C building block, generalised to an explicit admitted
    launch/recovery chainage pair (see route_cost_for_segment_at): one UAV
    sweeps an EXPLICIT, disjoint subset of a shared segment's real lane
    offsets (never a re-centered lane count -- see
    survey_path_length_for_offsets_m's docstring for why that would silently
    duplicate coverage instead of splitting it).
    """
    transit_out = abs(s_start - launch_s)
    survey = survey_path_length_for_offsets_m(prior, s_start, s_end, offsets, geometry)
    transit_back = abs(recovery_s - s_end)
    total = transit_out + survey + transit_back
    captures = captures_for_run_m(s_start, s_end, len(offsets), geometry)
    reasons = _feasibility_reasons(total, captures, contract)
    return RouteCost(
        uav_index=uav_index,
        layout=layout,
        s_start_m=s_start,
        s_end_m=s_end,
        n_lanes=len(offsets),
        transit_out_m=transit_out,
        survey_m=survey,
        transit_back_m=transit_back,
        total_distance_m=total,
        captures=captures,
        reserve_m=contract.reserve_m,
        feasible=not reasons,
        infeasibility_reasons=reasons,
        launch_s_m=launch_s,
        recovery_s_m=recovery_s,
    )


def route_cost_for_offsets(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    s_start: float,
    s_end: float,
    offsets: list[float],
    *,
    uav_index: int = 0,
    layout: str = "C",
) -> RouteCost:
    """Family C building block: one UAV sweeps an EXPLICIT, disjoint subset
    of a shared segment's real lane offsets (never a re-centered lane count
    -- see survey_path_length_for_offsets_m's docstring for why that would
    silently duplicate coverage instead of splitting it). Thin wrapper over
    route_cost_for_offsets_at with the historical single launch(0)/
    recovery(L) station pair -- unchanged behaviour.
    """
    return route_cost_for_offsets_at(
        prior,
        geometry,
        contract,
        s_start,
        s_end,
        offsets,
        launch_s=0.0,
        recovery_s=prior.length_m,
        uav_index=uav_index,
        layout=layout,
    )


def route_cost_for_lane(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    lateral_offset_m: float,
    *,
    uav_index: int = 0,
    layout: str = "B",
) -> RouteCost:
    """Family B building block: one UAV flies exactly one fixed-offset lane
    over the WHOLE corridor [0, L]."""
    transit_out = 0.0  # launch is at s=0; the lateral hop is inside the lane length
    survey = single_lane_route_length_m(prior, lateral_offset_m, 0.0, prior.length_m)
    transit_back = 0.0  # recovery is at s=L; symmetric reasoning
    total = transit_out + survey + transit_back
    captures = captures_for_run_m(0.0, prior.length_m, 1, geometry)
    reasons = _feasibility_reasons(total, captures, contract)
    return RouteCost(
        uav_index=uav_index,
        layout=layout,
        s_start_m=0.0,
        s_end_m=prior.length_m,
        n_lanes=1,
        transit_out_m=transit_out,
        survey_m=survey,
        transit_back_m=transit_back,
        total_distance_m=total,
        captures=captures,
        reserve_m=contract.reserve_m,
        feasible=not reasons,
        infeasibility_reasons=reasons,
        launch_s_m=0.0,
        recovery_s_m=prior.length_m,
    )


@dataclass(frozen=True)
class FleetPlan:
    """One candidate allocation (a specific family instance) for N UAVs."""

    layout: str
    routes: tuple[RouteCost, ...]
    n_uavs: int
    rejected: bool = False
    rejection_reason: str = ""

    @property
    def feasible(self) -> bool:
        if self.rejected:
            return False
        return all(r.feasible for r in self.routes)

    @property
    def makespan_m(self) -> float:
        return max((r.total_distance_m for r in self.routes), default=math.inf)

    @property
    def total_distance_m(self) -> float:
        return sum(r.total_distance_m for r in self.routes)

    @property
    def fleet_captures(self) -> int:
        return sum(r.captures for r in self.routes)

    def fleet_feasible(
        self, contract: ResourceContract
    ) -> tuple[bool, tuple[str, ...]]:
        reasons = []
        if not self.feasible:
            reasons.append("one or more per-UAV routes are infeasible")
        if self.fleet_captures > contract.fleet_observation_budget:
            reasons.append(
                f"fleet observations {self.fleet_captures} exceed budget "
                f"{contract.fleet_observation_budget}"
            )
        if self.fleet_captures > contract.fleet_inference_budget:
            reasons.append(
                f"fleet inferences {self.fleet_captures} exceed budget "
                f"{contract.fleet_inference_budget}"
            )
        return (not reasons), tuple(reasons)


def default_station_set(
    prior: CorridorPrior, contract: ResourceContract
) -> tuple[float, ...]:
    """Outcome-independent launch/recovery station chainages
    (MAP_LOGISTICS_SUCCESSOR_011.md section 8.1, rule L1): K equally spaced
    stations with K = ceil(L / (R_usable/2)), so that any two adjacent
    stations are within R_usable/2 of each other -- a UAV launched at either
    can always reach the other and return to its own with zero survey. This
    depends ONLY on the corridor length and the resource contract, never on
    width, lane counts, or any planner output.
    """
    length_m = prior.length_m
    half_usable = contract.max_route_distance_m / 2.0
    if half_usable <= 0:
        raise ValueError("max_route_distance_m must be positive")
    k = max(1, math.ceil(length_m / half_usable - 1e-9))
    return tuple(i * length_m / k for i in range(k + 1))


def _best_station_pair(
    stations: tuple[float, ...], s_start: float, s_end: float
) -> tuple[float, float]:
    """Admitted (launch, recovery) station pair minimising total transit
    for a single contiguous [s_start, s_end] segment: |s_start - launch| +
    |recovery - s_end|, each leg minimised independently since the two legs
    do not interact for one contiguous segment (no shared/backtracking path
    is needed, unlike a multi-run task set).
    """
    launch = min(stations, key=lambda s: abs(s_start - s))
    recovery = min(stations, key=lambda s: abs(s_end - s))
    return launch, recovery


def _merged_constant_runs(
    edges: np.ndarray, n_per_bin: np.ndarray, i: int, j: int
) -> list[tuple[float, float, int]]:
    """Maximal constant-n sub-runs of bins [i, j] (inclusive) with n > 0, in
    bin order -- the SAME idiom `corridor_resolve.py`'s own private
    `_merged_positive_runs` already applies to re-solved ranges. Gate E1
    (`corridor_conservatism_diagnostic.py`) found this idiom, applied here
    to a STATIC segment instead of a re-solved one, changes the N*=5
    MAP-GEOM-MARGIN conclusion at N=3 -- material enough to promote from a
    diagnostic-only duplicate into this opt-in allocator path (see
    `lane_accounting` below). Independently re-implemented rather than
    imported from `corridor_resolve.py`, since that module already imports
    FROM this one (`ResourceContract`); importing back would be circular.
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


def _exact_route_cost_for_segment_at(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    edges: np.ndarray,
    n_per_bin: np.ndarray,
    i: int,
    j: int,
    launch_s: float,
    recovery_s: float,
    *,
    uav_index: int = 0,
    layout: str = "A",
) -> RouteCost:
    """Opt-in EXACT alternative to `route_cost_for_segment_at`: costs each
    maximal constant-lane-count sub-run of [edges[i], edges[j+1]) at its
    OWN lane count, with plain transit charged across any lower-lane-count
    sub-run boundary -- never a single segment-wide `max_lanes_in_interval`.
    `n_lanes` on the returned `RouteCost` is the segment's own peak run
    (max over its sub-runs), matching `corridor_resolve.ResolvedRoute`'s
    identical reporting convention; the underlying cost basis is exact
    regardless of what single number is reported for it.
    """
    s_start, s_end = float(edges[i]), float(edges[j + 1])
    runs = _merged_constant_runs(edges, n_per_bin, i, j)
    if not runs:
        survey, captures, n_lanes = 0.0, 0, 0
    else:
        survey = 0.0
        captures = 0
        prev_end = runs[0][0]
        for a, b, n in runs:
            survey += abs(a - prev_end)
            survey += survey_path_length_m(prior, a, b, n, geometry)
            captures += captures_for_run_m(a, b, n, geometry)
            prev_end = b
        n_lanes = max(n for _, _, n in runs)
    transit_out = abs(s_start - launch_s)
    transit_back = abs(recovery_s - s_end)
    total = transit_out + survey + transit_back
    reasons = _feasibility_reasons(total, captures, contract)
    return RouteCost(
        uav_index=uav_index,
        layout=layout,
        s_start_m=s_start,
        s_end_m=s_end,
        n_lanes=n_lanes,
        transit_out_m=transit_out,
        survey_m=survey,
        transit_back_m=transit_back,
        total_distance_m=total,
        captures=captures,
        reserve_m=contract.reserve_m,
        feasible=not reasons,
        infeasibility_reasons=reasons,
        launch_s_m=launch_s,
        recovery_s_m=recovery_s,
    )


def _segment_cost_table(
    prior,
    geometry,
    contract,
    edges: np.ndarray,
    n_per_bin: np.ndarray,
    *,
    stations: tuple[float, ...] | None = None,
    lane_accounting: str = "conservative",
) -> dict:
    """Precompute the route cost for every (bin_i, bin_j) contiguous span
    [edges[i], edges[j]] -- O(J^2) per section 4.5/DP note.

    `stations`, when given, generalises every entry to the cheapest admitted
    launch/recovery station pair for that span (MAP_LOGISTICS_SUCCESSOR_011.md
    section 8.1); omitted, every entry keeps the historical launch(0)/
    recovery(L) pair -- byte-identical to the pre-station behaviour.

    `lane_accounting` ("conservative", the default, or "exact"): DEFAULT is
    byte-identical to every prior release of this function -- every
    existing citation (N*=3/1870.20 m, MAP-GEOM-MARGIN N*=5/2783.8 m,
    etc.) stays exactly reproducible. "exact" is a Gate E1 opt-in
    (`corridor_conservatism_diagnostic.py`) that costs each segment's own
    maximal constant-lane-count sub-runs instead of the whole segment's
    worst-case lane count -- see `_exact_route_cost_for_segment_at`.
    """
    if lane_accounting not in ("conservative", "exact"):
        raise ValueError("lane_accounting must be 'conservative' or 'exact'")
    table = {}
    J = len(n_per_bin)
    for i in range(J):
        for j in range(i, J):
            s_start, s_end = edges[i], edges[j + 1]
            if stations is None:
                launch, recovery = 0.0, prior.length_m
            else:
                launch, recovery = _best_station_pair(stations, s_start, s_end)
            if lane_accounting == "exact":
                table[(i, j)] = _exact_route_cost_for_segment_at(
                    prior, geometry, contract, edges, n_per_bin, i, j, launch, recovery
                )
            else:
                n_lanes = max_lanes_in_interval(edges, n_per_bin, s_start, s_end)
                table[(i, j)] = route_cost_for_segment_at(
                    prior, geometry, contract, s_start, s_end, n_lanes, launch, recovery
                )
    return table


def plan_family_a(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_uavs: int,
    *,
    _cache: dict | None = None,
    stations: tuple[float, ...] | None = None,
    lane_accounting: str = "conservative",
) -> FleetPlan:
    """Consecutive longitudinal segments: exact min-max partition of the J
    bins into n_uavs contiguous groups via dynamic programming, O(N*J^2).

    `_cache` (internal): a dict this function will populate with the O(J^2)
    segment-cost table under a key encoding (stations is/isn't None,
    lane_accounting), so repeated calls (e.g. from plan_family_c's per-S
    search, or a fleet-sizing sweep over many N) reuse it instead of
    recomputing -- the cost table depends only on (prior, geometry,
    contract, stations, lane_accounting), never on n_uavs.

    `stations`, when given, generalises every segment to its cheapest
    admitted launch/recovery station pair (MAP_LOGISTICS_SUCCESSOR_011.md
    section 8.1); omitted, this is byte-identical to the pre-station,
    single-launch(0)/recovery(L) behaviour.

    `lane_accounting`: see `_segment_cost_table`'s docstring. DEFAULT
    ("conservative") is byte-identical to every prior release of this
    function.
    """
    if n_uavs < 1:
        raise ValueError("n_uavs must be >= 1")
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geometry)
    J = len(n_per_bin)
    if n_uavs > J:
        return FleetPlan(
            "A",
            (),
            n_uavs,
            rejected=True,
            rejection_reason=f"n_uavs={n_uavs} exceeds bin count J={J}",
        )
    cache_key = (
        ("cost_table_stationed" if stations is not None else "cost_table")
        + ("_exact" if lane_accounting == "exact" else "")
    )
    if _cache is not None and cache_key in _cache:
        cost_table = _cache[cache_key]
    else:
        cost_table = _segment_cost_table(
            prior,
            geometry,
            contract,
            edges,
            n_per_bin,
            stations=stations,
            lane_accounting=lane_accounting,
        )
        if _cache is not None:
            _cache[cache_key] = cost_table

    # dp[k][j] = min over partitions of bins [0, j) into k segments of the
    # max single-segment total_distance_m; back[k][j] stores the split point.
    INF = math.inf
    dp = [[INF] * (J + 1) for _ in range(n_uavs + 1)]
    back = [[-1] * (J + 1) for _ in range(n_uavs + 1)]
    dp[0][0] = 0.0
    for k in range(1, n_uavs + 1):
        for j in range(k, J + 1):
            best = INF
            best_i = -1
            for i in range(k - 1, j):
                if dp[k - 1][i] == INF:
                    continue
                seg_cost = cost_table[(i, j - 1)].total_distance_m
                candidate = max(dp[k - 1][i], seg_cost)
                if candidate < best:
                    best = candidate
                    best_i = i
            dp[k][j] = best
            back[k][j] = best_i

    if dp[n_uavs][J] == INF:
        return FleetPlan(
            "A",
            (),
            n_uavs,
            rejected=True,
            rejection_reason="no feasible contiguous partition found",
        )

    # Reconstruct segment boundaries.
    boundaries = []
    j, k = J, n_uavs
    while k > 0:
        i = back[k][j]
        boundaries.append((i, j - 1))
        j, k = i, k - 1
    boundaries.reverse()

    routes = tuple(
        dataclasses.replace(cost_table[(i, j)], uav_index=idx, layout="A")
        for idx, (i, j) in enumerate(boundaries)
    )
    return FleetPlan("A", routes, n_uavs)


def plan_family_b(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_uavs: int,
    *,
    stations: tuple[float, ...] | None = None,
) -> FleetPlan:
    """Parallel longitudinal lanes: one fixed-offset lane per UAV over the
    WHOLE corridor. Requires n_uavs >= max_j(n_j) (section 4.5).

    Rejected outright whenever the required lane count varies along the
    corridor (MAP_LOGISTICS_SUCCESSOR_011.md defect D2): a fixed full-reach
    offset lane sized for the widest bin flies at that same lateral offset
    over every narrower bin too, where the effective width no longer reaches
    that offset -- i.e. off the water, which freeze section 4.4 forbids
    ("no canopy clearance model" / centerline-only transit off-lane). Family
    B is therefore only an admissible layout for a corridor whose lane
    requirement n_j is constant.
    """
    if n_uavs < 1:
        raise ValueError("n_uavs must be >= 1")
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geometry)
    if int(np.ptp(n_per_bin)) != 0:
        return FleetPlan(
            "B",
            (),
            n_uavs,
            rejected=True,
            rejection_reason=(
                "lane requirement n_j varies along the corridor "
                f"(min={int(np.min(n_per_bin))}, max={int(np.max(n_per_bin))}); "
                "a full-reach fixed-offset lane would fly off-river over "
                "narrower bins (defect D2, MAP_LOGISTICS_SUCCESSOR_011.md)"
            ),
        )
    required = int(np.max(n_per_bin))
    if n_uavs < required:
        return FleetPlan(
            "B",
            (),
            n_uavs,
            rejected=True,
            rejection_reason=(
                f"n_uavs={n_uavs} < required lanes at widest bin ({required})"
            ),
        )
    offsets = lane_offsets_m(n_uavs, geometry.lane_spacing_m)
    if stations is None:
        routes = tuple(
            route_cost_for_lane(
                prior, geometry, contract, delta, uav_index=idx, layout="B"
            )
            for idx, delta in enumerate(offsets)
        )
    else:
        launch, recovery = _best_station_pair(stations, 0.0, prior.length_m)
        routes = tuple(
            dataclasses.replace(
                route_cost_for_lane(
                    prior, geometry, contract, delta, uav_index=idx, layout="B"
                ),
                transit_out_m=abs(0.0 - launch),
                transit_back_m=abs(recovery - prior.length_m),
                total_distance_m=(
                    abs(0.0 - launch)
                    + single_lane_route_length_m(prior, delta, 0.0, prior.length_m)
                    + abs(recovery - prior.length_m)
                ),
                launch_s_m=launch,
                recovery_s_m=recovery,
            )
            for idx, delta in enumerate(offsets)
        )
        routes = tuple(
            dataclasses.replace(
                r,
                feasible=not _feasibility_reasons(
                    r.total_distance_m, r.captures, contract
                ),
                infeasibility_reasons=_feasibility_reasons(
                    r.total_distance_m, r.captures, contract
                ),
            )
            for r in routes
        )
    return FleetPlan("B", routes, n_uavs)


def _apportion_uavs(weights: list[float], n_uavs: int) -> list[int]:
    """Largest-remainder (Hamilton) apportionment of n_uavs across segments
    proportional to `weights`, every segment getting >= 1 UAV.
    """
    n_segments = len(weights)
    if n_uavs < n_segments:
        raise ValueError("n_uavs must be >= number of segments for apportionment")
    total_weight = sum(weights) or 1.0
    quotas = [w / total_weight * n_uavs for w in weights]
    counts = [max(1, int(math.floor(q))) for q in quotas]
    remaining = n_uavs - sum(counts)
    remainders = sorted(
        range(n_segments),
        key=lambda idx: quotas[idx] - math.floor(quotas[idx]),
        reverse=True,
    )
    idx_cycle = 0
    while remaining > 0:
        counts[remainders[idx_cycle % n_segments]] += 1
        remaining -= 1
        idx_cycle += 1
    return counts


def plan_family_c(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_uavs: int,
    *,
    _cache: dict | None = None,
    stations: tuple[float, ...] | None = None,
    lane_accounting: str = "conservative",
) -> FleetPlan:
    """Mixed segment/lane allocation: for each candidate segment count
    S = 1..n_uavs, take the family-A S-segment partition, apportion the
    n_uavs UAVs across those S segments proportional to segment lane-metre
    workload (Hamilton apportionment), and split each segment's own lane
    count evenly across its assigned UAVs (each UAV flies ceil/floor of the
    segment's lanes, same longitudinal extent). Keep the best S.

    This is a STRUCTURED SEARCH over segment-count and proportional
    apportionment, not an exhaustive search over every possible mixed
    assignment (that combinatorial space is far larger); this scope
    limitation is deliberate and documented, per
    MAP_ASSISTED_SURVEY_FREEZE.md's own acknowledgement that family C need
    only "reduce max route cost where useful", not be globally optimal.
    """
    if n_uavs < 1:
        raise ValueError("n_uavs must be >= 1")
    edges, n_per_bin = bin_lane_counts(prior, contract.delta_s_bin_m, geometry)
    J = len(n_per_bin)

    best_plan: FleetPlan | None = None
    for s_segments in range(1, min(n_uavs, J) + 1):
        base = plan_family_a(
            prior,
            geometry,
            contract,
            s_segments,
            _cache=_cache,
            stations=stations,
            lane_accounting=lane_accounting,
        )
        if base.rejected:
            continue
        weights = [
            max(r.n_lanes * (r.s_end_m - r.s_start_m), 1e-6) for r in base.routes
        ]
        try:
            uavs_per_segment = _apportion_uavs(weights, n_uavs)
        except ValueError:
            continue
        routes = []
        uav_idx = 0
        for seg, k in zip(base.routes, uavs_per_segment):
            # Split the segment's REAL, centered lane offsets into k
            # disjoint, contiguous chunks -- each UAV then sweeps a
            # different chunk of the SAME offset list, never an
            # independently re-centered lane count (see
            # survey_path_length_for_offsets_m's docstring).
            segment_offsets = lane_offsets_m(seg.n_lanes, geometry.lane_spacing_m)
            base_size, extra = divmod(seg.n_lanes, k)
            chunk_sizes = [base_size + (1 if i < extra else 0) for i in range(k)]
            chunk_sizes = [max(1, size) for size in chunk_sizes]
            cursor = 0
            for size in chunk_sizes:
                chunk = segment_offsets[cursor : cursor + size] or [
                    segment_offsets[min(cursor, len(segment_offsets) - 1)]
                ]
                cursor += size
                routes.append(
                    route_cost_for_offsets_at(
                        prior,
                        geometry,
                        contract,
                        seg.s_start_m,
                        seg.s_end_m,
                        chunk,
                        seg.launch_s_m,
                        seg.recovery_s_m,
                        uav_index=uav_idx,
                        layout=f"C(S={s_segments})",
                    )
                )
                uav_idx += 1
        candidate = FleetPlan(f"C(S={s_segments})", tuple(routes), n_uavs)
        if candidate.rejected:
            continue
        if best_plan is None or candidate.makespan_m < best_plan.makespan_m:
            best_plan = candidate

    if best_plan is None:
        return FleetPlan(
            "C",
            (),
            n_uavs,
            rejected=True,
            rejection_reason="no feasible mixed allocation found",
        )
    return best_plan


@dataclass(frozen=True)
class AllocationResult:
    chosen: FleetPlan
    candidates: tuple[FleetPlan, ...]
    tie_break: str = (
        "family order A, B, C on equal makespan; Sigma D_k as secondary tie-break"
    )


def best_feasible_plan(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_uavs: int,
    *,
    _cache: dict | None = None,
    stations: tuple[float, ...] | None = None,
    lane_accounting: str = "conservative",
) -> AllocationResult:
    """Evaluate families A, B, C and choose the min-max makespan feasible
    plan; ties broken by A > B > C order, then by total fleet distance.

    `stations`, when given, evaluates every family against that admitted
    launch/recovery station set (MAP_LOGISTICS_SUCCESSOR_011.md section 8.1)
    instead of the historical single launch(0)/recovery(L) pair.

    `lane_accounting`: see `_segment_cost_table`'s docstring; applies to
    families A and C only (family B has no segment-cost table to charge
    conservatively or exactly). DEFAULT is byte-identical to every prior
    release of this function.
    """
    candidates = (
        plan_family_a(
            prior,
            geometry,
            contract,
            n_uavs,
            _cache=_cache,
            stations=stations,
            lane_accounting=lane_accounting,
        ),
        plan_family_b(prior, geometry, contract, n_uavs, stations=stations),
        plan_family_c(
            prior,
            geometry,
            contract,
            n_uavs,
            _cache=_cache,
            stations=stations,
            lane_accounting=lane_accounting,
        ),
    )
    feasible = [p for p in candidates if p.feasible]
    fleet_feasible = [p for p in feasible if p.fleet_feasible(contract)[0]]
    pool = fleet_feasible or feasible or list(candidates)
    chosen = min(pool, key=lambda p: (p.makespan_m, p.total_distance_m))
    return AllocationResult(chosen=chosen, candidates=candidates)


def minimum_feasible_uav_count(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_max: int = 12,
    *,
    stations: tuple[float, ...] | None = None,
    lane_accounting: str = "conservative",
) -> dict:
    """N* -- the smallest N in [1, n_max] for which some allocation family
    is feasible (per-UAV AND fleet budgets). Reports why every smaller N
    fails. Returns a dict, never silently assumes N=3 works.

    `lane_accounting`: see `_segment_cost_table`'s docstring. DEFAULT is
    byte-identical to every prior release of this function.
    """
    report = {
        "n_max_searched": n_max,
        "attempts": [],
        "n_star": None,
        "binding_constraint": None,
        "stations": list(stations) if stations is not None else None,
        "lane_accounting": lane_accounting,
    }
    cache: dict = {}  # shared O(J^2) segment-cost table across every N in this sweep
    for n in range(1, n_max + 1):
        result = best_feasible_plan(
            prior,
            geometry,
            contract,
            n,
            _cache=cache,
            stations=stations,
            lane_accounting=lane_accounting,
        )
        ok, fleet_reasons = result.chosen.fleet_feasible(contract)
        attempt = {
            "n_uavs": n,
            "chosen_layout": result.chosen.layout,
            "feasible": ok,
            "makespan_m": None if result.chosen.rejected else result.chosen.makespan_m,
            "per_family": {
                c.layout.split("(")[0]: {
                    "rejected": c.rejected,
                    "reason": c.rejection_reason,
                    "feasible": c.feasible if not c.rejected else False,
                    "per_uav_reasons": [r.infeasibility_reasons for r in c.routes]
                    if not c.rejected
                    else [],
                }
                for c in result.candidates
            },
            "fleet_reasons": fleet_reasons,
        }
        report["attempts"].append(attempt)
        if ok:
            report["n_star"] = n
            report["binding_constraint"] = "feasible: " + result.chosen.layout
            break
    if report["n_star"] is None:
        report["binding_constraint"] = (
            f"INFEASIBLE for all N in [1,{n_max}]: last attempt reasons "
            f"{report['attempts'][-1]['fleet_reasons']}"
        )
    return report


def maximum_feasible_corridor_length_m(
    build_prior_fn,
    geometry: CoverageGeometry,
    contract: ResourceContract,
    n_uavs: int,
    length_hi_m: float,
    length_lo_m: float = 1.0,
    tolerance_m: float = 1.0,
) -> dict:
    """Binary search on corridor length L for the largest L at which
    `n_uavs` UAVs remain feasible, holding footprint/overlap/budgets fixed.

    `build_prior_fn(length_m) -> CorridorPrior` must build a prior of
    exactly that length (same width-block profile assumptions); the caller
    supplies it so this function stays independent of any one corridor's
    real geometry (used both for the real corridor and for synthetic
    what-if lengths).
    """

    def feasible_at(length_m: float) -> bool:
        prior = build_prior_fn(length_m)
        result = best_feasible_plan(prior, geometry, contract, n_uavs)
        return result.chosen.fleet_feasible(contract)[0]

    if not feasible_at(length_lo_m):
        return {
            "feasible_at_lo": False,
            "length_lo_m": length_lo_m,
            "max_feasible_length_m": 0.0,
        }
    if feasible_at(length_hi_m):
        return {
            "feasible_at_hi": True,
            "length_hi_m": length_hi_m,
            "max_feasible_length_m": length_hi_m,
        }

    lo, hi = length_lo_m, length_hi_m
    while hi - lo > tolerance_m:
        mid = (lo + hi) / 2.0
        if feasible_at(mid):
            lo = mid
        else:
            hi = mid
    return {
        "max_feasible_length_m": lo,
        "search_bracket_m": [length_lo_m, length_hi_m],
        "tolerance_m": tolerance_m,
    }
