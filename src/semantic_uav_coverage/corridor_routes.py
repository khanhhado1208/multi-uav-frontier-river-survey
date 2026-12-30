"""Ordered per-UAV waypoint generation for a chosen MAP-GEOM FleetPlan --
turns a RouteCost (launch/segment/lane bookkeeping) into an explicit,
ordered sequence of HADO-local (x, y, z) waypoints: launch -> boustrophedon
survey lanes (or single lane) -> recovery. Never reduces a route to a single
centroid goal.

This module builds waypoints ONLY from the CorridorPrior and the already
chosen RouteCost objects (section 4.6 of the freeze); it performs no
allocation decisions of its own.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .corridor_allocation import FleetPlan, ResourceContract, RouteCost
from .corridor_prior import CorridorPrior
from .corridor_workload import CoverageGeometry, lane_offsets_m


@dataclass(frozen=True)
class UAVRoute:
    uav_index: int
    route_cost: RouteCost
    waypoints_xyz_m: np.ndarray  # (K, 3), HADO-local, in flight order
    waypoint_kinds: tuple[
        str, ...
    ]  # "launch" | "survey" | "recovery", one per waypoint


def _lane_waypoints(
    prior: CorridorPrior,
    offset_m: float,
    s_start: float,
    s_end: float,
    waypoint_spacing_m: float,
    reverse: bool,
) -> np.ndarray:
    n = max(1, int(round((s_end - s_start) / waypoint_spacing_m)))
    s_values = np.linspace(s_start, s_end, n + 1)
    if reverse:
        s_values = s_values[::-1]
    return np.array([prior.offset_point_at_s(float(s), offset_m) for s in s_values])


def build_waypoints_for_offsets(
    prior: CorridorPrior,
    s_start: float,
    s_end: float,
    offsets: list[float],
    geometry: CoverageGeometry,
) -> np.ndarray:
    """Full boustrophedon waypoint sequence (HADO-local x, y) for an
    explicit, ordered list of lane offsets over [s_start, s_end]: lane 0
    forward, lateral move, lane 1 backward, lateral move, lane 2 forward,
    ..., plus the along-track return leg if len(offsets) is even (section
    4.3) so the route always ends at s_end (preserving progression toward
    increasing s, per the implementation instructions).
    """
    segments = []
    for i, offset in enumerate(offsets):
        reverse = i % 2 == 1
        segments.append(
            _lane_waypoints(
                prior, offset, s_start, s_end, geometry.waypoint_spacing_m, reverse
            )
        )
    if len(offsets) % 2 == 0 and len(offsets) > 1:
        # End back at s_start after the last (reversed) lane; add an
        # explicit forward-return leg along the LAST offset to reach s_end,
        # matching survey_path_length_for_offsets_m's even_return_leg term.
        segments.append(
            _lane_waypoints(
                prior,
                offsets[-1],
                s_start,
                s_end,
                geometry.waypoint_spacing_m,
                reverse=False,
            )
        )
    return np.concatenate(segments, axis=0)


def build_route_for_cost(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    route: RouteCost,
    offsets: list[float] | None = None,
) -> UAVRoute:
    """Assemble launch -> survey -> recovery waypoints for one RouteCost.

    `offsets` must be supplied for family-C shared segments (the exact
    disjoint subset that UAV was assigned); for family A/B routes it
    defaults to the natural centered/single offset implied by route.n_lanes
    and route.layout.
    """
    if offsets is None:
        if route.layout.startswith("B"):
            offsets = [
                0.0
            ]  # placeholder; caller should pass the real per-UAV offset for family B
        else:
            offsets = lane_offsets_m(route.n_lanes, geometry.lane_spacing_m)

    # Launch/recovery points come from the ROUTE's own admitted station
    # chainage (default: 0 / L, matching prior.launch_xyz_m /
    # recovery_center_xyz_m exactly for every pre-station-model plan), not a
    # single hard-coded prior endpoint -- so a station-aware plan
    # (MAP_LOGISTICS_SUCCESSOR_011.md section 8.1) launches/recovers at
    # whichever admitted station it was actually costed against.
    launch_xy = prior.point_at_s(route.launch_s_m)
    recovery_xy = prior.point_at_s(route.recovery_s_m)

    survey_xy = build_waypoints_for_offsets(
        prior, route.s_start_m, route.s_end_m, offsets, geometry
    )

    all_xy = np.vstack([launch_xy[None, :], survey_xy, recovery_xy[None, :]])
    z = prior.altitude_m
    waypoints_xyz = np.concatenate([all_xy, np.full((len(all_xy), 1), z)], axis=1)
    kinds = ("launch",) + ("survey",) * len(survey_xy) + ("recovery",)
    return UAVRoute(
        uav_index=route.uav_index,
        route_cost=route,
        waypoints_xyz_m=waypoints_xyz,
        waypoint_kinds=kinds,
    )


def build_fleet_routes(
    prior: CorridorPrior, geometry: CoverageGeometry, plan: FleetPlan
) -> tuple[UAVRoute, ...]:
    """Build waypoints for every UAV in a chosen FleetPlan. Family B routes
    get their true per-UAV offset re-derived from the plan's own centered
    lane set (recomputed once, consistently, from the number of UAVs in the
    plan) rather than assuming offset 0.
    """
    if plan.rejected:
        raise ValueError(
            f"Cannot build routes for a rejected plan: {plan.rejection_reason}"
        )
    routes = []
    if plan.layout == "B":
        offsets_all = lane_offsets_m(len(plan.routes), geometry.lane_spacing_m)
        for route, offset in zip(plan.routes, offsets_all):
            routes.append(
                build_route_for_cost(prior, geometry, route, offsets=[offset])
            )
    else:
        for route in plan.routes:
            routes.append(build_route_for_cost(prior, geometry, route))
    return tuple(routes)


def minimum_separation_m(
    routes: tuple[UAVRoute, ...], contract: ResourceContract
) -> dict:
    """Coarse minimum-pairwise-separation check across routes, sampled at
    matching waypoint indices among each route's SURVEY waypoints only (a
    planning-time sanity check, not a substitute for the real simulator's
    own separation enforcement).

    Launch and recovery waypoints are deliberately excluded: this prior's
    launch/recovery points are each a single representative location
    (section 5.3), an idealization of the real, already-qualified F0
    formation (3 UAVs 10 m apart) and its 15 m recovery zone -- comparing
    routes AT that shared idealized point would trivially report zero
    separation, which is a modeling artifact of the abstraction, not a real
    collision risk (the real formation's own spacing is governed
    separately, unchanged, by the frozen scene/mission setup).
    """
    violations = []
    min_sep = float("inf")
    survey_only = [
        route.waypoints_xyz_m[[k == "survey" for k in route.waypoint_kinds]]
        for route in routes
    ]
    for i in range(len(routes)):
        for j in range(i + 1, len(routes)):
            a, b = survey_only[i], survey_only[j]
            n = min(len(a), len(b))
            if n == 0:
                continue
            d = np.linalg.norm(a[:n, :2] - b[:n, :2], axis=1)
            local_min = float(np.min(d))
            min_sep = min(min_sep, local_min)
            if local_min < contract.min_pairwise_separation_m:
                violations.append({"uav_a": i, "uav_b": j, "min_distance_m": local_min})
    return {
        "min_pairwise_separation_m": None if min_sep == float("inf") else min_sep,
        "violations": violations,
    }
