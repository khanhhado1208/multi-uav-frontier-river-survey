import numpy as np
import os, shlex, socket
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]



def _mem_available_mib():
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / 1024
    raise RuntimeError("MemAvailable not found in /proc/meminfo")


def check_prelaunch_admission():
    """Refuse to launch, cheaply, if the provisional reserve is not met.

    Returns (admitted, available_mib, required_mib). Does not spawn
    anything; this check costs one file read.
    """
    available = _mem_available_mib()
    return (
        available >= PROVISIONAL_PRELAUNCH_AVAILABLE_MIB,
        available,
        PROVISIONAL_PRELAUNCH_AVAILABLE_MIB,
    )



PROVISIONAL_PRELAUNCH_AVAILABLE_MIB = 4931
def port_open(port):
    with socket.socket() as sock:
        sock.settimeout(0.1)
        return sock.connect_ex(("127.0.0.1", port)) == 0
def _load_launch_helpers():
    return dict(port_open=port_open,check_prelaunch_admission=check_prelaunch_admission)

def _water_worker_argv():
    override = os.environ.get("SURVEY_WORKER_CMD")
    if override:
        return shlex.split(override)
    return [str(ROOT / ".cache/survey/perception-env/bin/python")]


def _build_route_for_resolved(prior, geometry, resolved_route):
    """corridor_routes.build_route_for_cost accepts anything with the same
    s_start_m/s_end_m/launch_s_m/recovery_s_m/uav_index fields as RouteCost
    -- ResolvedRoute already has all of them. Passing explicit offsets
    bypasses the one RouteCost-only field it would otherwise read
    (route.layout, only consulted when offsets is None)."""
    from semantic_uav_coverage.corridor_routes import UAVRoute, build_route_for_cost
    from semantic_uav_coverage.corridor_workload import lane_offsets_m

    if resolved_route.n_lanes == 0:
        z = prior.altitude_m
        launch_xy = prior.point_at_s(resolved_route.launch_s_m)
        recovery_xy = prior.point_at_s(resolved_route.recovery_s_m)
        waypoints = np.array(
            [[*launch_xy, z], [*recovery_xy, z]]
        )
        return UAVRoute(
            uav_index=resolved_route.uav_index,
            route_cost=resolved_route,
            waypoints_xyz_m=waypoints,
            waypoint_kinds=("launch", "recovery"),
        )
    offsets = lane_offsets_m(resolved_route.n_lanes, geometry.lane_spacing_m)
    return build_route_for_cost(prior, geometry, resolved_route, offsets=offsets)
