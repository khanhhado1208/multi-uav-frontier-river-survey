"""Launch-scene geometry for a joint-separation contract (pre-flight plan item A3; pure, CPU only).

The simulator spawns each UAV at the origin given in the scene configuration (Project AirSim NED:
x = north, y = east, z = down, metres). The mission then commands the fleet to its launch poses

    p_i = c(s0) + o_i * n(s0),   altitude = prior altitude,

with c the corridor centreline, n its left normal, s0 the launch chainage and o_i the contract's
lateral launch offsets (mission frame: x = east, y = north, z = up). That first command is not
filtered by the buffered Voronoi cells, so its synchronized straight transit must itself keep the
required separation. With the historical scene (an east-west row 10 m apart) and the W1 offsets
(-15, 0, 15) m the transit does not; a scene whose spawn origins equal the launch poses makes the
transit zero. This module computes the poses, builds such a scene from a base scene (only the
actor origins change), and checks any scene/contract pair before a run.
"""
from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
from semantic_uav_coverage.buffered_voronoi_execution import minimum_segment_separation  # noqa: E402


def launch_poses(prior, offsets_m, chainage_m=0.0):
    """(N, 3) mission-frame launch poses [east, north, up] for the given lateral offsets."""
    origin = np.asarray(prior.point_at_s(chainage_m), float)
    normal = np.asarray(prior.normal_at_s(chainage_m), float)
    return np.array([[*(origin + o * normal), prior.altitude_m] for o in offsets_m])


def scene_origins(scene: dict, uav_ids):
    """(N, 3) mission-frame spawn positions [east, north, up] read from the scene's NED origins."""
    by_name = {a["name"]: a for a in scene["actors"]}
    out = []
    for u in uav_ids:
        north, east, down = (float(v) for v in by_name[u]["origin"]["xyz"].split())
        out.append([east, north, -down])
    return np.asarray(out)


def scene_with_origins(base_scene: dict, uav_ids, poses_enu, scene_id):
    """A copy of `base_scene` whose actor origins are the given mission-frame poses (NED strings)."""
    scene = copy.deepcopy(base_scene)
    scene["id"] = scene_id
    by_name = {a["name"]: a for a in scene["actors"]}
    for u, (east, north, up) in zip(uav_ids, np.asarray(poses_enu, float)):
        by_name[u]["origin"]["xyz"] = f"{float(north)!r} {float(east)!r} {float(-up)!r}"
    return scene


def launch_transit(scene: dict, uav_ids, poses_enu):
    """Minimum separation (m) of the synchronized straight transit spawn -> launch, and its length."""
    start = scene_origins(scene, uav_ids)
    end = np.asarray(poses_enu, float)
    separation = minimum_segment_separation(start[:, :2], end[:, :2])
    return dict(min_segment_m=float(separation), max_transit_m=float(np.linalg.norm(end - start, axis=1).max()),
                pairwise_launch_min_m=float(min(np.linalg.norm(end[a, :2] - end[b, :2])
                                                for a in range(len(end)) for b in range(a + 1, len(end)))))


def check_launch(scene: dict, uav_ids, poses_enu, separation_m):
    """Raise if the unfiltered launch transit would pass below the required separation."""
    report = launch_transit(scene, uav_ids, poses_enu)
    if separation_m > 0 and report["min_segment_m"] < separation_m - 1e-8:
        raise ValueError(f"LAUNCH_TRANSIT_BELOW_SEPARATION: {report['min_segment_m']:.3f} m < {separation_m:g} m; "
                         "use a scene whose spawn origins equal the launch poses")
    return report


def main():
    import argparse

    import mission_context as pm
    import survey_mission as s16

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--contract", default="W1")
    ap.add_argument("--span-m", type=float, default=450.0)
    ap.add_argument("--base-scene", type=Path, default=ROOT / pm.SCENE_CONFIG)
    ap.add_argument("--write", type=Path, help="write the scene with spawn origins at the launch poses")
    args = ap.parse_args()
    contract = s16.CONTRACTS[args.contract]("frontier_only")
    offsets = pm.SPAWN_OFFSETS_M if contract.spawn_offsets_m is None else contract.spawn_offsets_m
    ctx = pm.setup_mission(args.span_m)
    poses = launch_poses(ctx.prior, offsets, contract.spawn_chainage_m)
    base = json.loads(args.base_scene.read_text())
    print("base scene:", json.dumps(launch_transit(base, pm.UAV_IDS, poses)))
    if args.write:
        scene = scene_with_origins(base, pm.UAV_IDS, poses, f"{base['id']}-launch-{args.contract}")
        args.write.write_text(json.dumps(scene, indent=2) + "\n")
        print("written scene:", json.dumps(check_launch(scene, pm.UAV_IDS, poses, contract.joint_separation_m)))


if __name__ == "__main__":
    main()
