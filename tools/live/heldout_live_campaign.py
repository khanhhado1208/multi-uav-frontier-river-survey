"""Live held-out campaign (LIVE_HELDOUT_PROTOCOL_LH.md): the frozen configuration W1GL on reaches the water
segmenter never saw, from perturbed start poses, under the off-screen renderer, scored like the offline campaigns.

    python tools/live/heldout_live_campaign.py --out /external/live-heldout-001 \
        --worlds lapuanjoki aurajoki --draws 21 22 23 24 25            # 10 runs, one at a time (GPU)
    python tools/live/heldout_live_campaign.py ... --dry-run           # scenes, checks and commands only

Per (reach, draw): build the launch scene whose spawn origins are the draw's launch poses (so the unfiltered
spawn-to-launch transit is zero; `launch_scene_w1.check_launch` refuses anything closer than the separation),
write it next to the reach's base scene (the scene refers to its robot configuration by a relative path), then run

    local_render_run.py --world R -- survey_mission.py --world <descriptor> --contract W1GL --draw k --scene S

with a host guard (GPU >= 88 C on two samples, CPU >= 98 C for 30 s, available RAM < 2500 MiB: the same
thresholds as record_survey_demo.HostGuard). A run that ends without a mission outcome (host guard, renderer,
launcher, pre-launch admission) is invalid and is retried once; every launch is recorded. Valid runs are scored
outside the mission process with `w4_campaign.score` (certificate, observation coverage, false completion,
map IoU / recall / precision, E9 closest approach, time model) plus the live readback and endpoint fields.
Resumable: a (reach, draw) with a valid row in summary.json is skipped. `MANIFEST.json` hashes every raw file.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import launch_scene_w1 as launch  # noqa: E402
import mission_context as pm  # noqa: E402
import survey_mission as s16  # noqa: E402
from projectairsim_launch_probe import port_open  # noqa: E402

CONTRACT = "W1GL"
WORLDS = {"lapuanjoki": "configs/development/generalization_020/world.json",
          "aurajoki": "configs/development/transfer_aurajoki/world_013.json"}
CHECKPOINT_SHA16 = "05466a0ca4ed4c64"          # segformer_b4_water_ounasjoki (PERCEPTION_REALISM_RESULT_C8.md)
LIFETIME_S = 1500
GUARD_GPU_C, GUARD_CPU_C, GUARD_CPU_S, GUARD_MIN_AVAILABLE_MIB = 88.0, 98.0, 30.0, 2500.0
INVALID_DETAILS = ("prelaunch admission", "renderer not ready")


def profile_env() -> dict:
    env = dict(os.environ)
    required = ("SURVEY_MISSION_PYTHON", "SURVEY_WORKER_CMD", "SURVEY_WATER_CHECKPOINT")
    missing = [key for key in required if not env.get(key)]
    if missing:
        raise SystemExit("Set " + ", ".join(missing) + " as described in README.md")
    model = Path(env["SURVEY_WATER_CHECKPOINT"])
    for filename in ("model.safetensors", "preprocessor_config.json", "config.json"):
        if not (model / filename).is_file():
            raise SystemExit(f"Missing SegFormer asset {model / filename}. See README.md")
    return env


def checkpoint_identity(env: dict) -> dict:
    path = Path(env["SURVEY_WATER_CHECKPOINT"]) / "model.safetensors"
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    if sha[:16] != CHECKPOINT_SHA16:
        raise SystemExit(f"water checkpoint {path} has sha256 {sha[:16]}, protocol requires {CHECKPOINT_SHA16}")
    return dict(checkpoint=str(path.parent), weights_sha256_16=sha[:16])


def build_scene(world: str, draw: int) -> tuple[Path, dict]:
    """Write the launch scene for (world, draw) and return its path and the transit report."""
    spec = pm.apply_world(ROOT / WORLDS[world])
    contract = s16.apply_draw(s16.CONTRACTS[CONTRACT]("frontier_only"), draw)
    offsets = pm.SPAWN_OFFSETS_M if contract.spawn_offsets_m is None else contract.spawn_offsets_m
    poses = launch.launch_poses(pm.setup_mission(450.0).prior, offsets, contract.spawn_chainage_m)
    base = json.loads((ROOT / spec["scene_config"]).read_text())
    scene = launch.scene_with_origins(base, pm.UAV_IDS, poses, f"{base['id']}-launch-{CONTRACT}-d{draw:02d}")
    report = launch.check_launch(scene, pm.UAV_IDS, poses, contract.joint_separation_m)
    base_path = ROOT / spec["scene_config"]
    path = base_path.with_name(f"{base_path.stem}_launch_{CONTRACT}_d{draw:02d}.json")
    path.write_text(json.dumps(scene, indent=2) + "\n")
    return path, dict(report, spawn_offsets_m=list(offsets), spawn_chainage_m=contract.spawn_chainage_m)


def command(env: dict, world: str, draw: int, scene: Path, run_root: Path) -> list[str]:
    py = env["SURVEY_MISSION_PYTHON"]
    return [py, str(ROOT / "tools/map_assisted/local_render_run.py"), "--world", world,
            "--log-dir", str(run_root / "logs"), "--lifetime-s", str(LIFETIME_S), "--",
            py, str(ROOT / "tools/map_assisted/survey_mission.py"), "--world", str(ROOT / WORLDS[world]),
            "--contract", CONTRACT, "--draw", str(draw), "--scene", str(scene), "--out-root", str(run_root),
            "--water-checkpoint", env["SURVEY_WATER_CHECKPOINT"]]


def host_sample() -> dict:
    sample = dict(unix_s=time.time())
    try:
        memory = dict(line.split(":", 1) for line in Path("/proc/meminfo").read_text().splitlines())
        sample["available_mib"] = int(memory["MemAvailable"].split()[0]) / 1024
    except (OSError, ValueError, KeyError):
        pass
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,temperature.gpu", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=5).stdout.strip().split(",")
        sample["gpu_mib"], sample["gpu_c"] = float(out[0]), float(out[1])
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired):
        pass
    best = None
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            if "pkg" in (zone / "type").read_text() or "x86" in (zone / "type").read_text():
                best = max(best or 0.0, int((zone / "temp").read_text()) / 1000)
        except (OSError, ValueError):
            continue
    sample["cpu_c"] = best
    return sample


class HostGuard:
    def __init__(self):
        self.hot_gpu, self.hot_cpu_since = 0, None

    def check(self, s: dict, now: float):
        self.hot_gpu = self.hot_gpu + 1 if s.get("gpu_c", 0) >= GUARD_GPU_C else 0
        if s.get("cpu_c") is not None and s["cpu_c"] >= GUARD_CPU_C:
            self.hot_cpu_since = self.hot_cpu_since or now
        else:
            self.hot_cpu_since = None
        if self.hot_gpu >= 2:
            return f"GPU >= {GUARD_GPU_C:.0f} C on two samples"
        if self.hot_cpu_since and now - self.hot_cpu_since >= GUARD_CPU_S:
            return f"CPU >= {GUARD_CPU_C:.0f} C for {GUARD_CPU_S:.0f} s"
        if s.get("available_mib", float("inf")) < GUARD_MIN_AVAILABLE_MIB:
            return f"available RAM < {GUARD_MIN_AVAILABLE_MIB:.0f} MiB"
        return None


def launch_one(env: dict, world: str, draw: int, scene: Path, run_root: Path) -> dict:   # noqa: C901
    """Run the launcher to completion (or until the host guard interrupts it); return the launch record."""
    run_root.mkdir(parents=True, exist_ok=False)
    argv = command(env, world, draw, scene, run_root)
    (run_root / "COMMAND.json").write_text(json.dumps(argv, indent=1) + "\n")
    guard, interrupted, peak = HostGuard(), None, {}
    start = time.monotonic()
    with (run_root / "launcher.log").open("w") as log, (run_root / "host_resources.jsonl").open("w") as hosts:
        proc = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        while proc.poll() is None:
            s = host_sample()
            hosts.write(json.dumps(s) + "\n")
            hosts.flush()
            for k in ("gpu_c", "cpu_c", "gpu_mib"):
                if s.get(k) is not None:
                    peak[k] = max(peak.get(k, 0.0), s[k])
            reason = guard.check(s, time.monotonic())
            if reason and interrupted is None:
                interrupted = reason
                os.killpg(proc.pid, signal.SIGINT)       # the launcher's finally: stop_owned(worker, renderer)
            time.sleep(5)
    world_name = json.loads((ROOT / WORLDS[world]).read_text())["name"].split("_")[0]
    dirs = sorted((run_root / world_name).glob("frontier_only_*")) if (run_root / world_name).exists() else []
    record = dict(world=world, draw=draw, scene=str(scene.relative_to(ROOT)), launcher_exit=proc.returncode,
                  wall_s=round(time.monotonic() - start, 1), host_peak=peak, interrupted=interrupted,
                  run_dir=str(dirs[-1]) if dirs else None)
    if not dirs or not (dirs[-1] / "result.json").exists():
        record.update(valid=False, reason=interrupted or "no run directory or result.json (launcher failure)")
        return record
    result = json.loads((dirs[-1] / "result.json").read_text())
    detail = str(result.get("detail", "") or result.get("error", ""))
    # a mission outcome needs a started mission: a failure before the first step (backend start, renderer,
    # pre-launch admission) is a launcher failure, invalid and retried once
    started = "steps" in result
    invalid = bool(interrupted) or not started or (result.get("status") == "EXECUTION_FAILURE"
                                                   and any(d in detail for d in INVALID_DETAILS))
    record.update(valid=not invalid, status=result.get("status"), detail=detail or None,
                  reason=(interrupted or detail or "mission never started") if invalid else None)
    return record


def score(record: dict) -> dict:
    """Evaluator-side scoring of a valid run (separate process from the mission; truth is loaded here only)."""
    import w4_campaign as w4

    run_dir = Path(record["run_dir"])
    row = w4.score(run_dir, record["world"])
    result = json.loads((run_dir / "result.json").read_text())
    js = result.get("joint_safety", {})
    row.update(world=record["world"], arm=CONTRACT, stratum="live", draw=record["draw"], run_dir=str(run_dir),
               max_readback_error_m=js.get("max_readback_error_m"),
               min_measured_endpoint_m=js.get("min_measured_endpoint_m"),
               perception_identity=result.get("perception_identity"), wall_seconds=result.get("wall_seconds"),
               host_peak=record["host_peak"])
    return row


def manifest(out: Path) -> None:
    files = sorted(p for p in out.rglob("*") if p.is_file() and p.name != "MANIFEST.json")
    (out / "MANIFEST.json").write_text(json.dumps(dict(
        protocol="docs/research/survey/LIVE_HELDOUT_PROTOCOL_LH.md", contract=CONTRACT,
        sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}), indent=1) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True, help="raw-output root outside the repository")
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS), choices=list(WORLDS))
    ap.add_argument("--draws", nargs="+", type=int, default=[21, 22, 23, 24, 25])
    ap.add_argument("--max-launches", type=int, default=12)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    if args.out.resolve().is_relative_to(ROOT):
        raise SystemExit("--out must be outside the repository")
    env = profile_env()
    from local_render_run import PACKAGES
    for world in args.worlds:
        binary = PACKAGES[world] / "HadoRiverPilot006/Binaries/Linux/HadoRiverPilot006"
        if not os.access(binary, os.X_OK):
            raise SystemExit(f"Missing executable {binary}. Check HADO_PACKAGE_ROOT in README.md")
    identity = checkpoint_identity(env)
    plan = []
    for world in args.worlds:
        for draw in args.draws:
            scene, report = build_scene(world, draw)
            plan.append(dict(world=world, draw=draw, scene=str(scene.relative_to(ROOT)), launch=report))
    if args.dry_run:
        print(json.dumps(dict(checkpoint=identity, ports_free=not any(port_open(q) for q in (8989, 8990)),
                              host=host_sample(), plan=plan), indent=1))
        print("example command:", " ".join(command(env, plan[0]["world"], plan[0]["draw"],
                                                   ROOT / plan[0]["scene"], args.out / "example")))
        return
    args.out.mkdir(parents=True, exist_ok=True)
    summary_path, launches_path = args.out / "summary.json", args.out / "launches.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else []
    launches = json.loads(launches_path.read_text()) if launches_path.exists() else []
    done = {(r["world"], r["draw"]) for r in summary}
    for item in plan:
        key = (item["world"], item["draw"])
        if key in done:
            continue
        for attempt in (1, 2):
            if len(launches) >= args.max_launches:
                print("launch budget exhausted", flush=True)
                manifest(args.out)
                return
            run_root = args.out / f"{item['world']}_{CONTRACT}_live_d{item['draw']:02d}_l{len(launches) + 1:02d}"
            record = launch_one(env, item["world"], item["draw"], ROOT / item["scene"], run_root)
            record.update(attempt=attempt, launch=item["launch"])
            launches.append(record)
            launches_path.write_text(json.dumps(launches, indent=1) + "\n")
            print(json.dumps({k: record[k] for k in ("world", "draw", "attempt", "valid", "status", "reason")
                              if k in record}), flush=True)
            if record["valid"]:
                try:
                    row = score(record)
                except Exception as error:  # noqa: BLE001 -- a scoring defect must not end the campaign
                    row = dict(world=item["world"], arm=CONTRACT, stratum="live", draw=item["draw"],
                               run_dir=record["run_dir"], scoring_error=f"{type(error).__name__}: {error}")
                summary.append(row)
                summary_path.write_text(json.dumps(summary, indent=1) + "\n")
                print(json.dumps({k: row.get(k) for k in ("status", "complete", "observation_coverage", "map_iou",
                                                          "fleet_distance_m", "captures", "min_segment_m",
                                                          "max_readback_error_m", "scoring_error")}), flush=True)
                break
            time.sleep(20)     # let the renderer's ports and GPU memory free before a retry
    manifest(args.out)
    print("done", flush=True)


if __name__ == "__main__":
    main()
