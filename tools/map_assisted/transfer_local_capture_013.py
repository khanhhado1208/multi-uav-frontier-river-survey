"""Local renderer runs on the packaged Aurajoki transfer world (no perception).

Two modes, both engineering or evaluator-only (HELD_OUT_TRANSFER_PROTOCOL.md
sections 5 and 8):

  engineering  mission scene, three UAVs: engine up and port open (G1),
               640x360 RGB + depth at spawn (G2), commanded poses read back
               within 1 m at spawn, mid-span and recovery (G3), spawn on the
               prior start (G4), no geometry within 2 m of any camera (G5).
               Frames are kept as engineering evidence; no model runs.
  footprint    evaluator overview, one UAV at 260 m, hado.WaterMaskDiagnostic 3
               (P_TASK), 6x6 tiles at the Ounasjoki plan's 378 m spacing over
               the whole domain, two renderer lifetimes; then the unchanged
               measure_corridor_footprint_007.run() with task support.

Process ownership, port checks and the memory guard follow
tools/projectairsim_qualifier_owned_007.py.

A world other than Aurajoki is selected with HADO_WORLD_BUILD_PROFILE=<json>
(names and paths only; the procedure is unchanged).
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src"))
from projectairsim_launch_probe import port_open  # noqa: E402
from projectairsim_owned_smoke import sample_resources, stop_owned  # noqa: E402

PACKAGE = Path(".cache/survey/transfer-aurajoki-013/"
               "packaged-transfer-013/Linux")
OUT = ROOT / "results/analysis/TRANSFER-AURAJOKI"
CONFIGS = ROOT / "configs/development/transfer_aurajoki"
WORLD = CONFIGS / "world_013.json"
FLAGS = ("hado.CaptureImmediate 1,foliage.ForceLOD 0,r.AllowOcclusionQueries 0,"
         "r.Water.WaterMesh.LODScaleBias 31,r.Water.WaterMesh.LODMorphEnabled 0,"
         "r.Water.FreezeWaves 1,r.Test.FreezeTemporalSequences 1")
SCENE_FILE = "transfer_3_013.json"
EVALUATOR_SCENE_FILE = "transfer_evaluator_013.json"
EVALUATOR_SCENE_ID = "HADOtransferAurajoki013Evaluator"
WORLD_LABEL = "the Aurajoki transfer world"
if os.environ.get("HADO_WORLD_BUILD_PROFILE"):
    _profile = json.loads(Path(os.environ["HADO_WORLD_BUILD_PROFILE"]).read_text())
    PACKAGE = Path(_profile["workspace"]) / _profile["package_dir"] / "Linux"
    OUT = ROOT / _profile["out"]
    CONFIGS = ROOT / _profile["configs"]
    WORLD = ROOT / _profile["world"]
    SCENE_FILE = _profile["scene_file"]
    EVALUATOR_SCENE_FILE = _profile["evaluator_scene_file"]
    EVALUATOR_SCENE_ID = _profile["evaluator_scene_id"]
    WORLD_LABEL = _profile["label"]
TILE_SPACING_M = 378.0
TILE_ALTITUDE_M = 260.0
LIFETIME_S = 900


def evaluator_plan() -> dict:
    inputs = json.loads((OUT / "inputs_01/inputs.json").read_text())
    b = inputs["bounds_epsg3067"]
    half = (b[2] - b[0]) / 2
    n = int(np.ceil(2 * half / TILE_SPACING_M))
    centres = (np.arange(n) - (n - 1) / 2) * TILE_SPACING_M
    tiles = [dict(name=f"tile_{i:02d}_{j:02d}", position=[float(x), float(y), TILE_ALTITUDE_M])
             for j, y in enumerate(centres) for i, x in enumerate(centres)]
    return dict(
        status="FROZEN_EVALUATOR_ONLY_TILED_FOOTPRINT_PLAN",
        purpose=f"P_TASK native mask for {WORLD_LABEL}, not mission sensing",
        camera=dict(width_px=1024, height_px=1024, fx=512.0, fy=512.0, cx=511.5, cy=511.5),
        altitude_hado_m=TILE_ALTITUDE_M,
        tile_centers_hado_m=tiles,
        domain_hado_bounds_m=[-half, -half, half, half],
        modes=[3], lifetimes=2, nominal_pixel_size_m=0.5078125,
        mask_definition={"3": "P_TASK native water above Landscape without procedural foliage and rocks"},
        controller_access=False, model_inferences=0,
    )


def write_evaluator_scene(plan: dict) -> Path:
    scene = json.loads((CONFIGS / SCENE_FILE).read_text())
    base = json.loads((ROOT / "configs/development/camera/corridor_evaluator_007.json").read_text())
    base["id"] = EVALUATOR_SCENE_ID
    base["home-geo-point"] = scene["home-geo-point"]
    x, y, z = plan["tile_centers_hado_m"][0]["position"]
    base["actors"][0]["origin"]["xyz"] = f"{y} {x} {-z}"
    shutil.copyfile(ROOT / "configs/development/camera/robot_evaluator_overview_006.json",
                    CONFIGS / "robot_evaluator_overview_006.json")
    path = CONFIGS / EVALUATOR_SCENE_FILE
    path.write_text(json.dumps(base, indent=2) + "\n")
    return path


# ------------------------------------------------------------------ workers
def worker_engineering(out: Path) -> int:
    sys.path.insert(0, str(ROOT / "tools/map_assisted"))
    import mission_context as pm
    from semantic_uav_coverage.backend_contract import ResourceLedger
    from semantic_uav_coverage.observations import CameraExtrinsics, CameraIntrinsics
    from semantic_uav_coverage.projectairsim_render_settled import ProjectAirSimRenderSettledBackend

    world = pm.apply_world(WORLD)
    ctx = pm.setup_mission(450.0)
    calib = json.loads(pm.CAMERA_PATH.read_text())
    intr = CameraIntrinsics(**calib["intrinsics"])
    extr = CameraExtrinsics(calib["rotation_body_from_camera"], calib["translation_body_from_camera_m"])
    out.mkdir(parents=True, exist_ok=False)
    report = dict(status="RUNNING", world=world, checks={}, views=[])
    backend = None
    try:
        backend = ProjectAirSimRenderSettledBackend(
            ROOT / pm.SCENE_CONFIG, pm.UAV_IDS, intr, extr,
            native_log_path=os.environ["HADO_OWNED_NATIVE_LOG"])
        backend.ledger = ResourceLedger(10000, 64, 0)
        backend.start()
        prior = ctx.prior
        start = np.asarray(prior.vertices_xy_m[0])
        spawn = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
        report["checks"]["G4_spawn_to_prior_start_m"] = float(
            np.linalg.norm(spawn["quadrotor1"][:2] - start))
        stops = {"spawn": 0.0, "mid_span": 225.0, "recovery": float(prior.length_m)}
        worst_pose, min_depth, shapes = 0.0, np.inf, set()
        for name, s in stops.items():
            centre = prior.point_at_s(s)
            normal = prior.normal_at_s(s)
            targets = {u: np.array([*(centre + off * normal), prior.altitude_m])
                       for u, off in zip(pm.UAV_IDS, pm.SPAWN_OFFSETS_M)}
            backend.command_targets(targets, increment_m=10.0)
            measured = {u: np.asarray(p, float) for u, p in backend.measured_state().items()}
            err = max(float(np.linalg.norm(measured[u] - targets[u])) for u in pm.UAV_IDS)
            worst_pose = max(worst_pose, err)
            for item in backend.acquire(measured):
                uav = item.rgb.uav_id
                stem = f"{name}_{uav}"
                Image.fromarray(item.rgb.image).save(out / f"{stem}_rgb.png")
                np.save(out / f"{stem}_depth_m.npy", item.depth_m)
                depth = np.asarray(item.depth_m, float)
                finite = depth[np.isfinite(depth)]
                shapes.add((tuple(item.rgb.image.shape), tuple(depth.shape)))
                min_depth = min(min_depth, float(finite.min()) if finite.size else -1.0)
                report["views"].append(dict(
                    stop=name, uav=uav, s_m=s, pose_error_m=float(np.linalg.norm(measured[uav] - targets[uav])),
                    receipt=dataclasses.asdict(item.receipt),
                    depth_min_m=float(finite.min()) if finite.size else None,
                    depth_median_m=float(np.median(finite)) if finite.size else None,
                    finite_fraction=float(finite.size / depth.size),
                    rgb_sha256=hashlib.sha256(item.rgb.image.tobytes()).hexdigest()))
        report["checks"].update(
            G2_shapes=sorted(map(list, shapes)),
            G2_ok=shapes == {((360, 640, 3), (360, 640))},
            G3_worst_pose_error_m=worst_pose, G3_ok=worst_pose <= 1.0,
            G4_ok=report["checks"]["G4_spawn_to_prior_start_m"] <= 5.0,
            G5_min_depth_m=min_depth, G5_ok=min_depth >= 2.0,
        )
        ok = all(v for k, v in report["checks"].items() if k.endswith("_ok"))
        report["status"] = "ENGINEERING_CHECKS_PASS" if ok else "ENGINEERING_CHECKS_FAIL"
    except Exception as error:  # noqa: BLE001 -- recorded
        import traceback
        report.update(status="FAIL_CLOSED", error=str(error), traceback=traceback.format_exc())
    finally:
        if backend is not None:
            backend.stop()
        (out / "result.json").write_text(json.dumps(report, indent=2))
    print(report["status"])
    return 0 if report["status"] == "ENGINEERING_CHECKS_PASS" else 2


def worker_footprint(out: Path) -> int:
    from semantic_uav_coverage.backend_contract import ResourceLedger
    from semantic_uav_coverage.observations import CameraExtrinsics, CameraIntrinsics
    from semantic_uav_coverage.projectairsim_render_settled import ProjectAirSimRenderSettledBackend

    out.mkdir(parents=True, exist_ok=False)
    plan = json.loads((OUT / "evaluator_layout/footprint_plan_01.json").read_text())
    calib = json.loads((ROOT / "configs/development/camera/camera_native_005.json").read_text())
    calib["intrinsics"] = dict(width_px=1024, height_px=1024, fx=512.0, fy=512.0, cx=511.5, cy=511.5)
    (out / "evaluator_camera.json").write_text(json.dumps(calib, indent=2))
    report = dict(status="NOT_RUN", observations=[], controller_access=False, inferences=0)
    backend = None
    try:
        backend = ProjectAirSimRenderSettledBackend(
            CONFIGS / EVALUATOR_SCENE_FILE, ("quadrotor0",),
            CameraIntrinsics(**calib["intrinsics"]),
            CameraExtrinsics(calib["rotation_body_from_camera"], calib["translation_body_from_camera_m"]),
            native_log_path=os.environ["HADO_OWNED_NATIVE_LOG"])
        backend.ledger = ResourceLedger(100000, 64, 0)
        backend.start()
        for view in plan["tile_centers_hado_m"]:
            positions = {"quadrotor0": view["position"]}
            backend.command_targets(positions, increment_m=7)
            item = backend.acquire(positions)[0]
            stem = view["name"]
            rgb = item.rgb.image
            np.save(out / (stem + "_depth_m.npy"), item.depth_m)
            Image.fromarray(rgb).save(out / (stem + "_rgb.png"))
            row = dict(stem=stem, receipt=dataclasses.asdict(item.receipt),
                       body_position_hado_m=item.rgb.state.position_world_m.tolist(),
                       body_rotation=item.rgb.state.rotation_world_from_body.tolist())
            (out / (stem + "_capture.json")).write_text(json.dumps(row, indent=2))
            report["observations"].append(row)
            if not np.all(rgb == rgb[:, :, :1]) or not np.isin(rgb, [0, 255]).all():
                raise RuntimeError("Invalid binary rendered-water mask")
        report["status"] = "EVALUATOR_OVERVIEW_ACQUIRED"
    except Exception as error:  # noqa: BLE001 -- recorded
        import traceback
        report.update(status="FAIL_CLOSED", error=str(error), traceback=traceback.format_exc())
    finally:
        if backend is not None:
            backend.stop()
        (out / "result.json").write_text(json.dumps(report, indent=2))
    print(report["status"])
    return 0 if report["status"] == "EVALUATOR_OVERVIEW_ACQUIRED" else 2


# ------------------------------------------------------------------ supervisor
def supervise(mode: str, output: Path, lifetimes: int, mask_mode: int) -> int:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ)
    env.update(PYTHONPATH=str(ROOT / "src") + os.pathsep + str(ROOT),
               VK_ICD_FILENAMES="/usr/share/vulkan/icd.d/nvidia_icd.json",
               __NV_PRIME_RENDER_OFFLOAD="1", __GLX_VENDOR_LIBRARY_NAME="nvidia")
    binary = PACKAGE / "HadoRiverPilot006/Binaries/Linux/HadoRiverPilot006"
    report = dict(mode=mode, binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                  flags=FLAGS + f",hado.WaterMaskDiagnostic {mask_mode}", attempts=[])
    status = 0
    for index in range(lifetimes):
        if any(port_open(p) for p in (8989, 8990)):
            report["status"] = "PORT_BUSY"
            status = 2
            break
        phase = output / f"process_{index:02d}"
        phase.mkdir()
        attempt = dict(index=index, resource_samples=[])
        report["attempts"].append(attempt)
        renderer = worker = None
        start = time.monotonic()
        try:
            with (phase / "renderer.log").open("w") as rlog, (phase / "worker.log").open("w") as wlog:
                argv = [str(binary), "HadoRiverPilot006", "-ExecCmds=" + report["flags"],
                        "-RenderOffScreen", "-vulkan", "-unattended", "-nosound", "-stdout",
                        "-abslog=" + str(phase / "unreal.log")]
                renderer = subprocess.Popen(argv, cwd=PACKAGE, env=env, stdout=rlog,
                                            stderr=subprocess.STDOUT, start_new_session=True)
                native = phase / "unreal.log"
                while True:
                    sample = sample_resources(renderer, worker)
                    attempt["resource_samples"].append(sample)
                    if sample["host_available_kib"] < 768 * 1024:
                        raise RuntimeError("Owned memory guard")
                    if renderer.poll() is not None:
                        raise RuntimeError("Renderer exited " + str(renderer.returncode))
                    if time.monotonic() - start > LIFETIME_S:
                        raise TimeoutError("lifetime budget")
                    ready = native.exists() and "Engine is initialized." in native.read_text(errors="replace")
                    if worker is None and ready and port_open(8990):
                        attempt["G1_engine_ready_seconds"] = time.monotonic() - start
                        worker = subprocess.Popen(
                            [sys.executable, __file__, "--worker", mode, "--output", str(phase / "sensors")],
                            cwd=ROOT, env={**env, "HADO_OWNED_NATIVE_LOG": str(native)},
                            stdout=wlog, stderr=subprocess.STDOUT, start_new_session=True)
                    if worker is not None and worker.poll() is not None:
                        attempt["worker_exit"] = worker.returncode
                        if worker.returncode:
                            raise RuntimeError("worker failed")
                        break
                    time.sleep(1)
            attempt["status"] = "COMPLETE"
        except Exception as error:  # noqa: BLE001 -- recorded
            attempt.update(status="FAILED", error=str(error))
            status = 2
        finally:
            stop_owned(worker)
            stop_owned(renderer)
            attempt["wall_seconds"] = time.monotonic() - start
            server_log = PACKAGE / "projectairsim_server.log"
            if server_log.exists():
                shutil.copyfile(server_log, phase / "server.log")
            (output / "result.json").write_text(json.dumps(report, indent=2))
        if status:
            break
    samples = [s for a in report["attempts"] for s in a["resource_samples"]]
    report["peak_owned_rss_mib"] = max((s["owned_group_rss_kib"] / 1024 for s in samples), default=None)
    report["status"] = report.get("status") or ("COMPLETE" if status == 0 else "FAILED")
    (output / "result.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "attempts"}, indent=1))
    return status


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", nargs="?", choices=("engineering", "footprint", "measure"))
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--worker", choices=("engineering", "footprint"))
    args = p.parse_args()
    if args.worker == "engineering":
        return worker_engineering(args.output)
    if args.worker == "footprint":
        return worker_footprint(args.output)
    if args.mode == "engineering":
        return supervise("engineering", args.output, 1, 0)
    if args.mode == "footprint":
        layout = OUT / "evaluator_layout"
        layout.mkdir(exist_ok=True)
        plan = evaluator_plan()
        (layout / "footprint_plan_01.json").write_text(json.dumps(plan, indent=2) + "\n")
        link = layout / "candidate_inputs_01"
        if not link.exists():
            link.symlink_to(Path("..") / "inputs_01")
        write_evaluator_scene(plan)
        return supervise("footprint", args.output, 2, 3)
    if args.mode == "measure":
        import measure_corridor_footprint_007 as measure
        measure.DATA = OUT / "evaluator_layout"
        measure.run(Path(args.output).parent / "p_task_capture_01/process_00/sensors",
                    args.output, task_support=True)
        return 0
    p.error("mode required")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
