"""Run one bounded Unreal action, recording resources and owning its children.

Stop this process group if host available RAM falls below 768 MiB. This is a
resource guard, not a scientific acceptance threshold. Never stop other apps.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

from projectairsim_owned_smoke import stop_owned

ROOT = Path(__file__).resolve().parents[1]
UE = Path(os.environ.get("UE_ROOT",str(Path.home() / "opt/UnrealEngine-5.2.1")))
PROJECTS = ROOT / ".cache/survey/unreal-capture-004"
PILOT = ROOT / ".cache/survey/ounasjoki-pilot-006/HadoRiverPilot006"
PILOT_SCRIPTS = {
    "pilot-author006": "unreal_pilot_author_006.py",
    "pilot-scene006": "unreal_pilot_scene_006.py",
    "pilot-geometry006": "unreal_pilot_geometry_006.py",
    "pilot-render-diagnostic006": "unreal_pilot_render_diagnostic_006.py",
    "pilot-compile-assets006": "unreal_pilot_compile_assets_006.py",
    "pilot-foliage-inspect006": "unreal_pilot_foliage_inspect_006.py",
    "pilot-foliage-repair006": "unreal_pilot_foliage_repair_006.py",
    "pilot-foliage-material006": "unreal_pilot_foliage_material_006.py",
    "pilot-material-audit006": "unreal_pilot_material_audit_006.py",
    "pilot-lighting006": "unreal_pilot_lighting_006.py",
    "pilot-foliage-orientation006": "unreal_pilot_foliage_orientation_006.py",
    "pilot-pixel-geometry006": "unreal_pilot_pixel_geometry_006.py",
    "pilot-collision-sides006": "unreal_pilot_collision_sides_006.py",
    "pilot-water-resolution006": "unreal_pilot_water_resolution_006.py",
    "pilot-rocks006": "unreal_pilot_rocks_006.py",
    "pilot-water-mesh006": "unreal_pilot_water_mesh_006.py",
    "pilot-water-mask006": "unreal_pilot_water_mask_006.py",
    "pilot-water-functions006": "unreal_pilot_water_functions_006.py",
    "pilot-water-bounds006": "unreal_pilot_water_bounds_006.py",
    "pilot-bed-study006": "unreal_pilot_bed_study_006.py",
    "pilot-static-audit006": "unreal_pilot_static_audit_006.py",
    "pilot-render-geometry006": "unreal_pilot_render_geometry_006.py",
}


def command_for(action, output):
    """Pin the editor, projects and single-worker build; no version fallback."""
    if action in PILOT_SCRIPTS:
        return [
            str(UE / "Engine/Binaries/Linux/UnrealEditor"),
            str(PILOT / "HadoRiverPilot006.uproject"),
            "/Engine/Maps/Entry",
            "-ExecCmds=py " + str(output / "script.py") + ",QUIT_EDITOR",
            "-RenderOffScreen",
            "-nullrhi"
            if action in ("pilot-water-mesh006", "pilot-water-functions006")
            else "-vulkan",
            "-unattended",
            "-nosound",
            "-stdout",
            f"-abslog={output / 'unreal.log'}",
        ]
    if action == "build-pilot006":
        project = PILOT / "HadoRiverPilot006.uproject"
        return [
            str(UE / "Engine/Build/BatchFiles/Linux/Build.sh"),
            "HadoRiverPilot006Editor",
            "Linux",
            "Development",
            "-Project=" + str(project),
            "-MaxParallelActions=1",
            "-NoHotReload",
            "-NoEngineChanges",
        ]
    if action == "blocks-geometry-editor":
        return [
            str(UE / "Engine/Binaries/Linux/UnrealEditor"),
            str(PROJECTS / "official/HadoCaptureOfficial/HadoCaptureOfficial.uproject"),
            "/Game/BlocksMap",
            "-ExecCmds=py "
            + str(ROOT / "tools/unreal_blocks_geometry_005.py")
            + ",QUIT_EDITOR",
            "-RenderOffScreen",
            "-vulkan",
            "-unattended",
            "-nosound",
            "-stdout",
            f"-abslog={output / 'unreal.log'}",
        ]
    if action == "blocks-geometry":
        return [
            str(UE / "Engine/Binaries/Linux/UnrealEditor-Cmd"),
            str(PROJECTS / "official/HadoCaptureOfficial/HadoCaptureOfficial.uproject"),
            "-run=pythonscript",
            "-script=" + str(ROOT / "tools/unreal_blocks_geometry_005.py"),
            "-NullRHI",
            "-unattended",
            "-nosound",
            "-stdout",
            f"-abslog={output / 'unreal.log'}",
        ]
    if action in ("package-diagnostic", "package-pilot006"):
        pilot = action == "package-pilot006"
        project = (
            PILOT / "HadoRiverPilot006.uproject"
            if pilot
            else PROJECTS
            / "diagnostic/HadoCaptureDiagnostic/HadoCaptureDiagnostic.uproject"
        )
        return [
            str(UE / "Engine/Build/BatchFiles/RunUAT.sh"),
            "BuildCookRun",
            "-project=" + str(project),
            "-nop4",
            "-platform=Linux",
            "-clientconfig=Development",
            "-build",
            "-cook",
            *(["-iterativecooking"] if pilot else []),
            "-stage",
            "-pak",
            "-archive",
            "-archivedirectory="
            + str(
                PILOT.parent / "packaged-pilot-006"
                if pilot
                else PROJECTS / "packaged-diagnostic-005"
            ),
            "-map=" + ("OunasjokiPilot006" if pilot else "BlocksMap"),
            "-unattended",
            "-utf8output",
            "-nocompileeditor",
            "-ubtargs=-MaxParallelActions=1",
        ]
    if action == "editor-readiness" or action.startswith("load-"):
        if action == "editor-readiness":
            project = (
                PROJECTS / "editor/HadoEditorReadiness/HadoEditorReadiness.uproject"
            )
        else:
            variant = action.removeprefix("load-")
            name = "HadoCapture" + variant.capitalize()
            project = PROJECTS / variant / name / (name + ".uproject")
        return [
            str(UE / "Engine/Binaries/Linux/UnrealEditor"),
            str(project),
            "-RenderOffScreen",
            "-vulkan",
            "-unattended",
            "-nosound",
            "-nosplash",
            "-stdout",
            "-ExecCmds=QUIT_EDITOR",
            f"-abslog={output / 'unreal.log'}",
        ]
    variant = action.removeprefix("build-")
    name = "HadoCapture" + variant.capitalize()
    project = PROJECTS / variant / name / (name + ".uproject")
    return [
        str(UE / "Engine/Build/BatchFiles/Linux/Build.sh"),
        name + "Editor",
        "Linux",
        "Development",
        "-Project=" + str(project),
        "-MaxParallelActions=1",
        "-NoHotReload",
        "-NoEngineChanges",
    ]


def run(action, output, maximum_seconds):
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(Path(__file__), output / "supervisor.py")
    argv = command_for(action, output)
    env = dict(os.environ)
    env.update(
        UE_ROOT=str(UE),
        VK_ICD_FILENAMES="/usr/share/vulkan/icd.d/nvidia_icd.json",
        __NV_PRIME_RENDER_OFFLOAD="1",
        __GLX_VENDOR_LIBRARY_NAME="nvidia",
    )
    if action.startswith("blocks-geometry"):
        env["HADO_BLOCKS_GEOMETRY_OUTPUT"] = str(output.parent)
        shutil.copyfile(
            ROOT / "tools/unreal_blocks_geometry_005.py", output / "script.py"
        )
    if action in PILOT_SCRIPTS:
        env["HADO_PILOT_AUTHOR_OUTPUT"] = str(output)
        shutil.copyfile(
            ROOT / "tools" / PILOT_SCRIPTS[action],
            output / "script.py",
        )
    report = {"action": action, "argv": argv, "status": "NOT_RUN", "samples": []}
    proc = None
    start = time.monotonic()
    try:
        with (output / "console.log").open("w") as log:
            proc = subprocess.Popen(
                ["/usr/bin/time", "-v", *argv],
                cwd=ROOT,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            report["owned_process_group"] = proc.pid
            while proc.poll() is None:
                mem = dict(
                    (line.split(":")[0], int(line.split()[1]))
                    for line in Path("/proc/meminfo").read_text().splitlines()
                )
                groups = subprocess.run(
                    ["ps", "-eo", "pgid=,rss="],
                    capture_output=True,
                    text=True,
                    check=True,
                ).stdout.splitlines()
                rss = sum(
                    int(row.split()[1])
                    for row in groups
                    if row.split() and int(row.split()[0]) == proc.pid
                )
                gpu = None
                gpu_note = "NOT_SAMPLED_CPU_BUILD"
                if not action.startswith("build-"):
                    try:
                        gpu = subprocess.run(
                            [
                                "nvidia-smi",
                                "--query-gpu=memory.used,utilization.gpu",
                                "--format=csv,noheader,nounits",
                            ],
                            capture_output=True,
                            text=True,
                            timeout=5,
                        )
                        gpu_note = gpu.stdout.strip()
                    except (OSError, subprocess.TimeoutExpired) as error:
                        # A resource sampler is not a graphics readiness gate.
                        # Preserve the missing sample; keep RAM/time supervision.
                        gpu_note = "SAMPLING_UNAVAILABLE: " + str(error)
                report["samples"].append(
                    {
                        "wall_seconds": time.monotonic() - start,
                        "owned_group_rss_kib": rss,
                        "host_available_kib": mem["MemAvailable"],
                        "gpu_memory_mib_and_utilization_percent": gpu_note,
                        "gpu_query_exit": gpu.returncode if gpu else None,
                    }
                )
                if mem["MemAvailable"] < 768 * 1024:
                    report["status"] = "STOPPED_MEMORY_GUARD"
                    break
                if time.monotonic() - start > maximum_seconds:
                    report["status"] = "STOPPED_TIME_BUDGET"
                    break
                time.sleep(2)
            if proc.poll() is not None:
                report.update(status="PROCESS_EXITED", exit_code=proc.returncode)
                if (output / "failure.json").exists():
                    report["status"] = "ACTION_SCRIPT_FAILED"
    except (OSError, subprocess.TimeoutExpired) as error:
        report.update(status="ACTION_MONITOR_FAILED", error=str(error))
    finally:
        stop_owned(proc)
        report["wall_seconds"] = time.monotonic() - start
        (output / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "samples"}, indent=2))
    return (
        0
        if report.get("exit_code") == 0 and report["status"] == "PROCESS_EXITED"
        else 2
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--action",
        choices=(
            "editor-readiness",
            "build-official",
            "build-diagnostic",
            "load-official",
            "load-diagnostic",
            "package-diagnostic",
            "package-pilot006",
            "blocks-geometry",
            "blocks-geometry-editor",
            "build-pilot006",
            "pilot-author006",
            "pilot-scene006",
            "pilot-geometry006",
            "pilot-render-diagnostic006",
            "pilot-compile-assets006",
            "pilot-foliage-inspect006",
            "pilot-foliage-repair006",
            "pilot-foliage-material006",
            "pilot-material-audit006",
            "pilot-lighting006",
            "pilot-foliage-orientation006",
            "pilot-pixel-geometry006",
            "pilot-collision-sides006",
            "pilot-water-resolution006",
            "pilot-rocks006",
            "pilot-water-mesh006",
            "pilot-water-mask006",
            "pilot-water-functions006",
            "pilot-water-bounds006",
            "pilot-bed-study006",
            "pilot-static-audit006",
            "pilot-render-geometry006",
        ),
        required=True,
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--maximum-seconds", type=int, default=900)
    args = parser.parse_args()
    raise SystemExit(run(args.action, args.output, args.maximum_seconds))
