"""Run one worker against a locally launched packaged world (owned processes).

    See tools/live/heldout_live_campaign.py for launch arguments.

The renderer runs with the same console flags as the Roihu scripts; the
worker receives SURVEY_RENDERER_LOG and HADO_OWNED_NATIVE_LOG.
Memory guard and ownership follow projectairsim_qualifier_owned_007.py.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from projectairsim_launch_probe import port_open  # noqa: E402
from projectairsim_owned_smoke import sample_resources, stop_owned  # noqa: E402

# HADO_PACKAGE_ROOT overrides the
# validated workstation's package root.
MAIN = Path(os.environ.get("HADO_PACKAGE_ROOT", ".cache/survey"))
PACKAGES = {
    "ounasjoki": MAIN / "corridor-candidate-007/packaged-candidate-007/Linux",
    "aurajoki": MAIN / "transfer-aurajoki-013/packaged-transfer-013/Linux",
    "oulankajoki": MAIN / "generalization-018/packaged-generalization-018/Linux",
    "lapuanjoki": MAIN / "generalization-020-pass2/packaged/Linux",
}
FLAGS = ("hado.CaptureImmediate 1,foliage.ForceLOD 0,r.AllowOcclusionQueries 0,"
         "r.Water.WaterMesh.LODScaleBias 31,r.Water.WaterMesh.LODMorphEnabled 0,"
         "r.Water.FreezeWaves 1,r.Test.FreezeTemporalSequences 1")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--world", choices=sorted(PACKAGES), required=True)
    p.add_argument("--log-dir", type=Path, required=True)
    p.add_argument("--lifetime-s", type=int, default=3000)
    p.add_argument("worker", nargs=argparse.REMAINDER)
    args = p.parse_args()
    worker_argv = args.worker[1:] if args.worker[:1] == ["--"] else args.worker
    args.log_dir.mkdir(parents=True, exist_ok=True)
    if any(port_open(q) for q in (8989, 8990)):
        raise SystemExit("port busy: another simulator owns 8989/8990")
    package = PACKAGES[args.world]
    native = (args.log_dir / "unreal.log").resolve()
    env = dict(os.environ, VK_ICD_FILENAMES=os.environ.get("HADO_VK_ICD", "/usr/share/vulkan/icd.d/nvidia_icd.json"),
               __NV_PRIME_RENDER_OFFLOAD="1", __GLX_VENDOR_LIBRARY_NAME="nvidia")
    renderer = worker = None
    start = time.monotonic()
    status = 2
    try:
        with (args.log_dir / "renderer.log").open("w") as rlog:
            renderer = subprocess.Popen(
                [str(package / "HadoRiverPilot006/Binaries/Linux/HadoRiverPilot006"), "HadoRiverPilot006",
                 "-ExecCmds=" + FLAGS, "-RenderOffScreen", "-vulkan", "-unattended", "-nosound",
                 "-stdout", f"-abslog={native}"],
                cwd=package, env=env, stdout=rlog, stderr=subprocess.STDOUT, start_new_session=True)
            while not (native.exists() and "Engine is initialized." in native.read_text(errors="replace")
                       and port_open(8990)):
                if renderer.poll() is not None:
                    raise RuntimeError(f"renderer exited {renderer.returncode}")
                if time.monotonic() - start > 600:
                    raise TimeoutError("renderer not ready")
                time.sleep(1)
            wenv = dict(env, SURVEY_RENDERER_LOG=str(native), HADO_OWNED_NATIVE_LOG=str(native),
                        PYTHONPATH=str(ROOT / "src") + os.pathsep + str(ROOT))
            with (args.log_dir / "worker.log").open("w") as wlog:
                worker = subprocess.Popen(worker_argv, cwd=ROOT, env=wenv, stdout=wlog,
                                          stderr=subprocess.STDOUT, start_new_session=True)
                while worker.poll() is None:
                    sample = sample_resources(renderer, worker)
                    if sample["host_available_kib"] < 768 * 1024:
                        raise RuntimeError("owned memory guard")
                    if renderer.poll() is not None:
                        raise RuntimeError(f"renderer exited {renderer.returncode}")
                    if time.monotonic() - start > args.lifetime_s:
                        raise TimeoutError("lifetime budget")
                    time.sleep(2)
                status = worker.returncode
    except Exception as error:  # noqa: BLE001 -- reported
        print("ABORT:", error)
    finally:
        stop_owned(worker)
        stop_owned(renderer)
    print("worker exit", status, "wall", round(time.monotonic() - start, 1))
    return status


if __name__ == "__main__":
    raise SystemExit(main())
