"""Clone, author and package the Aurajoki transfer world (engineering only).

HELD_OUT_TRANSFER_PROTOCOL.md section 2. Everything Unreal-side is the
Ounasjoki candidate's: the project is cloned the way
CORRIDOR-SCREEN-007/preparation_recipes_01/clone_candidate007.py did
(compiled binaries verified identical, map name changed only), authoring
runs the unchanged tools/unreal_qualifier_scene_007.py with a transfer
layout injected, and packaging is the same BuildCookRun command. Actions
run under the unreal_owned_action_004 memory/time supervisor.

    python tools/map_assisted/transfer_unreal_013.py clone
    python tools/map_assisted/transfer_unreal_013.py author  --output DIR
    python tools/map_assisted/transfer_unreal_013.py package --output DIR

A world other than Aurajoki is selected with HADO_WORLD_BUILD_PROFILE=<json>
(names and paths only; the procedure is unchanged).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import unreal_owned_action_004 as supervisor  # noqa: E402

MAIN = Path.cwd()
SOURCE_PROJECT = MAIN / ".cache/survey/corridor-candidate-007/HadoRiverPilot006"
WORKSPACE = MAIN / ".cache/survey/transfer-aurajoki-013"
PROJECT = WORKSPACE / "HadoRiverPilot006"
PACKAGE = WORKSPACE / "packaged-transfer-013"
MAP = "AurajokiTransfer013"
OUT = ROOT / "results/analysis/TRANSFER-AURAJOKI"
ASSETS = "/Game/Transfer013"
DESCRIPTION = "Held-out Aurajoki transfer world (engineering only)"
if os.environ.get("HADO_WORLD_BUILD_PROFILE"):
    _profile = json.loads(Path(os.environ["HADO_WORLD_BUILD_PROFILE"]).read_text())
    WORKSPACE = Path(_profile["workspace"])
    PROJECT = WORKSPACE / "HadoRiverPilot006"
    PACKAGE = WORKSPACE / _profile["package_dir"]
    MAP = _profile["map"]
    OUT = ROOT / _profile["out"]
    ASSETS = _profile["assets"]
    DESCRIPTION = _profile["description"]
UE = supervisor.UE


def layout_record() -> dict:
    return dict(
        project=str(PROJECT),
        package=str(PACKAGE / "Linux"),
        inputs=str(OUT / "inputs_01"),
        map="/Game/" + MAP,
        assets=ASSETS,
        config_prefix="transfer",
        core_length_m=2000,
    )


def digest(path: Path) -> str:
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def clone() -> None:
    if PROJECT.exists():
        raise SystemExit(f"refusing to overwrite {PROJECT}")
    PROJECT.mkdir(parents=True)
    for name in ("Binaries", "Build", "Config", "Content", "DerivedDataCache",
                 "Plugins", "Samples", "Source"):
        if (SOURCE_PROJECT / name).exists():
            shutil.copytree(SOURCE_PROJECT / name, PROJECT / name, symlinks=False)
    shutil.copy2(SOURCE_PROJECT / "HadoRiverPilot006.uproject",
                 PROJECT / "HadoRiverPilot006.uproject")
    ini = PROJECT / "Config/DefaultEngine.ini"
    text = ini.read_text()
    assert "/Game/OunasjokiCandidate007" in text
    ini.write_text(text.replace("/Game/OunasjokiCandidate007", "/Game/" + MAP))
    uproject = PROJECT / "HadoRiverPilot006.uproject"
    meta = json.loads(uproject.read_text())
    meta["Description"] = DESCRIPTION
    uproject.write_text(json.dumps(meta, indent=2) + "\n")
    pins = []
    for path in sorted((PROJECT / "Binaries/Linux").glob("*")):
        if path.is_file():
            h = digest(path)
            assert h == digest(SOURCE_PROJECT / "Binaries/Linux" / path.name)
            pins.append(dict(path=str(path), sha256=h, bytes=path.stat().st_size))
    (OUT / "project_preparation.json").write_text(json.dumps(dict(
        status="TRANSFER_PROJECT_PREPARED",
        source_project=str(SOURCE_PROJECT),
        native_code_edits=False,
        compiled_binaries_identical_to_candidate007=pins,
        default_map="/Game/" + MAP,
    ), indent=2) + "\n")
    print("cloned", PROJECT)


AUTHOR_SCRIPT = '''
import os, sys, types, runpy
from pathlib import Path
record = {record!r}
module = types.ModuleType("corridor_variant_007")
def layout(variant):
    out = dict(record)
    for key in ("project", "package", "inputs"):
        out[key] = Path(out[key])
    return out
module.layout = layout
sys.modules["corridor_variant_007"] = module
runpy.run_path({scene!r}, run_name="__main__")
'''


def command_for(action, output):
    project = PROJECT / "HadoRiverPilot006.uproject"
    if action == "author":
        return [
            str(UE / "Engine/Binaries/Linux/UnrealEditor"), str(project), "/Engine/Maps/Entry",
            "-ExecCmds=py " + str(output / "script.py") + ",QUIT_EDITOR",
            "-RenderOffScreen", "-vulkan", "-unattended", "-nosound", "-stdout",
            f"-abslog={output / 'unreal.log'}",
        ]
    if action == "package":
        return [
            str(UE / "Engine/Build/BatchFiles/RunUAT.sh"), "BuildCookRun",
            "-project=" + str(project), "-nop4", "-platform=Linux",
            "-clientconfig=Development", "-build", "-cook", "-stage", "-pak",
            "-archive", "-archivedirectory=" + str(PACKAGE), "-map=" + MAP,
            "-unattended", "-utf8output", "-nocompileeditor",
            "-ubtargs=-MaxParallelActions=1",
        ]
    raise ValueError(action)


def run_action(action: str, output: Path, seconds: int) -> int:
    output = output.resolve()
    supervisor.command_for = command_for
    if action == "author":
        # the supervisor copies ROOT/tools/<name> to output/script.py
        staged = ROOT / "tools/map_assisted/_transfer_author_013_staged.py"
        staged.write_text(AUTHOR_SCRIPT.format(
            record=layout_record(),
            scene=str(ROOT / "tools/unreal_qualifier_scene_007.py")))
        supervisor.PILOT_SCRIPTS = {"author": "map_assisted/" + staged.name}
    else:
        supervisor.PILOT_SCRIPTS = {}
    try:
        return supervisor.run(action, output, seconds)
    finally:
        if action == "author":
            staged.unlink(missing_ok=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("clone", "author", "package"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--maximum-seconds", type=int, default=3600)
    args = parser.parse_args()
    if args.action == "clone":
        clone()
    else:
        raise SystemExit(run_action(args.action, args.output, args.maximum_seconds))
