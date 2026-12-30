"""Blind build of the third-river world for GENERALIZATION_PROTOCOL_018.md.

The frozen Aurajoki 013 procedures, run on the world chosen by
THIRD_RIVER_SELECTION_PROTOCOL_018.md. Only names and paths differ
(configs/development/generalization_018/build_profile.json). No model,
planner or mission runs here; the P_TASK is evaluator-only.

    python tools/map_assisted/generalization_world_018.py inputs     # backend-pilot-env (rasterio)
    python tools/map_assisted/generalization_world_018.py unreal     # clone, author, package
    python tools/map_assisted/generalization_world_018.py p_task     # footprint capture + measure
    python tools/map_assisted/generalization_world_018.py engineering
    python tools/map_assisted/generalization_world_018.py surface
    python tools/map_assisted/generalization_world_018.py amend_altitude   # amendment 1
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "configs/development/generalization_018/build_profile.json"
SELECTION = ROOT / "results/analysis/GENERALIZATION-018/selection/selection_result.json"
P = json.loads(PROFILE.read_text())
OUT = ROOT / P["out"]
CONFIGS = ROOT / P["configs"]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def env():
    return {**os.environ, "HADO_WORLD_BUILD_PROFILE": str(PROFILE)}


def inputs():
    sys.path.insert(0, str(ROOT / "tools/map_assisted"))
    import transfer_world_inputs as twi
    from shapely.geometry import shape

    sel = json.loads(SELECTION.read_text())
    s = sel["selected"]
    terrain = s["terrain"]
    luke = OUT / "luke_01"
    luke.mkdir(parents=True, exist_ok=False)
    (e0, n0) = terrain["world_bounds_epsg3067"][:2]
    rows = []
    for name, cov in (("height", "keskipituus_1923"), ("canopy", "latvuspeitto_1923")):
        dst = luke / f"{name}.tif"
        shutil.copyfile(terrain["luke"][name], dst)
        rows.append(dict(
            path=str(dst.relative_to(ROOT)), sha256=sha256(dst), bytes=dst.stat().st_size,
            coverage=f"MVMI__{cov}", copied_from=str(Path(terrain["luke"][name]).relative_to(ROOT)),
            request="WCS 2.0.1 GetCoverage, world bounds snapped outward to the 16 m grid "
                    "(tools/map_assisted/third_river_selection_018.py)",
            credit="Natural Resources Institute Finland 2023; Multi-source National Forest Inventory "
                   "Raster Maps 2023; CC BY 4.0",
            metadata="https://kartta.luke.fi/README-2023.txt",
            usage="Native16m authoring source only; no missing255/254 inference"))
    (luke / "provenance.json").write_text(json.dumps(rows, indent=2) + "\n")
    w = s["window"]
    twi.build(
        core=shape(s["core_geometry_epsg3067"]), stem=shape(s["stem_geometry_epsg3067"]),
        start_m=w["start_m"], selection_path=SELECTION, out=OUT, luke_dir="luke_01",
        dem_paths=[Path(t) for t in terrain["dem_tiles"]], config_dir=CONFIGS,
        prior_path=CONFIGS / "corridor_prior_oulankajoki_018.json",
        scene_id="HADOgeneralizationOulankajoki018", scene_file=P["scene_file"],
        descriptor_file=Path(P["world"]).name, world_name="oulankajoki_generalization_018",
        map_name="/Game/" + P["map"], out_root=P["out"].rsplit("/", 1)[0],
        candidate=f"{s['name']} stem {w['start_m']:.0f}-{w['start_m'] + 2000:.0f} m ({w['orientation']})",
        status="GENERALIZATION_WORLD_INPUTS_OULANKAJOKI_018",
        prior_status="MAP_GEOM_CORRIDOR_PRIOR_OULANKAJOKI_018", condition="held_out_generalization",
        protocol="docs/research/survey/GENERALIZATION_PROTOCOL_018.md",
        source_order="DOWNSTREAM_TO_UPSTREAM" if w["orientation"] == "reversed" else "UPSTREAM_TO_DOWNSTREAM")


def amend_altitude():
    """Amendment 1: re-apply the corrected altitude rule to the already built prior and scene.

    Only the flight height changes (prior altitude, launch and recovery z,
    spawn z). The Unreal map, P_TASK and safety surface do not depend on it.
    """
    sys.path.insert(0, str(ROOT / "tools/map_assisted"))
    import transfer_world_inputs as twi
    new = twi.SURVEY_ALTITUDE_ABOVE_WATER_M
    prior_path = CONFIGS / "corridor_prior_oulankajoki_018.json"
    scene_path = CONFIGS / P["scene_file"]
    before = dict(prior_sha256=sha256(prior_path), scene_sha256=sha256(scene_path))
    prior = json.loads(prior_path.read_text())
    old = prior["altitude_hado_z_m"]
    prior["altitude_hado_z_m"] = new
    prior["launch_hado_m"][2] = new
    prior["recovery_center_hado_m"][2] = new
    prior_path.write_text(json.dumps(prior, indent=2))
    scene = json.loads(scene_path.read_text())
    for a in scene["actors"]:
        n, e, z = a["origin"]["xyz"].split()
        assert abs(-float(z) - old) < 1e-9
        a["origin"]["xyz"] = f"{n} {e} {-new}"
    scene_path.write_text(json.dumps(scene, indent=2) + "\n")
    record = dict(amendment="GENERALIZATION_PROTOCOL_018 amendment 1", old_altitude_m=old, new_altitude_m=new,
                  before=before, after=dict(prior_sha256=sha256(prior_path), scene_sha256=sha256(scene_path)))
    (OUT / "altitude_amendment_01.json").write_text(json.dumps(record, indent=1) + "\n")
    print(json.dumps(record, indent=1))


def run(argv):
    print("+", " ".join(map(str, argv)), flush=True)
    return subprocess.run([str(a) for a in argv], cwd=ROOT, env=env()).returncode


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("step", choices=("inputs", "unreal", "p_task", "engineering", "surface",
                                          "amend_altitude"))
    args = p.parse_args()
    py = sys.executable
    if args.step == "inputs":
        inputs()
        return 0
    if args.step == "amend_altitude":
        amend_altitude()
        return 0
    if args.step == "unreal":
        tool = "tools/map_assisted/transfer_unreal_013.py"
        return (run([py, tool, "clone"])
                or run([py, tool, "author", "--output", OUT / "unreal_author_01"])
                or run([py, tool, "package", "--output", OUT / "unreal_package_01"]))
    tool = "tools/map_assisted/transfer_local_capture_013.py"
    if args.step == "p_task":
        return (run([py, tool, "footprint", "--output", OUT / "p_task_capture_01"])
                or run([py, tool, "measure", "--output", OUT / "p_task_measure_01"]))
    if args.step == "engineering":
        return run([py, tool, "engineering", "--output", OUT / "engineering_01"])
    return run([py, "tools/map_assisted/safety_surface_016.py", "--world", "oulankajoki"])


if __name__ == "__main__":
    raise SystemExit(main())
