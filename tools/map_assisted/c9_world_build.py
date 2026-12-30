"""C9 offline world build for one selected reach (REACH_BENCHMARK_PROTOCOL_C9.md).

The 020 builder's pass-1 inputs step (transfer_world_inputs.build, GIS-polygon excavation) and its
4 m safety surface (safety_surface_016.py). No Unreal step: the offline truth water is the GIS
JokiAlue10 water the inputs step writes (`inputs_01/water_3067.geojson`), disclosed as such.

    python tools/map_assisted/c9_world_build.py \
        --selected external/research-artifacts/c9-selection/c9_selected.json --round 1
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
BENCH = ROOT / "results/analysis/C9-REACH-BENCHMARK"
CONFIGS = ROOT / "configs/development/c9_reach_benchmark"
PROTOCOL = "docs/research/survey/REACH_BENCHMARK_PROTOCOL_C9.md"


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def world_key(name: str) -> str:
    return "c9_" + name.lower().replace("ä", "a").replace("ö", "o").replace(" ", "_")


def build(entry: dict) -> dict:
    import transfer_world_inputs as twi
    from shapely.geometry import shape

    key = world_key(entry["name"])
    out = BENCH / "worlds" / key
    configs = CONFIGS / key
    selection_copy = BENCH / "selection" / f"{key}_selection_result.json"
    selection_copy.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(entry["result"], selection_copy)
    sel = json.loads(selection_copy.read_text())["selected"]
    w, t = sel["window"], sel["terrain"]
    luke = out / "luke_01"
    luke.mkdir(parents=True, exist_ok=False)
    rows = []
    for name in ("height", "canopy"):
        dst = luke / f"{name}.tif"
        shutil.copyfile(t["luke"][name], dst)
        rows.append(dict(path=str(dst.relative_to(ROOT)), sha256=sha256(dst), bytes=dst.stat().st_size,
                         copied_from=str(t["luke"][name]),
                         credit="Natural Resources Institute Finland 2023; Multi-source National Forest "
                                "Inventory Raster Maps 2023; CC BY 4.0"))
    (luke / "provenance.json").write_text(json.dumps(rows, indent=2) + "\n")
    twi.build(core=shape(sel["core_geometry_epsg3067"]), stem=shape(sel["stem_geometry_epsg3067"]),
              start_m=w["start_m"], selection_path=selection_copy, out=out, luke_dir="luke_01",
              dem_paths=[Path(x) for x in t["dem_tiles"]], config_dir=configs,
              prior_path=configs / "corridor_prior.json", scene_id=f"C9{key}", scene_file="scene_offline_only.json",
              descriptor_file="world.json", world_name=key, map_name=f"/Game/{key}",
              out_root=f"results/analysis/C9-REACH-BENCHMARK/runs/{key}",
              candidate=f"{entry['name']} stem {w['start_m']:.0f} m ({w['orientation']})",
              status="C9_WORLD_INPUTS_OFFLINE_ONLY", prior_status="C9_CORRIDOR_PRIOR",
              condition="c9_reach_benchmark", protocol=PROTOCOL,
              source_order="DOWNSTREAM_TO_UPSTREAM" if w["orientation"] == "reversed" else "UPSTREAM_TO_DOWNSTREAM",
              excavation="gis_polygon")
    rc = subprocess.run([sys.executable, str(ROOT / "tools/map_assisted/safety_surface_016.py"), "--world", key,
                         "--inputs", str(out / "inputs_01"), "--luke", str(luke)], cwd=ROOT).returncode
    if rc:
        raise RuntimeError(f"safety surface failed for {key}")
    return dict(key=key, descriptor=str((configs / "world.json").relative_to(ROOT)),
                p_task=str((out / "inputs_01/water_3067.geojson").relative_to(ROOT)), name=entry["name"],
                basin=entry["basin"], lat=entry["lat"], truth="GIS JokiAlue10 water (not rendered)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selected", type=Path, required=True)
    ap.add_argument("--round", type=int, required=True)
    args = ap.parse_args()
    entry = next(e for e in json.loads(args.selected.read_text()) if e["round"] == args.round)
    world = build(entry)
    registry = BENCH / "worlds.json"
    known = json.loads(registry.read_text()) if registry.exists() else {}
    known[world["key"]] = world
    registry.write_text(json.dumps(known, indent=1, sort_keys=True) + "\n")
    print(json.dumps(world, indent=1))


if __name__ == "__main__":
    main()
