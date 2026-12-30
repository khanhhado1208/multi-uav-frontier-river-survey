"""WORLD_BUILDER_020: render-verified two-pass world build (generic; no model, planner or mission).

Profile (JSON) keys:
  label, world_key, selection (third_river_selection_018-format result), workspace (pass-1 Unreal
  workspace; pass 2 uses <workspace>-pass2), package_dir, map, assets, description,
  out (pass-1 root; pass 2 is <out>/pass2), configs, world_name, scene_id, prior_file, scene_file,
  descriptor_file, evaluator_scene_file, evaluator_scene_id, candidate, status, prior_status,
  condition, protocol, [pass1_mask]

Steps (in order):
  inputs1   legacy inputs (excavation over GIS water)            -> <out>/inputs_01
  unreal1   clone / author / package pass 1                       -> <workspace>
  mask      native overhead water mask of pass 1 (P_TASK method) -> <out>/build_mask/p_task_measure_01
  inputs2   render-verified inputs (GIS water ∩ pass-1 mask)      -> <out>/pass2/inputs_01
  unreal2   clone / author / package pass 2                       -> <workspace>-pass2
  p_task    evaluator P_TASK of the final package                 -> <out>/pass2/p_task_measure_01
  engineering  G1-G5 on the final package                         -> <out>/pass2/engineering_01
  surface   prior safety surface                                  -> configs/development/safety_surface/<world_key>_surface_4m.npz
  verify    dry-pit audit of the final package                    -> <out>/pass2/world_builder_audit.json

`pass1_mask` skips inputs1/unreal1/mask with an existing pass-1 native mask captured by the same
procedure (used for the Oulankajoki development test). The mask is a world-build input only; the
evaluator P_TASK is always the p_task step's fresh capture of the final package.

    python tools/map_assisted/world_build_020.py PROFILE STEP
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
BUILDER_VERSION = "WORLD_BUILDER_020"
# audit rule, fixed before the first audit: dry excavation below the -1.5 m band outside the rendered
# water may not exceed one tolerated task-map group (3 cells x 4 m2)
AUDIT_MAX_DRY_BELOW_BAND_M2 = 12.0


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Build:
    def __init__(self, profile_path):
        self.path = Path(profile_path).resolve()
        self.p = json.loads(self.path.read_text())
        self.out1 = ROOT / self.p["out"]
        self.out2 = self.out1 / "pass2"
        self.configs = ROOT / self.p["configs"]
        self.sel = json.loads((ROOT / self.p["selection"]).read_text())["selected"]

    def mask_path(self):
        if self.p.get("pass1_mask"):
            return ROOT / self.p["pass1_mask"]
        return self.out1 / "build_mask/p_task_measure_01/P_TASK_3067.geojson"

    def tool_profile(self, pass_no):
        """Name/path profile for transfer_unreal_013 / transfer_local_capture_013."""
        out = self.out1 if pass_no == 1 else self.out2
        prof = dict(label=f"{self.p['label']} (pass {pass_no})",
                    workspace=self.p["workspace"] + ("" if pass_no == 1 else "-pass2"),
                    package_dir=self.p["package_dir"], map=self.p["map"], assets=self.p["assets"],
                    description=self.p["description"], out=str(out.relative_to(ROOT)), configs=self.p["configs"],
                    world=str((self.configs / self.p["descriptor_file"]).relative_to(ROOT)),
                    scene_file=self.p["scene_file"], evaluator_scene_file=self.p["evaluator_scene_file"],
                    evaluator_scene_id=self.p["evaluator_scene_id"])
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"tool_profile_pass{pass_no}.json"
        path.write_text(json.dumps(prof, indent=1) + "\n")
        return path

    def run(self, argv, pass_no):
        env = {**os.environ, "HADO_WORLD_BUILD_PROFILE": str(self.tool_profile(pass_no))}
        print("+", " ".join(map(str, argv)), flush=True)
        return subprocess.run([str(a) for a in argv], cwd=ROOT, env=env).returncode

    def inputs(self, pass_no):
        sys.path.insert(0, str(ROOT / "tools/map_assisted"))
        import transfer_world_inputs as twi
        from shapely.geometry import shape
        out = self.out1 if pass_no == 1 else self.out2
        s, w, t = self.sel, self.sel["window"], self.sel["terrain"]
        luke = out / "luke_01"
        luke.mkdir(parents=True, exist_ok=False)
        rows = []
        for name in ("height", "canopy"):
            src = Path(t["luke"][name])
            dst = luke / f"{name}.tif"
            shutil.copyfile(src, dst)
            rows.append(dict(path=str(dst.relative_to(ROOT)), sha256=sha256(dst), bytes=dst.stat().st_size,
                             copied_from=str(src), coverage=dict(height="MVMI__keskipituus_1923",
                                                                 canopy="MVMI__latvuspeitto_1923")[name],
                             credit="Natural Resources Institute Finland 2023; Multi-source National Forest "
                                    "Inventory Raster Maps 2023; CC BY 4.0",
                             metadata="https://kartta.luke.fi/README-2023.txt",
                             usage="Native16m authoring source only; no missing255/254 inference"))
        (luke / "provenance.json").write_text(json.dumps(rows, indent=2) + "\n")
        kwargs = dict(excavation="gis_polygon") if pass_no == 1 else dict(
            excavation="render_verified", excavation_mask=self.mask_path())
        twi.build(core=shape(s["core_geometry_epsg3067"]), stem=shape(s["stem_geometry_epsg3067"]),
                  start_m=w["start_m"], selection_path=ROOT / self.p["selection"], out=out, luke_dir="luke_01",
                  dem_paths=[Path(x) for x in t["dem_tiles"]], config_dir=self.configs,
                  prior_path=self.configs / self.p["prior_file"], scene_id=self.p["scene_id"],
                  scene_file=self.p["scene_file"], descriptor_file=self.p["descriptor_file"],
                  world_name=self.p["world_name"], map_name="/Game/" + self.p["map"],
                  out_root=self.p["out_root"], candidate=self.p["candidate"], status=self.p["status"],
                  prior_status=self.p["prior_status"], condition=self.p["condition"], protocol=self.p["protocol"],
                  source_order="DOWNSTREAM_TO_UPSTREAM" if w["orientation"] == "reversed"
                  else "UPSTREAM_TO_DOWNSTREAM", **kwargs)
        return 0

    def unreal(self, pass_no):
        tool = "tools/map_assisted/transfer_unreal_013.py"
        out = self.out1 if pass_no == 1 else self.out2
        py = sys.executable
        return (self.run([py, tool, "clone"], pass_no)
                or self.run([py, tool, "author", "--output", out / "unreal_author_01"], pass_no)
                or self.run([py, tool, "package", "--output", out / "unreal_package_01"], pass_no))

    def capture(self, pass_no, root):
        tool = "tools/map_assisted/transfer_local_capture_013.py"
        py = sys.executable
        return (self.run([py, tool, "footprint", "--output", root / "p_task_capture_01"], pass_no)
                or self.run([py, tool, "measure", "--output", root / "p_task_measure_01"], pass_no))

    def verify(self):
        import numpy as np
        from shapely import contains_xy
        from shapely.geometry import shape
        dest = self.out2 / "inputs_01"
        inp = json.loads((dest / "inputs.json").read_text())
        b, size = inp["bounds_epsg3067"], inp["landscape_size"]
        dem = np.load(dest / "dem_source_N2000_m.npy")
        bed = np.load(dest / "terrain_modeled_N2000_m.npy")
        east, north = np.meshgrid(np.linspace(b[0], b[2], size), np.linspace(b[1], b[3], size))
        cell = ((b[2] - b[0]) / (size - 1)) ** 2
        rows = {}
        for name, path in (("pass1_mask", self.mask_path()),
                           ("final_p_task", self.out2 / "p_task_measure_01/P_TASK_3067.geojson")):
            raw = json.loads(Path(path).read_text())
            rendered = contains_xy(shape(raw["geometry"]).buffer(0), east, north)
            lowered = dem - bed
            rows[name] = dict(dry_pit_m2=float(((lowered > 0.5) & ~rendered).sum() * cell),
                              dry_below_plane_band_m2=float(((bed - inp["origin_height_N2000_m"] < -1.5)
                                                             & (lowered > 1e-6) & ~rendered).sum() * cell),
                              max_dry_excavation_m=float(lowered[~rendered].max()),
                              rendered_m2=float(rendered.sum() * cell))
        report = dict(builder=BUILDER_VERSION, excavation=inp.get("excavation"), profile=str(self.path),
                      excavated_m2=float(((dem - bed) > 1e-6).sum() * cell), audit=rows,
                      max_dry_below_band_m2=AUDIT_MAX_DRY_BELOW_BAND_M2,
                      ok=rows["final_p_task"]["dry_below_plane_band_m2"] <= AUDIT_MAX_DRY_BELOW_BAND_M2)
        (self.out2 / "world_builder_audit.json").write_text(json.dumps(report, indent=1))
        print(json.dumps(report, indent=1))
        return 0 if report["ok"] else 3


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("profile")
    ap.add_argument("step", choices=("inputs1", "unreal1", "mask", "inputs2", "unreal2", "p_task",
                                     "engineering", "surface", "verify"))
    a = ap.parse_args()
    b = Build(a.profile)
    if b.p.get("pass1_mask") and a.step in ("inputs1", "unreal1", "mask"):
        ap.error("profile supplies pass1_mask; pass-1 steps are skipped")
    py = sys.executable
    if a.step == "inputs1":
        return b.inputs(1)
    if a.step == "unreal1":
        return b.unreal(1)
    if a.step == "mask":
        return b.capture(1, b.out1 / "build_mask")
    if a.step == "inputs2":
        return b.inputs(2)
    if a.step == "unreal2":
        return b.unreal(2)
    if a.step == "p_task":
        return b.capture(2, b.out2)
    if a.step == "engineering":
        return b.run([py, "tools/map_assisted/transfer_local_capture_013.py", "engineering",
                      "--output", b.out2 / "engineering_01"], 2)
    if a.step == "surface":
        return b.run([py, "tools/map_assisted/safety_surface_016.py", "--world", b.p["world_key"],
                      "--inputs", b.out2 / "inputs_01", "--luke", b.out2 / "luke_01"], 2)
    return b.verify()


if __name__ == "__main__":
    raise SystemExit(main())
