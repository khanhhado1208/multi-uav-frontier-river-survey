"""Aurajoki transfer-world inputs, prior and scene config (offline, one-time).

HELD_OUT_TRANSFER_PROTOCOL.md sections 2-3. Reproduces the Ounasjoki 2 km
candidate recipe (tools/prepare_corridor_qualifier_007.py main(),
tools/prepare_corridor_capture_plan_007.py) on the frozen selected Aurajoki
core. The source geometry is the only change, plus three disclosed generic
changes:

- DEM is sampled from whichever mirror tile holds each point (the core
  straddles two tiles);
- a 10 m spline station with a missing or ambiguous Ranta10 chord is
  skipped and counted, instead of aborting the build;
- WaterInfo resolution is capped at the 4096 that the authoring script
  asserts.

Excavation (WORLD_BUILDER_FIX_020):

- `excavation="gis_polygon"` (default; the 013/018 behaviour) lowers the
  landscape by up to 1.5 m inside every Ranta10 polygon, but Unreal renders
  water only where the station-spline river mesh lies. The unrendered parts
  become dry pits below the water plane (verified on Oulankajoki,
  POST018_CAUSAL_DIAGNOSIS_019.md).
- `excavation="render_verified"` lowers it only inside GIS water that the
  pass-1 package actually rendered: `excavation_mask`, the native overhead
  water mask of the pass-1 package, captured with the P_TASK procedure. No
  geometric model of the engine's river mesh matched the render well enough
  (WORLD_BUILDER_FIX_020.md). The mask is a build input. The evaluator's
  P_TASK is captured again from the final package.

Foliage reuses prepare_foliage() itself. The prior reuses the functions of
tools/map_assisted/corridor_prior_build.py. Nothing rendered, no P_TASK and
no semantic output is read.

Run with an environment that has rasterio (.cache/survey/backend-pilot-env).
"""

from __future__ import annotations

import datetime
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import rasterio
import shapefile
from pyproj import Transformer
from shapely import contains_xy, distance, points
from shapely.geometry import LineString, box, mapping, shape
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import corridor_prior_build as prior_build  # noqa: E402
import prepare_corridor_qualifier_007 as recipe  # noqa: E402

GIS = Path("data/development/FINLAND-GIS-001")
SELECTION = ROOT / "results/analysis/TRANSFER-RIVER-SELECTION/selection_result.json"
RIVER_WINDOWS = ROOT / "results/analysis/TRANSFER-RIVER-SELECTION/aurajoki_windows.json"
OUT = ROOT / "results/analysis/TRANSFER-AURAJOKI"
DEST = OUT / "inputs_01"
LUKE_DIR = "luke_01"
DEM_TILES = ("L3324B.tif", "L3324D.tif")
CONFIG_DIR = ROOT / "configs/development/transfer_aurajoki"
PRIOR_PATH = CONFIG_DIR / "corridor_prior_aurajoki_013.json"
SCENE_ID = "HADOtransferAurajoki013"
SURVEY_ALTITUDE_ABOVE_WATER_M = 25.0
MAX_WATER_INFO_RESOLUTION = 4096


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class DemMosaic:
    def __init__(self, paths):
        self.rasters = [rasterio.open(p) for p in paths]
        for r in self.rasters:
            assert r.crs.to_epsg() == 3067

    def sample(self, xy: np.ndarray) -> np.ndarray:
        xy = np.atleast_2d(np.asarray(xy, float))
        out = np.full(len(xy), np.nan)
        for r in self.rasters:
            left, bottom, right, top = r.bounds
            m = (xy[:, 0] >= left) & (xy[:, 0] < right) & (xy[:, 1] > bottom) & (xy[:, 1] <= top)
            m &= np.isnan(out)
            if m.any():
                vals = np.ma.array(list(r.sample(xy[m], masked=True)))[:, 0]
                if np.ma.getmaskarray(vals).any():
                    raise RuntimeError("masked DEM sample inside the world")
                out[m] = np.asarray(vals, float)
        if not np.isfinite(out).all():
            raise RuntimeError("DEM mosaic does not cover every requested point")
        return out


EXCAVATION_DEPTH_M = 1.5
EXCAVATION_RAMP_M = 3.0


def excavate(dem, east, north, region):
    """Landscape = DEM lowered inside `region` by a smoothstep ramp to 1.5 m at 3 m from its edge."""
    if region.is_empty:
        return dem.copy()
    inside = contains_xy(region, east, north)
    d = distance(points(east, north), region.boundary)
    f = np.clip(d / EXCAVATION_RAMP_M, 0, 1)
    return dem - np.where(inside, EXCAVATION_DEPTH_M * f * f * (3 - 2 * f), 0)


def main() -> None:
    selection = json.loads(SELECTION.read_text())
    assert selection["selected_river"] == "Aurajoki"
    window = selection["selected_window"]
    assert window["orientation"] == "source"
    build(core=shape(selection["selected_window_geometry_epsg3067"]),
          stem=shape(json.loads(RIVER_WINDOWS.read_text())["stem_geometry"]),
          start_m=window["start_m"], selection_path=SELECTION, out=OUT, luke_dir=LUKE_DIR,
          dem_paths=[GIS / "dem2m" / t for t in DEM_TILES], config_dir=CONFIG_DIR,
          prior_path=PRIOR_PATH, scene_id=SCENE_ID, scene_file="transfer_3_013.json",
          descriptor_file="world_013.json", world_name="aurajoki_transfer_013",
          map_name="/Game/AurajokiTransfer013", out_root="results/analysis/TRANSFER-AURAJOKI",
          candidate="Aurajoki stem 38000-40000 m", status="TRANSFER_WORLD_INPUTS_AURAJOKI_013",
          prior_status="MAP_GEOM_CORRIDOR_PRIOR_AURAJOKI_013", condition="held_out_transfer",
          protocol="docs/research/survey/HELD_OUT_TRANSFER_PROTOCOL.md")


def build(*, core, stem, start_m, selection_path, out, luke_dir, dem_paths, config_dir, prior_path,
          scene_id, scene_file, descriptor_file, world_name, map_name, out_root, candidate, status,
          prior_status, condition, protocol, source_order="UPSTREAM_TO_DOWNSTREAM",
          excavation="gis_polygon", excavation_mask=None):
    """The Aurajoki 013 procedure with its inputs and names as parameters."""
    if excavation not in ("gis_polygon", "render_verified"):
        raise ValueError(excavation)
    if (excavation == "render_verified") != (excavation_mask is not None):
        raise ValueError("render_verified needs excavation_mask (and only it)")
    OUT, LUKE_DIR, CONFIG_DIR, PRIOR_PATH, SCENE_ID, SELECTION = (
        out, luke_dir, config_dir, prior_path, scene_id, selection_path)
    DEST = OUT / "inputs_01"
    if DEST.exists() and any(DEST.iterdir()):
        raise RuntimeError("Refuse overwriting persisted preparation")
    DEST.mkdir(parents=True, exist_ok=True)

    # world square: prepare_corridor_qualifier_007.main(), unchanged
    b = np.array(core.bounds)
    center = np.round((b[:2] + b[2:]) / 2)
    half = math.ceil((np.max(b[2:] - b[:2]) + 500) / 126) * 63
    bounds = [*(center - half), *(center + half)]
    extent = box(*bounds)
    size = half + 1
    clipped = stem.intersection(extent)
    lines = list(clipped.geoms) if hasattr(clipped, "geoms") else [clipped]

    banks = []
    for r in shapefile.Reader(str(GIS / "ranta10joet/JokiAlue10")).iterShapeRecords():
        if extent.buffer(500).intersects(box(*r.shape.bbox)):
            banks.append(shape(r.shape.__geo_interface__))
    water = unary_union(banks).intersection(extent.buffer(500))
    assert water.is_valid

    mosaic = DemMosaic(dem_paths)
    east, north = np.meshgrid(
        np.linspace(bounds[0], bounds[2], size), np.linspace(bounds[1], bounds[3], size)
    )
    print("Sampling 2 m DEM grid", flush=True)
    dem = mosaic.sample(np.column_stack([east.ravel(), north.ravel()])).reshape(east.shape)
    inside = contains_xy(water, east, north)
    bed = excavate(dem, east, north, water)
    z0 = float(np.median(dem[inside]))

    rivers, skipped = [], []
    for segment in lines:
        if segment.geom_type != "LineString" or segment.length < 20:
            continue
        stations = []
        for s in np.linspace(0, segment.length, int(np.ceil(segment.length / 10)) + 1):
            point = segment.interpolate(s)
            xy = np.array(point.coords[0])
            delta = np.array(segment.interpolate(min(segment.length, s + 2)).coords[0]) - np.array(
                segment.interpolate(max(0, s - 2)).coords[0]
            )
            normal = np.array([-delta[1], delta[0]]) / np.linalg.norm(delta)
            cut = LineString([xy - 500 * normal, xy + 500 * normal]).intersection(water)
            parts = list(cut.geoms) if hasattr(cut, "geoms") else [cut]
            valid = [g for g in parts if g.geom_type == "LineString" and g.distance(point) < 0.01]
            if len(valid) != 1:
                skipped.append(dict(xy=xy.tolist(), candidates=len(valid)))
                continue
            chord = valid[0]
            middle = np.array(chord.interpolate(0.5, normalized=True).coords[0])
            z = float(mosaic.sample(middle)[0])
            local = middle - center
            stations.append(dict(
                source_center_epsg3067=xy.tolist(),
                center_epsg3067=middle.tolist(),
                width_m=chord.length,
                surface_N2000_m=z,
                unreal_neu_cm=[local[1] * 100, local[0] * 100, (z - z0) * 100],
            ))
        rivers.append(stations)

    extra = {}
    rock_water = water
    if excavation == "render_verified":
        raw = json.loads(Path(excavation_mask).read_text())
        rendered = shape(raw["geometry"] if raw.get("type") == "Feature" else raw).buffer(0)
        region = water.intersection(rendered)
        bed = excavate(dem, east, north, region)
        recipe.write(DEST / "excavation_region_3067.geojson", dict(
            type="Feature", properties={"crs": "EPSG:3067", "status": "GIS_WATER_AND_PASS1_RENDERED_MASK"},
            geometry=mapping(region.intersection(extent))))
        extra = dict(excavation=excavation,
                     excavation_mask=dict(path=str(Path(excavation_mask).resolve().relative_to(ROOT)),
                                          sha256=sha256(Path(excavation_mask))),
                     excavation_region_area_m2=region.intersection(extent).area,
                     gis_water_area_m2=water.intersection(extent).area)
        rock_water = region

    np.save(DEST / "dem_source_N2000_m.npy", dem)
    np.save(DEST / "terrain_modeled_N2000_m.npy", bed)
    heights = np.rint((bed - z0) * 128 + 32768)
    assert np.all((heights >= 0) & (heights <= 65535))
    heights.T.astype("<u2").tofile(DEST / "landscape_height_u16.raw")
    recipe.write(DEST / "water_3067.geojson", dict(
        type="Feature", properties={"crs": "EPSG:3067"},
        geometry=mapping(water.intersection(extent))))
    recipe.write(DEST / "core_3067.geojson", dict(
        type="Feature", properties={"crs": "EPSG:3067"}, geometry=mapping(core)))
    formula_resolution = 2 ** math.ceil(math.log2((half * 2 + 96) / 0.5625))
    source = dict(
        status=status,
        luke_source_directory=LUKE_DIR,
        protocol=protocol,
        selection=dict(path=str(SELECTION.relative_to(ROOT)), sha256=sha256(SELECTION)),
        candidate=candidate,
        core_length_m=core.length,
        source_order=source_order,
        source_start_m=start_m,
        origin_epsg3067=center.tolist(),
        origin_height_N2000_m=z0,
        bounds_epsg3067=bounds,
        landscape_size=size,
        grid_m=2,
        **extra,
        water_zone_extent_cm=half * 200 + 9600,
        water_info_resolution=min(formula_resolution, MAX_WATER_INFO_RESOLUTION),
        water_info_resolution_formula=formula_resolution,
        dem_source=[dict(path=str(p), bytes=p.stat().st_size, sha256=sha256(p)) for p in dem_paths],
        dem_finite_fraction=1.0,
        terrain_min_max_N2000_m=[float(bed.min()), float(bed.max())],
        river_splines=rivers,
        skipped_spline_stations=skipped,
        padded_source_river_length_m=clipped.length,
        source_endpoint_distances_to_world_boundary_m=[
            extent.boundary.distance(segment.boundary) for segment in lines
        ],
    )
    recipe.write(DEST / "inputs.json", source)

    # foliage + material weights: the recipe's own function
    recipe.OUT = OUT
    recipe.prepare_foliage(DEST, source)

    # spawn and rocks: prepare_corridor_capture_plan_007.py, unchanged
    start_xy = np.array(core.coords[0])
    local = start_xy - center
    # GENERALIZATION_PROTOCOL_018 amendment 1: the frozen camera contract flies
    # 25 m above the water plane z = 0 (z0), not above the DEM water at the
    # start. Identical for Aurajoki, where the two coincide (z_start == z0).
    altitude = SURVEY_ALTITUDE_ABOVE_WATER_M
    positions = {f"quadrotor{i}": [float(local[0] + (i - 1) * 10), float(local[1]), altitude]
                 for i in range(3)}
    lon, lat = Transformer.from_crs(3067, 4326, always_xy=True).transform(*center)
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((ROOT / "configs/development/camera/pilot_3_006.json").read_text())
    cfg["id"] = SCENE_ID
    cfg["home-geo-point"] = {"latitude": lat, "longitude": lon, "altitude": 0.0}
    for a in cfg["actors"]:
        e, n, z = positions[a["name"]]
        a["origin"]["xyz"] = f"{n} {e} {-z}"
    (CONFIG_DIR / scene_file).write_text(json.dumps(cfg, indent=2) + "\n")
    for name in ("robot_nonphysics_v1.json",):
        src = ROOT / "configs/development/camera" / name
        (CONFIG_DIR / name).write_text(src.read_text())

    b2 = bounds
    rock_extent = box(b2[0] + 2, b2[1] + 2, b2[2] - 2, b2[3] - 2)
    band = rock_water.buffer(6).difference(rock_water.buffer(0.75)).intersection(rock_extent)
    rng = np.random.default_rng(6002)
    count = round(band.area / 80)
    rocks, placed = [], []
    for _ in range(count * 200):
        if len(rocks) >= count:
            break
        e, n = rng.uniform([band.bounds[0], band.bounds[1]], [band.bounds[2], band.bounds[3]])
        if not band.contains(points(e, n)) or any(np.hypot(e - x, n - y) < 1.5 for x, y in placed):
            continue
        x, y = (e - b2[0]) / 2, (n - b2[1]) / 2
        i, j = int(x), int(y)
        fx, fy = x - i, y - j
        z = float((1 - fy) * ((1 - fx) * bed[j, i] + fx * bed[j, i + 1])
                  + fy * ((1 - fx) * bed[j + 1, i] + fx * bed[j + 1, i + 1]))
        rocks.append(dict(unreal_neu_cm=[(n - center[1]) * 100, (e - center[0]) * 100, (z - z0) * 100],
                          diameter_m=float(rng.uniform(0.5, 1.3)),
                          yaw_degrees=float(rng.uniform(0, 360))))
        placed.append((e, n))
    assert len(rocks) == count
    recipe.write(DEST / "rocks.json", dict(seed=6002, modeled_band_area_m2=band.area,
                                           nominal_area_per_rock_m2=80, rocks=rocks,
                                           status="MODELED_NOT_OBSERVED_GEOLOGY"))

    # prior: corridor_prior_build.py functions, world-frame origin
    verts = np.asarray(core.coords, float)
    resampled, s_values = prior_build.resample_polyline(verts, prior_build.PRIOR_RESAMPLE_SPACING_M)
    length_m = float(s_values[-1])
    vertices_hado = resampled - center
    minx, miny, maxx, maxy = core.bounds
    prior_water = prior_build.load_river_area_union(
        (minx - 200, miny - 200, maxx + 200, maxy + 200), GIS / "ranta10joet/JokiAlue10.shp")
    blocks = prior_build.build_width_blocks(core, prior_water, core.length)
    rescale = length_m / core.length
    for block in blocks:
        block["s_start_m"] *= rescale
        block["s_end_m"] *= rescale
    blocks[-1]["s_end_m"] = length_m
    template = json.loads((ROOT / "configs/development/corridor_survey/corridor_prior_010.json").read_text())
    prior = dict(template)
    prior.update(
        status=prior_status,
        condition=condition,
        hado_local_frame=dict(origin_epsg3067=center.tolist(), origin_height_N2000_m=z0,
                              axes="x=grid east (m), y=grid north (m), z=up (m)"),
        length_m=length_m,
        source_polyline_length_m=core.length,
        vertices_hado_m=vertices_hado.tolist(),
        s_values_m=s_values.tolist(),
        altitude_hado_z_m=altitude,
        width_blocks=blocks,
        launch_hado_m=[float(vertices_hado[0, 0]), float(vertices_hado[0, 1]), altitude],
        recovery_center_hado_m=[float(vertices_hado[-1, 0]), float(vertices_hado[-1, 1]), altitude],
        source_corridor_selection=dict(path=str((DEST / "inputs.json").relative_to(ROOT)),
                                       sha256=sha256(DEST / "inputs.json"),
                                       candidate=candidate),
    )
    PRIOR_PATH.write_text(json.dumps(prior, indent=2))
    world = dict(
        name=world_name,
        prior=str(PRIOR_PATH.relative_to(ROOT)),
        scene_config=str((CONFIG_DIR / scene_file).relative_to(ROOT)),
        unreal_scene="/Sim/" + SCENE_ID,
        map=map_name,
        out_root=out_root,
        origin_epsg3067=center.tolist(),
    )
    (CONFIG_DIR / descriptor_file).write_text(json.dumps(world, indent=2) + "\n")
    manifest = dict(
        status="TRANSFER_WORLD_INPUTS_BUILT",
        built_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        files={p.name: dict(sha256=sha256(p), bytes=p.stat().st_size)
               for p in sorted(DEST.iterdir()) if p.is_file()},
        luke=json.loads((OUT / LUKE_DIR / "provenance.json").read_text()),
        prior=dict(path=str(PRIOR_PATH.relative_to(ROOT)), sha256=sha256(PRIOR_PATH),
                   width_blocks=blocks),
        scene_config_sha256=sha256(CONFIG_DIR / scene_file),
        spline_stations=sum(len(r) for r in rivers),
        skipped_spline_stations=len(skipped),
        rocks=len(rocks),
        water_info_resolution=source["water_info_resolution"],
        water_info_resolution_formula=formula_resolution,
        spawn_positions_hado_m=positions,
        survey_altitude_hado_z_m=altitude,
    )
    recipe.write(OUT / "world_inputs_manifest.json", manifest)
    print(json.dumps({k: v for k, v in manifest.items() if k not in ("files", "luke")}, indent=1))


if __name__ == "__main__":
    main()
