"""Prepare source-only first-kilometre qualifier under the committed v2 contract.

EPSG:3067/N2000 metres; Unreal north/east/up centimetres. The bed is a modeled
1.5 m excavation, never measured bathymetry. GIS inputs never initialize control.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import rasterio
import shapefile
from PIL import Image
from shapely import contains_xy, distance, points
from shapely.geometry import LineString, MultiLineString, box, mapping, shape
from shapely.ops import linemerge, substring, unary_union

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/analysis/CORRIDOR-SCREEN-007"
PILOT = ROOT / "results/analysis/OUNASJOKI-PILOT-006"
DATA = ROOT / "data/development/FINLAND-GIS-001"


def pin(path):
    with path.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    return dict(
        path=str(path.relative_to(ROOT)), bytes=path.stat().st_size, sha256=digest
    )


def write(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n")


def main(core_m=1000):
    freeze = json.loads((OUT / "contract_freeze.json").read_text())
    assert pin(ROOT / freeze["contract"]["path"]) == freeze["contract"]
    contract = json.loads((ROOT / freeze["contract"]["path"]).read_text())
    if core_m == 2000:
        resource = json.loads((OUT / "resource_capture_02/result.json").read_text())
        assert resource["status"] == "PASS_RESOURCE_QUALIFIER"
    dest = OUT / ("qualifier_inputs_01" if core_m == 1000 else "candidate_inputs_01")
    dest.mkdir(exist_ok=True)
    if any(dest.iterdir()):
        raise RuntimeError("Refuse overwriting persisted preparation")
    shortlist = json.loads(
        (ROOT / contract["source_selection"]["geometry_file"]["path"]).read_text()
    )["features"]
    stats = json.loads((PILOT / "site_screen_01/summary.json").read_text())[
        "candidates"
    ]
    region = shape(
        json.loads((DATA / "ounasjoki_natura_3067.geojson").read_text())["features"][0][
            "geometry"
        ]
    )
    checks = []
    for feature, stat in zip(shortlist, stats, strict=True):
        line = shape(feature["geometry"])
        p = feature["properties"]
        g = stat["source_geometry"]
        accept = contract["source_selection"]["acceptance"]
        row = dict(
            candidate=p["id"],
            checks={
                "connected_line": line.geom_type == "LineString" and line.is_simple,
                "natura": line.intersection(region).length / line.length
                >= accept["natura_overlap_min"],
                "bends": g["bends_45deg_over_200m"]
                >= accept["bends_45deg_over_200m_min"],
                "forest": stat["landclass"][
                    "forest_or_poorly_productive_fraction_of_buffer"
                ]
                >= accept["forest_or_poorly_productive_buffer_fraction_min"],
                "artificial": stat["corine"]["artificial_surface_fraction"]
                <= accept["corine_artificial_surface_fraction_max"],
                "corine_known": stat["corine"]["unknown_cells"]
                / stat["corine"]["total_cells"]
                <= accept["corine_unknown_fraction_max"],
                "luke_missing": all(
                    stat[x]["missing254"] == 0
                    for x in ("height", "canopy", "landclass")
                ),
                "width_complete": g["river_width_sample_count"]
                == g["river_width_requested_count"],
                "width_lower": g["river_width_p10_p50_p90_m"][0]
                >= accept["width_p10_min_m"],
                "width_upper": g["river_width_p10_p50_p90_m"][2]
                <= 50 * accept["width_p90_max_nominal_footprints"],
            },
        )
        checks.append(row)
        if all(row["checks"].values()):
            break
    else:
        raise RuntimeError("No GIS pre-screen candidate; retain failures")
    core = substring(line, 0, core_m)
    b = np.array(core.bounds)
    center = np.round((b[:2] + b[2:]) / 2)
    half = math.ceil((np.max(b[2:] - b[:2]) + 500) / 126) * 63
    bounds = [*(center - half), *(center + half)]
    extent = box(*bounds)
    size = half + 1
    # Reconstruct the exact source run and clip only at the padded world boundary.
    print("Reconstructing preserved network IDs", flush=True)
    previous = json.loads(
        (
            ROOT
            / "results/analysis/BACKEND-PILOT-001"
            / "gis_screen_01/screening_result.json"
        ).read_text()
    )
    retained_ids = set(previous["source_network_objectids"])
    retained = []
    for r in shapefile.Reader(str(DATA / "uomaverkosto/Uoma10")).iterShapeRecords():
        if int(r.record.as_dict()["objectid"]) in retained_ids:
            retained.append(shape(r.shape.__geo_interface__))
    assert len(retained) == len(retained_ids)
    merged = linemerge(MultiLineString(retained))
    runs = list(merged.geoms)
    run_id = int(p["id"][3:6])
    run = runs[run_id]
    source_start = int(p["id"].split("_s")[1].split("_")[0])
    assert substring(run, source_start, source_start + 2000).equals_exact(line, 1e-6)
    clipped = run.intersection(extent)
    lines = list(clipped.geoms) if hasattr(clipped, "geoms") else [clipped]
    banks = []
    for r in shapefile.Reader(str(DATA / "ranta10joet/JokiAlue10")).iterShapeRecords():
        if extent.buffer(500).intersects(box(*r.shape.bbox)):
            banks.append(shape(r.shape.__geo_interface__))
    print("Preparing bounded bank and terrain geometry", flush=True)
    water = unary_union(banks).intersection(extent.buffer(500))
    assert water.is_valid
    tile = None
    for path in sorted((DATA / "dem2m").glob("*.tif")):
        with rasterio.open(path) as r:
            if box(*r.bounds).covers(extent):
                tile = path
                break
    if tile is None:
        raise RuntimeError("Padded world requires additional DEM source tiles")
    east, north = np.meshgrid(
        np.linspace(bounds[0], bounds[2], size), np.linspace(bounds[1], bounds[3], size)
    )
    print("Sampling complete 2m DEM grid", flush=True)
    with rasterio.open(tile) as raster:
        raw = np.ma.array(
            list(
                raster.sample(
                    np.column_stack([east.ravel(), north.ravel()]), masked=True
                )
            )
        )[:, 0]
        assert (
            raster.crs.to_epsg() == 3067
            and not np.ma.getmaskarray(raw).any()
            and np.isfinite(raw).all()
        )
        dem = np.asarray(raw).reshape(east.shape)
        inside = contains_xy(water, east, north)
        d = distance(points(east, north), water.boundary)
        f = np.clip(d / 3, 0, 1)
        bed = dem - np.where(inside, 1.5 * f * f * (3 - 2 * f), 0)
        z0 = float(np.median(dem[inside]))
        rivers = []
        for segment in lines:
            if segment.geom_type != "LineString" or segment.length < 20:
                continue
            stations = []
            for s in np.linspace(
                0, segment.length, int(np.ceil(segment.length / 10)) + 1
            ):
                point = segment.interpolate(s)
                xy = np.array(point.coords[0])
                delta = np.array(
                    segment.interpolate(min(segment.length, s + 2)).coords[0]
                ) - np.array(segment.interpolate(max(0, s - 2)).coords[0])
                normal = np.array([-delta[1], delta[0]]) / np.linalg.norm(delta)
                cut = LineString([xy - 500 * normal, xy + 500 * normal]).intersection(
                    water
                )
                parts = list(cut.geoms) if hasattr(cut, "geoms") else [cut]
                valid = [
                    g
                    for g in parts
                    if g.geom_type == "LineString" and g.distance(point) < 0.01
                ]
                if len(valid) != 1:
                    raise RuntimeError(f"Missing/ambiguous width at {xy.tolist()}")
                chord = valid[0]
                middle = np.array(chord.interpolate(0.5, normalized=True).coords[0])
                sample = next(raster.sample([middle], masked=True))
                assert not np.ma.getmaskarray(sample).any()
                z = float(sample[0])
                local = middle - center
                stations.append(
                    dict(
                        source_center_epsg3067=xy.tolist(),
                        center_epsg3067=middle.tolist(),
                        width_m=chord.length,
                        surface_N2000_m=z,
                        unreal_neu_cm=[local[1] * 100, local[0] * 100, (z - z0) * 100],
                    )
                )
            rivers.append(stations)
    np.save(dest / "dem_source_N2000_m.npy", dem)
    np.save(dest / "terrain_modeled_N2000_m.npy", bed)
    heights = np.rint((bed - z0) * 128 + 32768)
    assert np.all((heights >= 0) & (heights <= 65535))
    heights.T.astype("<u2").tofile(dest / "landscape_height_u16.raw")
    write(
        dest / "water_3067.geojson",
        dict(
            type="Feature",
            properties={"crs": "EPSG:3067"},
            geometry=mapping(water.intersection(extent)),
        ),
    )
    write(
        dest / "core_3067.geojson",
        dict(type="Feature", properties={"crs": "EPSG:3067"}, geometry=mapping(core)),
    )
    source = dict(
        status="CANDIDATE_INPUTS_FINAL_CORRIDOR_NOT_SELECTED",
        luke_source_directory="sources_01" if core_m == 1000 else "sources_02",
        contract=freeze["contract"],
        candidate=p["id"],
        rank=stat["rank"],
        core_length_m=core.length,
        source_order="NOT_AUTOMATICALLY_DOWNSTREAM",
        source_start_m=source_start,
        origin_epsg3067=center.tolist(),
        origin_height_N2000_m=z0,
        bounds_epsg3067=bounds,
        landscape_size=size,
        grid_m=2,
        water_zone_extent_cm=half * 200 + 9600,
        water_info_resolution=2 ** math.ceil(math.log2((half * 2 + 96) / 0.5625)),
        dem_source=pin(tile),
        dem_finite_fraction=1.0,
        terrain_min_max_N2000_m=[float(bed.min()), float(bed.max())],
        river_splines=rivers,
        padded_source_river_length_m=clipped.length,
        source_endpoint_distances_to_world_boundary_m=[
            extent.boundary.distance(segment.boundary) for segment in lines
        ],
        gis_prescreen=checks,
    )
    write(dest / "inputs.json", source)
    prepare_foliage(dest, source)


def prepare_foliage(dest, source):
    """Resume deterministic modeled foliage after bounded source acquisition."""
    center = np.array(source["origin_epsg3067"])
    z0 = source["origin_height_N2000_m"]
    bounds = source["bounds_epsg3067"]
    half = (bounds[2] - bounds[0]) / 2
    size = source["landscape_size"]
    extent = box(*bounds)
    bed = np.load(dest / "terrain_modeled_N2000_m.npy")
    water = shape(json.loads((dest / "water_3067.geojson").read_text())["geometry"])
    east, north = np.meshgrid(
        np.linspace(bounds[0], bounds[2], size), np.linspace(bounds[1], bounds[3], size)
    )
    inside = contains_xy(water, east, north)
    d = distance(points(east, north), water.boundary)
    # Reuse exactly the Pilot006 crown assumptions, with a larger source crop.
    rng = np.random.default_rng(6001)
    trees = []
    covers = []

    def terrain_height(e, n):
        x = (e - bounds[0]) / 2
        y = (n - bounds[1]) / 2
        i, j = int(x), int(y)
        f, g = x - i, y - j
        return float(
            (1 - g) * ((1 - f) * bed[j, i] + f * bed[j, i + 1])
            + g * ((1 - f) * bed[j + 1, i] + f * bed[j + 1, i + 1])
        )

    def neu(e, n):
        return [
            (n - center[1]) * 100,
            (e - center[0]) * 100,
            (terrain_height(e, n) - z0) * 100,
        ]

    with (
        rasterio.open(
            OUT / source.get("luke_source_directory", "sources_01") / "height.tif"
        ) as h,
        rasterio.open(
            OUT / source.get("luke_source_directory", "sources_01") / "canopy.tif"
        ) as c,
    ):
        if not box(*h.bounds).covers(extent) or not box(*c.bounds).covers(extent):
            raise RuntimeError(
                "Expanded square requires an additional native LUKE crop"
            )
        hs = h.read(1)
        cs = c.read(1)
        assert h.transform == c.transform and hs.shape == cs.shape
        for row, col in np.ndindex(hs.shape):
            hm, cp = float(hs[row, col]) / 10, float(cs[row, col]) / 100
            if hs[row, col] >= 254 or cs[row, col] >= 254 or hm <= 0 or cp <= 0:
                continue
            radius = max(0.4, 0.18 * hm)
            expected = -np.log1p(-min(cp, 0.9)) * 256 / (np.pi * radius**2)
            count = int(np.floor(expected)) + int(rng.random() < expected % 1)
            e, n = h.xy(row, col)
            for _ in range(count):
                x, y = e + rng.uniform(-8, 8), n + rng.uniform(-8, 8)
                if not (
                    abs(x - center[0]) < half - 2 and abs(y - center[1]) < half - 2
                ):
                    continue
                if water.distance(points(x, y)) < radius * 0.6:
                    continue
                trees.append(
                    dict(
                        unreal_neu_cm=neu(x, y),
                        height_m=hm,
                        crown_radius_m=radius,
                        yaw_degrees=float(rng.uniform(0, 360)),
                        variant_index=int(rng.integers(0, 3)),
                    )
                )
    for _ in range(round(2400 * ((half - 3) / 249) ** 2)):
        e, n = center + rng.uniform(-half + 3, half - 3, 2)
        if water.distance(points(e, n)) < 1:
            continue
        covers.append(
            dict(
                unreal_neu_cm=neu(e, n),
                yaw_degrees=float(rng.uniform(0, 360)),
                scale=float(rng.uniform(0.7, 1.3)),
            )
        )
    write(
        dest / "foliage.json",
        dict(
            seed=6001,
            tree_count=len(trees),
            groundcover_count=len(covers),
            trees=trees,
            groundcover=covers,
            source=(
                "LUKE cell mean/canopy with Pilot006 modeled crowns; "
                "missing cells unmodeled"
            ),
        ),
    )
    bank = np.where(inside, 0, np.clip(1 - d / 8, 0, 1))
    submerged = inside.astype(float)
    grass = 1 - bank - submerged
    rgb = np.stack([bank, grass, submerged], axis=-1).transpose(1, 0, 2)
    Image.fromarray(np.rint(rgb * 255).astype("uint8")).save(
        dest / "terrain_material_weights.png"
    )
    print(
        json.dumps(
            {
                k: v
                for k, v in source.items()
                if k not in ("river_splines", "gis_prescreen")
            },
            indent=2,
        )
    )
    print("trees", len(trees), "groundcover", len(covers))


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resume-foliage", action="store_true")
    parser.add_argument("--core-length-m", type=int, choices=(1000, 2000), default=1000)
    args = parser.parse_args()
    if args.resume_foliage:
        dest = OUT / "qualifier_inputs_01"
        prepare_foliage(dest, json.loads((dest / "inputs.json").read_text()))
    else:
        main(args.core_length_m)
