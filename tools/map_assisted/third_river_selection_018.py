"""Third-river selection, exactly per THIRD_RIVER_SELECTION_PROTOCOL_018.md.

Reuses the frozen 010 screen (transfer_river_selection.evaluate_river) and
adds H6 curvature, H7 latitude distinction, H8 terrain/canopy and H9
flyability. GIS only: no model, planner or simulator.

    python tools/map_assisted/third_river_selection_018.py
"""

from __future__ import annotations

import json
import math
import sqlite3
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rasterio
import shapefile
from pyproj import Transformer
from shapely.geometry import LineString, Point, box, shape
from shapely.ops import substring, unary_union
from shapely import contains_xy
from shapely.strtree import STRtree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import transfer_river_selection as trs  # noqa: E402

OUT = ROOT / "results/analysis/GENERALIZATION-018/selection"
DATA = trs.DATA
DEM_DIR = DATA / "dem2m"
LUKE_ROOT = OUT / "luke"
EXCLUDED_BASINS = {28, 65}
PREVIOUS_LATS = (60.46302, 68.40419)
MIN_LAT_DISTANCE = 1.0
MIN_RELEVANCE = 1_000_000
SEED = 18
H6_MIN_TURN_DEG = 45.0
H8_MIN_RELIEF_M = 5.0
H8_MIN_TALL_SHARE = 0.10
H9_MAX_SURFACE_M = 22.0
MAX_WINDOWS_TERRAIN = 3
SPAN_M = 450.0
MIRROR = "https://www.nic.funet.fi/index/geodata/mml/dem2m/"
PROTOCOL = ROOT / "docs/research/survey/THIRD_RIVER_SELECTION_PROTOCOL_018.md"


def candidates():
    con = sqlite3.connect(DATA / "paikannimet_2020/Paikannimet.gpkg")
    rows = con.execute(
        "select kirjoitusasu, geom, mittakaavarelevanssiKoodi from Paikannimi "
        "where kieliKoodi='fin' and paikkatyyppiKoodi=420").fetchall()
    counts = {}
    for n, _, r in rows:
        counts[n] = counts.get(n, 0) + 1
    names = sorted({n for n, _, r in rows if r >= MIN_RELEVANCE and counts[n] == 1 and "oja" not in n.lower()})
    order = list(np.random.default_rng(SEED).permutation(names))
    return order


def span_turn_deg(stem, start, orientation):
    seg = substring(stem, start, start + 2000.0)
    if orientation == "reversed":
        seg = LineString(list(seg.coords)[::-1])
    pts = [np.array(seg.interpolate(s).coords[0]) for s in np.arange(0.0, SPAN_M + 1e-6, 25.0)]
    head = np.unwrap([math.atan2(*(b - a)[::-1]) for a, b in zip(pts, pts[1:])])
    return float(np.degrees(np.abs(np.diff(head)).sum())), seg


def world_square(core):
    b = np.array(core.bounds)
    center = np.round((b[:2] + b[2:]) / 2)
    half = math.ceil((np.max(b[2:] - b[:2]) + 500) / 126) * 63
    return center, half, [*(center - half), *(center + half)]


def vrt_tiles():
    vrt = ET.parse(DATA / "hado_dem2m_direct.vrt").getroot()
    t = [float(v) for v in vrt.findtext("GeoTransform").split(",")]
    out = []
    for src in list(vrt.iter("ComplexSource")) + list(vrt.iter("SimpleSource")):
        rel, rect = src.findtext("SourceFilename"), src.find("DstRect")
        if rel is None or rect is None:
            continue
        x = t[0] + float(rect.attrib["xOff"]) * t[1]
        y = t[3] + float(rect.attrib["yOff"]) * t[5]
        x2 = x + float(rect.attrib["xSize"]) * t[1]
        y2 = y + float(rect.attrib["ySize"]) * t[5]
        out.append((rel, box(min(x, x2), min(y, y2), max(x, x2), max(y, y2))))
    return out


def fetch(url, dest):
    if dest.exists() and dest.stat().st_size > 0:
        return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_suffix(dest.suffix + ".part")
    subprocess.run(["curl", "-fsSL", "-o", str(part), url], check=True)
    part.rename(dest)
    return dest


def terrain_gates(core, stem, tiles, water_polys):
    """H8 and H9 for one window; downloads its DEM tiles and LUKE crop."""
    center, half, bounds = world_square(core)
    extent = box(*bounds)
    paths = []
    for rel, bb in tiles:
        if bb.intersects(extent):
            paths.append(fetch(MIRROR + rel, DEM_DIR / Path(rel).name))
    size = int(half) + 1
    xs = np.linspace(bounds[0], bounds[2], size)
    ys = np.linspace(bounds[1], bounds[3], size)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    dem = np.full(len(pts), np.nan)
    for p in paths:
        with rasterio.open(p) as r:
            left, bottom, right, top = r.bounds
            m = (pts[:, 0] >= left) & (pts[:, 0] < right) & (pts[:, 1] > bottom) & (pts[:, 1] <= top) & np.isnan(dem)
            if m.any():
                dem[m] = np.asarray([v[0] for v in r.sample(pts[m])], float)
    if not np.isfinite(dem).all():
        return dict(ok=False, reason="DEM incomplete"), None
    dem = dem.reshape(gx.shape)
    water = unary_union(water_polys).intersection(extent.buffer(500))
    inside = contains_xy(water, gx, gy)
    if not inside.any():
        return dict(ok=False, reason="no water in square"), None
    z0 = float(np.median(dem[inside]))
    e0, e1 = int(math.floor((bounds[0] - 1) / 16) * 16), int(math.ceil((bounds[2] + 1) / 16) * 16)
    n0, n1 = int(math.floor((bounds[1] - 1) / 16) * 16), int(math.ceil((bounds[3] + 1) / 16) * 16)
    tag = f"{int(center[0])}_{int(center[1])}"
    luke = {}
    for name, cov in (("height", "keskipituus_1923"), ("canopy", "latvuspeitto_1923")):
        url = ("https://kartta.luke.fi/geoserver/MVMI/wcs?service=WCS&version=2.0.1&request=GetCoverage"
               f"&coverageId=MVMI__{cov}&format=image%2Ftiff&subset=E%28{e0}%2C{e1}%29&subset=N%28{n0}%2C{n1}%29")
        luke[name] = fetch(url, LUKE_ROOT / tag / f"{name}.tif")
    with rasterio.open(luke["height"]) as hr, rasterio.open(luke["canopy"]) as cr:
        hs, cs = hr.read(1), cr.read(1)
        valid = (hs < 254) & (cs < 254)
        tall_share = float(((hs >= 100) & valid).sum() / max(1, valid.sum()))
        # frozen safety-surface rule (safety_surface_016): 4 m grid
        n = int(np.ceil((bounds[2] - bounds[0]) / 4.0))
        cx = bounds[0] + (np.arange(n) + 0.5) * 4.0
        cy = bounds[1] + (np.arange(n) + 0.5) * 4.0
        sx, sy = np.meshgrid(cx, cy)
        step = (bounds[2] - bounds[0]) / (size - 1)
        ci = np.clip(((sx - bounds[0]) / step).astype(int), 0, size - 2)
        cj = np.clip(((sy - bounds[1]) / step).astype(int), 0, size - 2)
        terrain = np.maximum.reduce([dem[np.clip(cj + dj, 0, size - 1), np.clip(ci + di, 0, size - 1)]
                                     for dj in (0, 1, 2) for di in (0, 1, 2)])
        canopy = np.zeros_like(terrain)
        for row, col in zip(*np.nonzero((hs < 254) & (cs < 254) & (hs > 0) & (cs > 0))):
            hm = float(hs[row, col]) / 10.0
            e, nn = hr.xy(row, col)
            reach = 8.0 + max(0.4, 0.18 * hm) + 2.0
            near = (np.abs(sx - e) <= reach) & (np.abs(sy - nn) <= reach)
            canopy[near] = np.maximum(canopy[near], hm)
    surface = terrain - z0 + canopy
    relief = float(dem.max() - dem.min())
    span = substring(core, 0.0, SPAN_M)
    probes = [np.array(span.interpolate(s).coords[0]) for s in np.arange(0.0, SPAN_M + 1e-6, 2.0)]
    worst = 0.0
    for q in probes:
        c0 = int(np.floor((q[0] - 3.0 - bounds[0]) / 4.0))
        c1 = int(np.floor((q[0] + 3.0 - bounds[0]) / 4.0))
        r0 = int(np.floor((q[1] - 3.0 - bounds[1]) / 4.0))
        r1 = int(np.floor((q[1] + 3.0 - bounds[1]) / 4.0))
        worst = max(worst, float(surface[r0:r1 + 1, c0:c1 + 1].max()))
    h8 = relief >= H8_MIN_RELIEF_M and tall_share >= H8_MIN_TALL_SHARE
    h9 = worst <= H9_MAX_SURFACE_M
    info = dict(relief_m=relief, tall_canopy_share=tall_share, water_plane_N2000_m=z0,
                span_surface_max_m=worst, H8=bool(h8), H9=bool(h9), ok=bool(h8 and h9),
                dem_tiles=[str(p) for p in paths], luke={k: str(v) for k, v in luke.items()},
                world_bounds_epsg3067=bounds, world_center_epsg3067=center.tolist())
    return info, surface


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    order = candidates()
    to_wgs = Transformer.from_crs(3067, 4326, always_xy=True)
    node_xy = {r.record.as_dict()["uomapistei"]: tuple(r.shape.points[0])
               for r in shapefile.Reader(str(DATA / "uomaverkosto/Uomasolmupisteet")).iterShapeRecords()}
    water_places, cities = trs.load_places()
    tile_list = vrt_tiles()
    tile_boxes = [b for _, b in tile_list]
    tile_tree = STRtree(tile_boxes)
    # basin of each candidate from the whole national network
    network = [(r.record.as_dict()["paavesisto"], LineString(r.shape.points))
               for r in shapefile.Reader(str(DATA / "uomaverkosto/Uoma10")).iterShapeRecords()]
    net_tree = STRtree([g for _, g in network])
    log = dict(order=order, examined=[], selected=None)
    for name in order:
        anchor = [p for n, p, r in water_places if n == name][0]
        k = int(net_tree.nearest(anchor))
        basin, edge = network[k]
        entry = dict(name=name, anchor_xy=[anchor.x, anchor.y], basin=int(basin),
                     anchor_lat=float(to_wgs.transform(anchor.x, anchor.y)[1]))
        log["examined"].append(entry)
        if edge.distance(anchor) > trs.SNAP_MAX_M:
            entry["rejected"] = "anchor not within 250 m of the network"
            continue
        if basin in EXCLUDED_BASINS:
            entry["rejected"] = "excluded basin"
            continue
        print("examining", name, "basin", basin, flush=True)
        report = trs.evaluate_river(name, int(basin), node_xy, water_places, cities, tile_tree, tile_boxes, to_wgs)
        entry["screen_status"] = report["status"]
        entry["stem_length_m"] = report.get("stem_length_m")
        if not report.get("passing_windows"):
            entry["rejected"] = "no window passes H1-H5"
            continue
        stem = shape(report["stem_geometry"])
        ranked = []
        for w in report["passing_windows"]:
            lat = w["centroid_lon_lat"][1]
            h7 = all(abs(lat - p) >= MIN_LAT_DISTANCE for p in PREVIOUS_LATS)
            turn, seg = span_turn_deg(stem, w["start_m"], w["orientation"])
            w.update(H6_turn_deg=turn, H6=turn >= H6_MIN_TURN_DEG, H7=h7)
            if w["H6"] and h7:
                ranked.append((abs(w["span"]["share_wider"] - 0.35), w["start_m"],
                               w["orientation"] != "source", w, seg))
        ranked.sort(key=lambda r: r[:3])
        entry["windows_passing_H1_H7"] = len(ranked)
        if not ranked:
            entry["rejected"] = "no window passes H6-H7"
            continue
        banks = trs.Banks(stem)
        chosen = None
        entry["terrain_checks"] = []
        for _, _, _, w, seg in ranked[:MAX_WINDOWS_TERRAIN]:
            info, _ = terrain_gates(seg, stem, tile_list, banks.polygons)
            info.update(start_m=w["start_m"], orientation=w["orientation"])
            entry["terrain_checks"].append(info)
            print("   window", w["start_m"], w["orientation"], info.get("ok"), info.get("reason"),
                  info.get("relief_m"), info.get("tall_canopy_share"), info.get("span_surface_max_m"), flush=True)
            if info.get("ok"):
                chosen = (w, seg, info)
                break
        if chosen is None:
            entry["rejected"] = "no ranked window passes H8-H9"
            continue
        w, seg, info = chosen
        log["selected"] = dict(name=name, basin=int(basin), window=w, terrain=info,
                               core_geometry_epsg3067=json.loads(json.dumps(seg.__geo_interface__)),
                               stem_geometry_epsg3067=report["stem_geometry"],
                               anchor_scale_relevance=[a["scale_relevance"] for a in report["anchors"]])
        (OUT / f"{name.lower()}_windows.json").write_text(json.dumps(report, indent=1, default=str))
        break
    log["inputs_sha256"] = {"Paikannimet.gpkg": trs.sha256(DATA / "paikannimet_2020/Paikannimet.gpkg"),
                            "Uoma10.shp": trs.sha256(DATA / "uomaverkosto/Uoma10.shp"),
                            "JokiAlue10.shp": trs.sha256(DATA / "ranta10joet/JokiAlue10.shp")}
    log["protocol_sha256"] = trs.sha256(PROTOCOL)
    (OUT / "selection_result.json").write_text(json.dumps(log, indent=1, default=str))
    sel = log["selected"]
    print(json.dumps(dict(selected=None if sel is None else sel["name"],
                          window=None if sel is None else {k: sel["window"][k] for k in ("start_m", "orientation", "H6_turn_deg")},
                          terrain=None if sel is None else sel["terrain"],
                          examined=[(e["name"], e.get("rejected", "SELECTED" if sel and e["name"] == sel["name"] else "?"))
                                    for e in log["examined"]]), indent=1, default=str))


if __name__ == "__main__":
    main()
