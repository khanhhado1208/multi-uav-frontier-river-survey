"""Held-out second-river selection, exactly per the frozen protocol.

Implements docs/research/survey/SECOND_RIVER_SELECTION_PROTOCOL.md
(including Amendment A1). Reads source geometry only: NLS place names, SYKE
Uoma10 network and nodes, SYKE Ranta10 river areas, the NLS DEM 2 m mirror
tile listing, and the frozen Ounasjoki corridor polyline (for the centroid
used by the between-river score). No model, planner or simulator is touched.

Every threshold is a module constant copied from the protocol; nothing here
may be changed once the result has been written.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sqlite3
import struct
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import numpy as np
import shapefile
from pyproj import Transformer
from shapely import wkb
from shapely.geometry import LineString, Point, box, mapping, shape
from shapely.ops import substring, unary_union
from shapely.strtree import STRtree

ROOT = Path(__file__).resolve().parents[2]
DATA = Path("data/development/FINLAND-GIS-001")
PROTOCOL = ROOT / "docs/research/survey/SECOND_RIVER_SELECTION_PROTOCOL.md"
OUNASJOKI_SELECTION = (
    ROOT / "results/analysis/CORRIDOR-SCREEN-007/corridor_selection_01.json"
)

CANDIDATES = {"Aurajoki": 28, "Kemijoki": 65}
OUNASJOKI_BASIN = 65
WATERCOURSE_TYPE = 420
CITY_TYPE = 540

SNAP_MAX_M = 250.0
BANK_BUFFER_M = 2000.0
WINDOW_M = 2000.0
STRIDE_M = 500.0
STATION_SPACING_M = 25.0
SPAN_M = 450.0
LANE_SPACING_M = 71.11111111111111
H1_VALID_FRACTION = 0.90
H2_MIN_EACH_SIDE = 2
H2_SHARE_RANGE = (0.10, 0.60)
H3_P95_MAX_M = 4 * LANE_SPACING_M  # 284.4 m
H4_CITY_CLEARANCE_M = 2000.0
H5_MARGIN_M = 1000.0
TARGET_SPAN_SHARE = 0.35
E_TIE_MARGIN = 0.5
DOMINANCE_RATIO = 2.0


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def gpkg_point(blob: bytes) -> Point:
    """Decode a GeoPackage geometry blob (header + WKB)."""
    if blob[:2] != b"GP":
        raise ValueError("not a GeoPackage geometry")
    flags = blob[3]
    envelope = {0: 0, 1: 32, 2: 48, 3: 48, 4: 64}[(flags >> 1) & 0b111]
    geom = wkb.loads(blob[8 + envelope :])
    if geom.geom_type == "MultiPoint" and len(geom.geoms) == 1:
        geom = geom.geoms[0]
    if geom.geom_type != "Point":
        raise ValueError(f"unexpected place geometry {geom.geom_type}")
    return Point(geom.x, geom.y)


def load_places() -> tuple[list[tuple[str, Point, int]], list[tuple[str, Point]]]:
    connection = sqlite3.connect(DATA / "paikannimet_2020/Paikannimet.gpkg")
    rows = connection.execute(
        "select kirjoitusasu, paikkatyyppiKoodi, geom, mittakaavarelevanssiKoodi from Paikannimi "
        "where kieliKoodi = 'fin' and paikkatyyppiKoodi in (?, ?)",
        (WATERCOURSE_TYPE, CITY_TYPE),
    ).fetchall()
    water = [(n, gpkg_point(g), r) for n, t, g, r in rows if t == WATERCOURSE_TYPE]
    cities = [(n, gpkg_point(g)) for n, t, g, _ in rows if t == CITY_TYPE]
    return water, cities


class Basin:
    """Directed Uoma10 network of one main basin (upstream -> downstream)."""

    def __init__(self, basin: int, node_xy: dict[int, tuple[float, float]]):
        self.edges: dict[int, dict] = {}
        for row in shapefile.Reader(str(DATA / "uomaverkosto/Uoma10")).iterShapeRecords():
            record = row.record.as_dict()
            if record["paavesisto"] != basin:
                continue
            line = LineString(row.shape.points)
            up, down = record["uomapistei"], record["uomapist00"]
            if up in node_xy and Point(node_xy[up]).distance(
                Point(line.coords[-1])
            ) < Point(node_xy[up]).distance(Point(line.coords[0])):
                line = LineString(list(line.coords)[::-1])
            self.edges[int(record["objectid"])] = {
                "line": line, "up": up, "down": down,
            }
        self.ids = sorted(self.edges)
        self.tree = STRtree([self.edges[i]["line"] for i in self.ids])
        self.incoming: dict[int, list[int]] = defaultdict(list)
        self.outgoing: dict[int, list[int]] = defaultdict(list)
        for i in self.ids:
            self.incoming[self.edges[i]["down"]].append(i)
            self.outgoing[self.edges[i]["up"]].append(i)
        self._upstream_cache: dict[int, float] = {}

    def nearest(self, point: Point) -> tuple[int, float]:
        index = int(self.tree.nearest(point))
        edge = self.ids[index]
        return edge, self.edges[edge]["line"].distance(point)

    def upstream_length(self, edge: int) -> float:
        """Total network length upstream of and including `edge` (iterative)."""
        if edge in self._upstream_cache:
            return self._upstream_cache[edge]
        stack, on_stack = [edge], {edge}
        while stack:
            current = stack[-1]
            parents = [
                p for p in self.incoming[self.edges[current]["up"]]
                if p not in self._upstream_cache and p not in on_stack
            ]
            if parents:
                stack.extend(parents)
                on_stack.update(parents)
                continue
            stack.pop()
            total = self.edges[current]["line"].length + sum(
                self._upstream_cache.get(p, 0.0)
                for p in self.incoming[self.edges[current]["up"]]
            )
            self._upstream_cache[current] = total
        return self._upstream_cache[edge]


def trace_main_stem(basin: Basin, anchor_edge: int, claimed: dict[int, set[str]],
                    name: str) -> tuple[list[int], dict]:
    """Amendment A1/A2 main-stem tracing from one anchor edge."""
    def foreign(edge: int) -> bool:
        return bool(claimed.get(edge, set()) - {name})

    stops = {}
    upstream, seen = [], {anchor_edge}
    current = anchor_edge
    while True:
        parents = [p for p in basin.incoming[basin.edges[current]["up"]] if p not in seen]
        if not parents:
            stops["upstream"] = "SOURCE"
            break
        ranked = sorted(parents, key=lambda p: (-basin.upstream_length(p), p))
        best = ranked[0]
        if len(ranked) > 1 and basin.upstream_length(best) < (
            DOMINANCE_RATIO * basin.upstream_length(ranked[1])
        ):
            stops["upstream"] = "AMBIGUOUS_CONFLUENCE"
            break
        if foreign(best):
            stops["upstream"] = f"NAME_GUARD:{sorted(claimed[best] - {name})}"
            break
        upstream.append(best)
        seen.add(best)
        current = best
    downstream = []
    current = anchor_edge
    while True:
        node = basin.edges[current]["down"]
        children = sorted(c for c in basin.outgoing[node] if c not in seen)
        if not children:
            stops["downstream"] = "OUTLET"
            break
        others = [p for p in basin.incoming[node] if p != current]
        if any(basin.upstream_length(p) > basin.upstream_length(current) for p in others):
            stops["downstream"] = "JOINS_LARGER_RIVER"
            break
        if foreign(children[0]):
            stops["downstream"] = f"NAME_GUARD:{sorted(claimed[children[0]] - {name})}"
            break
        downstream.append(children[0])
        seen.add(children[0])
        current = children[0]
    return upstream[::-1] + [anchor_edge] + downstream, stops


def join_edges(basin: Basin, edges: list[int]) -> tuple[LineString, float]:
    coords: list[tuple[float, float]] = []
    max_gap = 0.0
    for edge in edges:
        part = list(basin.edges[edge]["line"].coords)
        if coords:
            max_gap = max(max_gap, Point(coords[-1]).distance(Point(part[0])))
            if Point(coords[-1]).distance(Point(part[0])) < 1e-6:
                part = part[1:]
        coords.extend(part)
    return LineString(coords), max_gap


class Banks:
    def __init__(self, stem: LineString):
        region = stem.buffer(BANK_BUFFER_M)
        polygons = []
        for row in shapefile.Reader(str(DATA / "ranta10joet/JokiAlue10")).iterShapeRecords():
            if not region.intersects(box(*row.shape.bbox)):
                continue
            polygon = shape(row.shape.__geo_interface__)
            if polygon.intersects(region):
                polygons.append(polygon)
        self.polygons = polygons
        self.tree = STRtree(polygons)

    def cross(self, section: LineString):
        hits = self.tree.query(section, predicate="intersects")
        if len(hits) == 0:
            return None
        return section.intersection(unary_union([self.polygons[i] for i in hits]))


def station_width(line: LineString, banks: Banks, s: float) -> float | None:
    """ounasjoki_corridor_screen.widths rule at one station (verbatim logic)."""
    point = line.interpolate(s)
    before = np.array(line.interpolate(max(0, s - 10)).coords[0])
    after = np.array(line.interpolate(min(line.length, s + 10)).coords[0])
    tangent = after - before
    if np.linalg.norm(tangent) < 1e-8:
        return None
    normal = np.array([-tangent[1], tangent[0]]) / np.linalg.norm(tangent)
    p = np.array(point.coords[0])
    cross = banks.cross(LineString([p - 1000 * normal, p + 1000 * normal]))
    if cross is None or cross.is_empty:
        return None
    parts = list(cross.geoms) if hasattr(cross, "geoms") else [cross]
    valid = [
        g.length for g in parts
        if g.geom_type == "LineString" and g.distance(point) < 0.01 and 0 < g.length < 1999
    ]
    return valid[0] if len(valid) == 1 else None


def dem_tiles() -> list:
    vrt = ET.parse(DATA / "hado_dem2m_direct.vrt").getroot()
    t = [float(v) for v in vrt.findtext("GeoTransform").split(",")]
    tiles = []
    for source in list(vrt.iter("ComplexSource")) + list(vrt.iter("SimpleSource")):
        rect = source.find("DstRect")
        if source.findtext("SourceFilename") is None or rect is None:
            continue
        x = t[0] + float(rect.attrib["xOff"]) * t[1]
        y = t[3] + float(rect.attrib["yOff"]) * t[5]
        x2 = x + float(rect.attrib["xSize"]) * t[1]
        y2 = y + float(rect.attrib["ySize"]) * t[5]
        tiles.append(box(min(x, x2), min(y, y2), max(x, x2), max(y, y2)))
    return tiles


def span_stats(widths: list[float | None]) -> dict:
    valid = [w for w in widths if w is not None]
    wider = sum(w > LANE_SPACING_M for w in valid)
    return {
        "valid": len(valid),
        "wider": wider,
        "narrower": sum(w < LANE_SPACING_M for w in valid),
        "share_wider": wider / len(valid) if valid else None,
        "p95_m": float(np.percentile(valid, 95)) if valid else None,
    }


def evaluate_river(name: str, basin_id: int, node_xy, water_places, cities,
                   tile_tree, tile_boxes, to_wgs) -> dict:
    basin = Basin(basin_id, node_xy)
    anchors = [(p, r) for n, p, r in water_places if n == name]
    own_relevance = max((r for _, r in anchors), default=0)
    claimed: dict[int, set[str]] = defaultdict(set)
    for other, point, relevance in water_places:
        if relevance < own_relevance:
            continue
        edge, distance = basin.nearest(point)
        if distance <= SNAP_MAX_M:
            claimed[edge].add(other)
    snapped = []
    for point, relevance in anchors:
        edge, distance = basin.nearest(point)
        snapped.append({"xy": [point.x, point.y], "edge": edge, "scale_relevance": relevance,
                        "distance_m": distance, "used": distance <= SNAP_MAX_M})
    report = {"river": name, "basin": basin_id, "anchors": snapped,
              "basin_edges": len(basin.ids)}
    used = [a for a in snapped if a["used"]]
    if len(used) != 1:
        report["status"] = f"IDENTIFICATION_FAILED_{len(used)}_USABLE_ANCHORS"
        report["passing_windows"] = []
        return report
    edges, stops = trace_main_stem(basin, used[0]["edge"], claimed, name)
    stem, max_gap = join_edges(basin, edges)
    report.update({"stem_edges": edges, "trace_stops": stops,
                   "stem_length_m": stem.length, "stem_max_joint_gap_m": max_gap,
                   "stem_geometry": mapping(stem)})
    banks = Banks(stem)
    report["bank_polygons"] = len(banks.polygons)
    n_stations = int(round(WINDOW_M / STATION_SPACING_M))
    stations = np.arange(STATION_SPACING_M / 2, stem.length, STATION_SPACING_M)
    width_at = {}
    city_points = [p for _, p in cities]
    windows, passing = [], []
    span_n = int(round(SPAN_M / STATION_SPACING_M))
    for start in np.arange(0.0, stem.length - WINDOW_M + 1e-6, STRIDE_M):
        first = int(round(start / STATION_SPACING_M))
        ws = []
        for j in range(first, first + n_stations):
            if j not in width_at:
                width_at[j] = station_width(stem, banks, float(stations[j]))
            ws.append(width_at[j])
        valid = [w for w in ws if w is not None]
        window_share = (sum(w > LANE_SPACING_M for w in valid) / len(valid)) if valid else None
        segment = substring(stem, float(start), float(start + WINDOW_M))
        h1 = len(valid) / n_stations >= H1_VALID_FRACTION
        city_distance = min(segment.distance(p) for p in city_points)
        h4 = city_distance >= H4_CITY_CLEARANCE_M
        need = box(*segment.bounds).buffer(H5_MARGIN_M, join_style=2)
        near = [tile_boxes[i] for i in tile_tree.query(need)]
        h5 = bool(near) and unary_union(near).buffer(1e-6).covers(need)
        centroid = to_wgs.transform(*segment.interpolate(0.5, normalized=True).coords[0])
        for orientation, span in (("source", ws[:span_n]), ("reversed", ws[::-1][:span_n])):
            stats = span_stats(span)
            h2 = (stats["wider"] >= H2_MIN_EACH_SIDE and stats["narrower"] >= H2_MIN_EACH_SIDE
                  and window_share is not None
                  and H2_SHARE_RANGE[0] <= window_share <= H2_SHARE_RANGE[1])
            h3 = stats["p95_m"] is not None and stats["p95_m"] <= H3_P95_MAX_M
            row = {
                "start_m": float(start), "orientation": orientation,
                "valid_fraction": len(valid) / n_stations,
                "window_share_wider": window_share,
                "span": stats, "city_distance_m": city_distance,
                "centroid_lon_lat": list(centroid),
                "H1": h1, "H2": bool(h2), "H3": bool(h3), "H4": h4, "H5": h5,
            }
            row["pass"] = all(row[k] for k in ("H1", "H2", "H3", "H4", "H5"))
            windows.append(row)
            if row["pass"]:
                passing.append(row)
    report["window_count"] = len(windows) // 2
    report["windows"] = windows
    report["passing_windows"] = passing
    report["stations"] = {
        str(j): w for j, w in sorted(width_at.items())
    }
    if passing:
        chosen = sorted(passing, key=lambda r: (
            abs(r["span"]["share_wider"] - TARGET_SPAN_SHARE), r["start_m"],
            r["orientation"] != "source"))[0]
        report["chosen_window"] = chosen
        report["chosen_window_geometry"] = mapping(
            substring(stem, chosen["start_m"], chosen["start_m"] + WINDOW_M))
    report["status"] = "PASSING_WINDOW_FOUND" if passing else "NO_PASSING_WINDOW"
    return report


def ounasjoki_centroid_lat(to_wgs) -> float:
    selection = json.loads(OUNASJOKI_SELECTION.read_text())

    def find_line(node):
        if isinstance(node, dict):
            if node.get("type") == "LineString" and "coordinates" in node:
                return node
            for value in node.values():
                found = find_line(value)
                if found:
                    return found
        if isinstance(node, list):
            for value in node:
                found = find_line(value)
                if found:
                    return found
        return None

    line = shape(find_line(selection))
    return to_wgs.transform(*line.interpolate(0.5, normalized=True).coords[0])[1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "results/analysis/TRANSFER-RIVER-SELECTION")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    to_wgs = Transformer.from_crs(3067, 4326, always_xy=True)
    node_xy = {
        row.record.as_dict()["uomapistei"]: tuple(row.shape.points[0])
        for row in shapefile.Reader(str(DATA / "uomaverkosto/Uomasolmupisteet")).iterShapeRecords()
    }
    water_places, cities = load_places()
    tile_boxes = dem_tiles()
    tile_tree = STRtree(tile_boxes)
    ounas_lat = ounasjoki_centroid_lat(to_wgs)
    rivers = {}
    for name, basin_id in CANDIDATES.items():
        report = evaluate_river(name, basin_id, node_xy, water_places, cities,
                                tile_tree, tile_boxes, to_wgs)
        (args.out / f"{name.lower()}_windows.json").write_text(json.dumps(report, indent=1))
        rivers[name] = report
        print(name, report["status"], len(report["passing_windows"]), flush=True)
    passing = [n for n, r in rivers.items() if r["passing_windows"]]
    scores = {}
    for name in passing:
        lat = rivers[name]["chosen_window"]["centroid_lon_lat"][1]
        scores[name] = abs(lat - ounas_lat) + (1.0 if CANDIDATES[name] != OUNASJOKI_BASIN else 0.0)
    if len(passing) == 1:
        decision, selected = "RULE_1_SINGLE_PASSING_RIVER", passing[0]
    elif len(passing) == 2:
        a, b = sorted(scores, key=scores.get, reverse=True)
        if scores[a] - scores[b] < E_TIE_MARGIN:
            decision, selected = "RULE_2_TIE_ASK_PI", None
        else:
            decision, selected = "RULE_2_HIGHER_E", a
    else:
        decision, selected = "RULE_3_NONE_PASS_ASK_PI", None
    summary = {
        "protocol": str(PROTOCOL.relative_to(ROOT)),
        "protocol_sha256": sha256(PROTOCOL),
        "inputs_sha256": {
            "Paikannimet.gpkg": sha256(DATA / "paikannimet_2020/Paikannimet.gpkg"),
            "Uoma10.shp": sha256(DATA / "uomaverkosto/Uoma10.shp"),
            "Uoma10.dbf": sha256(DATA / "uomaverkosto/Uoma10.dbf"),
            "Uomasolmupisteet.shp": sha256(DATA / "uomaverkosto/Uomasolmupisteet.shp"),
            "JokiAlue10.shp": sha256(DATA / "ranta10joet/JokiAlue10.shp"),
            "hado_dem2m_direct.vrt": sha256(DATA / "hado_dem2m_direct.vrt"),
        },
        "place_type_codes": {"watercourse": WATERCOURSE_TYPE, "town_or_city": CITY_TYPE},
        "ounasjoki_centroid_lat": ounas_lat,
        "rivers": {
            n: {k: r.get(k) for k in ("status", "basin", "anchors", "trace_stops",
                                      "stem_length_m", "stem_max_joint_gap_m",
                                      "bank_polygons", "window_count", "chosen_window")}
            | {"passing_window_count": len(r["passing_windows"]),
               "criterion_pass_counts": {
                   k: sum(w[k] for w in r.get("windows", [])) for k in ("H1", "H2", "H3", "H4", "H5")}}
            for n, r in rivers.items()
        },
        "E_scores": scores,
        "decision": decision,
        "selected_river": selected,
        "selected_window": rivers[selected]["chosen_window"] if selected else None,
        "selected_window_geometry_epsg3067": rivers[selected]["chosen_window_geometry"] if selected else None,
    }
    (args.out / "selection_result.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: summary[k] for k in ("decision", "selected_river", "E_scores")}))


if __name__ == "__main__":
    main()
