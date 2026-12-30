"""Build the MAP-GEOM controller-visible corridor prior (offline, one-time).

Reads ONLY:
  - the already frozen, already-admitted corridor source centerline
    (results/analysis/CORRIDOR-SCREEN-007/corridor_selection_01.json,
    sha256-verified below): the exact SYKE Uoma10-derived 86-vertex, 2000.0 m
    EPSG:3067 polyline for the already-selected candidate
    `run000_s002000_l2000`. This IS the SYKE Uoma10 source geometry for this
    corridor; it is not re-derived from the raw network shapefile to avoid
    any risk of silently diverging from the corridor the packaged Unreal
    world was actually built from.
  - the raw SYKE Ranta10 `JokiAlue10` river-area polygon shapefile (local,
    untracked, CC BY 4.0), for coarse width sampling only.

Writes:
  - results/analysis/MAP-GEOM-010/map_prior_manifest.json (provenance)
  - configs/development/corridor_survey/corridor_prior_010.json (frozen prior)

Never reads: P_TASK, WaterInfo, the authored Unreal water spline, the
orthophoto, DEM, LUKE, CORINE, Natura, or any evaluator-side file, per
docs/research/survey/MAP_ASSISTED_SURVEY_FREEZE.md section 2.

Per the freeze (section 2.1): the prior centerline is the source polyline
RESAMPLED at 25 m arc-length spacing (vertex positions only, no smoothing),
and width is ONE VALUE PER 200 M BLOCK, the block median of JokiAlue10
bank-to-bank chord widths, rounded UP to the next 10 m.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import shapefile
from shapely.geometry import LineString, box, shape
from shapely.ops import unary_union
from shapely.prepared import prep

ROOT = Path(__file__).resolve().parents[2]
CORRIDOR_SELECTION_PATH = (
    ROOT / "results/analysis/CORRIDOR-SCREEN-007/corridor_selection_01.json"
)
CORRIDOR_SELECTION_SHA256 = (
    "c22a367059cae80b8b4bce61aca8279cd259fa275b753f86cb5ce8043e592cac"
)
GIS_RELATIVE_PATH = "data/development/FINLAND-GIS-001/ranta10joet/JokiAlue10"
GEOREFERENCE_PATH = (
    ROOT / "configs/development/camera/pilot_georeference_006.json"
)
CANDIDATE_INPUTS_PATH = (
    ROOT / "results/analysis/CORRIDOR-SCREEN-007/candidate_inputs_01/inputs.json"
)

PRIOR_RESAMPLE_SPACING_M = 25.0
WIDTH_BLOCK_SPACING_M = 200.0
WIDTH_STATION_SPACING_M = 25.0  # cross-section sampling density within a block
WIDTH_ROUND_UP_M = 10.0
RECOVERY_RADIUS_M = 15.0
SURVEY_ALTITUDE_HADO_Z_M = 25.02899169921875  # frozen F0 altitude, unchanged
BANK_MARGIN_M = 0.0
REGISTRATION_MARGIN_M = (
    0.0  # deferred: realistic map-error sizing is UNSIZED (freeze section 6.2)
)


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _shapefile_component_paths(base: Path) -> list[Path]:
    return [base.with_suffix(ext) for ext in (".shp", ".shx", ".dbf", ".prj", ".cpg")]


def load_frozen_source_centerline() -> np.ndarray:
    """The exact, already-admitted 86-vertex EPSG:3067 polyline. Verified
    byte-identical to the pinned selection before use.
    """
    actual_sha = _sha256(CORRIDOR_SELECTION_PATH)
    if actual_sha != CORRIDOR_SELECTION_SHA256:
        raise RuntimeError(
            f"corridor_selection_01.json sha256 mismatch: expected "
            f"{CORRIDOR_SELECTION_SHA256}, got {actual_sha}. Refusing to build "
            "a prior from a corridor selection that may have changed."
        )
    data = json.loads(CORRIDOR_SELECTION_PATH.read_text())
    coords = data["source_geometry"]["geometry"]["coordinates"]
    return np.asarray(coords, dtype=float)


def resample_polyline(
    vertices: np.ndarray, spacing_m: float
) -> tuple[np.ndarray, np.ndarray]:
    """Piecewise-linear resample at fixed arc-length spacing (measured along
    the ORIGINAL source polyline, so sample points are evenly spaced along
    the true curve), endpoints exact.

    The returned `s` coordinate is then RECOMPUTED from the cumulative
    STRAIGHT-LINE distance between the resampled points themselves (per
    freeze section 4.1: s_i = s_{i-1} + ||p_i - p_{i-1}||, on the resampled
    vertices p_i) -- NOT inherited from the original polyline's own arc
    length. A piecewise-linear resampling of a curved line is a chord
    approximation, so the resampled polyline's own total length is always
    <= the original source length; this recomputation keeps `s` internally
    consistent with the actual vertices stored in the prior (exactly the
    same kind of coarsening already accepted elsewhere in this project,
    e.g. the source polyline's own 2000.0 m coarse chainage vs. the denser
    authored world spline's 2373.55 m -- see corridor_selection_01.json /
    HADO_U_V009_TECHNICAL_HANDOFF.md section B).
    """
    seg = np.diff(vertices, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    total = cum[-1]
    n = int(math.floor(total / spacing_m))
    targets = np.arange(0, n + 1) * spacing_m
    if targets[-1] < total - 1e-9:
        targets = np.concatenate([targets, [total]])
    else:
        targets[-1] = total
    out = np.empty((len(targets), 2))
    for i, s in enumerate(targets):
        idx = np.searchsorted(cum, s, side="right") - 1
        idx = min(max(idx, 0), len(seg_len) - 1)
        local = s - cum[idx]
        frac = 0.0 if seg_len[idx] < 1e-12 else local / seg_len[idx]
        out[i] = vertices[idx] + frac * seg[idx]
    out_seg_len = np.linalg.norm(np.diff(out, axis=0), axis=1)
    s_resampled = np.concatenate([[0.0], np.cumsum(out_seg_len)])
    return out, s_resampled


def load_river_area_union(bbox_epsg3067, jokialue10_shp: Path) -> shape:
    reader = shapefile.Reader(str(jokialue10_shp))
    query_box = box(*bbox_epsg3067)
    prepared = prep(query_box)
    polys = []
    for row in reader.iterShapeRecords():
        if prepared.intersects(box(*row.shape.bbox)):
            polys.append(shape(row.shape.__geo_interface__))
    if not polys:
        raise RuntimeError("No JokiAlue10 polygons intersect the corridor bbox")
    return unary_union(polys)


def sample_width_at_station(line: LineString, s: float, water) -> float | None:
    """Cross-section chord width (m) through the water polygon at arc length
    s along `line`, using only the component containing the station point --
    same method already used by tools/ounasjoki_corridor_screen.py.
    """
    point = line.interpolate(s)
    before = np.array(line.interpolate(max(0.0, s - 10.0)).coords[0])
    after = np.array(line.interpolate(min(line.length, s + 10.0)).coords[0])
    tangent = after - before
    norm = np.linalg.norm(tangent)
    if norm < 1e-8:
        return None
    normal = np.array([-tangent[1], tangent[0]]) / norm
    p = np.array(point.coords[0])
    cross = LineString([p - 1000 * normal, p + 1000 * normal]).intersection(water)
    parts = list(cross.geoms) if hasattr(cross, "geoms") else [cross]
    valid = [
        g.length
        for g in parts
        if g.geom_type == "LineString"
        and g.distance(point) < 0.01
        and 0 < g.length < 1999
    ]
    return valid[0] if len(valid) == 1 else None


def build_width_blocks(source_line: LineString, water, length_m: float) -> list[dict]:
    # tolerance: a float hair over a block multiple must not add an empty block
    n_blocks = int(math.ceil(length_m / WIDTH_BLOCK_SPACING_M - 1e-9))
    blocks = []
    for b in range(n_blocks):
        s_start = b * WIDTH_BLOCK_SPACING_M
        s_end = min((b + 1) * WIDTH_BLOCK_SPACING_M, length_m)
        stations = np.arange(s_start, s_end, WIDTH_STATION_SPACING_M)
        samples = []
        for s in stations:
            w = sample_width_at_station(source_line, float(s), water)
            if w is not None:
                samples.append(w)
        if not samples:
            raise RuntimeError(
                f"No valid width samples in block [{s_start},{s_end}) m; "
                "cannot build the coarse width prior for this block."
            )
        median_w = float(np.median(samples))
        rounded_w = float(math.ceil(median_w / WIDTH_ROUND_UP_M) * WIDTH_ROUND_UP_M)
        blocks.append(
            {
                "s_start_m": float(s_start),
                "s_end_m": float(s_end),
                "sample_count": len(samples),
                "median_raw_width_m": median_w,
                "width_m": rounded_w,
            }
        )
    return blocks


def run(output_manifest: Path, output_prior: Path, gis_root: Path) -> dict:
    jokialue10_shp = gis_root / GIS_RELATIVE_PATH
    for ext in (".shp", ".dbf"):
        if not jokialue10_shp.with_suffix(ext).is_file():
            raise SystemExit(
                f"corridor_prior_build.py: error: {jokialue10_shp.with_suffix(ext)} "
                "not found. The raw SYKE JokiAlue10 shapefile is local/untracked "
                "and does not exist in every worktree. Pass --gis-root pointing "
                "at a checkout that has data/development/FINLAND-GIS-001/ "
                "(e.g. the primary checkout), e.g. "
                "--gis-root ."
            )

    georef = json.loads(GEOREFERENCE_PATH.read_text())
    origin_e, origin_n = georef["origin_epsg3067"]
    origin_h = georef["origin_height_N2000_m"]

    source_vertices_3067 = load_frozen_source_centerline()
    source_line = LineString(source_vertices_3067)
    source_length_m = source_line.length

    resampled_3067, s_values = resample_polyline(
        source_vertices_3067, PRIOR_RESAMPLE_SPACING_M
    )
    length_m = float(s_values[-1])
    # HADO local frame: x = grid east, y = grid north (georeference.py convention).
    vertices_hado = resampled_3067 - np.array([origin_e, origin_n])

    minx, miny, maxx, maxy = source_line.bounds
    pad = 200.0
    water = load_river_area_union(
        (minx - pad, miny - pad, maxx + pad, maxy + pad), jokialue10_shp
    )
    # Width stations are sampled by walking the SOURCE polyline (matching
    # the already-established width-sampling methodology from
    # tools/ounasjoki_corridor_screen.py), so block boundaries are first
    # computed in the source's own arc length, then rescaled onto the
    # resampled prior's (slightly shorter, chord-approximated) own s domain
    # so width_blocks tile exactly [0, length_m] -- see resample_polyline's
    # docstring for why the two lengths differ.
    width_blocks = build_width_blocks(source_line, water, source_length_m)
    rescale = length_m / source_length_m
    for block in width_blocks:
        block["s_start_m"] *= rescale
        block["s_end_m"] *= rescale
    width_blocks[-1]["s_end_m"] = length_m

    launch_hado_m = [
        float(vertices_hado[0, 0]),
        float(vertices_hado[0, 1]),
        SURVEY_ALTITUDE_HADO_Z_M,
    ]
    recovery_center_hado_m = [
        float(vertices_hado[-1, 0]),
        float(vertices_hado[-1, 1]),
        SURVEY_ALTITUDE_HADO_Z_M,
    ]

    prior = {
        "status": "MAP_GEOM_CORRIDOR_PRIOR_010_I0",
        "condition": "I0_near_aligned_sanity_reference",
        "crs": "EPSG:3067",
        "hado_local_frame": {
            "origin_epsg3067": [origin_e, origin_n],
            "origin_height_N2000_m": origin_h,
            "axes": "x=grid east (m), y=grid north (m), z=up (m)",
        },
        "length_m": length_m,
        "source_polyline_length_m": source_length_m,
        "length_m_note": (
            "length_m is the RESAMPLED (coarse) prior centerline's own "
            "straight-segment arc length, per freeze section 4.1's own "
            "definition (s_i on the resampled vertices) -- not the source "
            "polyline's arc length (source_polyline_length_m, "
            f"{source_length_m:.3f} m). A piecewise-linear resample of a "
            "curved line is always <= the original length; width_blocks "
            "were sampled along the source polyline then rescaled onto "
            "this coordinate so they tile [0, length_m] exactly."
        ),
        "resample_spacing_m": PRIOR_RESAMPLE_SPACING_M,
        "vertices_hado_m": vertices_hado.tolist(),
        "s_values_m": s_values.tolist(),
        "altitude_hado_z_m": SURVEY_ALTITUDE_HADO_Z_M,
        "width_block_spacing_m": WIDTH_BLOCK_SPACING_M,
        "width_blocks": width_blocks,
        "bank_margin_m": BANK_MARGIN_M,
        "registration_margin_m": REGISTRATION_MARGIN_M,
        "registration_margin_note": (
            "0 m: realistic map-error sizing (freeze section 6.2) is UNSIZED "
            "-- no authoritative SYKE positional-accuracy figure was found. "
            "The upward rounding of block widths to the next 10 m is the "
            "only margin applied at this stage. This is a documented "
            "limitation, not a claim of exact registration."
        ),
        "launch_hado_m": launch_hado_m,
        "recovery_center_hado_m": recovery_center_hado_m,
        "recovery_radius_m": RECOVERY_RADIUS_M,
        "source_corridor_selection": {
            "path": str(CORRIDOR_SELECTION_PATH.relative_to(ROOT)),
            "sha256": CORRIDOR_SELECTION_SHA256,
            "candidate": "run000_s002000_l2000",
        },
    }

    manifest = {
        "status": "MAP_GEOM_PRIOR_MANIFEST_010",
        "built_utc": datetime.now(timezone.utc).isoformat(),
        "allowed_prior_fields_per_freeze": [
            "SYKE Uoma10 coarse river centerline (resampled 25 m)",
            "start at s=0",
            "intended end at s=L",
            "EPSG:3067",
            "HADO local metric frame",
            "coarse width: one value per 200 m block, median JokiAlue10, "
            "rounded up to 10 m",
            "launch at frozen F0",
            "recovery zone within 15 m of end point",
        ],
        "excluded_sources": [
            "evaluator truth",
            "P_TASK",
            "WaterInfo truth",
            "exact authored Unreal water spline",
            "exact current water polygon",
            "future observations",
            "post-hoc corrected geometry",
            "orthophoto as controller truth",
            "Google imagery/content",
        ],
        "sources": [
            {
                "name": "Frozen admitted corridor source centerline (SYKE "
                "Uoma10-derived)",
                "path": str(CORRIDOR_SELECTION_PATH.relative_to(ROOT)),
                "sha256": CORRIDOR_SELECTION_SHA256,
                "bytes": CORRIDOR_SELECTION_PATH.stat().st_size,
                "role": "source centerline geometry (already frozen/admitted; "
                "not re-derived)",
            },
            {
                "name": "SYKE Ranta10 JokiAlue10 (river area polygons)",
                "license": "CC BY 4.0",
                "attribution": "Contains Finnish Environment Institute (SYKE) "
                "Ranta10 data",
                "files": [
                    {
                        "path": GIS_RELATIVE_PATH + p.suffix,
                        "gis_root": str(gis_root),
                        "sha256": _sha256(p),
                        "bytes": p.stat().st_size,
                    }
                    for p in _shapefile_component_paths(jokialue10_shp)
                    if p.exists()
                ],
                "dataset_reference_document": (
                    "https://geoportal.ymparisto.fi/meta/julkinen/Dokumentit/"
                    "ranta10.pdf"
                ),
                "dataset_reference_date": "2021-09-14",
                "source_scale": (
                    "1:5,000-1:10,000 (from NLS Topographic Database 2000-2008)"
                ),
                "positional_accuracy_m": None,
                "positional_accuracy_note": (
                    "No numeric positional accuracy is stated in the SYKE Ranta10 "
                    "metadata reference document. registration_margin_m is 0 "
                    "pending an authoritative figure (freeze section 6.2)."
                ),
                "role": "coarse width sampling only (section 2.1)",
            },
            {
                "name": "pilot_georeference_006.json (HADO local frame origin)",
                "path": str(GEOREFERENCE_PATH.relative_to(ROOT)),
                "sha256": _sha256(GEOREFERENCE_PATH),
                "role": "EPSG:3067 -> HADO local frame transform parameters",
            },
        ],
        "derivation_parameters": {
            "resample_spacing_m": PRIOR_RESAMPLE_SPACING_M,
            "width_block_spacing_m": WIDTH_BLOCK_SPACING_M,
            "width_station_spacing_m": WIDTH_STATION_SPACING_M,
            "width_round_up_m": WIDTH_ROUND_UP_M,
            "recovery_radius_m": RECOVERY_RADIUS_M,
            "survey_altitude_hado_z_m": SURVEY_ALTITUDE_HADO_Z_M,
            "bank_margin_m": BANK_MARGIN_M,
            "registration_margin_m": REGISTRATION_MARGIN_M,
        },
        "output_prior_path": str(output_prior.relative_to(ROOT)),
    }

    output_prior.parent.mkdir(parents=True, exist_ok=True)
    output_prior.write_text(json.dumps(prior, indent=2))
    manifest["output_prior_sha256"] = _sha256(output_prior)

    output_manifest.parent.mkdir(parents=True, exist_ok=True)
    output_manifest.write_text(json.dumps(manifest, indent=2))
    return {"prior": prior, "manifest": manifest}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-manifest",
        type=Path,
        default=ROOT / "results/analysis/MAP-GEOM-010/map_prior_manifest.json",
    )
    parser.add_argument(
        "--output-prior",
        type=Path,
        default=ROOT / "configs/development/corridor_survey/corridor_prior_010.json",
    )
    parser.add_argument(
        "--gis-root",
        type=Path,
        default=ROOT,
        help="Checkout containing data/development/FINLAND-GIS-001/ (the raw SYKE "
        "shapefiles are local/untracked and not present in every worktree); "
        "defaults to this worktree's own root.",
    )
    args = parser.parse_args()
    result = run(args.output_manifest, args.output_prior, args.gis_root)
    print(f"length_m={result['prior']['length_m']:.3f}")
    print(f"n_vertices={len(result['prior']['vertices_hado_m'])}")
    print(f"n_width_blocks={len(result['prior']['width_blocks'])}")
    for b in result["prior"]["width_blocks"]:
        print(
            f"  [{b['s_start_m']:.0f},{b['s_end_m']:.0f}) n={b['sample_count']} "
            f"median_raw={b['median_raw_width_m']:.2f} width={b['width_m']:.0f}"
        )
