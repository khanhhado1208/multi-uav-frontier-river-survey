"""Prior safety surface for SUCCESSOR-016 (offline, one-time per world).

Maximum surface height above the water plane on a 4 m world grid, from open
GIS data only:
  terrain  NLS DEM 2 m (the world input's DEM sample, before bed modelling)
  canopy   LUKE MS-NFI 2023 mean height (16 m cells, height > 0 and canopy
           cover > 0), spread over +-8 m in x and y (the within-cell tree
           position jitter) plus the crown radius 0.18 x height (at least
           0.4 m) plus half a 4 m cell

This is the only source a nadir camera allows for PREDICTED clearance at
flight height (SAFETY_CONTRACT_016). Caveat declared there: in this
simulator the same rasters also built the worlds, so the prediction is
idealised.

    python tools/map_assisted/safety_surface_016.py --world ounasjoki|aurajoki
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import rasterio

ROOT = Path(__file__).resolve().parents[2]
MAIN = Path.cwd()
WORLDS = {
    "ounasjoki": dict(inputs=MAIN / "results/analysis/CORRIDOR-SCREEN-007/candidate_inputs_01",
                      luke=MAIN / "results/analysis/CORRIDOR-SCREEN-007/sources_02"),
    "aurajoki": dict(inputs=ROOT / "results/analysis/TRANSFER-AURAJOKI/inputs_01",
                     luke=ROOT / "results/analysis/TRANSFER-AURAJOKI/luke_01"),
    "oulankajoki": dict(inputs=ROOT / "results/analysis/GENERALIZATION-018/world/inputs_01",
                        luke=ROOT / "results/analysis/GENERALIZATION-018/world/luke_01"),
}
OUT = ROOT / "configs/development/safety_surface"
CELL_M = 4.0


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def build(world, inputs=None, luke=None):
    w = WORLDS[world] if inputs is None else dict(inputs=Path(inputs).resolve(), luke=Path(luke).resolve())
    inputs = json.loads((w["inputs"] / "inputs.json").read_text())
    b = inputs["bounds_epsg3067"]
    origin = np.asarray(inputs["origin_epsg3067"], float)
    z0 = float(inputs["origin_height_N2000_m"])
    size = inputs["landscape_size"]
    dem = np.load(w["inputs"] / "dem_source_N2000_m.npy")          # (size, size), rows = north
    n = int(np.ceil((b[2] - b[0]) / CELL_M))
    xs = b[0] + (np.arange(n) + 0.5) * CELL_M                        # EPSG:3067 cell centres
    ys = b[1] + (np.arange(n) + 0.5) * CELL_M
    gx, gy = np.meshgrid(xs, ys)
    # terrain: max of the 2 m DEM samples inside each 4 m cell (and its border samples)
    step = (b[2] - b[0]) / (size - 1)
    ci = np.clip(((gx - b[0]) / step).astype(int), 0, size - 2)
    cj = np.clip(((gy - b[1]) / step).astype(int), 0, size - 2)
    terrain = np.maximum.reduce(
        [dem[np.clip(cj + dj, 0, size - 1), np.clip(ci + di, 0, size - 1)] for dj in (0, 1, 2) for di in (0, 1, 2)])
    canopy = np.zeros_like(terrain)
    with rasterio.open(w["luke"] / "height.tif") as hr, rasterio.open(w["luke"] / "canopy.tif") as cr:
        hs, cs = hr.read(1), cr.read(1)
        for row, col in zip(*np.nonzero((hs < 254) & (cs < 254) & (hs > 0) & (cs > 0))):
            hm = float(hs[row, col]) / 10.0
            e, nn = hr.xy(row, col)
            # trees sit within +-8 m of the cell centre in x and y; add the crown
            # radius and half of this 4 m cell
            reach = 8.0 + max(0.4, 0.18 * hm) + CELL_M / 2.0
            near = (np.abs(gx - e) <= reach) & (np.abs(gy - nn) <= reach)
            canopy[near] = np.maximum(canopy[near], hm)
    surface = terrain - z0 + canopy
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{world}_surface_4m.npz"
    np.savez_compressed(path, surface=surface.astype(np.float32),
                        origin_hado=np.array([b[0] - origin[0], b[1] - origin[1]]), cell_m=CELL_M)
    meta = dict(world=world, cell_m=CELL_M, grid=[n, n], bounds_epsg3067=b, origin_epsg3067=origin.tolist(),
                water_plane_N2000_m=z0, surface_max_m=float(surface.max()),
                share_above_22m=float((surface > 22.0).mean()),
                sources=dict(dem=str(w["inputs"] / "dem_source_N2000_m.npy"),
                             dem_sha256=sha256(w["inputs"] / "dem_source_N2000_m.npy"),
                             luke_height_sha256=sha256(w["luke"] / "height.tif"),
                             luke_canopy_sha256=sha256(w["luke"] / "canopy.tif")),
                output_sha256=sha256(path),
                caveat="In simulation these rasters also generated the world: predicted clearance is idealised.")
    (OUT / f"{world}_surface_4m.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta, indent=1))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--world", required=True, help="world key (file name); registered or with --inputs/--luke")
    p.add_argument("--inputs", default=None, help="world inputs_01 directory (unregistered world)")
    p.add_argument("--luke", default=None, help="LUKE directory (unregistered world)")
    a = p.parse_args()
    if a.inputs is None and a.world not in WORLDS:
        p.error(f"unknown world {a.world}; give --inputs and --luke")
    build(a.world, a.inputs, a.luke)
