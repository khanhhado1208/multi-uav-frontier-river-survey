"""Explicit GIS-grid/local-world/backend transforms for Finnish testbeds.

HADO world axes here are grid east, grid north, up in metres. They are NOT a
true-geodetic ENU tangent plane: TM35FIN meridian convergence/scale remain part
of the map projection. Project AirSim receives these axes as local NED; direct
Unreal transforms are centimetres, north/east/up. Do not use backend geographic
APIs to reinterpret this deliberately local mapping.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def _xyz(value):
    result = np.asarray(value, dtype=float)
    if result.shape[-1:] != (3,) or not np.isfinite(result).all():
        raise ValueError("Expected finite (..., 3) coordinates")
    return result


@dataclass(frozen=True)
class FinnishFrame:
    """Frozen EPSG:3067 origin (E,N,H), with explicit vertical datum.

    Geographic input/output order is longitude, latitude, height. Horizontal
    WGS84/ETRS89 conversion uses PROJ. Height is carried in the named dataset
    datum; this class NEVER silently converts ellipsoidal height to N2000.
    A GNSS ellipsoid-to-N2000 conversion requires an admitted geoid model.
    """

    origin_map_m: tuple[float, float, float]
    vertical_datum: str = "N2000"

    def __post_init__(self):
        origin = _xyz(self.origin_map_m)
        if origin.shape != (3,) or self.vertical_datum not in ("N2000", "ellipsoid"):
            raise ValueError("A single origin and explicit vertical datum required")
        object.__setattr__(self, "origin_map_m", tuple(origin))

    def geo_to_map(self, lon_lat_height, *, height_datum):
        """WGS84 lon/lat degrees + named height metres -> E,N,H metres."""
        from pyproj import Transformer

        if height_datum != self.vertical_datum:
            raise ValueError("Vertical datum mismatch; an explicit geoid is required")
        points = _xyz(lon_lat_height)
        transform = Transformer.from_crs(4326, 3067, always_xy=True)
        e, n = transform.transform(points[..., 0], points[..., 1], errcheck=True)
        return np.stack((e, n, points[..., 2]), axis=-1)

    def map_to_geo(self, map_m):
        """E,N,H metres -> WGS84 lon/lat + UNCHANGED named dataset height."""
        from pyproj import Transformer

        points = _xyz(map_m)
        transform = Transformer.from_crs(3067, 4326, always_xy=True)
        lon, lat = transform.transform(points[..., 0], points[..., 1], errcheck=True)
        return np.stack((lon, lat, points[..., 2]), axis=-1)

    def map_to_hado_world(self, map_m):
        """Subtract frozen map origin; output grid-east/north/up metres."""
        return _xyz(map_m) - self.origin_map_m

    def hado_world_to_map(self, local_m):
        """Restore frozen map origin; output EPSG:3067 E,N and named height."""
        return _xyz(local_m) + self.origin_map_m


NED_FROM_HADO = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
NED_FROM_HADO.flags.writeable = False


def hado_world_to_backend(local_m, *, backend="projectairsim"):
    """HADO grid E,N,U metres -> Project AirSim N,E,D metres or Unreal cm."""
    points = _xyz(local_m)
    if backend == "projectairsim":
        return points @ NED_FROM_HADO.T
    if backend == "unreal":
        return points[..., [1, 0, 2]] * 100.0
    raise ValueError("Unknown backend frame")


def backend_to_hado_world(backend_xyz, *, backend="projectairsim"):
    """Inverse of hado_world_to_backend, including centimetre conversion."""
    points = _xyz(backend_xyz)
    if backend == "projectairsim":
        return points @ NED_FROM_HADO
    if backend == "unreal":
        return points[..., [1, 0, 2]] / 100.0
    raise ValueError("Unknown backend frame")
