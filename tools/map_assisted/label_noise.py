from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.special import ndtr

ROOT = Path(__file__).resolve().parents[2]
for _p in ("src", "tools", "tools/map_assisted", "tools/map_assisted"):
    if str(ROOT / _p) not in sys.path:
        sys.path.insert(0, str(ROOT / _p))

OUT = ROOT / "results/analysis/label_noise"
EDGES = (-np.inf, -32.0, -16.0, -8.0, -4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0, np.inf)
N_LAND = 7                                   # bins 0..6 are land (d < 0), 7..13 water (d > 0)
ELLS = (1.0, 2.0, 4.0, 8.0, 16.0)
PIS = (0.0, 0.25, 0.5, 0.75, 0.9, 1.0)
CAL_SEEDS = (1001, 1002)
FIELD_BOX = (-1000.0, 1000.0)                # the ground-fixed field covers [-1 km, 1 km]^2 (local metres)
PAD_M = 200.0                                # signed-distance raster padding around P_TASK
FAR_M = 1.0e9
CELL_M = 2.0


# ------------------------------------------------------------------ truth raster and signed distance
class TruthRaster:
    """The renderer's P_TASK raster (identical to offline_mission_sim.water_raster) plus signed distance."""

    def __init__(self, p_task: Path, origin, res=0.5):
        raw = json.loads(Path(p_task).read_text())
        geo = raw["geometry"]
        polys = geo["coordinates"] if geo["type"] == "MultiPolygon" else [geo["coordinates"]]
        rings = [(np.asarray(p[0], float)[:, :2] - origin, [np.asarray(h, float)[:, :2] - origin for h in p[1:]])
                 for p in polys]
        allc = np.vstack([r for r, _ in rings])
        x0, y0 = allc.min(axis=0) - 1.0
        nx, ny = (np.ceil((allc.max(axis=0) + 1.0 - (x0, y0)) / res)).astype(int)
        canvas = Image.new("L", (int(nx), int(ny)), 0)
        draw = ImageDraw.Draw(canvas)
        for outer, holes in rings:
            draw.polygon([((x - x0) / res, (y - y0) / res) for x, y in outer], fill=1)
            for h in holes:
                draw.polygon([((x - x0) / res, (y - y0) / res) for x, y in h], fill=0)
        self.raster = np.asarray(canvas) == 1
        self.x0, self.y0, self.nx, self.ny, self.res = float(x0), float(y0), int(nx), int(ny), float(res)
        pad = int(PAD_M / res)
        wet = np.pad(self.raster, pad)
        inside = ndimage.distance_transform_edt(wet) * res
        outside = ndimage.distance_transform_edt(~wet) * res
        self.sdist = np.where(wet, inside, -outside).astype(np.float32)
        self.pad = pad

    def lookup(self, pts):
        ix = np.floor((pts[:, 0] - self.x0) / self.res).astype(int)
        iy = np.floor((pts[:, 1] - self.y0) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.zeros(len(pts), bool)
        out[ok] = self.raster[iy[ok], ix[ok]]
        return out

    def signed_distance(self, pts):
        ix = np.floor((pts[:, 0] - self.x0) / self.res).astype(int) + self.pad
        iy = np.floor((pts[:, 1] - self.y0) / self.res).astype(int) + self.pad
        ok = (ix >= 0) & (ix < self.sdist.shape[1]) & (iy >= 0) & (iy < self.sdist.shape[0])
        out = np.full(len(pts), -FAR_M)
        out[ok] = self.sdist[iy[ok], ix[ok]]
        return out


def bin_of(d):
    return np.clip(np.searchsorted(np.asarray(EDGES), d, side="right") - 1, 0, len(EDGES) - 2)


# ------------------------------------------------------------------ Gaussian random fields
def _kernel_std(sigma_px):
    """Exact std of white noise after scipy's truncated, normalised separable Gaussian filter."""
    r = int(4.0 * sigma_px + 0.5)
    x = np.arange(-r, r + 1, dtype=float)
    w = np.exp(-0.5 * (x / sigma_px) ** 2)
    w /= w.sum()
    return float((w ** 2).sum())                   # (sum w^2)^2 is the variance; its sqrt is sum w^2


def smooth_field(rng, shape, ell):
    white = rng.standard_normal(shape)
    return ndimage.gaussian_filter(white, sigma=ell, mode="wrap") / _kernel_std(ell)


class FixedField:
    """Z_f: one ground-fixed unit-variance field per (seed, ell) on a 1 m grid."""

    def __init__(self, seed, ell):
        lo, hi = FIELD_BOX
        n = int(hi - lo)
        self.lo = lo
        self.z = smooth_field(np.random.default_rng([int(seed), 0]), (n, n), ell).astype(np.float32)
        self.sha256 = hashlib.sha256(self.z.tobytes()).hexdigest()[:16]

    def sample(self, pts):
        n = self.z.shape[0]
        ix = np.clip(np.floor(pts[:, 0] - self.lo).astype(int), 0, n - 1)
        iy = np.clip(np.floor(pts[:, 1] - self.lo).astype(int), 0, n - 1)
        return self.z[iy, ix].astype(float)


def capture_field(seed, k, ell, pts):
    """Z_k: an independent unit-variance field for capture k on a local 1 m grid around its points."""
    m = int(4.0 * ell + 2)
    x0, y0 = np.floor(pts.min(axis=0)) - m
    x1, y1 = np.ceil(pts.max(axis=0)) + m
    shape = (int(y1 - y0) + 1, int(x1 - x0) + 1)
    z = smooth_field(np.random.default_rng([int(seed), 1, int(k)]), shape, ell)
    ix = np.floor(pts[:, 0] - x0).astype(int)
    iy = np.floor(pts[:, 1] - y0).astype(int)
    return z[iy, ix]


def flips(model, lam, d, zf, zk):
    """The protocol's flip rule: Phi(sqrt(pi) Z_f + sqrt(1 - pi) Z_k) < min(0.5, lam p(d))."""
    p = np.asarray(model["p"], float)[bin_of(d)]
    z = np.sqrt(model["pi"]) * zf + np.sqrt(1.0 - model["pi"]) * zk
    return ndtr(z) < np.minimum(0.5, lam * p)


class NoisyWater:
    """The renderer's water function under the frozen noise model at level `lam` (identity at lam == 0).

    One call = one capture (FakeBackend.acquire calls the water function exactly once per UAV capture), so the
    capture counter indexes the per-capture field. The ground-fixed field depends only on the seed.
    """

    def __init__(self, truth: TruthRaster, model: dict, lam: float, seed: int, fixed: FixedField | None = None):
        self.truth, self.model, self.lam, self.seed = truth, model, float(lam), int(seed)
        self.k = 0
        self.fixed = None if self.lam == 0 else (fixed or FixedField(seed, model["ell"]))
        self.flipped = 0
        self.samples = 0

    def __call__(self, pts):
        wet = self.truth.lookup(pts)
        if self.lam == 0:
            return wet
        k, self.k = self.k, self.k + 1
        f = flips(self.model, self.lam, self.truth.signed_distance(pts), self.fixed.sample(pts),
                  capture_field(self.seed, k, self.model["ell"], pts))
        self.flipped += int(f.sum())
        self.samples += len(pts)
        return wet ^ f


# ------------------------------------------------------------------ Stage 0: the recorded run
def load_model(path: Path = OUT / "noise_model.json") -> dict:
    m = json.loads(Path(path).read_text())
    return dict(p=m["p"], ell=m["ell"], pi=m["pi"])
