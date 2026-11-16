"""Terrain heightfields: generated round an original circuit, or read
from a measured heightmap.

A heightfield is little-endian float32 rows from the south-west corner
(x east within a row, rows going north), `cell` metres apart, origin at
the first sample: the layout of apex-sim's `.height` files (which store
int16 centimetres instead).

Generated terrain: the road plane carried out over the verge (so the
ground meets the road's edge), blended over `BLEND` metres into natural
ground: the track's own heights spread by inverse distance, plus fractal
relief that grows with distance from the track. Nearest road part wins
where two parts are near (rasterised with the lateral distance as
depth).
"""

import math

import numpy as np

from . import geom, model as tm, raster

BLEND = 45.0
STYLE = {"flat": (0.15, 1.0), "rolling": (1.0, 1.0), "hilly": (1.6, 0.8), "mountain": (2.6, 0.6)}


class Heightfield:
    def __init__(self, origin, cell, z):
        self.origin = (float(origin[0]), float(origin[1]))
        self.cell = float(cell)
        self.z = np.asarray(z, dtype=np.float64)
        self.rows, self.cols = self.z.shape

    def extent(self):
        return [self.origin[0], self.origin[1], self.origin[0] + (self.cols - 1) * self.cell, self.origin[1] + (self.rows - 1) * self.cell]

    def sample(self, x, y):
        """Bilinear height at points; clamped at the border."""
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        u = np.clip((x - self.origin[0]) / self.cell, 0, self.cols - 1.000001)
        v = np.clip((y - self.origin[1]) / self.cell, 0, self.rows - 1.000001)
        i, j = np.floor(v).astype(int), np.floor(u).astype(int)
        fu, fv = u - j, v - i
        z = self.z
        return (z[i, j] * (1 - fu) * (1 - fv) + z[i, j + 1] * fu * (1 - fv) + z[i + 1, j] * (1 - fu) * fv + z[i + 1, j + 1] * fu * fv)

    def inside(self, x, y, margin=0.0):
        e = self.extent()
        return (x >= e[0] + margin) & (x <= e[2] - margin) & (y >= e[1] + margin) & (y <= e[3] - margin)

    def grid_xy(self):
        xs = self.origin[0] + np.arange(self.cols) * self.cell
        ys = self.origin[1] + np.arange(self.rows) * self.cell
        return np.meshgrid(xs, ys)

    def write(self, path):
        self.z.astype("<f4").tofile(path)

    def meta(self, file, provenance, note=""):
        return {"file": file, "format": "float32 little-endian, rows from the south-west corner (x east, then y north)",
                "origin": [round(self.origin[0], 3), round(self.origin[1], 3)], "cell_m": self.cell, "cols": self.cols, "rows": self.rows,
                "z_min": round(float(self.z.min()), 3), "z_max": round(float(self.z.max()), 3), "provenance": provenance, "note": note}

    @classmethod
    def read(cls, path, meta):
        z = np.fromfile(path, dtype="<f4").astype(np.float64).reshape(meta["rows"], meta["cols"])
        return cls(meta["origin"], meta["cell_m"], z)


def value_noise(shape, period, rng):
    """Smooth value noise on a grid of `shape`, features `period` cells
    across (bicubic-smoothstep interpolation of a random lattice)."""
    rows, cols = shape
    gr, gc = int(math.ceil(rows / period)) + 3, int(math.ceil(cols / period)) + 3
    lat = rng.standard_normal((gr, gc))
    v = np.arange(rows) / period
    u = np.arange(cols) / period
    i, j = np.floor(v).astype(int), np.floor(u).astype(int)
    fv, fu = geom.smoothstep(v - i)[:, None], geom.smoothstep(u - j)[None, :]
    a = lat[i][:, j]
    b = lat[i][:, j + 1]
    c = lat[i + 1][:, j]
    d = lat[i + 1][:, j + 1]
    return a * (1 - fu) * (1 - fv) + b * fu * (1 - fv) + c * (1 - fu) * fv + d * fu * fv


def fbm(shape, cell, base_m, rng, octaves=5):
    out = np.zeros(shape)
    amp, total = 1.0, 0.0
    period = base_m / cell
    for _ in range(octaves):
        out += amp * value_noise(shape, max(period, 2.0), rng)
        total += amp
        amp *= 0.5
        period /= 2.0
    return out / total


def road_band(m):
    """Per station and side: distance from the centreline to the outer
    edge of the flat verge or run-off [m]."""
    out = {}
    for side in ("left", "right"):
        depth, _ = tm.runoff_depth(m, side)
        out[side] = m.half_width(side) + tm.kerb_width(m, side) + np.maximum(tm.VERGE_FLAT, depth)
    return out


def road_influence(m, origin, cell, shape, reach):
    """Rasterise the road plane and its extension out to `reach` beyond
    the verge: per cell, the extended road height and the distance past
    the verge's edge (inf beyond reach)."""
    rows, cols = shape
    step = max(1, int(round(max(cell, 1.0) / m.ds)))
    idx = np.arange(0, m.n, step)
    idx = np.append(idx, idx[0])
    sq = m.s[idx]
    band = road_band(m)
    tris, depth, attr = [], [], []
    for side in ("left", "right"):
        sg = m.side_sign(side)
        b = band[side][idx]
        ts = [np.zeros_like(b), b, b + 8.0, b + 20.0, b + reach * 0.55, b + reach]
        plane = []
        for t in ts:
            tt = np.minimum(t, b)
            p = m.offset_point(sq, sg * tt)
            q = m.offset_point(sq, sg * t)
            plane.append((q[:, :2], p[:, 2] - tm.GRASS_DROP, np.maximum(t - b, 0.0)))
        for a_, b_ in zip(plane[:-1], plane[1:]):
            (pa, za, da), (pb, zb, db) = a_, b_
            v00, v01 = pa[:-1], pa[1:]
            v10, v11 = pb[:-1], pb[1:]
            for (A, B, C), (zA, zB, zC), (dA, dB, dC) in (
                ((v00, v01, v11), (za[:-1], za[1:], zb[1:]), (da[:-1], da[1:], db[1:])),
                ((v00, v11, v10), (za[:-1], zb[1:], zb[:-1]), (da[:-1], db[1:], db[:-1]))):
                tris.append(np.stack([A, B, C], axis=1))
                depth.append(np.stack([dA, dB, dC], axis=1))
                attr.append(np.stack([np.stack([zA, dA], 1), np.stack([zB, dB], 1), np.stack([zC, dC], 1)], axis=1))
    T = np.concatenate(tris)
    D = np.concatenate(depth)
    A = np.concatenate(attr)
    px = (T - np.array(origin)) / cell + 0.5  # sample (r, c) at pixel centre
    px[..., 1] = px[..., 1]
    t = raster.Target(rows, cols, 2, fill_attr=np.nan)
    raster.draw(t, px, D, A)
    att = t.attr_image()
    z_ext = att[..., 0]
    dist = np.where(t.hit(), att[..., 1], np.inf)
    return z_ext, dist


def generate(m, spec, cell):
    """Terrain round an original circuit. Returns a Heightfield (in the
    model's frame, before any shift)."""
    ter = spec.get("terrain", {})
    margin = float(ter.get("margin_m", 350.0))
    relief = float(ter.get("relief_m", 25.0))
    gain, scale = STYLE.get(ter.get("style", "rolling"), (1.0, 1.0))
    xy = m.xyz()
    lo = xy[:, :2].min(axis=0) - margin
    hi = xy[:, :2].max(axis=0) + margin
    lo = np.floor(lo / cell) * cell
    cols = int(math.ceil((hi[0] - lo[0]) / cell)) + 1
    rows = int(math.ceil((hi[1] - lo[1]) / cell)) + 1
    rng = np.random.default_rng(int(spec.get("seed", 1)) * 977 + 13)
    z_ext, dist = road_influence(m, lo, cell, (rows, cols), reach=BLEND + 20.0)
    X, Y = lo[0] + np.arange(cols) * cell, lo[1] + np.arange(rows) * cell
    GX, GY = np.meshgrid(X, Y)
    # Natural ground: the track's heights spread by inverse distance.
    k = max(1, int(round(30.0 / m.ds)))
    sx, sy, sz = m.x[::k], m.y[::k], m.z[::k]
    num = np.zeros((rows, cols))
    den = np.zeros((rows, cols))
    for i in range(len(sx)):
        w = 1.0 / ((GX - sx[i]) ** 2 + (GY - sy[i]) ** 2 + 400.0)
        num += w * sz[i]
        den += w
    base = num / den
    # Relief growing away from the track, ramped by the distance to the
    # centreline (continuous everywhere: a ramp switching between two
    # distance measures left steps in the ground).
    d_c, _ = geom.nearest_points(np.column_stack([GX.ravel(), GY.ravel()]), np.column_stack([sx, sy]))
    d_c = d_c.reshape(rows, cols)
    far = np.maximum(d_c - 12.0, 0.0)
    noise = fbm((rows, cols), cell, 900.0 * scale, rng)
    noise = noise / max(np.ptp(noise), 1e-9) * relief * gain
    ramp = geom.smoothstep(far / 220.0)
    natural = base + (noise - np.median(noise)) * ramp
    w = np.where(np.isfinite(dist), 1.0 - geom.smoothstep(np.nan_to_num(dist, posinf=BLEND) / BLEND), 0.0)
    z = np.where(np.isfinite(z_ext), w * np.nan_to_num(z_ext) + (1 - w) * natural, natural)
    return Heightfield(lo, cell, z)


HEIGHTMAP_FADE = 150.0  # apex-sim's rim (crates/track terrain.rs)


def fade_rim(hf, rim=HEIGHTMAP_FADE):
    """Fade the ground to z = 0 over `rim` metres inside its border, as
    apex-sim's measured heightmaps are (their border samples must be 0)."""
    r = np.arange(hf.rows)[:, None] * hf.cell
    c = np.arange(hf.cols)[None, :] * hf.cell
    d = np.minimum(np.minimum(r, (hf.rows - 1) * hf.cell - r), np.minimum(c, (hf.cols - 1) * hf.cell - c))
    hf.z = hf.z * geom.smoothstep(d / rim)
    return hf


def from_sim_height(path, origin, cell, cols, rows, scale):
    raw = np.fromfile(path, dtype="<i2").astype(np.float64) * scale
    return Heightfield(origin, cell, raw.reshape(rows, cols))
