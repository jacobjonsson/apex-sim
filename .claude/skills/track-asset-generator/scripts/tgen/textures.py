"""Procedural, tileable PBR textures (albedo and tangent-space normal
maps, +y up the image as Blender and glTF expect), written as PNG.

Texture coordinates on the track meshes are metres (u along, v across),
so a texture covers TILE_M metres before it repeats. These are stand-ins
with believable scale and colour; photo-scanned CC0 sets can replace
them by name (see references/production.md).
"""

import numpy as np

from . import font, png

TILE_M = {"asphalt": 4.0, "grass": 4.0, "gravel": 2.0, "concrete": 4.0, "dirt": 4.0, "kerb": 2.0, "tyre": 1.0, "fence": 0.5,
          "boards": 1.0}


def _noise(n, period, rng, octaves=4):
    """Tileable value noise on an n x n grid."""
    out = np.zeros((n, n))
    amp, tot = 1.0, 0.0
    p = period
    for _ in range(octaves):
        g = max(2, int(round(n / p)))
        lat = rng.standard_normal((g, g))
        u = np.arange(n) * g / n
        i = np.floor(u).astype(int)
        f = u - i
        f = f * f * (3 - 2 * f)
        a = lat[i % g][:, i % g]
        b = lat[i % g][:, (i + 1) % g]
        c = lat[(i + 1) % g][:, i % g]
        d = lat[(i + 1) % g][:, (i + 1) % g]
        fx, fy = f[None, :], f[:, None]
        out += amp * (a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy)
        tot += amp
        amp *= 0.5
        p /= 2
    return out / tot


def _normal_from_height(h, strength):
    gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * strength
    gy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * strength
    n = np.stack([-gx, gy, np.ones_like(h)], axis=-1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return n * 0.5 + 0.5


def _srgb(lin):
    lin = np.clip(lin, 0, 1)
    return np.where(lin <= 0.0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - 0.055)


def build(px=256, seed=11):
    rng = np.random.default_rng(seed)
    out = {}
    n = px
    # Asphalt: dark binder with light aggregate speckle.
    base = _noise(n, n / 3, rng, 5)
    speck = (rng.random((n, n)) > 0.93).astype(float) * rng.uniform(0.3, 1.0, (n, n))
    lum = 0.045 + 0.012 * base + 0.05 * speck
    out["asphalt"] = _srgb(np.stack([lum, lum, lum * 1.06], -1))
    out["asphalt_normal"] = _normal_from_height(base * 0.6 + speck, 1.5)
    # Grass: green, varied, with brighter blades.
    g = _noise(n, n / 4, rng, 5)
    blades = rng.random((n, n)) ** 6
    out["grass"] = _srgb(np.stack([0.09 + 0.04 * g + 0.05 * blades, 0.17 + 0.06 * g + 0.10 * blades, 0.04 + 0.02 * g], -1))
    out["grass_normal"] = _normal_from_height(g * 0.5 + blades, 2.0)
    # Gravel: rounded stones (cellular).
    pts = rng.random((180, 2)) * n
    yy, xx = np.mgrid[0:n, 0:n]
    best = np.full((n, n), 1e9)
    sec = np.full((n, n), 1e9)
    tone = np.zeros((n, n))
    tones = rng.uniform(0.7, 1.3, len(pts))
    for (px_, py_), t in zip(pts, tones):
        dx = np.minimum(np.abs(xx - px_), n - np.abs(xx - px_))
        dy = np.minimum(np.abs(yy - py_), n - np.abs(yy - py_))
        d = np.sqrt(dx * dx + dy * dy)
        closer = d < best
        sec = np.where(closer, best, np.minimum(sec, d))
        tone = np.where(closer, t, tone)
        best = np.where(closer, d, best)
    stone = np.clip((sec - best) / 6.0, 0, 1)
    c = np.array([0.25, 0.215, 0.16])
    out["gravel"] = _srgb(c[None, None, :] * (tone * (0.55 + 0.45 * stone))[..., None])
    out["gravel_normal"] = _normal_from_height(stone, 3.0)
    # Concrete.
    cn = _noise(n, n / 2, rng, 5)
    out["concrete"] = _srgb(np.stack([0.42 + 0.06 * cn] * 3, -1) * np.array([1.0, 1.0, 0.96]))
    out["concrete_normal"] = _normal_from_height(cn, 0.8)
    # Dirt.
    dn = _noise(n, n / 3, rng, 5)
    out["dirt"] = _srgb(np.stack([0.20 + 0.05 * dn, 0.15 + 0.04 * dn, 0.09 + 0.03 * dn], -1))
    # Kerb: red and white blocks along u (1 m each over the 2 m tile).
    k = np.zeros((n, n, 3))
    red = (np.arange(n) < n // 2)
    k[:, red] = [0.62, 0.04, 0.03]
    k[:, ~red] = [0.78, 0.78, 0.76]
    wear = _noise(n, n / 4, rng, 4)
    out["kerb"] = _srgb(k * (0.92 + 0.08 * wear[..., None]))
    # Tyre wall: black with tread rings.
    yy = np.arange(n)[:, None] / n
    out["tyre"] = _srgb(np.repeat((0.02 + 0.015 * (np.sin(yy * 2 * np.pi * 4) > 0))[..., None], n, 1).repeat(3, -1).reshape(n, n, 3))
    # Chain-link fence: diamond wires with alpha.
    u, v = np.meshgrid(np.arange(n) / n, np.arange(n) / n)
    d1 = np.abs(((u + v) * 4) % 1 - 0.5)
    d2 = np.abs(((u - v) * 4) % 1 - 0.5)
    wire = (np.minimum(d1, d2) > 0.44).astype(float)
    out["fence"] = np.concatenate([_srgb(np.full((n, n, 3), 0.5)), wire[..., None]], -1)
    # Braking boards: 300 | 200 | 100 across the texture, white on blue.
    b = np.zeros((n, n * 3, 3)) + np.array([0.02, 0.10, 0.35])
    for i, txt in enumerate(["300", "200", "100"]):
        scale = max(1, n // 24)
        m = font.text_mask(txt, scale)
        y0 = (n - m.shape[0]) // 2
        x0 = i * n + (n - m.shape[1]) // 2
        b[y0:y0 + m.shape[0], x0:x0 + m.shape[1]][m] = [0.95, 0.95, 0.95]
    out["boards"] = _srgb(b)
    return {k: png.encode(v) for k, v in out.items()}
