"""A triangle rasteriser with a depth buffer, in numpy: used to build the
terrain from the road (nearest road part wins) and for every render.

Triangles come in pixel coordinates (x right, y down; pixel (r, c) has
its centre at (c + 0.5, r + 0.5)) with a depth per vertex (smaller is
nearer) and any number of attributes, interpolated linearly in screen
space (callers pass attribute/w and 1/w for perspective-correct
interpolation when they need it).
"""

import numpy as np


class Target:
    def __init__(self, h, w, k, fill_attr=0.0):
        self.h, self.w, self.k = h, w, k
        self.depth = np.full(h * w, np.inf)
        self.attr = np.full((h * w, k), fill_attr, dtype=np.float64)

    def depth_image(self):
        return self.depth.reshape(self.h, self.w)

    def attr_image(self):
        return self.attr.reshape(self.h, self.w, self.k)

    def hit(self):
        return np.isfinite(self.depth).reshape(self.h, self.w)


def _frags(P, Z, A, x0, y0, sw, sh):
    """Fragments of triangles P (n,3,2) over candidate boxes of sw x sh
    pixels from (x0, y0): pixel index, depth, attributes."""
    n = len(P)
    gx, gy = np.meshgrid(np.arange(sw), np.arange(sh))
    cx = (x0[:, None] + gx.ravel()[None, :]) + 0.5
    cy = (y0[:, None] + gy.ravel()[None, :]) + 0.5
    ax, ay = P[:, 0, 0:1], P[:, 0, 1:2]
    bx, by = P[:, 1, 0:1], P[:, 1, 1:2]
    qx, qy = P[:, 2, 0:1], P[:, 2, 1:2]
    area = (bx - ax) * (qy - ay) - (by - ay) * (qx - ax)
    with np.errstate(divide="ignore", invalid="ignore"):
        w0 = ((bx - cx) * (qy - cy) - (by - cy) * (qx - cx)) / area
        w1 = ((qx - cx) * (ay - cy) - (qy - cy) * (ax - cx)) / area
    w2 = 1.0 - w0 - w1
    eps = -1e-7
    inside = (w0 >= eps) & (w1 >= eps) & (w2 >= eps) & np.isfinite(w0)
    ti, pi = np.nonzero(inside)
    if len(ti) == 0:
        return None
    W0, W1, W2 = w0[ti, pi], w1[ti, pi], w2[ti, pi]
    depth = W0 * Z[ti, 0] + W1 * Z[ti, 1] + W2 * Z[ti, 2]
    attr = W0[:, None] * A[ti, 0] + W1[:, None] * A[ti, 1] + W2[:, None] * A[ti, 2]
    px = cx[ti, pi].astype(np.int64)
    py = cy[ti, pi].astype(np.int64)
    return px, py, depth, attr


def _merge(t, px, py, depth, attr):
    ok = (px >= 0) & (px < t.w) & (py >= 0) & (py < t.h)
    if not ok.all():
        px, py, depth, attr = px[ok], py[ok], depth[ok], attr[ok]
    idx = py * t.w + px
    order = np.lexsort((depth, idx))
    idx, depth, attr = idx[order], depth[order], attr[order]
    first = np.ones(len(idx), dtype=bool)
    first[1:] = idx[1:] != idx[:-1]
    idx, depth, attr = idx[first], depth[first], attr[first]
    better = depth < t.depth[idx]
    t.depth[idx[better]] = depth[better]
    t.attr[idx[better]] = attr[better]


def draw(t, P, Z, A, budget=6_000_000):
    """Draw triangles P (n,3,2) [px], depths Z (n,3), attributes A (n,3,k)
    into target t, keeping the nearest fragment per pixel."""
    P = np.asarray(P, dtype=np.float64)
    Z = np.asarray(Z, dtype=np.float64)
    A = np.asarray(A, dtype=np.float64)
    if len(P) == 0:
        return
    lo = np.floor(P.min(axis=1) - 0.5)
    hi = np.ceil(P.max(axis=1) + 0.5)
    lo[:, 0] = np.clip(lo[:, 0], 0, t.w)
    hi[:, 0] = np.clip(hi[:, 0], 0, t.w)
    lo[:, 1] = np.clip(lo[:, 1], 0, t.h)
    hi[:, 1] = np.clip(hi[:, 1], 0, t.h)
    size = np.maximum(hi[:, 0] - lo[:, 0], hi[:, 1] - lo[:, 1])
    vis = (hi[:, 0] > lo[:, 0]) & (hi[:, 1] > lo[:, 1])
    for cls in (2, 4, 8, 16, 32, 64, 128):
        sel = np.nonzero(vis & (size <= cls) & (size > cls // 2 if cls > 2 else True))[0]
        if len(sel) == 0:
            continue
        per = max(1, budget // (cls * cls))
        for i in range(0, len(sel), per):
            j = sel[i:i + per]
            f = _frags(P[j], Z[j], A[j], lo[j, 0], lo[j, 1], cls, cls)
            if f is not None:
                _merge(t, *f)
    big = np.nonzero(vis & (size > 128))[0]
    for j in big:
        sw, sh = int(hi[j, 0] - lo[j, 0]), int(hi[j, 1] - lo[j, 1])
        # Rows in bands so a screen-sized triangle stays within budget.
        band = max(1, budget // max(sw, 1))
        for r0 in range(0, sh, band):
            rh = min(band, sh - r0)
            f = _frags(P[j:j + 1], Z[j:j + 1], A[j:j + 1], lo[j:j + 1, 0], lo[j:j + 1, 1] + r0, sw, rh)
            if f is not None:
                _merge(t, *f)
