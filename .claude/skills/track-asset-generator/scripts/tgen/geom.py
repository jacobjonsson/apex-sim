"""Curves, frames and distances in the track frame (x east, y north, z up,
metres; docs/CONVENTIONS.md). Closed curves are arrays of samples in
driving order whose last sample is one step before the first."""

import math

import numpy as np


def wrap_angle(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def cyclic_diff(a, step=1):
    """Central difference of a periodic series."""
    return (np.roll(a, -step) - np.roll(a, step)) / 2.0


def cyclic_smooth(a, window):
    """Moving average over 2*window+1 samples of a periodic series."""
    if window <= 0:
        return np.asarray(a, dtype=float).copy()
    k = 2 * window + 1
    a = np.asarray(a, dtype=float)
    pad = np.concatenate([a[-window:], a, a[:window]])
    c = np.cumsum(np.concatenate([[0.0], pad]))
    return (c[k:] - c[:-k]) / k


def cyclic_gauss(a, sigma_samples):
    """Gaussian smoothing of a periodic series by FFT."""
    a = np.asarray(a, dtype=float)
    if sigma_samples <= 0:
        return a.copy()
    n = len(a)
    f = np.fft.rfftfreq(n)
    g = np.exp(-2 * (np.pi * f * sigma_samples) ** 2)
    return np.fft.irfft(np.fft.rfft(a) * g, n)


def arc_length_closed(P):
    d = np.linalg.norm(np.roll(P[:, :3], -1, axis=0) - P[:, :3], axis=1)
    s = np.concatenate([[0.0], np.cumsum(d)])
    return s[:-1], s[-1]


def resample_closed(P, spacing, xy_only=False):
    """Linear resample of a closed polyline (rows: x, y, z, extra...) at an
    even spacing that fits a whole number of times. Returns (samples,
    length). Columns past the third are interpolated too."""
    P = np.asarray(P, dtype=float)
    Q = np.vstack([P, P[:1]])
    dims = 2 if xy_only else 3
    seg = np.linalg.norm(np.diff(Q[:, :dims], axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    length = cum[-1]
    n = max(4, int(round(length / spacing)))
    s = np.arange(n) * (length / n)
    out = np.empty((n, P.shape[1]))
    for c in range(P.shape[1]):
        out[:, c] = np.interp(s, cum, Q[:, c])
    return out, length


def resample_open(P, spacing):
    P = np.asarray(P, dtype=float)
    seg = np.linalg.norm(np.diff(P[:, :3], axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(2, int(round(cum[-1] / spacing)) + 1)
    s = np.linspace(0.0, cum[-1], n)
    return np.stack([np.interp(s, cum, P[:, c]) for c in range(P.shape[1])], axis=1), cum[-1]


def catmull_rom_closed(knots, spacing, sub=64):
    """Closed centripetal Catmull-Rom through `knots` (rows x, y, z, ...),
    resampled at even arc length: the same curve apex-sim's track crate
    builds from a track file's points (crates/track/src/spline.rs)."""
    K = np.asarray(knots, dtype=float)
    n = len(K)
    P0, P1, P2, P3 = np.roll(K, 1, axis=0), K, np.roll(K, -1, axis=0), np.roll(K, -2, axis=0)

    def d(a, b):
        return np.sqrt(np.maximum(np.linalg.norm(a[:, :3] - b[:, :3], axis=1), 1e-12)).clip(1e-6)[:, None]

    t0 = np.zeros((n, 1))
    t1 = t0 + d(P0, P1)
    t2 = t1 + d(P1, P2)
    t3 = t2 + d(P2, P3)
    dense = []
    for k in range(sub):
        u = t1 + (k / sub) * (t2 - t1)

        def lerp(a, b, ta, tb):
            w = np.where(np.abs(tb - ta) < 1e-12, 0.0, (u - ta) / np.where(np.abs(tb - ta) < 1e-12, 1.0, tb - ta))
            return a + (b - a) * w

        a1, a2, a3 = lerp(P0, P1, t0, t1), lerp(P1, P2, t1, t2), lerp(P2, P3, t2, t3)
        b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
        dense.append(lerp(b1, b2, t1, t2))
    D = np.stack(dense, axis=1).reshape(n * sub, K.shape[1])
    return resample_closed(D, spacing)


def frames(xyz):
    """Per sample of a closed curve: unit tangent (3D), horizontal unit
    left normal, heading [rad from +x], signed plan curvature [1/m]
    (positive turning left) and the step lengths."""
    P = np.asarray(xyz, dtype=float)[:, :3]
    fwd = np.roll(P, -1, axis=0) - np.roll(P, 1, axis=0)
    t = fwd / np.linalg.norm(fwd, axis=1, keepdims=True)
    h = np.arctan2(fwd[:, 1], fwd[:, 0])
    left = np.stack([-np.sin(h), np.cos(h), np.zeros_like(h)], axis=1)
    step = np.linalg.norm(np.roll(P[:, :2], -1, axis=0) - P[:, :2], axis=1)
    dh = wrap_angle(np.roll(h, -1) - np.roll(h, 1))
    ds = step + np.roll(step, 1)
    k = dh / np.maximum(ds, 1e-9)
    return t, left, h, k, step


def turning_number(h):
    return float(np.sum(wrap_angle(np.roll(h, -1) - h)) / (2 * np.pi))


def polyline_lengths(P):
    seg = np.linalg.norm(np.diff(np.asarray(P)[:, :2], axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(seg)])


def point_segment_distance(Q, A, B, chunk=4096):
    """Distance from each point of Q (m,2) to the nearest of the segments
    A[i]-B[i] (n,2), the segment index and the parameter along it."""
    Q = np.asarray(Q, dtype=float)[:, :2]
    A = np.asarray(A, dtype=float)[:, :2]
    B = np.asarray(B, dtype=float)[:, :2]
    AB = B - A
    L2 = np.maximum(np.sum(AB * AB, axis=1), 1e-18)
    best = np.full(len(Q), np.inf)
    idx = np.zeros(len(Q), dtype=np.int64)
    par = np.zeros(len(Q))
    step = max(1, int(chunk * 1024 // max(len(A), 1)))
    for i in range(0, len(Q), step):
        q = Q[i:i + step]
        AQ = q[:, None, :] - A[None, :, :]
        u = np.clip(np.sum(AQ * AB[None], axis=2) / L2[None], 0.0, 1.0)
        D = AQ - u[..., None] * AB[None]
        d2 = np.sum(D * D, axis=2)
        j = np.argmin(d2, axis=1)
        r = np.arange(len(q))
        best[i:i + step] = np.sqrt(d2[r, j])
        idx[i:i + step] = j
        par[i:i + step] = u[r, j]
    return best, idx, par


def nearest_points(Q, P, chunk=2048):
    """Nearest point of P (n,2) for every point of Q (m,2): (distance, index)."""
    Q = np.asarray(Q, dtype=float)[:, :2]
    P = np.asarray(P, dtype=float)[:, :2]
    best = np.empty(len(Q))
    idx = np.empty(len(Q), dtype=np.int64)
    step = max(1, int(chunk * 1024 // max(len(P), 1)))
    for i in range(0, len(Q), step):
        q = Q[i:i + step]
        d2 = np.sum((q[:, None, :] - P[None, :, :]) ** 2, axis=2)
        j = np.argmin(d2, axis=1)
        best[i:i + step] = np.sqrt(d2[np.arange(len(q)), j])
        idx[i:i + step] = j
    return best, idx


def self_clearance(xy, s, length, exclude):
    """For each sample, the distance to the nearest sample of the same
    closed curve that is more than `exclude` metres away along it.
    Returns (distances, partner index)."""
    xy = np.asarray(xy, dtype=float)[:, :2]
    n = len(xy)
    best = np.full(n, np.inf)
    partner = np.zeros(n, dtype=np.int64)
    step = max(1, int(2048 * 1024 // max(n, 1)))
    for i in range(0, n, step):
        q = xy[i:i + step]
        d2 = np.sum((q[:, None, :] - xy[None, :, :]) ** 2, axis=2)
        ds = np.abs(s[i:i + step, None] - s[None, :])
        ds = np.minimum(ds, length - ds)
        d2[ds <= exclude] = np.inf
        j = np.argmin(d2, axis=1)
        best[i:i + step] = np.sqrt(d2[np.arange(len(q)), j])
        partner[i:i + step] = j
    return best, partner


def segments_intersect(a0, a1, b0, b1):
    """Whether segment a0-a1 crosses segment b0-b1. Half-open on a: an
    end of a lying on b counts for one of the two segments sharing it, so
    a polyline through a line's point crosses it once."""
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2 = cross(b0, b1, a0), cross(b0, b1, a1)
    d3, d4 = cross(a0, a1, b0), cross(a0, a1, b1)
    return ((d1 < 0) != (d2 < 0)) and (d3 * d4 <= 0)


def polygon_area(poly):
    p = np.asarray(poly, dtype=float)
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def points_in_polygon(Q, poly):
    """Even-odd rule, vectorised over points."""
    Q = np.asarray(Q, dtype=float)
    P = np.asarray(poly, dtype=float)
    x, y = Q[:, 0], Q[:, 1]
    inside = np.zeros(len(Q), dtype=bool)
    j = len(P) - 1
    for i in range(len(P)):
        xi, yi, xj, yj = P[i, 0], P[i, 1], P[j, 0], P[j, 1]
        cond = ((yi > y) != (yj > y)) & (x < (xj - xi) * (y - yi) / ((yj - yi) if yj != yi else 1e-12) + xi)
        inside ^= cond
        j = i
    return inside


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


# ---------------------------------------------------------------- geodesy
# WGS84 / GRS80 transverse Mercator (Krueger series, as in Karney 2011):
# sub-millimetre within a UTM zone, enough to put OpenStreetMap and DEM
# samples in the track frame.

A_WGS84 = 6378137.0
F_WGS84 = 1 / 298.257223563


def _tm_consts():
    f = F_WGS84
    n = f / (2 - f)
    A = A_WGS84 / (1 + n) * (1 + n ** 2 / 4 + n ** 4 / 64)
    alpha = [n / 2 - 2 * n ** 2 / 3 + 5 * n ** 3 / 16, 13 * n ** 2 / 48 - 3 * n ** 3 / 5, 61 * n ** 3 / 240]
    beta = [n / 2 - 2 * n ** 2 / 3 + 37 * n ** 3 / 96, n ** 2 / 48 + n ** 3 / 15, 17 * n ** 3 / 480]
    delta = [2 * n - 2 * n ** 2 / 3 - 2 * n ** 3, 7 * n ** 2 / 3 - 8 * n ** 3 / 5, 56 * n ** 3 / 15]
    return n, A, alpha, beta, delta


def utm_zone(lon):
    return int((lon + 180) // 6) + 1


def latlon_to_utm(lat, lon, zone=None):
    """(easting, northing, zone) on WGS84 / UTM (northern hemisphere
    northings; southern ones get the 10,000 km false northing)."""
    lat = np.asarray(lat, dtype=float)
    lon = np.asarray(lon, dtype=float)
    if zone is None:
        zone = utm_zone(float(np.mean(lon)))
    n, A, alpha, _, _ = _tm_consts()
    k0, E0 = 0.9996, 500000.0
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    phi, lam = np.radians(lat), np.radians(lon) - lon0
    e = math.sqrt(F_WGS84 * (2 - F_WGS84))
    t = np.sinh(np.arctanh(np.sin(phi)) - e * np.arctanh(e * np.sin(phi)))
    xi_ = np.arctan2(t, np.cos(lam))
    eta_ = np.arctanh(np.sin(lam) / np.sqrt(1 + t * t))
    xi, eta = xi_.copy(), eta_.copy()
    for j, a in enumerate(alpha, start=1):
        xi = xi + a * np.sin(2 * j * xi_) * np.cosh(2 * j * eta_)
        eta = eta + a * np.cos(2 * j * xi_) * np.sinh(2 * j * eta_)
    E = E0 + k0 * A * eta
    N = k0 * A * xi
    N = np.where(lat < 0, N + 10000000.0, N)
    return E, N, zone


def utm_to_latlon(E, N, zone, south=False):
    n, A, _, beta, delta = _tm_consts()
    k0, E0 = 0.9996, 500000.0
    E = np.asarray(E, dtype=float)
    N = np.asarray(N, dtype=float) - (10000000.0 if south else 0.0)
    xi = N / (k0 * A)
    eta = (E - E0) / (k0 * A)
    xi_, eta_ = xi.copy(), eta.copy()
    for j, b in enumerate(beta, start=1):
        xi_ = xi_ - b * np.sin(2 * j * xi) * np.cosh(2 * j * eta)
        eta_ = eta_ - b * np.cos(2 * j * xi) * np.sinh(2 * j * eta)
    chi = np.arcsin(np.sin(xi_) / np.cosh(eta_))
    phi = chi.copy()
    for j, d in enumerate(delta, start=1):
        phi = phi + d * np.sin(2 * j * chi)
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    lam = lon0 + np.arctan2(np.sinh(eta_), np.cos(xi_))
    return np.degrees(phi), np.degrees(lam)


def local_enu(lat, lon, lat0, lon0):
    """Small-area east/north metres about (lat0, lon0) on the sphere of
    mean radius: for discovery bounding boxes, not geometry."""
    R = 6371008.8
    x = np.radians(np.asarray(lon) - lon0) * R * math.cos(math.radians(lat0))
    y = np.radians(np.asarray(lat) - lat0) * R
    return x, y


# British National Grid (OSGB36 / Airy 1830), as tools/track-import
# converts: a seven-parameter Helmert shift from WGS84 (Ordnance Survey,
# "A guide to coordinate systems in Great Britain", table 4; ~5 m, no
# OSTN15), then the National Grid's transverse Mercator.

def _to_cart(lat, lon, a, b, h=0.0):
    e2 = 1 - (b * b) / (a * a)
    phi, lam = np.radians(lat), np.radians(lon)
    nu = a / np.sqrt(1 - e2 * np.sin(phi) ** 2)
    return np.stack([(nu + h) * np.cos(phi) * np.cos(lam), (nu + h) * np.cos(phi) * np.sin(lam), ((1 - e2) * nu + h) * np.sin(phi)])


def _from_cart(X, a, b):
    e2 = 1 - (b * b) / (a * a)
    x, y, z = X
    p = np.sqrt(x * x + y * y)
    phi = np.arctan2(z, p * (1 - e2))
    for _ in range(8):
        nu = a / np.sqrt(1 - e2 * np.sin(phi) ** 2)
        phi = np.arctan2(z + e2 * nu * np.sin(phi), p)
    return np.degrees(phi), np.degrees(np.arctan2(y, x))


def latlon_to_osgb(lat, lon):
    lat, lon = np.asarray(lat, float), np.asarray(lon, float)
    X = _to_cart(lat, lon, 6378137.0, 6356752.314245)
    tx, ty, tz, s = -446.448, 125.157, -542.060, 20.4894e-6
    rx, ry, rz = (np.radians(v / 3600.0) for v in (-0.1502, -0.2470, -0.8421))
    x, y, z = X
    X2 = np.stack([tx + (1 + s) * x - rz * y + ry * z, ty + rz * x + (1 + s) * y - rx * z, tz - ry * x + rx * y + (1 + s) * z])
    a, b = 6377563.396, 6356256.909
    phi, lam = (np.radians(v) for v in _from_cart(X2, a, b))
    F0, phi0, lam0, E0, N0 = 0.9996012717, math.radians(49.0), math.radians(-2.0), 400000.0, -100000.0
    e2 = 1 - b * b / (a * a)
    n = (a - b) / (a + b)
    nu = a * F0 * (1 - e2 * np.sin(phi) ** 2) ** -0.5
    rho = a * F0 * (1 - e2) * (1 - e2 * np.sin(phi) ** 2) ** -1.5
    eta2 = nu / rho - 1
    dp, sp = phi - phi0, phi + phi0
    M = b * F0 * ((1 + n + 1.25 * n ** 2 + 1.25 * n ** 3) * dp - (3 * n + 3 * n ** 2 + 2.625 * n ** 3) * np.sin(dp) * np.cos(sp)
                  + (1.875 * n ** 2 + 1.875 * n ** 3) * np.sin(2 * dp) * np.cos(2 * sp) - (35 / 24) * n ** 3 * np.sin(3 * dp) * np.cos(3 * sp))
    c, s_, t = np.cos(phi), np.sin(phi), np.tan(phi)
    I = M + N0
    II = nu / 2 * s_ * c
    III = nu / 24 * s_ * c ** 3 * (5 - t ** 2 + 9 * eta2)
    IIIA = nu / 720 * s_ * c ** 5 * (61 - 58 * t ** 2 + t ** 4)
    IV = nu * c
    V = nu / 6 * c ** 3 * (nu / rho - t ** 2)
    VI = nu / 120 * c ** 5 * (5 - 18 * t ** 2 + t ** 4 + 14 * eta2 - 58 * t ** 2 * eta2)
    dl = lam - lam0
    N = I + II * dl ** 2 + III * dl ** 4 + IIIA * dl ** 6
    E = E0 + IV * dl + V * dl ** 3 + VI * dl ** 5
    return E, N
