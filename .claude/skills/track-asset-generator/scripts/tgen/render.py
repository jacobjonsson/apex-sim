"""Standard views of a package, rendered in numpy (no GPU, no Blender):
plan (materials), elevation map, profiles, an aerial oblique, a driver's
view at the start and before chosen corners, and a trackside view from a
grandstand; then a contact sheet. The plan view's road mask is also what
`compare` measures against reference layouts.
"""

import math
import os

import numpy as np

from . import font, materials as mats, mesh as M, png, raster, visual

SUN = np.array([0.45, -0.35, 0.82])
SUN /= np.linalg.norm(SUN)
SKY_TOP, SKY_HORIZON = np.array([0.30, 0.50, 0.85]), np.array([0.78, 0.86, 0.95])


def _srgb(x):
    x = np.clip(x, 0, 1)
    return np.where(x <= 0.0031308, x * 12.92, 1.055 * x ** (1 / 2.4) - 0.055)


def _flatten(comps):
    """All meshes -> triangles (n,3,3), per-vertex normals (n,3,3), uv,
    material code per triangle."""
    tris, nrm, uvs, codes = [], [], [], []
    for meshes in comps.values():
        for msh in meshes:
            if msh is None or not msh.triangles:
                continue
            if msh.normals is None:
                msh.compute_normals()
            I = msh.indices
            tris.append(msh.positions[I])
            nrm.append(msh.normals[I])
            uvs.append((msh.uv if msh.uv is not None else np.zeros((len(msh.positions), 2)))[I])
            codes.append(np.full(len(I), mats.MATERIALS.get(msh.material, {}).get("code", 0)))
    return np.concatenate(tris), np.concatenate(nrm), np.concatenate(uvs), np.concatenate(codes)


def _base_colors():
    lut = np.zeros((256, 3))
    for k, v in mats.MATERIALS.items():
        lut[v["code"]] = v["pbr"]["base_color"]
    return lut


LUT = _base_colors()
KERB = mats.MATERIALS["kerb"]["code"]


def _shade(attr, hit, depth, fog_m=None, view_dir=None):
    """Per-pixel colour from interpolated attributes: base colour by
    material, kerb stripes, Lambert sun + sky, distance fog."""
    code = np.rint(attr[..., 6]).astype(int).clip(0, 255)
    base = LUT[code]
    u = attr[..., 7]
    stripe = (np.floor(u * 2.0) % 2 == 1)  # kerb UV: 0.5 per metre -> 1 m blocks
    white = np.array(mats.MATERIALS["line_paint"]["pbr"]["base_color"])
    base = np.where(((code == KERB) & stripe)[..., None], white, base)
    n = attr[..., 3:6]
    n = n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9)
    lam = np.clip(n @ SUN, 0, 1)
    sky = 0.35 + 0.15 * np.clip(n[..., 2], 0, 1)
    col = base * (lam[..., None] * 2.2 + sky[..., None])
    if fog_m:
        f = 1 - np.exp(-np.where(np.isfinite(depth), depth, 0) / fog_m)
        col = col * (1 - f[..., None]) + SKY_HORIZON * 0.9 * f[..., None]
    return col


def _attrs(T, N, UV, C):
    n = len(T)
    A = np.zeros((n, 3, 9))
    A[..., 0:3] = T
    A[..., 3:6] = N
    A[..., 6] = C[:, None]
    A[..., 7:9] = UV
    return A


def ortho(T, N, UV, C, extent, px):
    x0, y0, x1, y1 = extent
    scale = px / max(x1 - x0, y1 - y0)
    W, H = int(math.ceil((x1 - x0) * scale)), int(math.ceil((y1 - y0) * scale))
    P = np.stack([(T[..., 0] - x0) * scale, (y1 - T[..., 1]) * scale], axis=-1)
    t = raster.Target(H, W, 9)
    raster.draw(t, P, -T[..., 2], _attrs(T, N, UV, C))
    img = _shade(t.attr_image(), t.hit(), None)
    img = np.where(t.hit()[..., None], img, np.array([0.12, 0.16, 0.10]))
    return img, scale, (x0, y1), t


def perspective(T, N, UV, C, cam, look, px=(1280, 720), fov_deg=70.0, far=2500.0, fog=900.0):
    W, H = px
    f = np.asarray(look, float) - np.asarray(cam, float)
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    rel = T - cam
    xc, yc, zc = rel @ r, rel @ u, rel @ f
    near = 0.4
    keep = (zc.min(axis=1) > near) & (zc.min(axis=1) < far)
    fx = (W / 2) / math.tan(math.radians(fov_deg) / 2)
    sx = W / 2 + fx * xc[keep] / zc[keep]
    sy = H / 2 - fx * yc[keep] / zc[keep]
    inview = (sx.max(axis=1) >= 0) & (sx.min(axis=1) < W) & (sy.max(axis=1) >= 0) & (sy.min(axis=1) < H)
    sel = np.nonzero(keep)[0][inview]
    P = np.stack([sx[inview], sy[inview]], axis=-1)
    t = raster.Target(H, W, 9)
    raster.draw(t, P, zc[sel], _attrs(T[sel], N[sel], UV[sel], C[sel]))
    img = _shade(t.attr_image(), t.hit(), t.depth_image(), fog)
    v = np.linspace(0, 1, H)[:, None, None]
    sky = SKY_TOP * (1 - v) + SKY_HORIZON * v
    img = np.where(t.hit()[..., None], img, np.broadcast_to(sky, img.shape))
    return img


def _label(img, text, x, y, color=(1, 1, 1), scale=2):
    font.draw(img, text, x, y, color, scale)


def plan_view(m, hf, comps, px, title):
    T, N, UV, C = _flatten(comps)
    e = hf.extent()
    img, scale, (x0, y1), _ = ortho(T, N, UV, C, e, px)
    img = _srgb(img)

    def to_px(x, y):
        return (np.asarray(x) - x0) * scale, (y1 - np.asarray(y)) * scale

    for ln in m.elements["timing"].get("lines", []):
        col = (1, 1, 1) if ln["kind"] == "start_finish" else (1, 0.85, 0.1)
        _line(img, *to_px([ln["from"][0], ln["to"][0]], [ln["from"][1], ln["to"][1]]), col, 3)
    for c in m.elements.get("corners", []):
        s = c["s_apex"]
        side = 1.0 if c["direction"] == "right" else -1.0
        p = m.offset_point(np.array([s]), np.array([side * (m.hw_left.max() + 25.0)]))[0]
        x, y = to_px(p[0], p[1])
        _label(img, c["name"], x - 8, y - 6, (1, 1, 0.6))
    for g in m.elements.get("grid", {}).get("slots", []):
        x, y = to_px(g["position"][0], g["position"][1])
        _dot(img, x, y, (0.2, 0.9, 1.0), 2)
    _label(img, title, 10, 10, (1, 1, 1), 3)
    # Scale bar: 500 m.
    bar = 500 * scale
    H = img.shape[0]
    img[H - 22:H - 18, 10:10 + int(bar)] = 1.0
    _label(img, "500 M", 12, H - 40)
    _label(img, "N", img.shape[1] - 30, 10)
    return img


def _line(img, xs, ys, col, w=2):
    H, W = img.shape[:2]
    for (xa, ya), (xb, yb) in zip(zip(xs[:-1], ys[:-1]), zip(xs[1:], ys[1:])):
        n = int(max(abs(xb - xa), abs(yb - ya))) + 1
        t = np.linspace(0, 1, n)
        x = (xa + (xb - xa) * t).astype(int)
        y = (ya + (yb - ya) * t).astype(int)
        for dx in range(-(w // 2), w // 2 + 1):
            for dy in range(-(w // 2), w // 2 + 1):
                ok = (x + dx >= 0) & (x + dx < W) & (y + dy >= 0) & (y + dy < H)
                img[(y + dy)[ok], (x + dx)[ok]] = col


def _dot(img, x, y, col, r=2):
    H, W = img.shape[:2]
    x, y = int(x), int(y)
    img[max(0, y - r):min(H, y + r + 1), max(0, x - r):min(W, x + r + 1)] = col


def elevation_map(m, hf, px, title):
    z = hf.z[::-1]
    lo, hi = float(z.min()), float(z.max())
    t = (z - lo) / max(hi - lo, 1e-6)
    stops = np.array([[0.10, 0.30, 0.15], [0.45, 0.60, 0.25], [0.75, 0.65, 0.40], [0.95, 0.95, 0.92]])
    idx = np.clip(t * 3, 0, 2.999)
    i = idx.astype(int)
    f = idx - i
    col = stops[i] * (1 - f[..., None]) + stops[i + 1] * f[..., None]
    gy, gx = np.gradient(z, hf.cell)
    n = np.stack([-gx, gy, np.ones_like(z)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    shade = np.clip(n @ SUN, 0, 1) * 0.7 + 0.3
    img = col * shade[..., None]
    # Contours every 5 m.
    c = np.floor(z / 5.0)
    edge = (np.abs(np.diff(c, axis=0, prepend=c[:1])) + np.abs(np.diff(c, axis=1, prepend=c[:, :1]))) > 0
    img[edge] *= 0.6
    k = max(1, int(round(max(img.shape[:2]) / px)))
    img = img[::k, ::k]
    sc = img.shape[1] / (hf.cols * hf.cell)
    e = hf.extent()
    xs = (m.x - e[0]) * sc
    ys = (e[3] - m.y) * sc
    _line(img, np.append(xs, xs[0]), np.append(ys, ys[0]), (0.1, 0.1, 0.1), 2)
    _label(img, f"{title}  {lo:.0f}..{hi:.0f} M", 10, 10, (1, 1, 1), 2)
    return img


def profile_chart(m, v_kph, px, title):
    W, H = px, int(px * 0.75)
    img = np.ones((H, W, 3)) * 0.97
    rows = [("ELEVATION M", m.z, (0.1, 0.3, 0.7)), ("GRADE %", 100 * m.grade, (0.4, 0.4, 0.4)),
            ("BANK DEG", np.degrees(m.bank), (0.7, 0.3, 0.1)), ("CURVATURE 1/KM", 1000 * m.kappa, (0.5, 0.1, 0.6)),
            ("WIDTH M", m.hw_left + m.hw_right, (0.2, 0.5, 0.2)), ("SPEED KM/H", v_kph, (0.8, 0.1, 0.1))]
    ph = (H - 40) // len(rows)
    for r, (name, series, col) in enumerate(rows):
        y0 = 30 + r * ph
        lo, hi = float(np.min(series)), float(np.max(series))
        if hi - lo < 1e-6:
            hi, lo = hi + 1, lo - 1
        x = 60 + (m.s / m.length) * (W - 80)
        y = y0 + ph - 8 - (series - lo) / (hi - lo) * (ph - 20)
        img[y0 + ph - 6, 60:W - 20] = 0.75
        _line(img, x, y, col, 1)
        _label(img, f"{name} {lo:.1f}..{hi:.1f}", 62, y0, (0.1, 0.1, 0.1), 1)
    for c in m.elements.get("corners", []):
        x = int(60 + c["s_apex"] / m.length * (W - 80))
        img[28:H - 10, x] = img[28:H - 10, x] * 0.85
        _label(img, c["name"], x - 6, 16, (0.2, 0.2, 0.2), 1)
    _label(img, title, 10, 2, (0, 0, 0), 2)
    return img


def views(m, hf, comps_near, comps_far, px, which=None):
    """Perspective views: dict name -> image."""
    T0, N0, U0, C0 = _flatten(comps_near)
    out = {}
    W = px
    size = (W, int(W * 9 / 16))
    eye = 1.1
    cams = []
    s0 = (-40.0) % m.length
    cams.append(("driver_start", s0, 0.0))
    for c in sorted(m.elements.get("corners", []), key=lambda c: c["radius_m"])[:2]:
        cams.append((f"driver_{c['name']}", (c["s_start"] - 90.0) % m.length, 0.0))
    for name, s, t in cams:
        if which and name not in which and "driver" not in which:
            continue
        p = m.offset_point(np.array([s]), np.array([t]), lift=eye)[0]
        q = m.offset_point(np.array([(s + 60.0) % m.length]), np.array([t]), lift=eye - 0.5)[0]
        out[name] = perspective(T0, N0, U0, C0, p, q, size)
    e = hf.extent()
    centre = np.array([(e[0] + e[2]) / 2, (e[1] + e[3]) / 2, float(np.median(hf.z))])
    span = max(e[2] - e[0], e[3] - e[1])
    T1, N1, U1, C1 = _flatten(comps_far)
    if not which or "aerial" in which:
        cam = centre + np.array([-0.15 * span, -0.55 * span, 0.42 * span])
        out["aerial"] = perspective(T1, N1, U1, C1, cam, centre, size, fov_deg=55, far=6 * span, fog=4 * span)
    gs = m.scenery.get("grandstands", [])
    if gs and (not which or "trackside" in which):
        g = gs[0]
        c = np.mean(np.array(g["footprint"]), axis=0)
        f = np.array(g["facing"])
        cam = np.array([c[0] - f[0] * 4, c[1] - f[1] * 4, g.get("base_z", 0) + 9.0])
        look = np.array([c[0] + f[0] * 60, c[1] + f[1] * 60, g.get("base_z", 0)])
        out["trackside_grandstand"] = perspective(T0, N0, U0, C0, cam, look, size, fov_deg=75)
    return out


def contact_sheet(images, cols=3, cell=640):
    names = list(images)
    rows = int(math.ceil(len(names) / cols))
    sheet = np.ones((rows * (cell * 9 // 16 + 24), cols * cell, 3)) * 0.1
    ch = cell * 9 // 16
    for k, n in enumerate(names):
        im = images[n]
        h, w = im.shape[:2]
        s = min(cell / w, ch / h)
        yi = (np.arange(int(h * s)) / s).astype(int).clip(0, h - 1)
        xi = (np.arange(int(w * s)) / s).astype(int).clip(0, w - 1)
        small = im[yi][:, xi]
        r, c = divmod(k, cols)
        y0, x0 = r * (ch + 24) + 22, c * cell
        sheet[y0:y0 + small.shape[0], x0:x0 + small.shape[1]] = small
        _label(sheet, n.upper(), x0 + 6, y0 - 18, (1, 1, 1), 2)
    return sheet


def render_all(m, hf, outdir, quality, v_kph, which=None):
    os.makedirs(outdir, exist_ok=True)
    px = int(quality.get("render_px", 1600))
    title = m.info.get("name", "").upper()
    comps1 = visual.components(m, hf, 1)
    comps0 = visual.components(m, hf, 0)
    comps0["vegetation"] = visual.trees_baked(m.scenery.get("trees", []), 1)
    images = {}
    if not which or "plan" in which:
        images["plan"] = plan_view(m, hf, comps1, px, title)
    if not which or "elevation" in which:
        images["elevation"] = elevation_map(m, hf, px, "ELEVATION")
    if not which or "profile" in which:
        images["profile"] = profile_chart(m, v_kph, px, title + " PROFILES")
    for k, v in views(m, hf, comps0, comps1, min(px, 1280), which).items():
        images[k] = _srgb(v)
    files = {}
    for k, im in images.items():
        p = os.path.join(outdir, f"{k}.png")
        png.write(p, im)
        files[k] = p
    sheet = contact_sheet(images)
    p = os.path.join(outdir, "contact_sheet.png")
    png.write(p, sheet)
    files["contact_sheet"] = p
    return files


def road_mask(m, hf, px):
    """Plan-view mask of the asphalt (for layout comparison): image, scale,
    top-left world corner."""
    comps = {"road": [x for x in visual.road_meshes(m, hf, 1) if x.material in ("asphalt", "line_paint")]}
    T, N, UV, C = _flatten(comps)
    e = hf.extent()
    _, scale, corner, t = ortho(T, N, UV, C, e, px)
    return t.hit(), scale, corner
