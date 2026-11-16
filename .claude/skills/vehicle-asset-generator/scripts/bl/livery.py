"""Livery images on the stable layout (uv.REGIONS): a procedural livery
painted in world space through the layout's inverse map, the template
image a livery designer paints over, and the swap of a livery image
without touching geometry.
"""

import math

import numpy as np

import materials
import uv as uvmod

# Seven-segment digits: segments a b c d e f g.
_SEG = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd", "6": "afgedc", "7": "abc", "8": "abcdefg", "9": "abcdfg"}


def _digit_mask(ch, X, Y):
    """Mask of a seven-segment digit in the unit box (X, Y in 0..1)."""
    t = 0.16
    segs = {
        "a": (X > t) & (X < 1 - t) & (Y > 1 - t),
        "d": (X > t) & (X < 1 - t) & (Y < t),
        "g": (X > t) & (X < 1 - t) & (np.abs(Y - 0.5) < t / 2),
        "f": (X < t) & (Y > 0.5) & (Y < 1 - t / 2),
        "e": (X < t) & (Y < 0.5) & (Y > t / 2),
        "b": (X > 1 - t) & (Y > 0.5) & (Y < 1 - t / 2),
        "c": (X > 1 - t) & (Y < 0.5) & (Y > t / 2),
    }
    m = np.zeros_like(X, bool)
    for s in _SEG.get(ch, ""):
        m |= segs[s]
    return m


def _number(text, A, B, ca, cb, h):
    """Mask of `text` centred at (ca, cb), digit height h, in world (A, B)."""
    w = h * 0.55
    gap = h * 0.15
    total = len(text) * w + (len(text) - 1) * gap
    m = np.zeros_like(A, bool)
    for i, ch in enumerate(text):
        x0 = ca - total / 2 + i * (w + gap)
        X = (A - x0) / w
        Y = (B - (cb - h / 2)) / h
        inside = (X >= 0) & (X <= 1) & (Y >= 0) & (Y <= 1)
        m |= inside & _digit_mask(ch, X, Y)
    return m


def paint(spec, size):
    """RGBA livery image (row 0 at the bottom, Blender's order)."""
    lv = spec["livery"]
    prim = np.array(lv["primary"])
    sec = np.array(lv["secondary"])
    acc = np.array(lv["accent"])
    img = np.zeros((size, size, 4), np.float32)
    img[..., :3] = prim * 0.6
    img[..., 3] = 1.0
    L = uvmod.layout(spec)
    v_idx, u_idx = np.mgrid[0:size, 0:size]
    U = (u_idx + 0.5) / size
    V = (v_idx + 0.5) / size
    d = spec["derived"]
    H = spec["dimensions"]["height"]
    num = str(lv["number"])
    door_x = 0.5 * (float(_x_of_u(spec, spec["body"]["panel_lines"]["u_door_front"])) + float(_x_of_u(spec, spec["body"]["panel_lines"]["u_door_rear"])))
    for r, (fa, fb, ar, br, s, ou, ov) in L.items():
        u0, v0, u1, v1 = uvmod.REGIONS[r]
        sel = (U >= u0) & (U <= u1) & (V >= v0) & (V <= v1)
        A = (U - ou) / s + ar[0]
        Bw = (V - ov) / s + br[0]
        col = np.broadcast_to(prim, U.shape + (3,)).copy()
        if lv["pattern"] in ("stripe", "split"):
            if r in ("top", "front", "rear", "bottom"):
                lat = A if r in ("front", "rear") else Bw if r == "top" else A
                band = np.abs(lat) < 0.17
                edge = (np.abs(lat) >= 0.17) & (np.abs(lat) < 0.20)
                col[band] = sec
                col[edge] = acc
            if r in ("left", "right"):
                x = -A if r == "left" else A
                z = Bw
                swoosh_c = 0.36 * H + 0.10 * np.tanh((x - d["x_rear_axle"]) * 1.2)
                band = np.abs(z - swoosh_c) < 0.05
                col[band] = sec
                col[(z < 0.20)] = acc
                if lv["pattern"] == "split":
                    col[(x < d["x_rear_axle"] + 0.6) & (z > swoosh_c + 0.05)] = sec
                # Number roundel on the door.
                rc = np.hypot(x - door_x, z - 0.52 * H)
                ring = rc < 0.24
                col[ring] = np.array([0.97, 0.97, 0.97])
                col[(rc >= 0.24) & (rc < 0.255)] = acc
                a_num = -x if r == "left" else x
                ca = -door_x if r == "left" else door_x
                col[ring & _number(num, a_num, z, ca, 0.52 * H, 0.26)] = acc
        if r == "top":
            hood_x = float(_x_of_u(spec, 1.2))
            rc = np.hypot(A - hood_x, Bw)
            col[rc < 0.20] = np.array([0.97, 0.97, 0.97])
            col[(rc < 0.20) & _number(num, -Bw, A, 0.0, hood_x, 0.22)] = acc
        img[..., :3][sel] = col[sel]
    return img


def _x_of_u(spec, u):
    d = spec["derived"]
    xt, xr, xf, xn = d["x_tail"], d["x_rear_axle"], d["x_front_axle"], d["x_nose"]
    if u < 0:
        return xr + u * (xr - xt)
    if u <= 1:
        return xr + u * (xf - xr)
    return xf + (u - 1) * (xn - xf)


def template(spec, size, paint_objs):
    """The layout template: region tints and every painted face's UV
    outline, for designers (row 0 at the bottom)."""
    img = np.ones((size, size, 4), np.float32)
    img[..., :3] = 0.93
    tints = {"left": (0.85, 0.9, 1.0), "right": (1.0, 0.9, 0.85), "top": (0.88, 1.0, 0.88), "front": (1.0, 1.0, 0.82),
             "rear": (0.92, 0.85, 1.0), "bottom": (0.85, 0.85, 0.85)}
    for r, (u0, v0, u1, v1) in uvmod.REGIONS.items():
        img[int(v0 * size):int(v1 * size), int(u0 * size):int(u1 * size), :3] = tints[r]
    for ob in paint_objs:
        me = ob.data
        uvl = me.uv_layers.get("UVMap")
        if uvl is None:
            continue
        uv = np.empty(len(me.loops) * 2)
        uvl.data.foreach_get("uv", uv)
        uv = uv.reshape(-1, 2)
        for poly in me.polygons:
            idx = list(poly.loop_indices)
            for a, b in zip(idx, idx[1:] + idx[:1]):
                p, q = uv[a], uv[b]
                n = max(2, int(np.abs(q - p).max() * size) + 1)
                t = np.linspace(0, 1, n)
                xs = np.clip(((p[0] + (q[0] - p[0]) * t) * size).astype(int), 0, size - 1)
                ys = np.clip(((p[1] + (q[1] - p[1]) * t) * size).astype(int), 0, size - 1)
                img[ys, xs, :3] = 0.25
    return img


def apply(mat_paint, img):
    """Point the paint material's base colour at `img` (replacing any
    previous livery image)."""
    nt = mat_paint.node_tree
    for n in list(nt.nodes):
        if n.type == "TEX_IMAGE" and n.image is not None and n.image.name.startswith("livery"):
            nt.nodes.remove(n)
    materials.add_image(mat_paint, img, "Base Color")
