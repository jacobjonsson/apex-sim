"""UV layouts.

Painted body panels use the stable livery layout `stable_v1`: each face
is projected orthographically onto the view its normal faces most (left,
right, top, front, rear, bottom) and the views sit in fixed rectangles
of the unit square, scaled from the car's own bounds. A livery painted
on the template therefore lands on the same body region on every build,
every level of detail and every refinement of this car, and the regions
mean the same thing on every car using the layout.

Everything else gets a smart projection rescaled to world size (1 UV
unit = TILE metres) for tiled materials (carbon weave, honeycomb), or
keeps the analytic UVs it was built with (tires, discs).
"""

import math

import bmesh
import bpy
import numpy as np

TILE = 0.25

# Region rectangles (u0, v0, u1, v1) of stable_v1. Seen from outside, not
# mirrored: left side nose to the left, right side nose to the right,
# top nose to the right with the left side up, front and rear as seen.
REGIONS = {
    "left": (0.02, 0.79, 0.74, 0.98),
    "right": (0.02, 0.58, 0.74, 0.77),
    "top": (0.02, 0.22, 0.74, 0.56),
    "front": (0.02, 0.02, 0.37, 0.20),
    "rear": (0.39, 0.02, 0.74, 0.20),
    "bottom": (0.76, 0.02, 0.98, 0.98),
}


def bounds(spec):
    d = spec["derived"]
    return {"x0": d["x_tail"] - 0.12, "x1": d["x_nose"] + 0.20, "y0": -d["half_width"] - 0.06, "y1": d["half_width"] + 0.06,
            "z0": -0.02, "z1": max(spec["dimensions"]["height"], spec["aero"]["rear_wing"]["top_z"]) + 0.08}


def _fit(rect, a_range, b_range):
    """Affine map from (a, b) world rectangle into `rect`, uniform scale,
    centred. Returns (scale, offset_u, offset_v, a0, b0)."""
    u0, v0, u1, v1 = rect
    sa = (u1 - u0) / (a_range[1] - a_range[0])
    sb = (v1 - v0) / (b_range[1] - b_range[0])
    s = min(sa, sb)
    ou = u0 + ((u1 - u0) - s * (a_range[1] - a_range[0])) / 2
    ov = v0 + ((v1 - v0) - s * (b_range[1] - b_range[0])) / 2
    return s, ou, ov


def layout(spec):
    """The layout's maps: region -> (axes, flips, fit). Exposed for the
    livery painter and the template so all three agree."""
    b = bounds(spec)
    X, Y, Z = (b["x0"], b["x1"]), (b["y0"], b["y1"]), (b["z0"], b["z1"])
    maps = {
        # region: (a from world, b from world, a range, b range)
        "left": (lambda p: -p[0], lambda p: p[2], (-X[1], -X[0]), Z),
        "right": (lambda p: p[0], lambda p: p[2], X, Z),
        "top": (lambda p: p[0], lambda p: p[1], X, Y),
        "front": (lambda p: p[1], lambda p: p[2], Y, Z),
        "rear": (lambda p: -p[1], lambda p: p[2], (-Y[1], -Y[0]), Z),
        "bottom": (lambda p: p[1], lambda p: p[0], Y, X),
    }
    out = {}
    for r, (fa, fb, ar, br) in maps.items():
        s, ou, ov = _fit(REGIONS[r], ar, br)
        out[r] = (fa, fb, ar, br, s, ou, ov)
    return out


def region_of(n):
    ax = int(np.argmax(np.abs(n)))
    if ax == 0:
        return "front" if n[0] > 0 else "rear"
    if ax == 1:
        return "left" if n[1] > 0 else "right"
    return "top" if n[2] > 0 else "bottom"


def livery_unwrap(objs, spec):
    """UVMap of painted panels in the stable layout (world positions, so
    a panel's pivot or parent does not matter)."""
    L = layout(spec)
    stats = {}
    for ob in objs:
        me = ob.data
        if "UVMap" in me.uv_layers:
            me.uv_layers.remove(me.uv_layers["UVMap"])
        uvl = me.uv_layers.new(name="UVMap")
        mw = ob.matrix_world
        rot = mw.to_3x3()
        co = [mw @ v.co for v in me.vertices]
        uv = np.zeros((len(me.loops), 2))
        for poly in me.polygons:
            n = np.array((rot @ poly.normal).normalized()[:])
            r = region_of(n)
            stats[r] = stats.get(r, 0) + 1
            fa, fb, ar, br, s, ou, ov = L[r]
            for li in poly.loop_indices:
                p = co[me.loops[li].vertex_index]
                uv[li] = (ou + s * (fa(p) - ar[0]), ov + s * (fb(p) - br[0]))
        uvl.data.foreach_set("uv", uv.reshape(-1))
        ob["vg_uv_layout"] = "stable_v1"
    return stats


def world_unwrap(objs):
    """Smart projection for the given objects (one call), then each
    object's UVs scaled so one unit is TILE metres."""
    objs = [o for o in objs if o.type == "MESH" and len(o.data.polygons)]
    if not objs:
        return
    for o in bpy.context.scene.objects:
        o.select_set(False)
    for o in objs:
        if "UVMap" not in o.data.uv_layers:
            o.data.uv_layers.new(name="UVMap")
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(55.0), island_margin=0.003, area_weight=0.0, correct_aspect=True, scale_to_bounds=False)
    bpy.ops.object.mode_set(mode="OBJECT")
    for o in objs:
        o.select_set(False)
        rescale_world(o)


def rescale_world(ob):
    me = ob.data
    uvl = me.uv_layers["UVMap"]
    uv = np.empty(len(me.loops) * 2)
    uvl.data.foreach_get("uv", uv)
    uv = uv.reshape(-1, 2)
    a3, a2 = 0.0, 0.0
    sc = ob.matrix_world.to_scale()
    for poly in me.polygons:
        a3 += poly.area * abs(sc[0] * sc[1] * sc[2]) ** (2 / 3)
        idx = list(poly.loop_indices)
        p = uv[idx]
        a2 += 0.5 * abs(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))
    if a2 > 1e-12:
        k = math.sqrt(a3 / a2) / TILE
        uvl.data.foreach_set("uv", (uv * k).reshape(-1))
    ob["vg_uv_layout"] = "world"


def uv_stats(ob, layer="UVMap", grid=512):
    """Coverage and overlap of a UV layer: share of faces with a non-zero
    UV area, share of UV area outside [0, 1], and the share of covered
    texels covered more than once (rasterised on a grid)."""
    me = ob.data
    if layer not in me.uv_layers:
        return {"has_uv": False}
    uvl = me.uv_layers[layer]
    uv = np.empty(len(me.loops) * 2)
    uvl.data.foreach_get("uv", uv)
    uv = uv.reshape(-1, 2)
    if not np.all(np.isfinite(uv)):
        return {"has_uv": True, "finite": False}
    me.calc_loop_triangles()
    tris = np.array([t.loops[:] for t in me.loop_triangles], np.int64).reshape(-1, 3)
    P = uv[tris]
    area = 0.5 * np.abs((P[:, 1, 0] - P[:, 0, 0]) * (P[:, 2, 1] - P[:, 0, 1]) - (P[:, 2, 0] - P[:, 0, 0]) * (P[:, 1, 1] - P[:, 0, 1]))
    degenerate = float(np.mean(area < 1e-12)) if len(area) else 0.0
    inside = bool(np.all((uv >= -1e-6) & (uv <= 1 + 1e-6)))
    out = {"has_uv": True, "finite": True, "degenerate_share": degenerate, "in_unit_square": inside,
           "uv_area": float(area.sum())}
    if inside:
        out["overlap_share"] = _overlap(P, grid)
    return out


def _overlap(P, grid):
    """Share of covered cells hit by more than one triangle, sampling
    each triangle at cell centres (centre-in-triangle test)."""
    count = np.zeros((grid, grid), np.int16)
    g = grid
    for tri in P:
        lo = np.floor(tri.min(0) * g).astype(int)
        hi = np.ceil(tri.max(0) * g).astype(int)
        lo = np.clip(lo, 0, g - 1)
        hi = np.clip(hi, 0, g)
        if hi[0] <= lo[0] or hi[1] <= lo[1]:
            continue
        xs = (np.arange(lo[0], hi[0]) + 0.5) / g
        ys = (np.arange(lo[1], hi[1]) + 0.5) / g
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        a, b, c = tri
        d1 = (X - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (Y - b[1])
        d2 = (X - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (Y - c[1])
        d3 = (X - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (Y - a[1])
        neg = (d1 < 0) | (d2 < 0) | (d3 < 0)
        pos = (d1 > 0) | (d2 > 0) | (d3 > 0)
        inside = ~(neg & pos)
        count[lo[0]:hi[0], lo[1]:hi[1]] += inside.astype(np.int16)
    covered = int(np.sum(count > 0))
    return float(np.sum(count > 1) / covered) if covered else 0.0
