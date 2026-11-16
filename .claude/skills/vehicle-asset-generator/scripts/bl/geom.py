"""Geometry building blocks (run inside Blender): interpolation, lofts,
lathes, swept tubes, extruded outlines, booleans, pivots.

Axes: x forward, y left, z up, metres. Builders return (verts, faces)
lists or Blender objects; nothing here knows about cars.
"""

import math

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


# --------------------------------------------------------------- curves

def pchip(xs, ys, xq):
    """Monotone cubic (Fritsch-Carlson) interpolation: no overshoot
    between control values. `xs` strictly increasing; clamps outside."""
    xs = np.asarray(xs, float)
    ys = np.asarray(ys, float)
    xq = np.clip(np.asarray(xq, float), xs[0], xs[-1])
    h = np.diff(xs)
    d = np.diff(ys) / h
    n = len(xs)
    m = np.zeros(n)
    if n == 2:
        m[:] = d[0]
    else:
        for k in range(1, n - 1):
            if d[k - 1] * d[k] <= 0:
                m[k] = 0.0
            else:
                w1, w2 = 2 * h[k] + h[k - 1], h[k] + 2 * h[k - 1]
                m[k] = (w1 + w2) / (w1 / d[k - 1] + w2 / d[k])
        m[0] = _pchip_end(h[0], h[1], d[0], d[1])
        m[-1] = _pchip_end(h[-1], h[-2], d[-1], d[-2])
    k = np.clip(np.searchsorted(xs, xq, side="right") - 1, 0, n - 2)
    t = (xq - xs[k]) / h[k]
    t2, t3 = t * t, t * t * t
    return ((2 * t3 - 3 * t2 + 1) * ys[k] + (t3 - 2 * t2 + t) * h[k] * m[k]
            + (-2 * t3 + 3 * t2) * ys[k + 1] + (t3 - t2) * h[k] * m[k + 1])


def _pchip_end(h0, h1, d0, d1):
    m = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1)
    if np.sign(m) != np.sign(d0):
        return 0.0
    if np.sign(d0) != np.sign(d1) and abs(m) > abs(3 * d0):
        return 3 * d0
    return m


def catmull_rom(points, counts, ghost_start=None, ghost_end=None, alpha=0.5):
    """Centripetal Catmull-Rom through `points` (2D or 3D), `counts[i]`
    samples on segment i (end excluded, the final point appended). Returns
    (samples, params) where params are segment index + fraction, so the
    control points land exactly on samples."""
    P = [np.asarray(p, float) for p in points]
    g0 = np.asarray(ghost_start, float) if ghost_start is not None else 2 * P[0] - P[1]
    g1 = np.asarray(ghost_end, float) if ghost_end is not None else 2 * P[-1] - P[-2]
    ext = [g0] + P + [g1]
    out, params = [], []
    for i in range(len(P) - 1):
        p0, p1, p2, p3 = ext[i], ext[i + 1], ext[i + 2], ext[i + 3]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(p1 - p0), 1e-6) ** alpha
        t2 = t1 + max(np.linalg.norm(p2 - p1), 1e-6) ** alpha
        t3 = t2 + max(np.linalg.norm(p3 - p2), 1e-6) ** alpha
        n = counts[i]
        for k in range(n):
            t = t1 + (t2 - t1) * k / n
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
            params.append(i + k / n)
    out.append(P[-1])
    params.append(float(len(P) - 1))
    return np.array(out), params


def monotone_curve(points, counts, ghost_start=None, ghost_end=None):
    """Curve through 2D/3D `points`: each coordinate a monotone cubic
    (PCHIP) of cumulative chord length, so it never overshoots between
    control points (a roof cannot bulge above its centre). Ghost points
    extend the ends (mirror images give a symmetric, smooth join).
    `counts[i]` samples on segment i; returns (samples, params) like
    catmull_rom."""
    P = [np.asarray(p, float) for p in points]
    ext = ([np.asarray(ghost_start, float)] if ghost_start is not None else []) + P + ([np.asarray(ghost_end, float)] if ghost_end is not None else [])
    E = np.array(ext)
    seg = np.maximum(np.linalg.norm(np.diff(E, axis=0), axis=1), 1e-9)
    s = np.concatenate([[0], np.cumsum(seg)])
    off = 1 if ghost_start is not None else 0
    out, params = [], []
    for i in range(len(P) - 1):
        a, b = s[off + i], s[off + i + 1]
        n = counts[i]
        q = a + (b - a) * np.arange(n) / n
        out.append(np.stack([pchip(s, E[:, k], q) for k in range(E.shape[1])], axis=1))
        params += [i + k / n for k in range(n)]
    out.append(P[-1][None, :])
    params.append(float(len(P) - 1))
    return np.vstack(out), params


def resample_polyline(pts, n):
    """`n` points evenly spaced by arc length along `pts`."""
    pts = np.asarray(pts, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    q = np.linspace(0, s[-1], n)
    return np.stack([np.interp(q, s, pts[:, k]) for k in range(pts.shape[1])], axis=1)


# --------------------------------------------------------------- meshes

def link(ob, coll=None):
    (coll or bpy.context.scene.collection).objects.link(ob)
    return ob


def mesh_object(name, verts, faces, material=None, smooth_angle=30.0, uvs=None, coll=None, face_materials=None, materials=None):
    """Object from vertex and face lists. `uvs`: per-face-corner list of
    (u, v) in face order, flattened (optional). `materials` + per-face
    `face_materials` indices, or one `material`."""
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(map(float, v)) for v in verts], [], [tuple(f) for f in faces])
    if uvs is not None:
        layer = me.uv_layers.new(name="UVMap")
        flat = np.asarray(uvs, float).reshape(-1)
        layer.data.foreach_set("uv", flat)
    if materials:
        for m in materials:
            me.materials.append(m)
        if face_materials is not None:
            me.polygons.foreach_set("material_index", np.asarray(face_materials, np.int32))
    elif material is not None:
        me.materials.append(material)
    me.validate(clean_customdata=False)
    ob = bpy.data.objects.new(name, me)
    link(ob, coll)
    smooth(ob, smooth_angle)
    return ob


def smooth(ob, angle_deg=30.0):
    """Smooth shading with edges sharper than `angle_deg` kept sharp."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    lim = math.radians(angle_deg)
    for f in bm.faces:
        f.smooth = True
    for e in bm.edges:
        e.smooth = len(e.link_faces) == 2 and e.calc_face_angle(math.pi) < lim
    bm.to_mesh(me)
    bm.free()
    me["smooth_angle"] = float(angle_deg)


def grid_faces(nu, nv, closed_v=False, offset=0, flip=False):
    """Quads of an nu x nv vertex grid (row-major, u slow)."""
    faces = []
    vmax = nv if closed_v else nv - 1
    for i in range(nu - 1):
        for j in range(vmax):
            j1 = (j + 1) % nv
            a, b, c, d = offset + i * nv + j, offset + (i + 1) * nv + j, offset + (i + 1) * nv + j1, offset + i * nv + j1
            faces.append((a, d, c, b) if flip else (a, b, c, d))
    return faces


def loft_rings(rings, cap_start=True, cap_end=True, flip=False):
    """Closed rings (each a list of 3D points, same count) lofted in order;
    caps are fans to the ring centroid. Returns verts, faces."""
    nr, nv = len(rings), len(rings[0])
    verts = [tuple(p) for r in rings for p in r]
    faces = grid_faces(nr, nv, closed_v=True, flip=flip)
    for which, cap in ((0, cap_start), (nr - 1, cap_end)):
        if not cap:
            continue
        c = np.mean(np.asarray(rings[which], float), axis=0)
        ci = len(verts)
        verts.append(tuple(c))
        base = which * nv
        for j in range(nv):
            j1 = (j + 1) % nv
            f = (base + j, base + j1, ci) if which == 0 else (base + j1, base + j, ci)
            faces.append(f[::-1] if flip else f)
    return verts, faces


def lathe(profile, segments, axis="y", uv=True):
    """Revolve a 2D profile [(r, a)] (r radius, a along the axis) about
    the axis through the origin. Open profile: an open surface; repeat the
    first point at the end for a closed one. Returns verts, faces, uvs
    (u round, v along the profile by arc length)."""
    prof = np.asarray(profile, float)
    closed = len(prof) > 2 and np.allclose(prof[0], prof[-1])
    if closed:
        prof = prof[:-1]
    n = len(prof)
    verts = []
    for k in range(segments):
        th = 2 * math.pi * k / segments
        c, s = math.cos(th), math.sin(th)
        for r, a in prof:
            if axis == "y":
                verts.append((r * c, a, r * s))
            elif axis == "x":
                verts.append((a, r * c, r * s))
            else:
                verts.append((r * c, r * s, a))
    faces = []
    uvs = []
    loop = np.vstack([prof, prof[:1]]) if closed else prof
    seg = np.linalg.norm(np.diff(loop, axis=0), axis=1)
    sv = np.concatenate([[0], np.cumsum(seg)])
    sv = sv / max(sv[-1], 1e-9)
    for k in range(segments):
        k1 = (k + 1) % segments
        for j in range(n if closed else n - 1):
            j1 = (j + 1) % n
            a, b, c, d = k * n + j, k1 * n + j, k1 * n + j1, k * n + j1
            faces.append((a, d, c, b) if axis == "y" else (a, b, c, d))
            if uv:
                u0, u1 = k / segments, (k + 1) / segments
                if axis == "y":
                    uvs += [(u0, sv[j]), (u0, sv[j + 1]), (u1, sv[j + 1]), (u1, sv[j])]
                else:
                    uvs += [(u0, sv[j]), (u1, sv[j]), (u1, sv[j + 1]), (u0, sv[j + 1])]
    return verts, faces, (uvs if uv else None)


def frames_along(points):
    """Rotation-minimising frames (tangent, normal, binormal) along a
    polyline (double reflection method)."""
    P = np.asarray(points, float)
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1)[:, None] + 1e-12
    ref = np.array([0.0, 0.0, 1.0]) if abs(T[0][2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    N = [np.cross(np.cross(T[0], ref), T[0])]
    N[0] /= np.linalg.norm(N[0])
    for i in range(len(P) - 1):
        v1 = P[i + 1] - P[i]
        c1 = v1 @ v1
        if c1 < 1e-18:
            N.append(N[-1])
            continue
        rL = N[-1] - (2 / c1) * (v1 @ N[-1]) * v1
        tL = T[i] - (2 / c1) * (v1 @ T[i]) * v1
        v2 = T[i + 1] - tL
        c2 = v2 @ v2
        n = rL - (2 / c2) * (v2 @ rL) * v2 if c2 > 1e-18 else rL
        N.append(n / np.linalg.norm(n))
    N = np.array(N)
    B = np.cross(T, N)
    return T, N, B


def sweep(points, section, cap=True, scale=None):
    """Sweep a closed 2D `section` [(a, b)] (in the normal/binormal plane)
    along a polyline. `scale`: per-point (sa, sb) multipliers. Returns
    verts, faces."""
    P = np.asarray(points, float)
    T, N, B = frames_along(P)
    rings = []
    for i, p in enumerate(P):
        sa, sb = scale[i] if scale is not None else (1.0, 1.0)
        rings.append([p + N[i] * a * sa + B[i] * b * sb for a, b in section])
    return loft_rings(rings, cap, cap)


def circle(r, n):
    return [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def rounded_rect(w, h, r, n_corner=4):
    """Closed outline of a w x h rectangle with corner radius r, centred."""
    pts = []
    r = min(r, w / 2 - 1e-4, h / 2 - 1e-4)
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, 90), (-w / 2 + r, -h / 2 + r, 180), (w / 2 - r, -h / 2 + r, 270)):
        for k in range(n_corner + 1):
            a = math.radians(a0 + 90 * k / n_corner)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def tube(points, radius, segments=12, cap=True):
    return sweep(points, circle(radius, segments), cap)


def extrude_outline(outline, depth, plane="xz", offset=0.0):
    """Prism from a closed 2D outline (any simple polygon, triangulated)
    extruded `depth` along the plane's normal, centred on `offset` along
    it. plane 'xz': outline (x, z), extruded along y; 'xy': along z;
    'yz': along x."""
    bm = bmesh.new()
    h = depth / 2
    vs = [bm.verts.new(_place(a, b, offset - h, plane)) for a, b in outline]
    f = bm.faces.new(vs)
    res = bmesh.ops.extrude_face_region(bm, geom=[f])
    shift = {"xz": (0, depth, 0), "xy": (0, 0, depth), "yz": (depth, 0, 0)}[plane]
    new_verts = [g for g in res["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=new_verts, vec=shift)
    bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 4], quad_method="BEAUTY", ngon_method="BEAUTY")
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    verts = [tuple(v.co) for v in bm.verts]
    faces = [tuple(v.index for v in f.verts) for f in bm.faces]
    bm.free()
    return verts, faces


def _place(a, b, c, plane):
    if plane == "xz":
        return (a, c, b)
    if plane == "xy":
        return (a, b, c)
    return (c, a, b)


def offset_polygon(pts, d):
    """Offset a closed 2D polygon (counter-clockwise) outwards by d (miter,
    clamped)."""
    P = np.asarray(pts, float)
    n = len(P)
    out = []
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]
        e1 = (b - a) / (np.linalg.norm(b - a) + 1e-12)
        e2 = (c - b) / (np.linalg.norm(c - b) + 1e-12)
        n1 = np.array([e1[1], -e1[0]])
        n2 = np.array([e2[1], -e2[0]])
        m = n1 + n2
        m /= np.linalg.norm(m) + 1e-12
        k = d / max(m @ n1, 0.3)
        out.append(b + m * k)
    return out


def polygon_area(pts):
    P = np.asarray(pts, float)
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


# --------------------------------------------------------------- objects

def bake_modifiers(ob):
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg), preserve_all_data_layers=True, depsgraph=dg)
    ob.modifiers.clear()
    old = ob.data
    ob.data = me
    me.name = ob.name
    if old.users == 0:
        bpy.data.meshes.remove(old)
    return ob


def boolean(ob, cutter, op="DIFFERENCE", solver="EXACT", remove_cutter=True):
    m = ob.modifiers.new("bool", "BOOLEAN")
    m.operation = op
    m.object = cutter
    m.solver = solver
    if hasattr(m, "material_mode"):
        m.material_mode = "TRANSFER"
    bake_modifiers(ob)
    if remove_cutter:
        me = cutter.data
        bpy.data.objects.remove(cutter)
        if me.users == 0:
            bpy.data.meshes.remove(me)
    return ob


def set_pivot(ob, pivot, rotation=None):
    """Move the object's origin to world point `pivot` (and optionally
    give its local frame `rotation`, a 3x3 Matrix) without moving its
    geometry. The object must have no parent yet."""
    pivot = Vector(pivot)
    R = rotation.to_4x4() if rotation is not None else Matrix.Identity(4)
    new_world = Matrix.Translation(pivot) @ R
    old_world = ob.matrix_world.copy()
    ob.data.transform(new_world.inverted() @ old_world)
    ob.matrix_world = new_world
    return ob


def parent_keep(child, parent):
    w = child.matrix_world.copy()
    child.parent = parent
    child.matrix_parent_inverse = Matrix.Identity(4)
    child.matrix_world = w


def empty(name, location=(0, 0, 0), parent=None, coll=None):
    e = bpy.data.objects.new(name, None)
    e.empty_display_size = 0.1
    link(e, coll)
    # matrix_world, not location: a location set now is not visible in
    # matrix_world until the depsgraph updates, and parent_keep reads it.
    e.matrix_world = Matrix.Translation(Vector(location))
    if parent is not None:
        parent_keep(e, parent)
    return e


def bvh_of(objs):
    """One BVH over the world-space triangles of `objs`."""
    verts, polys = [], []
    for ob in objs:
        me = ob.data
        mw = ob.matrix_world
        base = len(verts)
        verts += [mw @ v.co for v in me.vertices]
        polys += [[base + i for i in p.vertices] for p in me.polygons]
    return BVHTree.FromPolygons(verts, polys, epsilon=0.0)


def raycast(bvh, origin, direction, dist=10.0):
    loc, nor, idx, d = bvh.ray_cast(Vector(origin), Vector(direction).normalized(), dist)
    return (loc, nor) if loc is not None else (None, None)


def tri_count(ob):
    me = ob.data
    return sum(len(p.vertices) - 2 for p in me.polygons)


def mesh_hash(ob, digits=5):
    """Content hash of an object's geometry (rounded vertex positions and
    face indices), for determinism checks."""
    import hashlib
    me = ob.data
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    h = hashlib.sha256((np.round(co, digits) + 0.0).tobytes())
    idx = np.empty(len(me.loops), np.int64)
    me.loops.foreach_get("vertex_index", idx)
    h.update(idx.tobytes())
    return h.hexdigest()[:16]


def drop_loose(ob):
    """Remove vertices and edges no face uses (decimation leaves some)."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    loose_e = [e for e in bm.edges if not e.link_faces]
    loose_v = [v for v in bm.verts if not v.link_faces]
    if loose_e or loose_v:
        bmesh.ops.delete(bm, geom=loose_e, context="EDGES")
        bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
        bm.to_mesh(me)
    bm.free()


def canonical_order(ob, digits=6):
    """Sort vertices and faces by position. Blender's bmesh operators
    (extrude, boolean) order new elements by memory address, so the same
    input can come out in a different order; sorting makes the mesh, its
    hash and the exported file identical run to run. Call before custom
    normals are set (bmesh drops them)."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)

    def key(co):
        return tuple(round(c, digits) + 0.0 for c in co)

    # BMElemSeq.sort wants a number: rank the elements first.
    bm.verts.index_update()
    vkeys = [(key(v.co), v.index) for v in bm.verts]
    rank = {idx: r for r, (_k, idx) in enumerate(sorted(vkeys))}
    bm.verts.sort(key=lambda v: rank[v.index])
    bm.verts.index_update()
    bm.faces.index_update()
    fkeys = [(key(f.calc_center_median()), tuple(sorted(v.index for v in f.verts)), f.index) for f in bm.faces]
    frank = {k[2]: r for r, k in enumerate(sorted(fkeys))}
    bm.faces.sort(key=lambda f: frank[f.index])
    bm.to_mesh(me)
    bm.free()
    return ob


def finalize(ob, angle=None, recalc=True, merge=1e-6):
    """Weld coincident vertices, drop degenerate faces, make normals
    consistent (outward on closed pieces) and smooth by angle."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=merge)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-7)
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.calc_area() < 1e-12], context="FACES")
    bmesh.ops.delete(bm, geom=[e for e in bm.edges if not e.link_faces], context="EDGES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    if recalc:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    canonical_order(ob)
    smooth(ob, angle if angle is not None else me.get("smooth_angle", 30.0))
    return ob
