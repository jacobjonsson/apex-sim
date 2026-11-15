"""Formula Ford 1600 studio render (APE-194).

Builds an FF1600-class single-seater from scratch in Blender and renders
it with Cycles. Original design: the sim's own car (tools/drive/src/
car_model.rs), its colours (car #1: dark blue, white stripe) and sizes
from data/cars/ff1600_placeholder.toml and the tire files:

    wheelbase 2.45 m, track 1.52 m front / 1.50 m rear, 40 % front weight
    tires 6.0/21.0-13 front, 7.0/22.0-13 rear, 13 x 5.5 in rims
    no wings (class rules), no real logos or sponsors

Run headless:

    blender -b --factory-startup -P tools/blender/ff1600_render.py -- [--quick] [--out DIR]
        [--view front34|rear34|side|top] [--scene track|studio] [--exposure EV]

Writes DIR/ff1600_<scene>_<view>.png and DIR/ff1600_<scene>.blend (DIR
defaults to out/blender). The track scene needs the HDRI and asphalt scan
in data/raw (see the scene section). Axes as the sim (docs/CONVENTIONS.md): x forward, y left,
z up, metres; origin on the ground under the CG.
"""

import bmesh
import bpy
import math
import os
import sys
from mathutils import Euler, Matrix, Vector

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
QUICK = "--quick" in ARGS


def arg(name, default):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.abspath(arg("--out", os.path.join(REPO, "out", "blender")))
VIEW = arg("--view", "front34")
SCENE = arg("--scene", "track")  # track (HDRI) or studio
EXPOSURE = float(arg("--exposure", "0.0"))
SUN_DEG = float(arg("--sun", "75"))  # sun azimuth from the camera's, track scene

# Start empty: no default cube, light or camera.
for ob in list(bpy.data.objects):
    bpy.data.objects.remove(ob)

# --------------------------------------------------------------- dimensions

WHEELBASE = 2.45
WEIGHT_FRONT = 0.40
AXLE_X = [WHEELBASE * (1.0 - WEIGHT_FRONT), -WHEELBASE * WEIGHT_FRONT]  # 1.47, -0.98
TRACK = [1.52, 1.50]
INCH = 0.0254
# Tires: unloaded radius, tread width, section width; loaded radius a little less.
TIRE = [
    dict(radius=21.0 * INCH / 2, tread=6.0 * INCH, section=6.0 * INCH * 1.09),
    dict(radius=22.0 * INCH / 2, tread=7.0 * INCH, section=7.0 * INCH * 1.09),
]
LOADED = [TIRE[0]["radius"] - 0.006, TIRE[1]["radius"] - 0.007]
RIM_R = 13.0 * INCH / 2  # bead seat
RIM_HALF_W = 5.5 * INCH / 2
CAMBER = [math.radians(-1.5), math.radians(-1.0)]
STEER = math.radians(9.0)  # front wheels turned left, for the picture

# ---------------------------------------------------------------- helpers


def link(obj, coll=None):
    (coll or bpy.context.scene.collection).objects.link(obj)
    return obj


def smooth_by_angle(mesh, angle_deg=32.0):
    """Smooth shading with edges sharper than `angle_deg` kept sharp."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    lim = math.radians(angle_deg)
    for f in bm.faces:
        f.smooth = True
    for e in bm.edges:
        if len(e.link_faces) == 2:
            e.smooth = e.calc_face_angle(0.0) < lim
        else:
            e.smooth = False
    bm.to_mesh(mesh)
    bm.free()


def obj_from_bm(name, bm, mat=None, angle=32.0):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    smooth_by_angle(me, angle)
    ob = bpy.data.objects.new(name, me)
    if mat:
        me.materials.append(mat)
    return link(ob)


def bake(ob):
    """Apply all modifiers (no operators: works headless)."""
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.clear()
    old = ob.data
    ob.data = me
    if old.users == 0:
        bpy.data.meshes.remove(old)
    return ob


def boolean(ob, cutter, op="DIFFERENCE"):
    m = ob.modifiers.new("bool", "BOOLEAN")
    m.operation = op
    m.object = cutter
    m.solver = "EXACT"
    m.material_mode = "TRANSFER"
    bake(ob)
    bpy.data.objects.remove(cutter)


def catmull(p0, p1, p2, p3, t):
    t2, t3 = t * t, t * t * t
    return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3)


def densify(sections, step=0.015):
    """Catmull-Rom through section tuples (all fields), ~`step` apart in x."""
    out = []
    n = len(sections)
    for i in range(n - 1):
        p0 = sections[max(i - 1, 0)]
        p1, p2 = sections[i], sections[i + 1]
        p3 = sections[min(i + 2, n - 1)]
        m = max(2, int(abs(p2[0] - p1[0]) / step))
        for k in range(m):
            t = k / m
            out.append(tuple(catmull(a, b, c, d, t) for a, b, c, d in zip(p0, p1, p2, p3)))
    out.append(tuple(sections[-1]))
    return out


def superellipse(hw, hh, n, k, count, n_bottom=None):
    """Point k of `count` round a superellipse; the lower half can be
    squarer (n_bottom) for a flat floor with tight corners."""
    th = 2 * math.pi * k / count
    c, s = math.cos(th), math.sin(th)
    if s < 0 and n_bottom:
        n = max(n, n_bottom)
    return (hw * math.copysign(abs(c) ** (2 / n), c), hh * math.copysign(abs(s) ** (2 / n), s))


def loft(name, sections, mat, around=96, step=0.015, cap=(True, True), angle=32.0, n_bottom=None):
    """Body panel through superellipse sections (x, half_width, bottom, top,
    exponent[, y_centre]) along x. Returns the object and the dense
    sections."""
    dense = densify(sections, step)
    bm = bmesh.new()
    rings = []
    for s in dense:
        x, hw, bot, top, n = s[:5]
        yc = s[5] if len(s) > 5 else 0.0
        zc, hh = 0.5 * (top + bot), 0.5 * (top - bot)
        ring = []
        for k in range(around):
            y, z = superellipse(hw, hh, n, k, around, n_bottom)
            ring.append(bm.verts.new((x, yc + y, zc + z)))
        rings.append(ring)
    for a, b in zip(rings, rings[1:]):
        for k in range(around):
            k1 = (k + 1) % around
            bm.faces.new((a[k], a[k1], b[k1], b[k]))
    for end, ring in ((0, rings[0]), (1, rings[-1])):
        if cap[end]:
            s = dense[0] if end == 0 else dense[-1]
            yc = s[5] if len(s) > 5 else 0.0
            c = bm.verts.new((s[0], yc, 0.5 * (s[2] + s[3])))
            for k in range(around):
                bm.faces.new((ring[k], ring[(k + 1) % around], c))
    return obj_from_bm(name, bm, mat, angle), dense


def loft_top(dense, x, y):
    """Height of a loft's top at (x, y)."""
    i = 0
    xs = [s[0] for s in dense]
    desc = xs[0] > xs[-1]
    for j in range(len(xs) - 1):
        lo, hi = sorted((xs[j], xs[j + 1]))
        if lo <= x <= hi:
            i = j
            break
    a, b = dense[i], dense[i + 1]
    t = 0.0 if a[0] == b[0] else (x - a[0]) / (b[0] - a[0])
    s = [p + (q - p) * t for p, q in zip(a, b)]
    _, hw, bot, top, n = s[:5]
    yc = s[5] if len(s) > 5 else 0.0
    hh = 0.5 * (top - bot)
    u = min(abs(y - yc) / hw, 1.0)
    return 0.5 * (top + bot) + hh * max(0.0, 1.0 - u ** n) ** (1.0 / n)


def prism_z(name, cx, cy, ax, ay, n, z0, z1, mat, count=64):
    """Superellipse (plan) prism standing on z0 up to z1: a boolean cutter."""
    bm = bmesh.new()
    lo, hi = [], []
    for k in range(count):
        x, y = superellipse(ax, ay, n, k, count)
        lo.append(bm.verts.new((cx + x, cy + y, z0)))
        hi.append(bm.verts.new((cx + x, cy + y, z1)))
    for k in range(count):
        k1 = (k + 1) % count
        bm.faces.new((lo[k], lo[k1], hi[k1], hi[k]))
    bm.faces.new(list(reversed(lo)))
    bm.faces.new(hi)
    return obj_from_bm(name, bm, mat)


def prism_x(name, x0, x1, cy, cz, ay, az, n, mat, count=48):
    """Superellipse (front view) prism along x: a boolean cutter."""
    bm = bmesh.new()
    a, b = [], []
    for k in range(count):
        y, z = superellipse(ay, az, n, k, count)
        a.append(bm.verts.new((x0, cy + y, cz + z)))
        b.append(bm.verts.new((x1, cy + y, cz + z)))
    for k in range(count):
        k1 = (k + 1) % count
        bm.faces.new((a[k], a[k1], b[k1], b[k]))
    bm.faces.new(list(reversed(a)))
    bm.faces.new(b)
    return obj_from_bm(name, bm, mat)


def lathe(name, profile, mat, segs=128, closed=False, uv_metres=None, angle=40.0):
    """Revolve (r, w) points about the y axis (w along y). UV: u = arc
    length round at radius `uv_metres` (or 0..1), v = w [m]."""
    bm = bmesh.new()
    uvl = bm.loops.layers.uv.new("UVMap")
    rings = []
    for i in range(segs):
        phi = 2 * math.pi * i / segs
        rings.append([bm.verts.new((r * math.sin(phi), w, r * math.cos(phi))) for r, w in profile])
    npts = len(profile)
    last = npts if closed else npts - 1
    circ = 2 * math.pi * (uv_metres or 1.0 / (2 * math.pi))
    for i in range(segs):
        a, b = rings[i], rings[(i + 1) % segs]
        ua, ub = circ * i / segs, circ * (i + 1) / segs
        for j in range(last):
            j1 = (j + 1) % npts
            f = bm.faces.new((a[j], a[j1], b[j1], b[j]))
            for loop, (u, v) in zip(f.loops, ((ua, profile[j][1]), (ua, profile[j1][1]), (ub, profile[j1][1]), (ub, profile[j][1]))):
                loop[uvl].uv = (u, v)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    return obj_from_bm(name, bm, mat, angle)


def tube(name, pts, radius, mat, smooth=False, res=4, caps=True):
    """A tube along points (poly, or a smooth Bezier through them)."""
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = radius
    cu.bevel_resolution = res
    cu.use_fill_caps = caps
    if smooth:
        sp = cu.splines.new("BEZIER")
        sp.bezier_points.add(len(pts) - 1)
        for bp, p in zip(sp.bezier_points, pts):
            bp.co = p
            bp.handle_left_type = bp.handle_right_type = "AUTO"
    else:
        sp = cu.splines.new("POLY")
        sp.points.add(len(pts) - 1)
        for pt, p in zip(sp.points, pts):
            pt.co = (*p, 1.0)
    sp.use_smooth = True
    ob = bpy.data.objects.new(name, cu)
    cu.materials.append(mat)
    return link(ob)


def box(name, centre, size, mat, bevel=0.0, rot=(0, 0, 0)):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co = Vector((v.co.x * size[0], v.co.y * size[1], v.co.z * size[2]))
    ob = obj_from_bm(name, bm, mat)
    ob.location = centre
    ob.rotation_euler = rot
    if bevel:
        m = ob.modifiers.new("bevel", "BEVEL")
        m.width = bevel
        m.segments = 3
        m.limit_method = "NONE"
        bake(ob)
        smooth_by_angle(ob.data, 35)
    return ob


def cylinder_y(name, r, w0, w1, mat, segs=48):
    return lathe(name, [(0.0, w0), (r, w0), (r, w1), (0.0, w1)], mat, segs, angle=30)


def ellipsoid(name, centre, radii, mat, segs=32):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=segs, v_segments=segs // 2, radius=1.0)
    for v in bm.verts:
        v.co = Vector((v.co.x * radii[0], v.co.y * radii[1], v.co.z * radii[2]))
    ob = obj_from_bm(name, bm, mat, 80)
    ob.location = centre
    return ob


def parent(child, par):
    child.parent = par
    return child


# -------------------------------------------------------------- materials


class Nodes:
    def __init__(self, mat):
        self.t = mat.node_tree
        self.n = self.t.nodes
        self.l = self.t.links

    def add(self, kind, **ins):
        node = self.n.new(kind)
        for k, v in ins.items():
            if k.startswith("_"):
                setattr(node, k[1:], v)
            else:
                self.set(node.inputs[k], v)
        return node

    def set(self, sock, v):
        if hasattr(v, "bl_idname") or isinstance(v, bpy.types.NodeSocket):
            out = v if isinstance(v, bpy.types.NodeSocket) else v.outputs[0]
            self.l.new(out, sock)
        else:
            sock.default_value = v

    def math(self, op, a, b=0.0, clamp=False):
        m = self.add("ShaderNodeMath", _operation=op, _use_clamp=clamp)
        self.set(m.inputs[0], a)
        self.set(m.inputs[1], b)
        return m.outputs[0]


def material(name, color, rough=0.5, metal=0.0, coat=0.0, coat_rough=0.03, spec=0.5, **extra):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*color, 1.0)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    p.inputs["Coat Weight"].default_value = coat
    p.inputs["Coat Roughness"].default_value = coat_rough
    p.inputs["Specular IOR Level"].default_value = spec
    for k, v in extra.items():
        p.inputs[k.replace("_", " ")].default_value = v
    m.diffuse_color = (*color, 1.0)
    return m


def principled(m):
    return m.node_tree.nodes["Principled BSDF"]


def noise_bump(m, scale, strength, distance=0.001, target="Normal"):
    g = Nodes(m)
    tc = g.add("ShaderNodeTexCoord")
    nz = g.add("ShaderNodeTexNoise", Scale=scale, Detail=6.0)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    b = g.add("ShaderNodeBump", Strength=strength, Distance=distance)
    g.l.new(nz.outputs["Fac"], b.inputs["Height"])
    g.l.new(b.outputs["Normal"], principled(m).inputs[target])
    return b


BLUE = (0.016, 0.075, 0.30)
WHITE = (0.80, 0.80, 0.78)

# Body paint: solid blue under clearcoat, white stripe along the top,
# panel seams cut into it, a touch of orange peel in the clear.
PAINT = material("paint", BLUE, rough=0.32, coat=1.0, coat_rough=0.025)


def paint_nodes(m):
    g = Nodes(m)
    p = principled(m)
    tc = g.add("ShaderNodeTexCoord")
    sep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(tc.outputs["Object"], sep.inputs[0])
    geo = g.add("ShaderNodeNewGeometry")
    nsep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(geo.outputs["Normal"], nsep.inputs[0])
    x, y, z = sep.outputs
    # Stripe: |y| < 0.065 on surfaces facing up, nose tip to engine cover.
    ay = g.math("ABSOLUTE", y)
    inside = g.math("LESS_THAN", ay, 0.065)
    up = g.math("GREATER_THAN", nsep.outputs[2], 0.35)
    stripe = g.math("MULTIPLY", inside, up)
    # Thin blue pinline 8 mm inside the stripe's edge.
    pin = g.math("MULTIPLY", g.math("GREATER_THAN", ay, 0.046), g.math("LESS_THAN", ay, 0.052))
    stripe = g.math("SUBTRACT", stripe, g.math("MULTIPLY", pin, up), clamp=True)
    mix = g.add("ShaderNodeMix", _data_type="RGBA", A=(*BLUE, 1), B=(*WHITE, 1))
    g.l.new(stripe, mix.inputs["Factor"])
    # Panel seams: nose/tub join and engine cover front, 1.2 mm grooves.
    seam = 0.0
    for sx in (0.47, -0.635):
        d = g.math("ABSOLUTE", g.math("SUBTRACT", x, sx))
        s = g.math("LESS_THAN", d, 0.0009)
        seam = s if seam == 0.0 else g.math("ADD", seam, s)
    dark = g.add("ShaderNodeMix", _data_type="RGBA", B=(0.005, 0.005, 0.006, 1))
    g.l.new(mix.outputs["Result"], dark.inputs["A"])
    g.l.new(seam, dark.inputs["Factor"])
    g.l.new(dark.outputs["Result"], p.inputs["Base Color"])
    # Orange peel in the clearcoat, seams in the base normal.
    nz = g.add("ShaderNodeTexNoise", Scale=900.0, Detail=2.0)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    peel = g.add("ShaderNodeBump", Strength=0.035, Distance=0.0003)
    g.l.new(nz.outputs["Fac"], peel.inputs["Height"])
    g.l.new(peel.outputs["Normal"], p.inputs["Coat Normal"])
    sb = g.add("ShaderNodeBump", Strength=0.6, Distance=0.0006, _invert=True)
    g.l.new(seam, sb.inputs["Height"])
    g.l.new(sb.outputs["Normal"], p.inputs["Normal"])


paint_nodes(PAINT)


def socket_source(g, sock):
    """What feeds `sock`: its link's output, or a value node holding its
    default (colour or float)."""
    if sock.is_linked:
        return sock.links[0].from_socket
    if sock.type == "RGBA":
        n = g.add("ShaderNodeRGB")
        n.outputs[0].default_value = sock.default_value
    else:
        n = g.add("ShaderNodeValue")
        n.outputs[0].default_value = sock.default_value
    return n.outputs[0]


def weather(m, color, amount, scale, rough_to=None, mask=None, lo=0.42, hi=0.68):
    """Blotchy dirt over a material: `color` laid where a noise (in object
    space, `scale`) is high, up to `amount`, times an optional `mask`
    (g, tex_coord) -> socket; roughness pulled toward `rough_to` with it."""
    g = Nodes(m)
    p = principled(m)
    tc = g.add("ShaderNodeTexCoord")
    nz = g.add("ShaderNodeTexNoise", Scale=scale, Detail=8.0, Roughness=0.62)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    f = g.add("ShaderNodeMapRange", **{"From Min": lo, "From Max": hi, "To Min": 0.0, "To Max": amount})
    g.l.new(nz.outputs["Fac"], f.inputs["Value"])
    fac = f.outputs["Result"]
    if mask:
        fac = g.math("MULTIPLY", fac, mask(g, tc))
    base = socket_source(g, p.inputs["Base Color"])
    mix = g.add("ShaderNodeMix", _data_type="RGBA", B=(*color, 1))
    g.l.new(base, mix.inputs["A"])
    g.l.new(fac, mix.inputs["Factor"])
    g.l.new(mix.outputs["Result"], p.inputs["Base Color"])
    if rough_to is not None:
        r0 = socket_source(g, p.inputs["Roughness"])
        rm = g.add("ShaderNodeMix", _data_type="FLOAT", B=rough_to)
        g.l.new(r0, rm.inputs["A"])
        g.l.new(fac, rm.inputs["Factor"])
        g.l.new(rm.outputs["Result"], p.inputs["Roughness"])
    return fac


def low_on_car(top):
    """Mask: 1 at the ground fading to 0 at `top` metres up."""
    def mask(g, tc):
        sep = g.add("ShaderNodeSeparateXYZ")
        g.l.new(tc.outputs["Object"], sep.inputs[0])
        r = g.add("ShaderNodeMapRange", **{"From Min": 0.03, "From Max": top, "To Min": 1.0, "To Max": 0.0})
        g.l.new(sep.outputs[2], r.inputs["Value"])
        return r.outputs["Result"]
    return mask


def paint_wear(m):
    """Road grime low down, stone chips on the nose's leading edge and
    faint swirl marks in the clear."""
    weather(m, (0.075, 0.068, 0.058), 0.45, 9.0, rough_to=0.7, mask=low_on_car(0.20))
    g = Nodes(m)
    p = principled(m)
    tc = g.add("ShaderNodeTexCoord")
    sep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(tc.outputs["Object"], sep.inputs[0])
    geo = g.add("ShaderNodeNewGeometry")
    nsep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(geo.outputs["Normal"], nsep.inputs[0])
    vor = g.add("ShaderNodeTexVoronoi", Scale=55.0, Randomness=1.0)
    g.l.new(tc.outputs["Object"], vor.inputs["Vector"])
    size = g.add("ShaderNodeTexNoise", Scale=30.0)
    g.l.new(tc.outputs["Object"], size.inputs["Vector"])
    radius = g.math("MULTIPLY", g.math("SUBTRACT", size.outputs["Fac"], 0.35, clamp=True), 0.22)
    chip = g.math("LESS_THAN", vor.outputs["Distance"], radius)
    front = g.math("MULTIPLY", g.math("GREATER_THAN", sep.outputs[0], 1.72), g.math("GREATER_THAN", nsep.outputs[0], 0.12))
    chip = g.math("MULTIPLY", chip, front)
    mix = g.add("ShaderNodeMix", _data_type="RGBA", B=(0.55, 0.55, 0.52, 1))
    g.l.new(socket_source(g, p.inputs["Base Color"]), mix.inputs["A"])
    g.l.new(chip, mix.inputs["Factor"])
    g.l.new(mix.outputs["Result"], p.inputs["Base Color"])
    cw = g.math("SUBTRACT", 1.0, chip)
    g.l.new(cw, p.inputs["Coat Weight"])
    swirl = g.add("ShaderNodeTexNoise", Scale=22.0, Detail=10.0, Distortion=2.0)
    g.l.new(tc.outputs["Object"], swirl.inputs["Vector"])
    cr = g.add("ShaderNodeMapRange", **{"From Min": 0.35, "From Max": 0.75, "To Min": 0.015, "To Max": 0.07})
    g.l.new(swirl.outputs["Fac"], cr.inputs["Value"])
    g.l.new(cr.outputs["Result"], p.inputs["Coat Roughness"])


paint_wear(PAINT)

INTERIOR = material("interior", (0.012, 0.012, 0.013), rough=0.85)
noise_bump(INTERIOR, 300.0, 0.15)
SUEDE = material("suede", (0.01, 0.01, 0.011), rough=0.95, Sheen_Weight=0.4)
RADIATOR = material("radiator", (0.04, 0.04, 0.042), rough=0.5, metal=0.6)


def radiator_nodes(m):
    g = Nodes(m)
    tc = g.add("ShaderNodeTexCoord")
    wv = g.add("ShaderNodeTexWave", Scale=180.0, Distortion=0.0, _wave_type="BANDS", _bands_direction="Y")
    g.l.new(tc.outputs["Object"], wv.inputs["Vector"])
    b = g.add("ShaderNodeBump", Strength=0.8, Distance=0.001)
    g.l.new(wv.outputs["Fac"], b.inputs["Height"])
    g.l.new(b.outputs["Normal"], principled(m).inputs["Normal"])


radiator_nodes(RADIATOR)
SATIN_BLACK = material("satin_black", (0.015, 0.015, 0.016), rough=0.4, coat=0.3, coat_rough=0.2)
PLATED = material("plated_steel", (0.62, 0.62, 0.64), rough=0.28, metal=1.0)
noise_bump(PLATED, 400.0, 0.05)
ALLOY = material("wheel_alloy", (0.70, 0.70, 0.72), rough=0.24, metal=1.0, coat=0.6, coat_rough=0.05)
CAST = material("cast_alloy", (0.36, 0.36, 0.35), rough=0.55, metal=0.9)
noise_bump(CAST, 220.0, 0.25)
IRON = material("disc_iron", (0.30, 0.30, 0.31), rough=0.42, metal=1.0)
CALIPER = material("caliper", (0.55, 0.42, 0.10), rough=0.35, metal=1.0)
ANODISED = material("anodised", (0.10, 0.10, 0.11), rough=0.35, metal=1.0)
SPRING = material("spring", (0.80, 0.30, 0.02), rough=0.3, coat=0.8)
CHROME = material("chrome", (0.90, 0.90, 0.92), rough=0.06, metal=1.0)
EXHAUST = material("exhaust", (0.42, 0.36, 0.30), rough=0.38, metal=1.0)
noise_bump(EXHAUST, 60.0, 0.1)
MIRROR = material("mirror_glass", (0.85, 0.86, 0.88), rough=0.0, metal=1.0)
LENS = material("rain_lens", (0.35, 0.01, 0.01), rough=0.05, Transmission_Weight=0.6)
DECAL_WHITE = material("decal_white", WHITE, rough=0.3, coat=1.0, coat_rough=0.03)
DECAL_BLACK = material("decal_black", (0.008, 0.008, 0.009), rough=0.3, coat=1.0, coat_rough=0.03)
CARBON = material("carbon", (0.02, 0.02, 0.022), rough=0.35, coat=1.0, coat_rough=0.04)


def carbon_nodes(m):
    g = Nodes(m)
    tc = g.add("ShaderNodeTexCoord")
    ck = g.add("ShaderNodeTexChecker", Scale=160.0, Color1=(0.03, 0.03, 0.033, 1), Color2=(0.008, 0.008, 0.009, 1))
    g.l.new(tc.outputs["Object"], ck.inputs["Vector"])
    g.l.new(ck.outputs["Color"], principled(m).inputs["Base Color"])


carbon_nodes(CARBON)
DISPLAY = material("display", (0.0, 0.0, 0.0), rough=0.1, Emission_Color=(0.2, 0.55, 0.9, 1), Emission_Strength=0.8)
BELT = material("belt", (0.45, 0.02, 0.02), rough=0.8, Sheen_Weight=0.5)

# Rubber: sidewall smooth, tread scrubbed lighter and rough, grooves cut by
# a bump from the UV (u round the tire, v across it, both in metres).
def rubber(name, tread_half):
    m = material(name, (0.022, 0.022, 0.024), rough=0.72)
    g = Nodes(m)
    p = principled(m)
    uv = g.add("ShaderNodeUVMap", _uv_map="UVMap")
    sep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(uv.outputs["UV"], sep.inputs[0])
    u, v = sep.outputs[0], sep.outputs[1]
    av = g.math("ABSOLUTE", v)
    attr = g.add("ShaderNodeAttribute", _attribute_name="tread")
    tread = attr.outputs["Fac"]
    # Two circumferential grooves at +-0.32 of the tread half width.
    cg = g.math("LESS_THAN", g.math("ABSOLUTE", g.math("SUBTRACT", av, 0.32 * tread_half)), 0.0035)
    # Slanted lateral grooves outside them, chevrons pointing forward.
    s = g.math("ADD", u, g.math("MULTIPLY", av, 0.55))
    f = g.math("FRACT", g.math("DIVIDE", s, 0.055))
    lg = g.math("MULTIPLY", g.math("LESS_THAN", f, 0.09), g.math("GREATER_THAN", av, 0.32 * tread_half + 0.004))
    # Short sipes in the centre rib.
    f2 = g.math("FRACT", g.math("DIVIDE", g.math("SUBTRACT", u, g.math("MULTIPLY", av, 0.3)), 0.0275))
    sp = g.math("MULTIPLY", g.math("LESS_THAN", f2, 0.06), g.math("LESS_THAN", av, 0.32 * tread_half - 0.006))
    groove = g.math("MULTIPLY", g.math("MAXIMUM", g.math("MAXIMUM", cg, lg), g.math("MULTIPLY", sp, 0.5)), tread)
    b = g.add("ShaderNodeBump", Strength=1.0, Distance=0.004, _invert=True)
    g.l.new(groove, b.inputs["Height"])
    nz = g.add("ShaderNodeTexNoise", Scale=500.0, Detail=4.0)
    tc = g.add("ShaderNodeTexCoord")
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    b2 = g.add("ShaderNodeBump", Strength=0.12, Distance=0.0005)
    g.l.new(nz.outputs["Fac"], b2.inputs["Height"])
    g.l.new(b2.outputs["Normal"], b.inputs["Normal"])
    g.l.new(b.outputs["Normal"], p.inputs["Normal"])
    # Colour and roughness: scrubbed tread lighter, grooves darker.
    col = g.add("ShaderNodeMix", _data_type="RGBA", A=(0.022, 0.022, 0.024, 1), B=(0.045, 0.044, 0.044, 1))
    g.l.new(tread, col.inputs["Factor"])
    col2 = g.add("ShaderNodeMix", _data_type="RGBA", B=(0.01, 0.01, 0.011, 1))
    g.l.new(col.outputs["Result"], col2.inputs["A"])
    g.l.new(groove, col2.inputs["Factor"])
    g.l.new(col2.outputs["Result"], p.inputs["Base Color"])
    r = g.add("ShaderNodeMapRange", **{"From Min": 0.0, "From Max": 1.0, "To Min": 0.62, "To Max": 0.9})
    g.l.new(tread, r.inputs["Value"])
    g.l.new(r.outputs["Result"], p.inputs["Roughness"])
    return m


RUBBER = [rubber("rubber_front", TIRE[0]["tread"] / 2), rubber("rubber_rear", TIRE[1]["tread"] / 2)]
for m in RUBBER:
    # Dust on the sidewalls, rubber pick-up (dull, darker) on the tread.
    weather(m, (0.06, 0.056, 0.05), 0.2, 14.0, rough_to=0.88)
    weather(m, (0.012, 0.012, 0.012), 0.6, 60.0, rough_to=0.95, lo=0.5, hi=0.75)

# Brake dust on the wheels, heavier toward the hub.
weather(ALLOY, (0.11, 0.09, 0.07), 0.55, 25.0, rough_to=0.55)
weather(CAST, (0.10, 0.09, 0.075), 0.5, 12.0, rough_to=0.8)
weather(PLATED, (0.10, 0.09, 0.075), 0.35, 30.0, rough_to=0.6)

# ---------------------------------------------------------------- bodywork

# (x, half width, bottom, top, superellipse exponent): nose tip to tail.
BODY = [
    (2.185, 0.010, 0.130, 0.148, 2.0),
    (2.170, 0.040, 0.110, 0.170, 2.4),
    (2.120, 0.080, 0.088, 0.195, 2.8),
    (2.000, 0.125, 0.070, 0.230, 3.0),
    (1.800, 0.170, 0.060, 0.272, 3.0),
    (1.550, 0.208, 0.052, 0.325, 3.0),
    (1.300, 0.238, 0.048, 0.380, 3.0),
    (1.000, 0.262, 0.044, 0.445, 3.0),
    (0.700, 0.288, 0.040, 0.530, 3.1),
    (0.450, 0.302, 0.036, 0.595, 3.3),
    (0.250, 0.310, 0.035, 0.620, 3.7),
    (-0.100, 0.312, 0.035, 0.600, 4.0),
    (-0.550, 0.310, 0.035, 0.590, 4.0),
    (-0.660, 0.300, 0.040, 0.625, 3.6),
    (-0.800, 0.272, 0.060, 0.665, 3.2),
    (-0.950, 0.232, 0.100, 0.630, 3.0),
    (-1.100, 0.192, 0.140, 0.545, 2.8),
    (-1.240, 0.152, 0.170, 0.450, 2.6),
    (-1.300, 0.135, 0.185, 0.405, 2.5),
]
body, BODY_DENSE = loft("body", list(reversed(BODY)), PAINT, around=128, step=0.012, angle=50, n_bottom=7.0)

# Cockpit opening: a rounded pocket down to the floor, lined in black.
COCKPIT = dict(cx=-0.165, ax=0.455, ay=0.226, n=3.2)
boolean(body, prism_z("cockpit_cut", COCKPIT["cx"], 0.0, COCKPIT["ax"], COCKPIT["ay"], COCKPIT["n"], 0.10, 1.2, INTERIOR, count=96))
smooth_by_angle(body.data, 50)

# Padded rim round the opening.
rim_pts = []
for k in range(97):
    px, py = superellipse(COCKPIT["ax"] + 0.004, COCKPIT["ay"] + 0.004, COCKPIT["n"], k, 96)
    x, y = COCKPIT["cx"] + px, py
    rim_pts.append((x, y, loft_top(BODY_DENSE, x, y) + 0.004))
tube("cockpit_rim", rim_pts, 0.017, SUEDE, smooth=False, res=3)

# Headrest pad behind the opening.
box("headrest", (-0.655, 0.0, 0.60), (0.10, 0.30, 0.13), SUEDE, bevel=0.035)

# Sidepods, (x, half width, bottom, top, exponent, y centre), one each side.
SIDEPOD = [
    (0.140, 0.105, 0.075, 0.290, 4.0, 0.400),
    (0.080, 0.125, 0.050, 0.330, 5.0, 0.402),
    (-0.200, 0.130, 0.040, 0.345, 5.0, 0.404),
    (-0.560, 0.115, 0.050, 0.320, 4.2, 0.385),
    (-0.800, 0.078, 0.085, 0.260, 3.2, 0.335),
    (-0.900, 0.035, 0.120, 0.190, 2.4, 0.300),
]
sidepods = []
for side in (1, -1):
    secs = [(x, hw, b, t, n, side * yc) for x, hw, b, t, n, yc in reversed(SIDEPOD)]
    pod, dense = loft(f"sidepod_{'L' if side > 0 else 'R'}", secs, PAINT, around=96, step=0.012, angle=50, n_bottom=7.0)
    # Radiator inlet: a pocket in the front, the core at its back.
    boolean(pod, prism_x("inlet_cut", -0.03, 0.30, side * 0.405, 0.188, 0.097, 0.098, 5.0, RADIATOR))
    smooth_by_angle(pod.data, 50)
    sidepods.append((pod, dense))

# ---------------------------------------------------------- cockpit details

# Seat (carbon) and harness.
loft("seat", [(-0.615, 0.20, 0.10, 0.56, 3.0), (-0.52, 0.21, 0.10, 0.50, 3.0), (-0.40, 0.20, 0.10, 0.26, 3.0), (-0.20, 0.17, 0.10, 0.22, 3.0)], CARBON, around=48)
for side in (1, -1):
    tube(f"belt_{side}", [(-0.60, side * 0.085, 0.60), (-0.50, side * 0.075, 0.48), (-0.30, side * 0.03, 0.30), (-0.22, 0.0, 0.25)], 0.012, BELT, smooth=True)

# Steering wheel: suede rim, three spokes, quick-release boss on a column.
SW_C = Vector((0.155, 0.0, 0.585))
SW_ROT = Euler((0.0, math.radians(-68.0), 0.0))
bpy.ops.mesh.primitive_torus_add(major_radius=0.125, minor_radius=0.015, major_segments=72, minor_segments=16, location=SW_C, rotation=SW_ROT)
sw = bpy.context.active_object
sw.name = "steering_wheel"
sw.data.materials.append(SUEDE)
sw.data.shade_smooth()
for k in range(3):
    a = math.radians(90 + 120 * k)
    local = Vector((0.12 * math.cos(a), 0.12 * math.sin(a), 0.0))
    tube(f"spoke_{k}", [SW_C, SW_C + SW_ROT.to_matrix() @ local], 0.008, ANODISED)
tube("column", [SW_C + SW_ROT.to_matrix() @ Vector((0, 0, -0.01)), (0.42, 0.0, 0.50)], 0.02, ANODISED)
box("dash", (0.36, 0.0, 0.52), (0.04, 0.40, 0.14), CARBON, bevel=0.01)
box("display", (0.34, 0.0, 0.565), (0.005, 0.11, 0.05), DISPLAY, rot=(0, math.radians(-20), 0))

# Wind deflector: a smoked screen on the scuttle.
SCREEN = material("screen", (0.55, 0.56, 0.58), rough=0.0, Transmission_Weight=1.0, IOR=1.49)
bm = bmesh.new()
cols = []
for k in range(17):
    y = -0.20 + 0.4 * k / 16
    z0 = loft_top(BODY_DENSE, 0.33, y) - 0.005
    cols.append((bm.verts.new((0.33, y, z0)), bm.verts.new((0.305, y * 0.94, z0 + 0.075 - 0.5 * y * y))))
for a, b in zip(cols, cols[1:]):
    bm.faces.new((a[0], b[0], b[1], a[1]))
scr = obj_from_bm("screen", bm, SCREEN, 60)
sol = scr.modifiers.new("solid", "SOLIDIFY")
sol.thickness = 0.003
bake(scr)

# Roll hoop: one bent tube over the driver's head, two stays back.
hoop = []
for k in range(25):
    t = k / 24
    a = math.pi * t
    y = 0.215 * math.cos(a)
    z = 0.62 + 0.40 * math.sin(a) ** 0.55
    hoop.append((-0.70 - 0.02 * math.sin(a), y, z))
tube("roll_hoop", hoop, 0.019, SATIN_BLACK, smooth=False)
for side in (1, -1):
    tube(f"hoop_stay_{side}", [(-0.715, side * 0.14, 0.98), (-1.12, side * 0.13, 0.52)], 0.014, SATIN_BLACK)
    # Rear frame: from the stays down to the gearbox, and the damper mounts'
    # cross tube back to its end plate.
    tube(f"rear_frame_{side}", [(-1.12, side * 0.13, 0.52), (-1.11, side * 0.11, 0.43), (-1.47, side * 0.075, 0.34)], 0.011, SATIN_BLACK)
tube("rear_cross", [(-1.11, 0.11, 0.43), (-1.11, -0.11, 0.43)], 0.011, SATIN_BLACK)
# Tow eye (red) under the gearbox's tail.
TOW = material("tow_red", (0.55, 0.02, 0.02), rough=0.35, coat=0.6)
bpy.ops.mesh.primitive_torus_add(major_radius=0.035, minor_radius=0.007, major_segments=36, minor_segments=10,
                                 location=(-1.585, 0.0, 0.165), rotation=(math.radians(90), 0, 0))
tow = bpy.context.active_object
tow.name = "tow_eye"
tow.data.materials.append(TOW)
tow.data.shade_smooth()

# Mirrors: pods on stalks off the cockpit sides.
for side in (1, -1):
    tube(f"mirror_stalk_{side}", [(0.16, side * 0.29, 0.585), (0.19, side * 0.40, 0.60), (0.20, side * 0.445, 0.615)], 0.008, PAINT, smooth=True)
    pod = ellipsoid(f"mirror_{side}", (0.205, side * 0.45, 0.62), (0.045, 0.065, 0.032), PAINT)
    glass = box(f"mirror_glass_{side}", (0.166, side * 0.45, 0.62), (0.003, 0.11, 0.05), MIRROR, rot=(0, 0, side * math.radians(4)))

# ----------------------------------------------------------- running gear

# Gearbox (cast) behind the engine, the bellhousing ahead of it.
loft("gearbox", [(-1.555, 0.075, 0.15, 0.29, 3.0), (-1.53, 0.092, 0.125, 0.325, 4.5), (-1.25, 0.098, 0.115, 0.335, 4.5), (-1.12, 0.125, 0.11, 0.345, 3.5), (-1.00, 0.16, 0.12, 0.36, 2.8)], CAST, around=64)
# Casting ribs and the end plate with its bolts.
for rx in (-1.46, -1.38, -1.30):
    loft(f"rib_{rx}", [(rx + 0.008, 0.102, 0.111, 0.339, 4.5), (rx - 0.008, 0.102, 0.111, 0.339, 4.5)], CAST, around=64)
box("end_plate", (-1.535, 0.0, 0.225), (0.016, 0.20, 0.22), CAST, bevel=0.006)
for by in (-0.08, 0.08):
    for bz in (0.13, 0.32):
        nut = cylinder_y("bolt", 0.007, 0.0, 0.012, CHROME, segs=6)
        nut.location = (-1.543, by, bz)
        nut.rotation_euler = (0, 0, math.radians(-90))
diff = cylinder_y("diff_housing", 0.075, -0.16, 0.16, CAST)
diff.location = (AXLE_X[1], 0.0, LOADED[1])

# Exhaust: down the right of the engine bay and out under the tail.
tube("exhaust", [(-0.75, -0.21, 0.30), (-0.95, -0.22, 0.25), (-1.25, -0.20, 0.22), (-1.52, -0.17, 0.26), (-1.66, -0.16, 0.29)], 0.026, EXHAUST, smooth=True)
cylinder_y("exhaust_tip_shape", 0.034, 0.0, 0.10, EXHAUST)
tip = bpy.data.objects["exhaust_tip_shape"]
tip.location = (-1.60, -0.16, 0.285)
tip.rotation_euler = (0, 0, math.radians(90))

# Rain light on a post above the gearbox.
tube("rain_post", [(-1.52, 0.0, 0.34), (-1.60, 0.0, 0.50)], 0.012, SATIN_BLACK)
box("rain_light", (-1.615, 0.0, 0.52), (0.035, 0.10, 0.06), LENS, bevel=0.008)

# Floor tray under the tub.
box("floor", (-0.30, 0.0, 0.028), (1.50, 0.56, 0.012), SATIN_BLACK)

# ------------------------------------------------------------------ wheels


def tire_profile(t):
    """(r, w) from the inboard bead over the tread to the outboard bead."""
    R, Ws = t["radius"], t["section"]
    rb = RIM_R + 0.008
    rmid = rb + 0.42 * (R - rb)
    a_up, b_up = Ws / 2, R - rmid
    pts = []
    # Lower inboard sidewall: bead out to the widest point.
    for k in range(7):
        q = k / 6 * math.pi / 2
        pts.append((rmid - (rmid - rb) * math.cos(q), -(RIM_HALF_W + 0.004 + (Ws / 2 - RIM_HALF_W - 0.004) * math.sin(q))))
    # Over the top: superellipse from widest point inboard to outboard.
    n = 4.5
    for k in range(1, 48):
        q = math.pi * k / 48
        c, s = math.cos(math.pi - q), math.sin(math.pi - q)
        w = a_up * math.copysign(abs(c) ** (2 / n), c)
        r = rmid + b_up * abs(s) ** (2 / n)
        pts.append((r, w))
    for k in range(6, -1, -1):
        q = k / 6 * math.pi / 2
        pts.append((rmid - (rmid - rb) * math.cos(q), RIM_HALF_W + 0.004 + (Ws / 2 - RIM_HALF_W - 0.004) * math.sin(q)))
    return pts


def wheel(axle, side):
    """Tire, rim, brake and upright, outboard toward local +y; returns the
    empty that places them."""
    t = TIRE[axle]
    tag = f"{'F' if axle == 0 else 'R'}{'L' if side > 0 else 'R'}"
    root = bpy.data.objects.new(f"wheel_{tag}", None)
    link(root)
    x, y, z = AXLE_X[axle], side * TRACK[axle] / 2, LOADED[axle]
    root.location = (x, y, z)
    steer = STEER if axle == 0 else 0.0
    root.rotation_euler = Euler((-CAMBER[axle], 0.0, steer + (0 if side > 0 else math.pi)), "XYZ")

    tire = lathe(f"tire_{tag}", tire_profile(t), RUBBER[axle], segs=160, uv_metres=t["radius"], angle=60)
    tread = tire.data.attributes.new("tread", "FLOAT", "POINT")
    for i, v in enumerate(tire.data.vertices):
        r = math.hypot(v.co.x, v.co.z)
        tread.data[i].value = min(max((r - (t["radius"] - 0.016)) / 0.010, 0.0), 1.0)
    parent(tire, root)

    # Rim barrel: an open shell, flanges to bead seats to the drop centre.
    hw = RIM_HALF_W
    barrel = [(RIM_R + 0.020, -hw - 0.006), (RIM_R + 0.012, -hw - 0.008), (RIM_R + 0.002, -hw + 0.002), (RIM_R, -hw + 0.022),
              (RIM_R - 0.012, -hw + 0.036), (RIM_R - 0.012, hw - 0.040), (RIM_R, hw - 0.026), (RIM_R, hw - 0.004),
              (RIM_R + 0.012, hw + 0.008), (RIM_R + 0.020, hw + 0.006)]
    b = lathe(f"rim_{tag}", barrel, ALLOY, segs=128, angle=50)
    s = b.modifiers.new("solid", "SOLIDIFY")
    s.thickness = 0.004
    s.offset = 1.0
    bake(b)
    parent(b, root)

    # Wheel face: a dished disc with six windows, hub boss and four nuts.
    face_front = [(0.0, 0.050), (0.030, 0.050), (0.034, 0.046), (0.070, 0.044), (0.090, 0.036), (0.150, 0.026), (RIM_R - 0.006, 0.020)]
    face_back = [(RIM_R - 0.006, 0.010), (0.150, 0.016), (0.090, 0.026), (0.070, 0.032), (0.0, 0.032)]
    face = lathe(f"face_{tag}", face_front + face_back, ALLOY, segs=96, closed=True, angle=40)
    for k in range(6):
        a = 2 * math.pi * (k + 0.5) / 6
        cut = cylinder_y("window", 0.031, -0.02, 0.08, ALLOY, segs=40)
        cut.location = (0.112 * math.sin(a), 0.0, 0.112 * math.cos(a))
        boolean(face, cut)
    smooth_by_angle(face.data, 40)
    parent(face, root)
    for k in range(4):
        a = 2 * math.pi * k / 4 + math.pi / 4
        nut = cylinder_y("nut", 0.011, 0.044, 0.064, CHROME, segs=6)
        nut.location = (0.054 * math.sin(a), 0.0, 0.054 * math.cos(a))
        parent(nut, root)
    valve = cylinder_y(f"valve_{tag}", 0.0035, 0.02, 0.046, CHROME, segs=12)
    valve.location = (0.0, 0.0, 0.142)
    parent(valve, root)
    cap = lathe(f"hubcap_{tag}", [(0.0, 0.075), (0.012, 0.073), (0.024, 0.064), (0.026, 0.048), (0.0, 0.048)], ANODISED, segs=48, closed=True, angle=30)
    parent(cap, root)

    # Brake disc, caliper on the trailing side, upright inboard.
    disc = cylinder_y(f"disc_{tag}", 0.115, -0.045, -0.031, IRON, segs=96)
    parent(disc, root)
    cal = box(f"caliper_{tag}", (-0.085 if side > 0 else 0.085, -0.038, 0.06), (0.05, 0.05, 0.11), CALIPER, bevel=0.01,
              rot=(0, math.radians(-35 if side > 0 else 35), 0))
    parent(cal, root)
    up = box(f"upright_{tag}", (0.0, -0.075, 0.0), (0.07, 0.04, 0.26), CAST, bevel=0.012)
    parent(up, root)
    return root


for axle in (0, 1):
    for side in (1, -1):
        wheel(axle, side)

# ------------------------------------------------------------- suspension


def corner(axle, side):
    """Wishbones from the chassis to the upright (world frame)."""
    x, y = AXLE_X[axle], side * TRACK[axle] / 2
    inb = side * 0.075  # ball joints this far inboard of the wheel centre
    if axle == 0:
        lo_bj = (x, y - inb, 0.13)
        up_bj = (x - 0.01, y - inb - side * 0.01, 0.37)
        tube(f"lower_wb_{side}", [(x + 0.20, side * 0.19, 0.10), lo_bj, (x - 0.16, side * 0.19, 0.10)], 0.0115, PLATED)
        tube(f"upper_wb_{side}", [(x + 0.16, side * 0.19, 0.33), up_bj, (x - 0.14, side * 0.19, 0.33)], 0.0115, PLATED)
        tube(f"track_rod_{side}", [(x - 0.10, y - inb - side * 0.005, 0.20), (x - 0.10, side * 0.17, 0.205)], 0.009, PLATED)
        # Pushrod to the rocker under the nose top.
        tube(f"pushrod_{side}", [(x + 0.005, y - inb - side * 0.02, 0.15), (x - 0.02, side * 0.20, 0.36)], 0.008, PLATED)
    else:
        lo_bj = (x, y - inb, 0.11)
        up_bj = (x, y - inb, 0.37)
        tube(f"lower_wb_{side}", [(x + 0.14, side * 0.20, 0.08), lo_bj, (x - 0.12, side * 0.20, 0.08)], 0.0125, PLATED)
        tube(f"upper_link_{side}", [up_bj, (x - 0.02, side * 0.18, 0.40)], 0.0115, PLATED)
        tube(f"radius_rod_{side}", [(x + 0.02, y - inb, 0.16), (x + 0.62, side * 0.36, 0.20)], 0.0115, PLATED)
        tube(f"radius_rod_top_{side}", [(x + 0.02, y - inb, 0.34), (x + 0.62, side * 0.33, 0.33)], 0.0115, PLATED)
        tube(f"driveshaft_{side}", [(x, side * 0.16, LOADED[1]), (x, y - side * 0.10, LOADED[1])], 0.017, ANODISED)
        # Coil-over from the upright up to the gearbox.
        top, bot = Vector((x - 0.13, side * 0.29, 0.50)), Vector((x - 0.06, side * 0.55, 0.115))
        tube(f"damper_{side}", [bot, top], 0.017, ANODISED)
        tube(f"damper_rod_{side}", [bot + (top - bot) * 0.45, top], 0.009, CHROME)
        tube(f"damper_mount_{side}", [top, (x - 0.13, side * 0.11, 0.43)], 0.011, SATIN_BLACK)
        axis = (top - bot).normalized()
        perp = axis.cross(Vector((0, 0, 1))).normalized()
        perp2 = axis.cross(perp)
        coil = []
        for k in range(7 * 24 + 1):
            a = 2 * math.pi * k / 24
            p = bot + (top - bot) * (0.12 + 0.70 * k / (7 * 24)) + (perp * math.cos(a) + perp2 * math.sin(a)) * 0.033
            coil.append(tuple(p))
        tube(f"spring_{side}", coil, 0.0055, SPRING, smooth=False, res=2)


for axle in (0, 1):
    for side in (1, -1):
        corner(axle, side)

HOSE = material("brake_hose", (0.012, 0.012, 0.013), rough=0.5)
for side in (1, -1):
    x, y = AXLE_X[0], side * TRACK[0] / 2
    tube(f"brake_hose_{side}", [(x - 0.07, y - side * 0.10, 0.34), (x - 0.10, y - side * 0.24, 0.39), (x - 0.13, side * 0.36, 0.36), (x - 0.15, side * 0.20, 0.32)],
         0.004, HOSE, smooth=True)

# ------------------------------------------------------------------ livery


def decal_mesh_from_text(text, size, bold=0.0):
    cu = bpy.data.curves.new("txt", "FONT")
    cu.body = text
    cu.size = size
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    cu.offset = bold
    cu.resolution_u = 6
    tmp = bpy.data.objects.new("txt", cu)
    link(tmp)
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(dg))
    bpy.data.objects.remove(tmp)
    return me


def disc_mesh(r, rings=8, segs=64):
    bm = bmesh.new()
    c = bm.verts.new((0, 0, 0))
    prev = None
    for i in range(1, rings + 1):
        rr = r * i / rings
        ring = [bm.verts.new((rr * math.cos(2 * math.pi * k / segs), rr * math.sin(2 * math.pi * k / segs), 0)) for k in range(segs)]
        for k in range(segs):
            k1 = (k + 1) % segs
            if prev is None:
                bm.faces.new((c, ring[k], ring[k1]))
            else:
                bm.faces.new((prev[k], ring[k], ring[k1], prev[k1]))
        prev = ring
    me = bpy.data.meshes.new("disc")
    bm.to_mesh(me)
    bm.free()
    return me


def decal(name, me, mat, matrix, target, lift, par=None):
    """Lay a flat decal mesh (in its xy plane) on `target`'s paint."""
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.subdivide_edges(bm, edges=bm.edges, cuts=3, use_grid_fill=True)
    bmesh.ops.transform(bm, matrix=matrix, verts=bm.verts)
    bm.to_mesh(me)
    bm.free()
    ob = link(bpy.data.objects.new(name, me))
    ob.parent = par
    me.materials.append(mat)
    sw = ob.modifiers.new("wrap", "SHRINKWRAP")
    sw.target = target
    sw.wrap_method = "NEAREST_SURFACEPOINT"
    sw.wrap_mode = "OUTSIDE_SURFACE"
    sw.offset = lift
    bake(ob)
    me = ob.data
    for p in me.polygons:
        p.use_smooth = True
    return ob


NUMBER = "7"
SPONSOR = "APEX SIM"
# Nose: roundel and number read from in front of the car.
nose_m = Matrix.Translation((1.00, 0.0, 0.6)) @ Matrix.Rotation(math.radians(90), 4, "Z")
decal("nose_roundel", disc_mesh(0.105), DECAL_WHITE, nose_m, body, 0.0008)
decal("nose_number", decal_mesh_from_text(NUMBER, 0.16, 0.004), DECAL_BLACK, nose_m, body, 0.0016)
for (pod, _), side in zip(sidepods, (1, -1)):
    rot = Euler((math.radians(90), 0, math.radians(180) if side > 0 else 0)).to_matrix().to_4x4()
    m = Matrix.Translation((-0.33, side * 0.7, 0.205)) @ rot
    decal(f"side_roundel_{side}", disc_mesh(0.098), DECAL_WHITE, m, pod, 0.0008)
    decal(f"side_number_{side}", decal_mesh_from_text(NUMBER, 0.15, 0.004), DECAL_BLACK, m, pod, 0.0016)
    m2 = Matrix.Translation((0.02, side * 0.6, 0.47)) @ rot
    decal(f"sponsor_{side}", decal_mesh_from_text(SPONSOR, 0.06, 0.0015), DECAL_WHITE, m2, body, 0.0008)

# Quarter-turn fasteners along the nose/tub seam.
FASTENER = material("fastener", (0.70, 0.70, 0.72), rough=0.3, metal=1.0)
seam = [d for d in BODY_DENSE if abs(d[0] - 0.47) < 0.02][0]
_, hw, bot, top, n = seam[:5]
for k in range(-4, 5):
    if k == 0:
        continue  # the stripe
    th = math.radians(90 + 21 * k)
    c, s_ = math.cos(th), math.sin(th)
    y = hw * math.copysign(abs(c) ** (2 / n), c)
    z = 0.5 * (top + bot) + 0.5 * (top - bot) * math.copysign(abs(s_) ** (2 / n), s_)
    nrm = Vector((0.0, (abs(y) / hw) ** (n - 1) / hw * math.copysign(1, y), (abs(z - 0.5 * (top + bot)) / (0.5 * (top - bot))) ** (n - 1) / (0.5 * (top - bot)))).normalized()
    rot = Vector((0, 0, 1)).rotation_difference(nrm).to_matrix().to_4x4()
    m3 = Matrix.Translation(Vector((0.455, y, z)) + nrm * 0.05) @ rot
    decal(f"fastener_{k}", disc_mesh(0.0085, rings=3, segs=24), FASTENER, m3, body, 0.0009)

# Tire sidewalls: maker's name and size, raised lettering round the
# outboard wall (invented maker).
LETTERING = material("tire_lettering", (0.42, 0.42, 0.40), rough=0.65)


def ring_text(text, radius, size, start_deg):
    """Text running clockwise round a circle in the xy plane, tops out."""
    cc = bpy.data.curves.new("ring", "CURVE")
    cc.dimensions = "2D"
    sp = cc.splines.new("POLY")
    n = 180
    sp.points.add(n - 1)
    for k in range(n):
        a = math.radians(start_deg) - 2 * math.pi * k / n
        sp.points[k].co = (radius * math.cos(a), radius * math.sin(a), 0.0, 1.0)
    sp.use_cyclic_u = True
    ring = link(bpy.data.objects.new("ring", cc))
    cu = bpy.data.curves.new("txt", "FONT")
    cu.body = text
    cu.size = size
    cu.offset = size * 0.06
    cu.space_character = 1.15
    cu.follow_curve = ring
    tmp = link(bpy.data.objects.new("txt", cu))
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(dg))
    bpy.data.objects.remove(tmp)
    bpy.data.objects.remove(ring)
    return me


# Text plane (xy, normal z) to the wheel's outboard wall (xz, normal +y).
SIDEWALL = Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
for axle in (0, 1):
    t = TIRE[axle]
    size = "6.0/21.0-13" if axle == 0 else "7.0/22.0-13"
    r = RIM_R + 0.008 + 0.62 * (t["radius"] - RIM_R - 0.008)
    for side in (1, -1):
        tag = f"{'F' if axle == 0 else 'R'}{'L' if side > 0 else 'R'}"
        root = bpy.data.objects[f"wheel_{tag}"]
        tire = bpy.data.objects[f"tire_{tag}"]
        for k, (txt, at, sz) in enumerate((("KESTREL", 120, 0.026), (size, 20, 0.014), ("KESTREL", -60, 0.026), ("RACING  ACB", -150, 0.016))):
            m = Matrix.Translation((0, t["section"] / 2 + 0.01, 0)) @ SIDEWALL
            decal(f"tire_text_{tag}_{k}", ring_text(txt, r, sz, at), LETTERING, m, tire, 0.0004, par=root)

# ------------------------------------------------------------- the scene

scene = bpy.context.scene
VIEWS = {
    "front34": dict(loc=(5.2, 3.85, 1.05), target=(0.35, 0.05, 0.33), lens=62),
    "rear34": dict(loc=(-4.6, 3.9, 1.35), target=(0.2, 0.0, 0.35), lens=62),
    "side": dict(loc=(0.25, 7.5, 0.55), target=(0.25, 0.0, 0.40), lens=50),
    "top": dict(loc=(3.2, 2.4, 3.6), target=(0.25, 0.0, 0.25), lens=55),
}
v = VIEWS[VIEW]
CAM_AZ = math.atan2(v["loc"][1], v["loc"][0])

world = bpy.data.worlds.new("world")
scene.world = world
try:
    world.use_nodes = True
except Exception:
    pass
wn = Nodes(world)
bg = world.node_tree.nodes["Background"]


def raw_dir():
    """data/raw of this checkout, or of the main checkout when this is a
    worktree (data/raw is not in git; it is shared)."""
    for root in (REPO, REPO.split(os.sep + ".claude" + os.sep)[0]):
        p = os.path.join(root, "data", "raw")
        if os.path.isdir(p):
            return p
    return os.path.join(REPO, "data", "raw")


if SCENE == "track":
    # Zwartkops Raceway's start/finish straight on an early morning, an HDRI
    # from Poly Haven (CC0, https://polyhaven.com/a/zwartkops_start_morning,
    # 8k .hdr, md5 aeb1fdf7904a98eba33a6315e8dce437; not in git: download it
    # to data/raw/hdri/). It lights the car and fills the background; the
    # car stands on a patch of scanned asphalt (data/raw/textures/
    # asphalt_track, the sim's own CC0 set, APE-93) that fades into the
    # HDRI's ground with distance.
    hdri = os.path.join(raw_dir(), "hdri", "zwartkops_start_morning_8k.hdr")
    if not os.path.exists(hdri):
        sys.exit(f"missing {hdri}: download zwartkops_start_morning_8k.hdr from Poly Haven, or run with --scene studio")
    env = wn.add("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(hdri)
    # The sun is at u 0.600, v 0.552 in the image (brightest texel):
    # azimuth -36.1 deg (Cycles' equirect: u = 0.5 - azimuth / 360 deg),
    # 9.3 deg up. Turn it to stand SUN_REL round from the camera (positive:
    # to the camera's right, seen from behind it).
    SUN_AZ, SUN_REL = -36.1, SUN_DEG
    turn = math.radians(SUN_AZ) - (CAM_AZ + math.radians(SUN_REL))
    tc = wn.add("ShaderNodeTexCoord")
    mp = wn.add("ShaderNodeMapping", _vector_type="POINT")
    mp.inputs["Rotation"].default_value = (0.0, 0.0, turn)
    wn.l.new(tc.outputs["Generated"], mp.inputs["Vector"])
    wn.l.new(mp.outputs["Vector"], env.inputs["Vector"])
    wn.l.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 1.0

    tex = os.path.join(raw_dir(), "textures", "asphalt_track")

    def image_node(g, name, non_color):
        n = g.add("ShaderNodeTexImage")
        n.image = bpy.data.images.load(os.path.join(tex, name))
        if non_color:
            n.image.colorspace_settings.name = "Non-Color"
        return n

    ASPHALT = material("asphalt", (0.1, 0.1, 0.1), rough=0.85)
    g = Nodes(ASPHALT)
    p = principled(ASPHALT)
    tcg = g.add("ShaderNodeTexCoord")
    sc = g.add("ShaderNodeMapping", _vector_type="POINT")
    sc.inputs["Scale"].default_value = (0.5, 0.5, 0.5)  # the scan covers 2 m
    g.l.new(tcg.outputs["Object"], sc.inputs["Vector"])
    diff = image_node(g, "asphalt_track_diff_1k.jpg", False)
    arm = image_node(g, "asphalt_track_arm_1k.jpg", True)
    nor = image_node(g, "asphalt_track_nor_gl_1k.png", True)
    for n in (diff, arm, nor):
        g.l.new(sc.outputs["Vector"], n.inputs["Vector"])
    arm_rgb = g.add("ShaderNodeSeparateColor")
    g.l.new(arm.outputs["Color"], arm_rgb.inputs["Color"])
    # Macro variation so the 2 m tile does not repeat.
    macro = g.add("ShaderNodeTexNoise", Scale=0.12, Detail=4.0)
    g.l.new(tcg.outputs["Object"], macro.inputs["Vector"])
    shade = g.add("ShaderNodeMapRange", **{"From Min": 0.3, "From Max": 0.7, "To Min": 1.35, "To Max": 1.95})
    g.l.new(macro.outputs["Fac"], shade.inputs["Value"])
    ao = g.add("ShaderNodeMix", _data_type="RGBA", _blend_type="MULTIPLY", Factor=1.0)
    g.l.new(diff.outputs["Color"], ao.inputs["A"])
    g.l.new(arm_rgb.outputs["Red"], ao.inputs["B"])
    lit = g.add("ShaderNodeMix", _data_type="RGBA", _blend_type="MULTIPLY", Factor=1.0)
    g.l.new(ao.outputs["Result"], lit.inputs["A"])
    g.l.new(shade.outputs["Result"], lit.inputs["B"])
    g.l.new(lit.outputs["Result"], p.inputs["Base Color"])
    g.l.new(arm_rgb.outputs["Green"], p.inputs["Roughness"])
    nm = g.add("ShaderNodeNormalMap", Strength=1.0)
    g.l.new(nor.outputs["Color"], nm.inputs["Color"])
    g.l.new(nm.outputs["Normal"], p.inputs["Normal"])
    # Fade into the HDRI's own ground from 7 to 20 m out.
    dist = g.add("ShaderNodeVectorMath", _operation="LENGTH")
    g.l.new(tcg.outputs["Object"], dist.inputs[0])
    fade = g.add("ShaderNodeMapRange", **{"From Min": 7.0, "From Max": 20.0, "To Min": 0.0, "To Max": 1.0})
    g.l.new(dist.outputs["Value"], fade.inputs["Value"])
    clear = g.add("ShaderNodeBsdfTransparent")
    mix = g.add("ShaderNodeMixShader")
    g.l.new(fade.outputs["Result"], mix.inputs["Fac"])
    g.l.new(p.outputs["BSDF"], mix.inputs[1])
    g.l.new(clear.outputs["BSDF"], mix.inputs[2])
    out = ASPHALT.node_tree.nodes["Material Output"]
    g.l.new(mix.outputs["Shader"], out.inputs["Surface"])
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=30.0)
    obj_from_bm("ground", bm, ASPHALT)
else:
    # Dark studio: a cyclorama sweeping up into a wall behind the car, a big
    # softbox overhead (its long reflection runs down the paint), two tall
    # strips either side and a warm kicker.
    bm = bmesh.new()
    prof = [(12.0, 0.0)] + [(-9.0 - 3.0 * math.sin(math.pi / 2 * k / 39), 3.0 - 3.0 * math.cos(math.pi / 2 * k / 39)) for k in range(40)] + [(-12.0, 9.0)]
    rows = [[bm.verts.new((x, y, z)) for x, z in prof] for y in (-14.0, 14.0)]
    for j in range(len(prof) - 1):
        bm.faces.new((rows[0][j], rows[0][j + 1], rows[1][j + 1], rows[1][j]))
    FLOOR = material("studio_floor", (0.035, 0.035, 0.037), rough=0.22)
    noise_bump(FLOOR, 3.0, 0.06, 0.01)
    g = Nodes(FLOOR)
    nz = g.add("ShaderNodeTexNoise", Scale=1.5, Detail=3.0)
    rr = g.add("ShaderNodeMapRange", **{"To Min": 0.14, "To Max": 0.32})
    g.l.new(nz.outputs["Fac"], rr.inputs["Value"])
    g.l.new(rr.outputs["Result"], principled(FLOOR).inputs["Roughness"])
    cyc = obj_from_bm("cyclorama", bm, FLOOR, 89)
    cyc.rotation_euler = (0, 0, CAM_AZ)  # the wall faces the camera

    def area(name, loc, rot, size, size_y, power, color=(1.0, 0.98, 0.95), spread=180.0):
        li = bpy.data.lights.new(name, "AREA")
        li.shape = "RECTANGLE"
        li.size, li.size_y = size, size_y
        li.energy = power
        li.color = color
        li.spread = math.radians(spread)
        ob = link(bpy.data.objects.new(name, li))
        ob.location = loc
        ob.rotation_euler = rot
        return ob

    area("softbox_top", (0.3, 0.0, 3.6), (0, 0, 0), 4.2, 1.6, 500.0, spread=120)
    area("strip_left", (0.6, 3.2, 1.4), (math.radians(90), 0, math.radians(180)), 4.0, 0.5, 160.0, spread=90)
    area("strip_right", (0.6, -3.2, 1.4), (math.radians(-90), 0, 0), 4.0, 0.5, 110.0, spread=90)
    area("kicker_rear", (-4.0, 1.5, 1.6), (0, math.radians(-70), math.radians(20)), 2.0, 2.0, 120.0, color=(1.0, 0.9, 0.8))
    bg.inputs["Color"].default_value = (0.012, 0.012, 0.013, 1.0)
    bg.inputs["Strength"].default_value = 1.0

# Camera: a 62 mm lens; on track opened up to f/4 so the background goes
# soft as in a photograph.
cam_data = bpy.data.cameras.new("camera")
cam_data.lens = v["lens"]
cam_data.dof.use_dof = True
cam_data.dof.aperture_fstop = 4.0 if SCENE == "track" else 8.0
cam_data.dof.aperture_blades = 7
cam = link(bpy.data.objects.new("camera", cam_data))
cam.location = v["loc"]
d = Vector(v["target"]) - Vector(v["loc"])
cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
# Focus on the near sidepod, so the whole car stays nearly sharp.
cam_data.dof.focus_distance = (Vector((0.2, 0.5, 0.35)) - Vector(v["loc"])).length
scene.camera = cam

# --------------------------------------------------------------- render

scene.render.engine = "CYCLES"
prefs = bpy.context.preferences.addons["cycles"].preferences
try:
    prefs.compute_device_type = "OPTIX"
    prefs.refresh_devices()
    for dev in prefs.devices:
        dev.use = dev.type == "OPTIX"
    scene.cycles.device = "GPU"
except Exception as e:  # CPU fallback
    print("GPU setup failed:", e)
scene.cycles.samples = 128 if QUICK else 1024
scene.cycles.use_adaptive_sampling = True
scene.cycles.adaptive_threshold = 0.01 if QUICK else 0.004
scene.cycles.use_denoising = True
try:
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
except Exception:
    pass
scene.cycles.max_bounces = 12
scene.cycles.glossy_bounces = 6
scene.cycles.transmission_bounces = 8
scene.cycles.transparent_max_bounces = 16
scene.render.resolution_x = 1600 if QUICK else 3200
scene.render.resolution_y = 900 if QUICK else 1800
scene.render.film_transparent = False
try:
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
except Exception as e:
    print("colour management:", e)
scene.view_settings.exposure = -0.9 if SCENE == "studio" else EXPOSURE
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_depth = "8"


def film(path):
    """A camera's character on the finished image: a trace of lateral
    chromatic aberration toward the corners, a soft vignette and fine
    monochrome grain."""
    import numpy as np
    img = bpy.data.images.load(path)
    w, h = img.size
    px = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    px = px.reshape(h, w, 4)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    cx, cy = (w - 1) / 2, (h - 1) / 2
    rad = np.hypot((xx - cx) / cx, (yy - cy) / cy * (h / w)) / math.hypot(1.0, h / w)

    def scaled(ch, k):
        # Channel `ch` with the image scaled by (1 + k) about its centre.
        sx = np.clip(cx + (xx - cx) / (1 + k), 0, w - 1.001)
        sy = np.clip(cy + (yy - cy) / (1 + k), 0, h - 1.001)
        x0, y0 = sx.astype(np.int32), sy.astype(np.int32)
        fx, fy = sx - x0, sy - y0
        c = px[:, :, ch]
        return (c[y0, x0] * (1 - fx) * (1 - fy) + c[y0, x0 + 1] * fx * (1 - fy)
                + c[y0 + 1, x0] * (1 - fx) * fy + c[y0 + 1, x0 + 1] * fx * fy)

    r, b = scaled(0, 0.0007), scaled(2, -0.0007)
    px[:, :, 0], px[:, :, 2] = r, b
    vig = 1.0 - 0.22 * rad ** 2.2
    px[:, :, :3] *= vig[:, :, None]
    rng = np.random.default_rng(7)
    grain = rng.normal(0.0, 1.0, (h, w)).astype(np.float32)
    # Soften the grain a touch: film grain is not single-pixel noise.
    grain = (grain + np.roll(grain, 1, 0) + np.roll(grain, 1, 1) + np.roll(np.roll(grain, 1, 0), 1, 1)) * 0.5
    lum = px[:, :, :3].mean(axis=2)
    amp = 0.007 * (0.35 + 0.65 * np.sqrt(np.clip(lum * (1 - lum) * 4, 0, 1)))
    px[:, :, :3] += (grain * amp)[:, :, None]
    np.clip(px, 0, 1, out=px)
    img.pixels.foreach_set(px.ravel())
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()


os.makedirs(OUT, exist_ok=True)
name = f"ff1600_{SCENE}_{VIEW}{'_quick' if QUICK else ''}{arg('--tag', '')}.png"
scene.render.filepath = os.path.join(OUT, name)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, f"ff1600_{SCENE}.blend"))
bpy.ops.render.render(write_still=True)
if SCENE == "track":
    film(scene.render.filepath)
print("WROTE", scene.render.filepath)
