"""Building blocks for the scripted car renders (tools/blender/*_render.py):
meshes (lofts through superellipse sections, lathes, tubes, booleans),
materials and weathering, decals, and the stage (track HDRI or studio,
camera, Cycles, film). Imported by the car scripts; run nothing here.

Axes as the sim (docs/CONVENTIONS.md): x forward, y left, z up, metres.
"""

import bmesh
import bpy
import math
import os
import sys
from mathutils import Euler, Matrix, Vector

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
    # Kept for the export (export_glb), which smooths again after reducing.
    mesh["smooth_angle"] = angle_deg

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
    """Point k of `count` round a superellipse; the lower half can take its
    own exponent (n_bottom): squarer for a flat floor with tight corners,
    rounder for a sidepod's undercut."""
    th = 2 * math.pi * k / count
    c, s = math.cos(th), math.sin(th)
    if s < 0 and n_bottom:
        n = n_bottom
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
    # The export's coarser levels of detail leave decals out, and it lays
    # them again on their target once that is reduced (export_glb).
    ob["decal"] = True
    ob["decal_target"] = target.name
    ob["decal_lift"] = lift
    return ob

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

# Text plane (xy, normal z) to a wheel's outboard wall (xz, normal +y).
SIDEWALL = Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


# ------------------------------------------------------------------- staging


def raw_dir(repo):
    """data/raw of this checkout, or of the main checkout when this is a
    worktree (data/raw is not in git; it is shared)."""
    for root in (repo, repo.split(os.sep + ".claude" + os.sep)[0]):
        p = os.path.join(root, "data", "raw")
        if os.path.isdir(p):
            return p
    return os.path.join(repo, "data", "raw")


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


def track_scene(repo, cam_az, sun_deg, bg, wn):
    """Zwartkops Raceway's start/finish straight on an early morning, an
    HDRI from Poly Haven (CC0, https://polyhaven.com/a/zwartkops_start_morning,
    8k .hdr, md5 aeb1fdf7904a98eba33a6315e8dce437; not in git: download it to
    data/raw/hdri/). It lights the car and fills the background; the car
    stands on a patch of scanned asphalt (data/raw/textures/asphalt_track,
    the sim's own CC0 set, APE-93) that fades into the HDRI's ground with
    distance."""
    hdri = os.path.join(raw_dir(repo), "hdri", "zwartkops_start_morning_8k.hdr")
    if not os.path.exists(hdri):
        sys.exit(f"missing {hdri}: download zwartkops_start_morning_8k.hdr from Poly Haven, or run with --scene studio")
    env = wn.add("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(hdri)
    # The sun is at u 0.600, v 0.552 in the image (brightest texel):
    # azimuth -36.1 deg (Cycles' equirect: u = 0.5 - azimuth / 360 deg),
    # 9.3 deg up. Turn it to stand `sun_deg` round from the camera (positive:
    # to the camera's right, seen from behind it).
    sun_az = -36.1
    turn = math.radians(sun_az) - (cam_az + math.radians(sun_deg))
    tc = wn.add("ShaderNodeTexCoord")
    mp = wn.add("ShaderNodeMapping", _vector_type="POINT")
    mp.inputs["Rotation"].default_value = (0.0, 0.0, turn)
    wn.l.new(tc.outputs["Generated"], mp.inputs["Vector"])
    wn.l.new(mp.outputs["Vector"], env.inputs["Vector"])
    wn.l.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 1.0

    tex = os.path.join(raw_dir(repo), "textures", "asphalt_track")

    def image_node(g, name, non_color):
        n = g.add("ShaderNodeTexImage")
        n.image = bpy.data.images.load(os.path.join(tex, name))
        if non_color:
            n.image.colorspace_settings.name = "Non-Color"
        return n

    asphalt = material("asphalt", (0.1, 0.1, 0.1), rough=0.85)
    g = Nodes(asphalt)
    p = principled(asphalt)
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
    out = asphalt.node_tree.nodes["Material Output"]
    g.l.new(mix.outputs["Shader"], out.inputs["Surface"])
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=30.0)
    obj_from_bm("ground", bm, asphalt)


def studio_scene(cam_az, bg):
    """Dark studio: a cyclorama sweeping up into a wall behind the car, a
    big softbox overhead (its long reflection runs down the paint), two
    tall strips either side and a warm kicker."""
    bm = bmesh.new()
    prof = [(12.0, 0.0)] + [(-9.0 - 3.0 * math.sin(math.pi / 2 * k / 39), 3.0 - 3.0 * math.cos(math.pi / 2 * k / 39)) for k in range(40)] + [(-12.0, 9.0)]
    rows = [[bm.verts.new((x, y, z)) for x, z in prof] for y in (-14.0, 14.0)]
    for j in range(len(prof) - 1):
        bm.faces.new((rows[0][j], rows[0][j + 1], rows[1][j + 1], rows[1][j]))
    floor = material("studio_floor", (0.035, 0.035, 0.037), rough=0.22)
    noise_bump(floor, 3.0, 0.06, 0.01)
    g = Nodes(floor)
    nz = g.add("ShaderNodeTexNoise", Scale=1.5, Detail=3.0)
    rr = g.add("ShaderNodeMapRange", **{"To Min": 0.14, "To Max": 0.32})
    g.l.new(nz.outputs["Fac"], rr.inputs["Value"])
    g.l.new(rr.outputs["Result"], principled(floor).inputs["Roughness"])
    cyc = obj_from_bm("cyclorama", bm, floor, 89)
    cyc.rotation_euler = (0, 0, cam_az)  # the wall faces the camera
    area("softbox_top", (0.3, 0.0, 3.6), (0, 0, 0), 4.2, 1.6, 500.0, spread=120)
    area("strip_left", (0.6, 3.2, 1.4), (math.radians(90), 0, math.radians(180)), 4.0, 0.5, 160.0, spread=90)
    area("strip_right", (0.6, -3.2, 1.4), (math.radians(-90), 0, 0), 4.0, 0.5, 110.0, spread=90)
    area("kicker_rear", (-4.0, 1.5, 1.6), (0, math.radians(-70), math.radians(20)), 2.0, 2.0, 120.0, color=(1.0, 0.9, 0.8))
    bg.inputs["Color"].default_value = (0.012, 0.012, 0.013, 1.0)
    bg.inputs["Strength"].default_value = 1.0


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


def cycles_on_gpu(scene):
    """Cycles on the GPU (OptiX), or the CPU if there is none."""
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


def stage(car, views, view, scene_kind, *, repo, out_dir, quick=False, exposure=0.0, sun_deg=75.0,
          tag="", focus=(0.2, 0.5, 0.35), fstop=4.0):
    """Light, frame and render the car built so far: the track (HDRI) or
    studio scene, a camera from `views[view]` (loc, target, lens) focused on
    `focus`, Cycles on the GPU. Saves out_dir/<car>_<scene>.blend and renders
    out_dir/<car>_<scene>_<view>[_quick]<tag>.png; returns its path."""
    scene = bpy.context.scene
    v = views[view]
    cam_az = math.atan2(v["loc"][1], v["loc"][0])
    world = bpy.data.worlds.new("world")
    scene.world = world
    try:
        world.use_nodes = True
    except Exception:
        pass
    wn = Nodes(world)
    bg = world.node_tree.nodes["Background"]
    if scene_kind == "track":
        track_scene(repo, cam_az, sun_deg, bg, wn)
    else:
        studio_scene(cam_az, bg)

    # Camera: on track opened up so the background goes soft as in a
    # photograph.
    cam_data = bpy.data.cameras.new("camera")
    cam_data.lens = v["lens"]
    cam_data.dof.use_dof = True
    cam_data.dof.aperture_fstop = fstop if scene_kind == "track" else 8.0
    cam_data.dof.aperture_blades = 7
    cam = link(bpy.data.objects.new("camera", cam_data))
    cam.location = v["loc"]
    d = Vector(v["target"]) - Vector(v["loc"])
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    cam_data.dof.focus_distance = (Vector(focus) - Vector(v["loc"])).length
    scene.camera = cam

    cycles_on_gpu(scene)
    scene.cycles.samples = 128 if quick else 1024
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.01 if quick else 0.004
    scene.cycles.use_denoising = True
    try:
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
    except Exception:
        pass
    scene.cycles.max_bounces = 12
    scene.cycles.glossy_bounces = 6
    scene.cycles.transmission_bounces = 8
    scene.cycles.transparent_max_bounces = 16
    scene.render.resolution_x = 1600 if quick else 3200
    scene.render.resolution_y = 900 if quick else 1800
    scene.render.film_transparent = False
    try:
        scene.view_settings.view_transform = "AgX"
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception as e:
        print("colour management:", e)
    scene.view_settings.exposure = -0.9 if scene_kind == "studio" else exposure
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"

    os.makedirs(out_dir, exist_ok=True)
    name = f"{car}_{scene_kind}_{view}{'_quick' if quick else ''}{tag}.png"
    scene.render.filepath = os.path.join(out_dir, name)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, f"{car}_{scene_kind}.blend"))
    bpy.ops.render.render(write_still=True)
    if scene_kind == "track":
        film(scene.render.filepath)
    print("WROTE", scene.render.filepath)
    return scene.render.filepath
