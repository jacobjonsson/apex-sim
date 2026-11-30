import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import game_model
import kit

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = ARGS[0] if ARGS and not ARGS[0].startswith("--") else os.path.join(REPO, "data", "visual", "gloves.glb")
QUICK = "--quick" in ARGS

GRIP_TUBE = 0.0125
JOINT_CIRCLE = 0.033
CONTACT = 0.0002
PHALANGES = (0.044, 0.027, 0.021)
FINGERS = (
    (0.0265, 0.95, 0.0088, -18.0),
    (0.0085, 1.00, 0.0092, -14.0),
    (-0.0090, 0.95, 0.0088, -13.0),
    (-0.0250, 0.80, 0.0078, -9.0),
)
THUMB_BASE = ((0.002, -0.022, -0.050), 0.0135)
THUMB_KNUCKLE = (0.013, -65.0, 0.028, 0.0108)
THUMB_PHALANGES = ((0.021, 0.016, 0.0100), (0.028, 0.013, 0.0092), (0.034, 0.012, 0.0084))
WRIST = (((0.0, -0.006, -0.084), 0.023),)
HAND_ROOT = ((0.0, -0.02, -0.07), 0.020)
PALM_R = 0.0125
KNUCKLE = 1.0
KNUCKLE_PAD = 0.006
CUFF_CHAIN = (((0.0, 0.0, -0.098), 0.031), ((0.0, 0.0, -0.125), 0.034), ((0.0, 0.0, -0.165), 0.037))
HAND = 0.085
PALM_Y = -0.029
PALM_ON_GRIP = (-0.018, -0.023)
STRAP_Z = (-0.128, -0.108)
SUEDE_REACH = 0.024
STRAP_R = (0.0322, 0.0342)
FOREARM = 0.33
SLEEVE_RINGS = 14
SLEEVE = ((0.0, 0.040), (0.06, 0.042), (0.14, 0.036), (0.205, 0.030))
VOXEL = 0.0011
TRIANGLES = 4000
ATLAS = 1024


def around(x, b):
    return Vector((x, -JOINT_CIRCLE * math.cos(b), JOINT_CIRCLE * math.sin(b)))


def wrapped(d, start, bones, turn):
    u, v = d * math.cos(start), d * math.sin(start)
    joints = []
    for x, length, r in bones:
        on = math.atan2(v, u) + turn * math.acos(min((GRIP_TUBE + r + CONTACT) / math.hypot(u, v), 1.0))
        u, v = u - turn * math.sin(on) * length, v + turn * math.cos(on) * length
        joints.append((Vector((x, -u, v)), r))
    return joints


def skeleton():
    verts, edges, radii = [], [], []

    def add(p, r, link=None):
        verts.append(Vector(p))
        radii.append(r)
        k = len(verts) - 1
        if link is not None:
            edges.append((link, k))
        return k

    wrist = None
    for p, r in WRIST:
        wrist = add(p, r, wrist)
    hand_root = add(*HAND_ROOT, 0)
    for x, scale, r, start in FINGERS:
        b = math.radians(start)
        base = add((0.82 * x, PALM_Y, -0.05), PALM_R, hand_root)
        base = add((0.92 * x, *PALM_ON_GRIP), PALM_R, base)
        knuckle = add(around(x, b), KNUCKLE * r, base)
        add(around(x, b) + Vector((0.0, -0.006, -0.002)), KNUCKLE_PAD, knuckle)
        joint = knuckle
        bones = [(x, length * scale, r * (0.96 - 0.1 * k)) for k, length in enumerate(PHALANGES)]
        for at, radius in wrapped(JOINT_CIRCLE, b, bones, 1.0):
            joint = add(at, radius, joint)
    joint = add(*THUMB_BASE, hand_root)
    x, b, d, r = THUMB_KNUCKLE
    b = math.radians(b)
    joint = add((x, -d * math.cos(b), d * math.sin(b)), r, joint)
    for at, radius in wrapped(d, b, THUMB_PHALANGES, -1.0):
        joint = add(at, radius, joint)
    return verts, edges, radii


def skinned():
    return skin_object("glove_skin", *skeleton(), remesh=True)


def cuff():
    verts = [Vector(p) for p, _ in CUFF_CHAIN]
    edges = [(k, k + 1) for k in range(len(verts) - 1)]
    return skin_object("cuff", verts, edges, [r for _, r in CUFF_CHAIN], remesh=False)


def skin_object(name, verts, edges, radii, remesh):
    me = bpy.data.meshes.new(name + "_bones")
    me.from_pydata([tuple(v) for v in verts], edges, [])
    ob = kit.link(bpy.data.objects.new(name, me))
    ob.modifiers.new("skin", "SKIN")
    for sv, r in zip(me.skin_vertices[0].data, radii):
        sv.radius = (r, r)
    me.skin_vertices[0].data[0].use_root = True
    sub = ob.modifiers.new("subsurf", "SUBSURF")
    sub.levels = 2
    kit.bake(ob)
    if not remesh:
        for p in ob.data.polygons:
            p.use_smooth = True
        return ob
    rm = ob.modifiers.new("remesh", "REMESH")
    rm.mode = "VOXEL"
    rm.voxel_size = VOXEL
    rm.adaptivity = 0.0
    kit.bake(ob)
    sm = ob.modifiers.new("smooth", "LAPLACIANSMOOTH")
    sm.lambda_factor = 0.6
    sm.iterations = 6
    kit.bake(ob)
    return ob


def strap():
    bm = bmesh.new()
    z0, z1 = STRAP_Z
    segs = 64
    r_in, r_out = STRAP_R
    rings = []
    for z, r in ((z0, r_in), (z0, r_out), (z1, r_out), (z1, r_in)):
        rings.append([bm.verts.new((r * math.cos(2 * math.pi * i / segs), r * math.sin(2 * math.pi * i / segs), z)) for i in range(segs)])
    for a, b in zip(rings, rings[1:] + rings[:1]):
        for i in range(segs):
            j = (i + 1) % segs
            bm.faces.new((a[i], a[j], b[j], b[i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new("strap")
    bm.to_mesh(me)
    bm.free()
    ob = kit.link(bpy.data.objects.new("strap", me))
    for p in me.polygons:
        p.use_smooth = True
    return ob


LEATHER = (0.13, 0.018, 0.016)
SUEDE = (0.028, 0.028, 0.032)
CUFF = (0.018, 0.018, 0.02)
CUFF_FROM = -0.092
BLEND = 0.003


def glove_material():
    m = kit.material("glove", LEATHER, rough=0.42)
    nt = m.node_tree
    g = kit.Nodes(m)
    p = kit.principled(m)
    geo = g.add("ShaderNodeNewGeometry")
    tc = g.add("ShaderNodeTexCoord")
    xyz = g.add("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], xyz.inputs["Vector"])
    radial = g.add("ShaderNodeCombineXYZ")
    nt.links.new(xyz.outputs["Y"], radial.inputs["Y"])
    nt.links.new(xyz.outputs["Z"], radial.inputs["Z"])
    dist = g.add("ShaderNodeVectorMath", _operation="LENGTH")
    nt.links.new(radial.outputs["Vector"], dist.inputs[0])
    near = g.add("ShaderNodeMapRange", _interpolation_type="SMOOTHSTEP")
    near.inputs["From Min"].default_value = SUEDE_REACH + BLEND
    near.inputs["From Max"].default_value = SUEDE_REACH - BLEND
    nt.links.new(dist.outputs["Value"], near.inputs["Value"])
    unit = g.add("ShaderNodeVectorMath", _operation="NORMALIZE")
    nt.links.new(radial.outputs["Vector"], unit.inputs[0])
    facing = g.add("ShaderNodeVectorMath", _operation="DOT_PRODUCT")
    nt.links.new(geo.outputs["Normal"], facing.inputs[0])
    nt.links.new(unit.outputs["Vector"], facing.inputs[1])
    inward = g.add("ShaderNodeMapRange", _interpolation_type="SMOOTHSTEP")
    inward.inputs["From Min"].default_value = 0.15
    inward.inputs["From Max"].default_value = -0.25
    nt.links.new(facing.outputs["Value"], inward.inputs["Value"])
    suede = g.add("ShaderNodeMath", _operation="MULTIPLY")
    nt.links.new(near.outputs["Result"], suede.inputs[0])
    nt.links.new(inward.outputs["Result"], suede.inputs[1])
    cuff = g.add("ShaderNodeMapRange", _interpolation_type="SMOOTHSTEP")
    cuff.inputs["From Min"].default_value = CUFF_FROM + BLEND
    cuff.inputs["From Max"].default_value = CUFF_FROM - BLEND
    nt.links.new(xyz.outputs["Z"], cuff.inputs["Value"])

    def mix(a, b, factor, colour):
        node = g.add("ShaderNodeMix", _data_type="RGBA" if colour else "FLOAT")
        sockets = (6, 7, 0) if colour else (2, 3, 0)
        for value, k in ((a, sockets[0]), (b, sockets[1])):
            if isinstance(value, tuple):
                node.inputs[k].default_value = (*value, 1.0)
            elif isinstance(value, float):
                node.inputs[k].default_value = value
            else:
                nt.links.new(value, node.inputs[k])
        nt.links.new(factor, node.inputs[sockets[2]])
        return node.outputs[2 if colour else 0]

    colour = mix(mix(LEATHER, SUEDE, suede.outputs["Value"], True), CUFF, cuff.outputs["Result"], True)
    nt.links.new(colour, p.inputs["Base Color"])
    rough = mix(mix(0.42, 0.92, suede.outputs["Value"], False), 0.75, cuff.outputs["Result"], False)
    nt.links.new(rough, p.inputs["Roughness"])
    kit.noise_bump(m, 900.0, 0.25, distance=0.0004)
    return m


def sleeve():
    keys = SLEEVE

    def radius(z):
        for (z0, r0), (z1, r1) in zip(keys, keys[1:]):
            if z <= z1:
                t = max(0.0, min(1.0, (z - z0) / (z1 - z0)))
                return r0 + (r1 - r0) * t * t * (3.0 - 2.0 * t)
        return keys[-1][1]

    profile = []
    cap = 8
    r0 = keys[0][1]
    for k in range(cap + 1):
        a = -0.5 * math.pi + 0.5 * math.pi * k / cap
        profile.append((r0 * math.cos(a), r0 * math.sin(a)))
    z_end = keys[-1][0]
    for k in range(1, SLEEVE_RINGS):
        z = z_end * k / SLEEVE_RINGS
        profile.append((radius(z), z))
    profile.append((keys[-1][1], z_end))
    profile.append((0.0, z_end))
    segs = 24
    bm = bmesh.new()
    rings = []
    for r, z in profile:
        if r < 1e-6:
            rings.append([bm.verts.new((0.0, 0.0, z - FOREARM))])
        else:
            rings.append([bm.verts.new((r * math.cos(2 * math.pi * i / segs), r * math.sin(2 * math.pi * i / segs), z - FOREARM)) for i in range(segs)])
    for a, b in zip(rings, rings[1:]):
        for i in range(segs):
            j = (i + 1) % segs
            if len(a) == 1:
                bm.faces.new((a[0], b[j], b[i]))
            elif len(b) == 1:
                bm.faces.new((a[i], a[j], b[0]))
            else:
                bm.faces.new((a[i], a[j], b[j], b[i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new("sleeve")
    bm.to_mesh(me)
    bm.free()
    ob = kit.link(bpy.data.objects.new("sleeve_raw", me))
    for p in me.polygons:
        p.use_smooth = True
    m = kit.material("suit", (0.10, 0.10, 0.12), rough=0.8)
    kit.noise_bump(m, 700.0, 0.18, distance=0.0004)
    me.materials.append(m)
    return ob


def strap_material():
    return kit.material("strap", (0.30, 0.025, 0.02), rough=0.5)


def assign(ob, mats):
    for m in mats:
        ob.data.materials.append(m)
    for p in ob.data.polygons:
        p.use_smooth = True


def reduce(ob):
    ob.data.calc_loop_triangles()
    n = len(ob.data.loop_triangles)
    if n > TRIANGLES:
        d = ob.modifiers.new("decimate", "DECIMATE")
        d.decimate_type = "COLLAPSE"
        d.ratio = TRIANGLES / n
        kit.bake(ob)
    for p in ob.data.polygons:
        p.use_smooth = True


def clearance(ob):
    near = [v.co for v in ob.data.vertices if abs(v.co.x) < 0.045]
    worst = min(math.hypot(c.y, c.z) for c in near)
    print(f"closest to the grip's axis: {worst * 1e3:.2f} mm (grip {GRIP_TUBE * 1e3:.1f} mm)")
    for k in range(-9, 12):
        b = math.radians(15.0 * k)
        arc = [math.hypot(c.y, c.z) for c in near if abs(math.remainder(math.atan2(c.z, -c.y) - b, math.tau)) < math.radians(7.5)]
        if arc:
            print(f"  {15 * k:4d} deg round the grip: {min(arc) * 1e3:.2f} mm")
    return worst


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    kit.cycles_on_gpu(scene)
    glove = skinned()
    assign(glove, [glove_material()])
    reduce(glove)
    band = strap()
    band.data.materials.append(strap_material())
    if clearance(glove) < GRIP_TUBE:
        raise SystemExit("the glove's fingers go into the grip")
    wear = [cuff(), band, sleeve()]
    textile = kit.material("cuff", CUFF, rough=0.75)
    kit.noise_bump(textile, 400.0, 0.3, distance=0.0004)
    wear[0].data.materials.append(textile)
    objs = [glove, *wear]
    game_model._unwrap(objs)
    images = game_model._bake_atlas("gloves", objs, ATLAS // 2 if QUICK else ATLAS, [], QUICK)
    game_model._rematerial(objs, "gloves", images, set(), {})
    hand = game_model._join("hand", [glove])
    sleeve_part = game_model._join("sleeve", wear)
    sleeve_part.data.transform(Matrix.Translation((0.0, 0.0, HAND)))
    for o in list(scene.objects):
        if o not in (hand, sleeve_part):
            bpy.data.objects.remove(o)
    for out in (hand, sleeve_part):
        out.data.calc_loop_triangles()
        print(f"{out.name}: {len(out.data.loop_triangles)} triangles")
    game_model._select([hand, sleeve_part])
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    want = dict(
        filepath=OUT, export_format="GLB", use_selection=True, export_yup=True, export_apply=False,
        export_image_format="JPEG", export_jpeg_quality=90, export_materials="EXPORT",
        export_cameras=False, export_lights=False, export_animations=False, export_skins=False,
        export_morph=False, export_normals=True, export_texcoords=True, export_tangents=False,
        export_vertex_color="NONE", export_extras=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    bpy.ops.export_scene.gltf(**{k: v for k, v in want.items() if k in known})
    print(f"EXPORTED {OUT}: {os.path.getsize(OUT) / 1e6:.2f} MB")


main()
