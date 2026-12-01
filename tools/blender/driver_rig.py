import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BUNDLE = os.path.join(REPO, "data", "raw", "models", "human_base_meshes", "human-base-meshes-bundle-v1.4.1", "human_base_meshes_bundle.blend")
OUT = next((a for a in ARGS if a.endswith(".glb")), os.path.join(REPO, "data", "visual", "driver_arms.glb"))
DEBUG = next((a.split("=", 1)[1] for a in ARGS if a.startswith("--debug=")), None)

BODY = "GEO-body_male_realistic"
HAND = "Hand  - Realistic"
SCALE = 1.12

SHOULDER = Vector((0.195, 0.0, 1.345))
ELBOW = Vector((0.288, -0.010, 1.095))
WRIST = Vector((0.364, -0.054, 0.918))
FINGERTIPS = Vector((0.426, -0.141, 0.757))
SHOULDER_CUT_X = 0.125
ARM_REACH = 0.085
ABOVE_SHOULDER = 0.07
SLEEVE_PAST_WRIST = -0.035
SLEEVE_TUCK = 0.003
SUIT_LOOSE = 0.006
GLOVE_THICK = 0.0015

HAND_WRIST_Z = 0.345
HAND_FINGERS = (("index", 1.455, 0.168), ("middle", 1.421, 0.150), ("ring", 1.392, 0.158), ("pinky", 1.357, 0.188))
FINGER_LENGTH = {"index": 0.094, "middle": 0.101, "ring": 0.096, "pinky": 0.076}
PHALANGES = (0.49, 0.30, 0.21)
THUMB_BOX = ((1.462, 1.505), (0.200, 0.300))
THUMB_BASE = Vector((1.437, 0.012, 0.296))
THUMB_PHALANGES = (0.42, 0.32, 0.26)
CUFF_REACH = 0.075
CUFF_FLARE = 0.010
CUFF_BASE = 0.008
SLEEVE_TAPER = 0.09
GLOVE_SCALE = 0.92

SLEEVE_TRIANGLES = 1800
GLOVE_TRIANGLES = 5200
SUIT_COLOUR = (0.10, 0.10, 0.12, 1.0)
GLOVE_COLOUR = (0.13, 0.018, 0.016, 1.0)


def evaluated_copy(name, level):
    src = bpy.data.objects[name]
    for m in src.modifiers:
        if m.type == "MULTIRES":
            m.levels = min(level, m.total_levels)
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(src.evaluated_get(dg))
    me.transform(src.matrix_world)
    obj = bpy.data.objects.new(name + "_copy", me)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def keep(obj, wanted):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    gone = [f for f in bm.faces if not all(wanted(v.co) for v in f.verts)]
    bmesh.ops.delete(bm, geom=gone, context="FACES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bm.to_mesh(obj.data)
    bm.free()


def inflate(obj, by):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.normal_update()
    for v in bm.verts:
        v.co += v.normal * (by(v.co) if callable(by) else by)
    bm.to_mesh(obj.data)
    bm.free()


def reduce(obj, triangles):
    obj.data.calc_loop_triangles()
    n = len(obj.data.loop_triangles)
    if n > triangles:
        bpy.context.view_layer.objects.active = obj
        d = obj.modifiers.new("decimate", "DECIMATE")
        d.decimate_type = "COLLAPSE"
        d.ratio = triangles / n
        d.use_symmetry = False
        dg = bpy.context.evaluated_depsgraph_get()
        me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
        obj.modifiers.remove(d)
        old = obj.data
        obj.data = me
        bpy.data.meshes.remove(old)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()


def body_origin():
    return bpy.data.objects[BODY].matrix_world.translation.copy()


def sleeve(origin):
    obj = evaluated_copy(BODY, 1)
    obj.data.transform(Matrix.Translation(-origin))
    down = (WRIST - ELBOW).normalized()
    upper = (ELBOW - SHOULDER).normalized()

    def near_bones(p):
        def to_segment(a, b):
            d = b - a
            t = min(max((p - a).dot(d) / d.dot(d), 0.0), 1.0)
            return (p - (a + d * t)).length
        return min(to_segment(SHOULDER - upper * ABOVE_SHOULDER, ELBOW), to_segment(ELBOW, WRIST)) < ARM_REACH

    keep(obj, lambda p: p.x > SHOULDER_CUT_X and near_bones(p) and (p - WRIST).dot(down) < SLEEVE_PAST_WRIST)
    def loose(p):
        t = min(max(((WRIST - p).dot(down) + SLEEVE_PAST_WRIST) / SLEEVE_TAPER, 0.0), 1.0)
        return SUIT_LOOSE * t - SLEEVE_TUCK * (1.0 - t)

    inflate(obj, loose)
    reduce(obj, SLEEVE_TRIANGLES)
    obj.name = "sleeve"
    return obj


def hand_points(obj):
    return np.array([tuple(v.co) for v in obj.data.vertices])


def finger_chain(P, x, tip_z, length):
    near = P[(np.abs(P[:, 0] - x) < 0.011) & (P[:, 2] < tip_z + 0.05) & (P[:, 2] > tip_z - 0.002)]
    c = near.mean(axis=0)
    axis = np.linalg.svd(near - c)[2][0]
    if axis[2] > 0:
        axis = -axis
    tip = near[np.argmax((near - c) @ axis)]
    tip_on_axis = c + axis * ((tip - c) @ axis)
    base = tip_on_axis - axis * length
    joints = [Vector(base)]
    at = base
    for share in PHALANGES:
        at = at + axis * (length * share)
        joints.append(Vector(at))
    return joints


def thumb_chain(P):
    (x0, x1), (z0, z1) = THUMB_BOX
    near = P[(P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 2] > z0) & (P[:, 2] < z1)]
    c = near.mean(axis=0)
    axis = np.linalg.svd(near - c)[2][0]
    base = np.array(THUMB_BASE)
    if (c - base) @ axis < 0:
        axis = -axis
    tip = near[np.argmax((near - base) @ axis)]
    length = float((tip - base) @ axis)
    joints = [Vector(base)]
    at = base
    for share in THUMB_PHALANGES:
        at = at + axis * (length * share)
        joints.append(Vector(at))
    return joints


def glove(origin, side):
    obj = evaluated_copy(HAND, 9)
    P = hand_points(obj)
    chains = {name: finger_chain(P, x, z, FINGER_LENGTH[name]) for name, x, z in HAND_FINGERS}
    chains["thumb"] = thumb_chain(P)
    wrist_model = Vector((P[:, 0][np.abs(P[:, 2] - HAND_WRIST_Z) < 0.004].mean(), P[:, 1][np.abs(P[:, 2] - HAND_WRIST_Z) < 0.004].mean(), HAND_WRIST_Z))
    keep(obj, lambda p: p.z < HAND_WRIST_Z + CUFF_REACH)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    for v in bm.verts:
        t = min(max((v.co.z - HAND_WRIST_Z) / CUFF_REACH, 0.0), 1.0)
        if t > 0.0:
            r = Vector((v.co.x - wrist_model.x, v.co.y - wrist_model.y, 0.0))
            v.co += r.normalized() * (CUFF_BASE * min(t * 4.0, 1.0) + CUFF_FLARE * t) if r.length > 1e-6 else Vector()
    bm.to_mesh(obj.data)
    bm.free()
    inflate(obj, GLOVE_THICK)
    reduce(obj, GLOVE_TRIANGLES)

    knuckles = (chains["index"][0] + chains["pinky"][0]) * 0.5
    model_dir = (chains["middle"][-1] - wrist_model).normalized()
    model_palm = Vector((0.0, 1.0, 0.0))
    model_thumb = model_dir.cross(model_palm)
    if model_thumb.dot(chains["thumb"][-1] - knuckles) < 0:
        model_mirror = True
    else:
        model_mirror = False
    body_dir = (FINGERTIPS - WRIST).normalized()
    body_palm = Vector((-1.0, 0.0, 0.0))
    body_palm = (body_palm - body_dir * body_palm.dot(body_dir)).normalized()
    want_mirror = side < 0
    flip = Matrix.Scale(-1.0, 4, Vector((1.0, 0.0, 0.0))) if model_mirror != want_mirror else Matrix.Identity(4)

    def frame(d, n):
        s = d.cross(n)
        return Matrix((d, n, s)).transposed().to_4x4()

    model_len = (chains["middle"][-1] - wrist_model).length
    body_len = (FINGERTIPS - WRIST).length
    k = GLOVE_SCALE * body_len / model_len
    src = frame(model_dir, model_palm) if not (model_mirror != want_mirror) else frame(Vector((-model_dir.x, model_dir.y, model_dir.z)), Vector((-model_palm.x, model_palm.y, model_palm.z)))
    to_body = Matrix.Translation(WRIST) @ frame(body_dir, body_palm) @ Matrix.Scale(k, 4) @ src.inverted() @ Matrix.Translation(-(flip @ wrist_model)) @ flip
    obj.data.transform(to_body)
    if flip != Matrix.Identity(4):
        obj.data.flip_normals()
    chains = {name: [to_body @ p for p in joints] for name, joints in chains.items()}
    obj.name = "glove"
    return obj, chains


def mirrored(p, side):
    return Vector((p.x * side, p.y, p.z))


def build_armature(chains, side):
    suffix = ".L" if side > 0 else ".R"
    arm = bpy.data.armatures.new("rig" + suffix)
    rig = bpy.data.objects.new("rig" + suffix, arm)
    bpy.context.scene.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm.edit_bones

    def bone(name, head, tail, parent=None, roll_to=None):
        b = eb.new(name + suffix)
        b.head, b.tail = head, tail
        if roll_to is not None:
            b.align_roll(roll_to)
        if parent is not None:
            b.parent = parent
            b.use_connect = (parent.tail - head).length < 1e-6
        return b

    m = lambda p: mirrored(p, side)
    palm = Vector((-side, 0.0, 0.0))
    upper = bone("upper_arm", m(SHOULDER), m(ELBOW), roll_to=Vector((0.0, -1.0, 0.0)))
    fore = bone("forearm", m(ELBOW), m(WRIST), upper, roll_to=Vector((0.0, -1.0, 0.0)))
    hand = bone("hand", m(WRIST), (chains["index"][0] + chains["pinky"][0]) * 0.5, fore, roll_to=palm)
    for name, joints in chains.items():
        parent = hand
        for k in range(3):
            parent = bone(f"{name}_{k + 1}", joints[k], joints[k + 1], parent, roll_to=palm)
    bpy.ops.object.mode_set(mode="OBJECT")
    return rig


def material(name, colour, rough):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes.get("Principled BSDF")
    p.inputs["Base Color"].default_value = colour
    p.inputs["Roughness"].default_value = rough
    return m


def bind(obj, rig, mat):
    obj.data.materials.append(mat)
    for p in obj.data.polygons:
        p.use_smooth = True
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    rig.select_set(True)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.parent_set(type="ARMATURE_AUTO")
    empty = [v.index for v in obj.data.vertices if not v.groups]
    print(f"{obj.name}: {len(obj.data.vertices)} vertices, {len(empty)} without weight")


def side_parts(origin, side, suit, leather):
    s = sleeve(origin)
    g, chains = glove(origin, 1.0)
    if side < 0:
        mirror = Matrix.Scale(-1.0, 4, Vector((1.0, 0.0, 0.0)))
        for obj in (s, g):
            obj.data.transform(mirror)
            obj.data.flip_normals()
        chains = {name: [mirror @ p for p in joints] for name, joints in chains.items()}
    suffix = ".L" if side > 0 else ".R"
    s.name, g.name = "sleeve" + suffix, "glove" + suffix
    rig = build_armature(chains, side)
    bind(s, rig, suit)
    bind(g, rig, leather)
    return rig, s, g


def main():
    bpy.ops.wm.open_mainfile(filepath=BUNDLE)
    origin = body_origin()
    keep_names = {BODY, HAND}
    for o in list(bpy.data.objects):
        if o.name not in keep_names:
            bpy.data.objects.remove(o)
    suit = material("suit", SUIT_COLOUR, 0.8)
    leather = material("glove", GLOVE_COLOUR, 0.45)
    parts = [side_parts(origin, side, suit, leather) for side in (1.0, -1.0)]
    for name in keep_names:
        bpy.data.objects.remove(bpy.data.objects[name])
    rigs = [p[0] for p in parts]
    bpy.ops.object.select_all(action="DESELECT")
    for r in rigs:
        r.select_set(True)
    bpy.context.view_layer.objects.active = rigs[0]
    bpy.ops.object.join()
    rig = rigs[0]
    rig.name = "driver_rig"
    rig.data.name = "driver_rig"
    for obj in [o for o in bpy.data.objects if o.type == "MESH"]:
        for m in obj.modifiers:
            if m.type == "ARMATURE":
                m.object = rig
        obj.parent = rig
    rig.scale = (SCALE, SCALE, SCALE)
    bpy.ops.object.select_all(action="DESELECT")
    rig.select_set(True)
    for o in bpy.data.objects:
        if o.type == "MESH":
            o.select_set(True)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    wanted = {rig.name} | {o.name for o in bpy.data.objects if o.type == "MESH" and o.parent == rig}
    for o in list(bpy.data.objects):
        if o.name not in wanted:
            bpy.data.objects.remove(o)
    if DEBUG:
        bpy.ops.wm.save_as_mainfile(filepath=DEBUG)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    want = dict(
        filepath=OUT, export_format="GLB", use_selection=False, export_yup=True, export_apply=False, export_skins=True,
        export_influence_nb=4, export_all_influences=False, export_def_bones=True, export_animations=False,
        export_materials="EXPORT", export_normals=True, export_texcoords=True, export_cameras=False, export_lights=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    bpy.ops.export_scene.gltf(**{k: v for k, v in want.items() if k in known})
    print(f"EXPORTED {OUT}: {os.path.getsize(OUT) / 1e6:.2f} MB, {len(rig.data.bones)} bones")


main()
