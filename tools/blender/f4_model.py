import bmesh
import bpy
import math
import os
import sys
import tomllib
import numpy as np
from mathutils import Matrix, Vector

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DATA = os.path.join(REPO, "data")
OUT = ARGS[0] if ARGS else os.path.join(DATA, "raw", "models", "tatuus_f4", "f4.glb")
CAR = os.path.join(DATA, "cars", "f4.toml")

SOURCE_MESH = "Balid.004"
SOURCE_FRONT_AXLE_X = -0.171
SOURCE_REAR_AXLE_X = 2.129
SOURCE_CENTRE_Y = -0.0574
SOURCE_AXLE_Z = 0.118
SOURCE_GROUND_Z = -0.136

WHEEL_GROUPS = {"front": "Bone_Weel_front_lf", "rear": "Bone_Weel_back_lf"}
DROPPED_WHEELS = ("Bone_Weel_front_rt", "Bone_Weel_back_rt")
SUSPENSION_GROUPS = ("Bone_weel_front_lf_2", "Bone_Weel_front_rt_2", "Bone.002.Fr.002", "Bone.002.Fr.003", "Bone.002.Fr.004", "Bone.002.Fr.005")
STEERING_GROUP = "Bone.steering wheel"

SOURCE_WHEEL_PIVOT = Vector((0.5687, SOURCE_CENTRE_Y, 0.354))
SOURCE_WHEEL_FACE_X = 0.5737
COLUMN_END = 0.002
SOURCE_LEDS = 16
SOURCE_LED_PITCH = 0.0040
SOURCE_LED_Z = 0.4138
SOURCE_GEAR_SCREEN = Vector((0.5741, SOURCE_CENTRE_Y, 0.4053))
LED_MARK_SCALE = 0.51
DIGIT_MARK_SCALE = 0.37
GRIP_BAND = 0.025
GRIP_FROM_CENTRE = 0.084

EYE_FROM_WHEEL = Vector((-0.39, 0.0, 0.17))
SECTION_OVER_TREAD = 1.09
TEXTURE_SIZE = 2048


def find(d, key):
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = find(v, key)
            if r is not None:
                return r
    return None


def car_sizes():
    with open(CAR, "rb") as f:
        car = tomllib.load(f)
    tires = {}
    for axle in ("front", "rear"):
        with open(os.path.join(DATA, car[axle]["tire"]), "rb") as f:
            t = tomllib.load(f)
        tires[axle] = (find(t, "unloaded_radius"), SECTION_OVER_TREAD * find(t, "tread_width"))
    wheelbase = car["geometry"]["wheelbase"]
    front_x = wheelbase * (1.0 - car["mass"]["weight_front"])
    return wheelbase, front_x, tires


def to_sim(wheelbase, front_x, axle_z):
    scale = wheelbase / (SOURCE_REAR_AXLE_X - SOURCE_FRONT_AXLE_X)
    turn = Matrix.Rotation(math.pi, 4, "Z")
    to_origin = Matrix.Translation(Vector((-SOURCE_FRONT_AXLE_X, -SOURCE_CENTRE_Y, -SOURCE_AXLE_Z)))
    to_place = Matrix.Translation(Vector((front_x, 0.0, axle_z)))
    return to_place @ Matrix.Scale(scale, 4) @ turn @ to_origin, scale


def source_object():
    for name in ("Plane", "Area"):
        if name in bpy.data.objects:
            bpy.data.objects.remove(bpy.data.objects[name])
    o = bpy.data.objects[SOURCE_MESH]
    for m in list(o.modifiers):
        o.modifiers.remove(m)
    world = o.matrix_world.copy()
    o.parent = None
    o.matrix_world = Matrix.Identity(4)
    o.data.transform(world)
    for a in [x for x in bpy.data.objects if x.type == "ARMATURE"]:
        bpy.data.objects.remove(a)
    return o


def face_parts(o):
    names = {g.index: g.name for g in o.vertex_groups}
    me = o.data
    dominant = []
    for v in me.vertices:
        g = max(v.groups, key=lambda e: e.weight, default=None)
        dominant.append(names[g.group] if g else "Root")
    parts = []
    for p in me.polygons:
        votes = {}
        for vi in p.vertices:
            votes[dominant[vi]] = votes.get(dominant[vi], 0) + 1
        group = max(votes, key=votes.get)
        material = o.material_slots[p.material_index].material.name
        if material == "Glass" and group != STEERING_GROUP:
            parts.append(None)
        elif material.startswith("zERKALO"):
            parts.append("mirror")
        elif group in DROPPED_WHEELS:
            parts.append(None)
        elif group == WHEEL_GROUPS["front"]:
            parts.append("wheel_front")
        elif group == WHEEL_GROUPS["rear"]:
            parts.append("wheel_rear")
        elif group in SUSPENSION_GROUPS:
            parts.append("suspension")
        elif group == STEERING_GROUP:
            parts.append("steering_wheel")
        else:
            parts.append("body")
    return parts


def split(o, parts, name, keep):
    me = o.data.copy()
    obj = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(obj)
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.faces.ensure_lookup_table()
    gone = [f for f in bm.faces if not keep(parts[f.index], f)]
    bmesh.ops.delete(bm, geom=gone, context="FACES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bm.to_mesh(me)
    bm.free()
    obj.vertex_groups.clear()
    return obj


def bounds(obj):
    vs = [v.co for v in obj.data.vertices]
    lo = Vector((min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs)))
    hi = Vector((max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)))
    return lo, hi


def recentre(obj, at, rotation=None):
    m = Matrix.Translation(-at)
    if rotation is not None:
        m = rotation.to_matrix().to_4x4().inverted() @ m
    obj.data.transform(m)
    obj.location = at
    if rotation is not None:
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = rotation


def fit_wheel(obj, radius, section):
    lo, hi = bounds(obj)
    centre = (lo + hi) * 0.5
    r_now = 0.5 * (hi.z - lo.z)
    tread = [v.co for v in obj.data.vertices if math.hypot(v.co.x - centre.x, v.co.z - centre.z) > 0.92 * r_now]
    y_lo, y_hi = min(v.y for v in tread), max(v.y for v in tread)
    hub = Vector((centre.x, 0.5 * (y_lo + y_hi), centre.z))
    k = radius / r_now
    ky = section / (y_hi - y_lo)
    obj.data.transform(Matrix.Translation(-hub))
    obj.data.transform(Matrix.Diagonal((k, ky, k, 1.0)))
    obj.location = hub
    print(f"wheel {obj.name}: radius {r_now:.3f} -> {radius:.3f} m, tread {y_hi - y_lo:.3f} -> {section:.3f} m")


def empty(name, parent, world):
    e = bpy.data.objects.new(name, None)
    bpy.context.scene.collection.objects.link(e)
    bpy.context.view_layer.update()
    e.parent = parent
    e.matrix_world = world
    return e


def column(steering, near):
    vs = [v.co for v in steering.data.vertices]
    front = max(v.x for v in vs)
    end = np.array([tuple(v) for v in vs if v.x > front - COLUMN_END])
    centre = end.mean(axis=0)
    axis = Vector(np.linalg.svd(end - centre)[2][2])
    if axis.x < 0.0:
        axis = -axis
    centre = Vector(centre)
    on_axis = centre + axis * (near - centre).dot(axis)
    y = (Vector((0.0, 1.0, 0.0)) - axis * axis.y).normalized()
    frame = Matrix((axis, y, axis.cross(y))).transposed().to_quaternion()
    return on_axis, frame, len(end), front - on_axis.x


def left_grip(steering):
    band = [v.co for v in steering.data.vertices if abs(v.co.z) < GRIP_BAND and v.co.y > GRIP_FROM_CENTRE]
    xs, ys = [v.x for v in band], [v.y for v in band]
    centre = Vector((0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), 0.0))
    half = (0.5 * (max(xs) - min(xs)), 0.5 * (max(ys) - min(ys)))
    return centre, 0.5 * (half[0] + half[1]), half


def materials(objects):
    seen = set()
    for obj in objects:
        for slot in obj.material_slots:
            m = slot.material
            if m is None or m.name in seen:
                continue
            seen.add(m.name)
            if m.name == "Glass":
                m.name = "screen"
                nodes = m.node_tree.nodes
                nodes.clear()
                bsdf = nodes.new("ShaderNodeBsdfPrincipled")
                bsdf.inputs["Base Color"].default_value = (0.01, 0.012, 0.014, 1.0)
                bsdf.inputs["Roughness"].default_value = 0.08
                out = nodes.new("ShaderNodeOutputMaterial")
                m.node_tree.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
            elif m.name.startswith("zERKALO"):
                m.name = "mirror"
            for n in m.node_tree.nodes:
                if n.type == "TEX_IMAGE" and n.image and max(n.image.size) > TEXTURE_SIZE:
                    n.image.scale(TEXTURE_SIZE, TEXTURE_SIZE)


def main():
    wheelbase, front_x, tires = car_sizes()
    axle_z = 0.5 * (tires["front"][0] + tires["rear"][0]) - 0.005
    place, scale = to_sim(wheelbase, front_x, axle_z)
    print(f"scale {scale:.4f}, front axle at x {front_x:.3f} m, axles at z {axle_z:.3f} m")

    src = source_object()
    parts = face_parts(src)
    src.data.transform(place)

    body = split(src, parts, "body", lambda p, f: p == "body")
    suspension = split(src, parts, "suspension", lambda p, f: p == "suspension")
    wheels = {axle: split(src, parts, f"wheel_{axle}", lambda p, f, a=axle: p == f"wheel_{a}") for axle in ("front", "rear")}
    steering = split(src, parts, "steering_wheel", lambda p, f: p == "steering_wheel")
    mirrors = {
        "mirror_left": split(src, parts, "mirror_left", lambda p, f: p == "mirror" and f.calc_center_median().y > 0.0),
        "mirror_right": split(src, parts, "mirror_right", lambda p, f: p == "mirror" and f.calc_center_median().y < 0.0),
    }
    bpy.data.objects.remove(src)

    for axle, obj in wheels.items():
        fit_wheel(obj, *tires[axle])

    pivot, frame, ring, stub = column(steering, place @ SOURCE_WHEEL_PIVOT)
    recentre(steering, pivot, frame)
    marks_frame = frame.to_matrix().to_4x4()
    for i in range(SOURCE_LEDS):
        y = SOURCE_CENTRE_Y + (i - 0.5 * (SOURCE_LEDS - 1)) * SOURCE_LED_PITCH
        at = place @ Vector((SOURCE_WHEEL_FACE_X, y, SOURCE_LED_Z))
        empty("led", steering, Matrix.Translation(at) @ marks_frame @ Matrix.Scale(LED_MARK_SCALE, 4))
    leds = sorted([o for o in steering.children if o.name.startswith("led")], key=lambda o: -o.matrix_world.translation.y)
    for i, o in enumerate(leds):
        o.name = f"shift_light_{i}"
    gear = place @ SOURCE_GEAR_SCREEN
    empty("gear_digit", steering, Matrix.Translation(gear) @ marks_frame @ Matrix.Scale(DIGIT_MARK_SCALE, 4))
    grip_at, grip_tube, grip_half = left_grip(steering)
    bpy.context.view_layer.update()
    empty("grip_left", steering, steering.matrix_world @ Matrix.Translation(grip_at) @ Matrix.Scale(grip_tube, 4))
    print(f"left grip at {tuple(round(c, 4) for c in grip_at)} in the wheel's frame, {grip_tube * 1e3:.1f} mm radius ({grip_half[0] * 1e3:.1f} mm along the column, {grip_half[1] * 1e3:.1f} mm across)")

    eye = pivot + EYE_FROM_WHEEL
    empty("eye", None, Matrix.Translation(eye))
    tilt = math.degrees(math.atan2(-(frame @ Vector((1.0, 0.0, 0.0))).z, (frame @ Vector((1.0, 0.0, 0.0))).x))
    print(f"steering wheel pivot {tuple(round(c, 3) for c in pivot)} on its column ({ring} vertices round its end, {stub * 1e3:.0f} mm ahead), {tilt:.1f} deg down from the horizontal; eye {tuple(round(c, 3) for c in eye)}")

    exported = [body, suspension, steering, *wheels.values(), *mirrors.values()]
    materials(exported)
    for obj in exported:
        print(f"  {obj.name:16s} {sum(len(p.vertices) - 2 for p in obj.data.polygons):7d} triangles")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    want_args = dict(
        filepath=OUT,
        export_format="GLB",
        use_selection=False,
        export_apply=True,
        export_yup=True,
        export_texcoords=True,
        export_normals=True,
        export_materials="EXPORT",
        export_image_format="AUTO",
        export_skins=False,
        export_animations=False,
        export_cameras=False,
        export_lights=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    bpy.ops.export_scene.gltf(**{k: v for k, v in want_args.items() if k in known})
    print(f"EXPORTED {OUT}: {os.path.getsize(OUT) / 1e6:.1f} MB")


main()
