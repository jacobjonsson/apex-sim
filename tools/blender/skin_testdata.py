import math
import os
import sys

import bmesh
import bpy
from mathutils import Vector

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = ARGS[0] if ARGS else os.path.join(REPO, "crates", "render", "src", "testdata", "skinned_arm.glb")

LENGTH = 0.6
RADIUS = 0.05
RINGS = 24
SIDES = 12


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bm = bmesh.new()
    rings = []
    for k in range(RINGS + 1):
        x = LENGTH * k / RINGS
        rings.append([bm.verts.new((x, RADIUS * math.cos(2 * math.pi * a / SIDES), RADIUS * math.sin(2 * math.pi * a / SIDES))) for a in range(SIDES)])
    for r0, r1 in zip(rings, rings[1:]):
        for a in range(SIDES):
            b = (a + 1) % SIDES
            bm.faces.new((r0[a], r0[b], r1[b], r1[a]))
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new("arm")
    bm.to_mesh(me)
    bm.free()
    arm = bpy.data.objects.new("arm", me)
    bpy.context.scene.collection.objects.link(arm)

    bpy.ops.object.armature_add(location=(0.0, 0.0, 0.0))
    rig = bpy.context.object
    rig.name = "rig"
    bpy.ops.object.mode_set(mode="EDIT")
    bones = rig.data.edit_bones
    upper = bones[0]
    upper.name = "upper"
    upper.head = Vector((0.0, 0.0, 0.0))
    upper.tail = Vector((LENGTH / 2, 0.0, 0.0))
    lower = bones.new("lower")
    lower.head = upper.tail
    lower.tail = Vector((LENGTH, 0.0, 0.0))
    lower.parent = upper
    lower.use_connect = True
    bpy.ops.object.mode_set(mode="OBJECT")

    arm.select_set(True)
    rig.select_set(True)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.parent_set(type="ARMATURE_AUTO")
    for o in bpy.data.objects:
        o.select_set(o in (arm, rig))
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    want = dict(
        filepath=OUT, export_format="GLB", use_selection=True, export_yup=True, export_apply=False, export_skins=True,
        export_influence_nb=4, export_all_influences=False, export_def_bones=True, export_animations=False,
        export_materials="NONE", export_normals=True, export_texcoords=False, export_cameras=False, export_lights=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    bpy.ops.export_scene.gltf(**{k: v for k, v in want.items() if k in known})
    print(f"EXPORTED {OUT}: {os.path.getsize(OUT)} bytes, {len(arm.data.vertices)} vertices")


main()
