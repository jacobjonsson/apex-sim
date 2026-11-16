"""Blender job: convert a 3D file (FBX, OBJ, DAE, ...) to GLB, headless.

    blender --background --factory-startup --python bl_convert.py -- IN OUT

Run by `track-gen import` for formats it does not read itself. Writes
GLB with +Y up (glTF), transforms applied, no animation.
"""

import os
import sys

import bpy

argv = sys.argv[sys.argv.index("--") + 1:]
src, dst = argv[0], argv[1]
bpy.ops.wm.read_factory_settings(use_empty=True)
ext = os.path.splitext(src)[1].lower()
if ext == ".fbx":
    bpy.ops.import_scene.fbx(filepath=src)
elif ext == ".obj":
    bpy.ops.wm.obj_import(filepath=src)
elif ext == ".dae":
    bpy.ops.wm.collada_import(filepath=src)
elif ext in (".glb", ".gltf"):
    bpy.ops.import_scene.gltf(filepath=src)
else:
    raise SystemExit(f"unsupported format {ext}")
bpy.ops.export_scene.gltf(filepath=dst, export_format="GLB", export_apply=True, export_animations=False, export_yup=True)
print(f"converted {src} -> {dst}")
