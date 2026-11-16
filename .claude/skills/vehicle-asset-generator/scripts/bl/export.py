"""Exports and their round trips.

Profiles:

- gltf: one .glb per level of detail, the same node tree and names in
  each (a coarser file lacks the components its level drops), plus a
  collision .glb. The root node `<id>` rotates the vehicle frame (x
  forward, y left, z up) into glTF's (+Z forward, +X left, +Y up); the
  nodes under it keep the vehicle frame, so pivots and wheel axes stay
  meaningful.
- apex: apex-sim's `[visual] model` naming contract (tools/drive/src/
  visual.rs): body / body_lod1 / body_lod2, wheel_front / wheel_rear
  (left wheels in their own frame), steering_wheel, mirror_left /
  mirror_right, eye; origin on the ground under the CG.

Every file is reopened in a clean scene and compared with what was
written: node names, triangle counts, bounds in the expected axes.
"""

import json
import math
import os

import bpy
import numpy as np
from mathutils import Matrix, Vector

import geom

GLTF_ROT = Matrix.Rotation(-math.pi / 2, 4, "Z")  # x fwd -> Blender -y -> glTF +Z


def _opts(path, **over):
    props = {p.identifier for p in bpy.ops.export_scene.gltf.get_rna_type().properties}
    want = dict(filepath=path, export_format="GLB", use_selection=True, export_yup=True, export_apply=False,
                export_image_format="AUTO", export_materials="EXPORT", export_cameras=False, export_lights=False,
                export_animations=False, export_skins=False, export_morph=False, export_normals=True, export_texcoords=True,
                export_tangents=False, export_vertex_color="NONE", export_extras=True)
    want.update(over)
    return {k: v for k, v in want.items() if k in props}


def _select(objs):
    for o in bpy.context.scene.objects:
        o.select_set(False)
    for o in objs:
        o.select_set(True)
    if objs:
        bpy.context.view_layer.objects.active = objs[0]


def _tris(objs):
    return sum(geom.tri_count(o) for o in objs if o.type == "MESH")


def _world_bbox(objs):
    pts = []
    for o in objs:
        if o.type != "MESH" or not len(o.data.vertices):
            continue
        M = np.array(o.matrix_world)
        co = np.empty(len(o.data.vertices) * 3)
        o.data.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
        pts.append(co)
    P = np.vstack(pts)
    return P.min(0).tolist(), P.max(0).tolist()


def _structure():
    return [o for o in bpy.data.objects if o.type == "EMPTY" and o.users_collection and o.users_collection[0].name == "structure"]


def export_level(spec, level, path):
    """Write level `level` as a glTF-profile .glb."""
    lvl_objs = [o for o in bpy.data.collections[f"LOD{level}"].objects if o.type == "MESH"]
    renamed = []
    if level > 0:
        for o in bpy.data.collections["LOD0"].objects:
            renamed.append((o, o.name))
            o.name = o.name + "__hold"
        for o in lvl_objs:
            renamed.append((o, o.name))
            o.name = o["vg_component"]
    # Children of a dropped LOD0 parent (steering wheel parts) re-parent
    # through the hierarchy as Blender keeps it; empties come along.
    root = bpy.data.objects[spec["vehicle"]["id"]]
    old = root.matrix_world.copy()
    root.matrix_world = GLTF_ROT @ old
    sel = lvl_objs + _structure()
    expected = {"triangles": _tris(lvl_objs), "meshes": sorted(o.name for o in lvl_objs), "bbox": _world_bbox(lvl_objs)}
    _select(sel)
    bpy.ops.export_scene.gltf(**_opts(path))
    root.matrix_world = old
    for o, n in reversed(renamed):
        o.name = n
    return expected


def export_collision(spec, path):
    objs = [o for o in bpy.data.collections["COLLISION"].objects]
    root = bpy.data.objects[spec["vehicle"]["id"]]
    old = root.matrix_world.copy()
    root.matrix_world = GLTF_ROT @ old
    sel = objs + [root, bpy.data.objects["collision"]]
    expected = {"triangles": _tris(objs), "meshes": sorted(o.name for o in objs), "bbox": _world_bbox(objs)}
    _select(sel)
    bpy.ops.export_scene.gltf(**_opts(path, export_materials="NONE"))
    root.matrix_world = old
    return expected


def _dup_join(name, objs, frame=None):
    """Copies of `objs` joined into one object `name` whose node sits at
    `frame` (world matrix; identity = vehicle frame)."""
    copies = []
    for o in objs:
        c = o.copy()
        c.data = o.data.copy()
        c.parent = None
        c.matrix_world = o.matrix_world.copy()
        for col in list(c.users_collection):
            col.objects.unlink(c)
        bpy.context.scene.collection.objects.link(c)
        copies.append(c)
    _select(copies)
    if len(copies) > 1:
        bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    ob.name = name
    ob.data.name = name
    F = frame if frame is not None else Matrix.Identity(4)
    ob.data.transform(F.inverted() @ ob.matrix_world)
    ob.matrix_world = F
    return ob


def export_apex(spec, path):
    d = spec["derived"]
    wb = spec["dimensions"]["wheelbase"]
    wf = spec["physics"].get("weight_distribution_front", 0.45)
    x_cg = d["x_rear_axle"] + wf * wb
    shift = Matrix.Translation((-x_cg, 0, 0))
    made = []

    def parts(level):
        coll = bpy.data.collections[f"LOD{level}"]
        return [o for o in coll.objects if o.type == "MESH"]

    def comp(o):
        return o.get("vg_component", o.name)

    wheel_prefix = ("tire_", "rim_", "brake_disc_", "brake_bell_")
    # The contract's names must be free: the group empty `body` would make
    # the joined part `body.001`, which the sim would not find.
    contract = ["body", "body_lod1", "body_lod2", "wheel_front", "wheel_rear", "steering_wheel", "mirror_left", "mirror_right"]
    contract += [f"wheel_{a}_lod{k}" for a in ("front", "rear") for k in (1, 2)]
    for n in contract:
        o = bpy.data.objects.get(n)
        if o is not None:
            o.name = n + "__hold"
    for level in (0, 1, 2):
        if f"LOD{level}" not in bpy.data.collections:
            continue
        ps = parts(level)
        body = [o for o in ps if not comp(o).startswith(wheel_prefix) and not comp(o).startswith("mirror_glass")
                and not (level == 0 and comp(o).startswith("cockpit_steering_wheel"))]
        nm = "body" if level == 0 else f"body_lod{level}"
        made.append(_dup_join(nm, body, shift))
        for axle, corner in (("front", "FL"), ("rear", "RL")):
            w = [o for o in ps if comp(o).startswith(wheel_prefix) and comp(o).endswith(corner)]
            centre = Vector(d["wheels"][corner]["center"])
            frame = shift @ Matrix.Translation(centre)
            nm = f"wheel_{axle}" if level == 0 else f"wheel_{axle}_lod{level}"
            made.append(_dup_join(nm, w, frame))
    sw = [o for o in parts(0) if comp(o).startswith("cockpit_steering_wheel")]
    if sw:
        pivot = bpy.data.objects["cockpit_steering_wheel"].matrix_world
        made.append(_dup_join("steering_wheel", sw, shift @ pivot))
    for side, tag in (("left", "L"), ("right", "R")):
        g = bpy.data.objects.get(f"mirror_glass_{tag}")
        if g is not None:
            made.append(_dup_join(f"mirror_{side}", [g], shift))
    eye = bpy.data.objects["eye"]
    e = bpy.data.objects.new("eye_export", None)
    bpy.context.scene.collection.objects.link(e)
    e.matrix_world = shift @ Matrix.Translation(eye.matrix_world.translation)
    for o in made:
        o.data.materials  # keep
    old_eye_name = eye.name
    eye.name = "eye__hold"
    e.name = "eye"
    expected = {"triangles": _tris(made), "meshes": sorted(o.name for o in made), "bbox": _world_bbox(made),
                "x_cg": x_cg}
    _select(made + [e])
    bpy.ops.export_scene.gltf(**_opts(path))
    for o in made:
        bpy.data.objects.remove(o)
    bpy.data.objects.remove(e)
    eye.name = old_eye_name
    return expected


def reimport(path):
    """Open `path` in a clean scene: names, triangles, bounds."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=path)
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    out = {"triangles": _tris(meshes), "meshes": sorted(o.name for o in meshes), "nodes": sorted(o.name for o in bpy.data.objects),
           "materials": sorted(m.name for m in bpy.data.materials), "images": sorted(i.name for i in bpy.data.images)}
    if meshes:
        out["bbox"] = _world_bbox(meshes)
    return out


def compare(expected, got, axes, tol=0.002):
    """Problems between what was written and what came back. `axes`:
    'gltf' (written with the root rotation: back in Blender, vehicle x
    is -y) or 'vehicle'."""
    probs = []
    if got["triangles"] != expected["triangles"]:
        probs.append(f"triangles {got['triangles']} != written {expected['triangles']}")
    missing = sorted(set(expected["meshes"]) - set(got["meshes"]))
    if missing:
        probs.append(f"meshes missing after reimport: {missing[:10]}")
    if "bbox" in expected and "bbox" in got:
        lo, hi = np.array(expected["bbox"][0]), np.array(expected["bbox"][1])
        if axes == "gltf":
            # Back in Blender after the rotation: x' = y, y' = -x.
            lo, hi = np.array([lo[1], -hi[0], lo[2]]), np.array([hi[1], -lo[0], hi[2]])
        glo, ghi = np.array(got["bbox"][0]), np.array(got["bbox"][1])
        err = float(max(np.abs(glo - lo).max(), np.abs(ghi - hi).max()))
        if err > tol:
            probs.append(f"bounds differ by {err * 1000:.1f} mm after reimport")
    return probs
