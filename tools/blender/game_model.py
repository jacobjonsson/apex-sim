"""The scripted cars as game models (APE-192): a car built by one of the
tools/blender/*_render.py scripts, reduced, unwrapped, its procedural
materials baked into images, and written as glTF 2.0 (.glb) for the sim
to draw (tools/drive/src/car_model.rs, `[visual] model` in the car file).

    blender -b --factory-startup -P tools/blender/<car>_render.py -- --export [--quick]

(No car script calls it now; the AV-21 and Golf scripts that did were
removed with those cars.)

What the file holds (the naming rules the sim reads, `apex_render::gltf`
and `car_model::ModelParts`):

- `body`, `body_lod1`, `body_lod2`: everything on the sprung body, in the
  car's ground frame (x forward, y left, z up, metres, the origin on the
  ground under the CG at design ride height; glTF's +y up on disk, as
  Blender's exporter writes it). The coarser levels leave the decals out
  and hold the steering wheel and mirror glass at rest.
- `wheel_front`, `wheel_rear` (and their `_lod1`, `_lod2`): the left wheel
  of each axle in the wheel's own frame: the axle along y, the outboard
  face to +y, the origin at the wheel's centre. The sim poses all four
  (the right ones turned half round, as the procedural car's are). Each
  node sits at its wheel's design place, which the sim ignores.
- `steering_wheel`: what turns with the steering, its node's frame on
  the column: x along the column towards the front, the wheel turning
  about it.
- `mirror_left`, `mirror_right`: the mirrors' glass (material `mirror`).
- `eye`: an empty at the driver's eye, for the cockpit camera.

Materials: one atlas of images per group of parts (`body`: the body,
steering wheel and mirrors; `wheels`: both wheels), baked from the
Cycles materials: base colour, occlusion-roughness-metalness (red, green,
blue; glTF's packing) and tangent-space normals (+y up the image). The
materials that share an atlas differ only in what the sim draws apart:
`<atlas>_coat` (clearcoat over the paint and carbon), `<atlas>_base`
(no coat), `rain_light` (lit in the wet), `mirror`, `glass`, and
`emissive_<name>` (status lights and screens, always lit).
"""

import math
import os
import tempfile
import time

import bmesh
import bpy
from mathutils import Matrix, Vector

import kit

# Triangles each level of detail is reduced to: the sim draws the full one
# nearer than 15 m, `_lod1` to 60 m, `_lod2` beyond (car_model::Lod). The
# full level is what the shadow map's budget allows with a 24-car grid on
# high (the AV-21 at 90k on the body took the January shadows to their
# 0.292 ms; the procedural FF1600 draws 48k in all).
TARGETS = {
    "body": (60_000, 12_000, 3_000),
    "wheel": (8_000, 1_500, 300),
}
# Objects smaller than this keep every triangle at the full level.
KEEP_BELOW = 300


def _tris(ob):
    ob.data.calc_loop_triangles()
    return len(ob.data.loop_triangles)


def _select(objs, active=None):
    for o in bpy.context.scene.objects:
        o.select_set(False)
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = active or (objs[0] if objs else None)


def _single_user(ob):
    if ob.data.users > 1:
        ob.data = ob.data.copy()


def _decimate(ob, ratio):
    """Reduce `ob` to about `ratio` of its triangles (edge collapse), then
    smooth it again as it was (its sharp edges by angle)."""
    if ratio >= 0.999:
        return
    angle = ob.data.get("smooth_angle", 35.0)
    m = ob.modifiers.new("decimate", "DECIMATE")
    m.decimate_type = "COLLAPSE"
    m.ratio = max(ratio, 0.002)
    m.use_collapse_triangulate = True
    kit.bake(ob)
    ob.data.validate()
    kit.smooth_by_angle(ob.data, angle)


def _reduce(objs, target):
    """Reduce `objs` together to about `target` triangles: a ratio for the
    big ones such that the small ones (under KEEP_BELOW) keep all theirs."""
    counts = [_tris(o) for o in objs]
    total = sum(counts)
    if total <= target:
        return
    lo, hi = 0.0, 1.0
    for _ in range(40):
        r = 0.5 * (lo + hi)
        n = sum(c if c < KEEP_BELOW else max(KEEP_BELOW, r * c) for c in counts)
        lo, hi = (r, hi) if n < target else (lo, r)
    for o, c in zip(objs, counts):
        if c >= KEEP_BELOW:
            _decimate(o, max(KEEP_BELOW / c, lo))


def _rewrap(decals):
    """Lay decals again on their targets after those were reduced: the
    reduction moves a curved surface by millimetres, which would bury a
    decal laid on the full one."""
    for o in decals:
        target = bpy.data.objects.get(o["decal_target"])
        if target is None:
            continue
        sw = o.modifiers.new("rewrap", "SHRINKWRAP")
        sw.target = target
        sw.wrap_method = "NEAREST_SURFACEPOINT"
        sw.wrap_mode = "OUTSIDE_SURFACE"
        sw.offset = o["decal_lift"]
        kit.bake(o)


def _unwrap(objs):
    """One atlas over all of `objs`: a new UV map `atlas`, active (what the
    bake writes through) but not the render one (the materials keep reading
    their own maps)."""
    for o in objs:
        me = o.data
        render = next((uv for uv in me.uv_layers if uv.active_render), None)
        uv = me.uv_layers.new(name="atlas")
        me.uv_layers.active = uv
        if render is not None:
            render.active_render = True
    _select(objs)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(60.0), island_margin=0.0015, area_weight=1.0,
                             correct_aspect=True, scale_to_bounds=False)
    bpy.ops.object.mode_set(mode="OBJECT")


def _materials(objs):
    seen = []
    for o in objs:
        for s in o.material_slots:
            if s.material and s.material not in seen:
                seen.append(s.material)
    return seen


def _principled(m):
    return next((n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)


def _output(m):
    return next(n for n in m.node_tree.nodes if n.type == "OUTPUT_MATERIAL" and n.is_active_output)


class _Bake:
    """Bake targets in every material of an atlas: an image node each
    (active, so Cycles bakes into it, through the `atlas` UV map)."""

    def __init__(self, mats):
        self.mats = mats
        self.nodes = {}
        for m in mats:
            nt = m.node_tree
            uv = nt.nodes.new("ShaderNodeUVMap")
            uv.uv_map = "atlas"
            tex = nt.nodes.new("ShaderNodeTexImage")
            nt.links.new(uv.outputs["UV"], tex.inputs["Vector"])
            self.nodes[m] = (uv, tex)

    def target(self, image):
        for m, (_, tex) in self.nodes.items():
            tex.image = image
            m.node_tree.nodes.active = tex

    def emit(self, socket_name, image, samples=4):
        """Bake what feeds each Principled BSDF's `socket_name` (base
        colour, roughness, metalness) through an emission shader."""
        saved = []
        for m in self.mats:
            nt = m.node_tree
            p, out = _principled(m), _output(m)
            if p is None:
                continue
            em = nt.nodes.new("ShaderNodeEmission")
            g = kit.Nodes(m)
            src = kit.socket_source(g, p.inputs[socket_name])
            nt.links.new(src, em.inputs["Color"])
            old = out.inputs["Surface"].links[0].from_socket if out.inputs["Surface"].is_linked else None
            nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
            saved.append((m, em, old, out))
        self.target(image)
        bpy.context.scene.cycles.samples = samples
        t0 = time.time()
        bpy.ops.object.bake(type="EMIT", margin=8, margin_type="EXTEND", use_clear=True, target="IMAGE_TEXTURES")
        print(f"  baked {socket_name}: {time.time() - t0:.0f} s")
        for m, em, old, out in saved:
            nt = m.node_tree
            if old is not None:
                nt.links.new(old, out.inputs["Surface"])
            nt.nodes.remove(em)

    def bake(self, kind, image, samples):
        self.target(image)
        bpy.context.scene.cycles.samples = samples
        kw = dict(type=kind, margin=8, margin_type="EXTEND", use_clear=True, target="IMAGE_TEXTURES")
        if kind == "NORMAL":
            kw.update(normal_space="TANGENT", normal_r="POS_X", normal_g="POS_Y", normal_b="POS_Z")
        t0 = time.time()
        bpy.ops.object.bake(**kw)
        print(f"  baked {kind}: {time.time() - t0:.0f} s")

    def remove(self):
        for m, (uv, tex) in self.nodes.items():
            m.node_tree.nodes.remove(tex)
            m.node_tree.nodes.remove(uv)


def _image(name, size, colour):
    img = bpy.data.images.new(name, size, size, alpha=False)
    img.colorspace_settings.name = "sRGB" if colour else "Non-Color"
    return img


def _bake_atlas(name, objs, size, others, quick):
    """Bake `objs`' materials into the atlas `name`: returns (colour, orm,
    normal) images. `others` are hidden meanwhile (they would shade the
    occlusion)."""
    import numpy as np

    t0 = time.time()
    for o in others:
        o.hide_render = True
    _select(objs)
    mats = _materials(objs)
    b = _Bake(mats)
    col, rough, metal, ao, nrm = (_image(f"{name}_{k}", size, k == "colour") for k in ("colour", "rough", "metal", "ao", "normal"))
    b.emit("Base Color", col)
    b.emit("Roughness", rough)
    b.emit("Metallic", metal)
    world = bpy.context.scene.world or bpy.data.worlds.new("bake")
    bpy.context.scene.world = world
    world.light_settings.distance = 0.25
    b.bake("AO", ao, 16 if quick else 96)
    b.bake("NORMAL", nrm, 4 if quick else 16)
    b.remove()
    for o in others:
        o.hide_render = False

    px = lambda img: np.array(img.pixels[:], dtype=np.float32).reshape(-1, 4)
    orm = _image(f"{name}_orm", size, False)
    a, r, m = px(ao), px(rough), px(metal)
    out = np.ones_like(a)
    # A little ambient occlusion goes a long way under the sim's own SSAO:
    # baked at full strength it would darken crevices twice.
    out[:, 0] = 0.25 + 0.75 * a[:, 0]
    out[:, 1] = r[:, 0]
    out[:, 2] = m[:, 0]
    orm.pixels[:] = out.ravel()
    folder = tempfile.mkdtemp(prefix="apex_bake_")
    for img in (col, orm, nrm):
        img.filepath_raw = os.path.join(folder, img.name + ".png")
        img.file_format = "PNG"
        img.save()
    print(f"baked atlas {name}: {len(objs)} objects, {len(mats)} materials, {size} px, {time.time() - t0:.0f} s")
    return col, orm, nrm


def _gltf_output_group():
    """The node group Blender's glTF exporter reads occlusion from."""
    g = bpy.data.node_groups.get("glTF Material Output")
    if g is None:
        g = bpy.data.node_groups.new("glTF Material Output", "ShaderNodeTree")
        g.interface.new_socket("Occlusion", in_out="INPUT", socket_type="NodeSocketFloat")
    return g


def _classify(m, rain_lights):
    """What the sim draws a Blender material as: (class, its values)."""
    p = _principled(m)
    if m.name.startswith("mirror"):
        return "mirror"
    if p is None:
        return "base"
    strength = p.inputs["Emission Strength"].default_value
    ecol = p.inputs["Emission Color"].default_value
    if strength > 0.0 and max(ecol[:3]) > 0.0:
        return "rain_light" if m.name in rain_lights else f"emissive_{m.name}"
    if p.inputs["Transmission Weight"].default_value > 0.5:
        return "glass"
    if p.inputs["Coat Weight"].default_value > 0.3:
        return "coat"
    return "base"


def _plain_material(name, src):
    """A copy of `src`'s Principled values with no textures (lamps, glass,
    mirrors: small, flat-coloured)."""
    m = bpy.data.materials.new(name)
    m.use_backface_culling = True
    p = _principled(m)
    q = _principled(src)
    for k in ("Base Color", "Roughness", "Metallic", "Emission Color", "Emission Strength", "Transmission Weight", "IOR"):
        v = q.inputs[k].default_value
        p.inputs[k].default_value = v if isinstance(v, float) else tuple(v)
    return m


def _atlas_material(name, images, coat):
    col, orm, nrm = images
    m = bpy.data.materials.new(name)
    m.use_backface_culling = True
    nt = m.node_tree
    p = _principled(m)
    uv = nt.nodes.new("ShaderNodeUVMap")
    uv.uv_map = "atlas"

    def tex(img):
        t = nt.nodes.new("ShaderNodeTexImage")
        t.image = img
        nt.links.new(uv.outputs["UV"], t.inputs["Vector"])
        return t

    nt.links.new(tex(col).outputs["Color"], p.inputs["Base Color"])
    sep = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(tex(orm).outputs["Color"], sep.inputs["Color"])
    nt.links.new(sep.outputs["Green"], p.inputs["Roughness"])
    nt.links.new(sep.outputs["Blue"], p.inputs["Metallic"])
    occ = nt.nodes.new("ShaderNodeGroup")
    occ.node_tree = _gltf_output_group()
    nt.links.new(sep.outputs["Red"], occ.inputs["Occlusion"])
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nm.uv_map = "atlas"
    nt.links.new(tex(nrm).outputs["Color"], nm.inputs["Color"])
    nt.links.new(nm.outputs["Normal"], p.inputs["Normal"])
    p.inputs["Coat Weight"].default_value = 1.0 if coat else 0.0
    p.inputs["Coat Roughness"].default_value = 0.03
    return m


def _rematerial(objs, atlas, images, rain_lights, made):
    """Swap the Cycles materials for the export's (see the module docs)."""
    for o in objs:
        for s in o.material_slots:
            src = s.material
            if src is None:
                continue
            cls = _classify(src, rain_lights)
            key = f"{atlas}_{cls}" if cls in ("coat", "base") else cls
            if key not in made:
                made[key] = _atlas_material(key, images, cls == "coat") if cls in ("coat", "base") else _plain_material(key, src)
            s.material = made[key]
        # Only the atlas's coordinates go to the file.
        for uv in [uv for uv in o.data.uv_layers if uv.name != "atlas"]:
            o.data.uv_layers.remove(uv)


def _join(name, objs, matrix=None):
    """Copies of `objs` joined into one object `name`, its mesh in the frame
    of `matrix` (the world's if None), the object placed at `matrix`."""
    frame = matrix or Matrix.Identity(4)
    inv = frame.inverted()
    bm = bmesh.new()
    mats = []
    for o in objs:
        me = o.data.copy()
        me.transform(inv @ o.matrix_world)
        if (inv @ o.matrix_world).determinant() < 0:
            me.flip_normals()
        remap = []
        for s in o.material_slots:
            if s.material not in mats:
                mats.append(s.material)
            remap.append(mats.index(s.material))
        for p in me.polygons:
            p.material_index = remap[p.material_index] if remap else 0
        bm.from_mesh(me)
        bpy.data.meshes.remove(me)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.validate()
    for m in mats:
        me.materials.append(m)
    me["smooth_angle"] = 35.0
    ob = kit.link(bpy.data.objects.new(name, me))
    ob.matrix_world = frame
    return ob


def _curves_to_meshes(scene):
    """Tubes (kit.tube: bevelled curves) as meshes, in their places, with
    their materials: the halo, wishbones, stalks, cables and pipes."""
    dg = bpy.context.evaluated_depsgraph_get()
    for o in [o for o in scene.objects if o.type == "CURVE"]:
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
        if not me.materials:
            for m in o.data.materials:
                me.materials.append(m)
        kit.smooth_by_angle(me, 60.0)
        name, world, par = o.name, o.matrix_world.copy(), o.parent
        bpy.data.objects.remove(o)
        ob = kit.link(bpy.data.objects.new(name, me))
        ob.parent = par
        ob.matrix_world = world


def export_glb(path, *, steering=(), steering_pivot=None, eye=None, rain_lights=(), atlas_size=2048, quick=False):
    """Export the car built so far as a game model to `path` (.glb). The
    scene holds the car as the *_render.py scripts build it, before
    kit.stage: the wheels under empties `wheel_FL` .. `wheel_RR`.

    `steering`: names of the objects that turn with the steering wheel;
    `steering_pivot`: (centre, Euler) of its frame (x along the column,
    forward); `eye`: the driver's eye; `rain_lights`: names of the
    materials of the rain lights."""
    t0 = time.time()
    scene = bpy.context.scene
    kit.cycles_on_gpu(scene)
    scene.render.bake.use_selected_to_active = False

    # The right wheels go: the sim mirrors the left ones.
    for root in ("wheel_FR", "wheel_RR"):
        r = bpy.data.objects.get(root)
        if r:
            for c in list(r.children_recursive):
                bpy.data.objects.remove(c)
            bpy.data.objects.remove(r)
    _curves_to_meshes(scene)
    for o in list(scene.objects):
        if o.type not in ("MESH", "EMPTY"):
            bpy.data.objects.remove(o)

    def part(o):
        p = o.parent
        while p is not None:
            if p.name == "wheel_FL":
                return "wheel_front"
            if p.name == "wheel_RL":
                return "wheel_rear"
            p = p.parent
        if o.name in steering:
            return "steering_wheel"
        mats = [s.material for s in o.material_slots if s.material]
        if mats and all(m.name.startswith("mirror_glass") for m in mats):
            return "mirror_left" if o.matrix_world.translation.y > 0 else "mirror_right"
        return "body"

    parts = {}
    for o in [o for o in scene.objects if o.type == "MESH"]:
        _single_user(o)
        if o.modifiers:
            kit.bake(o)
        parts.setdefault(part(o), []).append(o)
    before = {k: sum(_tris(o) for o in v) for k, v in parts.items()}

    # Full level: the body and each wheel down to their budgets. Decals keep
    # every triangle (reduced, their long faces would sag into the curved
    # paint under them) and are laid again on the reduced paint.
    # (Up to a quarter of the budget: text runs to many triangles; past that
    # the decals are reduced too, before they are laid again.)
    def reduce_part(objs, budget):
        decals = [o for o in objs if o.get("decal_target")]
        if sum(_tris(o) for o in decals) > budget // 4:
            _reduce(decals, budget // 4)
        _reduce([o for o in objs if not o.get("decal_target")], budget - sum(_tris(o) for o in decals))
        _rewrap(decals)

    reduce_part(parts["body"], TARGETS["body"][0] - sum(before.get(k, 0) for k in ("steering_wheel", "mirror_left", "mirror_right")))
    for w in ("wheel_front", "wheel_rear"):
        reduce_part(parts[w], TARGETS["wheel"][0])

    atlases = {
        "body": parts["body"] + parts.get("steering_wheel", []) + parts.get("mirror_left", []) + parts.get("mirror_right", []),
        "wheels": parts["wheel_front"] + parts["wheel_rear"],
    }
    made = {}
    for name, objs in atlases.items():
        _unwrap(objs)
        others = [o for n, os_ in atlases.items() if n != name for o in os_]
        images = _bake_atlas(name, objs, atlas_size // 2 if quick else atlas_size, others, quick)
        _rematerial(objs, name, images, set(rain_lights), made)

    # The parts in their own frames, joined.
    out = []
    out.append(_join("body", parts["body"]))
    pivot = Matrix.Identity(4)
    if steering_pivot is not None:
        c, rot = steering_pivot
        pivot = Matrix.Translation(Vector(c)) @ rot.to_matrix().to_4x4()
    if parts.get("steering_wheel"):
        out.append(_join("steering_wheel", parts["steering_wheel"], pivot))
    for side in ("mirror_left", "mirror_right"):
        if parts.get(side):
            out.append(_join(side, parts[side]))
    for w, root in (("wheel_front", "wheel_FL"), ("wheel_rear", "wheel_RL")):
        r = bpy.data.objects[root]
        frame = r.matrix_world.copy()
        place = Matrix.Translation(frame.translation)
        ob = _join(w, parts[w], frame)
        # The mesh in the wheel's frame (no steer or camber), the node at
        # the wheel's place.
        ob.matrix_world = place
        out.append(ob)

    # Coarser levels: no decals, the steering wheel and mirrors at rest in
    # the body.
    def lod(name, objs, target, matrix=None):
        keep = [o for o in objs if not o.get("decal")]
        ob = _join(name, keep, matrix)
        _decimate(ob, target / max(_tris(ob), 1))
        return ob

    rest = parts["body"] + parts.get("steering_wheel", []) + parts.get("mirror_left", []) + parts.get("mirror_right", [])
    for k in (1, 2):
        out.append(lod(f"body_lod{k}", rest, TARGETS["body"][k]))
        for w, root in (("wheel_front", "wheel_FL"), ("wheel_rear", "wheel_RL")):
            r = bpy.data.objects[root]
            ob = lod(f"{w}_lod{k}", parts[w], TARGETS["wheel"][k], r.matrix_world.copy())
            ob.matrix_world = Matrix.Translation(r.matrix_world.translation)
            out.append(ob)
    if eye is not None:
        e = kit.link(bpy.data.objects.new("eye", None))
        e.location = eye
        out.append(e)

    # Only the export's objects stay.
    keep = set(out)
    for o in list(scene.objects):
        if o not in keep:
            bpy.data.objects.remove(o)
    _select(out)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    want = dict(
        filepath=path, export_format="GLB", use_selection=True, export_yup=True, export_apply=False,
        export_image_format="JPEG", export_jpeg_quality=92, export_materials="EXPORT",
        export_cameras=False, export_lights=False, export_animations=False, export_skins=False,
        export_morph=False, export_normals=True, export_texcoords=True, export_tangents=False,
        export_vertex_color="NONE", export_extras=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    bpy.ops.export_scene.gltf(**{k: v for k, v in want.items() if k in known})

    print(f"EXPORTED {path}: {os.path.getsize(path) / 1e6:.1f} MB in {time.time() - t0:.0f} s")
    print("  triangles before:", ", ".join(f"{k} {v}" for k, v in sorted(before.items())))
    for o in out:
        if o.type == "MESH":
            print(f"  {o.name:16s} {_tris(o):7d} triangles, materials {[s.material.name for s in o.material_slots]}")
