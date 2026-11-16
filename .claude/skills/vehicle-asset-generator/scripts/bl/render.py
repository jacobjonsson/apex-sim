"""Standard views: EEVEE beauty renders on a studio ground, and binary
silhouettes (Workbench, transparent film) in exact orthographic frames
so a silhouette pixel maps to known metres.

A view is (name, kind, camera). Orthographic views carry a `frame`:
[a0, b0, a1, b1] in metres along the image's horizontal and vertical
world axes (left: a = -x, b = z; right: a = x; front: a = y; rear: a = -y;
top: a = x, b = y). The image is sized to the frame's aspect.
"""

import math
import os

import bpy
import numpy as np
from mathutils import Matrix, Vector

ORTHO = ("left", "right", "front", "rear", "top")
PERSP = ("three_quarter_front", "three_quarter_rear", "cockpit")
ALL = ORTHO + PERSP


def default_frame(spec, view):
    d = spec["derived"]
    H = max(spec["dimensions"]["height"], spec["aero"]["rear_wing"]["top_z"] + 0.1)
    W = d["half_width"] + 0.25
    x0, x1 = d["x_tail"] - 0.25, d["x_nose"] + 0.25
    if view == "left":
        return [-x1, -0.05, -x0, H + 0.15]
    if view == "right":
        return [x0, -0.05, x1, H + 0.15]
    if view == "front":
        return [-W, -0.05, W, H + 0.15]
    if view == "rear":
        return [-W, -0.05, W, H + 0.15]
    if view == "top":
        return [x0, -W, x1, W]
    raise ValueError(view)


def ortho_camera(view, frame, width_px):
    """Camera object for an orthographic view of `frame`; returns the
    camera and the resolution (w, h)."""
    a0, b0, a1, b1 = frame
    wa, wb = a1 - a0, b1 - b0
    w = int(width_px)
    h = max(16, int(round(w * wb / wa)))
    ca, cb = (a0 + a1) / 2, (b0 + b1) / 2
    cam = bpy.data.objects.get("vg_cam") or _new_cam()
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = max(wa, wb)
    cam.data.sensor_fit = "AUTO"
    cam.data.shift_x = cam.data.shift_y = 0.0
    dist = 20.0
    if view == "left":
        loc, look = Vector((-ca, dist, cb)), Vector((-ca, 0, cb))
    elif view == "right":
        loc, look = Vector((ca, -dist, cb)), Vector((ca, 0, cb))
    elif view == "front":
        loc, look = Vector((dist, ca, cb)), Vector((0, ca, cb))
    elif view == "rear":
        loc, look = Vector((-dist, -ca, cb)), Vector((0, -ca, cb))
    elif view == "top":
        loc, look = Vector((ca, cb, dist)), Vector((ca, cb, 0))
    else:
        raise ValueError(view)
    up = Vector((0, 1, 0)) if view == "top" else Vector((0, 0, 1))
    _aim(cam, loc, look, up)
    cam.data.clip_start, cam.data.clip_end = 0.1, 100.0
    return cam, (w, h)


def _new_cam():
    cam = bpy.data.objects.new("vg_cam", bpy.data.cameras.new("vg_cam"))
    bpy.context.scene.collection.objects.link(cam)
    return cam


def _aim(cam, loc, look, up):
    fwd = (look - loc).normalized()
    right = fwd.cross(up).normalized()
    true_up = right.cross(fwd)
    R = Matrix((right, true_up, -fwd)).transposed()
    cam.matrix_world = Matrix.Translation(loc) @ R.to_4x4()


def persp_camera(spec, view, lens=None):
    d = spec["derived"]
    cam = bpy.data.objects.get("vg_cam") or _new_cam()
    cam.data.type = "PERSP"
    cam.data.sensor_width = 36.0
    cam.data.shift_x = cam.data.shift_y = 0.0
    cam.data.clip_start, cam.data.clip_end = 0.02, 200.0
    if view == "three_quarter_front":
        cam.data.lens = lens or 55
        _aim(cam, Vector((d["x_nose"] + 3.4, 4.6, 1.55)), Vector((0.3, 0.0, 0.52)), Vector((0, 0, 1)))
    elif view == "three_quarter_rear":
        cam.data.lens = lens or 55
        _aim(cam, Vector((d["x_tail"] - 3.6, 4.4, 1.75)), Vector((-0.4, 0.0, 0.55)), Vector((0, 0, 1)))
    elif view == "cockpit":
        e = spec["cockpit"]["eye"]
        side = 1 if spec["cockpit"]["driver_side"] == "left" else -1
        cam.data.lens = lens or 16
        eye = Vector((e["x"], side * abs(e["y"]), e["z"]))
        _aim(cam, eye, eye + Vector((1.0, -side * 0.12, -0.12)), Vector((0, 0, 1)))
    else:
        raise ValueError(view)
    return cam


def camera_from(loc, look, lens):
    cam = bpy.data.objects.get("vg_cam") or _new_cam()
    cam.data.type = "PERSP"
    cam.data.sensor_width = 36.0
    cam.data.sensor_fit = "HORIZONTAL"
    cam.data.lens = lens
    cam.data.shift_x = cam.data.shift_y = 0.0
    _aim(cam, Vector(loc), Vector(look), Vector((0, 0, 1)))
    return cam


def show_only(levels=(0,), collision=False):
    for c in bpy.data.collections:
        if c.name.startswith("LOD"):
            c.hide_render = int(c.name[3:]) not in levels
        elif c.name == "COLLISION":
            c.hide_render = not collision
    for o in bpy.data.objects:
        if o.name.startswith("_"):
            o.hide_render = True


def studio(spec):
    """Ground, sun, sky-ish world. Idempotent."""
    sc = bpy.context.scene
    world = bpy.data.worlds.get("vg_world") or bpy.data.worlds.new("vg_world")
    sc.world = world
    world.use_nodes = True
    nt = world.node_tree
    bg = next(n for n in nt.nodes if n.type == "BACKGROUND")
    if not any(n.type == "TEX_SKY" for n in nt.nodes):
        try:
            sky = nt.nodes.new("ShaderNodeTexSky")
            for k, v in (("sky_type", "NISHITA"), ("sun_elevation", math.radians(35)), ("sun_rotation", math.radians(150)), ("altitude", 100.0)):
                if hasattr(sky, k):
                    try:
                        setattr(sky, k, v)
                    except TypeError:
                        pass
            nt.links.new(sky.outputs["Color"], bg.inputs["Color"])
            bg.inputs["Strength"].default_value = 0.35
        except RuntimeError:
            bg.inputs["Color"].default_value = (0.55, 0.62, 0.72, 1.0)
            bg.inputs["Strength"].default_value = 0.8
    if bpy.data.objects.get("_ground") is None:
        me = bpy.data.meshes.new("_ground")
        s = 60.0
        me.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)])
        g = bpy.data.objects.new("_ground", me)
        sc.collection.objects.link(g)
        m = bpy.data.materials.new("_ground")
        m.use_nodes = True
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value = (0.16, 0.16, 0.17, 1)
        b.inputs["Roughness"].default_value = 0.75
        me.materials.append(m)
    if bpy.data.objects.get("_sun") is None:
        sun = bpy.data.objects.new("_sun", bpy.data.lights.new("_sun", "SUN"))
        sun.data.energy = 3.5
        sun.data.angle = math.radians(2.0)
        sun.rotation_euler = (math.radians(50), 0, math.radians(140))
        sc.collection.objects.link(sun)
    if bpy.data.objects.get("_fill") is None:
        fill = bpy.data.objects.new("_fill", bpy.data.lights.new("_fill", "AREA"))
        fill.data.energy = 900
        fill.data.size = 8.0
        fill.location = (2.0, -6.0, 5.0)
        _aim(fill, fill.location, Vector((0, 0, 0.5)), Vector((0, 0, 1)))
        sc.collection.objects.link(fill)


def beauty_settings(samples, size):
    sc = bpy.context.scene
    sc.render.engine = "BLENDER_EEVEE"
    ee = sc.eevee
    for k, v in (("taa_render_samples", samples), ("use_raytracing", True), ("use_shadows", True), ("use_gtao", True)):
        if hasattr(ee, k):
            setattr(ee, k, v)
    sc.render.resolution_x, sc.render.resolution_y = size
    sc.render.resolution_percentage = 100
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"
    try:
        sc.view_settings.view_transform = "AgX"
        sc.view_settings.look = "AgX - Punchy"
    except TypeError:
        pass
    for o in ("_ground", "_sun", "_fill"):
        ob = bpy.data.objects.get(o)
        if ob:
            ob.hide_render = False


def silhouette_settings(size):
    sc = bpy.context.scene
    sc.render.engine = "BLENDER_WORKBENCH"
    sh = sc.display.shading
    sh.light = "FLAT"
    sh.color_type = "SINGLE"
    sh.single_color = (1, 1, 1)
    sh.show_object_outline = False
    sh.show_shadows = False
    sh.show_cavity = False
    sc.display.render_aa = "OFF"
    sc.render.resolution_x, sc.render.resolution_y = size
    sc.render.resolution_percentage = 100
    sc.render.film_transparent = True
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGBA"
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.look = "None"
    for o in ("_ground", "_sun", "_fill"):
        ob = bpy.data.objects.get(o)
        if ob:
            ob.hide_render = True


def render_to(path):
    sc = bpy.context.scene
    sc.camera = bpy.data.objects["vg_cam"]
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    return path


def load_mask(path, threshold=0.5):
    """Binary mask from a silhouette or reference image (row 0 = top)."""
    img = bpy.data.images.load(path, check_existing=False)
    w, h = img.size
    px = np.empty(w * h * 4, np.float32)
    img.pixels.foreach_get(px)
    px = px.reshape(h, w, 4)[::-1]
    bpy.data.images.remove(img)
    return px


def contact_sheet(paths, out, cols=3, thumb_w=640):
    tiles = []
    for p in paths:
        px = load_mask(p)[..., :3]
        h, w = px.shape[:2]
        step = max(1, int(math.ceil(w / thumb_w)))
        tiles.append(px[::step, ::step])
    if not tiles:
        return None
    tw = max(t.shape[1] for t in tiles)
    th = max(t.shape[0] for t in tiles)
    rows = int(math.ceil(len(tiles) / cols))
    sheet = np.full((rows * th, cols * tw, 3), 0.08, np.float32)
    for i, t in enumerate(tiles):
        r, c = divmod(i, cols)
        sheet[r * th:r * th + t.shape[0], c * tw:c * tw + t.shape[1]] = t
    save_rgb(sheet, out)
    return out


def save_rgb(arr, path, alpha=None):
    """Save (h, w, 3) float (row 0 = top) as PNG via a Blender image."""
    h, w = arr.shape[:2]
    img = bpy.data.images.new("_tmp_save", w, h, alpha=True)
    rgba = np.ones((h, w, 4), np.float32)
    rgba[..., :3] = arr
    if alpha is not None:
        rgba[..., 3] = alpha
    img.pixels.foreach_set(rgba[::-1].reshape(-1))
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    return path


def render_views(spec, out_dir, views, beauty=True, silhouettes=True, levels=(0,), sil_width=1024):
    """Render `views`; returns {view: {"beauty": path, "silhouette": {level: path}, "frame": ...}}."""
    q = spec["quality"]["active"]
    os.makedirs(out_dir, exist_ok=True)
    studio(spec)
    res = {}
    for v in views:
        rec = {}
        if beauty:
            show_only((0,))
            beauty_settings(q["render_samples"], q["render_size"])
            if v in ORTHO:
                fr = default_frame(spec, v)
                cam, size = ortho_camera(v, fr, q["render_size"][0])
                bpy.context.scene.render.resolution_x, bpy.context.scene.render.resolution_y = size
            else:
                persp_camera(spec, v)
            rec["beauty"] = render_to(os.path.join(out_dir, f"{v}.png"))
        if silhouettes and v in ORTHO:
            fr = default_frame(spec, v)
            rec["frame"] = fr
            rec["silhouette"] = {}
            for lvl in levels:
                show_only((lvl,))
                cam, size = ortho_camera(v, fr, sil_width)
                silhouette_settings(size)
                rec["silhouette"][str(lvl)] = render_to(os.path.join(out_dir, f"sil_{v}_lod{lvl}.png"))
        res[v] = rec
    show_only((0,))
    return res
