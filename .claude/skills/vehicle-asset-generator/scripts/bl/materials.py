"""PBR materials (Principled BSDF, glTF metallic-roughness compatible) and
the procedural textures they use (numpy, saved as PNG under
build/textures so the export embeds them).

Material names are the spec's keys (`paint`, `carbon`, `glass`, ...).
Only nodes the glTF exporter understands are used: an image into Base
Color, a Normal Map node, scalar factors.
"""

import math
import os

import bpy
import numpy as np

# Which material keys the generator needs; the spec supplies values.
REQUIRED = ["paint", "carbon", "glass", "tire", "rim", "brake_disc", "caliper", "suspension", "interior",
            "cage", "wheel_well", "grille", "headlight", "light_housing", "taillight", "mirror", "seat", "display", "exhaust"]


def save_image(name, rgba, tex_dir, colorspace="sRGB"):
    """numpy (h, w, 4) float 0..1, row 0 at the bottom (Blender's order),
    as a PNG-backed Blender image."""
    h, w = rgba.shape[:2]
    img = bpy.data.images.get(name)
    if img is not None:
        bpy.data.images.remove(img)
    img = bpy.data.images.new(name, w, h, alpha=True)
    img.colorspace_settings.name = colorspace
    img.pixels.foreach_set(np.ascontiguousarray(rgba, np.float32).reshape(-1))
    os.makedirs(tex_dir, exist_ok=True)
    path = os.path.join(tex_dir, f"{name}.png")
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()
    img.source = "FILE"
    img.filepath = path
    img.reload()
    img.colorspace_settings.name = colorspace
    return img


def height_to_normal(height, strength):
    """Tangent-space normal map (+y up the image) from a height field."""
    gy, gx = np.gradient(height)
    nx, ny = -gx * strength, -gy * strength
    nz = np.ones_like(height)
    n = np.sqrt(nx * nx + ny * ny + nz * nz)
    rgba = np.ones(height.shape + (4,), np.float32)
    rgba[..., 0] = nx / n * 0.5 + 0.5
    rgba[..., 1] = ny / n * 0.5 + 0.5
    rgba[..., 2] = nz / n * 0.5 + 0.5
    return rgba


def carbon_weave(size):
    """2x2 twill: tows alternate over/under; returns (albedo, normal)."""
    tows = 16  # tows across the tile
    y, x = np.mgrid[0:size, 0:size] / size * tows
    ix, iy = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - ix, y - iy
    warp_on_top = ((ix + iy) // 2) % 2 == 0
    # Each tow is a rounded ridge across its width.
    ridge_w = np.sin(np.pi * fx) ** 0.6
    ridge_f = np.sin(np.pi * fy) ** 0.6
    h = np.where(warp_on_top, ridge_w, ridge_f)
    sheen = np.where(warp_on_top, 0.9 + 0.1 * np.cos(np.pi * fy * 2), 0.9 + 0.1 * np.cos(np.pi * fx * 2))
    alb = np.ones((size, size, 4), np.float32)
    base = 0.018 + 0.03 * h * sheen
    alb[..., 0] = base
    alb[..., 1] = base
    alb[..., 2] = base * 1.08
    return alb, height_to_normal(h, 2.5)


def honeycomb(size, cells=24):
    """Hex mesh grille: dark, a raised web around hexagonal holes."""
    y, x = np.mgrid[0:size, 0:size] / size * cells
    # Hex grid distance (axial coordinates).
    q = x * 2 / 3
    r = (-x / 3 + math.sqrt(3) / 3 * y)
    s = -q - r
    rq, rr, rs = np.round(q), np.round(r), np.round(s)
    dq, dr, ds = np.abs(rq - q), np.abs(rr - r), np.abs(rs - s)
    d = np.maximum(np.maximum(dq, dr), ds)
    web = np.clip((d - 0.30) / 0.08, 0, 1)
    alb = np.ones((size, size, 4), np.float32)
    alb[..., :3] = (0.01 + 0.05 * web)[..., None]
    return alb, height_to_normal(web, 4.0)


def _principled(m):
    return next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")


def _set(bsdf, name, value):
    if name in bsdf.inputs:
        bsdf.inputs[name].default_value = value


def make_material(key, props):
    m = bpy.data.materials.get(key) or bpy.data.materials.new(key)
    m.use_nodes = True
    bsdf = _principled(m)
    bc = list(props.get("base_color", [0.5, 0.5, 0.5])) + [1.0]
    _set(bsdf, "Base Color", bc)
    _set(bsdf, "Metallic", float(props.get("metallic", 0.0)))
    _set(bsdf, "Roughness", float(props.get("roughness", 0.5)))
    cc = float(props.get("clearcoat", 0.0))
    _set(bsdf, "Coat Weight", cc)
    if cc > 0:
        _set(bsdf, "Coat Roughness", 0.03)
    tr = float(props.get("transmission", 0.0))
    _set(bsdf, "Transmission Weight", tr)
    if tr > 0:
        _set(bsdf, "IOR", 1.5)
        _set(bsdf, "Alpha", float(props.get("alpha", 0.35)))
        m.use_backface_culling = False
        if hasattr(m, "surface_render_method"):
            m.surface_render_method = "BLENDED"
        elif hasattr(m, "blend_method"):
            m.blend_method = "BLEND"
    em = props.get("emissive")
    if em:
        _set(bsdf, "Emission Color", list(em) + [1.0])
        _set(bsdf, "Emission Strength", float(props.get("emissive_strength", 1.0)))
    # Opaque pieces are closed or seen from one side: cull back faces
    # (glTF doubleSided = false). Glass stays two-sided.
    m.use_backface_culling = tr <= 0
    m.diffuse_color = bc
    m["vg_key"] = key
    return m


def add_image(m, img, socket="Base Color", normal_strength=None, uv="UVMap"):
    """Wire an image into the material's Principled BSDF."""
    nt = m.node_tree
    bsdf = _principled(m)
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = img
    tex.location = (-600, 200 if socket == "Base Color" else -200)
    uvn = nt.nodes.new("ShaderNodeUVMap")
    uvn.uv_map = uv
    uvn.location = (-850, tex.location[1])
    nt.links.new(uvn.outputs["UV"], tex.inputs["Vector"])
    if normal_strength is not None:
        img.colorspace_settings.name = "Non-Color"
        nm = nt.nodes.new("ShaderNodeNormalMap")
        nm.inputs["Strength"].default_value = normal_strength
        nm.uv_map = uv
        nm.location = (-300, -200)
        nt.links.new(tex.outputs["Color"], nm.inputs["Color"])
        nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    else:
        nt.links.new(tex.outputs["Color"], bsdf.inputs[socket])
    return tex


def build_all(spec, tex_dir, texture_size):
    """Every material the spec names, with their procedural textures.
    Returns {key: material}."""
    mats = {}
    for key in REQUIRED:
        if key not in spec["materials"]:
            raise ValueError(f"spec has no material {key!r}")
    for key, props in spec["materials"].items():
        mats[key] = make_material(key, props)
    ts = min(texture_size, 1024)
    alb, nrm = carbon_weave(ts)
    add_image(mats["carbon"], save_image("carbon_albedo", alb, tex_dir))
    add_image(mats["carbon"], save_image("carbon_normal", nrm, tex_dir, "Non-Color"), normal_strength=0.6)
    alb, nrm = honeycomb(ts)
    add_image(mats["grille"], save_image("grille_albedo", alb, tex_dir))
    add_image(mats["grille"], save_image("grille_normal", nrm, tex_dir, "Non-Color"), normal_strength=1.0)
    return mats
