"""Entry point inside Blender:

    blender -b --factory-startup --python job.py -- <request.json>

The request names a command and its arguments; the result JSON is
written to the request's `result` path with ok / error / traceback.
"""

import json
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import bpy  # noqa: E402
import numpy as np  # noqa: E402

import build  # noqa: E402
import geom  # noqa: E402
import livery  # noqa: E402
import materials  # noqa: E402
import render  # noqa: E402
import uv as uvmod  # noqa: E402


def load_spec(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def paths(workdir):
    p = {k: os.path.join(workdir, v) for k, v in {
        "blend": "build/scene.blend", "manifest": "build/manifest.json", "textures": "build/textures",
        "renders": "renders", "validation": "validation", "export": "export", "refine": "refine"}.items()}
    for k in ("textures", "renders", "validation", "export"):
        os.makedirs(p[k], exist_ok=True)
    os.makedirs(os.path.dirname(p["blend"]), exist_ok=True)
    return p


def open_blend(path):
    if not os.path.exists(path):
        raise FileNotFoundError(f"{path} does not exist: run `vehicle-gen generate` first")
    bpy.ops.wm.open_mainfile(filepath=path)


def save_blend(path):
    bpy.ops.wm.save_as_mainfile(filepath=path, compress=True)


def write_manifest(spec, p):
    m = build.manifest(spec)
    with open(p["manifest"], "w", encoding="utf-8") as f:
        json.dump(m, f, indent=1)
    return m


def unwrap_level(spec, level):
    coll = bpy.data.collections[f"LOD{level}"]
    paint = [o for o in coll.objects if o.type == "MESH" and o.get("vg_component", "").startswith("body_")
             and any(m and m.name == "paint" for m in o.data.materials)]
    stats = uvmod.livery_unwrap(paint, spec)
    rest = [o for o in coll.objects if o.type == "MESH" and o not in paint and "UVMap" not in o.data.uv_layers]
    uvmod.world_unwrap(rest)
    return stats


def apply_livery(spec, mats, p):
    lv = spec["livery"]
    size = spec["quality"]["active"]["texture_size"]
    if lv.get("image"):
        img = bpy.data.images.load(os.path.abspath(lv["image"]), check_existing=False)
        img.name = "livery_" + spec["vehicle"]["id"]
        src = "image"
    else:
        img = materials.save_image("livery_" + spec["vehicle"]["id"], livery.paint(spec, size), p["textures"])
        src = "procedural"
    livery.apply(mats["paint"], img)
    return src


def cmd_generate(a, workdir):
    spec = load_spec(a["spec"])
    p = paths(workdir)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    t0 = time.time()
    mats = materials.build_all(spec, p["textures"], spec["quality"]["active"]["texture_size"])
    report = {}
    build.build_level(spec, 0, mats, report)
    t_build = time.time() - t0
    uv_stats = unwrap_level(spec, 0)
    build.collision(spec, mats)
    src = apply_livery(spec, mats, p)
    paint = [o for o in bpy.data.collections["LOD0"].objects if o.get("vg_uv_layout") == "stable_v1"]
    tpl = materials.save_image("livery_template", livery.template(spec, 2048, paint), os.path.join(workdir, "export"))
    tpl.use_fake_user = False
    bpy.data.images.remove(tpl)
    with open(os.path.join(workdir, "export", "livery_layout.json"), "w", encoding="utf-8") as f:
        json.dump({"layout": "stable_v1", "regions": uvmod.REGIONS, "bounds": uvmod.bounds(spec),
                   "views": {"left": "seen from +y, nose to the left", "right": "seen from -y, nose to the right",
                             "top": "seen from above, nose to the right, left side up", "front": "seen from the front",
                             "rear": "seen from behind", "bottom": "seen from below"},
                   "texture": "base colour of material 'paint', texcoord 0"}, f, indent=1)
    for k, v in report.get("hardpoints", {}).items():
        bpy.data.objects[spec["vehicle"]["id"]][f"vg_hardpoints_{k}"] = json.dumps(v)
    save_blend(p["blend"])
    m = write_manifest(spec, p)
    return {"blend": p["blend"], "manifest": p["manifest"], "build_seconds": round(t_build, 2), "uv_regions": uv_stats,
            "livery": src, "triangles_per_level": m["triangles_per_level"], "components": sum(1 for c in m["components"] if c["type"] == "MESH"),
            "hardpoints": report.get("hardpoints", {})}


def cmd_lods(a, workdir):
    spec = load_spec(a["spec"])
    p = paths(workdir)
    open_blend(p["blend"])
    mats = {m.name: m for m in bpy.data.materials}
    out = {}
    for l in spec["lods"]:
        lvl = l["level"]
        if lvl == 0:
            continue
        coll = bpy.data.collections.get(f"LOD{lvl}")
        if coll is not None:
            for o in list(coll.objects):
                bpy.data.objects.remove(o)
        build.build_level(spec, lvl, mats, {})
        unwrap_level(spec, lvl)
        objs = [o for o in bpy.data.collections[f"LOD{lvl}"].objects if o.type == "MESH"]
        n = sum(geom.tri_count(o) for o in objs)
        cap = l.get("max_triangles")
        lod0 = sum(geom.tri_count(o) for o in bpy.data.collections["LOD0"].objects if o.type == "MESH")
        target = min(cap or n, int(l["ratio"] * lod0))
        procedural = n
        decimated = False
        for _ in range(4):
            if n <= target:
                break
            # Collapse the bigger meshes; small pieces keep their shape.
            big = [o for o in objs if geom.tri_count(o) > 120]
            fixed = n - sum(geom.tri_count(o) for o in big)
            ratio = max(0.05, (target - fixed) / max(1, n - fixed) * 0.97)
            for o in big:
                m = o.modifiers.new("dec", "DECIMATE")
                m.ratio = ratio
                m.use_collapse_triangulate = True
                geom.bake_modifiers(o)
            n = sum(geom.tri_count(o) for o in objs)
            decimated = True
        for o in objs:
            geom.drop_loose(o)
        out[f"LOD{lvl}"] = {"triangles": n, "procedural_triangles": procedural, "target": target, "meshes": len(objs),
                            "decimated": decimated, "budget": cap}
    save_blend(p["blend"])
    m = write_manifest(spec, p)
    out["LOD0"] = {"triangles": m["triangles_per_level"].get("0")}
    return {"levels": out, "triangles_per_level": m["triangles_per_level"]}


def cmd_render(a, workdir):
    spec = load_spec(a["spec"])
    p = paths(workdir)
    open_blend(p["blend"])
    views = a.get("views") or list(render.ALL)
    levels = [int(l) for l in a.get("levels", [0])]
    levels = [l for l in levels if f"LOD{l}" in bpy.data.collections]
    res = render.render_views(spec, p["renders"], views, beauty=a.get("beauty", True), silhouettes=True, levels=levels)
    beauty = [r["beauty"] for r in res.values() if "beauty" in r]
    sheet = render.contact_sheet(beauty, os.path.join(p["renders"], "contact_sheet.png")) if beauty else None
    with open(os.path.join(p["renders"], "views.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    return {"views": res, "contact_sheet": sheet}


def lod_continuity(spec, p, findings):
    """Silhouette IoU of each level against LOD0 from the side, front and
    top, rendered now in the same frames."""
    import compare
    import validate
    mins = spec["validation"]["lod_min_silhouette_iou"]
    out = {}
    levels = validate.levels()
    if len(levels) < 2:
        return out
    tmp = os.path.join(p["validation"], "lod_sil")
    os.makedirs(tmp, exist_ok=True)
    res = render.render_views(spec, tmp, ["left", "front", "top"], beauty=False, silhouettes=True, levels=levels, sil_width=800)
    for v, r in res.items():
        base = compare.silhouette(r["silhouette"]["0"])
        for lvl in levels[1:]:
            m = compare.metrics(base, compare.silhouette(r["silhouette"][str(lvl)]))
            out.setdefault(str(lvl), {})[v] = round(m["iou"], 4)
            need = mins[lvl] if lvl < len(mins) else mins[-1]
            sev = "error" if m["iou"] < need else "info"
            findings.add("R005", sev, "rendering", f"LOD{lvl} {v} silhouette IoU vs LOD0 {m['iou']:.4f} (minimum {need})", f"LOD{lvl}",
                         round(m["iou"], 4), need, None if sev == "info" else "raise this level's ratio or keep detail tags at this level")
    findings.ran("R005", "LOD silhouette continuity")
    # Mirror symmetry of the model itself: left vs right side views.
    res = render.render_views(spec, tmp, ["left", "right"], beauty=False, silhouettes=True, levels=[0], sil_width=800)
    L = compare.silhouette(res["left"]["silhouette"]["0"])
    R = compare.silhouette(res["right"]["silhouette"]["0"])[:, ::-1]
    iou = compare.metrics(L, R)["iou"]
    findings.ran("R001", "left/right silhouette symmetry")
    findings.add("R001", "error" if iou < 0.985 else "info", "rendering", f"left vs mirrored right silhouette IoU {iou:.4f}", None, round(iou, 4), 0.985)
    return out


def artifact_check(spec, p, findings):
    """Beauty renders: missing-texture magenta and blown or black
    regions inside the car's silhouette."""
    findings.ran("R003", "render artifacts")
    vj = os.path.join(p["renders"], "views.json")
    if not os.path.exists(vj):
        findings.add("R003", "warning", "rendering", "no beauty renders to inspect: run `vehicle-gen render` before validate", None)
        return
    with open(vj, encoding="utf-8") as f:
        views = json.load(f)
    for v, r in views.items():
        if "beauty" not in r or not os.path.exists(r["beauty"]):
            continue
        px = render.load_mask(r["beauty"])[..., :3]
        mag = np.mean((px[..., 0] > 0.8) & (px[..., 1] < 0.2) & (px[..., 2] > 0.8))
        nan = np.mean(~np.isfinite(px))
        if mag > 0.001:
            findings.add("R003", "error", "rendering", f"{v}: {mag:.2%} magenta pixels (missing texture)", v, float(mag), 0.0)
        if nan > 0:
            findings.add("R003", "error", "rendering", f"{v}: non-finite pixels", v)
        flat = float(np.std(px))
        if flat < 0.01:
            findings.add("R003", "error", "rendering", f"{v}: render is flat (std {flat:.4f}): nothing drawn?", v, flat)


def cmd_validate(a, workdir):
    import validate
    spec = load_spec(a["spec"])
    p = paths(workdir)
    open_blend(p["blend"])
    with open(p["manifest"], encoding="utf-8") as f:
        manifest = json.load(f)
    F = validate.run_all(spec, workdir, manifest)
    lod = lod_continuity(spec, p, F)
    artifact_check(spec, p, F)
    return {"findings": F.items, "checks": F.checks, "lod_iou": lod}


def cmd_export(a, workdir):
    import export
    spec = load_spec(a["spec"])
    p = paths(workdir)
    vid = spec["vehicle"]["id"]
    profiles = a.get("profiles") or spec["export"]["profiles"]
    files, problems = {}, {}
    plan = []
    open_blend(p["blend"])
    levels = sorted(int(c.name[3:]) for c in bpy.data.collections if c.name.startswith("LOD") and c.name[3:].isdigit())
    if "gltf" in profiles:
        for lvl in levels:
            plan.append(("gltf", lvl, os.path.join(p["export"], f"{vid}_lod{lvl}.glb")))
        plan.append(("collision", None, os.path.join(p["export"], f"{vid}_collision.glb")))
    if "apex" in profiles:
        plan.append(("apex", None, os.path.join(p["export"], f"{vid}.apex.glb")))
    expected = {}
    for kind, lvl, path in plan:
        open_blend(p["blend"])
        if kind == "gltf":
            expected[path] = (export.export_level(spec, lvl, path), "gltf")
        elif kind == "collision":
            expected[path] = (export.export_collision(spec, path), "gltf")
        else:
            expected[path] = (export.export_apex(spec, path), "vehicle")
    for path, (exp, axes) in expected.items():
        got = export.reimport(path)
        probs = export.compare(exp, got, axes)
        name = os.path.basename(path)
        files[name] = {"path": path, "bytes": os.path.getsize(path), "triangles": got["triangles"], "meshes": len(got["meshes"]),
                       "materials": got["materials"], "images": got["images"], "bbox": got.get("bbox"), "x_cg": exp.get("x_cg")}
        if probs:
            problems[name] = probs
    # Hierarchy stability: each LOD file's mesh names are a subset of LOD0's.
    lod_names = {n: set(export.reimport(f["path"])["nodes"]) for n, f in files.items() if "_lod" in n}
    if lod_names:
        base = lod_names.get(f"{vid}_lod0.glb", set())
        for n, s in lod_names.items():
            extra = sorted(s - base)
            if extra:
                problems.setdefault(n, []).append(f"nodes not in LOD0: {extra[:8]}")
    physics = physics_metadata(spec, p, files)
    with open(os.path.join(p["export"], f"{vid}.physics.json"), "w", encoding="utf-8") as f:
        json.dump(physics, f, indent=1)
    return {"files": files, "problems": problems, "physics": os.path.join(p["export"], f"{vid}.physics.json")}


def physics_metadata(spec, p, files):
    import compare
    d = spec["derived"]
    open_blend(p["blend"])
    root = bpy.data.objects[spec["vehicle"]["id"]]
    hp = {k[len("vg_hardpoints_"):]: json.loads(root[k]) for k in root.keys() if k.startswith("vg_hardpoints_")}
    area = None
    vj = os.path.join(p["renders"], "views.json")
    if os.path.exists(vj):
        with open(vj, encoding="utf-8") as f:
            views = json.load(f)
        fr = views.get("front", {})
        if fr.get("silhouette", {}).get("0"):
            m = compare.silhouette(fr["silhouette"]["0"])
            _, _, ps = compare.frame_grid(fr["frame"], m.shape)
            area = float(m.sum() * ps * ps)
    prov = {pp["path"]: pp for pp in spec["provenance"]}
    phys = spec.get("physics", {})
    return {
        "vehicle": spec["vehicle"], "spec_hash": spec["spec_hash"],
        "frame": "x forward, y left, z up, metres; origin on the ground at mid wheelbase (the apex profile moves it under the CG)",
        "derived_from_geometry_only": ["wheel centres", "frontal_area_m2 (front silhouette, wheels and wing included)"],
        "not_derived_from_geometry": "mass, CG, inertia, aerodynamic coefficients: placeholders from the spec, never from the shape",
        "wheels": {k: {"center": w["center"], "radius": w["radius"], "width": w["width"]} for k, w in d["wheels"].items()},
        "wheelbase": spec["dimensions"]["wheelbase"], "track_front": spec["dimensions"]["track_front"], "track_rear": spec["dimensions"]["track_rear"],
        "suspension_hardpoints": {"values": hp, "source": "inferred", "note": "placed from wheel size and track for the visual model, not measured"},
        "eye": [spec["cockpit"]["eye"]["x"], (1 if spec["cockpit"]["driver_side"] == "left" else -1) * abs(spec["cockpit"]["eye"]["y"]), spec["cockpit"]["eye"]["z"]],
        "mass_kg": {"value": phys.get("mass_kg"), **{k: v for k, v in prov.get("/physics/mass_kg", {}).items() if k in ("source", "note")}},
        "cg_height": {"value": phys.get("cg_height"), **{k: v for k, v in prov.get("/physics/cg_height", {}).items() if k in ("source", "note")}},
        "weight_distribution_front": {"value": phys.get("weight_distribution_front"), **{k: v for k, v in prov.get("/physics/weight_distribution_front", {}).items() if k in ("source", "note")}},
        "frontal_area_m2": {"value": area, "source": "measured on the model's front silhouette", "note": "geometric area, not CdA"},
        "collision_file": next((f["path"] for n, f in files.items() if "collision" in n), None),
    }


def cmd_compare(a, workdir):
    """Compare reference images with the model's silhouettes in matching
    views. a: references [{path, view, kind, frame?, mask?, background?, camera?}], out_dir."""
    import compare
    spec = load_spec(a["spec"])
    p = paths(workdir)
    open_blend(p["blend"])
    out_dir = a.get("out_dir") or os.path.join(p["validation"], "references")
    os.makedirs(out_dir, exist_ok=True)
    results = []
    for i, ref in enumerate(a["references"]):
        view = ref["view"]
        tag = f"{i:02d}_{view}"
        mask_src = ref.get("mask") or ref["path"]
        rmask = compare.reference_mask(mask_src, ref.get("background", "auto"))
        rec = {"reference": ref["path"], "view": view, "kind": ref.get("kind", "orthographic")}
        render.show_only((0,))
        if view in render.ORTHO:
            frame = render.default_frame(spec, view)
            if ref.get("frame"):
                frame = ref["frame"]
            cam, size = render.ortho_camera(view, frame, a.get("width", 1024))
            render.silhouette_settings(size)
            sil = render.render_to(os.path.join(out_dir, f"{tag}_model.png"))
            model = compare.silhouette(sil)
            if ref.get("frame"):
                aligned = compare.resample_to(rmask, ref["frame"], frame, model.shape)
                rec["alignment"] = {"method": "reference frame (metres)"}
            else:
                aligned, al = compare.auto_align(rmask, model)
                rec["alignment"] = al
            rec["metrics"] = compare.metrics(aligned, model)
            prof, ps = compare.profiles(view, aligned, model, frame)
            rec["profiles"] = prof
            rec["pixel_size_m"] = ps
            rec["frame"] = frame
        else:
            cam_spec = ref.get("camera")
            if not cam_spec:
                rec["error"] = "a photo needs a camera (from `vehicle-gen calibrate`) to be compared"
                results.append(rec)
                continue
            cam = render.camera_from(cam_spec["location"], cam_spec["look_at"], cam_spec["lens_mm"])
            h, w = rmask.shape
            render.silhouette_settings((w, h))
            sil = render.render_to(os.path.join(out_dir, f"{tag}_model.png"))
            model = compare.silhouette(sil)
            rec["alignment"] = {"method": "calibrated camera"}
            rec["metrics"] = compare.metrics(rmask, model)
            aligned = rmask
        rec["diff"] = compare.diff_image(aligned, model, os.path.join(out_dir, f"{tag}_diff.png"))
        rec["model_silhouette"] = sil
        results.append(rec)
    return {"comparisons": results}


def cmd_calibrate(a, workdir):
    """Camera from landmarks: a: {landmarks: {name: [x, y, z]}, pixels: {name: [u, v]}, size: [w, h]}."""
    import compare
    names = [n for n in a["pixels"] if n in a["landmarks"]]
    W = [a["landmarks"][n] for n in names]
    I = [a["pixels"][n] for n in names]
    P = compare.dlt(W, I)
    K, R, C = compare.decompose(P)
    err = compare.reprojection(P, W, I)
    cam = compare.camera_params(K, R, C, a["size"])
    look = (np.array(cam["location"]) + np.array(cam["forward"]) * 5.0).tolist()
    return {"used": names, "reprojection_rms_px": err, "camera": {"location": cam["location"], "look_at": look, "lens_mm": cam["lens_mm"],
            "shift_x": cam["shift_x"], "shift_y": cam["shift_y"]}, "K": K.tolist(), "skew": cam["skew"], "aspect": cam["aspect"]}


def cmd_project(a, workdir):
    """Project world points through a camera (for synthetic tests)."""
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Vector
    bpy.ops.wm.read_factory_settings(use_empty=True)
    cam = render.camera_from(a["camera"]["location"], a["camera"]["look_at"], a["camera"]["lens_mm"])
    sc = bpy.context.scene
    sc.render.resolution_x, sc.render.resolution_y = a["size"]
    out = {}
    for n, pnt in a["points"].items():
        co = world_to_camera_view(sc, cam, Vector(pnt))
        out[n] = [co.x * a["size"][0], (1 - co.y) * a["size"][1]]
    return {"pixels": out}


def cmd_livery(a, workdir):
    spec = load_spec(a["spec"])
    p = paths(workdir)
    open_blend(p["blend"])
    mats = {m.name: m for m in bpy.data.materials}
    before = {o.name: geom.mesh_hash(o) for o in bpy.data.objects if o.type == "MESH"}
    src = apply_livery(spec, mats, p)
    after = {o.name: geom.mesh_hash(o) for o in bpy.data.objects if o.type == "MESH"}
    save_blend(p["blend"])
    return {"livery": src, "hashes_before": before, "hashes_after": after}


COMMANDS = {"generate": cmd_generate, "lods": cmd_lods, "render": cmd_render, "validate": cmd_validate, "export": cmd_export,
            "compare": cmd_compare, "calibrate": cmd_calibrate, "project": cmd_project, "livery": cmd_livery}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    with open(argv[0], encoding="utf-8") as f:
        req = json.load(f)
    out = {"ok": False, "command": req["command"]}
    t0 = time.time()
    try:
        res = COMMANDS[req["command"]](req["args"], req["workdir"])
        out.update(res)
        out["ok"] = True
    except Exception as e:
        out["error"] = f"{type(e).__name__}: {e}"
        out["traceback"] = traceback.format_exc()
        print(out["traceback"], file=sys.stderr)
    out["seconds"] = round(time.time() - t0, 2)
    with open(req["result"], "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


main()
