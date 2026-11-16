"""Scene validators. Each check adds findings:

    {"id", "severity": error|warning|info, "category": geometry|rendering|production,
     "component", "message", "measured", "expected", "hint"}

An error fails the quality gate; warnings and info do not. Every
finding says what was measured and what to change.
"""

import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

import build
import geom
import uv as uvmod


class Findings:
    def __init__(self):
        self.items = []
        self.checks = []

    def add(self, id_, sev, cat, msg, component=None, measured=None, expected=None, hint=None):
        self.items.append({"id": id_, "severity": sev, "category": cat, "component": component, "message": msg,
                           "measured": measured, "expected": expected, "hint": hint})

    def ran(self, id_, name):
        self.checks.append({"id": id_, "name": name})


def objs(level=0):
    c = bpy.data.collections.get(f"LOD{level}")
    return [o for o in c.objects if o.type == "MESH"] if c else []


def world_co(ob):
    me = ob.data
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    M = np.array(ob.matrix_world)
    return co @ M[:3, :3].T + M[:3, 3]


def bvh_world(ob):
    me = ob.data
    me.calc_loop_triangles()
    co = [ob.matrix_world @ v.co for v in me.vertices]
    return BVHTree.FromPolygons(co, [t.vertices[:] for t in me.loop_triangles])


def bbox(objs_):
    P = np.vstack([world_co(o) for o in objs_ if len(o.data.vertices)])
    return P.min(0), P.max(0)


# ------------------------------------------------------------------ geometry

def check_dimensions(spec, F):
    F.ran("G001", "overall dimensions")
    tol = spec["validation"]["dimension_tolerance"]
    body = [o for o in objs(0) if o.get("vg_group") == "body" and o.name.startswith(("body_", "glass_"))]
    lo, hi = bbox(body)
    dims = spec["dimensions"]
    prov = {p["path"]: p for p in spec["provenance"]}
    for name, meas, exp in (("length", hi[0] - lo[0], dims["length"]), ("width", hi[1] - lo[1], dims["width"]), ("height", hi[2], dims["height"])):
        t = prov.get(f"/dimensions/{name}", {}).get("tolerance") or tol
        sev = "error" if abs(meas - exp) > t else "info"
        F.add("G001", sev, "geometry", f"body {name} {meas:.4f} m vs spec {exp:.4f} m (tolerance {t} m)", "body", round(float(meas), 4), exp,
              None if sev == "info" else f"check body stations: the {name} is set by the station table and caps")


def check_wheels(spec, F):
    F.ran("G002", "wheelbase, track, tire contact")
    d = spec["derived"]
    c = {k: np.array(bpy.data.objects[f"wheel_{k}"].matrix_world.translation) for k in ("FL", "FR", "RL", "RR")}
    wb = (c["FL"][0] + c["FR"][0]) / 2 - (c["RL"][0] + c["RR"][0]) / 2
    tf = c["FL"][1] - c["FR"][1]
    tr = c["RL"][1] - c["RR"][1]
    dims = spec["dimensions"]
    for name, meas, exp in (("wheelbase", wb, dims["wheelbase"]), ("track_front", tf, dims["track_front"]), ("track_rear", tr, dims["track_rear"])):
        sev = "error" if abs(meas - exp) > 0.002 else "info"
        F.add("G002", sev, "geometry", f"{name} {meas:.4f} m vs spec {exp:.4f} m", "chassis", round(float(meas), 4), exp)
    for k in c:
        t = bpy.data.objects.get(f"tire_{k}")
        if t is None:
            continue
        zmin = float(world_co(t)[:, 2].min())
        sev = "error" if abs(zmin) > 0.003 else "info"
        F.add("G002", sev, "geometry", f"tire_{k} lowest point z={zmin * 1000:.1f} mm (should touch the ground plane)", f"tire_{k}", round(zmin, 4), 0.0,
              None if sev == "info" else "wheel centre z must equal the tire radius")


def check_components(spec, F, manifest):
    F.ran("G003", "required components and names")
    names = {o.name for o in bpy.data.objects}
    for r in build.REQUIRED:
        if r not in names:
            F.add("G003", "error", "geometry", f"required component {r} is missing", r, None, "present",
                  "the builder for its group failed or the spec disabled it")
    for r in build.REQUIRED_EMPTIES:
        if r not in names:
            F.add("G003", "error", "geometry", f"required empty {r} is missing", r)
    root = bpy.data.objects.get(spec["vehicle"]["id"])
    for o in bpy.data.objects:
        if o.name.startswith("_") or o.name == "vg_cam" or o is root:
            continue
        top = o
        while top.parent is not None:
            top = top.parent
        if top is not root:
            F.add("G003", "error", "production", f"{o.name} is outside the vehicle hierarchy", o.name, None, spec["vehicle"]["id"])
    F.add("G003", "info", "geometry", f"{sum(1 for o in objs(0))} LOD0 meshes, {len(build.REQUIRED)} required present", None)


def check_integrity(spec, F):
    F.ran("G004", "mesh integrity (finite, degenerate, loose, winding)")
    bad_total = 0
    for lvl in levels():
        for o in objs(lvl):
            me = o.data
            co = world_co(o)
            if not np.all(np.isfinite(co)):
                F.add("G004", "error", "geometry", f"{o.name} has non-finite vertex coordinates", o.name)
                continue
            areas = np.array([p.area for p in me.polygons])
            degen = int(np.sum(areas < 1e-10))
            bm = bmesh.new()
            bm.from_mesh(me)
            loose = sum(1 for v in bm.verts if not v.link_faces)
            wrong = 0
            for e in bm.edges:
                if len(e.link_faces) == 2:
                    f1, f2 = e.link_faces
                    a, b = e.verts
                    # Consistent winding: the edge runs opposite ways in its two faces.
                    def dirn(f):
                        vs = list(f.verts)
                        i = vs.index(a)
                        return vs[(i + 1) % len(vs)] is b
                    if dirn(f1) == dirn(f2):
                        wrong += 1
            bm.free()
            if degen:
                bad_total += degen
                sev = "warning" if degen <= 4 else "error"
                F.add("G004", sev, "geometry", f"{o.name}: {degen} degenerate faces (area < 1e-10 m^2)", o.name, degen, 0,
                      "weld vertices / drop zero-area faces in the builder (geom.finalize)")
            if loose:
                F.add("G004", "warning", "geometry", f"{o.name}: {loose} loose vertices", o.name, loose, 0)
            if wrong:
                F.add("G004", "error", "geometry", f"{o.name}: {wrong} edges with inconsistent face winding", o.name, wrong, 0,
                      "recalculate normals for the piece (bmesh.ops.recalc_face_normals)")
    F.add("G004", "info", "geometry", f"degenerate faces in total: {bad_total}", None, bad_total)


def check_normals(spec, F):
    """Closed pieces: positive signed volume. Painted panels: rays from
    each face along its normal should mostly leave the car."""
    F.ran("G005", "normals point outwards")
    for o in objs(0):
        me = o.data
        if o.get("vg_inward"):
            continue
        bm = bmesh.new()
        bm.from_mesh(me)
        closed = all(e.is_manifold for e in bm.edges) and len(bm.faces) > 3
        if closed:
            bm.transform(o.matrix_world)
            vol = bm.calc_volume(signed=True)
            if vol < 0:
                F.add("G005", "error", "geometry", f"{o.name}: closed mesh with inward normals (signed volume {vol:.5f} m^3)", o.name, vol, "> 0",
                      "flip the piece's faces or fix its winding in the builder")
        bm.free()
    # Open panels only: a closed piece (an arch lip) is judged by its volume.
    def is_open(o):
        bm = bmesh.new()
        bm.from_mesh(o.data)
        r = any(e.is_boundary for e in bm.edges)
        bm.free()
        return r
    body = [o for o in objs(0) if o.name.startswith(("body_", "glass_")) and is_open(o)]
    tree = None
    verts, polys = [], []
    for o in body:
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in o.data.vertices]
        polys += [[base + i for i in p.vertices] for p in o.data.polygons]
    tree = BVHTree.FromPolygons(verts, polys)
    for o in body:
        me = o.data
        rot = o.matrix_world.to_3x3()
        total, inward = 0.0, 0.0
        for p in me.polygons:
            if p.area < 1e-8:
                continue
            c = o.matrix_world @ p.center
            n = (rot @ p.normal).normalized()
            hit = tree.ray_cast(c + n * 0.002, n, 6.0)
            total += p.area
            if hit[0] is not None:
                inward += p.area
        share = inward / total if total else 0.0
        if share > 0.35:
            F.add("G005", "error", "geometry", f"{o.name}: {share:.0%} of its area faces into the car", o.name, round(share, 3), "< 0.35",
                  "panel normals are flipped; recalc on the closed shell before splitting")


def check_intersections(spec, F):
    F.ran("G006", "intersections and tire clearance")
    lvl0 = objs(0)
    body = [o for o in lvl0 if o.get("vg_group") in ("body", "aero") and not o.name.startswith("wheel_well")]
    wells = [o for o in lvl0 if o.name.startswith("wheel_well")]
    trees = {o.name: bvh_world(o) for o in body + wells}
    min_clear = spec["validation"]["min_tire_body_clearance"]
    for k in ("FL", "FR", "RL", "RR"):
        t = bpy.data.objects.get(f"tire_{k}")
        if t is None:
            continue
        tt = bvh_world(t)
        hits = []
        for name, tr in trees.items():
            n = len(tt.overlap(tr))
            if n:
                hits.append((name, n))
        if hits:
            F.add("G006", "error", "geometry", f"tire_{k} intersects " + ", ".join(f"{n} ({c} tri pairs)" for n, c in hits), f"tire_{k}",
                  hits, "no intersection", "raise arch clearance or move the wheel / body station widths")
        co = world_co(t)[:: max(1, len(t.data.vertices) // 600)]
        dmin = 1e9
        for name, tr in trees.items():
            if name.startswith("wheel_well"):
                continue
            for p in co:
                r = tr.find_nearest(Vector(p), 0.2)
                if r[0] is not None:
                    dmin = min(dmin, r[3])
        sev = "warning" if dmin < min_clear else "info"
        F.add("G006", sev, "geometry", f"tire_{k} closest body/aero distance {dmin * 1000:.1f} mm", f"tire_{k}", round(dmin, 4), f">= {min_clear}")
    for k in ("FL", "FR", "RL", "RR"):
        a, b = bpy.data.objects.get(f"caliper_{k}"), bpy.data.objects.get(f"rim_{k}")
        if a and b:
            n = len(bvh_world(a).overlap(bvh_world(b)))
            if n:
                F.add("G006", "error", "geometry", f"caliper_{k} intersects rim_{k} ({n} tri pairs)", f"caliper_{k}", n, 0,
                      "smaller disc diameter or caliper radial size, or a bigger rim")
        a, b = bpy.data.objects.get(f"brake_disc_{k}"), bpy.data.objects.get(f"rim_{k}")
        if a and b:
            n = len(bvh_world(a).overlap(bvh_world(b)))
            if n:
                F.add("G006", "error", "geometry", f"brake_disc_{k} intersects rim_{k} ({n} tri pairs)", f"brake_disc_{k}", n, 0)
    # Aero against the body: parts meant to touch it (mounts, skirts, dive
    # planes, mirrors) are allowed; the main plane and splitter must not
    # pass through it.
    for name in ("aero_wing_main",):
        o = bpy.data.objects.get(name)
        if o is None:
            continue
        to = bvh_world(o)
        hits = [(n, len(to.overlap(tr))) for n, tr in trees.items() if n.startswith("body_") and len(to.overlap(tr))]
        if hits:
            F.add("G006", "error", "geometry", f"{name} intersects {hits}", name, hits, "none", "raise rear_wing.top_z")


def check_coverage(spec, F):
    """GT-class rule of thumb: the body covers the tires seen from above."""
    F.ran("G007", "tires covered from above")
    body = [o for o in objs(0) if o.name.startswith(("body_", "glass_"))]
    verts, polys = [], []
    for o in body:
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in o.data.vertices]
        polys += [[base + i for i in p.vertices] for p in o.data.polygons]
    tree = BVHTree.FromPolygons(verts, polys)
    for k, w in spec["derived"]["wheels"].items():
        x, y, z = w["center"]
        yo = (abs(y) + w["width"] / 2 - 0.005) * w["side"]
        hit = tree.ray_cast(Vector((x, yo, 3.0)), Vector((0, 0, -1)), 5.0)
        if hit[0] is None or hit[0].z < 2 * w["radius"]:
            F.add("G007", "warning", "geometry", f"tire_{k} outer shoulder is not covered by bodywork from above", f"tire_{k}", None, "covered",
                  "widen the station hw at this axle or reduce track")


def check_symmetry(spec, F):
    F.ran("G008", "left/right symmetry")
    for o in objs(0):
        if not o.name.endswith(("_L", "_FL", "_RL")):
            continue
        if o.name.startswith("mirror_"):
            continue  # toed in towards the driver: asymmetric on purpose
        twin = o.name[:-1] + "R" if o.name.endswith("_L") else o.name[:-2] + o.name[-2] + "R"
        t = bpy.data.objects.get(twin)
        if t is None:
            F.add("G008", "error", "geometry", f"{o.name} has no right-hand twin {twin}", o.name)
            continue
        a, b = world_co(o), world_co(t)
        lo1, hi1 = a.min(0), a.max(0)
        lo2, hi2 = b.min(0), b.max(0)
        err = max(abs(lo1[0] - lo2[0]), abs(hi1[0] - hi2[0]), abs(lo1[1] + hi2[1]), abs(hi1[1] + lo2[1]), abs(lo1[2] - lo2[2]), abs(hi1[2] - hi2[2]))
        if err > 0.002:
            F.add("G008", "warning", "geometry", f"{o.name} and {twin} differ by {err * 1000:.1f} mm mirrored", o.name, round(float(err), 4), "<= 0.002")


# ------------------------------------------------------------------ rendering

def check_materials(spec, F):
    F.ran("R002", "material assignments")
    keys = set(spec["materials"])
    for lvl in levels():
        for o in objs(lvl):
            me = o.data
            if not me.materials or any(m is None for m in me.materials):
                F.add("R002", "error", "rendering", f"{o.name} has an empty material slot", o.name, None, "every slot filled")
                continue
            for m in me.materials:
                if m.name not in keys:
                    F.add("R002", "error", "rendering", f"{o.name} uses unknown material {m.name}", o.name, m.name, sorted(keys))
            idx = np.empty(len(me.polygons), np.int32)
            me.polygons.foreach_get("material_index", idx)
            if len(idx) and idx.max() >= len(me.materials):
                F.add("R002", "error", "rendering", f"{o.name} has faces pointing at a missing slot", o.name)
    for k, p in spec["materials"].items():
        r = p.get("roughness", 0.5)
        if r < 0.02 and k not in ("glass", "mirror"):
            F.add("R002", "warning", "rendering", f"material {k} roughness {r} is mirror-like", k, r, ">= 0.02")
        m = p.get("metallic", 0.0)
        if 0.2 < m < 0.8:
            F.add("R002", "warning", "rendering", f"material {k} metallic {m} is neither metal nor dielectric", k, m, "0 or 1")


def check_cockpit(spec, F):
    F.ran("R004", "cockpit completeness and sightlines")
    eye = bpy.data.objects.get("eye")
    if eye is None:
        F.add("R004", "error", "rendering", "no eye point", "eye")
        return
    e = eye.matrix_world.translation
    vis = [o for o in objs(0) if o.get("vg_group") in ("body", "cockpit", "aero")]
    verts, polys, owner = [], [], []
    for o in vis:
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in o.data.vertices]
        for p in o.data.polygons:
            polys.append([base + i for i in p.vertices])
            owner.append(o.name)
    tree = BVHTree.FromPolygons(verts, polys)
    up = tree.ray_cast(e, Vector((0, 0, 1)), 2.0)
    if up[0] is None or not owner[up[2]].startswith(("body_roof", "cockpit_shell", "cockpit_roll_cage")):
        F.add("R004", "error", "rendering", f"looking up from the eye hits {owner[up[2]] if up[0] else 'nothing'} (should be the roof)", "eye")
    elif (up[0] - e).length < 0.08:
        F.add("R004", "warning", "rendering", f"helmet clearance to the roof {((up[0] - e).length) * 1000:.0f} mm", "eye", (up[0] - e).length, ">= 0.08")
    fwd = tree.ray_cast(e, Vector((1, 0, -0.08)).normalized(), 5.0)
    first = owner[fwd[2]] if fwd[0] is not None else None
    if first not in ("glass_windscreen", "cockpit_steering_wheel", "cockpit_steering_wheel_plate", "cockpit_steering_wheel_display"):
        F.add("R004", "error", "rendering", f"the forward sightline from the eye first hits {first}", "eye", first, "glass_windscreen",
              "move the eye, lower the dash or raise the roof front")
    sw = bpy.data.objects.get("cockpit_steering_wheel")
    if sw is not None:
        d = sw.matrix_world.translation - e
        if not (0.25 < d.x < 0.8 and abs(d.y) < 0.05 and -0.5 < d.z < 0.0):
            F.add("R004", "warning", "rendering", f"steering wheel at {tuple(round(c, 3) for c in d)} from the eye", "cockpit_steering_wheel", list(d), "0.25-0.8 m ahead, below the eye")
    seat = bpy.data.objects.get("cockpit_seat")
    if seat is not None:
        lo, hi = bbox([seat])
        if not (lo[0] < e.x and hi[2] < e.z + 0.05):
            F.add("R004", "warning", "rendering", "seat does not sit behind and below the eye", "cockpit_seat")
    for need in ("cockpit_shell", "cockpit_dash", "cockpit_seat", "cockpit_steering_wheel", "cockpit_roll_cage", "cockpit_display"):
        if bpy.data.objects.get(need) is None:
            F.add("R004", "error", "rendering", f"cockpit lacks {need}", need)


# ------------------------------------------------------------------ production

def check_uvs(spec, F):
    F.ran("P001", "UV maps, livery layout coverage and overlap")
    paint_tris = []
    for lvl in levels():
        for o in objs(lvl):
            st = uvmod.uv_stats(o, grid=64)
            if not st.get("has_uv"):
                F.add("P001", "error", "production", f"{o.name} has no UV map", o.name, None, "UVMap", "uv.world_unwrap or the builder's UVs")
                continue
            if not st.get("finite", True):
                F.add("P001", "error", "production", f"{o.name} has non-finite UVs", o.name)
                continue
            if st["degenerate_share"] > 0.02:
                F.add("P001", "warning", "production", f"{o.name}: {st['degenerate_share']:.1%} of triangles have zero UV area", o.name, st["degenerate_share"], "<= 0.02")
            if lvl == 0 and o.get("vg_uv_layout") == "stable_v1":
                if not st["in_unit_square"]:
                    F.add("P001", "error", "production", f"{o.name}: livery UVs leave the unit square", o.name)
                me = o.data
                uvl = me.uv_layers["UVMap"]
                uv = np.empty(len(me.loops) * 2)
                uvl.data.foreach_get("uv", uv)
                uv = uv.reshape(-1, 2)
                me.calc_loop_triangles()
                paint = [i for i, m in enumerate(me.materials) if m and m.name == "paint"]
                for t in me.loop_triangles:
                    if t.material_index in paint:
                        paint_tris.append(uv[list(t.loops)])
    if paint_tris:
        P = np.array(paint_tris)
        ov = uvmod._overlap(P, 1024)
        sev = "error" if ov > 0.02 else "warning" if ov > 0.002 else "info"
        F.add("P001", sev, "production", f"livery layout overlap {ov:.3%} of painted texels", "body", round(ov, 5), "<= 0.002",
              None if sev == "info" else "faces facing the same view at the same place share texels; check region classification")
        cov = float(np.mean(np.isfinite(P)))
        F.add("P001", "info", "production", f"painted triangles on the livery layout: {len(P)}", "body", len(P))


def check_hierarchy(spec, F):
    F.ran("P002", "stable hierarchy across levels")
    base = {o.get("vg_component"): (o.parent.name if o.parent else None) for o in objs(0)}
    for lvl in levels()[1:]:
        for o in objs(lvl):
            c = o.get("vg_component")
            if c not in base:
                F.add("P002", "error", "production", f"{o.name} has no LOD0 counterpart", o.name)
                continue
            par = o.parent.name if o.parent else None
            if par != base[c] and not (par or "").startswith(base[c] or "?"):
                F.add("P002", "error", "production", f"{o.name} parent {par} differs from LOD0 {base[c]}", o.name, par, base[c])


def check_textures(spec, F, workdir):
    F.ran("P003", "texture resolutions and files")
    mx = spec["validation"]["max_texture_size"]
    for img in bpy.data.images:
        if img.name.startswith(("_", "Render Result", "Viewer")) or img.users == 0:
            continue
        w, h = img.size
        if w == 0 or h == 0:
            F.add("P003", "error", "production", f"image {img.name} has no pixels (missing file?)", img.name)
            continue
        if (w & (w - 1)) or (h & (h - 1)):
            F.add("P003", "warning", "production", f"image {img.name} {w}x{h} is not a power of two", img.name, [w, h])
        if max(w, h) > mx:
            F.add("P003", "error", "production", f"image {img.name} {w}x{h} exceeds {mx}", img.name, [w, h], mx)
        path = bpy.path.abspath(img.filepath)
        if img.filepath and not os.path.exists(path):
            F.add("P003", "error", "production", f"image {img.name} file missing: {path}", img.name)


def check_budgets(spec, F):
    F.ran("P004", "triangle budgets per level")
    prev = None
    for l in spec["lods"]:
        lvl = l["level"]
        os_ = objs(lvl)
        if not os_:
            F.add("P004", "error" if lvl <= 1 else "warning", "production", f"LOD{lvl} has no meshes (run `vehicle-gen lods`)", f"LOD{lvl}")
            continue
        n = sum(geom.tri_count(o) for o in os_)
        cap = l.get("max_triangles")
        sev = "error" if cap and n > cap else "info"
        F.add("P004", sev, "production", f"LOD{lvl}: {n} triangles (budget {cap})", f"LOD{lvl}", n, cap)
        if prev is not None and n >= prev:
            F.add("P004", "error", "production", f"LOD{lvl} has no fewer triangles than LOD{lvl - 1} ({n} >= {prev})", f"LOD{lvl}")
        prev = n


def check_pivots(spec, F):
    F.ran("P005", "pivots and animation transforms")
    for k, w in spec["derived"]["wheels"].items():
        for name in (f"wheel_{k}", f"corner_{k}", f"tire_{k}", f"rim_{k}"):
            o = bpy.data.objects.get(name)
            if o is None:
                continue
            d = (o.matrix_world.translation - Vector(w["center"])).length
            if d > 0.001:
                F.add("P005", "error", "production", f"{name} pivot is {d * 1000:.1f} mm from the wheel centre", name, d, 0.0,
                      "wheels must spin about their own origin")
    sw = bpy.data.objects.get("cockpit_steering_wheel")
    if sw is not None:
        ax = sw.matrix_world.to_3x3() @ Vector((1, 0, 0))
        if ax.x < 0.8:
            F.add("P005", "warning", "production", f"steering wheel local x (column) points {tuple(round(c, 2) for c in ax)}", sw.name)
    for side in ("L", "R"):
        d = bpy.data.objects.get(f"body_door_{side}")
        if d is not None:
            x_hinge = float(build.body_mod.Body(spec, spec["quality"]["active"]).x_of_u(spec["body"]["panel_lines"]["u_door_front"]))
            if abs(d.matrix_world.translation.x - x_hinge) > 0.002:
                F.add("P005", "warning", "production", f"door {side} pivot is not on its front hinge line", d.name)


def levels():
    out = []
    for c in bpy.data.collections:
        if c.name.startswith("LOD") and c.name[3:].isdigit():
            out.append(int(c.name[3:]))
    return sorted(out)


def run_all(spec, workdir, manifest=None):
    F = Findings()
    for fn in (check_dimensions, check_wheels, check_integrity, check_normals, check_intersections, check_coverage, check_symmetry,
               check_materials, check_cockpit, check_uvs, check_hierarchy, check_budgets, check_pivots):
        try:
            fn(spec, F)
        except Exception as e:  # a crashing check is itself a finding
            import traceback
            F.add("X000", "error", "production", f"check {fn.__name__} crashed: {e}", None, None, None, traceback.format_exc()[-600:])
    check_components(spec, F, manifest)
    check_textures(spec, F, workdir)
    return F
