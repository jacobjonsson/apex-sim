"""Assemble a vehicle in the Blender scene from a resolved spec.

Hierarchy (empties in capitals are groups):

    <vehicle id>
      body      body panels, glass, wheel wells, lights, intakes, vents, mirrors
      aero      splitter, dive planes, diffuser + strakes, skirts, wing
      cockpit   shell, dash, display, seat, cage, pedals, steering wheel, eye
      chassis   corner_XX -> upright, caliper, wheel_XX -> tire, rim, disc
                suspension arms per corner
      collision convex hulls and wheel cylinders (not visual)

Level of detail n > 0 is the same car built procedurally at a coarser
resolution, its objects named `<name>__lod<n>`, parented to the same
group / corner / wheel empties, in collection LOD<n>.
"""

import math

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

import aero as aero_mod
import body as body_mod
import cockpit as cockpit_mod
import geom
import wheels as wheels_mod

TAGS = {
    "detail": ("vent_louvre_slats", "aero_wing_gurney", "mirror_stalk", "cockpit_pedals", "cockpit_steering_wheel_spoke",
               "cockpit_steering_wheel_display", "aero_diffuser_strake"),
    "interior": ("cockpit_dash", "cockpit_display", "cockpit_seat", "cockpit_roll_cage", "cockpit_pedals", "cockpit_steering"),
    "suspension": ("susp_", "upright_"),
    "brakes": ("caliper_", "brake_disc_"),
}

REQUIRED = [
    "body_hood", "body_roof", "body_decklid", "body_bumper_front", "body_bumper_rear", "body_floor",
    "body_door_L", "body_door_R", "body_fender_front_L", "body_fender_front_R", "body_fender_rear_L", "body_fender_rear_R",
    "glass_windscreen", "glass_rear", "glass_side_L", "glass_side_R",
    "wheel_well_FL", "wheel_well_FR", "wheel_well_RL", "wheel_well_RR",
    "aero_splitter", "aero_diffuser", "aero_wing_main", "aero_wing_endplate_L", "aero_wing_endplate_R",
    "aero_wing_mount_L", "aero_wing_mount_R",
    "light_head_L", "light_head_R", "light_tail_L", "light_tail_R",
    "mirror_housing_L", "mirror_housing_R", "mirror_glass_L", "mirror_glass_R",
    "cockpit_shell", "cockpit_dash", "cockpit_seat", "cockpit_roll_cage", "cockpit_steering_wheel",
] + [f"{p}_{c}" for c in ("FL", "FR", "RL", "RR") for p in ("tire", "rim", "brake_disc", "caliper", "upright",
                                                              "susp_upper_wishbone", "susp_lower_wishbone", "susp_tie_rod", "susp_pushrod")]
REQUIRED_EMPTIES = ["body", "aero", "cockpit", "chassis", "collision", "eye"] + [f"{p}_{c}" for c in ("FL", "FR", "RL", "RR") for p in ("corner", "wheel")]


def tags_of(name):
    return sorted(t for t, prefixes in TAGS.items() if any(name.startswith(p) for p in prefixes))


def level_quality(q, level):
    if level == 0:
        return dict(q)
    f = 2 ** level
    out = dict(q)
    out["station_step"] = q["station_step"] * f
    out["section_scale"] = max(0.25, q["section_scale"] / f)
    out["round_segments"] = max(12, int(q["round_segments"] / f))
    return out


class Scene:
    """Name-addressed parents and collections shared by all levels."""

    def __init__(self, spec):
        self.spec = spec
        self.root_name = spec["vehicle"]["id"]

    def coll(self, level):
        name = f"LOD{level}"
        c = bpy.data.collections.get(name)
        if c is None:
            c = bpy.data.collections.new(name)
            bpy.context.scene.collection.children.link(c)
        return c

    def empty(self, name, location=(0, 0, 0), parent=None):
        e = bpy.data.objects.get(name)
        if e is not None:
            return e
        coll = bpy.data.collections.get("structure")
        if coll is None:
            coll = bpy.data.collections.new("structure")
            bpy.context.scene.collection.children.link(coll)
        e = geom.empty(name, location, parent=bpy.data.objects.get(parent) if parent else None, coll=coll)
        e["vg_kind"] = "empty"
        return e

    def structure(self):
        root = self.empty(self.root_name)
        root["vg_spec_hash"] = self.spec["spec_hash"]
        for g in ("body", "aero", "cockpit", "chassis", "collision"):
            self.empty(g, parent=self.root_name)
        for corner, w in self.spec["derived"]["wheels"].items():
            self.empty(f"corner_{corner}", w["center"], parent="chassis")
            self.empty(f"wheel_{corner}", w["center"], parent=f"corner_{corner}")
        e = self.spec["cockpit"]["eye"]
        side = 1 if self.spec["cockpit"]["driver_side"] == "left" else -1
        self.empty("eye", (e["x"], side * abs(e["y"]), e["z"]), parent="cockpit")


def add(sc, level, name, verts, faces, material, mats, parent, group, pivot=None, rotation=None, uvs=None, angle=35.0, recalc=True):
    full = name if level == 0 else f"{name}__lod{level}"
    old = bpy.data.objects.get(full)
    if old is not None:
        bpy.data.objects.remove(old)
    ob = geom.mesh_object(full, verts, faces, material=mats[material], uvs=uvs, coll=sc.coll(level), smooth_angle=angle)
    geom.finalize(ob, angle, recalc=recalc)
    if pivot is None:
        bb = np.array([v.co[:] for v in ob.data.vertices])
        pivot = (bb.min(0) + bb.max(0)) / 2 if len(bb) else (0, 0, 0)
    geom.set_pivot(ob, pivot, rotation)
    geom.parent_keep(ob, bpy.data.objects[parent])
    ob["vg_component"] = name
    ob["vg_group"] = group
    ob["vg_level"] = level
    ob["vg_tags"] = ",".join(tags_of(name))
    return ob


def adopt(sc, level, ob, name, parent, group, pivot=None):
    """Take an object built elsewhere (body panels) into the hierarchy."""
    full = name if level == 0 else f"{name}__lod{level}"
    ob.name = full
    ob.data.name = full
    for c in list(ob.users_collection):
        c.objects.unlink(ob)
    sc.coll(level).objects.link(ob)
    if pivot is None:
        bb = np.array([v.co[:] for v in ob.data.vertices])
        pivot = (bb.min(0) + bb.max(0)) / 2
    geom.set_pivot(ob, pivot)
    geom.parent_keep(ob, bpy.data.objects[parent])
    ob["vg_component"] = name
    ob["vg_group"] = group
    ob["vg_level"] = level
    ob["vg_tags"] = ",".join(tags_of(name))
    return ob


def suspension(spec, corner, w):
    """Double wishbone hardpoints (world) for a corner. Inferred from the
    wheel and track, not measured: the export's physics file says so."""
    x, y, z = w["center"]
    s = w["side"]
    yo = abs(y)
    yi = spec["suspension"][w["axle"]]["inboard_y"]
    hp = {
        "upper_ball_joint": (x, s * (yo - 0.075), z + 0.165),
        "lower_ball_joint": (x, s * (yo - 0.06), z - 0.165),
        "upper_front_pickup": (x + 0.20, s * yi, z + 0.20),
        "upper_rear_pickup": (x - 0.18, s * yi, z + 0.19),
        "lower_front_pickup": (x + 0.24, s * (yi - 0.02), z - 0.15),
        "lower_rear_pickup": (x - 0.22, s * (yi - 0.02), z - 0.15),
        "tie_rod_outer": (x - 0.12, s * (yo - 0.085), z + 0.02),
        "tie_rod_inner": (x - 0.12, s * (yi - 0.03), z + 0.02),
        "pushrod_lower": (x, s * (yo - 0.10), z - 0.13),
        "pushrod_upper": (x, s * (yi - 0.04), z + 0.30),
    }
    return hp


def build_level(spec, level, mats, report):
    """Build every visual component of level `level`."""
    q = level_quality(spec["quality"]["active"], level)
    sc = Scene(spec)
    sc.structure()
    drop = set()
    for l in spec["lods"]:
        if l["level"] == level:
            drop = set(l.get("drop_tags", []))

    def keep(name):
        return not (set(tags_of(name)) & drop)

    # ---------------------------------------------------------------- body
    B = body_mod.Body(spec, q)
    W = spec["derived"]["half_width"]
    seg = max(16, q["round_segments"])
    for it in range(4):
        shell = B.build_shell(mats, name=f"_shell_{level}")
        source = B.normal_source(shell)
        bvh_uncut = geom.bvh_of([shell])
        B.cut_arches(shell, mats, seg)
        lips = B.arch_lips(bvh_uncut, seg)
        got = B.max_half_width(shell, lips)
        if abs(got - W) < 0.0015 or it == 3:
            break
        B.sy *= W / got
        bpy.data.objects.remove(shell)
    report.setdefault("width_solve", {})[str(level)] = {"lateral_scale": round(B.sy, 5), "iterations": it + 1, "half_width": round(got, 5)}
    bvh = geom.bvh_of([shell])
    panels = B.split(shell)
    bpy.data.objects.remove(shell)
    sl = spec["body"]["shut_lines"]
    pl = spec["body"]["panel_lines"]
    xs = {k: float(B.x_of_u(v)) for k, v in pl.items()}
    H = spec["dimensions"]["height"]
    for corner, (v, f) in lips.items():
        add(sc, level, f"body_arch_lip_{corner}", v, f, "paint", mats, "body", "body", angle=50.0)
    for pname, ob in panels.items():
        name = pname if pname.startswith(("glass", "wheel_well", "duct_")) else f"body_{pname}"
        if not pname.startswith(("glass", "wheel_well", "floor", "duct_")) and sl["enabled"] and level == 0:
            B.shut_lines(ob, sl["gap"], sl["depth"], mats["wheel_well"])
        geom.canonical_order(ob)
        if not pname.startswith(("wheel_well", "duct_")):
            B.transfer_normals(ob, source, {"wheel_well", "grille"})
        pivot = None
        if pname == "hood":
            pivot = (xs["u_cowl"], 0.0, B.station(xs["u_cowl"])["top"] * H)
        elif pname == "decklid":
            pivot = (xs["u_rear_window_base"], 0.0, B.station(xs["u_rear_window_base"])["top"] * H)
        elif pname.startswith("door_"):
            s = 1 if pname.endswith("_L") else -1
            pivot = (xs["u_door_front"], s * W * B.station(xs["u_door_front"])["hw"], 0.5 * H)
        adopt(sc, level, ob, name, "body", "body", pivot)

    # ---------------------------------------------------------------- aero, lights, mirrors
    A = aero_mod.Aero(spec, B, bvh, mats, q)
    parts = {}
    a = spec["aero"]
    if a["splitter"]["enabled"]:
        parts.update(A.splitter())
    if a["dive_planes"]["enabled"]:
        parts.update(A.dive_planes())
    if a["diffuser"]["enabled"]:
        parts.update(A.diffuser())
    if a["side_skirts"]["enabled"]:
        parts.update(A.side_skirts())
    if a["rear_wing"]["enabled"]:
        parts.update(A.rear_wing())
    for name, (v, f, m) in parts.items():
        if keep(name):
            add(sc, level, name, v, f, m, mats, "aero", "aero", angle=30.0)
    extra = {}
    if spec["mirrors"]["enabled"]:
        extra.update(A.mirrors())
    extra.update(A.lights_and_intakes())
    for name, (v, f, m) in extra.items():
        if keep(name):
            add(sc, level, name, v, f, m, mats, "body", "body", angle=40.0, recalc=not name.startswith(("light", "intake", "vent_louvre_L", "vent_louvre_R", "mirror_glass")))

    # ---------------------------------------------------------------- wheels, brakes, suspension
    WB = wheels_mod.WheelBuilder(spec, q, mats)
    for corner, w in spec["derived"]["wheels"].items():
        wheel_e = bpy.data.objects[f"wheel_{corner}"]
        corner_e = bpy.data.objects[f"corner_{corner}"]
        C = Vector(w["center"])
        mirror = w["side"] < 0

        def place(v, f):
            if mirror:
                v, f = wheels_mod.mirror_y(v, f)
            return [tuple(C + Vector(p)) for p in v], f

        tv, tf, tuv = WB.tire(w)
        if mirror:
            tuv = [tuple(t) for t in np.asarray(tuv).reshape(-1, 4, 2)[:, ::-1].reshape(-1, 2)]
        v, f = place(tv, tf)
        add(sc, level, f"tire_{corner}", v, f, "tire", mats, wheel_e.name, "chassis", pivot=C, uvs=tuv, angle=50.0)
        (rv, rf), nut, a_hub = WB.rim(w)
        v, f = place(rv, rf)
        add(sc, level, f"rim_{corner}", v, f, "rim", mats, wheel_e.name, "chassis", pivot=C, angle=40.0)
        if nut and keep("rim_nut"):
            v, f = place(*nut)
            add(sc, level, f"rim_nut_{corner}", v, f, "suspension", mats, wheel_e.name, "chassis", pivot=C, angle=20.0)
        dv, df, duv, rd, td = WB.disc(w, w["axle"])
        if keep(f"brake_disc_{corner}"):
            v, f = place(dv, df)
            add(sc, level, f"brake_disc_{corner}", v, f, "brake_disc", mats, wheel_e.name, "chassis", pivot=C, angle=40.0)
            v, f = place(*WB.bell(rd, td, a_hub))
            add(sc, level, f"brake_bell_{corner}", v, f, "suspension", mats, wheel_e.name, "chassis", pivot=C, angle=40.0)
        if keep(f"caliper_{corner}"):
            pist = spec["wheels"]["brakes"][f"caliper_pistons_{w['axle']}"]
            v, f = place(*WB.caliper(w, rd, td, pist))
            add(sc, level, f"caliper_{corner}", v, f, "caliper", mats, corner_e.name, "chassis", pivot=C, angle=45.0)
        if keep(f"upright_{corner}"):
            v, f = place(*WB.upright())
            add(sc, level, f"upright_{corner}", v, f, "suspension", mats, corner_e.name, "chassis", pivot=C, angle=30.0)
        hp = suspension(spec, corner, w)
        report.setdefault("hardpoints", {})[corner] = {k: list(map(float, v_)) for k, v_ in hp.items()}
        arms = {
            "susp_upper_wishbone": [[hp["upper_front_pickup"], hp["upper_ball_joint"]], [hp["upper_rear_pickup"], hp["upper_ball_joint"]]],
            "susp_lower_wishbone": [[hp["lower_front_pickup"], hp["lower_ball_joint"]], [hp["lower_rear_pickup"], hp["lower_ball_joint"]]],
            "susp_tie_rod": [[hp["tie_rod_inner"], hp["tie_rod_outer"]]],
            "susp_pushrod": [[hp["pushrod_lower"], hp["pushrod_upper"]]],
        }
        for aname, tubes in arms.items():
            if not keep(aname):
                continue
            vv, ff = [], []
            r = 0.011 if "wishbone" in aname else 0.009
            for t in tubes:
                tv_, tf_ = geom.tube(t, r, 10)
                base = len(vv)
                vv += tv_
                ff += [tuple(i + base for i in fz) for fz in tf_]
            add(sc, level, f"{aname.replace('susp_', 'susp_')}_{corner}", vv, ff, "suspension", mats, "chassis", "chassis", angle=40.0)

    # ---------------------------------------------------------------- cockpit
    Ck = cockpit_mod.Cockpit(spec, B, q)
    v, f = Ck.shell()
    add(sc, level, "cockpit_shell", v, f, "interior", mats, "cockpit", "cockpit", angle=40.0, recalc=False)
    cparts = {}
    cparts.update(Ck.dash())
    cparts.update(Ck.seat())
    if spec["cockpit"]["roll_cage"]["enabled"]:
        cparts.update(Ck.roll_cage())
    cparts.update(Ck.pedals())
    for name, (v, f, m) in cparts.items():
        if keep(name):
            add(sc, level, name, v, f, m, mats, "cockpit", "cockpit", angle=35.0, recalc=name != "cockpit_display")
    sw_parts, M = Ck.steering_wheel()
    if keep("cockpit_steering_wheel"):
        loc, rot, _s = M.decompose()
        main = None
        for name, (v, f, m) in sw_parts.items():
            if not keep(name):
                continue
            vw = [tuple(M @ Vector(p)) for p in v]
            if name == "cockpit_steering_wheel":
                main = add(sc, level, name, vw, f, m, mats, "cockpit", "cockpit", pivot=loc, rotation=rot.to_matrix(), angle=60.0)
            else:
                par = main.name if main is not None and name != "cockpit_steering_column" else "cockpit"
                add(sc, level, name, vw, f, m, mats, par, "cockpit", pivot=loc, rotation=rot.to_matrix(), angle=35.0,
                    recalc=not name.endswith("display"))
    # Every left-to-right inward-facing piece (the cockpit shell) is
    # oriented on purpose; nothing else should be.
    shell_ob = bpy.data.objects.get("cockpit_shell" if level == 0 else f"cockpit_shell__lod{level}")
    if shell_ob is not None:
        shell_ob["vg_inward"] = True
    return B, bvh_uncut


def collision(spec, mats):
    """Convex pieces for physics: lower body, greenhouse, wing, and a
    cylinder per wheel. Built from LOD0 vertices; not rendered."""
    coll = bpy.data.collections.get("COLLISION") or bpy.data.collections.new("COLLISION")
    if coll.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(coll)
    for o in list(coll.objects):
        bpy.data.objects.remove(o)
    H = spec["dimensions"]["height"]
    body = [o for o in bpy.data.collections["LOD0"].objects if o.type == "MESH" and o.get("vg_group") in ("body",)
            and not o.name.startswith(("mirror", "wheel_well"))]
    wing = [o for o in bpy.data.collections["LOD0"].objects if o.type == "MESH" and o.name.startswith("aero_wing")]
    splitter = [o for o in bpy.data.collections["LOD0"].objects if o.type == "MESH" and o.name.startswith(("aero_splitter", "aero_side_skirt", "aero_diffuser"))]
    pts = []
    for o in body + splitter:
        pts += [o.matrix_world @ v.co for v in o.data.vertices]
    pts = np.array([p[:] for p in pts])
    belt = 0.72 * H
    pieces = {
        "collision_body_lower": pts[pts[:, 2] <= belt + 0.02],
        "collision_body_upper": pts[pts[:, 2] >= belt - 0.08],
    }
    wp = []
    for o in wing:
        wp += [(o.matrix_world @ v.co)[:] for v in o.data.vertices]
    if wp:
        pieces["collision_wing"] = np.array(wp)
    out = []
    for name, P in pieces.items():
        if len(P) < 4:
            continue
        bm = bmesh.new()
        for p in P:
            bm.verts.new(p)
        res = bmesh.ops.convex_hull(bm, input=bm.verts)
        bmesh.ops.delete(bm, geom=list({g for g in res["geom_interior"] + res["geom_unused"] if isinstance(g, bmesh.types.BMVert)}), context="VERTS")
        me = bpy.data.meshes.new(name)
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(name, me)
        coll.objects.link(ob)
        if len(me.polygons) > 240:
            m = ob.modifiers.new("dec", "DECIMATE")
            m.ratio = 240 / len(me.polygons)
            geom.bake_modifiers(ob)
        ob["vg_collision"] = "convex"
        out.append(ob)
    for corner, w in spec["derived"]["wheels"].items():
        rings = []
        for a in (-w["width"] / 2, w["width"] / 2):
            rings.append([(w["radius"] * math.cos(t), a, w["radius"] * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)])
        v, f = geom.loft_rings(rings)
        if w["side"] < 0:
            v, f = wheels_mod.mirror_y(v, f)
        C = Vector(w["center"])
        ob = geom.mesh_object(f"collision_wheel_{corner}", [tuple(C + Vector(p)) for p in v], f, coll=coll)
        geom.finalize(ob, 30.0)
        ob["vg_collision"] = "cylinder"
        out.append(ob)
    parent = bpy.data.objects["collision"]
    for ob in out:
        geom.set_pivot(ob, (0, 0, 0))
        geom.parent_keep(ob, parent)
        ob.hide_render = True
        ob["vg_group"] = "collision"
        ob["vg_level"] = -1
    return out


def manifest(spec):
    """Every object of the vehicle: what it is, where, how heavy."""
    comps = []
    for ob in sorted(bpy.data.objects, key=lambda o: o.name):
        if ob.name.startswith("_"):
            continue
        rec = {"name": ob.name, "type": ob.type, "parent": ob.parent.name if ob.parent else None,
               "pivot": [round(c, 5) for c in ob.matrix_world.translation]}
        if ob.type == "MESH":
            co = np.array([(ob.matrix_world @ v.co)[:] for v in ob.data.vertices]) if len(ob.data.vertices) else np.zeros((1, 3))
            rec.update({
                "component": ob.get("vg_component", ob.name), "group": ob.get("vg_group"), "level": ob.get("vg_level"),
                "tags": [t for t in ob.get("vg_tags", "").split(",") if t],
                "materials": [m.name for m in ob.data.materials if m],
                "triangles": geom.tri_count(ob), "vertices": len(ob.data.vertices),
                "bbox": [[round(float(c), 5) for c in co.min(0)], [round(float(c), 5) for c in co.max(0)]],
                "uv_layers": [u.name for u in ob.data.uv_layers],
                "hash": geom.mesh_hash(ob),
            })
            if ob.get("vg_collision"):
                rec["collision"] = ob["vg_collision"]
        comps.append(rec)
    levels = {}
    for c in comps:
        if c["type"] == "MESH" and c.get("level") is not None and c["level"] >= 0:
            levels.setdefault(str(c["level"]), 0)
            levels[str(c["level"])] += c["triangles"]
    return {"vehicle": spec["vehicle"], "spec_hash": spec["spec_hash"], "components": comps, "triangles_per_level": levels,
            "required_components": REQUIRED, "required_empties": REQUIRED_EMPTIES}
