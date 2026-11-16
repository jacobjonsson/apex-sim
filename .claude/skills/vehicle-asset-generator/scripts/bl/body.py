"""Closed-coupe body (GT3 / GT4): one lofted shell through station
sections, cut for the wheel arches, split into panels along the spec's
panel lines, with shut lines and glass.

The shell's surface is S(x, v): x along the car, v round the half
section through eight control points C0..C7 (see SECTION in
references/modeling.md):

    C0 floor centre   C1 floor edge   C2 rocker       C3 widest point
    C4 shoulder       C5 greenhouse base / fender inner crest
    C6 roof rail / hood edge          C7 top centre

Every station column is interpolated along u (monotone cubic), each
section is a centripetal Catmull-Rom through C0..C7 with a fixed number
of samples per segment, so control points and panel lines fall on grid
lines and panels have clean edges.
"""

import math

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import barycentric_transform

import geom

COLS = ["u", "top", "belt", "hw", "zmax", "floor_rise", "sh_in", "c5y", "c5z", "top_hw", "crown"]

# Panels. Single panels span both sides; *_L/_R are per side.
PANELS = ["floor", "bumper_front", "bumper_rear", "hood", "roof", "decklid",
          "fender_front_L", "fender_front_R", "fender_rear_L", "fender_rear_R",
          "door_L", "door_R", "sill_L", "sill_R",
          "glass_windscreen", "glass_rear", "glass_side_L", "glass_side_R",
          "wheel_well_FL", "wheel_well_FR", "wheel_well_RL", "wheel_well_RR"]
PID = {n: i for i, n in enumerate(PANELS)}


def panel_material(name):
    if name.startswith("glass"):
        return "glass"
    if name.startswith("wheel_well"):
        return "wheel_well"
    if name.startswith("duct_"):
        return "grille"
    if name == "floor":
        return "carbon"
    return "paint"


class Body:
    def __init__(self, spec, quality):
        self.spec = spec
        b = spec["body"]
        self.b = b
        # The lofted stations stop short of the nose and tail by the end
        # caps' depth, so the caps end exactly at the spec's length.
        d = dict(spec["derived"])
        d["x_nose"] -= b["nose_cap_depth"]
        d["x_tail"] += b["tail_cap_depth"]
        self.d = d
        self.H = spec["dimensions"]["height"]
        self.W = d["half_width"]
        rows = sorted(b["stations"]["rows"], key=lambda r: r[0])
        self.cols = {c: np.array([r[i] for r in rows], float) for i, c in enumerate(COLS)}
        self.pl = b["panel_lines"]
        self.gh = b["greenhouse"]
        self.segs = [max(1, int(round(s * quality["section_scale"]))) for s in b["section_segments"]]
        self.step = quality["station_step"]
        dims = spec["dimensions"]
        self.rh_f, self.rh_r = dims["ride_height_front"], dims["ride_height_rear"]
        self.PANELS = list(PANELS)
        for op in b.get("openings", []):
            if op.get("mirror"):
                self.PANELS += [f"duct_{op['name']}_L", f"duct_{op['name']}_R"]
            else:
                self.PANELS.append(f"duct_{op['name']}")
        self.PID = {n: i for i, n in enumerate(self.PANELS)}
        # Lateral scale solved by the builder so the finished body (after
        # the arch cuts, with its lips) is exactly the spec's width.
        self.sy = 1.0

    # ---------------------------------------------------- parameterisation

    def u_of_x(self, x):
        d = self.d
        xt, xr, xf, xn = d["x_tail"], d["x_rear_axle"], d["x_front_axle"], d["x_nose"]
        x = np.asarray(x, float)
        return np.where(x < xr, (x - xr) / (xr - xt), np.where(x <= xf, (x - xr) / (xf - xr), 1 + (x - xf) / (xn - xf)))

    def x_of_u(self, u):
        d = self.d
        xt, xr, xf, xn = d["x_tail"], d["x_rear_axle"], d["x_front_axle"], d["x_nose"]
        u = np.asarray(u, float)
        return np.where(u < 0, xr + u * (xr - xt), np.where(u <= 1, xr + u * (xf - xr), xf + (u - 1) * (xn - xf)))

    def station(self, x):
        u = float(self.u_of_x(x))
        return {c: float(geom.pchip(self.cols["u"], self.cols[c], u)) for c in COLS[1:]}

    def ride(self, x):
        d = self.d
        t = (x - d["x_rear_axle"]) / (d["x_front_axle"] - d["x_rear_axle"])
        return self.rh_r + (self.rh_f - self.rh_r) * t

    def control_points(self, x):
        s = self.station(x)
        H, W = self.H, self.W * self.sy
        zf = self.ride(x) + s["floor_rise"]
        z3 = s["zmax"] * H
        hw = s["hw"] * W
        rocker = min(0.06, 0.4 * (z3 - zf))
        return [
            (0.0, zf),
            (hw - min(0.05, 0.3 * hw), zf),
            (hw - 0.012, zf + rocker),
            (hw, z3),
            ((s["hw"] - s["sh_in"]) * W, s["belt"] * H),
            (s["c5y"] * W, s["c5z"] * H),
            (s["top_hw"] * W, (s["top"] - s["crown"]) * H),
            (0.0, s["top"] * H),
        ]

    def section(self, x):
        """Half section at x: (n, 2) array of (y, z), bottom centre to top
        centre, and the v parameter of each sample."""
        C = self.control_points(x)
        ghost0 = (-C[1][0], C[1][1])
        ghost1 = (-C[6][0], C[6][1])
        pts, params = geom.monotone_curve(C, self.segs, ghost0, ghost1)
        pts[:, 0] = np.maximum(pts[:, 0], 0.0)
        pts[0, 0] = 0.0
        pts[-1, 0] = 0.0
        return pts, params

    def x_samples(self):
        d = self.d
        x0, x1 = d["x_tail"], d["x_nose"]
        n = max(8, int(math.ceil((x1 - x0) / self.step)))
        base = list(np.linspace(x0, x1, n + 1))
        pl, gh = self.pl, self.gh
        us = list(pl.values()) + [pl["u_cowl"] - gh["windscreen_margin_u"], pl["u_rear_window_base"] + gh["rear_window_margin_u"],
                                  gh["side_window_u"][0], gh["side_window_u"][1]]
        lines = sorted(float(self.x_of_u(u)) for u in us)
        keep = [x for x in base if all(abs(x - l) > 0.35 * self.step for l in lines)]
        return np.array(sorted(set(keep + lines)))

    # --------------------------------------------------------- panels

    def classify(self, u, v, side):
        pl, gh = self.pl, self.gh
        s = "L" if side > 0 else "R"
        if v < 1.0:
            return "floor"
        if v >= 5.0:
            if pl["u_rear_window_base"] <= u <= pl["u_cowl"]:
                if pl["u_roof_front"] <= u <= pl["u_cowl"] - gh["windscreen_margin_u"] and v >= gh["windscreen_v_min"]:
                    return "glass_windscreen"
                if pl["u_rear_window_base"] + gh["rear_window_margin_u"] <= u <= pl["u_roof_rear"] and v >= gh["rear_window_v_min"]:
                    return "glass_rear"
                if not gh.get("side_window_dlo_uz"):
                    lo, hi = gh["side_window_u"]
                    if lo <= u <= hi and gh["side_window_v"][0] <= v <= gh["side_window_v"][1]:
                        return f"glass_side_{s}"
                return "roof"
            if pl["u_cowl"] < u <= pl["u_hood_front"]:
                return "hood"
            if u > pl["u_hood_front"]:
                return "bumper_front"
            if pl["u_bumper_rear"] <= u < pl["u_rear_window_base"]:
                return "decklid"
            return "bumper_rear"
        if u >= pl["u_bumper_front"]:
            return "bumper_front"
        if u <= pl["u_bumper_rear"]:
            return "bumper_rear"
        if pl["u_door_rear"] <= u <= pl["u_door_front"]:
            return f"sill_{s}" if v < 2.0 else f"door_{s}"
        if u > pl["u_door_front"]:
            return f"fender_front_{s}"
        return f"fender_rear_{s}"

    # ---------------------------------------------------------- shell

    def build_shell(self, materials, name="body_shell"):
        X = self.x_samples()
        secs = [self.section(x) for x in X]
        vparams = secs[0][1]
        nv = len(vparams)
        nx = len(X)
        verts = []
        for x, (pts, _) in zip(X, secs):
            for y, z in pts:
                verts.append((x, y, z))
        NL = len(verts)
        for x, (pts, _) in zip(X, secs):
            for y, z in pts[1:-1]:
                verts.append((x, -y, z))

        def L(i, j):
            return i * nv + j

        def R(i, j):
            if j == 0 or j == nv - 1:
                return L(i, j)
            return NL + i * (nv - 2) + (j - 1)

        faces, fpanel = [], []
        U = self.u_of_x(X)
        for i in range(nx - 1):
            um = 0.5 * (U[i] + U[i + 1])
            for j in range(nv - 1):
                vm = 0.5 * (vparams[j] + vparams[j + 1])
                faces.append((L(i, j), L(i, j + 1), L(i + 1, j + 1), L(i + 1, j)))
                fpanel.append(self.PID[self.classify(um, vm, 1)])
                faces.append((R(i, j), R(i + 1, j), R(i + 1, j + 1), R(i, j + 1)))
                fpanel.append(self.PID[self.classify(um, vm, -1)])

        # Rounded end caps: rings shrunk towards the section's centre while
        # moving out along x, then a flat fan.
        for end, sign, depth, panel in ((nx - 1, 1, self.b["nose_cap_depth"], "bumper_front"), (0, -1, self.b["tail_cap_depth"], "bumper_rear")):
            ring = [L(end, j) for j in range(nv)] + [R(end, j) for j in range(nv - 2, 0, -1)]
            P = np.array([verts[k] for k in ring])
            c = np.array([P[0, 0], 0.0, P[:, 2].mean()])
            K = self.b["cap_rings"] if depth > 1e-4 else 0
            prev = ring
            for k in range(1, K + 1):
                th = k / K * math.pi / 2
                dist = depth * (1 - math.cos(th))
                cur = []
                for p in P:
                    # Pull in sideways and down from the top, but keep the
                    # floor line: the cap rounds the plan and the upper
                    # edge, not the bottom (no pillow nose).
                    r = p - c
                    r[0] = 0.0
                    if r[2] < 0:
                        r[2] = 0.0
                    rl = np.linalg.norm(r)
                    f = max(rl - dist, 0.1 * rl) / max(rl, 1e-9)
                    q = c + r * f
                    if p[2] < c[2]:
                        q[2] = p[2]
                    q[0] = P[0, 0] + sign * depth * math.sin(th)
                    cur.append(len(verts))
                    verts.append(tuple(q))
                n = len(ring)
                for a in range(n):
                    a1 = (a + 1) % n
                    faces.append((prev[a], prev[a1], cur[a1], cur[a]))
                    fpanel.append(self.PID[panel])
                prev = cur
            ci = len(verts)
            cc = c.copy()
            cc[0] = P[0, 0] + sign * depth
            verts.append(tuple(cc))
            n = len(prev)
            for a in range(n):
                faces.append((prev[a], prev[(a + 1) % n], ci))
                fpanel.append(self.PID[panel])

        keys = sorted({panel_material(self.PANELS[p]) for p in fpanel} | {"wheel_well", "glass", "grille"})
        mats = [materials[k] for k in keys]
        fm = [keys.index(panel_material(self.PANELS[p])) for p in fpanel]
        ob = geom.mesh_object(name, verts, faces, materials=mats, face_materials=fm, smooth_angle=40.0)
        attr = ob.data.attributes.new("panel", "INT", "FACE")
        attr.data.foreach_set("value", np.asarray(fpanel, np.int32))
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        self.side_windows(bm, keys.index("glass"))
        bm.to_mesh(ob.data)
        bm.free()
        self.grid = {"nx": nx, "nv": nv, "X": X}
        return ob

    def dlo(self):
        """Side window outline (daylight opening) in side view: (x, z)
        points, counter-clockwise, or None."""
        pts = self.gh.get("side_window_dlo_uz")
        if not pts:
            return None
        P = [(float(self.x_of_u(u)), zf * self.H) for u, zf in pts]
        if geom.polygon_area(P) < 0:
            P = P[::-1]
        return P

    def in_dlo(self, x, z):
        P = self.dlo()
        if P is None:
            return False
        n = len(P)
        for k in range(n):
            (ax, az), (bx, bz) = P[k], P[(k + 1) % n]
            if (bx - ax) * (z - az) - (bz - az) * (x - ax) < 0:
                return False
        return True

    def side_windows(self, bm, glass_slot):
        """Cut the greenhouse sides along the daylight-opening outline
        (exact edges, not the grid's steps) and make the inside glass."""
        P = self.dlo()
        if P is None:
            return
        layer = bm.faces.layers.int.get("panel")
        roof = self.PID["roof"]
        for side, tag in ((1, "L"), (-1, "R")):
            def sel():
                bm.normal_update()
                return [f for f in bm.faces if f[layer] == roof and f.normal.y * side > 0.35]
            n = len(P)
            for k in range(n):
                (ax, az), (bx, bz) = P[k], P[(k + 1) % n]
                faces = sel()
                if not faces:
                    break
                edges = list({e for f in faces for e in f.edges})
                verts = list({v for f in faces for v in f.verts})
                bmesh.ops.bisect_plane(bm, geom=faces + edges + verts, plane_co=(ax, 0.0, az), plane_no=(bz - az, 0.0, -(bx - ax)))
            for f in sel():
                c = f.calc_center_median()
                if self.in_dlo(c.x, c.z):
                    f[layer] = self.PID[f"glass_side_{tag}"]
                    f.material_index = glass_slot

    def opening_cutters(self, bvh, segments):
        """Prisms for the spec's openings (intakes, vents), each ending
        `depth` inside the body: subtracted with the arches, their walls
        and backs become the ducts (dark mesh, panel duct_<name>)."""
        verts, faces, fpanel = [], [], []
        for op in self.b.get("openings", []):
            sides = [(1, "_L"), (-1, "_R")] if op.get("mirror") else [(1, "")]
            for side, tag in sides:
                if op["view"] in ("front", "rear"):
                    pts = [(side * y, z) for y, z in op["outline_yz"]]
                    plane = "yz"
                    c = np.mean(np.array(pts), axis=0)
                    sgn = 1 if op["view"] == "front" else -1
                    loc, _n = geom.raycast(bvh, (sgn * 10.0, c[0], c[1]), (-sgn, 0, 0), 20.0)
                    if loc is None:
                        continue
                    inner = loc.x - sgn * op["depth"]
                    a, b = inner, loc.x + sgn * 1.0
                else:
                    pts = [(float(self.x_of_u(u)), z) for u, z in op["outline_uz"]]
                    plane = "xz"
                    c = np.mean(np.array(pts), axis=0)
                    loc, _n = geom.raycast(bvh, (c[0], side * 10.0, c[1]), (0, -side, 0), 20.0)
                    if loc is None:
                        continue
                    inner = loc.y - side * op["depth"]
                    a, b = inner, loc.y + side * 1.0
                if geom.polygon_area(pts) < 0:
                    pts = pts[::-1]
                v, f = geom.extrude_outline(pts, abs(b - a), plane, (a + b) / 2)
                base = len(verts)
                verts += v
                faces += [tuple(i + base for i in ff) for ff in f]
                fpanel += [self.PID[f"duct_{op['name']}{tag}"]] * len(f)
        return verts, faces, fpanel

    def cut_arches(self, shell, materials, segments):
        """Wheel wells: a cylinder per wheel, from inside the track to past
        the body side, subtracted from the shell. Its walls inside the body
        become the well liners (panel wheel_well_XX)."""
        ar = self.b["arches"]
        verts, faces, fpanel = [], [], []
        for corner, w in self.d["wheels"].items():
            x, y, z = w["center"]
            side = w["side"]
            r = w["radius"] + ar["clearance"]
            y_in = side * (abs(y) - w["width"] / 2 - ar["inner_margin"])
            y_out = side * (self.W + 0.3)
            rings = []
            for yy in (y_in, y_out):
                rings.append([(x + r * math.cos(t), yy, z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, segments, endpoint=False)])
            v, f = geom.loft_rings(rings)
            base = len(verts)
            verts += v
            faces += [tuple(i + base for i in ff) for ff in f]
            fpanel += [self.PID[f"wheel_well_{corner}"]] * len(f)
        nw = len(faces)
        ov, of, op = self.opening_cutters(geom.bvh_of([shell]), segments)
        base = len(verts)
        verts += ov
        faces += [tuple(i + base for i in ff) for ff in of]
        fpanel += op
        cutter = geom.mesh_object("_arch_cutter", verts, faces, materials=[materials["wheel_well"], materials["grille"]],
                                  face_materials=[0] * nw + [1] * len(of), smooth_angle=60)
        bm = bmesh.new()
        bm.from_mesh(cutter.data)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(cutter.data)
        bm.free()
        a = cutter.data.attributes.new("panel", "INT", "FACE")
        a.data.foreach_set("value", np.asarray(fpanel, np.int32))
        geom.boolean(shell, cutter, "DIFFERENCE", "EXACT")
        return shell

    def arch_lips(self, bvh, segments):
        """A rolled lip along each arch opening, standing proud of the body
        by `lip_width`: (verts, faces) per corner."""
        ar = self.b["arches"]
        out = {}
        if not ar.get("lip"):
            return out
        lw = ar["lip_width"]
        prof = [(0.004, -0.022), (0.0, 0.002), (-0.006, lw * 0.85), (-0.015, lw), (-0.022, lw * 0.55), (-0.016, -0.022)]
        for corner, w in self.d["wheels"].items():
            x0, y0, z0 = w["center"]
            side = w["side"]
            r = w["radius"] + ar["clearance"]
            run, runs = [], []
            for th in np.linspace(0.0, math.pi, max(24, segments // 2) + 1):
                px, pz = x0 + r * math.cos(th), z0 + r * math.sin(th)
                loc = None
                if pz > self.ride(px) + 0.025:
                    loc, _n = geom.raycast(bvh, (px, side * 3.0, pz), (0, -side, 0))
                if loc is None or abs(loc.y) < abs(y0):
                    if run:
                        runs.append(run)
                    run = []
                    continue
                run.append((th, px, abs(loc.y), pz))
            if run:
                runs.append(run)
            if not runs:
                continue
            best = max(runs, key=len)
            if len(best) < 3:
                continue
            rings = []
            for th, px, ys, pz in best:
                rho = np.array([math.cos(th), 0.0, math.sin(th)])
                lat = np.array([0.0, side, 0.0])
                base = np.array([px, side * ys, pz])
                rings.append([tuple(base + rho * a + lat * b) for a, b in prof])
            out[corner] = geom.loft_rings(rings)
        return out

    def max_half_width(self, shell, lips):
        me = shell.data
        co = np.empty(len(me.vertices) * 3)
        me.vertices.foreach_get("co", co)
        m = float(np.abs(co.reshape(-1, 3)[:, 1]).max())
        for v, _f in lips.values():
            m = max(m, max(abs(p[1]) for p in v))
        return m

    def split(self, shell):
        """One object per panel id present in `shell`."""
        me = shell.data
        vals = np.empty(len(me.polygons), np.int32)
        me.attributes["panel"].data.foreach_get("value", vals)
        out = {}
        for pid in sorted(set(vals.tolist())):
            name = self.PANELS[pid]
            bm = bmesh.new()
            bm.from_mesh(me)
            layer = bm.faces.layers.int.get("panel")
            bmesh.ops.delete(bm, geom=[f for f in bm.faces if f[layer] != pid], context="FACES")
            bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-6)
            bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
            nme = bpy.data.meshes.new(f"body_{name}" if not name.startswith(("glass", "wheel_well", "duct_")) else name)
            bm.to_mesh(nme)
            bm.free()
            for m in me.materials:
                nme.materials.append(m)
            ob = bpy.data.objects.new(nme.name, nme)
            geom.link(ob)
            prune_material_slots(ob)
            geom.smooth(ob, 40.0)
            out[name] = ob
        return out

    def normal_source(self, shell):
        """Smooth reference normals of the uncut shell: a BVH over its
        triangles and its vertex normals."""
        me = shell.data
        me.calc_loop_triangles()
        co = [v.co.copy() for v in me.vertices]
        vn = [v.normal.copy() for v in me.vertices]
        tris = [tuple(t.vertices) for t in me.loop_triangles]
        return BVHTree.FromPolygons(co, tris), co, vn, tris

    def transfer_normals(self, ob, source, skip_material=None):
        """Custom split normals on `ob` interpolated from the uncut analytic
        shell: the boolean's sliver triangles and the shut-line flanges
        would otherwise shade in streaks. Faces with `skip_material` keep
        their flat normal."""
        bvh, co, vn, tris = source
        me = ob.data
        names = [m.name if m else None for m in me.materials]
        skips = skip_material if isinstance(skip_material, (set, list, tuple)) else {skip_material}
        skip_idx = {i for i, n in enumerate(names) if n in skips}
        mw = ob.matrix_world
        normals = [None] * len(me.loops)
        for poly in me.polygons:
            if poly.material_index in skip_idx:
                for li in poly.loop_indices:
                    normals[li] = poly.normal.copy()
                continue
            for li in poly.loop_indices:
                p = mw @ me.vertices[me.loops[li].vertex_index].co
                loc, _n, idx, _d = bvh.find_nearest(p)
                if idx is None:
                    normals[li] = poly.normal.copy()
                    continue
                a, b, c = tris[idx]
                n = barycentric_transform(loc, co[a], co[b], co[c], vn[a], vn[b], vn[c])
                normals[li] = (mw.to_3x3().inverted() @ n).normalized()
        me.normals_split_custom_set([tuple(n) for n in normals])

    def shut_lines(self, ob, gap, depth, gap_material):
        """Pull the panel's open edges back by gap/2 along the surface and
        turn them down `depth` into the body: a dark flange, so panels
        read as separate pieces with a visible shut line."""
        if gap <= 0 and depth <= 0:
            return
        me = ob.data
        if gap_material.name not in [m.name for m in me.materials if m]:
            me.materials.append(gap_material)
        slot = [m.name if m else None for m in me.materials].index(gap_material.name)
        bm = bmesh.new()
        bm.from_mesh(me)
        bm.normal_update()
        boundary = [e for e in bm.edges if e.is_boundary]
        if not boundary:
            bm.free()
            return
        acc = {}
        for e in boundary:
            f = e.link_faces[0]
            a, b = e.verts
            ev = (b.co - a.co)
            if ev.length < 1e-9:
                continue
            perp = f.normal.cross(ev).normalized()
            mid = (a.co + b.co) / 2
            if perp.dot(f.calc_center_median() - mid) < 0:
                perp = -perp
            for v in (a, b):
                acc.setdefault(v, Vector()).__iadd__(perp)
        normals = {v: v.normal.copy() for v in acc}
        for v, dvec in acc.items():
            if dvec.length > 1e-9:
                v.co += dvec.normalized() * (gap / 2)
        res = bmesh.ops.extrude_edge_only(bm, edges=boundary)
        new_verts = [g for g in res["geom"] if isinstance(g, bmesh.types.BMVert)]
        new_faces = set()
        for nv_ in new_verts:
            for e in nv_.link_edges:
                o = e.other_vert(nv_)
                if o in normals:
                    nv_.co = o.co - normals[o] * depth
                    break
            for f in nv_.link_faces:
                new_faces.add(f)
        for f in new_faces:
            f.material_index = slot
            f.smooth = False
        bm.to_mesh(me)
        bm.free()


def prune_material_slots(ob):
    """Drop material slots no face uses, remapping indices."""
    me = ob.data
    if not me.polygons:
        return
    idx = np.empty(len(me.polygons), np.int32)
    me.polygons.foreach_get("material_index", idx)
    used = sorted(set(idx.tolist()))
    mats = [me.materials[i] for i in used]
    remap = {old: new for new, old in enumerate(used)}
    me.materials.clear()
    for m in mats:
        me.materials.append(m)
    me.polygons.foreach_set("material_index", np.asarray([remap[i] for i in idx], np.int32))
