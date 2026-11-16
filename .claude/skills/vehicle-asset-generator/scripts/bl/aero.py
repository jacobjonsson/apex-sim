"""Aerodynamic parts, mirrors and surface patches (lights, intakes,
louvres). Everything is placed against the finished body by ray casts
into its BVH, so parts follow the body when its stations change.

None of this models aerodynamics: shapes are visual, and no coefficient
is derived from them.
"""

import math

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

import geom


def naca4(m, p, t, n=36):
    """NACA 4-digit section, unit chord: closed loop of (c, z), c from the
    leading edge (0) to the trailing edge (1); upper surface then lower."""
    beta = np.linspace(0, math.pi, n)
    c = 0.5 * (1 - np.cos(beta))
    yt = 5 * t * (0.2969 * np.sqrt(c) - 0.1260 * c - 0.3516 * c ** 2 + 0.2843 * c ** 3 - 0.1036 * c ** 4)
    yc = np.where(c < p, m / p ** 2 * (2 * p * c - c ** 2), m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * c - c ** 2))
    dyc = np.where(c < p, 2 * m / p ** 2 * (p - c), 2 * m / (1 - p) ** 2 * (p - c))
    th = np.arctan(dyc)
    xu, zu = c - yt * np.sin(th), yc + yt * np.cos(th)
    xl, zl = c + yt * np.sin(th), yc - yt * np.cos(th)
    upper = list(zip(xu[::-1], zu[::-1]))  # TE -> LE
    lower = list(zip(xl[1:], zl[1:]))  # LE -> TE
    pts = upper + lower[:-1]
    return pts


class Aero:
    def __init__(self, spec, body, bvh, mats, quality):
        self.spec = spec
        self.body = body
        self.bvh = bvh
        self.m = mats
        self.q = quality
        self.d = spec["derived"]
        self.a = spec["aero"]

    def hit(self, origin, direction, dist=20.0):
        loc, nor = geom.raycast(self.bvh, origin, direction, dist)
        return loc, nor

    # ------------------------------------------------------------ splitter

    def splitter(self):
        s = self.a["splitter"]
        wf = self.d["wheels"]["FL"]
        x_back = wf["center"][0] + wf["radius"] + self.spec["body"]["arches"]["clearance"] + 0.04
        z_cast = max(s["z"] + 0.06, self.body.ride(self.d["x_nose"]) + 0.08)
        pts = []
        for phi in np.linspace(-math.pi / 2, math.pi / 2, 41):
            d = Vector((math.cos(phi), math.sin(phi), 0.0))
            loc, _ = self.hit((x_back, 0.0, z_cast), d)
            if loc is None:
                continue
            fwd = max(math.cos(phi), 0.0)
            prot = s["protrusion"] * fwd ** 0.7
            pts.append((loc.x + d.x * prot, loc.y + d.y * prot))
        pts = [(x_back, pts[0][1])] + pts + [(x_back, pts[-1][1])]
        # Counter-clockwise for extrude_outline in xy.
        if geom.polygon_area(pts) < 0:
            pts = pts[::-1]
        v, f = geom.extrude_outline(pts, s["thickness"], "xy", s["z"])
        return {"aero_splitter": (v, f, "carbon")}

    def dive_planes(self):
        dp = self.a["dive_planes"]
        out = {}
        xn = self.d["x_nose"]
        for k in range(dp["count_per_side"]):
            x = xn - 0.16 - 0.11 * k
            z = 0.30 + 0.10 * k
            loc, _ = self.hit((x, 3.0, z), (0, -1, 0))
            if loc is None:
                continue
            c, sp = dp["chord"] * (1 - 0.15 * k), dp["span"] * (1 - 0.1 * k)
            outline = [(c / 2, -0.015), (c / 2 - 0.035, sp), (-c / 2 + 0.02, sp), (-c / 2, -0.015)]
            v, f = geom.extrude_outline(outline, 0.004, "xy", 0.0)
            M = Matrix.Translation((x, loc.y, z)) @ Matrix.Rotation(math.radians(12), 4, "X") @ Matrix.Rotation(math.radians(-8), 4, "Y")
            v = [tuple(M @ Vector(p)) for p in v]
            out[f"aero_dive_plane_L{k + 1}"] = (v, f, "carbon")
            vr = [(x_, -y_, z_) for x_, y_, z_ in v]
            out[f"aero_dive_plane_R{k + 1}"] = (vr, [tuple(reversed(ff)) for ff in f], "carbon")
        return out

    # ------------------------------------------------------------ diffuser

    def diffuser(self):
        df = self.a["diffuser"]
        xt = self.d["x_tail"]
        x0 = xt + df["length"]
        wr = self.d["wheels"]["RL"]
        inner = abs(wr["center"][1]) - wr["width"] / 2 - 0.04
        half = min(df["width_fraction"] * self.d["half_width"], inner)
        nx, ny = 14, 12
        xs = np.linspace(x0, xt + 0.005, nx)
        ys = np.linspace(-half, half, ny)
        top = np.zeros((nx, ny))
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                loc, _ = self.hit((x, y, -1.0), (0, 0, 1))
                top[i, j] = (loc.z if loc is not None else self.body.ride(x)) - 0.004
        th = 0.006
        verts = []
        for i in range(nx):
            for j in range(ny):
                verts.append((xs[i], ys[j], top[i, j]))
        for i in range(nx):
            for j in range(ny):
                verts.append((xs[i], ys[j], top[i, j] - th))
        faces = geom.grid_faces(nx, ny, flip=False)
        faces += geom.grid_faces(nx, ny, offset=nx * ny, flip=True)
        o = nx * ny
        for i in range(nx - 1):
            for j in (0, ny - 1):
                a, b = i * ny + j, (i + 1) * ny + j
                faces.append((a, b, b + o, a + o) if j == 0 else (a, a + o, b + o, b))
        for j in range(ny - 1):
            for i in (0, nx - 1):
                a, b = i * ny + j, i * ny + j + 1
                faces.append((a, a + o, b + o, b) if i == 0 else (a, b, b + o, a + o))
        out = {"aero_diffuser": (verts, faces, "carbon")}
        n = df["strakes"]
        for k in range(n):
            y = -half * 0.8 + 1.6 * half * (k + 0.5) / n if n > 1 else 0.0
            j = int(np.argmin(np.abs(ys - y)))
            z_throat = float(top[:, j].min()) - th - 0.012
            prof = [(xs[i], top[i, j] - th + 0.001) for i in range(nx)]
            outline = [(xs[0], z_throat), (xs[-1], z_throat)] + prof[::-1]
            if geom.polygon_area(outline) < 0:
                outline = outline[::-1]
            v, f = geom.extrude_outline(outline, 0.008, "xz", y)
            out[f"aero_diffuser_strake_{k + 1}"] = (v, f, "carbon")
        return out

    def side_skirts(self):
        sk = self.a["side_skirts"]
        wf, wr = self.d["wheels"]["FL"], self.d["wheels"]["RL"]
        cl = self.spec["body"]["arches"]["clearance"]
        xa = wf["center"][0] - wf["radius"] - cl - 0.01
        xb = wr["center"][0] + wr["radius"] + cl + 0.01
        out = {}
        for side, tag in ((1, "L"), (-1, "R")):
            rings = []
            for x in np.linspace(xb, xa, 24):
                zf = self.body.ride(x)
                loc, _ = self.hit((x, side * 3.0, zf + 0.035), (0, -side, 0))
                yb = abs(loc.y) if loc is not None else self.d["half_width"] * 0.9
                y0, y1 = yb - 0.02, yb + sk["depth"]
                z0, z1 = zf - 0.005, zf + sk["height"]
                sec = [(y0, z0), (y1 - 0.01, z0), (y1, z0 + 0.012), (y1, z1 - 0.02), (y0, z1)]
                rings.append([(x, side * yy, zz) for yy, zz in sec])
            v, f = geom.loft_rings(rings)
            out[f"aero_side_skirt_{tag}"] = (v, f, "carbon")
        return out

    # ------------------------------------------------------------ rear wing

    def wing_geometry(self):
        w = self.a["rear_wing"]
        c, alpha = w["chord"], math.radians(w["aoa_deg"])
        prof = naca4(w["camber"], 0.4, w["thickness_ratio"], 40)
        x_te = self.body.x_of_u(w["trailing_edge_u"])
        pts = []
        for cc, zz in prof:
            rx, rz = -cc * c, -zz * c  # inverted: suction side down
            x = rx * math.cos(alpha) + rz * math.sin(alpha)
            z = -rx * math.sin(alpha) + rz * math.cos(alpha)
            pts.append((x, z))
        pts = np.array(pts)
        te_rel = pts[np.argmin(pts[:, 0])]
        x_le = float(x_te) - te_rel[0]
        top_rel = max(pts[:, 1].max(), te_rel[1] + w["gurney"])
        z_le = w["top_z"] - top_rel
        P = np.column_stack([pts[:, 0] + x_le, pts[:, 1] + z_le])
        return P, x_le, z_le, float(x_te)

    def rear_wing(self):
        w = self.a["rear_wing"]
        P, x_le, z_le, x_te = self.wing_geometry()
        span = w["span"]
        rings = [[(x, y, z) for x, z in P] for y in np.linspace(-span / 2, span / 2, 9)]
        v, f = geom.loft_rings(rings)
        out = {"aero_wing_main": (v, f, "carbon")}
        te = P[np.argmin(P[:, 0])]
        g = w["gurney"]
        gv, gf = geom.extrude_outline([(te[0] - 0.0, te[1] - 0.004), (te[0] + 0.003, te[1] - 0.004), (te[0] + 0.003, te[1] + g), (te[0], te[1] + g)], span, "xz", 0.0)
        out["aero_wing_gurney"] = (gv, gf, "carbon")
        ep = w["endplate"]
        top = w["top_z"] + 0.06
        bot = top - ep["height"]
        xf = x_le + 0.05
        xr = xf - ep["length"]
        outline = [(xf, top - 0.03), (xf - 0.03, top), (xr + 0.02, top), (xr, top - 0.02), (xr, bot + 0.04), (xr + 0.06, bot), (xf - 0.12, bot + 0.02), (xf, bot + 0.16)]
        if geom.polygon_area(outline) < 0:
            outline = outline[::-1]
        for side, tag in ((1, "L"), (-1, "R")):
            ev, ef = geom.extrude_outline(outline, ep["thickness"], "xz", side * (span / 2 + ep["thickness"] / 2))
            out[f"aero_wing_endplate_{tag}"] = (ev, ef, "carbon")
        mt = w["mounts"]
        for side, tag in ((1, "L"), (-1, "R")):
            y = side * mt["spacing"] / 2
            mv, mf = self.mount(P, x_le, x_te, y, mt)
            if mv:
                out[f"aero_wing_mount_{tag}"] = (mv, mf, "carbon")
        return out

    def mount(self, P, x_le, x_te, y, mt):
        c = x_le - x_te
        if mt["style"] == "pedestal":
            xm = x_le - 0.45 * c
            loc, _ = self.hit((xm, y, 3.0), (0, 0, -1))
            if loc is None:
                return None, None
            under = P[(P[:, 0] < xm + 0.03) & (P[:, 0] > xm - 0.03)][:, 1].min()
            outline = [(xm + mt["chord"] / 2, loc.z - 0.01), (xm - mt["chord"] / 2, loc.z - 0.01), (xm - 0.04, under + 0.01), (xm + 0.04, under + 0.01)]
            if geom.polygon_area(outline) < 0:
                outline = outline[::-1]
            return geom.extrude_outline(outline, mt["thickness"], "xz", y)
        x_base = x_le + 0.14
        loc, _ = self.hit((x_base, y, 3.0), (0, 0, -1))
        if loc is None:
            return None, None
        x_hook = x_le - 0.42 * c
        upper = P[P[:, 1] > np.median(P[:, 1])]
        z_hook = float(np.interp(x_hook, upper[:, 0][np.argsort(upper[:, 0])], upper[:, 1][np.argsort(upper[:, 0])]))
        top = float(P[:, 1].max())
        ctrl = [(x_base, loc.z - 0.02), (x_base - 0.03, loc.z + 0.10), (x_hook + 0.08, top + 0.035), (x_hook, top + 0.04), (x_hook - 0.02, z_hook + 0.005)]
        pts, _ = geom.catmull_rom(ctrl, [6, 8, 4, 4])
        n = len(pts)
        left, right = [], []
        for i in range(n):
            t = pts[min(i + 1, n - 1)] - pts[max(i - 1, 0)]
            t = t / (np.linalg.norm(t) + 1e-12)
            nrm = np.array([-t[1], t[0]])
            w = mt["chord"] * (1 - i / (n - 1)) + 0.05 * (i / (n - 1))
            left.append(pts[i] + nrm * w / 2)
            right.append(pts[i] - nrm * w / 2)
        outline = [tuple(p) for p in left] + [tuple(p) for p in right[::-1]]
        if geom.polygon_area(outline) < 0:
            outline = outline[::-1]
        return geom.extrude_outline(outline, mt["thickness"], "xz", y)

    # ------------------------------------------------------------ mirrors

    def mirrors(self):
        mr = self.spec["mirrors"]
        x = float(self.body.x_of_u(mr["u"]))
        st = self.body.station(x)
        z_base = st["c5z"] * self.body.H
        z = z_base + mr["z_above_belt"]
        out = {}
        for side, tag in ((1, "L"), (-1, "R")):
            loc, _ = self.hit((x, side * 3.0, z_base - 0.02), (0, -side, 0))
            if loc is None:
                continue
            ys = abs(loc.y)
            yc = ys + mr["outboard"]
            w, h = mr["width"], mr["height"]
            rings = []
            for k, (dx, s) in enumerate(((0.07, 0.35), (0.055, 0.75), (0.03, 0.95), (0.0, 1.0), (-0.045, 1.0))):
                sec = geom.rounded_rect(w * s, h * s, 0.03 * s, 3)
                rings.append([(x + dx, side * (yc + a), z + b) for a, b in sec])
            v, f = geom.loft_rings(rings)
            out[f"mirror_housing_{tag}"] = (v, f, "carbon")
            gw, gh = w * 0.9, h * 0.82
            xg = x - 0.046
            gv = [(xg, side * (yc - gw / 2), z - gh / 2), (xg, side * (yc + gw / 2), z - gh / 2), (xg, side * (yc + gw / 2), z + gh / 2), (xg, side * (yc - gw / 2), z + gh / 2)]
            gf = [(0, 1, 2, 3) if side < 0 else (3, 2, 1, 0)]
            out[f"mirror_glass_{tag}"] = (gv, gf, "mirror")
            stalk = [(x + 0.01, side * (ys - 0.02), z_base - 0.02), (x + 0.005, side * (ys + 0.04), z - 0.03), (x + 0.0, side * (yc - w * 0.3), z - 0.01)]
            sv, sf = geom.sweep(stalk, geom.rounded_rect(0.05, 0.016, 0.006, 2))
            out[f"mirror_stalk_{tag}"] = (sv, sf, "carbon")
            # Toe the housing and glass in, half way from straight back
            # towards the driver's eye (as a mirror is set for a rear view).
            e = self.spec["cockpit"]["eye"]
            ey = (1 if self.spec["cockpit"]["driver_side"] == "left" else -1) * abs(e["y"])
            to_eye = math.atan2(ey - side * yc, x - e["x"])  # angle from straight back (-x)
            R = Matrix.Translation((x, side * yc, z)) @ Matrix.Rotation(-0.5 * to_eye, 4, "Z") @ Matrix.Translation((-x, -side * yc, -z))
            for k in (f"mirror_housing_{tag}", f"mirror_glass_{tag}"):
                vv, ff, mm = out[k]
                out[k] = ([tuple(R @ Vector(p)) for p in vv], ff, mm)
        return out

    # ------------------------------------------------------------ patches

    def patch(self, outline, plane, direction, offset, step=0.008):
        """A surface-conforming patch: a convex outline in a projection
        plane, gridded, clipped to the outline and dropped onto the body
        along `direction`. plane 'yz' (outline (y, z)), 'xz' or 'xy'."""
        P = np.asarray(outline, float)
        if geom.polygon_area(P) < 0:
            P = P[::-1]
        lo, hi = P.min(0), P.max(0)
        na = max(2, int(math.ceil((hi[0] - lo[0]) / step)) + 1)
        nb = max(2, int(math.ceil((hi[1] - lo[1]) / step)) + 1)
        bm = bmesh.new()
        grid = [[bm.verts.new(self._p3(lo[0] + (hi[0] - lo[0]) * i / (na - 1), lo[1] + (hi[1] - lo[1]) * j / (nb - 1), plane)) for j in range(nb)] for i in range(na)]
        for i in range(na - 1):
            for j in range(nb - 1):
                bm.faces.new((grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]))
        for k in range(len(P)):
            a, b = P[k], P[(k + 1) % len(P)]
            e = b - a
            n2 = np.array([e[1], -e[0]])  # outward for CCW
            co = self._p3(a[0], a[1], plane)
            no = self._p3(n2[0], n2[1], plane, 0.0)
            bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=co, plane_no=no, clear_outer=True)
        dvec = Vector(direction).normalized()
        miss = []
        for v in bm.verts:
            loc, nor = self.hit(Vector(v.co) - dvec * 10.0, dvec, 30.0)
            if loc is None:
                miss.append(v)
            else:
                v.co = loc + nor * offset
        bmesh.ops.delete(bm, geom=miss, context="VERTS")
        bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        for f in bm.faces:
            if f.normal.dot(-dvec) < 0:
                f.normal_flip()
        verts = [tuple(v.co) for v in bm.verts]
        bm.verts.index_update()
        faces = [tuple(v.index for v in f.verts) for f in bm.faces]
        bm.free()
        return verts, faces

    @staticmethod
    def _p3(a, b, plane, c=0.0):
        if plane == "yz":
            return Vector((c, a, b))
        if plane == "xz":
            return Vector((a, c, b))
        return Vector((a, b, c))

    def lights_and_intakes(self):
        L = self.spec["lights"]
        out = {}

        def both(name, outline, plane, direction, mat, offset):
            pts = np.asarray(outline, float)
            yi = 1 if plane == "xy" else 0  # which outline coordinate is y
            centred = pts[:, yi].min() < 0 < pts[:, yi].max()
            if centred:
                v, f = self.patch(pts, plane, direction, offset)
                if f:
                    out[name] = (v, f, mat)
                return
            for side, tag in ((1, "L"), (-1, "R")):
                p = pts.copy()
                p[:, yi] *= side
                v, f = self.patch(p, plane, direction, offset)
                if f:
                    out[f"{name}_{tag}"] = (v, f, mat)

        if L["headlights"]["enabled"]:
            hl = np.asarray(L["headlights"]["outline_yz"], float)
            both("light_head", hl, "yz", (-1, 0, 0), "light_housing", L["headlights"]["offset"])
            # Daytime running light: a slim strip along the housing's top.
            c = hl.mean(0)
            top = hl[:, 1].max()
            drl = np.column_stack([c[0] + (hl[:, 0] - c[0]) * 0.82, top - 0.012 - (top - hl[:, 1]) * 0.22])
            both("light_drl", drl, "yz", (-1, 0, 0), "headlight", L["headlights"]["offset"] + 0.0015)
        if L["taillights"]["enabled"]:
            both("light_tail", L["taillights"]["outline_yz"], "yz", (1, 0, 0), "taillight", L["taillights"]["offset"])
        for ex in self.spec.get("exhausts", []):
            for side, tag in ((1, "L"), (-1, "R")) if ex.get("mirror", True) else ((1, ""),):
                y, z, r = side * ex["y"], ex["z"], ex["radius"]
                loc, _n = self.hit((-10.0, y, z), (1, 0, 0))
                if loc is None:
                    continue
                x0 = loc.x + ex.get("protrude", 0.01)
                prof = [(r, 0.0), (r, 0.18), (r - 0.004, 0.18), (r - 0.004, 0.0)]
                v, f, _uv = geom.lathe(prof + [prof[0]], 24, axis="x")
                v = [(x0 - a_, y + b_, z + c_) for a_, b_, c_ in v]
                out[f"exhaust{('_' + tag) if tag else ''}"] = (v, f, "exhaust")
        lv = self.spec["body"]["louvres"]
        if lv["enabled"]:
            x0, x1 = (float(self.body.x_of_u(u)) for u in lv["u"])
            xa, xb = min(x0, x1), max(x0, x1)
            yc = self.d["half_width"] * 0.74
            outline = [(xa, yc - lv["width"] / 2), (xb, yc - lv["width"] / 2), (xb, yc + lv["width"] / 2), (xa, yc + lv["width"] / 2)]
            both("vent_louvre", outline, "xy", (0, 0, -1), "grille", 0.002)
            for side, tag in ((1, "L"), (-1, "R")):
                parts = []
                for k in range(lv["count"]):
                    x = xa + (xb - xa) * (k + 0.5) / lv["count"]
                    loc, nor = self.hit((x, side * yc, 3.0), (0, 0, -1))
                    if loc is None:
                        continue
                    sv, sf = geom.extrude_outline([(-0.012, -0.002), (0.012, -0.002), (0.012, 0.004), (-0.012, 0.01)], lv["width"] * 0.96, "xz", 0.0)
                    M = Matrix.Translation(loc + nor * 0.004) @ Matrix.Rotation(math.radians(-25), 4, "Y")
                    sv = [tuple(M @ Vector((p[0], p[1] + 0.0, p[2]))) for p in sv]
                    parts.append((sv, sf))
                if parts:
                    vv, ff = [], []
                    for sv, sf in parts:
                        base = len(vv)
                        vv += sv
                        ff += [tuple(i + base for i in fz) for fz in sf]
                    out[f"vent_louvre_slats_{tag}"] = (vv, ff, "carbon")
        return out
