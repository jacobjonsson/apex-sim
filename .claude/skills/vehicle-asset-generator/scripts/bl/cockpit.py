"""Cockpit: inner shell (seen through the glass, faces inwards), dash
and display, steering wheel on its column, bucket seat, roll cage,
pedals, and the driver's eye point.

Everything is placed from the body's own sections, so the cockpit
follows the greenhouse when the body changes.
"""

import math

import numpy as np
from mathutils import Matrix, Vector

import geom


class Cockpit:
    def __init__(self, spec, body, quality):
        self.spec = spec
        self.body = body
        self.c = spec["cockpit"]
        self.q = quality
        self.d = spec["derived"]
        self.side = 1 if self.c["driver_side"] == "left" else -1

    def inner_point(self, x, v, side, inset):
        """Point on the body section at (x, v), moved `inset` inwards."""
        pts, params = self.body.section(x)
        params = np.asarray(params)
        y = np.interp(v, params, pts[:, 0])
        z = np.interp(v, params, pts[:, 1])
        k = int(np.clip(np.searchsorted(params, v), 1, len(params) - 1))
        t = pts[k] - pts[k - 1]
        t = t / (np.linalg.norm(t) + 1e-12)
        n_in = np.array([-t[1], t[0]])  # left of the bottom->top direction: inwards
        p = np.array([y, z]) + n_in * inset
        return (x, side * max(p[0], 0.0), p[1])

    def shell(self):
        """Inner skin between the bulkhead and the firewall, offset 30 mm
        in from the body, with the glass areas left open, faces inwards."""
        b = self.body
        x0 = float(b.x_of_u(self.c["bulkhead_u"]))
        x1 = float(b.x_of_u(self.c["firewall_u"]))
        X = [x for x in b.x_samples() if x0 <= x <= x1]
        X = sorted(set([x0] + X + [x1]))
        inset = 0.03
        rings, vparams = [], None
        for x in X:
            pts, params = b.section(x)
            vparams = params
            half = [self.inner_point(x, v, 1, inset) for v in params]
            ring = half + [(p[0], -p[1], p[2]) for p in half[-2:0:-1]]
            rings.append(ring)
        nv_half = len(vparams)
        nr = len(rings[0])
        verts = [p for r in rings for p in r]
        faces = []
        U = b.u_of_x(np.array(X))
        for i in range(len(X) - 1):
            um = 0.5 * (U[i] + U[i + 1])
            for j in range(nr):
                j1 = (j + 1) % nr
                # v and side of this ring segment.
                if j < nv_half - 1:
                    vm, side = 0.5 * (vparams[j] + vparams[j + 1]), 1
                else:
                    k = nr - j
                    vm, side = 0.5 * (vparams[min(k, nv_half - 1)] + vparams[max(k - 1, 0)]), -1
                a, bb, c, d = i * nr + j, (i + 1) * nr + j, (i + 1) * nr + j1, i * nr + j1
                if b.classify(um, vm, side).startswith("glass"):
                    continue
                if 5.0 <= vm < 6.0:
                    cx = 0.25 * sum(verts[k][0] for k in (a, bb, c, d))
                    cz = 0.25 * sum(verts[k][2] for k in (a, bb, c, d))
                    if b.in_dlo(cx, cz + 0.03):
                        continue
                faces.append((a, bb, c, d))
        # Bulkhead (rear) and firewall (front) closing the ends.
        for i, sign in ((0, 1), (len(X) - 1, -1)):
            ci = len(verts)
            ring = rings[i]
            verts.append((X[i], 0.0, float(np.mean([p[2] for p in ring]))))
            for j in range(nr):
                j1 = (j + 1) % nr
                faces.append((i * nr + j, i * nr + j1, ci) if sign > 0 else (i * nr + j1, i * nr + j, ci))
        return verts, faces

    def dash(self):
        c = self.c["dash"]
        xf, xr, zt = c["x_front"], c["x_rear"], c["z_top"]
        outline = [(xf, zt + 0.015), (xr + 0.06, zt), (xr, zt - 0.07), (xr + 0.03, zt - 0.20), (xr + 0.14, zt - 0.34), (xf, zt - 0.36)]
        x_mid = 0.5 * (xf + xr)
        half = abs(self.inner_point(x_mid, 4.6, 1, 0.04)[1])
        if geom.polygon_area(outline) < 0:
            outline = outline[::-1]
        v, f = geom.extrude_outline(outline, 2 * half, "xz", 0.0)
        # Display: a panel in front of the driver, facing the eye.
        e = self.c["eye"]
        y = self.side * abs(e["y"])
        xd = xr + 0.002
        zd = zt - 0.085
        w, h = 0.20, 0.09
        dv = [(xd, y - w / 2, zd - h / 2), (xd, y + w / 2, zd - h / 2), (xd, y + w / 2, zd + h / 2), (xd, y - w / 2, zd + h / 2)]
        df = [(3, 2, 1, 0)]
        return {"cockpit_dash": (v, f, "interior"), "cockpit_display": (dv, df, "display")}

    def steering_wheel(self):
        """In its own frame: x along the column (forwards), the rim in the
        local y-z plane. Returns parts and the node's world matrix."""
        sw = self.c["steering_wheel"]
        D = sw["diameter"]
        w, h = D, D * 0.78
        r_tube = 0.016
        path = geom.rounded_rect(w, h, h * 0.42, 6)
        path = geom.resample_polyline(np.vstack([path, path[:1]]), 48)[:-1]
        n = len(path)
        ring_n = 10
        verts = []
        for k in range(n):
            p = np.array(path[k])
            t = np.array(path[(k + 1) % n]) - np.array(path[k - 1])
            t /= np.linalg.norm(t)
            nrm = np.array([t[1], -t[0]])  # outward of a CCW loop
            for m in range(ring_n):
                a = 2 * math.pi * m / ring_n
                off = nrm * math.cos(a) * r_tube
                verts.append((math.sin(a) * r_tube * 1.25, p[0] + off[0], p[1] + off[1]))
        faces = []
        for k in range(n):
            k1 = (k + 1) % n
            for m in range(ring_n):
                m1 = (m + 1) % ring_n
                faces.append((k * ring_n + m, k1 * ring_n + m, k1 * ring_n + m1, k * ring_n + m1))
        parts = {"cockpit_steering_wheel": (verts, faces, "interior")}
        pv, pf = geom.extrude_outline(geom.rounded_rect(0.20, 0.12, 0.02, 3), 0.035, "yz", 0.012)
        parts["cockpit_steering_wheel_plate"] = (pv, pf, "carbon")
        sv, sf = geom.extrude_outline([(-w / 2 + 0.01, -0.012), (-0.08, -0.016), (-0.08, 0.016), (-w / 2 + 0.01, 0.012)], 0.022, "yz", 0.01)
        sv2 = [(x_, -y_, z_) for x_, y_, z_ in sv]
        parts["cockpit_steering_wheel_spokes"] = (sv + sv2, sf + [tuple(i + len(sv) for i in reversed(f)) for f in sf], "carbon")
        dv = [(-0.0065, -0.06, -0.035), (-0.0065, 0.06, -0.035), (-0.0065, 0.06, 0.035), (-0.0065, -0.06, 0.035)]
        parts["cockpit_steering_wheel_display"] = (dv, [(0, 1, 2, 3)], "display")
        cv, cf = geom.tube([(0.03, 0, 0), (0.40, 0, 0)], 0.022, 12)
        parts["cockpit_steering_column"] = (cv, cf, "suspension")
        a = math.radians(sw["column_angle_deg"])
        e = self.c["eye"]
        R = Matrix.Rotation(a, 4, "Y")  # x forward tilts down for a > 0
        M = Matrix.Translation((sw["x"], self.side * abs(e["y"]), sw["z"])) @ R
        return parts, M

    def seat(self):
        s = self.c["seat"]
        e = self.c["eye"]
        y = self.side * abs(e["y"])
        xb = s["x_back"]
        floor = self.body.ride(xb) + 0.03
        ctrl = [(xb + 0.50, floor + 0.12), (xb + 0.14, floor + 0.06), (xb + 0.01, floor + 0.20), (xb - 0.08, floor + 0.55), (xb - 0.13, floor + s["height"])]
        pts2, _ = geom.catmull_rom(ctrl, [4, 4, 5, 5])
        n = len(pts2)
        rings = []
        W = s["width"]
        tk = 0.025
        for i in range(n):
            p = pts2[i]
            t = pts2[min(i + 1, n - 1)] - pts2[max(i - 1, 0)]
            t = t / (np.linalg.norm(t) + 1e-12)
            nrm = np.array([t[1], -t[0]])  # towards the occupant
            if nrm[1] < 0 and abs(t[0]) > 0.5:
                nrm = -nrm
            f = i / (n - 1)
            side_h = 0.08 + 0.10 * f + (0.10 if f > 0.8 else 0.0)
            hw = W / 2 * (0.92 + 0.08 * f)
            sec = [(-hw, side_h), (-hw, -tk), (hw, -tk), (hw, side_h), (hw - tk, side_h), (hw - tk, 0.0), (-hw + tk, 0.0), (-hw + tk, side_h)]
            ring = []
            for a_, b_ in sec:
                q = np.array([p[0], p[1]]) + nrm * b_
                ring.append((q[0], y + a_, q[1]))
            rings.append(ring)
        v, f = geom.loft_rings(rings)
        return {"cockpit_seat": (v, f, "seat")}

    def roll_cage(self):
        rc = self.c["roll_cage"]
        b = self.body
        ins = rc["inset"]
        r = rc["tube_diameter"] / 2
        x_hoop = float(b.x_of_u(self.c["bulkhead_u"])) + 0.07
        x_rf = float(b.x_of_u(b.pl["u_roof_front"])) - 0.02
        x_cowl = float(b.x_of_u(b.pl["u_cowl"])) - 0.04
        pts, params = b.section(x_hoop)
        vs = np.linspace(1.6, 7.0, 16)
        hoop = [self.inner_point(x_hoop, v, 1, ins) for v in vs]
        hoop = hoop + [(p[0], -p[1], p[2]) for p in hoop[-2::-1]]
        tubes = [hoop]
        for side in (1, -1):
            rail = [self.inner_point(x, 6.0, side, ins) for x in np.linspace(x_hoop, x_rf, 8)]
            down = [self.inner_point(x, v, side, ins) for x, v in zip(np.linspace(x_rf, x_cowl, 6), np.linspace(6.0, 4.8, 6))]
            foot = self.inner_point(x_cowl, 1.6, side, ins)
            tubes.append(rail + down[1:] + [foot])
            # Door bars: a pair from the A-pillar foot to the hoop.
            a0 = self.inner_point(x_cowl + 0.02, 2.4, side, ins + 0.04)
            h0 = self.inner_point(x_hoop, 3.6, side, ins)
            a1 = self.inner_point(x_cowl + 0.02, 3.8, side, ins + 0.06)
            h1 = self.inner_point(x_hoop, 2.4, side, ins)
            tubes.append([a0, h0])
            tubes.append([a1, h1])
            # Rear stay from the hoop top down to behind the bulkhead.
            top = self.inner_point(x_hoop, 6.0, side, ins)
            tubes.append([top, (x_hoop - 0.45, top[1] * 0.8, top[2] - 0.30)])
        # Roof diagonal.
        tubes.append([self.inner_point(x_hoop, 6.0, 1, ins), self.inner_point(x_rf, 6.0, -1, ins)])
        verts, faces = [], []
        for t in tubes:
            pts3 = np.asarray(t, float)
            if len(pts3) > 2:
                pts3 = geom.resample_polyline(pts3, max(6, int(np.sum(np.linalg.norm(np.diff(pts3, axis=0), axis=1)) / 0.05)))
            v, f = geom.tube(pts3, r, 10)
            base = len(verts)
            verts += v
            faces += [tuple(i + base for i in ff) for ff in f]
        return {"cockpit_roll_cage": (verts, faces, "cage")}

    def pedals(self):
        out_v, out_f = [], []
        e = self.c["eye"]
        y0 = self.side * abs(e["y"])
        xp = self.c["dash"]["x_front"] - 0.05
        zf = self.body.ride(xp) + 0.05
        for k, dy in enumerate((-0.09, 0.0, 0.09)):
            v, f = geom.extrude_outline(geom.rounded_rect(0.07 if k else 0.05, 0.09, 0.01, 2), 0.012, "yz", 0.0)
            M = Matrix.Translation((xp, y0 + dy, zf + 0.10)) @ Matrix.Rotation(math.radians(-25), 4, "Y")
            v = [tuple(M @ Vector(p)) for p in v]
            base = len(out_v)
            out_v += v
            out_f += [tuple(i + base for i in ff) for ff in f]
        return {"cockpit_pedals": (out_v, out_f, "suspension")}
