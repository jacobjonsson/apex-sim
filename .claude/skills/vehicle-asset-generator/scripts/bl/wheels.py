"""Wheels, tires, brakes and suspension.

Wheel parts are built in the left wheel's own frame (x forward, y along
the axle outboard, z up, origin at the wheel centre) and mirrored for
the right side. Per corner:

    corner_XX (empty at the wheel centre; steers, does not spin)
      upright_XX, caliper_XX
      wheel_XX (empty; spins about local y)
        tire_XX, rim_XX, brake_disc_XX
"""

import math

import numpy as np
from mathutils import Matrix

import geom


def tire_profile(R, w, rr, shoulder, bulge, n=12):
    """Closed (r, a) loop of a slick: inner bead, sidewall, shoulder,
    tread, shoulder, sidewall, outer bead, bead seat back."""
    bead_a = min(w * 0.46, w / 2 - 0.01)
    side_a = w / 2 - shoulder * 0.35
    pts = []
    # Inboard sidewall, bead to shoulder.
    for k in range(n + 1):
        t = k / n
        r = rr + 0.006 + t * (R - shoulder - rr - 0.006)
        a = -(bead_a + (side_a - bead_a) * min(1, t * 2.5) + bulge * math.sin(math.pi * t))
        pts.append((r, a))
    # Shoulder arc and tread (slight crown).
    for k in range(1, 7):
        th = math.pi / 2 * k / 6
        pts.append((R - shoulder + shoulder * math.sin(th), -(side_a - shoulder * (1 - math.cos(th)) * 0.9)))
    tread_half = side_a - shoulder * 0.9
    for k in range(1, 8):
        a = -tread_half + 2 * tread_half * k / 8
        crown = 0.002 * (1 - (a / tread_half) ** 2)
        pts.append((R + crown, a))
    for k in range(0, 6):
        th = math.pi / 2 * (6 - k) / 6
        pts.append((R - shoulder + shoulder * math.sin(th), side_a - shoulder * (1 - math.cos(th)) * 0.9))
    for k in range(n + 1):
        t = 1 - k / n
        r = rr + 0.006 + t * (R - shoulder - rr - 0.006)
        a = bead_a + (side_a - bead_a) * min(1, t * 2.5) + bulge * math.sin(math.pi * t)
        pts.append((r, a))
    # Bead seat (inside surface) back to the start.
    pts.append((rr + 0.002, bead_a * 0.5))
    pts.append((rr + 0.002, -bead_a * 0.5))
    pts.append(pts[0])
    return pts


def oriented_loft(centers, udirs, vdirs, section, scales=None, cap=True):
    """Loft a 2D section placed at each centre in the plane (udir, vdir)."""
    rings = []
    for i, c in enumerate(centers):
        su, sv = scales[i] if scales is not None else (1.0, 1.0)
        rings.append([np.asarray(c) + np.asarray(udirs[i]) * a * su + np.asarray(vdirs[i]) * b * sv for a, b in section])
    return geom.loft_rings(rings, cap, cap)


def spoke(theta0, dtheta, r0, r1, a0, a1, w0, w1, depth, n=10):
    """One spoke from radius r0 (axial a0) to r1 (a1), its angle drifting
    by dtheta towards the rim (split spokes)."""
    centers, ud, vd, sc = [], [], [], []
    sec = geom.rounded_rect(1.0, 1.0, 0.25, 2)
    for k in range(n + 1):
        t = k / n
        th = theta0 + dtheta * t * t
        r = r0 + (r1 - r0) * t
        a = a0 + (a1 - a0) * (1 - (1 - t) ** 2)
        c, s = math.cos(th), math.sin(th)
        centers.append((r * c, a, r * s))
        ud.append((-s, 0, c))
        vd.append((0, 1, 0))
        sc.append((w0 + (w1 - w0) * t, depth))
    return oriented_loft(centers, ud, vd, sec, sc)


def merge(parts):
    verts, faces = [], []
    for v, f in parts:
        base = len(verts)
        verts += list(v)
        faces += [tuple(i + base for i in ff) for ff in f]
    return verts, faces


def mirror_y(verts, faces):
    return [(x, -y, z) for x, y, z in verts], [tuple(reversed(f)) for f in faces]


class WheelBuilder:
    def __init__(self, spec, quality, mats):
        self.spec = spec
        self.q = quality
        self.m = mats
        self.seg = quality["round_segments"]

    def tire(self, w):
        t = self.spec["wheels"]["tire"]
        prof = tire_profile(w["radius"], w["width"], w["rim_radius"], t["shoulder_radius"], t["sidewall_bulge"])
        v, f, uv = geom.lathe(prof, self.seg)
        return v, f, uv

    def rim(self, w):
        rs = self.spec["wheels"]["rim"]
        rr = w["rim_radius"]
        rw = min(w["rim_width"], w["width"] * 0.98)
        ao, ai = rw / 2, -rw / 2
        barrel = [(rr + 0.011, ao), (rr + 0.011, ao - 0.009), (rr - 0.001, ao - 0.015), (rr - 0.001, ai + 0.012),
                  (rr + 0.009, ai + 0.006), (rr + 0.009, ai), (rr - 0.012, ai), (rr - 0.014, ao - 0.03),
                  (rr - 0.006, ao - 0.004), (rr + 0.011, ao)]
        parts = []
        v, f, _ = geom.lathe(barrel, self.seg, uv=False)
        parts.append((v, f))
        n = rs["spokes"]
        depth = rs["spoke_depth"]
        r_hub = 0.075
        r_rim = rr - 0.010
        a_hub = ao - depth
        a_rim = ao - 0.014
        for k in range(n):
            th = 2 * math.pi * k / n
            if rs["style"] == "split":
                half = math.pi / n * 0.42
                for sgn in (-1, 1):
                    parts.append(spoke(th, sgn * half, r_hub + 0.01, r_rim, a_hub, a_rim, 0.022, 0.016, 0.026))
            else:
                parts.append(spoke(th, 0.0, r_hub + 0.01, r_rim, a_hub, a_rim, 0.034, 0.024, 0.028))
        hub = [(0.0, a_hub + 0.012), (0.05, a_hub + 0.012), (r_hub + 0.012, a_hub + 0.004), (r_hub + 0.012, a_hub - 0.03),
               (0.06, a_hub - 0.05), (0.0, a_hub - 0.05)]
        v, f, _ = geom.lathe(hub, max(24, self.seg // 2), uv=False)
        parts.append((v, f))
        rim_v, rim_f = merge(parts)
        nut = []
        if rs.get("center_lock", True):
            nut_prof = [(0.0, a_hub + 0.045), (0.022, a_hub + 0.045), (0.034, a_hub + 0.035), (0.034, a_hub + 0.012), (0.0, a_hub + 0.012)]
            v, f, _ = geom.lathe(nut_prof, 6, uv=False)
            nut = (v, f)
        return (rim_v, rim_f), nut, a_hub

    def disc(self, w, axle):
        b = self.spec["wheels"]["brakes"]
        r = b[f"{axle}_disc_diameter"] / 2
        t = b[f"{axle}_disc_thickness"]
        ri = r * 0.62
        prof = [(ri, -t / 2), (r, -t / 2), (r, t / 2), (ri, t / 2), (ri, -t / 2)]
        v, f, uv = geom.lathe(prof, self.seg)
        return v, f, uv, r, t

    def bell(self, r_disc, t, a_hub):
        ri = r_disc * 0.62
        prof = [(ri + 0.004, t / 2), (ri - 0.006, t / 2 + 0.01), (0.09, a_hub - 0.05), (0.06, a_hub - 0.05), (0.06, a_hub - 0.058),
                (0.09, a_hub - 0.058), (ri - 0.012, t / 2 + 0.004), (ri + 0.004, t / 2)]
        v, f, _ = geom.lathe(prof, max(24, self.seg // 2), uv=False)
        return v, f

    def caliper(self, w, r_disc, t, pistons):
        rr = w["rim_radius"]
        r_out = min(r_disc + 0.02, rr - 0.024)
        r_in = r_disc - 0.06
        a0, a1 = -t / 2 - 0.026, t / 2 + 0.026
        span = math.radians(28 + 4 * pistons)
        phic = math.radians(165)
        sec = geom.rounded_rect(r_out - r_in, a1 - a0, 0.008, 3)
        centers, ud, vd = [], [], []
        n = 12
        for k in range(n + 1):
            phi = phic - span / 2 + span * k / n
            c, s = math.cos(phi), math.sin(phi)
            rm = 0.5 * (r_in + r_out)
            centers.append((rm * c, 0.5 * (a0 + a1), rm * s))
            ud.append((c, 0, s))
            vd.append((0, 1, 0))
        return oriented_loft(centers, ud, vd, sec)

    def upright(self):
        v, f = geom.extrude_outline([(-0.05, -0.15), (0.05, -0.15), (0.065, 0.0), (0.05, 0.15), (-0.05, 0.15), (-0.065, 0.0)], 0.07, "xz", -0.085)
        return v, f
