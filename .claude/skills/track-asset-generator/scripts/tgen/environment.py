"""The circuit's surroundings, placed by rules: pit building and control
tower, paddock buildings, grandstands, trees, floodlights and an access
road. All procedural (provenance `procedural`) unless a reconstruction
supplies measured scenery, which it adds instead.

Everything keeps clear of the track: a footprint whose corners come
within the barrier line (plus a margin) of any part of the lap is
dropped.
"""

import math

import numpy as np

from . import geom, model as tm

SPECIES = {
    "temperate": [("broadleaf", 0.6, (9, 22)), ("conifer", 0.4, (10, 26))],
    "boreal": [("conifer", 0.85, (8, 24)), ("broadleaf", 0.15, (6, 14))],
    "mediterranean": [("conifer", 0.55, (6, 14)), ("broadleaf", 0.45, (4, 9))],
    "arid": [("broadleaf", 0.7, (3, 6)), ("conifer", 0.3, (4, 8))],
}


class Clearance:
    """Distance to the lap and how close is too close, per query point."""

    def __init__(self, m, margin):
        self.m = m
        self.idx, self.pts = m.coarse(3.0)
        off = np.maximum(tm.barrier_offsets(m, "left", 3.0), tm.barrier_offsets(m, "right", 3.0))
        self.need = off[self.idx] + margin
        pit = m.elements.get("pit_lane")
        self.pit = np.array(pit["points"])[:, :2] if pit else None
        self.pit_need = (pit["width_m"] / 2 + 4.0) if pit else 0.0

    def ok(self, xy, extra=0.0):
        xy = np.atleast_2d(xy)
        d, j = geom.nearest_points(xy, self.pts[:, :2])
        good = d >= self.need[j] + extra
        if self.pit is not None:
            dp, _ = geom.nearest_points(xy, self.pit)
            good &= dp >= self.pit_need + extra
        return good


def rect(cx, cy, heading, length, depth):
    """Footprint corners of a box `length` along heading, `depth` across."""
    c, s = math.cos(heading), math.sin(heading)
    a = np.array([c, s]) * length / 2
    b = np.array([-s, c]) * depth / 2
    o = np.array([cx, cy])
    return [list(map(float, o - a - b)), list(map(float, o + a - b)), list(map(float, o + a + b)), list(map(float, o - a + b))]


def place(m, spec, hf, rng):
    env = spec.get("environment", {})
    sc = {"buildings": [], "grandstands": [], "trees": [], "roads": [], "lights": []}
    clear = Clearance(m, 2.0)
    pit = m.elements.get("pit_lane")
    # Pit building (garages) and control tower behind the pit boxes.
    if pit:
        sg = m.side_sign(pit["side"])
        a, b = pit["garage_from_s"], pit["garage_to_s"]
        span = m.sdist(a, b)
        mid = (a + span / 2) % m.length
        c, left, hd, _, _ = m.frame_at(np.array([mid]))
        off = pit["garage_offset_m"] + 8.0
        p = c[0, :2] + left[0, :2] * sg * off
        fp = rect(p[0], p[1], hd[0], span, 16.0)
        sc["buildings"].append({"id": "pit_building", "kind": "pit_building", "footprint": fp, "height_m": 8.0,
                                "doors": int(len(pit["boxes"])), "provenance": "procedural"})
        t = c[0, :2] + left[0, :2] * sg * (off + 8.0 + 9.0)
        sc["buildings"].append({"id": "control_tower", "kind": "tower", "footprint": rect(t[0], t[1], hd[0], 14.0, 10.0),
                                "height_m": 18.0, "provenance": "procedural"})
        # Paddock buildings further back.
        for k in range(int(env.get("paddock_buildings", 4))):
            u = (k + 0.5) / max(1, int(env.get("paddock_buildings", 4)))
            ss = (a + span * u) % m.length
            cc, ll, hh, _, _ = m.frame_at(np.array([ss]))
            back = off + 8.0 + 30.0 + float(rng.uniform(0, 25))
            q = cc[0, :2] + ll[0, :2] * sg * back
            L, D = float(rng.uniform(20, 45)), float(rng.uniform(12, 22))
            fp = rect(q[0], q[1], hh[0] + float(rng.uniform(-0.1, 0.1)), L, D)
            if clear.ok(np.array(fp), 6.0).all():
                sc["buildings"].append({"id": f"paddock_{k + 1}", "kind": "block", "footprint": fp,
                                        "height_m": round(float(rng.uniform(5, 11)), 1), "provenance": "procedural"})
        # Access road: from the paddock straight out to the terrain's edge,
        # if it crosses no part of the lap.
        start = c[0, :2] + left[0, :2] * sg * (off + 30.0)
        direction = left[0, :2] * sg
        e = hf.extent()
        far = max(e[2] - e[0], e[3] - e[1])
        pts = [start + direction * d for d in np.arange(0, far, 10.0)]
        pts = [p for p in pts if hf.inside(p[0], p[1], 10.0)]
        if len(pts) > 3 and clear.ok(np.array(pts), -6.0).all():
            sc["roads"].append({"id": "access_road", "width_m": 7.0, "points": [[float(p[0]), float(p[1])] for p in pts],
                                "provenance": "procedural"})
    # Grandstands: opposite the pits on the main straight, then outside the
    # slowest corners.
    want = int(env.get("grandstands", 3))
    spots = []
    if pit:
        opp = "left" if pit["side"] == "right" else "right"
        spots.append((((pit["entry_s"] + pit["exit_s"]) / 2 if pit["exit_s"] > pit["entry_s"] else 0.0), opp, 110.0))
    for cdef in sorted(m.elements["corners"], key=lambda c: c["radius_m"]):
        side = "left" if cdef["direction"] == "right" else "right"
        spots.append((cdef["s_apex"], side, 70.0))
    for (s, side, L) in spots:
        if len(sc["grandstands"]) >= want:
            break
        off = float(np.interp(s, m.s, tm.barrier_offsets(m, side, 3.0), period=m.length)) + 14.0
        c, left, hd, _, _ = m.frame_at(np.array([s % m.length]))
        p = c[0, :2] + left[0, :2] * m.side_sign(side) * off
        # Facing the track: heading along it, seating rising away.
        fp = rect(p[0], p[1], hd[0], L, 16.0)
        if clear.ok(np.array(fp), 4.0).all() and hf.inside(p[0], p[1], 30.0):
            sc["grandstands"].append({"id": f"grandstand_{len(sc['grandstands']) + 1}", "footprint": fp, "height_m": 12.0,
                                      "facing": [float(-left[0, 0] * m.side_sign(side)), float(-left[0, 1] * m.side_sign(side))],
                                      "s": round(float(s % m.length), 1), "side": side, "provenance": "procedural"})
    # Floodlights.
    if env.get("floodlights"):
        for side in ("left", "right"):
            off = tm.barrier_offsets(m, side, 3.0) + 6.0
            for s in np.arange(0, m.length, 70.0):
                p = m.offset_point(np.array([s]), np.array([m.side_sign(side) * np.interp(s, m.s, off, period=m.length)]))[0]
                if clear.ok(p[None, :2], 1.0)[0]:
                    sc["lights"].append({"position": [float(p[0]), float(p[1])], "height_m": 25.0, "provenance": "procedural"})
    # Trees: jittered grid thinned by a forest mask, kept clear of
    # everything.
    density = float(env.get("tree_density", 0.35))
    max_trees = int(spec.get("quality", {}).get("max_trees", 5000))
    if density > 0 and max_trees > 0:
        e = hf.extent()
        spacing = 9.0
        xs = np.arange(e[0] + 20, e[2] - 20, spacing)
        ys = np.arange(e[1] + 20, e[3] - 20, spacing)
        GX, GY = np.meshgrid(xs, ys)
        P = np.column_stack([GX.ravel(), GY.ravel()]) + rng.uniform(-spacing / 2, spacing / 2, (GX.size, 2))
        from .terrain import value_noise
        mask = value_noise((len(ys), len(xs)), 22.0, rng).ravel()
        keep = mask > np.quantile(mask, 1.0 - density)
        P = P[keep]
        ok = clear.ok(P, 8.0)
        for b in sc["buildings"] + sc["grandstands"]:
            ok &= ~geom.points_in_polygon(P, np.array(b["footprint"]) * 1.0) if len(P) else ok
            cen = np.mean(np.array(b["footprint"]), axis=0)
            ok &= np.linalg.norm(P - cen, axis=1) > 30.0
        for r in sc["roads"]:
            d, _ = geom.nearest_points(P, np.array(r["points"]))
            ok &= d > 8.0
        P = P[ok]
        if len(P) > max_trees:
            P = P[rng.choice(len(P), max_trees, replace=False)]
        z = hf.sample(P[:, 0], P[:, 1])
        sp = SPECIES.get(env.get("biome", "temperate"), SPECIES["temperate"])
        probs = np.array([w for _, w, _ in sp])
        kinds = rng.choice(len(sp), len(P), p=probs / probs.sum())
        for (x, y), zz, k in zip(P, z, kinds):
            name, _, (h0, h1) = sp[k]
            h = float(rng.uniform(h0, h1))
            sc["trees"].append([round(float(x), 2), round(float(y), 2), round(float(zz), 2), round(h, 1),
                                round(h * (0.22 if name == "conifer" else 0.33), 1), name])
    # Bases of buildings on the ground.
    for b in sc["buildings"] + sc["grandstands"]:
        fp = np.array(b["footprint"])
        b["base_z"] = round(float(np.min(hf.sample(fp[:, 0], fp[:, 1]))), 3)
    return sc
