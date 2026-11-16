"""Driveability and integrity checks on a built package.

Each check: id, status (pass | warn | fail | skip), component, measured,
expected, hint. `run` returns them all; any `fail` fails the gate (exit 1).
Thresholds are geometric limits for a usable racing surface, not
measurements of a real circuit.
"""

import math
import os

import numpy as np

from . import geom, gltf, kinematic, materials as mats, model as tm, surface


def check(cid, ok, component, measured, expected, hint="", warn=False):
    status = "pass" if ok else ("warn" if warn else "fail")
    return {"id": cid, "status": status, "component": component, "measured": measured, "expected": expected, "hint": "" if ok else hint}


def layout_checks(m, spec=None):
    out = []
    P = m.xyz()
    gap = float(np.linalg.norm(P[0] - P[-1]))
    out.append(check("layout.closed", gap <= 3 * m.ds, "centreline", f"last-to-first step {gap:.3f} m", f"<= {3 * m.ds:.2f} m (3 samples)",
                     "the centreline must be a closed loop in driving order"))
    tn = geom.turning_number(m.heading)
    out.append(check("layout.turning_number", abs(abs(tn) - 1) < 0.02, "centreline", f"{tn:.3f}", "+1 or -1 (one loop, no figure of eight)",
                     "a self-crossing layout turns 0 times; a looped one more than once"))
    steps = np.linalg.norm(np.diff(np.vstack([P, P[:1]]), axis=0), axis=1)
    out.append(check("layout.even_sampling", steps.max() / max(steps.min(), 1e-9) < 1.5, "centreline",
                     f"step {steps.min():.3f} .. {steps.max():.3f} m", "within 1.5x", "resample the centreline evenly"))
    exclude = 0.5 * math.pi * (2 * float(np.max(m.hw_left + m.hw_right)) / 2 + 6)
    idx, pts = m.coarse(2.0)
    clear, j = geom.self_clearance(pts[:, :2], m.s[idx], m.length, exclude)
    need = (m.hw_left[idx] + m.hw_right[idx]) / 2 + (m.hw_left[idx[j]] + m.hw_right[idx[j]]) / 2 + 2 * m.settings.get("kerb_width_m", 1.2)
    margin = clear - need
    k = int(np.argmin(margin))
    out.append(check("layout.self_clearance", margin[k] >= 0, "centreline", f"{clear[k]:.1f} m between s={m.s[idx[k]]:.0f} and s={m.s[idx[j[k]]]:.0f}",
                     f">= {need[k]:.1f} m (both half widths and kerbs)", "two parts of the track overlap: move them apart"))
    if spec and spec.get("layout", {}).get("target_length_m"):
        tgt = float(spec["layout"]["target_length_m"])
        tol = float(spec["layout"].get("length_tolerance_pct", 1.0))
        err = 100 * (m.length - tgt) / tgt
        out.append(check("layout.length", abs(err) <= tol, "centreline", f"{m.length:.1f} m ({err:+.2f} %)", f"{tgt:.0f} m +- {tol} %",
                         "the solver could not meet the target: change straights or corners"))
    return out


def geometry_checks(m):
    out = []
    k = m.kappa
    r_min = 1.0 / max(np.max(np.abs(k)), 1e-9)
    i = int(np.argmax(np.abs(k)))
    out.append(check("geometry.min_radius", r_min >= 10.0, "centreline", f"{r_min:.1f} m at s={m.s[i]:.0f}", ">= 10 m (passable)",
                     "open the corner: below 10 m a car cannot turn at the lock"))
    dk = np.abs(geom.cyclic_diff(k)) / m.ds
    j = int(np.argmax(dk))
    out.append(check("geometry.curvature_continuity", dk[j] < 0.02, "centreline", f"max d(curvature)/ds {dk[j]:.4f} 1/m^2 at s={m.s[j]:.0f}",
                     "< 0.02 1/m^2 (no kinks)", "a curvature step is a steering jolt: add a transition (clothoid) or smooth the centreline",
                     warn=dk[j] < 0.05))
    w = m.hw_left + m.hw_right
    out.append(check("geometry.width_range", w.min() >= 7.0 and w.max() <= 30.0, "road", f"{w.min():.2f} .. {w.max():.2f} m", "7 .. 30 m",
                     "a racing surface narrower than 7 m is impassable two-wide"))
    dw = np.abs(geom.cyclic_diff(w)) / m.ds
    out.append(check("geometry.width_rate", dw.max() <= 0.15, "road", f"max dw/ds {dw.max():.3f}", "<= 0.15 (1:7 taper)",
                     "a width step is an edge to catch: taper it", warn=dw.max() <= 0.3))
    g = m.grade
    gi = int(np.argmax(np.abs(g)))
    out.append(check("elevation.grade", abs(g[gi]) <= 0.20, "elevation", f"{100 * abs(g[gi]):.1f} % at s={m.s[gi]:.0f}", "<= 20 %",
                     "steeper than any circuit (Eau Rouge ~ 17 %)", warn=abs(g[gi]) <= 0.25))
    kv, _ = kinematic.vertical_curvature(m.z, m.ds)
    ki = int(np.argmax(np.abs(kv)))
    out.append(check("elevation.vertical_curvature", abs(kv[ki]) <= 0.02, "elevation", f"{kv[ki]:.4f} 1/m at s={m.s[ki]:.0f}",
                     "|kv| <= 0.02 1/m (radius >= 50 m)", "a sharp crest or dip: a height step or noise in z", warn=abs(kv[ki]) <= 0.05))
    dz = np.abs(np.diff(np.append(m.z, m.z[0])))
    zi = int(np.argmax(dz - np.abs(np.append(g[1:], g[0])) * m.ds))
    out.append(check("elevation.steps", dz[zi] <= 0.25 * m.ds + abs(g[zi]) * m.ds * 1.5 + 0.01, "elevation",
                     f"max |dz| {dz[zi]:.3f} m per {m.ds:.2f} m at s={m.s[zi]:.0f}", "consistent with the grade", "a height discontinuity"))
    b = np.degrees(m.bank)
    db = np.abs(geom.cyclic_diff(b)) / m.ds
    out.append(check("camber.range", np.max(np.abs(b)) <= (35.0 if m.info.get("category") == "oval" else 15.0), "camber",
                     f"{np.max(np.abs(b)):.2f} deg", "<= 15 deg (35 on ovals)", "too steep a bank"))
    out.append(check("camber.transition", db.max() <= 0.5, "camber", f"max d(bank)/ds {db.max():.3f} deg/m", "<= 0.5 deg/m",
                     "bank changes too fast: lengthen its ramp", warn=db.max() <= 1.0))
    return out


def terrain_checks(m, hf):
    if hf is None:
        return []
    gy, gx = np.gradient(hf.z, hf.cell)
    sl = np.degrees(np.arctan(np.hypot(gx, gy)))
    i, j = np.unravel_index(int(np.argmax(sl)), sl.shape)
    x, y = hf.origin[0] + j * hf.cell, hf.origin[1] + i * hf.cell
    gen = m.provenance.get("terrain", {}).get("class") == "procedural"
    return [check("terrain.max_slope", sl[i, j] <= 35.0 or not gen, "terrain", f"{sl[i, j]:.1f} deg at ({x:.0f}, {y:.0f})",
                  "<= 35 deg for generated ground (measured ground is as measured)", "a step in the generated ground: blending seam", warn=True)]


def kerb_checks(m):
    out = []
    ks = m.elements.get("kerbs", [])
    out.append(check("kerbs.present", len(ks) > 0 or 1 / max(np.abs(m.kappa).max(), 1e-9) > m.settings.get("kerb_radius_m", 130), "kerbs",
                     f"{len(ks)} kerbs", "kerbs at corners tighter than kerb_radius", "no kerbs on a track with tight corners"))
    bad = [k["id"] for k in ks if not (0 < k["width_m"] <= 3.0 and k["height_m"] <= 0.05)]
    out.append(check("kerbs.profile", not bad, "kerbs", f"{len(bad)} out of range", "width 0..3 m, height <= 50 mm", ", ".join(bad[:5])))
    return out


def surface_checks(m, sections):
    out = []
    lap = sections[0]
    P, cells = lap["positions"], lap["materials"]
    finite = np.isfinite(P).all()
    out.append(check("surface.finite", finite, "physics_surface", "all finite" if finite else "NaN/inf present", "finite", "evaluator bug"))
    # Normals of the triangles: up and consistently oriented.
    a, b, d = P[:, :-1], np.roll(P, -1, axis=0)[:, :-1], P[:, 1:]
    n = np.cross(b - a, d - a)
    ln = np.linalg.norm(n, axis=-1)
    up = n[..., 2] / np.maximum(ln, 1e-12)
    out.append(check("surface.orientation", float(up.min()) > 0.3, "physics_surface", f"min normal z {up.min():.3f}",
                     "> 0.3 (all faces up, no folds)", "a fold or flipped cell: inside a tight corner the verge crosses itself"))
    out.append(check("surface.degenerate", float(ln.min()) > 1e-6, "physics_surface", f"min cell area {ln.min():.2e} m^2", "> 1e-6",
                     "zero-area cells"))
    # Steps between neighbours across (beyond the designed kerb rise) and along.
    across = np.abs(np.diff(P[..., 2], axis=1))
    lat = np.linalg.norm(np.diff(P[..., :2], axis=1), axis=-1)
    slope_across = across / np.maximum(lat, 1e-6)
    bands = np.array(lab_bands(sections))
    asphalt_cols = np.isin(bands[:-1], ["asphalt", "line_l", "line_r"])
    worst_a = float(np.max(slope_across[:, asphalt_cols])) if asphalt_cols.any() else 0.0
    out.append(check("surface.asphalt_slope_across", worst_a <= 0.35, "physics_surface", f"max {100 * worst_a:.1f} % across the asphalt",
                     "<= 35 % (bank and crown)", "the road plane is broken across"))
    along = np.abs(np.diff(np.vstack([P[..., 2], P[:1, :, 2]]), axis=0))
    dl = np.linalg.norm(np.diff(np.vstack([P[..., :2], P[:1, ..., :2]]), axis=0), axis=-1)
    expected = np.abs(np.append(m.grade, m.grade[0]))
    centre = P.shape[1] // 2
    sa = along[:, centre] / np.maximum(dl[:, centre], 1e-6)
    out.append(check("surface.continuity_along", float(sa.max()) <= float(np.max(np.abs(m.grade))) * 1.5 + 0.02, "physics_surface",
                     f"max centre slope {100 * sa.max():.2f} %", f"<= the grade ({100 * np.max(np.abs(m.grade)):.1f} %) + margin",
                     "a step along the road"))
    codes = set(np.unique(cells).tolist())
    known = set(mats.BY_CODE)
    out.append(check("surface.material_coverage", codes <= known and 0 not in codes, "physics_surface",
                     ", ".join(sorted(mats.BY_CODE.get(c, f"?{c}") for c in codes)), "every cell a known material", "unassigned cells"))
    asphalt_ok = np.isin(cells[:, asphalt_cols], [mats.MATERIALS["asphalt"]["code"], mats.MATERIALS["line_paint"]["code"]]).all()
    out.append(check("surface.asphalt_band", bool(asphalt_ok), "physics_surface", "asphalt or paint across the road" if asphalt_ok else "other materials on the road",
                     "every cell between the edges asphalt or paint", "material assignment bug"))
    s = lap["s"]
    kerb_code = mats.MATERIALS["kerb"]["code"]
    missing = []
    for k in m.elements.get("kerbs", []):
        span = m.sdist(k["from"], k["to"])
        mid = (k["from"] + span / 2) % m.length
        i = int(np.argmin(np.abs(s - mid)))
        cols = [j for j, b in enumerate(bands[:-1]) if b == ("kerb_l" if k["side"] == "left" else "kerb_r")]
        if not (cells[i, cols] == kerb_code).any():
            missing.append(k["id"])
    out.append(check("surface.kerb_coverage", not missing, "physics_surface", f"{len(m.elements.get('kerbs', [])) - len(missing)} of "
                     f"{len(m.elements.get('kerbs', []))} kerbs in the surface", "all", ", ".join(missing[:5])))
    return out


def lab_bands(sections):
    return sections[0].get("facts", {}).get("bands") or []


def pit_checks(m):
    out = []
    pit = m.elements.get("pit_lane")
    if not pit:
        return [check("pit.present", True, "pit_lane", "none", "optional")]
    pts = np.array(pit["points"])
    idx, ref = m.coarse(1.0)
    for end, name in ((0, "entry"), (-1, "exit")):
        d, j = geom.nearest_points(pts[[end], :2], ref[:, :2])
        hw = max(m.hw_left[idx[j[0]]], m.hw_right[idx[j[0]]])
        on = d[0] + pts[end, 3] / 2 <= hw + 0.05
        out.append(check(f"pit.{name}_on_asphalt", on, "pit_lane", f"{d[0]:.2f} m from centre, half width {pts[end, 3] / 2:.2f}",
                         f"within the lap's asphalt ({hw:.2f} m)", "the lane must join the lap on its asphalt"))
    _, _, h, kap, _ = geom.frames(np.column_stack([pts[:, :3]]))
    seg = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    hh = np.unwrap(np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0])))
    kk = np.abs(np.diff(hh)) / np.maximum(seg[1:], 1e-6)
    r = 1 / max(kk.max(), 1e-9)
    out.append(check("pit.min_radius", r >= 15.0, "pit_lane", f"{r:.1f} m", ">= 15 m", "lengthen the taper"))
    # Clear of the lap away from its ends.
    mid = pts[len(pts) // 5: -len(pts) // 5]
    d, j = geom.nearest_points(mid[:, :2], ref[:, :2])
    hw = np.maximum(m.hw_left, m.hw_right)[idx[j]]
    clr = d - hw - mid[:, 3] / 2
    out.append(check("pit.clear_of_lap", clr.min() >= 1.0, "pit_lane", f"min gap {clr.min():.2f} m", ">= 1 m (room for a pit wall)",
                     "the lane runs onto the track"))
    boxes = pit.get("boxes", [])
    out.append(check("pit.boxes", len(boxes) > 0, "pit_lane", f"{len(boxes)} boxes", ">= 1", "no pit boxes fit the lane"))
    return out


def barrier_checks(m):
    out = []
    bs = m.elements.get("barriers", [])
    if not bs:
        return [check("barriers.present", False, "barriers", "none", "barriers on both sides", "no barriers placed", warn=True)]
    idx, ref = m.coarse(1.0)
    worst, where = np.inf, ""
    cover = {"left": 0.0, "right": 0.0}
    for b in bs:
        p = np.array(b["points"])
        d, j = geom.nearest_points(p[:, :2], ref[:, :2])
        hw = np.maximum(m.hw_left, m.hw_right)[idx[j]]
        gap = d - hw
        k = int(np.argmin(gap))
        if gap[k] < worst:
            worst, where = float(gap[k]), f"{b['id']} at ({p[k, 0]:.0f}, {p[k, 1]:.0f})"
        cover[b["side"]] += b["length_m"]
    out.append(check("barriers.off_track", worst >= 2.0, "barriers", f"nearest {worst:.2f} m beyond the asphalt edge ({where})",
                     ">= 2 m", "a barrier stands on or next to the racing surface"))
    for side in ("left", "right"):
        f = cover[side] / m.length
        out.append(check(f"barriers.coverage_{side}", f >= 0.5, "barriers", f"{100 * f:.0f} % of the lap", ">= 50 %",
                         "long stretches without a barrier (gaps are clipped where the track runs close to itself)", warn=True))
    return out


def timing_checks(m, v_ms):
    out = []
    t = m.elements.get("timing", {})
    lines = t.get("lines", [])
    s = [ln["s"] for ln in lines]
    ordered = all(0 <= a < b < m.length for a, b in zip(s, s[1:])) and s and s[0] == 0
    out.append(check("timing.order", bool(ordered), "timing", f"lines at {', '.join(f'{x:.0f}' for x in s)} m",
                     "start/finish at 0, sectors increasing", "sector lines out of order"))
    # A kinematic lap crosses each line once, in order.
    crossings = []
    for ln in lines:
        a, b = np.array(ln["from"][:2]), np.array(ln["to"][:2])
        P = m.xyz()[:, :2]
        Q = np.roll(P, -1, axis=0)
        n = sum(geom.segments_intersect(P[i], Q[i], a, b) for i in range(len(P)))
        crossings.append(n)
    out.append(check("timing.crossings", all(c == 1 for c in crossings), "timing", f"crossings per line {crossings}", "exactly 1 each",
                     "a timing line is crossed twice (it reaches another part of the track) or never"))
    g = m.elements.get("grid", {}).get("slots", [])
    if g:
        lat_ok = all(abs(x["lateral_m"]) + 1.0 <= max(np.interp(x["s"], m.s, m.hw_left, period=m.length),
                                                      np.interp(x["s"], m.s, m.hw_right, period=m.length)) for x in g)
        ss = [m.sdist(x["s"], 0.0) for x in g]
        inorder = all(a < b for a, b in zip(ss, ss[1:]))
        straight = max(abs(float(np.interp(x["s"], m.s, m.kappa, period=m.length))) for x in g) < 1 / 300
        out.append(check("grid.placement", lat_ok and inorder, "grid", f"{len(g)} slots, {min(ss):.0f} .. {max(ss):.0f} m behind the line",
                         "on the asphalt, behind the line, in order", "grid slots off the asphalt or out of order"))
        out.append(check("grid.straight", straight, "grid", "all slots on a straight" if straight else "a slot is in a bend",
                         "radius > 300 m at every slot", "move the line or shorten the grid", warn=True))
    return out


def lap_checks(m, vehicle):
    v, facts = kinematic.speed_profile(m.kappa, m.z, m.ds, vehicle)
    out = [check("lap.kinematic", facts["v_min_kph"] >= 25.0, "driveability", f"lap {facts['lap_time_s']:.1f} s, "
                 f"{facts['v_min_kph']:.0f} .. {facts['v_max_kph']:.0f} km/h", "slowest corner >= 25 km/h", "a corner too tight to drive"),
           check("lap.liftoff", facts["liftoff_margin"] >= 1.3, "driveability", f"lift-off margin {facts['liftoff_margin']:.2f} at s={facts['liftoff_at_s']:.0f}",
                 ">= 1.3 (crest speed / lap speed)", "a crest at speed would launch the car: soften it", warn=facts["liftoff_margin"] >= 1.0)]
    return out, v, facts


def welded_edges(meshes):
    """Count open edges of a mesh set after welding coincident vertices."""
    P = np.concatenate([x.positions for x in meshes])
    off = np.cumsum([0] + [len(x.positions) for x in meshes[:-1]])
    I = np.concatenate([x.indices + o for x, o in zip(meshes, off)])
    key = np.round(P * 1000).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    I = inv.ravel()[I]
    e = np.sort(np.concatenate([I[:, [0, 1]], I[:, [1, 2]], I[:, [2, 0]]]), axis=1)
    _, counts = np.unique(e, axis=0, return_counts=True)
    return int(np.sum(counts == 1)), int(np.sum(counts > 2)), len(counts)


def collision_checks(ccomps):
    out = []
    bars = [x for x in ccomps.get("barriers", []) if x is not None and x.triangles]
    if bars:
        # Barrier solids: each extrusion plus its caps closed.
        groups = {}
        for x in bars:
            groups.setdefault(x.name.replace("_cap", ""), []).append(x)
        open_solids = [k for k, g in groups.items() if welded_edges(g)[0] > 0]
        out.append(check("collision.barriers_closed", not open_solids, "collision", f"{len(groups) - len(open_solids)}/{len(groups)} closed",
                         "every barrier a closed solid", "open barrier solids: " + ", ".join(open_solids[:5])))
    blds = [x for x in ccomps.get("buildings", []) if x is not None]
    if blds:
        groups = {}
        for x in blds:
            groups.setdefault(x.name.replace("_roof", "").replace("_base", ""), []).append(x)
        open_b = [k for k, g in groups.items() if welded_edges(g)[0] > 0]
        out.append(check("collision.buildings_closed", not open_b, "collision", f"{len(groups) - len(open_b)}/{len(groups)} closed",
                         "every building a closed solid", ", ".join(open_b[:5])))
    road = [x for x in ccomps.get("road_surface", []) if x is not None]
    if road:
        o, nm, _ = welded_edges(road)
        out.append(check("collision.road_manifold", nm == 0, "collision", f"{nm} non-manifold edges, {o} boundary edges", "0 non-manifold",
                         "the road surface folds onto itself"))
    return out


def export_checks(workdir, facts):
    out = []
    for lod in facts.get("visual", {}).get("lods", []):
        p = os.path.join(workdir, lod["file"])
        info = gltf.inspect(p)
        ok = info.get("ok") and info.get("triangles_static", 0) == lod["triangles"] and not info.get("unknown_materials")
        out.append(check(f"export.glb_lod{lod['lod']}", bool(ok), "export", f"reopened: {info.get('triangles_static')} triangles "
                         f"(+{info.get('instances', 0)} instances), "
                         f"{info.get('primitives')} primitives, {len(info.get('materials', []))} materials", f"{lod['triangles']} triangles, known materials",
                         "; ".join(info.get("problems", [])) or "triangle count or materials differ after reopening"))
    col = facts.get("visual", {}).get("collision")
    if col:
        info = gltf.inspect(os.path.join(workdir, col["file"]))
        out.append(check("export.collision_glb", bool(info.get("ok")) and info.get("triangles_static") == col["triangles"], "export",
                         f"reopened: {info.get('triangles')} triangles", f"{col['triangles']}", "collision GLB did not reopen intact"))
    sp = os.path.join(workdir, "physics", "road_surface.apxsurf")
    if os.path.exists(sp):
        try:
            h, secs = surface.read(sp)
            out.append(check("export.physics_surface", len(secs) >= 1 and secs[0]["positions"].shape[0] > 0, "export",
                             f"{len(secs)} sections, lap {secs[0]['positions'].shape[0]} x {secs[0]['positions'].shape[1]}", "reads back, checksum ok", ""))
        except ValueError as e:
            out.append(check("export.physics_surface", False, "export", str(e), "reads back", "rewrite it"))
    ext = facts.get("vehicle_skill_glb_check")
    if ext is not None:
        out.append(check("export.independent_reader", not ext.get("problems"), "export", ext.get("summary", ""),
                         "the vehicle skill's stdlib GLB reader finds no problems", "; ".join(ext.get("problems", [])[:3])))
    return out


def provenance_checks(m):
    out = []
    survey_sources = [s for s in m.sources if s.get("class") == "survey"]
    claims = [k for k, v in m.provenance.items() if v.get("class") == "survey"]
    out.append(check("provenance.survey_backed", not claims or bool(survey_sources), "provenance",
                     f"{len(claims)} elements claim survey, {len(survey_sources)} survey sources", "a survey claim needs a survey source",
                     "do not label geometry as surveyed without a survey dataset"))
    bad = [e for e in ("kerbs", "runoff", "barriers") for x in m.elements.get(e, []) if x.get("provenance") not in tm.PROVENANCE]
    out.append(check("provenance.elements", not bad, "provenance", f"{len(bad)} elements without a provenance class", "all classified",
                     ", ".join(bad[:5])))
    return out


def run(m, sections, ccomps=None, spec=None, workdir=None, facts=None, hf=None):
    vehicle = (spec or {}).get("vehicle") or {"lat_accel_g": 1.7, "brake_g": 1.5, "accel_g": 0.55, "top_speed_kph": 285}
    checks = []
    checks += layout_checks(m, spec)
    checks += geometry_checks(m)
    checks += kerb_checks(m)
    checks += terrain_checks(m, hf)
    checks += surface_checks(m, sections)
    checks += pit_checks(m)
    checks += barrier_checks(m)
    lc, v, lap = lap_checks(m, vehicle)
    checks += timing_checks(m, v)
    checks += lc
    if ccomps:
        checks += collision_checks(ccomps)
    if workdir and facts:
        checks += export_checks(workdir, facts)
    checks += provenance_checks(m)
    counts = {s: sum(1 for c in checks if c["status"] == s) for s in ("pass", "warn", "fail", "skip")}
    return {"ok": counts["fail"] == 0, "counts": counts, "checks": checks, "lap": lap}


def markdown(report, title):
    lines = [f"# Validation: {title}", "", f"**{'PASSED' if report['ok'] else 'FAILED'}**: "
             + ", ".join(f"{v} {k}" for k, v in report["counts"].items() if v), ""]
    lap = report.get("lap", {})
    if lap:
        lines += [f"Kinematic lap (point-mass test car, not apex-sim's dynamics): {lap.get('lap_time_s')} s, "
                  f"{lap.get('v_min_kph')} .. {lap.get('v_max_kph')} km/h.", ""]
    lines += ["| status | check | measured | expected | hint |", "|---|---|---|---|---|"]
    order = {"fail": 0, "warn": 1, "pass": 2, "skip": 3}
    for c in sorted(report["checks"], key=lambda c: order[c["status"]]):
        lines.append(f"| {c['status']} | `{c['id']}` | {c['measured']} | {c['expected']} | {c['hint']} |")
    sim = report.get("sim")
    if sim:
        lines += ["", "## apex-sim", ""]
        for k, v in sim.items():
            lines.append(f"- {k}: {v}")
    return "\n".join(lines) + "\n"
