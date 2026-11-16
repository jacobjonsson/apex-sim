"""Import an existing track asset into the canonical package.

Reads GLB / glTF / OBJ itself and FBX (or DAE) through Blender in the
background. Then:

1. normalises it: glTF +Y up (or OBJ's axis) to the track frame, file
   units to metres, node transforms baked, coincident vertices welded,
   degenerate triangles dropped;
2. classifies every primitive by role (road, kerb, grass, gravel,
   runoff, pit, barrier, terrain, building, scenery) from its node,
   mesh and material names, or a --mapping file;
3. extracts the lap from the road surface: its two boundary loops are
   the track edges, the centreline is their midline (width, height and
   bank from the edge pairs), the start/finish line at a node named
   start/finish/gantry (or --start);
4. rebuilds the physics surface from that centreline (the imported
   visual mesh is never used as the physics surface) and measures how far
   the rebuilt surface is from the imported road mesh;
5. keeps the imported meshes, normalised and tiled, as
   visual/<id>_imported_lod{0,1}.glb, and builds everything else like
   any package.

The asset's licence is recorded; 'unknown' is flagged in the report.
"""

import json
import os
import re
import subprocess

import numpy as np

from . import assemble, geom, gltf, materials as mats, mesh as M, model as tm, obj, pipeline, raster, runtime, spec as specmod, surface, \
    terrain as terr, visual

ROLES = [  # (role, pattern) in priority order; matched against node/mesh/material/name text
    ("ignore", r"collision|_col\b|shadow|proxy"),
    ("kerb", r"kerb|curb|rumble"),
    ("pit", r"pit_?(lane|asphalt|road)"),
    ("runoff", r"runoff|run_off|escape"),
    ("gravel", r"gravel|sand|trap"),
    ("road", r"asphalt|tarmac|road|track_surface|racing_surface|line_paint|\btrack\b"),
    ("barrier", r"barrier|armco|guard|rail|tyre|tire|wall|fence|steel"),
    ("grass", r"grass|verge|lawn"),
    ("terrain", r"terrain|ground|land|dirt|soil"),
    ("building", r"build|house|stand|garage|tower|roof|glass|seat"),
]
ROLE_MATERIAL = {"road": "asphalt", "kerb": "kerb", "pit": "pit_asphalt", "runoff": "runoff_asphalt", "gravel": "gravel", "grass": "grass",
                 "terrain": "terrain", "barrier": "barrier_steel", "building": "building_wall", "scenery": "building_wall"}


def load_any(path, units=1.0, up=None):
    """Primitives in the track frame (metres, z up)."""
    ext = os.path.splitext(path)[1].lower()
    prims = []
    if ext in (".glb", ".gltf"):
        _, ps = gltf.primitives(path)
        for p in ps:
            P = gltf.from_gltf(p["positions"]) if (up or "y") == "y" else p["positions"]
            prims.append({"positions": P * units, "indices": p["indices"], "uv": p["uv"], "material": p["material"],
                          "text": " ".join([p["node"], p["mesh"], p["material"], str(p["extras"].get("name", "")),
                                            str(p["extras"].get("component", "")), str(p["material_extras"].get("material_id", ""))]),
                          "material_id": p["material_extras"].get("material_id"), "instanced": p["instanced"]})
    elif ext == ".obj":
        for p in obj.read(path):
            P = p["positions"]
            P = gltf.from_gltf(P) if (up or "y") == "y" else P
            prims.append({"positions": P * units, "indices": p["indices"], "uv": p["uv"], "material": p["material"],
                          "text": f"{p['name']} {p['material']}", "material_id": None, "instanced": False})
    elif ext in (".fbx", ".dae"):
        exe = runtime.blender()
        if not exe:
            raise RuntimeError("FBX/DAE import needs Blender (none found)")
        tmp = os.path.join(runtime.cache_dir(), "convert", os.path.basename(path) + ".glb")
        os.makedirs(os.path.dirname(tmp), exist_ok=True)
        script = os.path.join(runtime.SCRIPTS_DIR, "bl_convert.py")
        p = subprocess.run([exe, "--background", "--factory-startup", "--python", script, "--", os.path.abspath(path), tmp],
                           capture_output=True, text=True, timeout=1800)
        if p.returncode != 0 or not os.path.exists(tmp):
            raise RuntimeError(f"Blender conversion failed: {p.stdout[-800:]} {p.stderr[-400:]}")
        return load_any(tmp, units, "y")
    else:
        raise ValueError(f"unsupported format {ext}: GLB, glTF, OBJ, FBX, DAE")
    return prims


def classify(prims, mapping=None):
    rules = []
    if mapping:
        with open(mapping, encoding="utf-8") as f:
            rules = [(r, pat) for pat, r in json.load(f).items()]
    for p in prims:
        mid = p.get("material_id")
        role = None
        if mid in ("asphalt", "line_paint"):
            role = "road"
        elif mid in ("kerb", "gravel", "grass", "terrain"):
            role = mid
        elif mid == "runoff_asphalt":
            role = "runoff"
        elif mid == "pit_asphalt":
            role = "pit"
        for r, pat in rules:
            if re.search(pat, p["text"], re.I):
                role = r
                break
        if role is None:
            role = next((r for r, pat in ROLES if re.search(pat, p["text"], re.I)), "scenery")
        if p["instanced"] and role not in ("ignore",):
            role = "scenery"
        p["role"] = role
    return prims


def weld(prims, tol=0.01):
    P = np.concatenate([p["positions"] for p in prims])
    off = np.cumsum([0] + [len(p["positions"]) for p in prims[:-1]])
    I = np.concatenate([p["indices"] + o for p, o in zip(prims, off)])
    key = np.round(P / tol).astype(np.int64)
    uniq, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    I = inv[I]
    a = np.linalg.norm(np.cross(P[first][I[:, 1]] - P[first][I[:, 0]], P[first][I[:, 2]] - P[first][I[:, 0]]), axis=1)
    I = I[(a > 1e-8) & (I[:, 0] != I[:, 1]) & (I[:, 1] != I[:, 2]) & (I[:, 0] != I[:, 2])]
    return P[first], I


def boundary_loops(P, I):
    e = np.sort(np.concatenate([I[:, [0, 1]], I[:, [1, 2]], I[:, [2, 0]]]), axis=1)
    uniq, counts = np.unique(e, axis=0, return_counts=True)
    b = uniq[counts == 1]
    adj = {}
    for a, c in b:
        adj.setdefault(int(a), []).append(int(c))
        adj.setdefault(int(c), []).append(int(a))
    seen = set()
    loops = []
    for start in adj:
        if start in seen:
            continue
        loop = [start]
        seen.add(start)
        prev, cur = None, start
        while True:
            nxt = [v for v in adj[cur] if v != prev and v not in seen]
            if not nxt:
                break
            prev, cur = cur, nxt[0]
            seen.add(cur)
            loop.append(cur)
        if len(loop) > 2:
            pts = P[loop]
            L = float(np.sum(np.linalg.norm(np.diff(np.vstack([pts, pts[:1]])[:, :2], axis=0), axis=1)))
            loops.append((L, pts))
    loops.sort(key=lambda x: -x[0])
    return loops


def midline(A, B, ds=1.0):
    """Centreline of the band between loops A and B (closed): A resampled,
    each sample paired with its nearest point on B."""
    a, _ = geom.resample_closed(A, ds)
    d, j, u = geom.point_segment_distance(a[:, :2], B[:, :2], np.roll(B, -1, axis=0)[:, :2])
    Bn = B[j] + (np.roll(B, -1, axis=0)[j] - B[j]) * u[:, None]
    mid = 0.5 * (a + Bn)
    return mid, a, Bn


def ribbon_centre(loop):
    """An open strip's boundary loop -> (centreline, widths). The loop is
    two long sides joined by two short end caps; the caps' corners are
    the loop's four sharpest turns. The sides are paired by their
    fraction of length, so the centreline runs from cap middle to cap
    middle."""
    P = np.asarray(loop, dtype=float)
    keep = np.linalg.norm(np.roll(P, -1, axis=0)[:, :2] - P[:, :2], axis=1) > 1e-3
    P = P[keep]
    n = len(P)
    d_in = P[:, :2] - np.roll(P, 1, axis=0)[:, :2]
    d_out = np.roll(P, -1, axis=0)[:, :2] - P[:, :2]
    turn = np.abs(geom.wrap_angle(np.arctan2(d_out[:, 1], d_out[:, 0]) - np.arctan2(d_in[:, 1], d_in[:, 0])))
    corners = np.sort(np.argsort(-turn)[:4])
    runs = []
    for k in range(4):
        a, b = corners[k], corners[(k + 1) % 4]
        idx = np.arange(a, b + 1) if b > a else np.concatenate([np.arange(a, n), np.arange(0, b + 1)])
        runs.append(idx)
    lengths = [float(np.sum(np.linalg.norm(np.diff(P[r, :2], axis=0), axis=1))) for r in runs]
    k = int(np.argmax([lengths[0] + lengths[2], lengths[1] + lengths[3]]))
    side1, side2 = P[runs[k]], P[runs[k + 2]][::-1]
    a, _ = geom.resample_open(side1, 2.0)
    s2r, _ = geom.resample_open(side2, 0.5)
    cum = geom.polyline_lengths(s2r)
    u = np.linspace(0.0, cum[-1], len(a))
    b = np.column_stack([np.interp(u, cum, s2r[:, c]) for c in range(3)])
    return 0.5 * (a + b), np.linalg.norm(a[:, :2] - b[:, :2], axis=1)


def surface_fidelity(m, road_P, road_I, cell=0.5):
    """How far the rebuilt asphalt is (vertically) from the imported road
    mesh: rasterise the imported road, sample it under the rebuilt surface."""
    lo = road_P[:, :2].min(axis=0) - 2
    hi = road_P[:, :2].max(axis=0) + 2
    cell = max(cell, float(np.sqrt((hi[0] - lo[0]) * (hi[1] - lo[1]) / 2.5e7)))
    W, H = int((hi[0] - lo[0]) / cell) + 1, int((hi[1] - lo[1]) / cell) + 1
    T = road_P[road_I]
    px = (T[..., :2] - lo) / cell + 0.5
    t = raster.Target(H, W, 1, fill_attr=np.nan)
    raster.draw(t, px, -T[..., 2], T[..., 2:3])
    hf = terr.Heightfield(lo, cell, t.attr_image()[..., 0])
    n = max(8, int(m.length / 2.0))
    sq = np.arange(n) * (m.length / n)
    P, cells, f = surface.evaluate(m, sq, 0.5)
    lab = np.array(f["bands"])
    cols = np.nonzero(lab == "asphalt")[0]
    Q = P[:, cols].reshape(-1, 3)
    zr = hf.sample(Q[:, 0], Q[:, 1])
    dz = Q[:, 2] - zr
    dz = dz[np.isfinite(dz)]
    if not len(dz):
        return None
    return {"samples": int(len(dz)), "mean_m": round(float(dz.mean()), 4), "rms_m": round(float(np.sqrt(np.mean(dz ** 2))), 4),
            "p95_abs_m": round(float(np.percentile(np.abs(dz), 95)), 4), "max_abs_m": round(float(np.max(np.abs(dz))), 4),
            "note": "rebuilt physics asphalt minus the imported road mesh, vertically"}


def side_runs(m, pts, s_step=2.0):
    """Which s bins (per side) a set of points falls beside, and how far
    out: for kerbs and run-off from imported meshes."""
    idx, ref = m.coarse(1.0)
    d, j = geom.nearest_points(pts[:, :2], ref[:, :2])
    s = m.s[idx[j]]
    t = np.sum((pts[:, :2] - ref[j, :2]) * m.left[idx[j], :2], axis=1)
    out = {}
    for side, sel in (("left", t > 0), ("right", t < 0)):
        bins = np.unique(np.floor(s[sel] / s_step).astype(int))
        out[side] = (bins, s[sel], np.abs(t[sel]))
    return out


def runs_from_bins(bins, step, n_bins, min_len=6.0):
    if not len(bins):
        return []
    b = np.sort(bins)
    runs = []
    a = prev = b[0]
    for x in b[1:]:
        if x - prev > 2:
            runs.append((a, prev))
            a = x
        prev = x
    runs.append((a, prev))
    if len(runs) > 1 and runs[0][0] == 0 and runs[-1][1] >= n_bins - 2:
        runs[0] = (runs[-1][0] - n_bins, runs[0][1])
        runs.pop()
    return [(a * step, (b2 + 1) * step) for a, b2 in runs if (b2 + 1 - a) * step >= min_len]


def run(file, out=None, name=None, mapping=None, quality=None, units=1.0, up=None, license="unknown", force=False, skip_render=False,
        direction="clockwise", start=None):
    q = dict(specmod.QUALITY[quality or "standard"], preset=quality or "standard")
    base = re.sub(r"[^a-z0-9]+", "_", (name or os.path.splitext(os.path.basename(file))[0]).lower()).strip("_") or "imported"
    if not base[0].isalpha():
        base = "t_" + base
    w = pipeline.Work(out or runtime.default_out(base))
    try:
        prims = load_any(file, units, up)
    except (RuntimeError, ValueError) as e:
        return {"ok": False, "_code": 3 if "Blender" in str(e) else 2, "error": str(e)}
    prims = classify([p for p in prims if len(p["indices"])], mapping)
    roles = {}
    for p in prims:
        roles[p["role"]] = roles.get(p["role"], 0) + len(p["indices"])
    road = [p for p in prims if p["role"] == "road"]
    if not road:
        return {"ok": False, "_code": 2, "error": "no road surface found: name it (asphalt/road/track) or give --mapping", "roles": roles}
    rP, rI = weld(road)
    loops = boundary_loops(rP, rI)
    if len(loops) < 2:
        return {"ok": False, "_code": 2, "error": f"the road surface has {len(loops)} boundary loop(s); a closed circuit has two (its edges)",
                "roles": roles}
    (la, A), (lb, B) = loops[0], loops[1]
    mid, ea, eb = midline(A, B, 1.0)
    mid_s, _ = geom.resample_closed(mid, q["model_ds_m"])
    # Edges again at the resampled centreline: nearest points on each loop.
    _, ja, ua = geom.point_segment_distance(mid_s[:, :2], A[:, :2], np.roll(A, -1, axis=0)[:, :2])
    _, jb, ub = geom.point_segment_distance(mid_s[:, :2], B[:, :2], np.roll(B, -1, axis=0)[:, :2])
    pa = A[ja] + (np.roll(A, -1, axis=0)[ja] - A[ja]) * ua[:, None]
    pb = B[jb] + (np.roll(B, -1, axis=0)[jb] - B[jb]) * ub[:, None]
    # Light smoothing: tessellation noise only (2 samples), not crests.
    xy = np.column_stack([geom.cyclic_gauss(mid_s[:, 0], 1.0), geom.cyclic_gauss(mid_s[:, 1], 1.0)])
    t, left, h, k, _ = geom.frames(np.column_stack([xy, mid_s[:, 2]]))
    cw = geom.turning_number(h) < 0
    if (direction == "clockwise") != cw:
        xy, pa, pb, mid_s = xy[::-1], pa[::-1], pb[::-1], mid_s[::-1]
        t, left, h, k, _ = geom.frames(np.column_stack([xy, mid_s[:, 2]]))
    side_a = np.sign(np.sum((pa[:, :2] - xy) * left[:, :2], axis=1))
    pl = np.where(side_a[:, None] > 0, pa, pb)
    pr = np.where(side_a[:, None] > 0, pb, pa)
    hl = np.linalg.norm(pl[:, :2] - xy, axis=1)
    hr = np.linalg.norm(pr[:, :2] - xy, axis=1)
    bank = np.arctan2(pl[:, 2] - pr[:, 2], hl + hr)
    z = geom.cyclic_gauss(0.5 * (pl[:, 2] + pr[:, 2]) - (hl - hr) / 2 * np.sin(bank), 0.5)
    # Start/finish line.
    i0 = 0
    if start:
        sx, sy = start
        i0 = int(np.argmin(np.hypot(xy[:, 0] - sx, xy[:, 1] - sy)))
        start_src = "--start"
    else:
        named = [p for p in prims if re.search(r"start|finish|gantry", p["text"], re.I)]
        if named:
            c = np.concatenate([p["positions"] for p in named]).mean(axis=0)
            i0 = int(np.argmin(np.hypot(xy[:, 0] - c[0], xy[:, 1] - c[1])))
            start_src = f"node named like start/finish ({len(named)} parts)"
        else:
            start_src = "none found: the first sample (give --start X,Y)"
    roll = lambda a: np.roll(a, -i0, axis=0)  # noqa: E731
    xy, z, bank, hl, hr = map(roll, (xy, z, bank, hl, hr))
    offset = np.array([xy[0, 0], xy[0, 1], 0.0])
    info = {"id": base, "name": name or base.replace("_", " ").title(), "kind": "imported", "fictional": False, "direction": direction,
            "layout": "imported", "source_file": os.path.abspath(file), "license": license, "start_source": start_src,
            "import_offset_m": offset.round(3).tolist(), "units_m": units}
    m = tm.TrackModel(info, xy[:, 0] - offset[0], xy[:, 1] - offset[1], z, geom.cyclic_gauss(bank, 2.0), geom.cyclic_gauss(hl, 2.0),
                      geom.cyclic_gauss(hr, 2.0))
    for p in prims:
        p["positions"] = p["positions"] - offset
    rP = rP - offset
    m.settings.update({"physics_ds_m": q["physics_ds_m"], "physics_lateral_m": q["physics_lateral_m"]})
    spec = {"surface": {}, "runoff": {"policy": "grass", "zones": []}, "grid": {"slots": 20, "offset_m": 15.0, "spacing_m": 8.0},
            "timing": {"sectors_m": "auto"}, "barriers": {}, "environment": {"grandstands": 0, "paddock_buildings": 0, "tree_density": 0.0,
                                                                              "braking_boards": False},
            "vehicle": {"lat_accel_g": 1.7, "brake_g": 1.5, "accel_g": 0.55, "top_speed_kph": 285}, "quality": q, "seed": 1}
    assemble.place_facilities(m, spec, provenance="procedural", main_span=None)
    # Kerbs and run-off from the asset where it has them.
    nb = int(np.ceil(m.length / 2.0))
    kerb_pts = [p["positions"][p["indices"]].mean(axis=1) for p in prims if p["role"] == "kerb"]
    if kerb_pts:
        sr = side_runs(m, np.concatenate(kerb_pts))
        ks = []
        for side in ("left", "right"):
            for a, b in runs_from_bins(sr[side][0], 2.0, nb):
                ks.append({"id": f"kerb_{len(ks) + 1:02d}", "side": side, "role": "imported", "from": round(a % m.length, 1), "to": round(b % m.length, 1),
                           "width_m": 1.2, "profile": "imported (visual mesh); physics profile by rule", "height_m": tm.KERB_HEIGHT,
                           "provenance": "imported_mesh"})
        m.elements["kerbs"] = ks
    zones = []
    for role, surf in (("gravel", "gravel"), ("runoff", "asphalt")):
        pts = [p["positions"][p["indices"]].mean(axis=1) for p in prims if p["role"] == role]
        if not pts:
            continue
        sr = side_runs(m, np.concatenate(pts))
        for side in ("left", "right"):
            bins, s_all, t_all = sr[side]
            for a, b in runs_from_bins(bins, 2.0, nb, 10.0):
                sel = m.in_span(s_all, a % m.length, b % m.length)
                hw = float(np.median(np.where(side == "left", m.hw_left, m.hw_right)))
                depth = float(np.clip(np.percentile(t_all[sel], 95) - hw - 1.2, 1.0, 200.0)) if sel.any() else 10.0
                zones.append({"surface": surf, "side": side, "from": round(a % m.length, 1), "to": round(b % m.length, 1), "depth": round(depth, 1),
                              "provenance": "imported_mesh"})
    if zones:
        m.elements["runoff"] = tm._merge_zones(m, zones)
    # Pit lane: an open strip's centreline.
    pit = [p for p in prims if p["role"] == "pit"]
    if pit:
        from .reconstruct import pit_from_points
        pP, pI = weld(pit)
        pl_loops = boundary_loops(pP, pI)
        if pl_loops:
            c, wd = ribbon_centre(pl_loops[0][1])
            pts = np.column_stack([c, np.clip(wd, 2.0, 20.0)])
            m.elements["pit_lane"] = pit_from_points(m, pts, float(np.median(pts[:, 3])), "imported_mesh")
    # Terrain: the asset's ground meshes, else ground made from the road.
    ground = [p for p in prims if p["role"] in ("terrain", "grass", "gravel", "runoff", "road", "kerb", "pit")]
    gP = np.concatenate([p["positions"] for p in ground])
    cell = q["terrain_cell_m"]
    has_terrain = any(p["role"] == "terrain" for p in prims)
    if has_terrain:
        T = np.concatenate([p["positions"][p["indices"]] for p in ground])
        lo = np.floor((gP[:, :2].min(axis=0)) / cell) * cell
        hi = gP[:, :2].max(axis=0)
        W, H = int((hi[0] - lo[0]) / cell) + 1, int((hi[1] - lo[1]) / cell) + 1
        tg = raster.Target(H, W, 1, fill_attr=np.nan)
        raster.draw(tg, (T[..., :2] - lo) / cell + 0.5, -T[..., 2], T[..., 2:3])
        z = tg.attr_image()[..., 0]
        z = np.where(np.isfinite(z), z, np.nanmin(z) if np.isfinite(z).any() else 0.0)
        hf = terr.Heightfield(lo, cell, z)
    else:
        hf = terr.generate(m, {"terrain": {"style": "flat", "relief_m": 0.0, "margin_m": 300.0}, "seed": 1}, cell)
    shift = -float(hf.z.min())
    hf.z += shift
    terr.fade_rim(hf)
    m.z = m.z + shift
    m.derive()
    for p in prims:
        p["positions"][:, 2] += shift
    rP[:, 2] += shift
    m.info["import_offset_m"][2] = -shift
    # Barriers from barrier meshes: per side, the nearest line beside the lap.
    bar = [p for p in prims if p["role"] == "barrier"]
    if bar:
        V = np.concatenate([p["positions"] for p in bar])
        sr = side_runs(m, V)
        bl = []
        for side in ("left", "right"):
            bins, s_all, t_all = sr[side]
            for a, b in runs_from_bins(bins, 2.0, nb, 10.0):
                ss = np.arange(a, b, 2.0)
                offs = []
                for s0 in ss:
                    sel = np.abs(((s_all - s0 + m.length / 2) % m.length) - m.length / 2) < 1.5
                    offs.append(np.min(t_all[sel]) if sel.any() else np.nan)
                offs = np.array(offs)
                ok = np.isfinite(offs)
                if ok.sum() < 5:
                    continue
                pts = m.offset_point(ss[ok] % m.length, m.side_sign(side) * offs[ok])
                pts[:, 2] = hf.sample(pts[:, 0], pts[:, 1])
                bl.append({"id": f"barrier_{len(bl) + 1:03d}", "kind": "guard_rail", "side": side, "from": round(a % m.length, 1),
                           "to": round(b % m.length, 1), "closed": False, "length_m": round(float(b - a), 1),
                           "points": pts.round(3).tolist(), "provenance": "imported_mesh"})
        m.elements["barriers"] = bl
    else:
        m.elements["barriers"] = tm.place_barriers(m, {}, m.elements.get("pit_lane"), "procedural")
    assemble.drape(m, hf)
    m.scenery = {"buildings": [], "grandstands": [], "trees": [], "roads": [], "lights": []}
    fid = surface_fidelity(m, rP, rI)
    m.provenance = {
        "layout": {"class": "imported_mesh", "how": "midline of the imported road mesh's two edge loops", "uncertainty_m": "that of the asset"},
        "elevation": {"class": "imported_mesh", "how": "road mesh edge heights"},
        "banking": {"class": "imported_mesh", "how": "height difference across the road mesh"},
        "width": {"class": "imported_mesh", "how": "distance between the edge loops"},
        "kerbs": {"class": "imported_mesh" if kerb_pts else "procedural", "how": "kerb meshes beside the lap" if kerb_pts else "apex-sim rule"},
        "runoff": {"class": "imported_mesh" if zones else "procedural", "how": "gravel/run-off meshes" if zones else "none"},
        "barriers": {"class": "imported_mesh" if bar else "procedural", "how": "barrier meshes, nearest line per side" if bar else "by rule"},
        "pit_lane": {"class": "imported_mesh" if pit else "none", "how": "pit lane strip centreline" if pit else "none in the asset"},
        "terrain": {"class": "imported_mesh" if has_terrain else "procedural", "how": "ground meshes rasterised" if has_terrain else "flat ground from the road"},
        "scenery": {"class": "imported_mesh", "how": "kept as imported meshes (visual/<id>_imported_lod*.glb)"},
        "physics_surface": {"class": "procedural", "how": "rebuilt from the extracted centreline; NOT the imported visual mesh",
                            "deviation_from_import": fid},
    }
    m.sources = [{"id": "asset", "path": os.path.abspath(file), "license": license, "class": "imported_mesh",
                  "note": "licence unknown: confirm the asset may be used and redistributed before shipping it" if license == "unknown" else ""}]
    m.info["layout_accuracy"] = {"vs_import": fid, "edge_loops_m": [round(la, 1), round(lb, 1)]}
    m.info["limitations"] = ["the asset's survey accuracy is unknown", "kerb physics profiles follow apex-sim's rule, not the mesh"]
    pipeline.save_model(w, m, hf)
    with open(w.p("source.json"), "w", encoding="utf-8") as f:
        json.dump(dict(spec, kind="imported", file=os.path.abspath(file), license=license, roles=roles), f, indent=1)
    imported = write_normalised(w, m, prims, q)
    res = pipeline.build_package(w, spec, q, force=True, skip_render=skip_render)
    res["import"] = {"roles_triangles": roles, "edge_loops_m": [round(la, 1), round(lb, 1)], "start": start_src, "surface_fidelity": fid,
                     "normalised": imported, "license": license}
    res["ok"] = res["validation"]["ok"]
    if license == "unknown":
        res["warnings"] = ["asset licence unknown: recorded in the report; confirm it before redistribution"]
    return res


def write_normalised(w, m, prims, q):
    """The imported meshes in the track frame, tiled by role, materials
    mapped to stable ids (the original name kept in extras); LOD1 by
    vertex clustering at 1 m."""
    out = {}
    for lod, grid_m in ((0, None), (1, 1.0)):
        comps = {}
        for p in prims:
            if p["role"] == "ignore":
                continue
            mid = ROLE_MATERIAL.get(p["role"], "building_wall") if not p.get("material_id") else p["material_id"]
            if mid not in mats.MATERIALS:
                mid = ROLE_MATERIAL.get(p["role"], "building_wall")
            P, I = p["positions"], p["indices"]
            if grid_m:
                key = np.round(P / grid_m).astype(np.int64)
                _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
                inv = inv.ravel()
                I = inv[I]
                I = I[(I[:, 0] != I[:, 1]) & (I[:, 1] != I[:, 2]) & (I[:, 0] != I[:, 2])]
                P = P[first]
            msh = M.Mesh(P, I, mid, p["material"] or p["role"], p["role"], P[:, :2] * 0.25, extras={"source_material": p["material"]})
            comps.setdefault(p["role"], []).append(msh)
        path = w.p("visual", f"{m.info['id']}_imported_lod{lod}.glb")
        table, info = visual.write_tiled(path, comps, q["tile_m"], {"id": m.info["id"], "kind": "imported", "lod": lod}, None, None, lod)
        out[f"lod{lod}"] = {"file": path, "triangles": sum(t["triangles"] for t in table), "bytes": info["bytes"]}
    return out
