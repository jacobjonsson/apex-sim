"""Visual and collision geometry from the canonical model: meshes per
component, split into square tiles for streaming, three visual levels of
detail, and a collision set with classified closed solids.

The visual road is the surface evaluator sampled coarsely (it is the same
surface as the physics grid, fewer samples); its levels of detail never
feed the physics or collision outputs.
"""

import math
import os

import numpy as np

from . import geom, gltf, materials as mats, mesh as M, model as tm, raster, surface, textures

LOD_DISTANCE = [0.0, 350.0, 1200.0]
ROAD_LOD = [  # along [x model ds], asphalt across, kerb across, verge across [m]
    (1, 2.0, 0.4, 1.5),
    (4, 4.0, 0.6, 3.0),
    (12, 50.0, 2.0, 60.0),
]
TERRAIN_CELL = [4.0, 8.0, 16.0]  # visual terrain spacing per level of detail [m]


def _uv_scale(material):
    tex = mats.MATERIALS.get(material, {}).get("pbr", {}).get("texture")
    return 1.0 / textures.TILE_M.get(tex, 4.0) if tex else 0.25


def road_meshes(m, hf, lod):
    k, lat, kerb, verge = ROAD_LOD[lod]
    n = max(16, int(round(m.length / (m.ds * k))))
    sq = np.arange(n) * (m.length / n)
    P, cells, _ = surface.evaluate(m, sq, lat, kerb_step=kerb, verge_step=verge, hf=hf, bake_ridges=False)
    # Texture coordinates in metres: along the lap, across the road.
    T = np.cumsum(np.concatenate([np.zeros((n, 1)), np.linalg.norm(np.diff(P, axis=1), axis=2)], axis=1), axis=1)
    T -= T[:, [T.shape[1] // 2]]
    out = []
    # Close the ring: duplicate the first row at s = length for UVs.
    P2 = np.concatenate([P, P[:1]], axis=0)
    S = np.concatenate([sq, [m.length]])
    T2 = np.concatenate([T, T[:1]], axis=0)
    cells2 = cells
    for code in np.unique(cells2):
        mid = mats.BY_CODE[int(code)]
        sc = _uv_scale(mid)
        UV = np.stack(np.broadcast_arrays(S[:, None] * sc, T2 * sc), axis=-1)
        mesh = M.grid(P2, False, UV, mid, f"road_{mid}", "road", cell_mask=(cells2 == code))
        out.append(mesh)
    return out


def pit_meshes(m, hf, lod):
    if not m.elements.get("pit_lane"):
        return []
    s, P, cells = surface.pit_surface(m, 2.0 if lod == 0 else 6.0)
    if lod:
        k = 3 if lod == 1 else 8
        idx = np.unique(np.concatenate([np.arange(0, len(s), k), [len(s) - 1]]))
        s, P = s[idx], P[idx]
    T = np.cumsum(np.concatenate([np.zeros((len(s), 1)), np.linalg.norm(np.diff(P, axis=1), axis=2)], axis=1), axis=1)
    sc = _uv_scale("pit_asphalt")
    UV = np.stack(np.broadcast_arrays(s[:, None] * sc, T * sc), axis=-1)
    P = P.copy()
    P[..., 2] += 0.01
    out = [M.grid(P, False, UV, "pit_asphalt", "pit_lane", "pit_lane")]
    if lod == 0:
        # Pit boxes painted on the lane.
        for b in m.elements["pit_lane"]["boxes"]:
            L, D = b["size_m"]
            c = np.array(b["position"])
            for side in (-1, 1):
                o = c[:2] + np.array([math.cos(b["heading"]), math.sin(b["heading"])]) * side * L / 2
                bx = M.box([o[0], o[1], c[2] + 0.005], (0.15, D, 0.012), b["heading"], "line_paint", "pit_box", "pit_lane", top=True)
                out.append(bx)
    return out


def road_band_mask(m, hf, extra=0.0):
    """Terrain samples under the road and verge band (or the pit lane)."""
    band = {}
    for side in ("left", "right"):
        depth, _ = tm.runoff_depth(m, side)
        band[side] = m.half_width(side) + tm.kerb_width(m, side) + np.maximum(tm.VERGE_FLAT, depth) + extra
    step = max(1, int(round(hf.cell / m.ds)))
    idx = np.append(np.arange(0, m.n, step), 0)
    sq = m.s[idx]
    pr = m.offset_point(sq, -band["right"][idx])[:, :2]
    pl = m.offset_point(sq, band["left"][idx])[:, :2]
    tris = [np.stack([pr[:-1], pr[1:], pl[1:]], 1), np.stack([pr[:-1], pl[1:], pl[:-1]], 1)]
    pit = m.elements.get("pit_lane")
    if pit:
        pts = np.array(pit["points"])
        _, left = M.polyline_frames(pts)
        a = pts[:, :2] - left * (pts[:, 3:4] / 2 + 1.0 + extra)
        b = pts[:, :2] + left * (pts[:, 3:4] / 2 + 1.0 + extra)
        tris += [np.stack([a[:-1], a[1:], b[1:]], 1), np.stack([a[:-1], b[1:], b[:-1]], 1)]
    T = np.concatenate(tris)
    px = (T - np.array(hf.origin)) / hf.cell + 0.5
    t = raster.Target(hf.rows, hf.cols, 1)
    raster.draw(t, px, np.zeros(T.shape[:2]), np.ones(T.shape[:2] + (1,)))
    return t.hit()


def terrain_meshes(hf, under_road, stride, lower=0.25):
    Z = hf.z[::stride, ::stride].copy()
    U = under_road[::stride, ::stride]
    # Hidden under the road surface: lowered so they never poke through.
    Z[U] -= lower
    rows, cols = Z.shape
    xs = hf.origin[0] + np.arange(cols) * hf.cell * stride
    ys = hf.origin[1] + np.arange(rows) * hf.cell * stride
    GX, GY = np.meshgrid(xs, ys)
    P = np.stack([GX, GY, Z], axis=-1)
    # Rows go north (+y) and columns east (+x): (row, col) -> (col
    # across, row along) so quads wind anticlockwise from above.
    P = np.transpose(P, (1, 0, 2))
    Ut = U.T
    keep = ~(Ut[:-1, :-1] & Ut[1:, :-1] & Ut[:-1, 1:] & Ut[1:, 1:])
    sc = _uv_scale("terrain")
    UV = P[..., :2] * sc
    mesh = M.grid(P, False, UV, "terrain", "terrain", "terrain", cell_mask=keep)
    return [mesh]


BARRIER_GEOM = {  # height, thickness, material
    "guard_rail": (0.75, 0.3, "barrier_steel"),
    "tyre_wall": (1.0, 1.2, "tyre_rubber"),
    "wall": (1.1, 0.4, "concrete"),
    "catch_fence": (3.5, 0.08, "fence_mesh"),
    "fence": (1.6, 0.06, "fence_mesh"),
    "pit_wall": (1.1, 0.6, "concrete"),
}


def barrier_meshes(b, lod, solid=False):
    pts = np.array(b["points"])
    h, th, mat = BARRIER_GEOM.get(b["kind"], BARRIER_GEOM["guard_rail"])
    sg = 1.0 if b["side"] == "left" else -1.0
    l0, l1 = (0.0, th) if sg > 0 else (-th, 0.0)
    if lod >= 2:
        pts = pts[::4] if len(pts) > 8 else pts
    out = []
    if b["kind"] == "guard_rail" and lod == 0 and not solid:
        for z0, z1 in ((0.42, 0.62), (0.62, 0.78)):
            prof = [(l0, z0), (l0, z1), (l1 * 0.3 + l0 * 0.7, z1), (l1 * 0.3 + l0 * 0.7, z0)]
            out.append(M.extrude(pts, prof, mat, b["id"], "barrier"))
        # Posts every 4 m.
        along = geom.polyline_lengths(pts)
        for d in np.arange(1.0, along[-1], 4.0):
            p = np.array([np.interp(d, along, pts[:, i]) for i in range(3)])
            out.append(M.box(p, (0.12, 0.12, 0.75), 0.0, "barrier_steel", "post", "barrier", top=True))
        return out
    if b["kind"] in ("catch_fence", "fence") and not solid:
        prof = [(l0, 0.0), (l0, h), (l1, h), (l1, 0.0)]
        out.append(M.extrude(pts, prof, "fence_mesh", b["id"], "barrier"))
        if lod == 0:
            along = geom.polyline_lengths(pts)
            for d in np.arange(0.5, along[-1], 4.0):
                p = np.array([np.interp(d, along, pts[:, i]) for i in range(3)])
                out.append(M.box(p, (0.08, 0.08, h), 0.0, "barrier_steel", "post", "barrier"))
        return out
    prof = [(l0, -0.2), (l0, h), (l1, h), (l1, -0.2)]
    out.append(M.extrude(pts, prof, mat, b["id"], "barrier"))
    if solid:
        out.extend(_caps(pts, prof, mat, b["id"]))
    return out


def _caps(pts, prof, mat, name):
    """End faces of an extruded closed profile (makes it a closed solid)."""
    _, left = M.polyline_frames(pts)
    caps = []
    for end, sgn in ((0, -1), (len(pts) - 1, 1)):
        p, lf = pts[end], left[end]
        V = [[p[0] + lf[0] * a, p[1] + lf[1] * a, p[2] + b] for a, b in prof]
        I = [[0, 1, 2], [0, 2, 3]] if sgn < 0 else [[0, 2, 1], [0, 3, 2]]
        caps.append(M.Mesh(V, I, mat, name + "_cap", "barrier"))
    return caps


def building_meshes(b, lod, grandstand=False, solid=False):
    fp = np.array(b["footprint"])
    z0 = b.get("base_z", 0.0) - 0.5
    z1 = b.get("base_z", 0.0) + b["height_m"]
    if grandstand and lod == 0 and not solid:
        return grandstand_meshes(b)
    walls, roof = M.prism(fp, z0, z1, "building_wall" if not grandstand else "seat_plastic", "building_roof", b["id"], "building")
    out = [walls, roof]
    if solid:
        base = M.Mesh([[p[0], p[1], z0] for p in fp], [[0, i + 1, i] for i in range(1, len(fp) - 1)], "building_wall", b["id"] + "_base", "building")
        if geom.polygon_area(fp) < 0:
            base.indices = base.indices[:, ::-1]
        out.append(base)
    if lod == 0 and b.get("kind") == "pit_building" and not solid:
        # A glazed band along the upper floor.
        out.append(M.prism(_shrink(fp, -0.05), z1 - 3.2, z1 - 1.2, "glass", "glass", b["id"] + "_glass", "building")[0])
    return out


def _shrink(fp, d):
    c = fp.mean(axis=0)
    return c + (fp - c) * (1 + d / max(np.linalg.norm(fp - c, axis=1).mean(), 1e-6))


def grandstand_meshes(b):
    fp = np.array(b["footprint"])
    f = np.array(b["facing"])
    centre = fp.mean(axis=0)
    # Long axis of the rectangle.
    e = fp[1] - fp[0]
    L = float(np.linalg.norm(e))
    D = float(np.linalg.norm(fp[2] - fp[1]))
    heading = math.atan2(e[1], e[0])
    out = []
    steps = 8
    z0 = b.get("base_z", 0.0)
    for i in range(steps):
        depth = D / steps
        back = -f * (-D / 2 + (i + 0.5) * depth)
        c = centre + back
        out.append(M.box([c[0], c[1], z0 - 0.3], (L, depth, 0.6 + i * 1.0), heading, "seat_plastic", b["id"], "grandstand"))
    # Back wall and roof.
    bc = centre - f * (-D / 2 + D)
    out.append(M.box([bc[0], bc[1], z0 - 0.3], (L, 0.4, b["height_m"] + 0.3), heading, "building_wall", b["id"] + "_back", "grandstand"))
    out.append(M.box([centre[0], centre[1], z0 + b["height_m"]], (L + 2, D + 3, 0.4), heading, "building_roof", b["id"] + "_roof", "grandstand"))
    for t in (-0.45, 0.0, 0.45):
        p = centre + np.array([math.cos(heading), math.sin(heading)]) * t * L + f * (D / 2)
        out.append(M.box([p[0], p[1], z0], (0.3, 0.3, b["height_m"]), heading, "barrier_steel", "column", "grandstand"))
    return out


def tree_prototypes(lod):
    """Unit trees (1 m tall, crown radius 1 m at the scale's xy): conifer
    and broadleaf, per level of detail."""
    if lod == 0:
        con = [M.cylinder([0, 0, 0], 0.06, 0.3, 6, "bark"), M.cone([0, 0, 0.2], 1.0, 0.55, 10), M.cone([0, 0, 0.5], 0.7, 0.5, 10)]
        broad = [M.cylinder([0, 0, 0], 0.08, 0.5, 6, "bark"), M.blob([0, 0, 0.62], [1.0, 1.0, 0.42], detail=1)]
    else:
        con = [M.cone([0, 0, 0.1], 1.0, 0.9, 5)]
        broad = [M.blob([0, 0, 0.6], [1.0, 1.0, 0.45], detail=0)]
    return {"conifer": con, "broadleaf": broad}


def trees_baked(trees, lod):
    proto = tree_prototypes(lod)
    out = []
    for kind in ("conifer", "broadleaf"):
        sel = [t for t in trees if t[5] == kind]
        if not sel:
            continue
        for part in proto[kind]:
            P0, I0 = part.positions, part.indices
            arr = np.array([[t[0], t[1], t[2], t[3], t[4]] for t in sel])
            S = np.stack([arr[:, 4], arr[:, 4], arr[:, 3]], axis=1)
            P = (P0[None, :, :] * S[:, None, :] + arr[:, None, :3]).reshape(-1, 3)
            I = (I0[None, :, :] + (np.arange(len(sel)) * len(P0))[:, None, None]).reshape(-1, 3)
            out.append(M.Mesh(P, I, part.material, f"trees_{kind}", "vegetation", P[:, :2] * 0.2))
    return out


def trackside_meshes(m, lod):
    out = []
    for p in m.elements["marshal_posts"]:
        x, y, z = p["position"]
        out.append(M.box([x, y, z], (2.0, 2.0, 2.4), 0.0, "paint_orange", p["id"], "marshal_post"))
        if lod == 0:
            out.append(M.box([x, y, z + 2.4], (2.6, 2.6, 0.15), 0.0, "building_roof", p["id"] + "_roof", "marshal_post"))
    if lod == 0:
        idx = {300: 0, 200: 1, 100: 2}
        for s in m.elements["signs"]:
            x, y, z = s["position"]
            hd = s["heading"]
            out.append(M.box([x, y, z], (0.1, 0.1, 2.2), hd, "barrier_steel", "board_post", "signs"))
            # The board faces oncoming cars: a quad across the track.
            c, sn = math.cos(hd), math.sin(hd)
            left = np.array([-sn, c])
            a = np.array([x, y]) - left * 0.6
            b = np.array([x, y]) + left * 0.6
            u0 = idx[s["value"]] / 3.0
            V = [[a[0], a[1], z + 1.0], [b[0], b[1], z + 1.0], [b[0], b[1], z + 2.2], [a[0], a[1], z + 2.2]]
            UV = [[u0 + 1 / 3, 1.0], [u0, 1.0], [u0, 0.0], [u0 + 1 / 3, 0.0]]
            out.append(M.Mesh(V, [[0, 2, 1], [0, 3, 2]], "signboard", f"board_{s['corner']}_{s['value']}", "signs", UV))
        # Start gantry over the line.
        ln = m.elements["timing"]["lines"][0]
        a, b = np.array(ln["from"]), np.array(ln["to"])
        d = b - a
        hd = math.atan2(d[1], d[0])
        for e, sg in ((a, -1), (b, 1)):
            o = e[:2] + d[:2] / np.linalg.norm(d[:2]) * sg * 2.5
            out.append(M.box([o[0], o[1], e[2]], (0.6, 0.6, 7.0), hd, "barrier_steel", "gantry_leg", "gantry"))
        mid = (a + b) / 2
        out.append(M.box([mid[0], mid[1], mid[2] + 6.2], (float(np.linalg.norm(d[:2])) + 5.6, 0.8, 0.9), hd, "barrier_steel", "gantry_beam", "gantry"))
        out.append(M.box([mid[0], mid[1], mid[2] + 5.4], (3.0, 0.5, 0.7), hd, "lamp", "start_lights", "gantry"))
    for i, l in enumerate(m.scenery.get("lights", [])):
        x, y = l["position"]
        z = l.get("z", 0.0)
        out.append(M.cylinder([x, y, z], 0.25, l["height_m"], 6, "barrier_steel", f"light_{i}", "lighting"))
        if lod == 0:
            out.append(M.box([x, y, z + l["height_m"]], (1.5, 0.6, 0.8), 0.0, "lamp", f"lamp_{i}", "lighting"))
    return out


def road_access_meshes(m, hf):
    out = []
    for r in m.scenery.get("roads", []):
        pts = np.array(r["points"])
        z = hf.sample(pts[:, 0], pts[:, 1]) + 0.05
        P3 = np.column_stack([pts, z])
        w = r["width_m"] / 2
        prof_mesh = M.extrude(P3, [(w, 0.0), (-w, 0.0)], "pit_asphalt", r["id"], "access_road", closed_profile=False, uv_scale=0.25)
        if prof_mesh:
            out.append(prof_mesh)
    return out


def components(m, hf, lod):
    """{component: [meshes]} for one level of detail (track frame)."""
    comps = {"road": road_meshes(m, hf, lod), "pit_lane": pit_meshes(m, hf, lod)}
    under = road_band_mask(m, hf)
    comps["terrain"] = terrain_meshes(hf, under, max(1, int(round(TERRAIN_CELL[lod] / hf.cell))))
    comps["barriers"] = [x for b in m.elements["barriers"] for x in barrier_meshes(b, lod)]
    pit = m.elements.get("pit_lane")
    if pit:
        pw = {"id": "pit_wall", "kind": "pit_wall", "side": pit["side"], "points": pit["pit_wall"]}
        comps["barriers"] += barrier_meshes(pw, lod)
        if lod == 0:
            fence = dict(pw, kind="catch_fence", points=[[p[0], p[1], p[2] + 1.1] for p in pit["pit_wall"]], id="pit_fence")
            comps["barriers"] += barrier_meshes(fence, lod)
    comps["buildings"] = [x for b in m.scenery.get("buildings", []) for x in building_meshes(b, lod)]
    comps["grandstands"] = [x for b in m.scenery.get("grandstands", []) for x in building_meshes(b, lod, grandstand=True)]
    comps["trackside"] = trackside_meshes(m, lod)
    comps["roads"] = road_access_meshes(m, hf)
    if lod == 1:
        comps["vegetation"] = trees_baked(m.scenery.get("trees", []), 1)
    return comps


def collision_components(m, hf, sections):
    comps = {}
    road = []
    for sec in sections:
        P = sec["positions"]
        cells = sec["materials"]
        closed = sec["closed"]
        for code in np.unique(cells):
            mid = mats.BY_CODE[int(code)]
            mesh = M.grid(P, closed, None, mid, f"{sec['name']}_{mid}", "road_surface", cell_mask=(cells == code))
            road.append(mesh)
    comps["road_surface"] = road
    under = np.zeros((hf.rows, hf.cols), dtype=bool)
    comps["terrain"] = terrain_meshes(hf, under, 1, lower=0.0)
    sol = [x for b in m.elements["barriers"] for x in barrier_meshes(b, 1, solid=True)]
    pit = m.elements.get("pit_lane")
    if pit:
        sol += barrier_meshes({"id": "pit_wall", "kind": "pit_wall", "side": pit["side"], "points": pit["pit_wall"]}, 1, solid=True)
    comps["barriers"] = sol
    comps["buildings"] = [x for b in m.scenery.get("buildings", []) + m.scenery.get("grandstands", []) for x in building_meshes(b, 1, solid=True)]
    trunks = []
    for t in m.scenery.get("trees", []):
        trunks.append(M.cylinder([t[0], t[1], t[2]], max(0.15, t[3] * 0.012), t[3] * 0.4, 6, "bark", "trunk", "vegetation"))
    comps["vegetation"] = [M.merge(trunks)] if trunks else []
    return comps


def write_tiled(path, comps, tile, extras, textures_png=None, instances=None, lod=0, collision=False):
    """Write components into one GLB: a root, a node per tile, a child per
    component holding its primitives (one per material). Returns the
    streaming table for this file."""
    w = gltf.Writer(textures_png)
    root = w.node(extras.get("id", "track"), extras={"lod": lod, "collision": collision, "tile_m": tile})
    tiles = {}
    for comp, meshes in comps.items():
        byk = {}
        for msh in meshes:
            if msh is None or not msh.triangles:
                continue
            msh = msh.drop_degenerate()
            for key, part in M.split_tiles(msh, tile).items():
                byk.setdefault(key, []).append(part)
        for key, parts in byk.items():
            tiles.setdefault(key, {})[comp] = M.by_material(parts)
    table = []
    for key in sorted(tiles):
        cx, cy = (key[0] + 0.5) * tile, (key[1] + 0.5) * tile
        origin = np.array([cx, cy, 0.0])
        tnode = w.node(f"tile_{key[0]}_{key[1]}", origin=origin, parent=root, extras={"tile": list(key), "lod": lod})
        lo, hi, tris, names = np.full(3, np.inf), np.full(3, -np.inf), 0, []
        for comp, bymat in tiles[key].items():
            ms = list(bymat.values())
            mi = w.mesh(ms, origin, f"{comp}_{key[0]}_{key[1]}", {"component": comp}, normals=not collision)
            if mi is None:
                continue
            klass = sorted({mats.MATERIALS.get(x.material, {}).get("collision", "none") for x in ms})
            nm = f"tile_{key[0]}_{key[1]}/{comp}"
            w.node(nm, mesh=mi, parent=tnode, extras={"component": comp, "collision_class": klass if collision else None})
            for x in ms:
                a, b = x.bounds()
                lo, hi = np.minimum(lo, a), np.maximum(hi, b)
                tris += x.triangles
            names.append(nm)
        table.append({"tile": list(key), "centre": [cx, cy], "bounds": [lo.round(2).tolist(), hi.round(2).tolist()], "triangles": tris,
                      "nodes": names})
    if instances:
        for key, inst in instances.items():
            cx, cy = (key[0] + 0.5) * tile, (key[1] + 0.5) * tile
            origin = np.array([cx, cy, 0.0])
            for kind, data in inst.items():
                proto = tree_prototypes(0)[kind]
                mi = w.mesh(list(M.by_material(proto).values()), np.zeros(3), f"tree_{kind}", {"component": "vegetation", "prototype": kind})
                w.node(f"tile_{key[0]}_{key[1]}/trees_{kind}", mesh=mi, origin=origin, parent=root,
                       extras={"component": "vegetation", "instances": len(data["translation"])}, instances=data)
    info = w.write(path, extras)
    return table, info


def tree_instances(trees, tile):
    out = {}
    for t in trees:
        key = M.tile_key(t[0], t[1], tile)
        d = out.setdefault(key, {}).setdefault(t[5], {"translation": [], "scale": [], "yaw": []})
        d["translation"].append([t[0], t[1], t[2]])
        d["scale"].append([t[4], t[4], t[3]])
        d["yaw"].append((hash((round(t[0], 1), round(t[1], 1))) % 628) / 100.0)
    for k in out:
        for kind in out[k]:
            out[k][kind] = {a: np.array(b) for a, b in out[k][kind].items()}
    return out


def build_all(m, hf, sections, outdir, quality):
    """Write visual LOD GLBs and the collision GLB. Returns facts."""
    os.makedirs(os.path.join(outdir, "visual"), exist_ok=True)
    os.makedirs(os.path.join(outdir, "physics"), exist_ok=True)
    tid = m.info["id"]
    tile = float(quality.get("tile_m", 300.0))
    tex = textures.build(int(quality.get("texture_px", 256)))
    facts = {"lods": [], "tile_m": tile}
    streaming = {"format": "apex-track-package streaming", "version": 1, "tile_m": tile, "frame": m.frame,
                 "lod_distances_m": LOD_DISTANCE, "lods": []}
    for lod in range(3):
        comps = components(m, hf, lod)
        inst = tree_instances(m.scenery.get("trees", []), tile) if lod == 0 else None
        path = os.path.join(outdir, "visual", f"{tid}_lod{lod}.glb")
        table, info = write_tiled(path, comps, tile, {"id": tid, "lod": lod, "kind": "visual"}, tex if lod == 0 else
                                  {k: v for k, v in tex.items() if not k.endswith("_normal")}, inst, lod)
        tri = sum(t["triangles"] for t in table)
        trees = sum(len(d["translation"]) for k in (inst or {}).values() for d in k.values())
        facts["lods"].append({"lod": lod, "file": os.path.relpath(path, outdir), "bytes": info["bytes"], "triangles": tri,
                              "tiles": len(table), "instanced_trees": trees,
                              "components": {c: int(sum(x.triangles for x in ms if x is not None)) for c, ms in comps.items()}})
        streaming["lods"].append({"lod": lod, "file": os.path.relpath(path, outdir).replace("\\", "/"), "from_m": LOD_DISTANCE[lod],
                                  "tiles": table})
    ccomps = collision_components(m, hf, sections)
    cpath = os.path.join(outdir, "physics", f"{tid}_collision.glb")
    table, info = write_tiled(cpath, ccomps, tile, {"id": tid, "kind": "collision"}, None, None, 0, collision=True)
    facts["collision"] = {"file": os.path.relpath(cpath, outdir), "bytes": info["bytes"], "triangles": sum(t["triangles"] for t in table),
                          "components": {c: int(sum(x.triangles for x in ms if x is not None)) for c, ms in ccomps.items()}}
    streaming["collision"] = {"file": os.path.relpath(cpath, outdir).replace("\\", "/"), "tiles": table}
    return facts, streaming, ccomps
