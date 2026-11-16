"""Real circuits from public data, through tools/track-import.

track-import already does the hard, data-specific part (it fetches
LiDAR terrain and OpenStreetMap after asking, chains the lap from the
raceway ways, measures the asphalt edges, builds the heightmap, the pit
lane and the measured scenery, and checks the result). This module:

1. resolves what to build: a circuit name (discovery finds the curated
   or a draft recipe), a recipe, a discovery directory, or an existing
   apex-sim track file;
2. checks the recipe's raw data is on disk (`track-import fetch
   --dry-run`) and stops with exit 7 if something would be downloaded
   without --allow-download;
3. runs track-import on a copy of the recipe whose outputs go into the
   work directory (no library entry, nothing in data/tracks changes);
4. converts the track file, heightmap and scenery into the canonical
   package, with each element's provenance class and sources;
5. measures the result against its own sources: the reconstructed
   centreline against the OpenStreetMap raceway ways, its heights against
   the raw DTM, its length against the published length (Wikidata);
6. builds the package's physics, visual and collision outputs and
   validates them like any other.
"""

import json
import os
import re
import shutil
import subprocess
import tomllib

import numpy as np

from . import assemble, catalog, discover, environment, geom, geotiff, model as tm, pipeline, runtime, spec as specmod, terrain as terr

FRAME_RE = re.compile(r"# Frame: .*? at (National Grid|ETRS89 / UTM (\d+)N) E ([\d.]+), N ([\d.]+); z up from .*?, ([\d.]+) m above (.*?)\.\s*$", re.M)


def parse_frame(text):
    m = FRAME_RE.search(text)
    if not m:
        return None
    grid = "osgb" if m.group(1) == "National Grid" else f"utm{m.group(2)}"
    return {"grid": grid, "easting": float(m.group(3)), "northing": float(m.group(4)), "height": float(m.group(5)), "datum": m.group(6)}


def grid_xy(frame, lat, lon):
    if frame["grid"] == "osgb":
        return geom.latlon_to_osgb(lat, lon)
    E, N, _ = geom.latlon_to_utm(lat, lon, int(frame["grid"][3:]))
    return E, N


def model_from_sim_track(toml_path, quality, kind="real"):
    """A canonical model (and heightfield, scenery) from an apex-sim track
    file and the files beside it."""
    with open(toml_path, encoding="utf-8") as f:
        text = f.read()
    d = tomllib.loads(text)
    pts = np.array([p + [0.0] * (5 - len(p)) if len(p) < 5 else p for p in d["points"]], dtype=float)
    if (pts[:, 4] == 0).any():
        pts[pts[:, 4] == 0, 4] = d["width"]
    dense, length = geom.catmull_rom_closed(np.column_stack([pts[:, :3], np.radians(pts[:, 3]), pts[:, 4]]), quality["model_ds_m"])
    tid = os.path.splitext(os.path.basename(toml_path))[0]
    info = {"id": tid, "name": d["name"], "kind": kind, "fictional": False, "layout": "as built by track-import",
            "credits_note": None, "sim_source": "track-import"}
    m = tm.TrackModel(info, dense[:, 0], dense[:, 1], dense[:, 2], dense[:, 3], dense[:, 4] / 2, dense[:, 4] / 2)
    tn = geom.turning_number(m.heading)
    m.info["direction"] = "anticlockwise" if tn > 0 else "clockwise"
    m.settings.update({"kerb_width_m": d.get("kerb_width", 1.2), "kerb_radius_m": d.get("kerb_radius", 130.0),
                       "verge_width_m": d.get("verge_width", 14.0), "roughness_m": d.get("roughness", 0.0015),
                       "line_grip": d.get("surface", {}).get("line_grip", 0.9), "crown_pct": 0.0, "kerb_profile": "ridged",
                       "physics_ds_m": quality["physics_ds_m"], "physics_lateral_m": quality["physics_lateral_m"]})
    frame = parse_frame(text)
    if frame:
        m.frame["geo"] = frame
    notes = [ln[2:] for ln in text.splitlines() if ln.startswith("# ")]
    m.info["file_notes"] = notes[:40]
    hf = None
    hm = d.get("heightmap")
    if hm:
        hf = terr.from_sim_height(os.path.join(os.path.dirname(toml_path), hm["file"]), hm["origin"], hm["cell"], hm["cols"], hm["rows"],
                                  hm.get("scale", 0.01))
    return m, hf, d, frame


def pit_from_points(m, pts, width, provenance):
    """A pit lane element (with procedural boxes, wall and garages) from
    lane points [x, y, z, width] in driving order."""
    P = np.asarray(pts, dtype=float)
    idx, ref = m.coarse(1.0)
    d, j = geom.nearest_points(P[:, :2], ref[:, :2])
    s_near = m.s[idx[j]]
    mid = len(P) // 2
    left = m.left[idx[j[mid]], :2]
    side = "left" if np.dot(P[mid, :2] - ref[j[mid], :2], left) > 0 else "right"
    entry_s, exit_s = float(s_near[0]), float(s_near[-1])
    # Boxes along the middle of the lane, on its outer half.
    seg = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1)
    along = np.concatenate([[0.0], np.cumsum(seg)])
    L = along[-1]
    _, lf = _frames2(P)
    sg = 1.0 if side == "left" else -1.0
    boxes = []
    n_boxes = max(1, int(0.5 * L / 12.0))
    first = 0.25 * L
    for b in range(min(n_boxes, 40)):
        u = first + b * 12.0
        if u > 0.75 * L:
            break
        k = int(np.searchsorted(along, u))
        k = min(max(k, 1), len(P) - 1)
        c = P[k, :3] + np.append(lf[k] * sg * (P[k, 3] / 2 - 2.5), 0.0)
        hd = float(np.arctan2(*(P[k, :2] - P[k - 1, :2])[::-1]))
        boxes.append({"index": b + 1, "s_lane": round(float(u), 1), "position": [round(float(v), 3) for v in c], "heading": round(hd, 5),
                      "size_m": [9.6, 5.0]})
    # Pit wall between lane and lap along the lane's middle 70 %.
    sel = (along > 0.15 * L) & (along < 0.85 * L)
    wall = P[sel, :3] - np.column_stack([lf[sel] * sg * (P[sel, 3:4] / 2 + 1.3), np.zeros(sel.sum())])
    return {"side": side, "width_m": float(width), "speed_limit_kph": 60.0, "entry_s": round(entry_s, 2), "exit_s": round(exit_s, 2),
            "points": [[round(float(v), 3) for v in r] for r in P], "boxes": boxes,
            "pit_wall": [[round(float(v), 3) for v in r] for r in wall],
            "garage_offset_m": float(np.median(d) + width / 2 + 2.0), "garage_from_s": round(float(m.s[idx[j[int(len(P) * 0.25)]]]), 2),
            "garage_to_s": round(float(m.s[idx[j[int(len(P) * 0.75)]]]), 2), "speed_limit_lines_s": [round(entry_s, 2), round(exit_s, 2)],
            "provenance": provenance, "boxes_provenance": "procedural"}


def _frames2(P):
    d = np.zeros((len(P), 2))
    d[1:-1] = P[2:, :2] - P[:-2, :2]
    d[0], d[-1] = P[1, :2] - P[0, :2], P[-1, :2] - P[-2, :2]
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    return d, np.column_stack([-d[:, 1], d[:, 0]])


def load_scenery(m, path, hf):
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        text = f.read()
    d = tomllib.loads(text)
    sc = {"buildings": [], "grandstands": [], "trees": [], "roads": [], "lights": []}
    trees = np.array(d.get("trees", []), dtype=float).reshape(-1, 4)
    if len(trees):
        z = hf.sample(trees[:, 0], trees[:, 1]) if hf else np.zeros(len(trees))
        for (x, y, h, c), zz in zip(trees, z):
            sc["trees"].append([round(x, 2), round(y, 2), round(float(zz), 2), round(h, 1), round(c, 1), "broadleaf" if c / max(h, 1) > 0.25 else "conifer"])
    barriers = []
    for i, b in enumerate(d.get("barrier", [])):
        p = np.array(b["points"], dtype=float)
        z = hf.sample(p[:, 0], p[:, 1]) if hf else np.zeros(len(p))
        # Which side of the lap: from its middle point.
        idx, ref = m.coarse(2.0)
        dd, j = geom.nearest_points(p[len(p) // 2:len(p) // 2 + 1, :2], ref[:, :2])
        side = "left" if np.dot(p[len(p) // 2, :2] - ref[j[0], :2], m.left[idx[j[0]], :2]) > 0 else "right"
        L = float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))
        barriers.append({"id": f"barrier_{i + 1:03d}", "kind": b["kind"], "side": side, "from": None, "to": None, "closed": False,
                         "length_m": round(L, 1), "points": [[round(float(a), 3), round(float(bb), 3), round(float(c), 3)] for (a, bb), c in zip(p, z)],
                         "provenance": "gis"})
    for i, b in enumerate(d.get("building", [])):
        fp = [[float(x), float(y)] for x, y in b["footprint"]]
        arr = np.array(fp)
        base = float(np.min(hf.sample(arr[:, 0], arr[:, 1]))) if hf else 0.0
        e = {"id": f"{b.get('kind', 'block')}_{i + 1}", "kind": b.get("kind", "block"), "footprint": fp, "height_m": float(b["height"]),
             "base_z": round(base, 3), "provenance": "gis+survey" if "DSM" in text else "gis"}
        if b.get("kind") == "grandstand":
            c = arr.mean(axis=0)
            dd, j = geom.nearest_points(c[None], m.xyz()[:, :2])
            f = m.xyz()[j[0], :2] - c
            e["facing"] = (f / max(np.linalg.norm(f), 1e-6)).tolist()
            e["id"] = f"grandstand_{i + 1}"
            sc["grandstands"].append(e)
        else:
            sc["buildings"].append(e)
    return {"scenery": sc, "barriers": barriers, "trackside": d.get("trackside", {}), "measured_trees": len(trees) > 0, "text": text}


def compare_layout(m, frame, outline_path):
    """Distance from the reconstructed centreline to the OpenStreetMap
    raceway ways it was built from (fidelity to the source, not absolute
    accuracy: OSM itself is mapped to a few metres)."""
    with open(outline_path, encoding="utf-8") as f:
        j = json.load(f)
    segs_a, segs_b = [], []
    for e in j.get("elements", []):
        if e.get("type") != "way" or "geometry" not in e:
            continue
        name = e.get("tags", {}).get("name", "")
        if re.search(r"pit|kart|moto", name, re.I):
            continue
        g = e["geometry"]
        E, N = grid_xy(frame, np.array([p["lat"] for p in g]), np.array([p["lon"] for p in g]))
        xy = np.column_stack([E - frame["easting"], N - frame["northing"]])
        segs_a.append(xy[:-1])
        segs_b.append(xy[1:])
    if not segs_a:
        return None
    A, B = np.concatenate(segs_a), np.concatenate(segs_b)
    idx, pts = m.coarse(2.0)
    d, _, _ = geom.point_segment_distance(pts[:, :2], A, B)
    return {"reference": "OpenStreetMap highway=raceway ways (the reconstruction's own input)", "samples": int(len(d)),
            "mean_m": round(float(d.mean()), 3), "p50_m": round(float(np.median(d)), 3), "p95_m": round(float(np.percentile(d, 95)), 3),
            "max_m": round(float(d.max()), 3), "max_at_s": round(float(m.s[idx[int(np.argmax(d))]]), 1)}


def compare_elevation(m, frame, dtm_path):
    try:
        r = geotiff.read(dtm_path)
    except (OSError, ValueError) as e:
        return {"error": str(e)}
    idx, pts = m.coarse(2.0)
    zr = r.sample(pts[:, 0] + frame["easting"], pts[:, 1] + frame["northing"]) - frame["height"]
    ok = np.isfinite(zr)
    dz = pts[ok, 2] - zr[ok]
    return {"reference": f"raw DTM {os.path.basename(dtm_path)} ({r.pixel[0]:g} m cells) at the centreline", "samples": int(ok.sum()),
            "mean_m": round(float(dz.mean()), 3), "rms_m": round(float(np.sqrt(np.mean(dz ** 2))), 3), "p95_abs_m": round(float(np.percentile(np.abs(dz), 95)), 3),
            "max_abs_m": round(float(np.max(np.abs(dz))), 3),
            "note": "the track's heights are the DTM fitted to a smooth road plane, so a residual of a few centimetres is the smoothing"}


def prepare_recipe(recipe, w, cwd):
    """A copy of the recipe whose outputs land in the work directory, with
    no library table (nothing in data/tracks changes)."""
    with open(recipe, encoding="utf-8") as f:
        text = f.read()
    d = tomllib.loads(text)
    stem = os.path.basename(d["output"])
    target = os.path.relpath(w.p("sim", stem), os.path.join(cwd, "data")).replace("\\", "/")
    lines = text.splitlines()
    out, section, done = [], None, False
    for ln in lines:
        h = re.match(r"^\s*\[\[?([A-Za-z_]+)\]?\]\s*$", ln)
        if h:
            section = h.group(1)
        if section == "library":
            continue
        if section is None and not done and re.match(r"^output\s*=", ln):
            ln = f'output = "{target}"'
            done = True
        elif section == "far" and re.match(r"^output\s*=", ln):
            far_stem = os.path.basename(d["far"]["output"])
            ln = f'output = "{os.path.relpath(w.p("sim", far_stem), os.path.join(cwd, "data"))}"'.replace("\\", "/")
        out.append(ln)
    path = w.p("source", os.path.basename(recipe))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(out) + "\n")
    return path, stem, d


def run_track_import(recipe_copy, cwd, w):
    root = runtime.repo_root()
    cmd = ["cargo", "run", "--quiet", "--release", "--manifest-path", os.path.join(root, "Cargo.toml"), "-p", "apex-track-import", "--",
           recipe_copy]
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=7200)
    with open(w.p("logs", "track_import.log"), "w", encoding="utf-8") as f:
        f.write(p.stdout + "\n--- stderr ---\n" + p.stderr)
    checks = [ln.strip() for ln in p.stdout.splitlines() if re.match(r"^\s+\[(PASS|WARN|FAIL|ok|warn|fail)", ln, re.I)]
    return p.returncode, p.stdout, checks


def provenance_for(recipe_d, source, has_scenery, measured_trees):
    terrain_id = recipe_d.get("terrain", "environment_agency")
    src = next((s for s in catalog.SOURCES if s.get("track_import_terrain") == terrain_id), None) or {}
    res = src.get("resolution_m")
    pv = {
        "layout": {"class": "gis", "how": "OpenStreetMap highway=raceway ways chained from the start node, smoothed by track-import",
                   "uncertainty_m": "OSM mapping, typically 1-5 m"},
        "elevation": {"class": "survey", "how": f"{src.get('provider', terrain_id)} airborne LiDAR terrain model, {res} m grid, fitted to a road plane",
                      "resolution_m": res, "note": "airborne survey of the ground, not a road-surface scan: no millimetre detail"},
        "banking": {"class": "survey", "how": "cross-slope of the same DTM across the road", "resolution_m": res},
        "width": ({"class": "survey", "how": "asphalt edges in LiDAR intensity (~0.5 m)"} if recipe_d.get("intensity")
                  else {"class": "gis", "how": "mapped grass edges (OpenStreetMap)" + (", else the recipe's width" if recipe_d.get("width") else "")}),
        "kerbs": {"class": "procedural", "how": "apex-sim's curvature rule: placement and profile are not surveyed"},
        "runoff": {"class": "reference_estimate" if recipe_d.get("runoff") else "procedural",
                   "how": "zones placed by hand from published descriptions" if recipe_d.get("runoff") else "none placed (grass verges)"},
        "pit_lane": {"class": "gis", "how": "OpenStreetMap pit-lane ways; boxes and wall placed by rule (procedural)"},
        "terrain": {"class": "survey", "how": f"{src.get('provider', terrain_id)} DTM heightmap, rim faded to z = 0", "resolution_m": recipe_d.get("cell", 2.0)},
        "barriers": {"class": "gis" if has_scenery else "procedural", "how": "OpenStreetMap barrier ways" if has_scenery else "placed by rule beyond the verges"},
        "scenery": {"class": "survey" if measured_trees else "procedural",
                    "how": "trees and building heights from the LiDAR surface model minus terrain; footprints from OpenStreetMap" if measured_trees
                    else "no surface model for this source: trees placed by rule"},
        "surface_microgeometry": {"class": "none", "how": "not measured: roughness amplitude is engine metadata"},
    }
    return pv, src


def run(target, recipe=None, out=None, quality=None, raw_root=None, allow_download=False, force=False, skip_render=False, sim_check=False):
    q = dict(specmod.QUALITY[quality or "standard"], preset=quality or "standard")
    root = runtime.repo_root()
    if not root:
        return {"ok": False, "_code": 3, "error": "reconstruct needs the apex-sim repository (tools/track-import)"}
    disc = None
    sim_track = None
    if recipe:
        pass
    elif target.lower().endswith(".toml"):
        with open(target, encoding="utf-8") as f:
            dd = tomllib.loads(f.read())
        if "points" in dd:
            sim_track = os.path.abspath(target)
        else:
            recipe = target
    elif os.path.isdir(target) and os.path.isfile(os.path.join(target, "discovery.json")):
        with open(os.path.join(target, "discovery.json"), encoding="utf-8") as f:
            disc = json.load(f)
        recipe = disc.get("plan", {}).get("recipe")
    else:
        disc = discover.discover(target)
        recipe = disc.get("plan", {}).get("recipe")
        if not recipe:
            return {"ok": False, "_code": 6, "error": disc.get("plan", {}).get("gap") or disc.get("error") or "no recipe", "discovery": disc.get("dir")}
    cwd = discover.raw_root_cwd(root, raw_root)
    facts = {"target": target}
    if sim_track:
        tid = os.path.splitext(os.path.basename(sim_track))[0]
        w = pipeline.Work(out or runtime.default_out(tid))
        for ext in (".toml", ".height", ".scenery.toml"):
            src = sim_track[:-5] + ext
            if os.path.exists(src):
                shutil.copyfile(src, w.p("sim", tid + ext))
        recipe_d = {}
        facts["source"] = "existing apex-sim track file"
    else:
        with open(recipe, encoding="utf-8") as f:
            recipe_d0 = tomllib.loads(f.read())
        tid = os.path.basename(recipe_d0["output"])
        w = pipeline.Work(out or runtime.default_out(tid))
        plan = discover.track_import_plan(recipe, raw_root)
        need = [f for f in plan.get("files", []) if not f.get("on_disk")]
        facts["downloads"] = plan.get("files")
        if need and not allow_download:
            return {"ok": False, "_code": 7, "consent_needed": True, "recipe": recipe, "would_download": need,
                    "message": "these downloads are needed; ask the user, then rerun with --allow-download"}
        if need:
            fr = discover.run_fetch(recipe, raw_root)
            facts["fetch"] = fr
            if not fr["ok"]:
                return {"ok": False, "_code": 6, "error": "fetch failed", "fetch": fr}
        rc, cp_d = None, None
        recipe_copy, stem, recipe_d = prepare_recipe(recipe, w, cwd)
        with open(recipe_copy, encoding="utf-8") as fh:
            key = pipeline.key_of(fh.read(), [f.get("on_disk") for f in plan.get("files", [])])

        def do_import():
            code, stdout, checks = run_track_import(recipe_copy, cwd, w)
            if code != 0:
                raise RuntimeError(f"track-import failed (exit {code}); see {w.p('logs', 'track_import.log')}")
            diag = os.path.join(cwd, "out", "track-import", stem)
            if os.path.isdir(diag):
                dst = w.p("source", "track-import-diagnostics")
                shutil.rmtree(dst, ignore_errors=True)
                shutil.copytree(diag, dst)
            return {"checks": checks[-20:], "lap_lines": [ln for ln in stdout.splitlines() if ln.startswith(("lap:", "loaded:", "pit lane"))][:6]}

        try:
            facts["track_import"], _ = pipeline.stage(w, "track-import", key, [f"sim/{stem}.toml"], do_import, force)
        except RuntimeError as e:
            return {"ok": False, "_code": 4, "error": str(e)}
        if stem != tid:
            tid = stem
    toml_path = w.p("sim", f"{tid}.toml")
    m, hf, d, frame = model_from_sim_track(toml_path, q)
    m.info["recipe"] = recipe
    loc = (disc or {}).get("location") or {}
    if loc:
        m.info["location"] = [loc.get("lat"), loc.get("lon")]
        m.info["country"] = loc.get("country") or "--"
    lib = recipe_d.get("library") or {}
    if lib:
        m.info["name"] = lib.get("name", m.info["name"])
        m.info["layout"] = lib.get("layout", m.info["layout"])
        m.info["country"] = lib.get("country", m.info.get("country", "--"))
    spec = {"surface": {"kerb_width_m": m.settings["kerb_width_m"], "kerb_radius_m": m.settings["kerb_radius_m"],
                        "verge_width_m": m.settings["verge_width_m"], "roughness_m": m.settings["roughness_m"], "line_grip": m.settings["line_grip"]},
            "runoff": {"policy": "grass", "zones": [dict(z, provenance="reference_estimate") for z in d.get("runoff", [])]},
            "grid": {"slots": 24, "offset_m": d.get("grid_offset", 15.0), "spacing_m": 8.0},
            "timing": {"sectors_m": d.get("sectors") or "auto"}, "barriers": {"default": "guard_rail", "corner_outside": "tyre_wall"},
            "environment": {"biome": "temperate", "tree_density": 0.3, "grandstands": 0, "paddock_buildings": 0, "braking_boards": True},
            "vehicle": {"lat_accel_g": 1.7, "brake_g": 1.5, "accel_g": 0.55, "top_speed_kph": 285}, "quality": q, "seed": 1}
    assemble.place_facilities(m, spec, provenance="procedural", main_span=None)
    for z in m.elements["runoff"]:
        z["provenance"] = "reference_estimate"
    pit = d.get("pit_lane")
    if pit:
        m.elements["pit_lane"] = pit_from_points(m, pit["points"], pit.get("width", 10.0), "gis")
    if hf is None:
        hf = terr.generate(m, {"terrain": {"style": "flat", "relief_m": 0.0, "margin_m": 300.0}, "seed": 1}, q["terrain_cell_m"])
        terr.fade_rim(hf)
    sc = load_scenery(m, w.p("sim", f"{tid}.scenery.toml"), hf)
    if sc and sc["barriers"]:
        m.elements["barriers"] = sc["barriers"]
    else:
        m.elements["barriers"] = tm.place_barriers(m, spec["barriers"], m.elements["pit_lane"], "procedural")
    assemble.drape(m, hf)
    rng = np.random.default_rng(1)
    if sc and (sc["scenery"]["trees"] or sc["scenery"]["buildings"]):
        m.scenery = sc["scenery"]
    else:
        m.scenery = environment.place(m, spec, hf, rng)
    pv, src = provenance_for(recipe_d, None, bool(sc and sc["barriers"]), bool(sc and sc["measured_trees"]))
    m.provenance = pv
    m.sources = [dict(src, **{"class": "survey", "role": "terrain and track heights"})] if src else []
    m.sources.append(dict(catalog.OSM, **{"class": "gis", "role": "layout, widths, pit lane, barriers, buildings"}))
    m.sources.append({"id": "recipe", "kind": "track-import recipe", "path": recipe, "notes": recipe_d.get("notes", [])})
    if disc and disc.get("wikidata"):
        m.sources.append(dict(catalog.WIKIDATA, **{"class": "reference_estimate", "role": "published length", "item": disc["wikidata"].get("url"),
                                                   "length_m": disc["wikidata"].get("length_m")}))
    m.info["elevation_resolution_m"] = src.get("resolution_m") if src else None
    m.info["credits"] = "; ".join(n for n in recipe_d.get("notes", []) if n.strip())[:900]
    m.info["licence"] = "derived from OpenStreetMap (ODbL 1.0) and " + (src.get("license", "?") if src else "?")
    acc = {}
    if frame and recipe:
        raw = os.path.join(cwd, "data", recipe_d.get("raw", ""))
        outline = os.path.join(raw, recipe_d.get("outline", "osm_raceway.json"))
        if os.path.isfile(outline):
            acc["vs_osm"] = compare_layout(m, frame, outline)
        dtm = os.path.join(raw, recipe_d.get("dtm", "dtm_1m.tif"))
        if os.path.isfile(dtm):
            acc["vs_dtm"] = compare_elevation(m, frame, dtm)
    ref = ((disc or {}).get("wikidata") or {}).get("length_m") or []
    if not ref and disc is None and recipe:
        try:
            wd = discover.wikidata(recipe_d.get("name", tid), offline=False)
            ref = (wd or {}).get("length_m") or []
        except discover.NetError:
            ref = []
    if ref:
        best = min(ref, key=lambda r: abs(r - m.length))
        acc["vs_published_length"] = {"reference": "Wikidata (CC0)", "published_m": best, "built_m": round(m.length, 1),
                                      "difference_pct": round(100 * (m.length - best) / best, 2)}
    m.info["layout_accuracy"] = acc
    m.info["missing"] = ["surveyed kerb profiles", "road surface microtexture (no mobile laser scan)", "friction coefficients", "drainage",
                         "pit box positions (placed by rule)"]
    m.info["limitations"] = [ln for ln in recipe_d.get("notes", []) if re.search(r"approximate|not|placed by hand|missing", ln, re.I)]
    pipeline.save_model(w, m, hf)
    with open(w.p("source.json"), "w", encoding="utf-8") as f:
        json.dump(dict(spec, kind="real", recipe=recipe), f, indent=1, default=str)
    res = pipeline.build_package(w, spec, q, force=True, skip_render=skip_render)
    res["layout_accuracy"] = acc
    res["source"] = {"recipe": recipe, "track_import": facts.get("track_import"), "raw_root": cwd}
    if sim_check:
        from . import simcheck
        res["sim_check"] = simcheck.run(w, laps=2)
    res["ok"] = res["validation"]["ok"]
    return res
