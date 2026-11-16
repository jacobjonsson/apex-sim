"""Work directories, stages and incremental builds.

A work directory (default out/track-gen/<id>) holds one circuit:

    spec.json / source.json     what it was built from
    track.json                  the canonical package (schema 1.0)
    terrain/heightfield.f32     the ground (layout in track.json `terrain`)
    physics/road_surface.apxsurf   high-resolution drivable surface (tgen.surface)
    physics/<id>_collision.glb  classified collision solids and surfaces
    physics/surfaces.json       material ids -> friction/drainage metadata
    visual/<id>_lod{0,1,2}.glb  tiled visual levels of detail; streaming.json
    meta/racing.json            timing, sectors, grid, pit lane, track limits
    meta/ai.json                centreline, widths, a minimum-curvature line, speeds
    sim/<id>.toml (+ .height, .scenery.toml)   apex-sim's track files
    renders/                    standard views, contact sheet
    validation/report.{json,md} checks; report/quality.json fidelity and provenance
    state.json                  stage keys (incremental), logs/track-gen.jsonl

A stage reruns when its key (hash of its inputs and the generator code)
changes, or with --force.
"""

import hashlib
import json
import os
import shutil
import sys
import time

import numpy as np

from . import export_sim, geom, kinematic, materials as mats, model as tm, render, runtime, surface, terrain as terr, validate, visual

CODE_DIR = os.path.dirname(os.path.abspath(__file__))


def code_hash():
    h = hashlib.sha256()
    for name in sorted(os.listdir(CODE_DIR)):
        if name.endswith(".py"):
            with open(os.path.join(CODE_DIR, name), "rb") as f:
                h.update(name.encode() + f.read())
    return h.hexdigest()[:16]


def log(msg, **kw):
    print(f"[track-gen] {msg}", file=sys.stderr, flush=True)


class Work:
    def __init__(self, path):
        self.dir = os.path.abspath(path)
        os.makedirs(self.dir, exist_ok=True)
        for d in ("terrain", "physics", "visual", "meta", "sim", "renders", "validation", "report", "logs"):
            os.makedirs(os.path.join(self.dir, d), exist_ok=True)

    def p(self, *parts):
        return os.path.join(self.dir, *parts)

    def state(self):
        try:
            with open(self.p("state.json"), encoding="utf-8") as f:
                return json.load(f)
        except (OSError, json.JSONDecodeError):
            return {"stages": {}}

    def save_state(self, st):
        with open(self.p("state.json"), "w", encoding="utf-8") as f:
            json.dump(st, f, indent=1)

    def event(self, **kw):
        kw["t"] = round(time.time(), 3)
        with open(self.p("logs", "track-gen.jsonl"), "a", encoding="utf-8") as f:
            f.write(json.dumps(kw, default=str) + "\n")

    def has_model(self):
        return os.path.isfile(self.p("track.json"))

    def load(self):
        m = tm.TrackModel.load(self.p("track.json"))
        hf = terr.Heightfield.read(self.p(m.terrain["file"]), m.terrain) if m.terrain else None
        return m, hf

    def spec(self):
        for name in ("spec.resolved.json", "source.json"):
            if os.path.isfile(self.p(name)):
                with open(self.p(name), encoding="utf-8") as f:
                    return json.load(f)
        return {}


def key_of(*parts):
    h = hashlib.sha256()
    for p in parts:
        h.update(json.dumps(p, sort_keys=True, default=str).encode())
    return h.hexdigest()[:16]


def stage(w, name, key, outputs, fn, force=False):
    """Run fn() unless the stage's key and outputs are current. Returns
    (result, skipped)."""
    st = w.state()
    rec = st["stages"].get(name)
    if not force and rec and rec.get("key") == key and all(os.path.exists(w.p(o)) for o in outputs):
        log(f"{name}: up to date")
        return rec.get("result", {}), True
    t0 = time.time()
    log(f"{name} ...")
    res = fn()
    dt = round(time.time() - t0, 2)
    st = w.state()
    st["stages"][name] = {"key": key, "result": res, "seconds": dt, "finished": time.strftime("%Y-%m-%dT%H:%M:%S")}
    w.save_state(st)
    w.event(stage=name, seconds=dt)
    log(f"{name}: {dt} s")
    return res, False


def save_model(w, m, hf):
    hf.write(w.p("terrain", "heightfield.f32"))
    m.terrain = hf.meta("terrain/heightfield.f32", m.provenance.get("terrain", {}).get("class", "procedural"),
                        m.provenance.get("terrain", {}).get("how", ""))
    m.save(w.p("track.json"))


def racing_line(m, margin=1.2, iters=400):
    """A minimum-curvature line inside the asphalt (elastic band, each
    point pulled to its neighbours' midpoint and held within the edges):
    lateral offset per station [m, + left]."""
    k = max(1, int(round(2.0 / m.ds)))
    idx = np.arange(0, m.n, k)
    c = m.xyz()[idx, :2]
    left = m.left[idx, :2]
    lo = -(m.hw_right[idx] - margin)
    hi = m.hw_left[idx] - margin
    t = np.zeros(len(idx))
    for _ in range(iters):
        p = c + left * t[:, None]
        mid = 0.5 * (np.roll(p, 1, axis=0) + np.roll(p, -1, axis=0))
        t = np.clip(np.sum((mid - c) * left, axis=1), lo, hi)
    return np.interp(m.s, m.s[idx], t, period=m.length)


def write_meta(w, m, spec):
    e = m.elements
    racing = {"format": "apex-track-package racing metadata", "version": 1, "length_m": m.length,
              "direction": m.info.get("direction"), "timing": e.get("timing"), "grid": e.get("grid"),
              "pit_lane": {k: v for k, v in (e.get("pit_lane") or {}).items() if k not in ("points",)} or None,
              "track_limits": e.get("track_limits"), "marshal_posts": e.get("marshal_posts"), "corners": e.get("corners")}
    with open(w.p("meta", "racing.json"), "w", encoding="utf-8") as f:
        json.dump(racing, f, indent=1)
    vehicle = spec.get("vehicle") or {"lat_accel_g": 1.7, "brake_g": 1.5, "accel_g": 0.55, "top_speed_kph": 285}
    v, facts = kinematic.speed_profile(m.kappa, m.z, m.ds, vehicle)
    t = racing_line(m)
    p = m.offset_point(m.s, t)
    _, _, _, k_line, _ = geom.frames(p)
    v_line, f_line = kinematic.speed_profile(geom.cyclic_gauss(k_line, 2.0), p[:, 2], m.length / m.n, vehicle)
    step = max(1, int(round(1.0 / m.ds)))
    ai = {"format": "apex-track-package AI metadata", "version": 1, "spacing_m": m.ds * step,
          "note": "racing line: minimum curvature within the asphalt less 1.2 m; speeds: point-mass test car (spec vehicle), not apex-sim's robot",
          "vehicle": vehicle, "centreline_lap_s": facts["lap_time_s"], "racing_line_lap_s": f_line["lap_time_s"],
          "s": m.s[::step].round(2).tolist(), "racing_line_offset_m": t[::step].round(3).tolist(),
          "speed_kph": (v_line[::step] * 3.6).round(1).tolist(), "hw_left": m.hw_left[::step].round(2).tolist(),
          "hw_right": m.hw_right[::step].round(2).tolist(),
          "braking_points": [{"corner": c["name"], "s": round((c["s_start"] - 1) % m.length, 1)} for c in e.get("corners", [])]}
    with open(w.p("meta", "ai.json"), "w", encoding="utf-8") as f:
        json.dump(ai, f)
    with open(w.p("physics", "surfaces.json"), "w", encoding="utf-8") as f:
        json.dump({"format": "apex-track-package surfaces", "version": 1,
                   "grip_convention": "relative to dry racing asphalt = 1.0 (scales peak tire force); see docs/CONVENTIONS.md",
                   "conditions": {"line_grip": m.settings.get("line_grip"), "wetness": 0.0, "roughness_m": m.settings.get("roughness_m")},
                   "materials": mats.table(),
                   "note": "estimates, not measured coefficients of any real surface"}, f, indent=1)
    return {"lap_centreline_s": facts["lap_time_s"], "lap_racing_line_s": f_line["lap_time_s"]}


def vehicle_skill_check(path):
    """The vehicle skill's independent stdlib GLB reader, when installed
    beside this one (reuse, not a copy)."""
    vg = os.path.join(os.path.dirname(runtime.SKILL_DIR), "vehicle-asset-generator", "scripts")
    if not os.path.isdir(vg):
        return None
    sys.path.insert(0, vg)
    try:
        from vgen import glb as vglb  # noqa: WPS433
        info = vglb.inspect(path)
        return {"problems": info.get("problems", []), "summary": f"{info.get('triangles')} triangles, {len(info.get('nodes', []))} nodes"}
    except Exception as e:  # noqa: BLE001
        return {"problems": [f"vehicle skill reader: {e}"], "summary": "error"}
    finally:
        sys.path.remove(vg)


def build_package(w, spec, quality, force=False, views=None, skip_render=False):
    """Every stage after the model: physics surface, visual and collision
    GLBs, metadata, sim files, renders, validation and the quality report.
    Returns a summary dict."""
    m, hf = w.load()
    base_key = key_of(code_hash(), m.info, os.path.getmtime(w.p("track.json")), quality)
    out = {"workdir": w.dir, "id": m.info["id"], "length_m": round(m.length, 1)}

    def do_surface():
        secs = surface.build(m, quality["physics_ds_m"], quality["physics_lateral_m"], hf)
        h = surface.write(w.p("physics", "road_surface.apxsurf"), m, secs, {k: quality[k] for k in ("physics_ds_m", "physics_lateral_m")})
        return {"sections": [{"name": d["name"], "stations": d["stations"], "columns": d["columns"]} for d in h["sections"]],
                "bytes": os.path.getsize(w.p("physics", "road_surface.apxsurf")), "folded_samples": secs[0]["facts"]["folded_samples"],
                "ridges": h["kerb"]["ridges"]}

    out["physics_surface"], _ = stage(w, "surface", base_key, ["physics/road_surface.apxsurf"], do_surface, force)

    def do_assets():
        secs = [dict(s, facts={}) for s in surface.read(w.p("physics", "road_surface.apxsurf"))[1]]
        facts, streaming, _ = visual.build_all(m, hf, secs, w.dir, quality)
        with open(w.p("visual", "streaming.json"), "w", encoding="utf-8") as f:
            json.dump(streaming, f)
        meta = write_meta(w, m, spec)
        facts["meta"] = meta
        return facts

    tid = m.info["id"]
    out["assets"], _ = stage(w, "assets", base_key, [f"visual/{tid}_lod0.glb", f"physics/{tid}_collision.glb", "meta/racing.json"],
                             do_assets, force)

    def do_sim():
        if m.info.get("sim_source") == "track-import" and os.path.isfile(w.p("sim", f"{tid}.toml")):
            # Keep track-import's own files (its notes, heightmap and checks);
            # measure how far the package's centreline is from their spline.
            import tomllib
            with open(w.p("sim", f"{tid}.toml"), "rb") as f:
                d = tomllib.load(f)
            pts = np.array([p[:3] for p in d["points"]], dtype=float)
            return {"kept": "track-import output", "track_file": w.p("sim", f"{tid}.toml"), "spline": export_sim.spline_deviation(m, pts)}
        notes = [m.info.get("credits_note", "")] if m.info.get("credits_note") else []
        return export_sim.write(m, hf, w.p("sim"), notes)

    out["sim_export"], _ = stage(w, "sim", base_key, [f"sim/{tid}.toml"], do_sim, force)
    if not skip_render:
        def do_render():
            v, _ = kinematic.speed_profile(m.kappa, m.z, m.ds, spec.get("vehicle") or {})
            return render.render_all(m, hf, w.p("renders"), quality, v * 3.6, views)
        out["renders"], _ = stage(w, "render", key_of(base_key, views), ["renders/contact_sheet.png"], do_render, force)
    out["validation"] = validate_dir(w, spec, quality, out)
    out["quality_report"] = write_quality(w, m, out)
    return out


def validate_dir(w, spec, quality, facts=None):
    m, hf = w.load()
    hdr, secs = surface.read(w.p("physics", "road_surface.apxsurf"))
    secs = [dict(s, facts={"bands": hdr["sections"][i].get("bands")}) for i, s in enumerate(secs)]
    st = w.state()["stages"]
    f = {"visual": st.get("assets", {}).get("result", {})}
    f["vehicle_skill_glb_check"] = vehicle_skill_check(w.p("visual", f"{m.info['id']}_lod0.glb"))
    ccomps = visual.collision_components(m, hf, secs)
    rep = validate.run(m, secs, ccomps, spec, w.dir, f, hf)
    sim = st.get("sim", {}).get("result")
    if sim:
        rep["sim_export"] = sim.get("spline")
        dev = sim.get("spline", {})
        rep["checks"].append(validate.check("sim.spline_matches", dev.get("plan_max_m", 9) <= 0.25 and abs(dev.get("length_diff_m", 9)) <= 1.0,
                                            "sim_export", f"plan max {dev.get('plan_max_m')} m, length {dev.get('length_diff_m')} m",
                                            "<= 0.25 m and <= 1 m", "export points closer together", warn=True))
    simcheck = st.get("sim-check", {}).get("result")
    if simcheck:
        rep["sim"] = simcheck
    rep["counts"] = {s: sum(1 for c in rep["checks"] if c["status"] == s) for s in ("pass", "warn", "fail", "skip")}
    rep["ok"] = rep["counts"]["fail"] == 0
    with open(w.p("validation", "report.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1, default=str)
    with open(w.p("validation", "report.md"), "w", encoding="utf-8") as fh:
        fh.write(validate.markdown(rep, m.info.get("name", "")))
    return {"ok": rep["ok"], "counts": rep["counts"], "lap": rep.get("lap"),
            "failed": [c["id"] for c in rep["checks"] if c["status"] == "fail"],
            "warnings": [c["id"] for c in rep["checks"] if c["status"] == "warn"]}


FIDELITY = {
    "fictional": "Fully procedural original circuit: every element is generated by rules from the spec. No real-world accuracy is claimed.",
    "real": "Real circuit reconstructed from public data: see each element's class and the sources' resolution. Not a laser scan of the track surface unless a source says so.",
    "imported": "Imported 3D asset: the visual mesh is kept, the physics surface rebuilt from its extracted centreline; accuracy is that of the asset, which is unknown unless its author states it.",
}


def write_quality(w, m, out):
    pv = m.provenance
    by_class = {}
    for k, v in pv.items():
        by_class.setdefault(v.get("class", "unknown"), []).append(k)
    val = out.get("validation", {})
    q = {
        "format": "apex-track-package quality report", "version": 1, "track": m.info.get("id"), "name": m.info.get("name"),
        "kind": m.info.get("kind"), "fidelity_statement": FIDELITY.get(m.info.get("kind"), ""),
        "laser_scanned_surface": False,
        "sources": m.sources,
        "elements": pv,
        "by_class": by_class,
        "layout_accuracy": m.info.get("layout_accuracy") or ({"method": "exact by construction (fictional)"} if m.info.get("fictional") else None),
        "elevation_resolution_m": m.info.get("elevation_resolution_m"),
        "road_surface_resolution": {"physics_ds_m": out.get("physics_surface", {}) and m.settings.get("physics_ds_m"),
                                    "note": "sampling of the generated surface; not a measured resolution"},
        "estimated": [k for k, v in pv.items() if v.get("class") == "reference_estimate"],
        "procedural": [k for k, v in pv.items() if v.get("class") == "procedural"],
        "missing_measurements": m.info.get("missing", ["surface microtexture", "kerb profiles", "friction coefficients", "drainage"]),
        "validation": {"ok": val.get("ok"), "counts": val.get("counts"), "failed": val.get("failed"), "warnings": val.get("warnings")},
        "limitations": m.info.get("limitations", []),
    }
    with open(w.p("report", "quality.json"), "w", encoding="utf-8") as f:
        json.dump(q, f, indent=1, default=str)
    with open(w.p("report", "provenance.json"), "w", encoding="utf-8") as f:
        json.dump({"sources": m.sources, "elements": pv, "classes": tm.PROVENANCE}, f, indent=1)
    return {"file": w.p("report", "quality.json"), "by_class": by_class}


def copy_spec(w, raw, resolved):
    with open(w.p("spec.json"), "w", encoding="utf-8") as f:
        json.dump(raw, f, indent=1)
    with open(w.p("spec.resolved.json"), "w", encoding="utf-8") as f:
        json.dump(resolved, f, indent=1)


def clean(w):
    shutil.rmtree(w.dir, ignore_errors=True)
