"""track-gen: command line for agents and people.

Every command prints one JSON object on stdout (progress on stderr) and
exits with:

    0  success
    1  quality gate failed (validation errors, comparison over tolerance)
    2  bad spec, recipe or usage
    3  missing runtime (no Python with numpy, no Blender for FBX)
    4  an external tool failed (track-import, cargo, apex-sim, Blender)
    5  a prerequisite stage is missing (build the package first)
    6  network or source unavailable
    7  consent needed: the command would download data; rerun with --allow-download after the user agrees
"""

import argparse
import json
import os
import sys
import time

from . import runtime

EXIT_OK, EXIT_GATE, EXIT_SPEC, EXIT_RUNTIME, EXIT_TOOL, EXIT_MISSING, EXIT_NET, EXIT_CONSENT = range(8)


class CliError(Exception):
    def __init__(self, msg, code, **extra):
        super().__init__(msg)
        self.code = code
        self.extra = extra


def emit(obj, code=EXIT_OK):
    obj.setdefault("exit_code", code)
    print(json.dumps(obj, indent=1, default=str))
    return code


def _work(path):
    from . import pipeline
    w = pipeline.Work(path)
    if not w.has_model():
        raise CliError(f"{path} has no track.json: build it first (generate, reconstruct or import)", EXIT_MISSING)
    return w


def _quality(preset, spec=None):
    from . import spec as specmod
    q = dict(specmod.QUALITY[preset or (spec or {}).get("quality", {}).get("preset", "standard")])
    q.update({k: v for k, v in (spec or {}).get("quality", {}).items() if k != "preset"})
    q["preset"] = preset or (spec or {}).get("quality", {}).get("preset", "standard")
    return q


# ---------------------------------------------------------------- commands

def cmd_doctor(a):
    import platform
    info = {"python": sys.version.split()[0], "executable": sys.executable, "platform": platform.platform(),
            "skill": runtime.SKILL_DIR, "version": runtime.VERSION, "repo": runtime.repo_root()}
    try:
        import numpy
        info["numpy"] = numpy.__version__
    except ImportError:
        info["numpy"] = None
    info["blender"] = runtime.blender()
    info["cargo"] = runtime.cargo()
    info["cache"] = runtime.cache_dir()
    ok = info["numpy"] is not None
    info["capabilities"] = {"generate": ok, "validate": ok, "render": ok, "import_glb_obj": ok, "import_fbx": bool(info["blender"]),
                            "reconstruct_via_track_import": bool(info["cargo"] and info["repo"]), "sim_check": bool(info["cargo"] and info["repo"])}
    if a.net:
        from . import discover
        info["network"] = discover.probe_network()
    return emit({"ok": ok, **info}, EXIT_OK if ok else EXIT_RUNTIME)


def cmd_templates(a):
    from . import spec as specmod
    return emit({"ok": True, "templates": specmod.templates(), "quality_presets": specmod.QUALITY})


def cmd_init(a):
    from . import spec as specmod
    raw = {"$schema": os.path.relpath(specmod.SCHEMA_PATH, os.path.dirname(os.path.abspath(a.out))).replace("\\", "/"),
           "spec_version": "1.0", "template": a.template, "seed": a.seed,
           "track": {"name": a.name, "fictional": True}}
    if a.length:
        raw["layout"] = {"target_length_m": a.length}
    if os.path.exists(a.out) and not a.overwrite:
        raise CliError(f"{a.out} exists (use --overwrite)", EXIT_SPEC)
    r = specmod.resolve(raw)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(raw, f, indent=2)
    return emit({"ok": True, "spec": os.path.abspath(a.out), "id": r["track"]["id"], "spec_hash": r["spec_hash"]})


def cmd_check(a):
    from . import spec as specmod, layout
    raw = specmod.load_file(a.spec)
    r = specmod.resolve(raw, a.quality)
    out = {"ok": True, "id": r["track"]["id"], "spec_hash": r["spec_hash"], "resolved": r if a.full else None}
    if a.layout:
        cl = layout.centreline(r, 2.0)
        out["layout"] = {"length_m": round(cl["length"], 1), "corners": len(cl["corners"]), "attempts": len(cl["attempts"]),
                         "angle_scale": cl["attempts"][-1].get("angle_scale"), "min_clearance_m": round(cl["attempts"][-1]["min_clearance_m"], 1)}
    return emit(out)


def cmd_generate(a):
    from . import assemble, pipeline, spec as specmod
    raw = specmod.load_file(a.spec)
    r = specmod.resolve(raw, a.quality)
    w = pipeline.Work(a.out or runtime.default_out(r["track"]["id"]))
    pipeline.copy_spec(w, raw, r)
    key = pipeline.key_of(pipeline.code_hash(), r)

    def do_model():
        from . import layout
        try:
            m, hf, facts = assemble.from_spec(r)
        except layout.LayoutError as e:
            raise CliError(str(e), EXIT_SPEC, attempts=e.attempts[-10:])
        m.settings.update({"physics_ds_m": r["quality"]["physics_ds_m"], "physics_lateral_m": r["quality"]["physics_lateral_m"]})
        pipeline.save_model(w, m, hf)
        with open(w.p("report", "layout_attempts.json"), "w", encoding="utf-8") as f:
            json.dump(facts.get("attempts"), f, indent=1)
        return {k: v for k, v in facts.items() if k != "attempts"}

    model_facts, skipped = pipeline.stage(w, "model", key, ["track.json", "terrain/heightfield.f32"], do_model, a.force)
    out = pipeline.build_package(w, r, r["quality"], force=a.force or not skipped, skip_render=a.no_render)
    out["model"] = model_facts
    ok = out["validation"]["ok"]
    out["ok"] = ok
    out["next"] = ["read renders/contact_sheet.png and validation/report.md", f"track-gen sim-check {w.dir} (apex-sim robot laps)"]
    return emit(out, EXIT_OK if ok else EXIT_GATE)


def cmd_validate(a):
    from . import pipeline
    w = _work(a.workdir)
    spec = w.spec()
    res = pipeline.validate_dir(w, spec, _quality(a.quality, spec))
    return emit({"ok": res["ok"], "workdir": w.dir, "report": w.p("validation", "report.md"), **res}, EXIT_OK if res["ok"] else EXIT_GATE)


def cmd_render(a):
    from . import kinematic, pipeline, render
    w = _work(a.workdir)
    m, hf = w.load()
    spec = w.spec()
    q = _quality(a.quality, spec)
    which = None if a.views in (None, "all") else a.views.split(",")
    v, _ = kinematic.speed_profile(m.kappa, m.z, m.ds, spec.get("vehicle") or {})
    files = render.render_all(m, hf, w.p("renders"), q, v * 3.6, which)
    return emit({"ok": True, "workdir": w.dir, "renders": files})


def cmd_export(a):
    from . import export_sim, pipeline
    w = _work(a.workdir)
    spec = w.spec()
    q = _quality(a.quality, spec)
    if a.format in ("glb", "all", "package"):
        res = pipeline.build_package(w, spec, q, force=True, skip_render=True)
        if a.format == "glb":
            res = {"visual": res["assets"].get("lods"), "collision": res["assets"].get("collision"), "validation": res["validation"]}
    elif a.format == "sim":
        m, hf = w.load()
        res = export_sim.write(m, hf, a.dest or w.p("sim"))
    else:
        raise CliError(f"format {a.format!r}: glb | sim | package", EXIT_SPEC)
    return emit({"ok": True, "workdir": w.dir, "format": a.format, "result": res})


def cmd_inspect(a):
    from . import gltf, surface
    if a.file.lower().endswith((".glb", ".gltf")):
        info = gltf.inspect(a.file)
        return emit({"ok": bool(info.get("ok")), "file": a.file, **info}, EXIT_OK if info.get("ok") else EXIT_GATE)
    if a.file.lower().endswith(".apxsurf"):
        h, secs = surface.read(a.file)
        return emit({"ok": True, "file": a.file, "header": {k: v for k, v in h.items() if k != "settings"},
                     "sections": [{"name": s["name"], "shape": list(s["positions"].shape)} for s in secs]})
    raise CliError("inspect takes a .glb, .gltf or .apxsurf file", EXIT_SPEC)


def cmd_report(a):
    w = _work(a.workdir)
    out = {}
    for name in ("report/quality.json", "validation/report.json"):
        p = w.p(*name.split("/"))
        if os.path.exists(p):
            with open(p, encoding="utf-8") as f:
                d = json.load(f)
            out[name] = d if a.full else {k: d[k] for k in d if k in ("fidelity_statement", "by_class", "sources", "validation", "counts", "ok",
                                                                       "layout_accuracy", "limitations", "missing_measurements", "lap")}
    return emit({"ok": True, "workdir": w.dir, **out})


def cmd_schema(a):
    from . import spec as specmod
    which = a.which
    path = specmod.SCHEMA_PATH if which == "spec" else os.path.join(runtime.SCHEMA_DIR, "track-package.schema.json")
    with open(path, encoding="utf-8") as f:
        return emit({"ok": True, "path": path, "schema": json.load(f)})


def cmd_discover(a):
    from . import discover
    res = discover.discover(a.name, lat=a.lat, lon=a.lon, out=a.out, offline=a.offline, probe=a.probe, refresh=a.refresh)
    return emit(res, EXIT_OK if res.get("ok") else EXIT_NET)


def cmd_fetch(a):
    from . import discover
    res = discover.fetch(a.workdir, allow=a.allow_download, dry_run=a.dry_run)
    code = EXIT_OK if res.get("ok") else (EXIT_CONSENT if res.get("consent_needed") else EXIT_NET)
    return emit(res, code)


def cmd_reconstruct(a):
    from . import reconstruct
    res = reconstruct.run(a.target, recipe=a.recipe, out=a.out, quality=a.quality, raw_root=a.raw_root, allow_download=a.allow_download,
                          force=a.force, skip_render=a.no_render, sim_check=a.sim_check)
    return emit(res, res.pop("_code", EXIT_OK if res.get("ok") else EXIT_GATE))


def cmd_import(a):
    from . import importer
    start = [float(v) for v in a.start.split(",")] if a.start else None
    res = importer.run(a.file, out=a.out, name=a.name, mapping=a.mapping, quality=a.quality, units=a.units, up=a.up,
                       license=a.license, force=a.force, skip_render=a.no_render, direction=a.direction, start=start)
    return emit(res, res.pop("_code", EXIT_OK if res.get("ok") else EXIT_GATE))


def cmd_compare(a):
    from . import refine
    w = _work(a.workdir)
    res = refine.compare(w, reference=a.reference, scale=a.scale, tolerance=a.tolerance)
    return emit(res, EXIT_OK if res.get("ok") else EXIT_GATE)


def cmd_refine(a):
    from . import refine
    w = _work(a.workdir)
    res = refine.refine(w, reference=a.reference, max_iter=a.max_iter, tolerance=a.tolerance, scale=a.scale)
    return emit(res, EXIT_OK if res.get("ok") else EXIT_GATE)


def cmd_sim_check(a):
    from . import simcheck
    w = _work(a.workdir)
    res = simcheck.run(w, laps=a.laps, preview=a.preview, profile=a.profile)
    return emit(res, res.pop("_code", EXIT_OK if res.get("ok") else EXIT_GATE))


def cmd_sim_install(a):
    from . import simcheck
    w = _work(a.workdir)
    res = simcheck.install(w, track_id=a.id, write_library=a.library)
    return emit(res, EXIT_OK if res.get("ok") else EXIT_TOOL)


def cmd_test(a):
    import subprocess
    tests = os.path.join(runtime.SKILL_DIR, "tests")
    args = [sys.executable, "-m", "unittest", "discover", "-s", tests, "-t", tests]
    if a.pattern:
        args += ["-p", a.pattern]
    if a.verbose:
        args.append("-v")
    p = subprocess.run(args, env=dict(os.environ, PYTHONUTF8="1"))
    return emit({"ok": p.returncode == 0, "command": " ".join(args)}, EXIT_OK if p.returncode == 0 else EXIT_GATE)


# ---------------------------------------------------------------- parser

def parser():
    p = argparse.ArgumentParser(prog="track-gen", description="Racing circuits from a spec, a name or an asset: validated, simulator-ready.")
    sub = p.add_subparsers(dest="cmd", required=True)
    q = {"choices": ["draft", "standard", "high"], "help": "quality preset (sampling, textures, tree count)"}

    s = sub.add_parser("doctor", help="what is installed and which commands can run")
    s.add_argument("--net", action="store_true", help="also probe the network sources")
    s.set_defaults(fn=cmd_doctor)
    s = sub.add_parser("templates", help="list spec templates and quality presets")
    s.set_defaults(fn=cmd_templates)
    s = sub.add_parser("init", help="write a new fictional spec from a template")
    s.add_argument("--template", default="national")
    s.add_argument("--name", required=True)
    s.add_argument("--length", type=float)
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--out", required=True)
    s.add_argument("--overwrite", action="store_true")
    s.set_defaults(fn=cmd_init)
    s = sub.add_parser("check", help="validate a spec (schema and semantics) without building")
    s.add_argument("spec")
    s.add_argument("--quality", **q)
    s.add_argument("--layout", action="store_true", help="also solve the layout (fast)")
    s.add_argument("--full", action="store_true", help="print the resolved spec")
    s.set_defaults(fn=cmd_check)
    for name in ("generate", "build"):
        s = sub.add_parser(name, help="build an original circuit from a spec, end to end")
        s.add_argument("spec")
        s.add_argument("--out")
        s.add_argument("--quality", **q)
        s.add_argument("--force", action="store_true")
        s.add_argument("--no-render", action="store_true")
        s.set_defaults(fn=cmd_generate)
    s = sub.add_parser("validate", help="run every check on a package")
    s.add_argument("workdir")
    s.add_argument("--quality", **q)
    s.set_defaults(fn=cmd_validate)
    s = sub.add_parser("render", help="render the standard views")
    s.add_argument("workdir")
    s.add_argument("--views", default="all", help="all, or a comma list: plan,elevation,profile,aerial,driver,trackside")
    s.add_argument("--quality", **q)
    s.set_defaults(fn=cmd_render)
    s = sub.add_parser("export", help="re-export a package: glb (visual+collision), sim (apex-sim track files), package (all)")
    s.add_argument("workdir")
    s.add_argument("--format", default="glb")
    s.add_argument("--dest")
    s.add_argument("--quality", **q)
    s.set_defaults(fn=cmd_export)
    s = sub.add_parser("inspect", help="read back a .glb/.gltf or .apxsurf and report its structure")
    s.add_argument("file")
    s.set_defaults(fn=cmd_inspect)
    s = sub.add_parser("report", help="print the quality/provenance report and validation summary")
    s.add_argument("workdir")
    s.add_argument("--full", action="store_true")
    s.set_defaults(fn=cmd_report)
    s = sub.add_parser("schema", help="print a JSON schema")
    s.add_argument("which", choices=["spec", "package"])
    s.set_defaults(fn=cmd_schema)
    s = sub.add_parser("discover", help="find a real circuit and the public data that covers it (no dataset downloads)")
    s.add_argument("name")
    s.add_argument("--lat", type=float)
    s.add_argument("--lon", type=float)
    s.add_argument("--out")
    s.add_argument("--offline", action="store_true", help="use only the catalogue and cached answers")
    s.add_argument("--probe", action="store_true", help="also check each candidate source answers (HEAD/metadata requests)")
    s.add_argument("--refresh", action="store_true", help="ignore cached answers")
    s.set_defaults(fn=cmd_discover)
    s = sub.add_parser("fetch", help="download a discovery's planned datasets (needs --allow-download after the user agrees)")
    s.add_argument("workdir")
    s.add_argument("--allow-download", action="store_true")
    s.add_argument("--dry-run", action="store_true")
    s.set_defaults(fn=cmd_fetch)
    s = sub.add_parser("reconstruct", help="rebuild a real circuit from public data (via track-import) into a package")
    s.add_argument("target", help="circuit name, a track-import recipe (.toml), or a discovery directory")
    s.add_argument("--recipe")
    s.add_argument("--out")
    s.add_argument("--quality", **q)
    s.add_argument("--raw-root", help="folder holding the recipe's raw/ data (default: data/ of the main checkout)")
    s.add_argument("--allow-download", action="store_true")
    s.add_argument("--force", action="store_true")
    s.add_argument("--no-render", action="store_true")
    s.add_argument("--sim-check", action="store_true", help="also run apex-sim's robot laps on the result")
    s.set_defaults(fn=cmd_reconstruct)
    s = sub.add_parser("import", help="import a track asset (GLB, glTF, OBJ; FBX via Blender) into a package")
    s.add_argument("file")
    s.add_argument("--out")
    s.add_argument("--name")
    s.add_argument("--mapping", help="JSON: {mesh/material name pattern: role}, roles road|kerb|grass|gravel|barrier|terrain|building|ignore")
    s.add_argument("--units", type=float, default=1.0, help="metres per file unit")
    s.add_argument("--up", choices=["y", "z"], default=None, help="up axis of the file (default y: glTF, and OBJ as most tools write it)")
    s.add_argument("--license", default="unknown", help="licence of the asset (recorded; 'unknown' is flagged)")
    s.add_argument("--direction", choices=["clockwise", "anticlockwise"], default="clockwise", help="driving direction (an asset rarely says)")
    s.add_argument("--start", help="X,Y of the start/finish line in the file's frame (metres), if no node is named start/finish")
    s.add_argument("--quality", **q)
    s.add_argument("--force", action="store_true")
    s.add_argument("--no-render", action="store_true")
    s.set_defaults(fn=cmd_import)
    s = sub.add_parser("compare", help="compare a package's layout with a reference (polyline JSON/GeoJSON, OSM ways, or a plan image)")
    s.add_argument("workdir")
    s.add_argument("--reference", required=True)
    s.add_argument("--scale", type=float, help="metres per pixel of a reference image (else fitted)")
    s.add_argument("--tolerance", type=float, default=2.0, help="mean deviation allowed [m]")
    s.set_defaults(fn=cmd_compare)
    s = sub.add_parser("refine", help="render-compare-repair loop against a reference, within an iteration budget")
    s.add_argument("workdir")
    s.add_argument("--reference", required=True)
    s.add_argument("--max-iter", type=int, default=6)
    s.add_argument("--tolerance", type=float, default=1.0)
    s.add_argument("--scale", type=float)
    s.set_defaults(fn=cmd_refine)
    s = sub.add_parser("sim-check", help="load the exported track in apex-sim: track-info, robot laps, optional preview shots")
    s.add_argument("workdir")
    s.add_argument("--laps", type=int, default=2)
    s.add_argument("--preview", type=float, default=0.0, help="seconds of `drive preview` with screenshots (GPU)")
    s.add_argument("--profile", default="fast-release")
    s.set_defaults(fn=cmd_sim_check)
    s = sub.add_parser("sim-install", help="copy the sim files into data/tracks (and optionally add a library entry)")
    s.add_argument("workdir")
    s.add_argument("--id")
    s.add_argument("--library", action="store_true")
    s.set_defaults(fn=cmd_sim_install)
    s = sub.add_parser("test", help="run the skill's tests under this interpreter")
    s.add_argument("-p", "--pattern")
    s.add_argument("-v", "--verbose", action="store_true")
    s.set_defaults(fn=cmd_test)
    return p


def main(argv=None):
    p = parser()
    try:
        a = p.parse_args(argv)
    except SystemExit as e:
        return EXIT_SPEC if e.code else EXIT_OK
    t0 = time.time()
    try:
        code = a.fn(a)
    except CliError as e:
        return emit({"ok": False, "error": str(e), **e.extra}, e.code)
    except Exception as e:  # noqa: BLE001 - the CLI reports every failure as JSON
        from . import spec as specmod
        if isinstance(e, specmod.SpecError):
            return emit({"ok": False, "error": "invalid spec", "problems": [{"path": p_, "message": m} for p_, m in e.problems]}, EXIT_SPEC)
        import traceback
        traceback.print_exc()
        return emit({"ok": False, "error": f"{type(e).__name__}: {e}"}, EXIT_TOOL)
    print(f"[track-gen] done in {time.time() - t0:.1f} s", file=sys.stderr)
    return code
