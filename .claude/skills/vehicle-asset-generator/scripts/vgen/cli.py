"""vehicle-gen: command line for agents and people.

Every command prints one JSON object on stdout (progress goes to
stderr) and exits with:

    0  success
    1  quality gate failed (validation errors, refine not converged)
    2  bad spec or usage
    3  Blender not found
    4  a Blender job failed (see the log path in the JSON)
    5  a prerequisite stage is missing
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import time

from . import VERSION, blender, glb, pipeline, refine as refine_mod, spec as specmod

EXIT_OK, EXIT_GATE, EXIT_SPEC, EXIT_NO_BLENDER, EXIT_BLENDER, EXIT_MISSING = 0, 1, 2, 3, 4, 5


def log(msg):
    print(f"[vehicle-gen] {msg}", file=sys.stderr, flush=True)


def emit(obj, code=EXIT_OK):
    obj.setdefault("exit_code", code)
    print(json.dumps(obj, indent=1, default=str))
    return code


def work_of(path):
    w = pipeline.Work(path)
    if not w.exists():
        raise FileNotFoundError(f"{path} is not a vehicle work directory (no spec.resolved.json): run `vehicle-gen generate SPEC` first")
    return w


# ---------------------------------------------------------------- commands

def cmd_init(a):
    cls = a.cls
    vid = a.id or "".join(ch if ch.isalnum() else "_" for ch in a.name.lower()).strip("_")
    if not vid or not vid[0].isalpha():
        vid = f"{cls}_{vid}"
    t = specmod.load_template(cls)
    if a.full:
        spec = t
        spec["vehicle"] = dict(t["vehicle"], id=vid, name=a.name, **{"class": cls})
    else:
        spec = {"$schema": os.path.relpath(specmod.SCHEMA_PATH, os.path.dirname(os.path.abspath(a.out or "."))).replace("\\", "/"),
                "spec_version": "1.0", "template": cls,
                "vehicle": {"id": vid, "name": a.name, "class": cls, "fictional": True},
                "seed": a.seed}
    spec["seed"] = a.seed
    out = a.out or f"{vid}.vehicle.json"
    if os.path.exists(out) and not a.overwrite:
        return emit({"ok": False, "error": f"{out} exists (use --overwrite)"}, EXIT_SPEC)
    with open(out, "w", encoding="utf-8") as f:
        json.dump(spec, f, indent=2)
    r = specmod.resolve(spec)
    return emit({"ok": True, "spec": os.path.abspath(out), "id": vid, "class": cls, "spec_hash": r["spec_hash"],
                 "supported": r["body"]["topology"] in specmod.SUPPORTED_TOPOLOGIES})


def cmd_check(a):
    raw = specmod.load_file(a.spec)
    r = specmod.resolve(raw, a.preset)
    return emit({"ok": True, "id": r["vehicle"]["id"], "class": r["vehicle"]["class"], "spec_hash": r["spec_hash"],
                 "topology": r["body"]["topology"], "supported": r["body"]["topology"] in specmod.SUPPORTED_TOPOLOGIES,
                 "derived": {k: v for k, v in r["derived"].items() if k != "wheels"},
                 "provenance": specmod.provenance_summary(r),
                 "inferred_or_design": [p["path"] for p in r["provenance"] if p["source"] != "measured"]})


def _need_supported(r):
    if r["body"]["topology"] not in specmod.SUPPORTED_TOPOLOGIES:
        raise specmod.SpecError([("/body/topology", f"{r['body']['topology']!r} has no body builder yet (supported: {sorted(specmod.SUPPORTED_TOPOLOGIES)})")])


def cmd_generate(a):
    w, r, changed = pipeline.prepare(a.spec, a.out, a.preset, _overrides(a))
    _need_supported(r)
    log(f"generate {r['vehicle']['id']} ({r['quality']['preset']}) in {w.dir}")
    res, skipped = pipeline.run_stage(w, "generate", force=a.force)
    return emit({"ok": True, "stage": "generate", "skipped": skipped, "workdir": w.dir, **_trim(res)})


def cmd_lods(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    res, skipped = pipeline.run_stage(w, "lods", force=a.force)
    return emit({"ok": True, "stage": "lods", "skipped": skipped, "workdir": w.dir, **_trim(res)})


def cmd_render(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    views = None if a.views in (None, "all") else a.views.split(",")
    levels = [int(x) for x in a.levels.split(",")] if a.levels else [0]
    opts = {"views": views, "levels": levels}
    res, skipped = pipeline.run_stage(w, "render", {"views": views, "levels": levels}, force=a.force, opts=opts)
    return emit({"ok": True, "stage": "render", "skipped": skipped, "workdir": w.dir, "contact_sheet": res.get("contact_sheet"),
                 "views": {k: {kk: vv for kk, vv in v.items() if kk != "frame"} for k, v in res.get("views", {}).items()}})


def cmd_export(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    if a.format != "glb":
        return emit({"ok": False, "error": f"format {a.format!r} not supported (glb only)"}, EXIT_SPEC)
    profiles = a.profiles.split(",") if a.profiles else None
    res, skipped = pipeline.run_stage(w, "export", {"profiles": profiles}, force=a.force, opts={"profiles": profiles})
    r = w.resolved()
    checks = pipeline.export_checks(w, r, res)
    errs = [f for f in checks if f["severity"] == "error"]
    return emit({"ok": not errs, "stage": "export", "skipped": skipped, "workdir": w.dir, "files": res.get("files"), "problems": res.get("problems"),
                 "physics": res.get("physics"), "file_checks": checks}, EXIT_GATE if errs else EXIT_OK)


def cmd_validate(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    r = w.resolved()
    res, skipped = pipeline.run_stage(w, "validate", force=a.force)
    findings = list(res["findings"])
    checks = list(res["checks"])
    st = w.state()["stages"]
    if "export" in st and st["export"].get("summary"):
        findings += pipeline.export_checks(w, r, st["export"]["summary"])
        checks += [{"id": "E001", "name": "GLB structure (stdlib reader)"}, {"id": "E002", "name": "export round trip"},
                   {"id": "E003", "name": "coordinate system of exported files"}]
    else:
        findings.append({"id": "E000", "severity": "warning", "category": "production", "component": None,
                         "message": "no export yet: run `vehicle-gen export` to validate files", "measured": None, "expected": None, "hint": None})
    rep, jp, mp = pipeline.write_report(w, r, findings, checks, {"lod_iou": res.get("lod_iou")})
    errors = [f for f in findings if f["severity"] == "error"]
    return emit({"ok": rep["passed"], "stage": "validate", "workdir": w.dir, "passed": rep["passed"], "counts": rep["counts"],
                 "report_json": jp, "report_md": mp, "errors": errors[:30],
                 "warnings": [f for f in findings if f["severity"] == "warning"][:30]}, EXIT_OK if rep["passed"] else EXIT_GATE)


def cmd_build(a):
    """generate -> lods -> render -> export -> validate."""
    w, r, _ = pipeline.prepare(a.spec, a.out, a.preset, _overrides(a))
    _need_supported(r)
    t0 = time.time()
    out = {"workdir": w.dir, "stages": {}}
    for stage, args, opts in (("generate", None, None), ("lods", None, None), ("render", {"views": None, "levels": [0]}, {"views": None, "levels": [0]}),
                              ("export", {"profiles": None}, {"profiles": None})):
        log(f"{stage} ...")
        res, skipped = pipeline.run_stage(w, stage, args, force=a.force and stage == "generate", opts=opts)
        out["stages"][stage] = {"skipped": skipped, "seconds": res.get("seconds")}
    log("validate ...")
    res, skipped = pipeline.run_stage(w, "validate", force=True)
    findings = list(res["findings"]) + pipeline.export_checks(w, r, w.state()["stages"]["export"]["summary"])
    checks = list(res["checks"]) + [{"id": "E001", "name": "GLB structure (stdlib reader)"}, {"id": "E002", "name": "export round trip"},
                                    {"id": "E003", "name": "coordinate system of exported files"}]
    rep, jp, mp = pipeline.write_report(w, r, findings, checks, {"lod_iou": res.get("lod_iou")})
    out["stages"]["validate"] = {"seconds": res.get("seconds")}
    st = w.state()["stages"]
    out.update({"ok": rep["passed"], "passed": rep["passed"], "counts": rep["counts"], "report_md": mp, "report_json": jp,
                "contact_sheet": st["render"]["summary"].get("contact_sheet"),
                "files": {k: v["path"] for k, v in st["export"]["summary"]["files"].items()},
                "triangles_per_level": st["lods"]["summary"].get("triangles_per_level"),
                "errors": [f for f in findings if f["severity"] == "error"][:30], "seconds": round(time.time() - t0, 1)})
    return emit(out, EXIT_OK if rep["passed"] else EXIT_GATE)


def _references(a, r):
    if a.references:
        p = a.references
        if os.path.isdir(p):
            refs = []
            for n in sorted(os.listdir(p)):
                stem, ext = os.path.splitext(n)
                if ext.lower() in (".png", ".jpg", ".jpeg") and stem.split("_")[0] in ("left", "right", "front", "rear", "top"):
                    refs.append({"path": os.path.join(p, n), "view": stem.split("_")[0], "kind": "orthographic"})
            fr = os.path.join(p, "references.json")
            if os.path.exists(fr):
                with open(fr, encoding="utf-8") as f:
                    refs = json.load(f)["images"]
                for ref in refs:
                    ref["path"] = os.path.join(p, ref["path"])
            return refs
        with open(p, encoding="utf-8") as f:
            data = json.load(f)
        refs = data["images"] if isinstance(data, dict) else data
        for ref in refs:
            ref["path"] = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(p)), ref["path"]))
        return refs
    return r.get("references", {}).get("images", [])


def cmd_compare(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    r = w.resolved()
    refs = _references(a, r)
    if not refs:
        return emit({"ok": False, "error": "no references: pass --references DIR|FILE or list them in the spec"}, EXIT_SPEC)
    comps = refine_mod.compare_once(w, r, refs, "manual")
    edits, conflicts, notes = refine_mod.station_edits(r, comps)
    for c in comps:
        c.pop("profiles", None)
    return emit({"ok": True, "comparisons": comps, "score_iou": refine_mod.score(comps),
                 "suggested_edits": [{"row": i, "column": c, "delta": round(d, 5)} for (i, c), d in sorted(edits.items())],
                 "conflicts": conflicts, "notes": notes})


def cmd_refine(a):
    w = work_of(a.workdir)
    r = w.resolved()
    refs = _references(a, r)
    if not refs:
        return emit({"ok": False, "error": "no references: pass --references DIR|FILE or list them in the spec"}, EXIT_SPEC)
    spec_file = a.spec or w.spec_path
    hist = refine_mod.refine(spec_file, w.dir, refs, a.iterations, a.budget_seconds, a.target_iou, a.tolerance, a.preset, log)
    ok = hist["status"] == "converged"
    return emit({"ok": ok, "status": hist["status"], "best_iteration": hist["best_iteration"], "best_score_iou": hist["best_score_iou"],
                 "best_spec": hist.get("best_spec"), "history": os.path.join(w.dir, "refine", "history.json"),
                 "iterations": [{k: v for k, v in it.items() if k in ("iteration", "score_iou", "max_edge_error_m", "conflicts")} | {"changes": len(it.get("changes", []))}
                                for it in hist["iterations"]],
                 "next": "rebuild with `vehicle-gen build <best_spec>` and validate; similarity is not proof of accuracy"},
                EXIT_OK if ok else EXIT_GATE)


def builtin_landmarks(r):
    d = r["derived"]
    out = {}
    for k, w in d["wheels"].items():
        x, y, z = w["center"]
        out[f"wheel_center_{k}"] = [x, y, z]
        out[f"contact_{k}"] = [x, y, 0.0]
        out[f"wheel_top_{k}"] = [x, y, 2 * z]
    return out


def cmd_calibrate(a):
    raw = specmod.load_file(a.spec)
    r = specmod.resolve(raw)
    with open(a.landmarks, encoding="utf-8") as f:
        lm = json.load(f)
    world = builtin_landmarks(r)
    world.update(r.get("references", {}).get("landmarks", {}))
    world.update(lm.get("world", {}))
    tmp = os.path.abspath(a.out or os.path.join("out", "vehicle-gen", "_calibrate"))
    os.makedirs(tmp, exist_ok=True)
    res = blender.run("calibrate", {"landmarks": world, "pixels": lm["pixels"], "size": lm["size"]}, tmp)
    return emit({"ok": True, **_trim(res)})


def cmd_livery(a):
    w = work_of(a.workdir)
    _require(w, "generate")
    r = w.resolved()
    if a.image:
        r["livery"]["image"] = os.path.abspath(a.image)
    for k in ("primary", "secondary", "accent"):
        v = getattr(a, k)
        if v:
            r["livery"][k] = [float(c) for c in v.split(",")]
    if a.number is not None:
        r["livery"]["number"] = a.number
    with open(w.resolved_path, "w", encoding="utf-8") as f:
        json.dump(r, f, indent=1)
    res = blender.run("livery", {"spec": w.resolved_path}, w.dir)
    before, after = res["hashes_before"], res["hashes_after"]
    changed = sorted(k for k in set(before) | set(after) if before.get(k) != after.get(k))
    exp = blender.run("export", {"spec": w.resolved_path, "profiles": None}, w.dir, log_name="export_livery")
    return emit({"ok": not changed, "livery": res.get("livery"), "meshes_checked": len(before), "geometry_changed": changed,
                 "files": {k: v["path"] for k, v in exp["files"].items()},
                 "note": "the livery is the paint material's base colour on the stable layout; every mesh hash is compared before and after"},
                EXIT_OK if not changed else EXIT_GATE)


def cmd_references_from(a):
    """Reference images from another work directory's orthographic
    silhouettes, with their frames: for synthetic tests of the loop and
    for comparing two generated vehicles."""
    w = work_of(a.workdir)
    st = w.state()["stages"]
    if "render" not in st:
        raise MissingStage("render the source work directory first")
    views = st["render"]["summary"]["views"]
    os.makedirs(a.out, exist_ok=True)
    imgs = []
    for v in (a.views.split(",") if a.views else ["left", "top", "front"]):
        rec = views.get(v)
        if not rec or "silhouette" not in rec:
            continue
        src = rec["silhouette"]["0"]
        dst = os.path.join(a.out, f"{v}.png")
        shutil.copy2(src, dst)
        imgs.append({"path": f"{v}.png", "view": v, "kind": "silhouette", "frame": rec["frame"], "background": "alpha"})
    with open(os.path.join(a.out, "references.json"), "w", encoding="utf-8") as f:
        json.dump({"images": imgs, "source": w.dir, "spec_hash": w.resolved()["spec_hash"]}, f, indent=1)
    return emit({"ok": True, "references": os.path.join(a.out, "references.json"), "images": imgs})


def cmd_inspect(a):
    info = glb.inspect(a.file)
    return emit({"ok": info["valid"], **info}, EXIT_OK if info["valid"] else EXIT_GATE)


def cmd_review(a):
    """Package renders for a visual review (by the agent itself or an
    external multimodal command). The review is advisory: it never
    passes or fails the quality gate."""
    w = work_of(a.workdir)
    st = w.state()["stages"]
    if "render" not in st:
        return emit({"ok": False, "error": "no renders: run `vehicle-gen render` first"}, EXIT_MISSING)
    rs = st["render"]["summary"]
    checklist = ["proportions: wheelbase, overhangs, greenhouse size against the class",
                 "every required component visible where expected (wing, splitter, diffuser, mirrors, lights)",
                 "no holes, streaks, flipped faces or z-fighting", "panel shut lines read as separate panels",
                 "cockpit view: dash, wheel, cage, nothing blocking the windscreen",
                 "livery regions land on the intended panels"]
    pkg = {"contact_sheet": rs.get("contact_sheet"), "views": {k: v.get("beauty") for k, v in rs["views"].items()}, "checklist": checklist,
           "instructions": "Look at each image. Record findings in review.json as [{\"view\", \"component\", \"issue\", \"severity\"}]. "
                           "Advisory only: fix geometry through the spec and confirm with `vehicle-gen validate`."}
    cmd = os.environ.get("VEHICLE_GEN_REVIEW_CMD")
    if cmd:
        p = subprocess.run(cmd, input=json.dumps(pkg), capture_output=True, text=True, shell=True, timeout=600)
        pkg["external_review"] = {"exit": p.returncode, "stdout": p.stdout[-4000:], "stderr": p.stderr[-1000:]}
    with open(os.path.join(w.dir, "review_request.json"), "w", encoding="utf-8") as f:
        json.dump(pkg, f, indent=1)
    return emit({"ok": True, **pkg})


def cmd_doctor(a):
    out = {"python": sys.version.split()[0], "version": VERSION}
    try:
        exe = blender.find()
        ver, line = blender.version(exe)
        out["blender"] = {"path": exe, "version": line, "ok": ver >= blender.MIN_VERSION}
    except blender.BlenderMissing as e:
        out["blender"] = {"ok": False, "error": str(e)}
    import importlib.util as u
    out["optional_python_packages"] = {m: bool(u.find_spec(m)) for m in ("jsonschema", "numpy", "cv2", "trimesh")}
    out["notes"] = ["required: Blender >= 4.2 (bundles numpy). Everything else is optional.",
                    "jsonschema, if installed, replaces the built-in schema validator; OpenCV and trimesh are not used."]
    ok = out.get("blender", {}).get("ok", False)
    return emit({"ok": ok, **out}, EXIT_OK if ok else EXIT_NO_BLENDER)


def cmd_templates(a):
    return emit({"ok": True, "templates": specmod.list_templates(), "supported_topologies": sorted(specmod.SUPPORTED_TOPOLOGIES)})


# ---------------------------------------------------------------- helpers

def _require(w, stage):
    st = w.state()["stages"]
    if stage not in st:
        raise MissingStage(f"stage {stage} has not run in {w.dir}")


class MissingStage(Exception):
    pass


def _trim(res):
    return {k: v for k, v in res.items() if k not in ("ok", "command", "hardpoints")}


def _overrides(a):
    o = {}
    if getattr(a, "seed", None) is not None:
        o["seed"] = a.seed
    return o or None


def parser():
    p = argparse.ArgumentParser(prog="vehicle-gen", description="Procedural racing vehicle assets (Blender, headless).")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("init", help="write a new spec from a class template")
    s.add_argument("--class", dest="cls", default="gt3", choices=specmod.list_templates())
    s.add_argument("--name", required=True)
    s.add_argument("--id")
    s.add_argument("--out")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--full", action="store_true", help="write every template value into the spec")
    s.add_argument("--overwrite", action="store_true")
    s = sub.add_parser("check", help="validate and resolve a spec (no Blender)")
    s.add_argument("spec")
    s.add_argument("--preset")
    for name, hlp in (("generate", "build LOD0, collision, UVs, materials into a work directory"), ("build", "generate, lods, render, export, validate")):
        s = sub.add_parser(name, help=hlp)
        s.add_argument("spec")
        s.add_argument("--out", help="work directory (default out/vehicle-gen/<id>)")
        s.add_argument("--preset", help="quality preset (draft, standard, high)")
        s.add_argument("--seed", type=int)
        s.add_argument("--force", action="store_true")
    s = sub.add_parser("lods", help="build the coarser levels of detail")
    s.add_argument("workdir")
    s.add_argument("--force", action="store_true")
    s = sub.add_parser("render", help="beauty views, silhouettes, contact sheet")
    s.add_argument("workdir")
    s.add_argument("--views", default="all")
    s.add_argument("--levels", default="0")
    s.add_argument("--force", action="store_true")
    s = sub.add_parser("export", help="write and reopen the GLB files")
    s.add_argument("workdir")
    s.add_argument("--format", default="glb")
    s.add_argument("--profiles", help="gltf,apex")
    s.add_argument("--force", action="store_true")
    s = sub.add_parser("validate", help="run every check; report.json and report.md")
    s.add_argument("workdir")
    s.add_argument("--force", action="store_true")
    s = sub.add_parser("compare", help="compare the model with reference images (no changes)")
    s.add_argument("workdir")
    s.add_argument("--references")
    s = sub.add_parser("refine", help="render-compare-repair loop against references")
    s.add_argument("workdir")
    s.add_argument("--references")
    s.add_argument("--spec", help="spec to refine (default the work directory's spec.json)")
    s.add_argument("--iterations", type=int, default=6)
    s.add_argument("--budget-seconds", type=float, default=900)
    s.add_argument("--target-iou", type=float, default=0.97)
    s.add_argument("--tolerance", type=float, default=0.015, help="max silhouette edge error, metres")
    s.add_argument("--preset", default="draft")
    s = sub.add_parser("calibrate", help="camera from landmark pixels (DLT)")
    s.add_argument("spec")
    s.add_argument("--landmarks", required=True, help='JSON {"size": [w, h], "pixels": {name: [u, v]}, "world": {name: [x, y, z]}}')
    s.add_argument("--out")
    s = sub.add_parser("livery", help="swap the livery without touching geometry, then re-export")
    s.add_argument("workdir")
    s.add_argument("--image")
    s.add_argument("--primary")
    s.add_argument("--secondary")
    s.add_argument("--accent")
    s.add_argument("--number", type=int)
    s = sub.add_parser("references-from", help="silhouettes of a rendered work directory as reference images (synthetic tests)")
    s.add_argument("workdir")
    s.add_argument("--out", required=True)
    s.add_argument("--views")
    s = sub.add_parser("inspect", help="read a .glb with the standard library and report its structure")
    s.add_argument("file")
    s = sub.add_parser("review", help="package renders for an advisory visual review")
    s.add_argument("workdir")
    sub.add_parser("doctor", help="check the environment")
    sub.add_parser("templates", help="list class templates")
    return p


def main(argv=None):
    a = parser().parse_args(argv)
    fn = globals()[f"cmd_{a.cmd.replace('-', '_')}"]
    try:
        return fn(a)
    except specmod.SpecError as e:
        return emit({"ok": False, "error": "spec", "issues": [{"path": p, "message": m} for p, m in e.issues]}, EXIT_SPEC)
    except blender.BlenderMissing as e:
        return emit({"ok": False, "error": str(e)}, EXIT_NO_BLENDER)
    except blender.BlenderFailed as e:
        return emit({"ok": False, "error": str(e), "log": e.log, "traceback": e.tail[-3000:]}, EXIT_BLENDER)
    except (FileNotFoundError, MissingStage) as e:
        return emit({"ok": False, "error": str(e)}, EXIT_MISSING)
