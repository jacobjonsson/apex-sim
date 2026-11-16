"""Stages, their inputs and incremental rebuilds.

A work directory (default out/vehicle-gen/<id>) holds one vehicle:

    spec.json            the spec as given (copied)
    spec.resolved.json   merged, validated, resolved; what Blender reads
    state.json           each stage's input key and outputs
    build/scene.blend    the scene (all levels, collision)
    build/manifest.json  every component: parent, tags, materials, triangles, bounds, hash
    build/textures/      generated textures (PNG)
    renders/             beauty views, silhouettes, contact sheet
    export/              .glb files, physics metadata, livery template + layout
    validation/          report.json, report.md
    refine/              iterations of the reference loop
    logs/                one log, request and result per Blender job

A stage runs when its key (hash of its inputs: the resolved spec, the
generator code, the upstream stage's key, its own options) differs from
the one recorded, or with --force.
"""

import hashlib
import json
import os
import shutil
import time

from . import blender, glb, spec as specmod

STAGES = ["generate", "lods", "render", "export", "validate"]
CODE_DIRS = [os.path.join(specmod.SKILL_DIR, "scripts", "bl"), os.path.join(specmod.SKILL_DIR, "scripts", "vgen")]


def code_hash():
    h = hashlib.sha256()
    for d in CODE_DIRS:
        for name in sorted(os.listdir(d)):
            if name.endswith(".py"):
                with open(os.path.join(d, name), "rb") as f:
                    h.update(name.encode() + f.read())
    return h.hexdigest()[:16]


class Work:
    def __init__(self, workdir):
        self.dir = os.path.abspath(workdir)
        self.state_path = os.path.join(self.dir, "state.json")
        self.resolved_path = os.path.join(self.dir, "spec.resolved.json")
        self.spec_path = os.path.join(self.dir, "spec.json")

    def exists(self):
        return os.path.exists(self.resolved_path)

    def state(self):
        if os.path.exists(self.state_path):
            with open(self.state_path, encoding="utf-8") as f:
                return json.load(f)
        return {"stages": {}}

    def save_state(self, st):
        os.makedirs(self.dir, exist_ok=True)
        with open(self.state_path, "w", encoding="utf-8") as f:
            json.dump(st, f, indent=1)

    def resolved(self):
        with open(self.resolved_path, encoding="utf-8") as f:
            return json.load(f)

    def key(self, stage, opts=None):
        st = self.state()["stages"]
        r = self.resolved()
        up = ""
        i = STAGES.index(stage)
        if i > 0:
            up = st.get(STAGES[i - 1], {}).get("key", "missing")
        if stage == "validate":
            up = st.get("render", {}).get("key", "") + st.get("export", {}).get("key", "") + st.get("lods", {}).get("key", "")
        if stage == "export":
            up = st.get("lods", {}).get("key", "missing") + st.get("render", {}).get("key", "")
        raw = json.dumps({"stage": stage, "spec": r["spec_hash"], "code": code_hash(), "up": up, "opts": opts or {}}, sort_keys=True)
        return hashlib.sha256(raw.encode()).hexdigest()[:16]

    def fresh(self, stage, key):
        rec = self.state()["stages"].get(stage)
        return bool(rec and rec.get("key") == key and all(os.path.exists(p) for p in rec.get("outputs", [])))

    def record(self, stage, key, outputs, summary):
        st = self.state()
        st["stages"][stage] = {"key": key, "outputs": outputs, "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "summary": summary}
        # Everything downstream is now stale.
        for s in STAGES[STAGES.index(stage) + 1:]:
            if s in st["stages"] and stage in ("generate",):
                st["stages"][s]["key"] = "stale"
        self.save_state(st)


def prepare(spec_file, workdir=None, preset=None, overrides=None):
    """Resolve the spec and write it into the work directory."""
    raw = specmod.load_file(spec_file)
    if overrides:
        raw = specmod.deep_merge(raw, overrides)
    r = specmod.resolve(raw, preset)
    wd = workdir or os.path.join("out", "vehicle-gen", r["vehicle"]["id"])
    w = Work(wd)
    os.makedirs(w.dir, exist_ok=True)
    with open(w.spec_path, "w", encoding="utf-8") as f:
        json.dump(raw, f, indent=1)
    # Livery images and references are resolved relative to the spec file.
    base = os.path.dirname(os.path.abspath(spec_file))
    if r["livery"].get("image"):
        r["livery"]["image"] = os.path.normpath(os.path.join(base, r["livery"]["image"]))
    for ref in r.get("references", {}).get("images", []):
        ref["path"] = os.path.normpath(os.path.join(base, ref["path"]))
        if ref.get("mask"):
            ref["mask"] = os.path.normpath(os.path.join(base, ref["mask"]))
    old = w.resolved() if w.exists() else None
    with open(w.resolved_path, "w", encoding="utf-8") as f:
        json.dump(r, f, indent=1)
    return w, r, (old is None or old.get("spec_hash") != r["spec_hash"])


def run_stage(w, stage, args=None, force=False, opts=None):
    """Run one Blender stage unless fresh. Returns (result, skipped)."""
    key = w.key(stage, opts)
    if not force and w.fresh(stage, key):
        return w.state()["stages"][stage].get("summary", {}), True
    a = {"spec": w.resolved_path}
    a.update(args or {})
    res = blender.run(stage, a, w.dir)
    outputs = []
    if stage == "generate":
        outputs = [res["blend"], res["manifest"]]
    elif stage == "lods":
        outputs = [os.path.join(w.dir, "build", "scene.blend")]
    elif stage == "render":
        outputs = [v.get("beauty") for v in res["views"].values() if v.get("beauty")]
    elif stage == "export":
        outputs = [f["path"] for f in res["files"].values()]
    summary = {k: v for k, v in res.items() if k not in ("log",)}
    w.record(stage, key, outputs, summary)
    return res, False


def export_checks(w, r, export_res):
    """Stdlib checks of the exported files (independent of Blender)."""
    findings = []
    L = r["dimensions"]["length"]
    H = max(r["dimensions"]["height"], r["aero"]["rear_wing"]["top_z"])
    W = r["dimensions"]["width"]
    for name, f in export_res.get("files", {}).items():
        info = glb.inspect(f["path"])
        if not info["valid"]:
            findings.append(_f("E001", "error", f"{name}: invalid GLB: {info['problems'][:5]}", name, hint="see the Blender export log"))
            continue
        findings.append(_f("E001", "info", f"{name}: valid GLB 2.0, {info['triangles']} triangles, {info['meshes']} meshes, {info['images']} images", name, info["triangles"]))
        for p in export_res.get("problems", {}).get(name, []):
            findings.append(_f("E002", "error", f"{name}: round trip: {p}", name, hint="the file does not reopen as written"))
        if f["triangles"] != info["triangles"]:
            findings.append(_f("E002", "error", f"{name}: Blender reimport has {f['triangles']} triangles, the file's accessors {info['triangles']}", name))
        lo, hi = info["bbox"]
        ext = [hi[k] - lo[k] for k in range(3)]
        if "collision" in name:
            continue
        if name.endswith(".apex.glb"):
            # glTF +y up, vehicle x stays x (the sim converts back).
            fwd, up, lat = ext[0], hi[1], ext[2]
            axes = "apex: x forward, +y up, z = -left"
        else:
            fwd, up, lat = ext[2], hi[1], ext[0]
            axes = "glTF: +Z forward, +Y up, +X left"
            if lo[2] > -L / 2 + 0.3 or hi[2] < L / 2 - 0.3:
                findings.append(_f("E003", "error", f"{name}: forward extent {lo[2]:.2f}..{hi[2]:.2f} not centred on the wheelbase midpoint", name))
        ok = (0.95 * L <= fwd <= L + 0.45) and (H - 0.12 <= up <= H + 0.25) and (W - 0.1 <= lat <= W + 0.7)
        findings.append(_f("E003", "info" if ok else "error",
                           f"{name}: extents forward {fwd:.3f} m, up {up:.3f} m, lateral {lat:.3f} m ({axes})", name,
                           [round(fwd, 3), round(up, 3), round(lat, 3)], [L, H, W],
                           None if ok else "axis conversion is wrong: check the export profile"))
    return findings


def _f(id_, sev, msg, comp=None, measured=None, expected=None, hint=None):
    return {"id": id_, "severity": sev, "category": "production", "component": comp, "message": msg,
            "measured": measured, "expected": expected, "hint": hint}


def write_report(w, r, findings, checks, extra=None):
    os.makedirs(os.path.join(w.dir, "validation"), exist_ok=True)
    counts = {s: sum(1 for f in findings if f["severity"] == s) for s in ("error", "warning", "info")}
    rep = {"vehicle": r["vehicle"], "spec_hash": r["spec_hash"], "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "passed": counts["error"] == 0,
           "counts": counts, "checks": checks, "findings": findings, "provenance": specmod.provenance_summary(r)}
    if extra:
        rep.update(extra)
    jp = os.path.join(w.dir, "validation", "report.json")
    with open(jp, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    lines = [f"# Validation: {r['vehicle'].get('name', r['vehicle']['id'])}", "",
             f"Spec hash `{r['spec_hash']}`. **{'PASSED' if rep['passed'] else 'FAILED'}**: "
             f"{counts['error']} errors, {counts['warning']} warnings, {counts['info']} info.", "",
             f"Provenance of dimensions: {rep['provenance']}. Visual similarity to references is not proof of geometric accuracy.", ""]
    for sev in ("error", "warning"):
        items = [f for f in findings if f["severity"] == sev]
        if items:
            lines += [f"## {sev.capitalize()}s", ""]
            for f in items:
                hint = f" Fix: {f['hint']}" if f.get("hint") else ""
                lines.append(f"- `{f['id']}` {f['message']}.{hint}")
            lines.append("")
    lines += ["## Checks run", ""] + [f"- `{c['id']}` {c['name']}" for c in checks] + [""]
    info = [f for f in findings if f["severity"] == "info"]
    lines += ["## Measurements", ""] + [f"- `{f['id']}` {f['message']}" for f in info]
    mp = os.path.join(w.dir, "validation", "report.md")
    with open(mp, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    return rep, jp, mp


def copy_tree_files(src, dst):
    os.makedirs(dst, exist_ok=True)
    for n in os.listdir(src):
        s = os.path.join(src, n)
        if os.path.isfile(s):
            shutil.copy2(s, os.path.join(dst, n))
