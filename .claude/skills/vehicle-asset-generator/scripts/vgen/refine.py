"""Render -> compare -> repair loop against reference images.

Each iteration builds the current spec (LOD0 only) in a scratch work
directory, renders its silhouettes in the references' views, measures
them (IoU, per-column edge errors in metres), turns the edge errors
into station-table edits, and applies them with damping. It stops when
the targets are met, when the iteration or time budget runs out, or
when two iterations in a row fail to improve. The best spec, not the
last, is kept.

What it can change: the body's station fractions (top, belt, hw,
floor_rise, top_hw, c5y). What it never changes: dimensions (length,
width, height, wheelbase, track, wheels). A reference that disagrees
with a dimension is reported as a conflict for a person or agent to
resolve; it is not silently absorbed into the shape.
"""

import copy
import json
import os
import time

from . import blender, spec as specmod
from .pipeline import Work

GAIN = 0.8
MAX_STEP = 0.05  # largest change of a fraction per iteration


def station_x(r, u):
    """x of station u as the body builder places it (stations stop short
    of the nose and tail by the cap depths)."""
    d = dict(r["derived"])
    d["x_nose"] -= r["body"]["nose_cap_depth"]
    d["x_tail"] += r["body"]["tail_cap_depth"]
    return specmod.u_to_x(u, d)


def excluded_x(r):
    """x ranges where silhouette edges belong to wheels, wing or mirrors,
    not to the body's stations."""
    d = r["derived"]
    out = {"top": [], "bottom": [], "plan": []}
    for w in d["wheels"].values():
        x = w["center"][0]
        out["bottom"].append((x - w["radius"] - 0.08, x + w["radius"] + 0.08))
    wing = r["aero"]["rear_wing"]
    if wing.get("enabled", True):
        x_te = station_x(r, wing["trailing_edge_u"])
        out["top"].append((x_te - 0.1, x_te + wing["chord"] + 0.25))
        out["plan"].append((x_te - 0.1, x_te + wing["chord"] + 0.1))
    if r["mirrors"].get("enabled", True):
        xm = station_x(r, r["mirrors"]["u"])
        out["top"].append((xm - 0.15, xm + 0.15))
        out["plan"].append((xm - 0.15, xm + 0.15))
    sp = r["aero"]["splitter"]
    if sp.get("enabled", True):
        out["plan"].append((d["x_nose"] - 0.25, d["x_nose"] + 0.3))
        out["bottom"].append((d["x_nose"] - 0.6, d["x_nose"] + 0.3))
    out["bottom"].append((d["x_tail"] - 0.1, d["x_tail"] + r["aero"]["diffuser"]["length"] + 0.05))
    return out


def _inside(x, ranges):
    return any(a <= x <= b for a, b in ranges)


def station_edits(r, comparisons):
    """Edits {(row, column): delta} from the comparisons' profiles, and a
    list of conflicts that need a person."""
    st = r["body"]["stations"]
    cols = st["columns"]
    rows = st["rows"]
    H = r["dimensions"]["height"]
    W = r["derived"]["half_width"]
    ex = excluded_x(r)
    us = [row[0] for row in rows]
    xs = [station_x(r, u) for u in us]
    edits, conflicts, notes = {}, [], []

    def window(i):
        lo = (xs[i] + xs[i + 1]) / 2 if i + 1 < len(xs) else xs[i] - 0.05
        hi = (xs[i] + xs[i - 1]) / 2 if i > 0 else xs[i] + 0.05
        return min(lo, hi), max(lo, hi)

    for c in comparisons:
        prof = c.get("profiles") or []
        view = c["view"]
        w8 = c.get("weight", 1.0)
        if view in ("left", "right"):
            for i in range(len(rows)):
                a, b = window(i)
                tops = [p["d_top"] for p in prof if a <= p["x"] <= b and not _inside(p["x"], ex["top"])]
                bots = [p["d_bottom"] for p in prof if a <= p["x"] <= b and not _inside(p["x"], ex["bottom"])]
                vals = dict(zip(cols, rows[i]))
                if tops:
                    d = sum(tops) / len(tops)
                    col = "top" if vals["top"] >= vals["belt"] else "belt"
                    edits.setdefault((i, col), []).append((d / H, w8))
                    if col == "top" and vals["top"] >= 0.999 and d > 0.01:
                        conflicts.append(f"reference roof is {d * 1000:.0f} mm above the spec height at u={us[i]}: height {H} m is a dimension, not changed")
                if bots:
                    d = sum(bots) / len(bots)
                    edits.setdefault((i, "floor_rise"), []).append((d, w8))
        elif view == "top":
            for i in range(len(rows)):
                a, b = window(i)
                half = [(p["d_top"] - p["d_bottom"]) / 2 for p in prof if a <= p["x"] <= b and not _inside(p["x"], ex["plan"])]
                if half:
                    d = sum(half) / len(half)
                    edits.setdefault((i, "hw"), []).append((d / W, w8))
                    vals = dict(zip(cols, rows[i]))
                    if vals["hw"] >= 0.999 and d > 0.01:
                        conflicts.append(f"reference is {2 * d * 1000:.0f} mm wider than the spec width at u={us[i]}: width is a dimension, not changed")
        elif view in ("front", "rear"):
            gh = [p["d_half_width"] for p in prof if 0.80 * H <= p["z"] <= 0.96 * H]
            if gh:
                d = sum(gh) / len(gh)
                pl = r["body"]["panel_lines"]
                for i, u in enumerate(us):
                    if pl["u_rear_window_base"] <= u <= pl["u_cowl"]:
                        edits.setdefault((i, "top_hw"), []).append((d / W, w8))
                        edits.setdefault((i, "c5y"), []).append((d / W, w8))
        else:
            notes.append(f"{view}: no automatic edits from this view (metrics only)")
    out = {}
    for k, vs in edits.items():
        tw = sum(w for _, w in vs)
        out[k] = sum(v * w for v, w in vs) / tw
    return out, conflicts, notes


def apply_edits(raw_full, edits, gain=GAIN):
    """New spec (full, template-merged) with the station edits applied,
    damped, clamped and made consistent."""
    s = copy.deepcopy(raw_full)
    st = s["body"]["stations"]
    cols = st["columns"]
    rows = [list(r) for r in st["rows"]]
    applied = []
    for (i, col), d in sorted(edits.items()):
        j = cols.index(col)
        step = gain * d
        if col != "floor_rise":
            step = max(-MAX_STEP, min(MAX_STEP, step))
        else:
            step = max(-0.03, min(0.03, step))
        old = rows[i][j]
        new = old + step
        if col != "floor_rise":
            new = max(0.0, min(1.0, new))
        else:
            new = max(0.0, min(0.4, new))
        rows[i][j] = round(new, 5)
        if abs(new - old) > 1e-6:
            applied.append({"row": i, "u": rows[i][0], "column": col, "from": old, "to": rows[i][j]})
    for row in rows:
        v = dict(zip(cols, row))
        v["zmax"] = min(v["zmax"], v["belt"] - 0.02)
        v["c5y"] = min(v["c5y"], v["hw"] - v["sh_in"] - 0.005)
        v["top_hw"] = min(v["top_hw"], v["c5y"] - 0.02)
        row[:] = [round(v[c], 5) for c in cols]
    st["rows"] = rows
    return s, applied


def score(comparisons):
    ious = [(c["metrics"]["iou"], c.get("weight", 1.0)) for c in comparisons if "metrics" in c]
    if not ious:
        return 0.0
    return sum(i * w for i, w in ious) / sum(w for _, w in ious)


def max_profile_error(comparisons, r):
    ex = excluded_x(r)
    m = 0.0
    for c in comparisons:
        for p in c.get("profiles") or []:
            if "x" in p:
                if not _inside(p["x"], ex["top"]):
                    m = max(m, abs(p["d_top"]) if c["view"] != "top" else abs(p["d_top"] - p["d_bottom"]) / 2)
            else:
                m = max(m, abs(p["d_half_width"]))
    return m


def compare_once(work, r, references, tag):
    refs = []
    for ref in references:
        e = {k: ref.get(k) for k in ("path", "view", "kind", "frame", "mask", "background", "camera") if ref.get(k) is not None}
        refs.append(e)
    res = blender.run("compare", {"spec": work.resolved_path, "references": refs,
                                  "out_dir": os.path.join(work.dir, "compare", tag)}, work.dir, log_name=f"compare_{tag}")
    comps = res["comparisons"]
    for c, ref in zip(comps, references):
        c["weight"] = ref.get("weight", 1.0)
    return comps


def refine(spec_file, workdir, references, iterations=6, budget_s=900, target_iou=0.97, tol_m=0.015, preset="draft", log=print):
    """Run the loop. Returns the history dict (also written to
    <workdir>/refine/history.json)."""
    t0 = time.time()
    rdir = os.path.join(os.path.abspath(workdir), "refine")
    os.makedirs(rdir, exist_ok=True)
    raw = specmod.merged(specmod.load_file(spec_file))
    base = os.path.dirname(os.path.abspath(spec_file))
    for ref in references:
        ref["path"] = os.path.normpath(os.path.join(base, ref["path"]))
        if ref.get("mask"):
            ref["mask"] = os.path.normpath(os.path.join(base, ref["mask"]))
    history = {"spec": os.path.abspath(spec_file), "references": references, "iterations": [], "budget": {"iterations": iterations, "seconds": budget_s},
               "targets": {"iou": target_iou, "max_edge_error_m": tol_m}}
    best = None
    stale = 0
    status = "budget_exhausted"
    cur = raw
    for k in range(iterations):
        if time.time() - t0 > budget_s:
            status = "time_budget_exhausted"
            break
        idir = os.path.join(rdir, f"iter_{k:02d}")
        os.makedirs(idir, exist_ok=True)
        with open(os.path.join(idir, "spec.json"), "w", encoding="utf-8") as f:
            json.dump(cur, f, indent=1)
        r = specmod.resolve(cur, preset)
        w = Work(idir)
        with open(w.resolved_path, "w", encoding="utf-8") as f:
            json.dump(r, f, indent=1)
        blender.run("generate", {"spec": w.resolved_path}, w.dir)
        comps = compare_once(w, r, references, f"i{k:02d}")
        sc = score(comps)
        err = max_profile_error(comps, r)
        edits, conflicts, notes = station_edits(r, comps)
        rec = {"iteration": k, "score_iou": round(sc, 5), "max_edge_error_m": round(err, 4), "conflicts": conflicts, "notes": notes,
               "metrics": [{"view": c["view"], **c.get("metrics", {}), "alignment": c.get("alignment"), "diff": c.get("diff")} for c in comps],
               "seconds": round(time.time() - t0, 1), "spec_hash": r["spec_hash"]}
        log(f"refine iter {k}: IoU {sc:.4f}, max edge error {err * 1000:.1f} mm")
        if best is None or sc > best["score"] + 1e-4:
            best = {"score": sc, "iteration": k, "spec": cur}
            stale = 0
        else:
            stale += 1
        if sc >= target_iou and err <= tol_m:
            rec["changes"] = []
            history["iterations"].append(rec)
            status = "converged"
            break
        if stale >= 2:
            rec["changes"] = []
            history["iterations"].append(rec)
            status = "stagnated"
            break
        cur, applied = apply_edits(cur, edits)
        rec["changes"] = applied
        history["iterations"].append(rec)
        if not applied:
            status = "no_actionable_edits"
            break
    history["status"] = status
    history["best_iteration"] = best["iteration"] if best else None
    history["best_score_iou"] = round(best["score"], 5) if best else None
    history["seconds"] = round(time.time() - t0, 1)
    if best:
        bp = os.path.join(rdir, "best_spec.json")
        with open(bp, "w", encoding="utf-8") as f:
            json.dump(best["spec"], f, indent=1)
        history["best_spec"] = bp
    with open(os.path.join(rdir, "history.json"), "w", encoding="utf-8") as f:
        json.dump(history, f, indent=1)
    return history
