"""Vehicle specs: load, merge with the class template, validate, resolve.

A spec may be partial: anything it leaves out comes from its class
template (assets/templates/<class>.json). Resolving turns every quantity
({"value", "source", ...} or a bare number) into a number, records where
each one came from (measured / inferred / design / template), and adds
the derived layout (axle positions, wheel radii, station x positions)
that every later stage reads.
"""

import copy
import hashlib
import json
import os

from . import schema as _schema

SKILL_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ASSETS = os.path.join(SKILL_DIR, "assets")
SCHEMA_PATH = os.path.join(ASSETS, "schema", "vehicle-spec.schema.json")
TEMPLATES = os.path.join(ASSETS, "templates")

# Body builders implemented in scripts/bl. Specs of other topologies
# validate but cannot be generated yet.
SUPPORTED_TOPOLOGIES = {"closed_coupe"}

STATION_COLUMNS = ["u", "top", "belt", "hw", "zmax", "floor_rise", "sh_in", "c5y", "c5z", "top_hw", "crown"]


class SpecError(Exception):
    """A spec that cannot be used; `issues` lists (path, message)."""

    def __init__(self, issues):
        self.issues = issues
        super().__init__("; ".join(f"{p}: {m}" for p, m in issues[:8]))


def deep_merge(base, over):
    """`over` on top of `base`: dicts merge key by key, everything else
    (lists included) is replaced."""
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            out[k] = deep_merge(base[k], v) if k in base else copy.deepcopy(v)
        return out
    return copy.deepcopy(over)


def load_template(name):
    path = os.path.join(TEMPLATES, f"{name}.json")
    if not os.path.exists(path):
        raise SpecError([("/template", f"no template {name!r} in {TEMPLATES}")])
    t = _schema.load(path)
    parent = t.pop("_extends", None)
    if parent:
        t = deep_merge(load_template(parent), t)
    return t


def list_templates():
    return sorted(f[:-5] for f in os.listdir(TEMPLATES) if f.endswith(".json"))


def merged(spec):
    """The spec over its class template."""
    cls = spec.get("template") or spec.get("vehicle", {}).get("class")
    if not cls:
        raise SpecError([("/vehicle/class", "missing: needed to pick a template")])
    return deep_merge(load_template(cls), spec)


def schema_issues(spec):
    return _schema.validate(spec, _schema.load(SCHEMA_PATH))


def _q(v, path, prov, default_source):
    if isinstance(v, dict) and "value" in v:
        prov.append({"path": path, "value": v["value"], "source": v.get("source", default_source),
                     "tolerance": v.get("tolerance"), "note": v.get("note", ""), "reference": v.get("reference", "")})
        return float(v["value"])
    prov.append({"path": path, "value": v, "source": default_source, "tolerance": None, "note": "", "reference": ""})
    return float(v)


def _semantic_issues(r):
    """Checks the schema cannot express: orderings and fits."""
    out = []
    d, w, b = r["dimensions"], r["wheels"], r["body"]
    if d["front_overhang"] <= 0 or d["length"] - d["wheelbase"] - d["front_overhang"] <= 0:
        out.append(("/dimensions", "length must exceed wheelbase + front_overhang (rear overhang > 0)"))
    for axle, track in (("front", d["track_front"]), ("rear", d["track_rear"])):
        aw = w[axle]
        outer = track / 2 + aw["tire_width"] / 2
        if outer > d["width"] / 2:
            out.append((f"/wheels/{axle}", f"tire outer face at y={outer:.3f} m is outside the body half width {d['width'] / 2:.3f} m"))
        if aw["rim_diameter_in"] * 0.0254 >= aw["tire_diameter"] - 0.05:
            out.append((f"/wheels/{axle}", "rim diameter leaves less than 25 mm of sidewall"))
        if aw["tire_diameter"] / 2 >= d["height"] * 0.6:
            out.append((f"/wheels/{axle}", "tire radius is implausibly large for the body height"))
    st = b["stations"]
    if st["columns"] != STATION_COLUMNS:
        out.append(("/body/stations/columns", f"must be exactly {STATION_COLUMNS}"))
    else:
        us = [row[0] for row in st["rows"]]
        if any(len(row) != len(STATION_COLUMNS) for row in st["rows"]):
            out.append(("/body/stations/rows", f"every row needs {len(STATION_COLUMNS)} values"))
        if us != sorted(us, reverse=True) or len(set(us)) != len(us):
            out.append(("/body/stations/rows", "rows must be in strictly decreasing u (nose first)"))
        if us and (abs(us[0] - 2.0) > 1e-9 or abs(us[-1] + 1.0) > 1e-9):
            out.append(("/body/stations/rows", "first row must be u=2 (nose) and last u=-1 (tail)"))
        for i, row in enumerate(st["rows"]):
            vals = dict(zip(STATION_COLUMNS, row))
            for k in ("top", "belt", "zmax", "c5z", "hw", "c5y", "top_hw"):
                if not 0.0 <= vals.get(k, 0.5) <= 1.0:
                    out.append((f"/body/stations/rows/{i}", f"{k}={vals[k]} outside 0..1"))
            if vals.get("zmax", 0) >= vals.get("belt", 1):
                out.append((f"/body/stations/rows/{i}", "zmax must be below belt"))
            if vals.get("top_hw", 0) >= vals.get("c5y", 1):
                out.append((f"/body/stations/rows/{i}", "top_hw must be inboard of c5y"))
            if vals.get("c5y", 0) >= vals.get("hw", 1) - vals.get("sh_in", 0) + 1e-9:
                out.append((f"/body/stations/rows/{i}", "c5y must be inboard of the shoulder (hw - sh_in)"))
    pl = b["panel_lines"]
    order = ["u_hood_front", "u_bumper_front", "u_door_front", "u_cowl", "u_roof_front", "u_door_rear", "u_roof_rear", "u_rear_window_base", "u_bumper_rear"]
    present = [k for k in order if k in pl]
    if present != order:
        out.append(("/body/panel_lines", f"needs all of {order}"))
    else:
        loose = {("u_door_front", "u_cowl"), ("u_roof_front", "u_door_rear"), ("u_door_rear", "u_roof_rear")}
        for a, c in zip(order, order[1:]):
            if (a, c) not in loose and not pl[a] > pl[c]:
                out.append(("/body/panel_lines", f"{a} ({pl[a]}) must be greater than {c} ({pl[c]})"))
        for a, c in (("u_bumper_front", "u_cowl"), ("u_cowl", "u_roof_rear"), ("u_door_front", "u_door_rear"), ("u_door_rear", "u_bumper_rear")):
            if not pl[a] > pl[c]:
                out.append(("/body/panel_lines", f"{a} ({pl[a]}) must be greater than {c} ({pl[c]})"))
    lods = r["lods"]
    if [l["level"] for l in lods] != list(range(len(lods))):
        out.append(("/lods", "levels must be 0, 1, 2, ... in order"))
    elif any(b_["ratio"] >= a_["ratio"] for a_, b_ in zip(lods, lods[1:])):
        out.append(("/lods", "ratios must decrease with level"))
    q = r["quality"]
    if q["preset"] not in q["presets"]:
        out.append(("/quality/preset", f"unknown preset {q['preset']!r} (have {sorted(q['presets'])})"))
    return out


def resolve(spec, preset=None):
    """Merge, validate and resolve `spec`. Raises SpecError."""
    m = merged(spec)
    issues = schema_issues(m)
    if issues:
        raise SpecError(issues)
    r = copy.deepcopy(m)
    prov = []
    for k, v in m["dimensions"].items():
        r["dimensions"][k] = _q(v, f"/dimensions/{k}", prov, "design")
    for axle in ("front", "rear"):
        for k, v in m["wheels"][axle].items():
            r["wheels"][axle][k] = _q(v, f"/wheels/{axle}/{k}", prov, "design")
    for k in ("mass_kg", "cg_height", "weight_distribution_front"):
        if k in m.get("physics", {}):
            r["physics"][k] = _q(m["physics"][k], f"/physics/{k}", prov, "design")
    if preset:
        r["quality"]["preset"] = preset
    issues = _semantic_issues(r)
    if issues:
        raise SpecError(issues)
    r["provenance"] = prov
    r["derived"] = derive(r)
    r["quality"]["active"] = r["quality"]["presets"][r["quality"]["preset"]]
    r["spec_hash"] = spec_hash(r)
    return r


def derive(r):
    d, w = r["dimensions"], r["wheels"]
    wb = d["wheelbase"]
    rear_overhang = d["length"] - wb - d["front_overhang"]
    x_f, x_r = wb / 2, -wb / 2
    out = {
        "rear_overhang": rear_overhang,
        "x_front_axle": x_f,
        "x_rear_axle": x_r,
        "x_nose": x_f + d["front_overhang"],
        "x_tail": x_r - rear_overhang,
        "half_width": d["width"] / 2,
        "wheels": {},
    }
    for corner, axle, x, track, side in (("FL", "front", x_f, d["track_front"], 1), ("FR", "front", x_f, d["track_front"], -1),
                                         ("RL", "rear", x_r, d["track_rear"], 1), ("RR", "rear", x_r, d["track_rear"], -1)):
        aw = w[axle]
        radius = aw["tire_diameter"] / 2
        out["wheels"][corner] = {
            "axle": axle,
            "center": [x, side * track / 2, radius],
            "radius": radius,
            "width": aw["tire_width"],
            "rim_radius": aw["rim_diameter_in"] * 0.0254 / 2,
            "rim_width": aw["rim_width_in"] * 0.0254,
            "side": side,
        }
    return out


def u_to_x(u, derived):
    """Station coordinate u (-1 tail, 0 rear axle, 1 front axle, 2 nose)
    to x in metres: piecewise linear between those four anchors."""
    xt, xr, xf, xn = derived["x_tail"], derived["x_rear_axle"], derived["x_front_axle"], derived["x_nose"]
    if u < 0:
        return xr + u * (xr - xt)
    if u <= 1:
        return xr + u * (xf - xr)
    return xf + (u - 1) * (xn - xf)


def x_to_u(x, derived):
    xt, xr, xf, xn = derived["x_tail"], derived["x_rear_axle"], derived["x_front_axle"], derived["x_nose"]
    if x < xr:
        return (x - xr) / (xr - xt)
    if x <= xf:
        return (x - xr) / (xf - xr)
    return 1 + (x - xf) / (xn - xf)


def canonical_json(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def spec_hash(r):
    """Hash of everything that shapes the asset (provenance notes and the
    hash itself excluded)."""
    keep = {k: v for k, v in r.items() if k not in ("provenance", "spec_hash", "references")}
    return hashlib.sha256(canonical_json(keep).encode()).hexdigest()[:16]


def load_file(path):
    with open(path, encoding="utf-8") as f:
        try:
            return json.load(f)
        except json.JSONDecodeError as e:
            raise SpecError([("/", f"not valid JSON: {e}")])


def provenance_summary(r):
    counts = {}
    for p in r["provenance"]:
        counts[p["source"]] = counts.get(p["source"], 0) + 1
    return counts
