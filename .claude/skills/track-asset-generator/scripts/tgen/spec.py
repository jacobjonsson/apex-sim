"""Fictional circuit specs: load, merge over a template, check, resolve.

A spec (`spec_version` 1.0, schema in assets/schema/track-spec.schema.json)
says what to build; `resolve` fills every default, applies the quality
preset and derives what other values imply (the main straight long
enough for the grid and the pits). Everything a build reads comes from
the resolved spec, and its hash keys the incremental stages.
"""

import copy
import hashlib
import json
import os
import re

from . import runtime

TEMPLATES_DIR = os.path.join(runtime.ASSETS_DIR, "templates")
SCHEMA_PATH = os.path.join(runtime.SCHEMA_DIR, "track-spec.schema.json")

QUALITY = {
    "draft": {"model_ds_m": 2.0, "physics_ds_m": 1.0, "physics_lateral_m": 0.5, "terrain_cell_m": 8.0, "texture_px": 128,
              "max_trees": 1500, "render_px": 1000, "tile_m": 400.0},
    "standard": {"model_ds_m": 1.0, "physics_ds_m": 0.5, "physics_lateral_m": 0.25, "terrain_cell_m": 4.0, "texture_px": 256,
                 "max_trees": 5000, "render_px": 1600, "tile_m": 300.0},
    "high": {"model_ds_m": 0.5, "physics_ds_m": 0.25, "physics_lateral_m": 0.125, "terrain_cell_m": 2.0, "texture_px": 512,
             "max_trees": 15000, "render_px": 2000, "tile_m": 250.0},
}

DEFAULTS = {
    "spec_version": "1.0",
    "seed": 1,
    "track": {"fictional": True, "category": "national", "vehicle_classes": ["GT3"], "country": "--",
              "location": [52.4, -1.5], "time_zone": "UTC"},
    "layout": {"direction": "clockwise", "orientation_deg": 0.0, "width_m": 12.0, "min_straight_m": 25.0,
               "order": "fixed", "line_at": 0.6, "length_tolerance_pct": 1.0, "max_attempts": 400},
    "elevation": {"range_m": 10.0, "max_grade_pct": 8.0, "main_straight_flat": True, "features": []},
    "banking": {"corner_deg": 1.5, "max_deg": 8.0, "crossfall_pct": 1.5},
    "surface": {"crown_pct": 0.0, "kerb_radius_m": 130.0, "kerb_width_m": 1.2, "kerb_profile": "ridged",
                "verge_width_m": 14.0, "roughness_m": 0.0015, "line_grip": 0.9},
    "pit_lane": {"enabled": True, "side": "inside", "width_m": 12.0, "boxes": 20, "box_spacing_m": 12.0,
                 "speed_limit_kph": 60.0, "taper_m": 90.0},
    "grid": {"slots": 24, "offset_m": 15.0, "spacing_m": 8.0},
    "timing": {"sectors_m": "auto"},
    "runoff": {"policy": "mixed", "gravel_from_kph": 100.0, "asphalt_from_kph": 175.0, "zones": []},
    "barriers": {"default": "guard_rail", "corner_outside": "tyre_wall", "clearance_m": 3.0},
    "terrain": {"style": "rolling", "relief_m": 25.0, "margin_m": 350.0},
    "environment": {"biome": "temperate", "tree_density": 0.35, "grandstands": 3, "paddock_buildings": 4,
                    "floodlights": False, "marshal_post_spacing_m": 400.0, "braking_boards": True},
    "vehicle": {"class": "GT3", "lat_accel_g": 1.7, "brake_g": 1.5, "accel_g": 0.55, "top_speed_kph": 285.0},
    "quality": {"preset": "standard"},
}


class SpecError(Exception):
    def __init__(self, problems):
        self.problems = problems
        super().__init__("; ".join(f"{p}: {m}" for p, m in problems))


def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def templates():
    return sorted(n[:-5] for n in os.listdir(TEMPLATES_DIR) if n.endswith(".json"))


def load_template(name):
    path = os.path.join(TEMPLATES_DIR, f"{name}.json")
    if not os.path.isfile(path):
        raise SpecError([("/template", f"unknown template {name!r} (known: {', '.join(templates())})")])
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def load_file(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        raise SpecError([("", f"{path}: no such file")])
    except json.JSONDecodeError as e:
        raise SpecError([("", f"{path}: not JSON ({e})")])


# ---------------------------------------------------------------- schema
# A small JSON Schema subset (type, enum, minimum/maximum, required,
# properties, additionalProperties, items, $ref to #/definitions): enough
# for this skill's schemas without a jsonschema dependency.

def _type_ok(v, t):
    return {"object": isinstance(v, dict), "array": isinstance(v, list), "string": isinstance(v, str),
            "boolean": isinstance(v, bool), "null": v is None,
            "integer": isinstance(v, int) and not isinstance(v, bool),
            "number": isinstance(v, (int, float)) and not isinstance(v, bool)}[t]


def validate_schema(value, schema, root=None, path=""):
    root = root or schema
    problems = []
    if "$ref" in schema:
        ref = schema["$ref"].split("/")[-1]
        return validate_schema(value, root["definitions"][ref], root, path)
    if "anyOf" in schema:
        if not any(not validate_schema(value, s, root, path) for s in schema["anyOf"]):
            problems.append((path or "/", "matches none of the allowed forms"))
        return problems
    t = schema.get("type")
    if t:
        ts = t if isinstance(t, list) else [t]
        if not any(_type_ok(value, x) for x in ts):
            return [(path or "/", f"expected {'/'.join(ts)}, got {type(value).__name__}")]
    if "enum" in schema and value not in schema["enum"]:
        problems.append((path or "/", f"{value!r} not one of {schema['enum']}"))
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            problems.append((path, f"{value} < minimum {schema['minimum']}"))
        if "maximum" in schema and value > schema["maximum"]:
            problems.append((path, f"{value} > maximum {schema['maximum']}"))
    if isinstance(value, dict):
        for r in schema.get("required", []):
            if r not in value:
                problems.append((f"{path}/{r}", "required"))
        props = schema.get("properties", {})
        for k, v in value.items():
            if k in props:
                problems += validate_schema(v, props[k], root, f"{path}/{k}")
            elif schema.get("additionalProperties") is False and not k.startswith("$"):
                problems.append((f"{path}/{k}", "unknown field"))
            elif isinstance(schema.get("additionalProperties"), dict):
                problems += validate_schema(v, schema["additionalProperties"], root, f"{path}/{k}")
    if isinstance(value, list) and "items" in schema:
        for i, v in enumerate(value):
            problems += validate_schema(v, schema["items"], root, f"{path}/{i}")
        if "minItems" in schema and len(value) < schema["minItems"]:
            problems.append((path, f"needs at least {schema['minItems']} items"))
    return problems


def schema():
    with open(SCHEMA_PATH, encoding="utf-8") as f:
        return json.load(f)


# ---------------------------------------------------------------- resolve

def merged(raw):
    base = DEFAULTS
    if raw.get("template"):
        base = deep_merge(base, load_template(raw["template"]))
    return deep_merge(base, {k: v for k, v in raw.items() if k not in ("$schema", "template")})


def resolve(raw, preset=None, overrides=None):
    problems = validate_schema(raw, schema())
    if problems:
        raise SpecError(problems)
    r = merged(raw)
    for k, v in (overrides or {}).items():
        cur = r
        parts = k.split(".")
        for p in parts[:-1]:
            cur = cur.setdefault(p, {})
        cur[parts[-1]] = v
    if preset:
        r["quality"]["preset"] = preset
    q = r["quality"]["preset"]
    if q not in QUALITY:
        raise SpecError([("/quality/preset", f"{q!r} not one of {sorted(QUALITY)}")])
    r["quality"] = dict(QUALITY[q], **{k: v for k, v in r["quality"].items() if k != "preset"}, preset=q)
    t = r["track"]
    if not t.get("id"):
        t["id"] = re.sub(r"[^a-z0-9_]+", "_", t.get("name", "track").lower()).strip("_") or "track"
    if not re.fullmatch(r"[a-z][a-z0-9_]*", t["id"]):
        raise SpecError([("/track/id", f"{t['id']!r}: lower-case letters, digits and _ starting with a letter")])
    t.setdefault("name", t["id"].replace("_", " ").title())
    lay = r["layout"]
    problems = []
    if "target_length_m" not in lay:
        problems.append(("/layout/target_length_m", "required"))
    if not lay.get("corners") and not lay.get("corner_count"):
        problems.append(("/layout", "give corners or corner_count"))
    if problems:
        raise SpecError(problems)
    # The main straight must hold the grid behind the line and the pit
    # lane beside it.
    g, pit = r["grid"], r["pit_lane"]
    grid_len = g["offset_m"] + max(0, g["slots"] - 1) * g["spacing_m"] + 25.0
    need = grid_len / max(lay["line_at"], 0.05)
    if pit.get("enabled"):
        need = max(need, 2 * pit["taper_m"] + pit["boxes"] * pit["box_spacing_m"] + 60.0)
    lay["main_straight_min_m"] = max(float(lay.get("main_straight_min_m", 0.0)), need)
    lay.setdefault("main_straight_m", max(need * 1.1, 0.2 * lay["target_length_m"]))
    if lay["main_straight_m"] < lay["main_straight_min_m"]:
        lay["main_straight_m"] = lay["main_straight_min_m"]
    if lay["main_straight_min_m"] > 0.6 * lay["target_length_m"]:
        raise SpecError([("/layout/target_length_m", f"{lay['target_length_m']:.0f} m is too short for a main straight of "
                          f"{lay['main_straight_min_m']:.0f} m (grid {g['slots']} slots, pit lane {pit['boxes']} boxes)")])
    r["spec_hash"] = spec_hash(r)
    return r


def spec_hash(r):
    body = {k: v for k, v in r.items() if k != "spec_hash"}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()[:16]
