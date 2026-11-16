"""Build the canonical model of an original circuit from a resolved spec:
plan shape, profiles, facilities, terrain and scenery, in that order (each
step reads what the previous placed)."""

import math

import numpy as np

from . import environment, layout, model as tm, terrain as terr


def place_facilities(m, spec, provenance="procedural", main_span=None):
    """Kerbs, run-off, barriers, pit lane, grid, timing, posts and boards
    on a model whose centreline (and corners) are set."""
    surf = spec.get("surface", {})
    m.settings.update({"kerb_width_m": float(surf.get("kerb_width_m", 1.2)), "kerb_radius_m": float(surf.get("kerb_radius_m", 130.0)),
                       "verge_width_m": float(surf.get("verge_width_m", 14.0)), "roughness_m": float(surf.get("roughness_m", 0.0015)),
                       "crown_pct": float(surf.get("crown_pct", 0.0)), "line_grip": float(surf.get("line_grip", 0.9)),
                       "kerb_profile": surf.get("kerb_profile", "ridged")})
    if not m.elements["corners"]:
        m.elements["corners"] = tm.detect_corners(m)
    m.elements["kerbs"] = tm.place_kerbs(m, m.settings["kerb_radius_m"], m.settings["kerb_width_m"], m.settings["kerb_profile"])
    v_kph, facts = tm.speeds(m, spec.get("vehicle", {}))
    m.elements["runoff"] = tm.place_runoff(m, spec.get("runoff", {}), v_kph, provenance)
    pit = spec.get("pit_lane", {})
    if pit.get("enabled", True) and main_span is not None:
        m.elements["pit_lane"] = tm.place_pit_lane(m, pit, main_span[0], main_span[1], provenance)
    t1 = m.elements["corners"][0]["direction"] if m.elements["corners"] else "right"
    m.elements["grid"] = tm.place_grid(m, spec.get("grid", {}), pole_side=t1, provenance=provenance)
    m.elements["timing"] = tm.place_timing(m, spec.get("timing", {}).get("sectors_m", "auto"), provenance)
    i_top = int(np.argmax(v_kph))
    m.elements["timing"]["speed_trap"] = tm.timing_line(m, m.s[i_top], "speed_trap", "speed_trap")
    m.elements["track_limits"] = tm.track_limits(m)
    m.elements["barriers"] = tm.place_barriers(m, spec.get("barriers", {}), m.elements["pit_lane"], provenance)
    env = spec.get("environment", {})
    m.elements["marshal_posts"] = tm.place_marshal_posts(m, float(env.get("marshal_post_spacing_m", 400.0)), provenance)
    m.elements["signs"] = tm.place_braking_boards(m, v_kph, provenance) if env.get("braking_boards", True) else []
    return v_kph, facts


def drape(m, hf):
    """Barriers, posts and boards stand on the ground."""
    for b in m.elements["barriers"]:
        p = np.array(b["points"])
        p[:, 2] = hf.sample(p[:, 0], p[:, 1])
        b["points"] = [[round(float(a), 3) for a in r] for r in p]
    for lst in (m.elements["marshal_posts"], m.elements["signs"]):
        for e in lst:
            x, y = e["position"][:2]
            e["position"][2] = round(float(hf.sample(x, y)), 3)


def from_spec(r):
    """Resolved spec -> (model, heightfield, facts)."""
    q = r["quality"]
    cl = layout.centreline(r, q["model_ds_m"])
    s = np.arange(cl["n"]) * (cl["length"] / cl["n"])
    seed = int(r.get("seed", 1))
    z = layout.elevation(r, s, cl["length"], cl["main_mask"], seed)
    bank = layout.banking(r, s, cl["length"], cl["kappa"], cl["corners"])
    hl, hr = layout.widths(r, s, cl["length"], cl["kappa"], cl["corners"], cl["main_mask"])
    t = r["track"]
    info = {"id": t["id"], "name": t["name"], "kind": "fictional", "fictional": True, "category": t.get("category"),
            "vehicle_classes": t.get("vehicle_classes", []), "country": t.get("country", "--"), "location": t.get("location"),
            "time_zone": t.get("time_zone", "UTC"), "direction": cl["direction"], "layout": "Full circuit", "notes": t.get("notes", ""),
            "spec_hash": r["spec_hash"]}
    m = tm.TrackModel(info, cl["x"], cl["y"], z, bank, hl, hr)
    m.elements["corners"] = [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in c.items()} for c in cl["corners"]]
    # The main straight: from the last corner's end round to the first
    # corner's start.
    main_start = (cl["length"] - cl["s_line_from_main_start"]) % cl["length"]
    main_span = (main_start, cl["main_straight_m"])
    v_kph, facts = place_facilities(m, r, "procedural", main_span)
    hf = terr.generate(m, r, q["terrain_cell_m"])
    # Nothing below z = 0 (docs/CONVENTIONS.md): lift track and ground
    # together so the lowest ground is at 0.
    shift = -float(hf.z.min())
    hf.z += shift
    terr.fade_rim(hf)
    m.z = m.z + shift
    m.derive()
    _shift_elements(m, shift)
    drape(m, hf)
    rng = np.random.default_rng(seed * 4099 + 7)
    m.scenery = environment.place(m, r, hf, rng)
    m.provenance = {
        "layout": {"class": "procedural", "how": "clothoid/arc corners from the spec, straights solved to close the lap",
                   "uncertainty_m": 0.0},
        "elevation": {"class": "procedural", "how": "periodic relief and spec features within the grade limit"},
        "banking": {"class": "procedural", "how": "spec bank per corner, ramped with the clothoids; crossfall on straights"},
        "width": {"class": "procedural", "how": "spec width, widened at hairpins and the grid"},
        "kerbs": {"class": "procedural", "how": "apex-sim's curvature rule (kerb_radius)"},
        "runoff": {"class": "procedural", "how": "kinematic entry speed per corner"},
        "barriers": {"class": "procedural", "how": "beyond verge and run-off, clipped clear of other track parts"},
        "pit_lane": {"class": "procedural", "how": "beside the main straight"},
        "terrain": {"class": "procedural", "how": "road plane blended into fractal relief"},
        "scenery": {"class": "procedural", "how": "rules: pits, paddock, grandstands, forest mask"},
        "surface_microgeometry": {"class": "none", "how": "no measured roughness; a roughness amplitude is metadata for the engine"},
    }
    m.sources = [{"id": "spec", "kind": "design spec", "license": "original", "note": "fictional circuit, no third-party data"}]
    facts["layout_attempts"] = len(cl["attempts"])
    facts["attempts"] = cl["attempts"]
    facts["terrain_shift_m"] = round(shift, 3)
    return m, hf, facts


def _shift_elements(m, dz):
    def bump(p):
        if isinstance(p, list) and len(p) >= 3 and all(isinstance(v, (int, float)) for v in p[:3]):
            p[2] = round(p[2] + dz, 3)

    e = m.elements
    if e.get("pit_lane"):
        for p in e["pit_lane"]["points"]:
            bump(p)
        for p in e["pit_lane"]["pit_wall"]:
            bump(p)
        for b in e["pit_lane"]["boxes"]:
            bump(b["position"])
    for g in e["grid"].get("slots", []):
        bump(g["position"])
    for ln in e["timing"].get("lines", []) + ([e["timing"]["speed_trap"]] if e["timing"].get("speed_trap") else []):
        bump(ln["from"])
        bump(ln["to"])
    for b in e["barriers"]:
        for p in b["points"]:
            bump(p)
    for lst in (e["marshal_posts"], e["signs"]):
        for x in lst:
            bump(x["position"])
