"""apex-sim's own track files from the canonical model: `<id>.toml`
(crates/track TrackDefinition), `<id>.height` (int16 centimetres) and
`<id>.scenery.toml` (crates/track scenery::SceneryFile).

The sim rebuilds its surfaces from these (a centripetal Catmull-Rom
through the points, its own kerbs from kerb_radius, verges, run-off), so
the export also measures how far that spline strays from the package's
centreline. apex-sim's track file has no crown and one symmetric width
per point: an asymmetric road is exported about its middle, and a crown
is reported as dropped.
"""

import json
import os

import numpy as np

from . import geom, model as tm


def _points(m, spacing):
    n = max(8, int(round(m.length / spacing)))
    sq = np.arange(n) * (m.length / n)
    v = m.at(sq)
    c, left, _, _, _ = m.frame_at(sq)
    shift = (v["hw_left"] - v["hw_right"]) / 2
    x = v["x"] + left[:, 0] * shift
    y = v["y"] + left[:, 1] * shift
    z = v["z"] + shift * np.sin(v["bank"])
    width = v["hw_left"] + v["hw_right"]
    return np.column_stack([x, y, z, np.degrees(v["bank"]), width])


def spline_deviation(m, pts):
    """Plan and height distance from the sim's spline (through pts) to the
    package's centreline."""
    dense, length = geom.catmull_rom_closed(pts[:, :3], 1.0)
    idx, ref = m.coarse(1.0)
    d, j, _ = geom.point_segment_distance(dense[:, :2], ref[:, :2], np.roll(ref[:, :2], -1, axis=0))
    zr = ref[j, 2]
    return {"sim_length_m": round(float(length), 3), "length_diff_m": round(float(length - m.length), 3),
            "plan_max_m": round(float(d.max()), 4), "plan_mean_m": round(float(d.mean()), 4),
            "height_max_m": round(float(np.max(np.abs(dense[:, 2] - zr))), 4)}


def write(m, hf, outdir, notes=None, spacing=None):
    os.makedirs(outdir, exist_ok=True)
    tid = m.info["id"]
    min_r = 1.0 / max(np.max(np.abs(m.kappa)), 1e-6)
    spacing = spacing or (2.0 if min_r < 60 else 4.0)
    pts = _points(m, spacing)
    dev = spline_deviation(m, pts)
    st = m.settings
    lines = [f"# {m.info.get('name')}: written by track-asset-generator from its canonical package (track.json)."]
    for n in (notes or []):
        lines.append(f"# {n}" if n else "#")
    lines += ["# Frame: x east, y north, z up [m]; s = 0 on the start/finish line (the first point).",
              f"# Points: [x, y, z, bank_deg, width], every {spacing:g} m. Edit the spec or package and re-export, not this file.", ""]
    widths = pts[:, 4]
    lines.append(f"name = {json.dumps(m.info.get('name', tid))}")
    lines.append(f"width = {float(np.median(widths)):.2f}")
    lines.append(f"kerb_width = {st.get('kerb_width_m', 1.2):.2f}")
    lines.append(f"verge_width = {max(3.5, st.get('verge_width_m', 14.0)):.1f}")
    lines.append(f"kerb_radius = {st.get('kerb_radius_m', 130.0):.1f}")
    lines.append(f"roughness = {st.get('roughness_m', 0.0015):.4f}")
    gs = m.elements.get("grid", {}).get("slots", [])
    if gs:
        lines.append(f"grid_offset = {m.length - gs[0]['s']:.1f}")
    secs = m.elements.get("timing", {}).get("sectors_m", [])
    if len(secs) == 2:
        lines.append(f"sectors = [{secs[0]:.1f}, {secs[1]:.1f}]")
    lines += ["", "points = ["]
    lines += [f"    [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}, {p[3]:.3f}, {p[4]:.3f}]," for p in pts]
    lines += ["]", "", "[surface]", f"line_grip = {st.get('line_grip', 0.9):.2f}", "wetness = 0.0", ""]
    height_name = f"{tid}.height"
    hz = np.round(hf.z / 0.01)
    if hz.min() < -32768 or hz.max() > 32767:
        raise ValueError(f"terrain {hf.z.min():.1f} .. {hf.z.max():.1f} m does not fit int16 centimetres")
    hz.astype("<i2").tofile(os.path.join(outdir, height_name))
    lines += ["# Ground: the package's terrain heightfield, int16 centimetres.", "[heightmap]", f'file = "{height_name}"',
              f"origin = [{hf.origin[0]:.2f}, {hf.origin[1]:.2f}]", f"cell = {hf.cell:g}", f"cols = {hf.cols}", f"rows = {hf.rows}",
              "scale = 0.01", ""]
    pit = m.elements.get("pit_lane")
    if pit:
        lines += [f"# The pit lane ({pit['provenance']}): entry to exit; first and last cross-sections on the lap's asphalt.",
                  "[pit_lane]", f"width = {pit['width_m']:.2f}", "points = ["]
        lines += [f"    [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}, {p[3]:.3f}]," for p in pit["points"]]
        lines += ["]", ""]
    L = dev["sim_length_m"]
    for z in m.elements.get("runoff", []):
        f, t = z["from"] % L, z["to"] % L
        lines += [f"# Run-off ({z.get('provenance')}){' at ' + z['corner'] if z.get('corner') else ''}", "[[runoff]]",
                  f'surface = "{z["surface"]}"', f'side = "{z["side"]}"', f"from = {f:.1f}", f"to = {t:.1f}",
                  f"depth = {min(200.0, max(1.0, z['depth'])):.1f}", ""]
    path = os.path.join(outdir, f"{tid}.toml")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(lines))
    sc_path = write_scenery(m, outdir, notes)
    dropped = []
    if st.get("crown_pct", 0) > 0:
        dropped.append(f"crown {st['crown_pct']}% (the sim's track file has none)")
    if np.max(np.abs(m.hw_left - m.hw_right)) > 0.05:
        dropped.append("asymmetric widths: exported about the road's middle")
    return {"track_file": path, "heightmap": os.path.join(outdir, height_name), "scenery_file": sc_path, "points": len(pts),
            "spacing_m": spacing, "spline": dev, "dropped": dropped}


def write_scenery(m, outdir, notes=None):
    tid = m.info["id"]
    sc = m.scenery
    lines = [f"# Scenery for {m.info.get('name')}: written by track-asset-generator.",
             "# Frame: the track file's. Provenance per item in the package (track.json)."]
    for n in (notes or []):
        lines.append(f"# {n}" if n else "#")
    lines += ["", "# Trees: [x, y, height, crown radius] [m]."]
    lines.append("trees = [")
    lines += [f"    [{t[0]:.1f}, {t[1]:.1f}, {t[3]:.1f}, {t[4]:.1f}]," for t in sc.get("trees", [])]
    lines += ["]", ""]
    pit = m.elements.get("pit_lane")
    lines += ["[trackside]", f'pit_side = "{pit["side"]}"' if pit else "# no pit lane", "pits = true",
              f"grandstand = {'false' if sc.get('grandstands') else 'true'}",
              f"barriers = {'false' if m.elements.get('barriers') else 'true'}",
              f"woods = {'false' if sc.get('trees') else 'true'}", ""]
    for b in m.elements.get("barriers", []):
        pts = ", ".join(f"[{p[0]:.2f}, {p[1]:.2f}]" for p in b["points"])
        lines += [f"# {b['id']} ({b['side']}, {b['provenance']})", "[[barrier]]", f'kind = "{b["kind"]}"', f"points = [{pts}]", ""]
    for b in sc.get("buildings", []) + sc.get("grandstands", []):
        fp = ", ".join(f"[{p[0]:.2f}, {p[1]:.2f}]" for p in b["footprint"])
        kind = "grandstand" if b["id"].startswith("grandstand") else "block"
        lines += [f"# {b['id']} ({b.get('provenance')})", "[[building]]", f'kind = "{kind}"', f"height = {b['height_m']:.1f}",
                  f"footprint = [{fp}]", ""]
    path = os.path.join(outdir, f"{tid}.scenery.toml")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(lines))
    return path


def library_entry(m, rel_file, robot_lap=None):
    loc = m.info.get("location") or [0.0, 0.0]
    lines = ["[[track]]", f'id = "{m.info["id"]}"', f'file = "{rel_file}"', f'name = "{m.info.get("name")}"',
             f'layout = "{m.info.get("layout", "Full circuit")}"', f"length_m = {int(round(m.length))}",
             f'country = "{m.info.get("country", "--")}"', f"location = [{loc[0]:.5f}, {loc[1]:.5f}]",
             f"true_north_deg = {m.info.get('true_north_deg', 0.0):.2f}", f'time_zone = "{m.info.get("time_zone", "UTC")}"',
             f'credits = "{m.info.get("credits", "Original layout made with track-asset-generator")}"',
             f'licence = "{m.info.get("licence", "Original apex-sim data, no third-party sources")}"']
    if robot_lap:
        lines.append(f"robot_lap = [{robot_lap[0]:.2f}, {robot_lap[1]:.2f}]")
    return "\n".join(lines) + "\n"
