"""The drivable surface as a structured grid, and its binary file.

One evaluator gives the surface at any sampling: the physics surface
calls it fine (physics_ds_m along, physics_lateral_m across the asphalt);
the visual road calls it coarse. The visual levels of detail never touch
the physics surface.

Cross-section, right to left (t: lateral offset, + left): verge or
run-off | kerb band | asphalt | kerb band | verge or run-off. The road
plane is banked about the centreline; the asphalt can carry a crown; a
kerb rises KERB_HEIGHT over KERB_RAMP from the asphalt edge and fades in
over KERB_END_RAMP at its ends; grass sits GRASS_DROP below the plane,
gravel GRAVEL_DROP, paved run-off flush, each blended in (no step a tyre
could catch). The outermost samples meet the terrain exactly. Kerb ridges
(KERB_RIDGE every KERB_RIDGE_LENGTH) are baked only when the sampling
resolves them (ds <= ridge length / 4); otherwise they are parametric
in the header, for the engine to add.

File (`.apxsurf`, little-endian): b"APXSURF1", u32 header length, the
header (UTF-8 JSON, space-padded to 8 bytes), then per section: s
(f64 x n), positions (f64 x n x m x 3, metres in the track frame),
materials (u8 per cell, rows along the lap: n rows when closed, n - 1
when open, m - 1 per row; codes in tgen.materials), each padded to 8.
"""

import hashlib
import json
import struct

import numpy as np

from . import materials as mats, model as tm

MAGIC = b"APXSURF1"


def _columns(m, sq, lat_step, kerb_step, verge_step):
    """Lateral offsets (n, cols) and band labels per column."""
    hl = np.interp(sq, m.s, m.hw_left, period=m.length)
    hr = np.interp(sq, m.s, m.hw_right, period=m.length)
    kl = tm.kerb_width(m, "left", sq)
    kr = tm.kerb_width(m, "right", sq)
    dl, matl = tm.runoff_depth(m, "left", sq)
    dr, matr = tm.runoff_depth(m, "right", sq)
    vl = np.maximum(tm.VERGE_FLAT, dl)
    vr = np.maximum(tm.VERGE_FLAT, dr)
    n_a = int(np.ceil(np.max(hl + hr - 2 * tm.LINE_WIDTH) / lat_step)) + 1
    n_k = max(2, int(np.ceil(np.max(np.maximum(kl, kr)) / kerb_step)))
    n_v = max(2, int(np.ceil(np.max(np.maximum(vl, vr)) / verge_step)))
    cols, band = [], []

    def lin(a, b, k, lab, endpoint):
        u = np.linspace(0, 1, k + 1)
        if not endpoint:
            u = u[:-1]
        for x in u:
            cols.append(a + (b - a) * x)
            band.append(lab)

    # Right verge (outer edge first), right kerb, asphalt with edge lines,
    # left kerb, left verge.
    lin(-(hr + kr + vr), -(hr + kr), n_v, "verge_r", False)
    lin(-(hr + kr), -hr, n_k, "kerb_r", False)
    lin(-hr, -hr + tm.LINE_WIDTH, 1, "line_r", False)
    lin(-hr + tm.LINE_WIDTH, hl - tm.LINE_WIDTH, n_a, "asphalt", False)
    lin(hl - tm.LINE_WIDTH, hl, 1, "line_l", False)
    lin(hl, hl + kl, n_k, "kerb_l", False)
    lin(hl + kl, hl + kl + vl, n_v, "verge_l", True)
    T = np.stack(cols, axis=1)
    return T, band, {"hl": hl, "hr": hr, "kl": kl, "kr": kr, "vl": vl, "vr": vr, "dl": dl, "dr": dr, "matl": matl, "matr": matr}


def _runoff_height(m, side, sq):
    """0 at a zone's ends .. 1 from RUNOFF_END_RAMP in."""
    h = np.zeros(len(sq))
    for z in m.elements["runoff"]:
        if z["side"] not in (side, "both"):
            continue
        span = m.sdist(z["from"], z["to"])
        u = m.sdist(z["from"], sq)
        inside = u <= span
        h = np.maximum(h, np.where(inside, np.clip(np.minimum(u, span - u) / tm.RUNOFF_END_RAMP, 0, 1), 0))
    return h


def evaluate(m, sq, lat_step, kerb_step=None, verge_step=None, hf=None, bake_ridges=None):
    """Surface at stations sq: positions (n, cols, 3), cell materials
    (n, cols-1) as codes (rows i span station i to i+1), and facts."""
    sq = np.asarray(sq, dtype=float) % m.length
    kerb_step = kerb_step or min(lat_step, 0.25)
    verge_step = verge_step or max(4 * lat_step, 2.0)
    T, band, w = _columns(m, sq, lat_step, kerb_step, verge_step)
    c, left, _, kap, v = m.frame_at(sq)
    bank = v["bank"]
    # No folds: inside a tight bend, the offsets stop short of the centre
    # of curvature.
    limit = 0.92 / np.maximum(np.abs(kap), 1e-9)
    inner = np.sign(kap)[:, None] * T > 0
    folded = inner & (np.abs(T) > limit[:, None])
    T = np.where(folded, np.sign(T) * limit[:, None], T)
    cb, sb = np.cos(bank)[:, None], np.sin(bank)[:, None]
    P = c[:, None, :] + left[:, None, :] * (T * cb)[..., None]
    P[..., 2] += T * sb
    dz = np.zeros_like(T)
    crown = float(m.settings.get("crown_pct", 0.0)) / 100.0
    tmid = ((w["hl"] - w["hr"]) / 2)[:, None]
    lab = np.array(band)
    asp = np.isin(lab, ["asphalt", "line_l", "line_r"])[None, :]
    if crown > 0:
        dz += np.where(asp, -crown * (np.sqrt((T - tmid) ** 2 + 0.25) - 0.5), 0.0)
    ridges = bake_ridges if bake_ridges is not None else (np.median(np.diff(sq)) <= tm.KERB_RIDGE_LENGTH / 4 if len(sq) > 1 else False)
    codes = np.zeros((len(sq), T.shape[1]), dtype=np.uint8)  # per column, cells take the left column's
    for side, sg in (("left", 1.0), ("right", -1.0)):
        hw = w["hl"] if side == "left" else w["hr"]
        kw = w["kl"] if side == "left" else w["kr"]
        km = tm.kerb_mask(m, side, sq)
        rh = _runoff_height(m, side, sq)
        depth = w["dl"] if side == "left" else w["dr"]
        rmat = w["matl"] if side == "left" else w["matr"]
        kcol = lab == ("kerb_l" if side == "left" else "kerb_r")
        vcol = lab == ("verge_l" if side == "left" else "verge_r")
        u = sg * T - hw[:, None]  # distance out from the asphalt edge
        kerb_z = tm.KERB_HEIGHT * np.clip(u / tm.KERB_RAMP, 0, 1) ** 2 * (3 - 2 * np.clip(u / tm.KERB_RAMP, 0, 1))
        if ridges:
            kerb_z = kerb_z + tm.KERB_RIDGE * np.sin(2 * np.pi * sq / tm.KERB_RIDGE_LENGTH)[:, None] * np.clip(u / tm.KERB_RAMP, 0, 1)
        grass_z = -tm.GRASS_DROP * np.clip(u / 0.3, 0, 1)
        dz = np.where(kcol[None, :], km[:, None] * kerb_z + (1 - km[:, None]) * grass_z, dz)
        uv = u - kw[:, None]  # out from the kerb band's outer edge
        is_gravel = (rmat == "gravel")[:, None]
        is_paved = (rmat == "runoff_asphalt")[:, None]
        in_zone = (uv <= depth[:, None] + 1e-6) & (depth[:, None] > 0)
        drop = np.where(in_zone & is_gravel, tm.GRAVEL_DROP, np.where(in_zone & is_paved, 0.0, tm.GRASS_DROP))
        drop = tm.GRASS_DROP + (drop - tm.GRASS_DROP) * rh[:, None]
        # The last metre of the band returns to the grass level, where the
        # terrain takes over (no step at the surface's outer edge).
        vmax = (w["vl"] if side == "left" else w["vr"])[:, None]
        back = np.clip((uv - (vmax - 1.0)) / 1.0, 0, 1)
        drop = drop * (1 - back) + tm.GRASS_DROP * back
        edge = km[:, None] * tm.KERB_HEIGHT + (1 - km[:, None]) * (-tm.GRASS_DROP)
        ramp = np.clip(uv / 0.5, 0, 1)
        verge_z = edge * (1 - ramp) - drop * ramp
        dz = np.where(vcol[None, :], verge_z, dz)
        # Materials by column.
        codes[:, kcol] = np.where(km[:, None] > 0.5, mats.MATERIALS["kerb"]["code"], mats.MATERIALS["grass"]["code"])
        zone_code = np.where(is_gravel, mats.MATERIALS["gravel"]["code"],
                             np.where(is_paved, mats.MATERIALS["runoff_asphalt"]["code"], mats.MATERIALS["grass"]["code"]))
        codes[:, vcol] = np.where(in_zone[:, vcol] & (rh[:, None] > 0.5), zone_code, mats.MATERIALS["grass"]["code"])
    codes[:, np.isin(lab, ["asphalt"])] = mats.MATERIALS["asphalt"]["code"]
    codes[:, np.isin(lab, ["line_l", "line_r"])] = mats.MATERIALS["line_paint"]["code"]
    P[..., 2] += dz
    # Each column starts its band's interval towards +t: cell j (between
    # columns j and j + 1) is column j's material.
    cells = codes[:, :-1].copy()
    mid = T.shape[1] // 2
    ai = int(np.nonzero(lab == "asphalt")[0][0])
    # Start/finish line painted across the asphalt, 1 m wide.
    on_line = (np.minimum(sq, m.length - sq) <= 0.5)
    cells[on_line[:, None] & np.isin(lab[:-1], ["asphalt", "line_l", "line_r"])[None, :]] = mats.MATERIALS["line_paint"]["code"]
    facts = {"stations": len(sq), "columns": int(T.shape[1]), "folded_samples": int(folded.sum()), "ridges_baked": bool(ridges),
             "bands": band, "asphalt_column": ai, "centre_column": mid}
    return P, cells, facts


def pit_surface(m, lat_step, hf=None):
    """The pit lane as an open strip: level across, its width per point."""
    pit = m.elements.get("pit_lane")
    if not pit:
        return None
    pts = np.array(pit["points"])
    d = np.diff(pts[:, :2], axis=0)
    hd = np.arctan2(d[:, 1], d[:, 0])
    hd = np.concatenate([hd[:1], 0.5 * (hd[1:] + hd[:-1]), hd[-1:]])
    left = np.column_stack([-np.sin(hd), np.cos(hd)])
    k = int(np.ceil(pts[:, 3].max() / lat_step)) + 1
    u = np.linspace(-0.5, 0.5, k)
    P = np.empty((len(pts), k, 3))
    P[..., :2] = pts[:, None, :2] + left[:, None, :] * (u[None, :] * pts[:, 3:4])[..., None]
    P[..., 2] = pts[:, 2:3]
    cells = np.full((len(pts) - 1, k - 1), mats.MATERIALS["pit_asphalt"]["code"], dtype=np.uint8)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(d, axis=1))])
    return s, P, cells


def build(m, ds, lat_step, hf=None):
    n = max(8, int(round(m.length / ds)))
    sq = np.arange(n) * (m.length / n)
    P, cells, facts = evaluate(m, sq, lat_step, hf=hf)
    sections = [{"name": "lap", "closed": True, "s": sq, "positions": P, "materials": cells, "facts": facts}]
    pit = pit_surface(m, lat_step, hf)
    if pit:
        s, PP, cc = pit
        sections.append({"name": "pit_lane", "closed": False, "s": s, "positions": PP, "materials": cc,
                         "facts": {"stations": len(s), "columns": PP.shape[1]}})
    return sections


def write(path, m, sections, settings):
    blobs, descr = [], []
    off = 0
    for sec in sections:
        parts = [np.ascontiguousarray(sec["s"], dtype="<f8").tobytes(), np.ascontiguousarray(sec["positions"], dtype="<f8").tobytes(),
                 np.ascontiguousarray(sec["materials"], dtype=np.uint8).tobytes()]
        d = {"name": sec["name"], "closed": sec["closed"], "stations": int(sec["positions"].shape[0]), "columns": int(sec["positions"].shape[1]),
             "bands": sec["facts"].get("bands")}
        for name, b in zip(("s", "positions", "materials"), parts):
            pad = (-len(b)) % 8
            d[name] = {"offset": off, "bytes": len(b)}
            blobs.append(b + b"\0" * pad)
            off += len(b) + pad
        descr.append(d)
    payload = b"".join(blobs)
    header = {
        "format": "apex-sim physics surface", "version": 1, "track": m.info.get("id"), "units": "m",
        "frame": m.frame, "length_m": m.length, "sections": descr,
        "materials": {k: v["code"] for k, v in mats.MATERIALS.items()},
        "kerb": {"height_m": tm.KERB_HEIGHT, "ramp_m": tm.KERB_RAMP, "end_ramp_m": tm.KERB_END_RAMP,
                 "ridge_amplitude_m": tm.KERB_RIDGE, "ridge_wavelength_m": tm.KERB_RIDGE_LENGTH,
                 "ridges": "baked" if sections[0]["facts"].get("ridges_baked") else "parametric: add amplitude * sin(2 pi s / wavelength) across the kerb top"},
        "roughness": {"amplitude_m": m.settings.get("roughness_m"), "baked": False,
                      "note": "no measured microtexture: synthesise roughness from this amplitude per material roughness_scale"},
        "settings": settings, "payload_sha256": hashlib.sha256(payload).hexdigest(),
        "provenance": {k: v.get("class") for k, v in m.provenance.items()},
    }
    hb = json.dumps(header).encode()
    hb += b" " * ((-len(hb) - 12) % 8)
    with open(path, "wb") as f:
        f.write(MAGIC + struct.pack("<I", len(hb)) + hb + payload)
    return header


def read(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != MAGIC:
        raise ValueError(f"{path}: not an APXSURF1 file")
    (hl,) = struct.unpack_from("<I", data, 8)
    header = json.loads(data[12:12 + hl].decode())
    base = 12 + hl
    payload = data[base:]
    if hashlib.sha256(payload).hexdigest() != header["payload_sha256"]:
        raise ValueError(f"{path}: payload checksum mismatch")
    out = []
    for d in header["sections"]:
        n, c = d["stations"], d["columns"]
        s = np.frombuffer(payload, "<f8", n, d["s"]["offset"])
        P = np.frombuffer(payload, "<f8", n * c * 3, d["positions"]["offset"]).reshape(n, c, 3)
        rows = n if d["closed"] else n - 1
        M = np.frombuffer(payload, np.uint8, rows * (c - 1), d["materials"]["offset"]).reshape(rows, c - 1)
        out.append({"name": d["name"], "closed": d["closed"], "s": s, "positions": P, "materials": M})
    return header, out
