"""Compare a package with a reference, and the render-evaluate-repair loop.

References:
- a polyline: JSON `{"frame": "track", "points": [[x, y], ...]}` (or a
  bare list), GeoJSON LineStrings in WGS84, or Overpass JSON ways (the
  last two need the package's geographic frame, which reconstructions
  have);
- a plan image (PNG, or JPEG through OpenImageIO): the track drawn darker
  than its background, as circuit maps are.

`compare` measures, deterministically: for polylines, the distance from
every centreline sample to the reference (mean, p95, max, where); for
images, the layout's road mask aligned to the image's track mask by a
similarity transform (scale fitted unless --scale gives metres per
pixel), then the mean distance between the two in metres and their
overlap (IoU). An image is evidence of shape, never of measurements.

`refine` repairs a layout against a polyline reference: each iteration
moves the centreline sideways toward the reference (the move smoothed
over 10 m and capped, so no kink is introduced), re-places what depends
on the centreline (kerbs, run-off, barriers...), re-checks the geometry,
and keeps the step only if the deviation falls and no new check fails.
Every iteration is recorded in refine/iterations.json with its plan mask
image. Image references are compared, not repaired.
"""

import json
import os

import numpy as np

from . import assemble, geom, model as tm, pipeline, png, raster, render, reconstruct, validate


def load_polyline(path, m):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    segs = []
    geo = m.frame.get("geo")

    def to_track(lonlat):
        if not geo:
            raise ValueError("a WGS84 reference needs a georeferenced package (a reconstruction); give track-frame points instead")
        a = np.asarray(lonlat, dtype=float)
        E, N = reconstruct.grid_xy(geo, a[:, 1], a[:, 0])
        return np.column_stack([E - geo["easting"], N - geo["northing"]])

    if isinstance(d, list):
        lines = [np.asarray(d, dtype=float)[:, :2]]
    elif "points" in d:
        p = np.asarray(d["points"], dtype=float)[:, :2]
        lines = [p if d.get("frame", "track") == "track" else to_track(p)]
    elif d.get("type") in ("FeatureCollection", "Feature", "LineString", "MultiLineString"):
        feats = d.get("features", [d])
        lines = []
        for f in feats:
            g = f.get("geometry", f)
            if g["type"] == "LineString":
                lines.append(to_track(g["coordinates"]))
            elif g["type"] == "MultiLineString":
                lines += [to_track(c) for c in g["coordinates"]]
    elif "elements" in d:
        import re
        lines = []
        for e in d["elements"]:
            if e.get("type") == "way" and "geometry" in e and not re.search(r"pit|kart|moto", e.get("tags", {}).get("name", ""), re.I):
                lines.append(to_track([[p["lon"], p["lat"]] for p in e["geometry"]]))
    else:
        raise ValueError(f"{path}: not a polyline, GeoJSON or Overpass file")
    for ln in lines:
        if len(ln) >= 2:
            segs.append((ln[:-1], ln[1:]))
    A = np.concatenate([a for a, _ in segs])
    B = np.concatenate([b for _, b in segs])
    return A, B


def deviation(m, A, B):
    P = m.xyz()[:, :2]
    d, j, u = geom.point_segment_distance(P, A, B)
    Q = A[j] + (B[j] - A[j]) * u[:, None]
    signed = np.sum((Q - P) * m.left[:, :2], axis=1)
    return d, signed


def stats(d, m):
    i = int(np.argmax(d))
    return {"mean_m": round(float(d.mean()), 3), "p95_m": round(float(np.percentile(d, 95)), 3), "max_m": round(float(d.max()), 3),
            "max_at_s": round(float(m.s[i]), 1)}


def _otsu(g):
    hist, edges = np.histogram(g, 256, (0, 1))
    w = np.cumsum(hist)
    mu = np.cumsum(hist * np.arange(256))
    tot = w[-1]
    with np.errstate(divide="ignore", invalid="ignore"):
        between = (mu[-1] * w / tot - mu) ** 2 / (w * (tot - w))
    # Threshold above the last bin of the dark class.
    return edges[int(np.nanargmax(between)) + 1]


def _umeyama(src, dst, with_scale=True):
    ms, md = src.mean(0), dst.mean(0)
    s, d = src - ms, dst - md
    U, S, Vt = np.linalg.svd(d.T @ s / len(src))
    D = np.eye(2)
    if np.linalg.det(U @ Vt) < 0:
        D[1, 1] = -1
    R = U @ D @ Vt
    c = (np.trace(np.diag(S) @ D) / np.mean(np.sum(s * s, 1))) if with_scale else 1.0
    return c, R, md - c * R @ ms


def compare_image(m, hf, path, scale=None, tolerance=2.0, out_png=None):
    img = png.read(path).astype(float) / 255.0
    rgb = img[..., :3] if img.shape[2] >= 3 else np.repeat(img, 3, -1)
    lum = rgb @ np.array([0.299, 0.587, 0.114])
    if img.shape[2] == 4 and img[..., 3].min() < 0.5:
        mask = img[..., 3] > 0.5
    else:
        mask = lum < _otsu(lum)
        if mask.mean() > 0.5:
            mask = ~mask
    ry, rx = np.nonzero(mask)
    if len(rx) < 50:
        raise ValueError(f"{path}: no track found in the image (expected a track drawn darker than its background)")
    ref = np.column_stack([rx + 0.5, -(ry + 0.5)])  # y up
    ours_mask, sc, corner = render.road_mask(m, hf, 1200)
    oy, ox = np.nonzero(ours_mask)
    ours = np.column_stack([corner[0] + (ox + 0.5) / sc, corner[1] - (oy + 0.5) / sc])
    rng = np.random.default_rng(0)
    R_ = ref[rng.choice(len(ref), min(4000, len(ref)), replace=False)]
    O_ = ours[rng.choice(len(ours), min(4000, len(ours)), replace=False)]
    best = None
    # Initial guesses: centroids, size ratio, rotations in 30 degree steps.
    s0 = scale or np.sqrt(np.var(O_, 0).sum() / np.var(R_, 0).sum())
    for ang in np.radians(np.arange(0, 360, 30)):
        c, R = s0, np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        t = O_.mean(0) - c * R @ R_.mean(0)
        for _ in range(30):
            X = (c * (R @ R_.T)).T + t
            d, j = geom.nearest_points(X, O_)
            keep = d <= np.percentile(d, 90)
            if keep.sum() < 10:
                break
            c2, R2, t2 = _umeyama(R_[keep], O_[j[keep]], with_scale=scale is None)
            if not (np.isfinite(c2) and c2 > 0.05 * s0):
                break
            if scale:
                c2 = scale
                t2 = O_[j[keep]].mean(0) - c2 * R2 @ R_[keep].mean(0)
            c, R, t = c2, R2, t2
        X = (c * (R @ R_.T)).T + t
        d1, _ = geom.nearest_points(X, O_)
        d2, _ = geom.nearest_points(O_, X)
        cham = 0.5 * (d1.mean() + d2.mean())
        if best is None or cham < best[0]:
            best = (cham, c, R, t, d1, d2)
    cham, c, R, t, d1, d2 = best
    # Overlap on our grid.
    X = (c * (R @ ref.T)).T + t
    H, W = ours_mask.shape
    cx = ((X[:, 0] - corner[0]) * sc).astype(int)
    cy = ((corner[1] - X[:, 1]) * sc).astype(int)
    ok = (cx >= 0) & (cx < W) & (cy >= 0) & (cy < H)
    refm = np.zeros_like(ours_mask)
    refm[cy[ok], cx[ok]] = True
    # Dilate both by a couple of metres before the overlap (line maps
    # draw the track thicker or thinner than it is).
    k = max(1, int(round(2.0 * sc)))
    def dil(a):
        out = a.copy()
        for dy in range(-k, k + 1, max(1, k // 2)):
            for dx in range(-k, k + 1, max(1, k // 2)):
                out |= np.roll(np.roll(a, dy, 0), dx, 1)
        return out
    A_, B_ = dil(ours_mask), dil(refm)
    iou = float((A_ & B_).sum() / max((A_ | B_).sum(), 1))
    if out_png:
        vis = np.zeros((H, W, 3))
        vis[ours_mask] = [0.2, 0.6, 1.0]
        vis[refm] = [1.0, 0.4, 0.1]
        vis[ours_mask & refm] = [1, 1, 1]
        png.write(out_png, vis)
    res = {"reference": path, "kind": "image", "metres_per_pixel": round(float(c), 4), "scale_fitted": scale is None,
           "rotation_deg": round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 2), "mean_distance_m": round(float(cham), 3),
           "ref_to_layout_p95_m": round(float(np.percentile(d1, 95)), 2), "layout_to_ref_p95_m": round(float(np.percentile(d2, 95)), 2),
           "iou_dilated": round(iou, 3), "tolerance_m": tolerance, "ok": bool(cham <= tolerance),
           "note": "an image is evidence of shape, not of measurements: a fitted scale is only as good as the drawing"}
    if out_png:
        res["overlay"] = out_png
    return res


def compare(w, reference, scale=None, tolerance=2.0):
    m, hf = w.load()
    os.makedirs(w.p("refine"), exist_ok=True)
    if reference.lower().endswith((".png", ".jpg", ".jpeg", ".tif", ".tiff")):
        res = compare_image(m, hf, reference, scale, tolerance, w.p("refine", "compare_overlay.png"))
    else:
        A, B = load_polyline(reference, m)
        d, _ = deviation(m, A, B)
        st = stats(d, m)
        res = {"reference": reference, "kind": "polyline", **st, "tolerance_m": tolerance, "ok": st["p95_m"] <= tolerance,
               "criterion": "p95 distance <= tolerance"}
    with open(w.p("refine", "compare.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    res["workdir"] = w.dir
    return res


def _geometry_fails(m, spec):
    checks = validate.layout_checks(m, None) + validate.geometry_checks(m)
    return {c["id"] for c in checks if c["status"] == "fail"}, checks


def _plan_png(m, hf, A, B, path):
    mask, sc, corner = render.road_mask(m, hf, 900)
    vis = np.zeros(mask.shape + (3,))
    vis[mask] = [0.25, 0.55, 0.9]
    for a, b in zip(A, B):
        n = int(max(2, np.linalg.norm(b - a) * sc))
        t = np.linspace(0, 1, n)[:, None]
        q = a + (b - a) * t
        x = ((q[:, 0] - corner[0]) * sc).astype(int)
        y = ((corner[1] - q[:, 1]) * sc).astype(int)
        ok = (x >= 0) & (x < mask.shape[1]) & (y >= 0) & (y < mask.shape[0])
        vis[y[ok], x[ok]] = [1.0, 0.45, 0.1]
    png.write(path, vis)


def refine(w, reference, max_iter=6, tolerance=1.0, scale=None, gain=0.8, max_step=5.0):
    if reference.lower().endswith((".png", ".jpg", ".jpeg", ".tif", ".tiff")):
        res = compare(w, reference, scale, tolerance)
        res["repair"] = "none: image references are compared, not used to move geometry (they carry no measurements)"
        return res
    m, hf = w.load()
    spec = w.spec()
    A, B = load_polyline(reference, m)
    os.makedirs(w.p("refine"), exist_ok=True)
    d, sgn = deviation(m, A, B)
    base_fail, _ = _geometry_fails(m, spec)
    iters = [{"iteration": 0, **stats(d, m), "geometry_fails": sorted(base_fail), "action": "measured"}]
    _plan_png(m, hf, A, B, w.p("refine", "iter_00.png"))
    changed = False
    for k in range(1, max_iter + 1):
        st = stats(d, m)
        if st["p95_m"] <= tolerance and st["max_m"] <= 3 * tolerance:
            iters[-1]["converged"] = True
            break
        move = np.where(d > tolerance / 2, sgn, 0.0)
        move = np.clip(geom.cyclic_gauss(move, 10.0 / m.ds), -max_step, max_step) * gain
        cand = tm.TrackModel(m.info, m.x + m.left[:, 0] * move, m.y + m.left[:, 1] * move, m.z + move * np.sin(m.bank), m.bank, m.hw_left,
                             m.hw_right, m.settings)
        cand.frame, cand.sources, cand.provenance = m.frame, m.sources, m.provenance
        cand.elements["corners"] = m.elements.get("corners", [])
        fails, _ = _geometry_fails(cand, spec)
        d2, sgn2 = deviation(cand, A, B)
        st2 = stats(d2, cand)
        rec = {"iteration": k, **st2, "moved_max_m": round(float(np.abs(move).max()), 3), "geometry_fails": sorted(fails)}
        if fails - base_fail or st2["mean_m"] >= st["mean_m"]:
            rec["action"] = "rejected: " + ("new geometry failures " + ", ".join(sorted(fails - base_fail)) if fails - base_fail else "no improvement")
            iters.append(rec)
            break
        rec["action"] = "accepted"
        iters.append(rec)
        # Carry the elements that do not depend on the centreline.
        keep = {e: m.elements.get(e) for e in ("pit_lane",)}
        cand.scenery, cand.terrain = m.scenery, m.terrain
        m, d, sgn = cand, d2, sgn2
        changed = True
        _plan_png(m, hf, A, B, w.p("refine", f"iter_{k:02d}.png"))
        m.elements.update(keep)
    out = {"reference": reference, "iterations": iters, "tolerance_m": tolerance, "changed": changed}
    if changed:
        # Re-place what hangs off the centreline, then rebuild and revalidate.
        spec_like = spec if spec.get("surface") else {}
        pit = m.elements.get("pit_lane")
        assemble.place_facilities(m, dict(spec_like, pit_lane={"enabled": False}), m.provenance.get("kerbs", {}).get("class", "procedural"),
                                  main_span=None)
        m.elements["pit_lane"] = pit
        bars = [b for b in m.elements.get("barriers", []) if b.get("provenance") != "procedural"]
        if not bars:
            m.elements["barriers"] = tm.place_barriers(m, spec_like.get("barriers", {}), pit, "procedural")
        assemble.drape(m, hf)
        m.provenance["layout"] = dict(m.provenance.get("layout", {}), refined={"reference": reference, "iterations": len(iters) - 1,
                                                                               "final": stats(d, m)})
        pipeline.save_model(w, m, hf)
        q = spec.get("quality") or {}
        from . import spec as specmod
        qq = dict(specmod.QUALITY[q.get("preset", "standard")], **{kk: vv for kk, vv in q.items() if kk in specmod.QUALITY["standard"]})
        res = pipeline.build_package(w, spec, qq, force=True, skip_render=True)
        out["validation"] = res["validation"]
    final = stats(d, m)
    out["final"] = final
    out["ok"] = final["p95_m"] <= tolerance and final["max_m"] <= 3 * tolerance and out.get("validation", {}).get("ok", True)
    with open(w.p("refine", "iterations.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    out["workdir"] = w.dir
    return out
