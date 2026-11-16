"""Original circuit layouts from a spec: a closed, G2-continuous
centreline (straights, clothoid spirals and arcs), then its elevation,
banking and width profiles.

The plan shape is a sequence: the main straight (with the start/finish
line), then corner, straight, corner, ... back onto the main straight.
Corner angles are fixed by the spec (scaled so the lap turns exactly
once); the straight lengths are the unknowns. Closing the loop and
hitting the target length are three linear equations in those lengths,
so the layout is the bounded least-squares solution nearest the desired
straights (an active-set method). Layouts that close but bring two parts
of the track closer than `min_separation_m` are rejected and retried with
other straight lengths (and, with `order: free`, other corner orders).
Every attempt is recorded.
"""

import math

import numpy as np

from . import geom

# Corner types: angle range [deg], radius range [m]. A type fills in what
# a corner leaves out; the spec's values win.
CORNER_TYPES = {
    "hairpin": {"angle": (150, 185), "radius": (14, 28)},
    "tight": {"angle": (80, 120), "radius": (25, 45)},
    "medium": {"angle": (55, 100), "radius": (50, 95)},
    "fast": {"angle": (35, 80), "radius": (110, 260)},
    "kink": {"angle": (10, 25), "radius": (250, 600)},
    "carousel": {"angle": (200, 270), "radius": (40, 65)},
    "chicane": {"angle": (25, 45), "radius": (25, 45)},
    "esses": {"angle": (30, 60), "radius": (60, 120)},
}
MIX_WEIGHTS = {"hairpin": 0.12, "tight": 0.24, "medium": 0.28, "fast": 0.2, "kink": 0.06, "chicane": 0.1}
FINE = 0.05  # integration step inside corners [m]


class LayoutError(Exception):
    def __init__(self, msg, attempts=None):
        super().__init__(msg)
        self.attempts = attempts or []


def _corner_profile(angle, radius, spiral):
    """Curvature samples (FINE apart) of a corner turning `angle` [rad,
    + left] on `radius` with clothoids of length `spiral` each side."""
    k = math.copysign(1.0 / radius, angle)
    arc = abs(angle) * radius - spiral
    n_sp = max(1, int(round(spiral / FINE)))
    n_arc = max(0, int(round(arc / FINE)))
    ramp = (np.arange(n_sp) + 0.5) / n_sp
    kap = np.concatenate([ramp * k, np.full(n_arc, k), ramp[::-1] * k])
    # Scale so the integral is exactly the angle (rounding of counts).
    kap *= angle / (np.sum(kap) * FINE)
    return kap


def _integrate(kappa, ds, h0=0.0):
    """Heading and positions along a curvature profile from the origin."""
    h = h0 + np.concatenate([[0.0], np.cumsum(kappa * ds)])
    hm = 0.5 * (h[1:] + h[:-1])
    xy = np.concatenate([[[0.0, 0.0]], np.cumsum(np.stack([np.cos(hm), np.sin(hm)], axis=1) * ds, axis=0)])
    return h, xy


class Corner:
    def __init__(self, name, angle, radius, spiral, meta):
        self.name, self.angle, self.radius, self.meta = name, angle, radius, meta
        self.spiral = min(spiral, 0.9 * abs(angle) * radius)
        self.kappa = _corner_profile(angle, radius, self.spiral)
        self.length = len(self.kappa) * FINE
        h, xy = _integrate(self.kappa, FINE)
        self.local_xy = xy
        self.chord = xy[-1]


def _rng(seed):
    return np.random.default_rng(int(seed) & 0xFFFFFFFF)


def _expand(corners_spec, rng, min_straight):
    """Spec corners (with composites) -> primitive items: ('corner', Corner)
    and ('straight', desired, lo, hi, internal) in order, without the
    straights between top-level corners (added by the caller)."""
    groups = []
    for i, c in enumerate(corners_spec):
        typ = c.get("type", "medium")
        ref = CORNER_TYPES.get(typ, CORNER_TYPES["medium"])
        name = c.get("name") or f"T{i + 1}"
        sign = 1.0 if c.get("direction", "right") == "left" else -1.0

        def pick(key, rng_range):
            return float(c[key]) if key in c else float(rng.uniform(*rng_range))

        angle = math.radians(pick("angle_deg", ref["angle"]))
        radius = pick("radius_m", ref["radius"])
        spiral = float(c.get("spiral_m", min(120.0, max(6.0, 0.4 * angle * radius))))
        meta = {"type": typ, "bank_deg": c.get("bank_deg"), "widen_m": c.get("widen_m"),
                "fixed_angle": bool(c.get("fixed_angle", typ in ("chicane", "esses"))), "spec_index": i}
        items = []
        if typ == "chicane":
            gap = float(c.get("gap_m", 14.0))
            items.append(("corner", Corner(name + "a", sign * angle, radius, spiral, dict(meta, part=0))))
            items.append(("straight", gap, max(4.0, 0.5 * gap), 2.0 * gap, True))
            items.append(("corner", Corner(name + "b", -sign * angle, radius, spiral, dict(meta, part=1))))
        elif typ == "esses":
            n = int(c.get("count", 3))
            gap = float(c.get("gap_m", 20.0))
            for k in range(n):
                s = sign if k % 2 == 0 else -sign
                items.append(("corner", Corner(f"{name}{chr(97 + k)}", s * angle, radius, spiral, dict(meta, part=k))))
                if k < n - 1:
                    items.append(("straight", gap, 2.0, 3.0 * gap, True))
        else:
            items.append(("corner", Corner(name, sign * angle, radius, spiral, meta)))
        groups.append({"items": items, "after": c.get("straight_after_m"), "spec": c})
    return groups


def _normalise_angles(groups, total):
    """Scale the free corners turning the lap's way so the lap turns
    `total` [rad] in all. Returns the factor."""
    corners = [it[1] for g in groups for it in g["items"] if it[0] == "corner"]
    fixed = sum(c.angle for c in corners if c.meta["fixed_angle"])
    free = [c for c in corners if not c.meta["fixed_angle"]]
    with_dir = sum(c.angle for c in free if c.angle * total > 0)
    against = sum(c.angle for c in free if c.angle * total < 0)
    if abs(with_dir) < 1e-9:
        raise LayoutError("no corner turns the way the lap goes: add corners in the lap's direction")
    f = (total - fixed - against) / with_dir
    for c in free:
        if c.angle * total > 0:
            c.__init__(c.name, c.angle * f, c.radius, c.spiral * f, c.meta)
    return f


def random_corners(count, direction, rng):
    """A corner mix for a spec that gives only a corner count."""
    types = list(MIX_WEIGHTS)
    w = np.array([MIX_WEIGHTS[t] for t in types])
    out = []
    lap_dir = "right" if direction == "clockwise" else "left"
    other = "left" if lap_dir == "right" else "right"
    for _ in range(200):
        out = []
        net = 0.0
        for i in range(count):
            t = types[rng.choice(len(types), p=w / w.sum())]
            d = lap_dir if (t == "chicane" or rng.random() > 0.3) else other
            ref = CORNER_TYPES[t]
            c = {"name": f"T{i + 1}", "type": t, "direction": d,
                 "angle_deg": round(float(rng.uniform(*ref["angle"])), 1), "radius_m": round(float(rng.uniform(*ref["radius"])), 1)}
            out.append(c)
            if t != "chicane":
                net += c["angle_deg"] * (1 if d == lap_dir else -1)
        # Keep mixes that need little scaling to turn the lap once.
        if 360.0 / 1.25 <= net <= 360.0 / 0.8:
            return out
    return out


def _solve_lengths(U, C, target, D, lo, hi, wts):
    """min sum w (L - D)^2 s.t. U^T L = -C (closure), sum L = target,
    lo <= L <= hi. Active set on the bounds. Returns L or None."""
    m = len(D)
    A = np.vstack([U[:, 0], U[:, 1], np.ones(m)])
    b = np.array([-C[0], -C[1], target])
    fixed = np.full(m, np.nan)
    for _ in range(3 * m + 5):
        free = np.isnan(fixed)
        if free.sum() < 1:
            return None
        Af = A[:, free]
        bf = b - A[:, ~free] @ fixed[~free]
        Winv = 1.0 / wts[free]
        M = (Af * Winv) @ Af.T
        # Rank-deficient when straights are parallel (an oval): the
        # pseudo-inverse still gives the nearest solution, checked below.
        lam = np.linalg.pinv(M, rcond=1e-10) @ (bf - Af @ D[free])
        Lf = D[free] + Winv * (Af.T @ lam)
        L = fixed.copy()
        L[free] = Lf
        if np.max(np.abs(Af @ Lf - bf)) > 1e-6 * max(1.0, np.max(np.abs(b))):
            return None
        viol_lo = free & (L < lo - 1e-9)
        viol_hi = free & (L > hi + 1e-9)
        if not viol_lo.any() and not viol_hi.any():
            # Release bound variables whose multiplier says they would move
            # inward (keep it simple: accept; the bounds are soft limits).
            return L
        # Fix the worst violator(s) at their bound.
        excess = np.where(viol_lo, lo - L, 0.0) + np.where(viol_hi, L - hi, 0.0)
        j = int(np.argmax(excess))
        fixed[j] = lo[j] if viol_lo[j] else hi[j]
    return None


def plan(spec, rng=None):
    """Solve the plan shape. Returns a dict with dense xy (FINE-ish
    spacing), the analytic curvature per dense sample, the per-sample
    labels (which straight or corner), the corner list, and attempts."""
    lay = spec["layout"]
    seed = int(spec.get("seed", 1))
    rng = rng or _rng(seed)
    direction = lay.get("direction", "clockwise")
    total_turn = -2 * math.pi if direction == "clockwise" else 2 * math.pi
    corners_spec = lay.get("corners") or random_corners(int(lay.get("corner_count", 10)), direction, rng)
    order_free = lay.get("order", "fixed") == "free"
    target = float(lay["target_length_m"])
    min_straight = float(lay.get("min_straight_m", 25.0))
    main_min = float(lay.get("main_straight_min_m", 0.0))
    main_desired = max(float(lay.get("main_straight_m", 0.25 * target)), main_min)
    width = float(lay.get("width_m", 12.0))
    min_sep = float(lay.get("min_separation_m", width + 2 * float(spec.get("surface", {}).get("kerb_width_m", 1.2)) + 4.0))
    attempts = []
    max_attempts = int(lay.get("max_attempts", 400))
    base_order = list(range(len(corners_spec)))
    for attempt in range(max_attempts):
        arng = _rng(seed * 7919 + attempt)
        order = base_order[:]
        if order_free and attempt > 0:
            arng.shuffle(order)
        groups = _expand([corners_spec[i] for i in order], arng, min_straight)
        try:
            factor = _normalise_angles(groups, total_turn)
        except LayoutError as e:
            raise LayoutError(str(e), attempts)
        # Sequence: main straight, then each group followed by a straight.
        seq = [("straight", main_desired, main_min, 4.0 * target, "main")]
        n_free = len(groups)
        corner_len = sum(it[1].length for g in groups for it in g["items"] if it[0] == "corner")
        internal = sum(it[1] for g in groups for it in g["items"] if it[0] == "straight")
        avail = target - corner_len - internal - main_desired
        avg = avail / max(n_free, 1)
        for gi, g in enumerate(groups):
            seq.extend(g["items"])
            if gi < len(groups) - 1:
                if g["after"] is not None:
                    d = float(g["after"])
                    jitter = 1.0 if attempt == 0 else float(arng.uniform(0.75, 1.25))
                    seq.append(("straight", d * jitter, min_straight, 6.0 * d + 50, False))
                else:
                    d = max(min_straight, avg * float(arng.uniform(0.35, 1.65)))
                    seq.append(("straight", d, min_straight, 8.0 * max(avg, min_straight) + 100, False))
        # The last group runs onto the main straight: no straight between.
        # Headings of every item.
        h = math.radians(float(lay.get("orientation_deg", 0.0)))
        U, D, lo, hi, wts, C = [], [], [], [], [], np.zeros(2)
        heads = []
        for it in seq:
            heads.append(h)
            if it[0] == "straight":
                U.append([math.cos(h), math.sin(h)])
                D.append(it[1])
                lo.append(it[2])
                hi.append(it[3])
                wts.append((100.0 if it[4] == "main" else (25.0 if it[4] is True else 1.0)) / max(it[1], 1.0) ** 2)
            else:
                c = it[1]
                ch = c.chord
                C += [ch[0] * math.cos(h) - ch[1] * math.sin(h), ch[0] * math.sin(h) + ch[1] * math.cos(h)]
                h += c.angle
        U, D, lo, hi, wts = map(np.array, (U, D, lo, hi, wts))
        L = _solve_lengths(U, C, target - corner_len, D, lo, hi, wts)
        rec = {"attempt": attempt, "order": order, "angle_scale": round(factor, 4)}
        if L is None:
            rec["result"] = "no closing straight lengths within bounds"
            attempts.append(rec)
            continue
        # Assemble the dense centreline from the main straight's start.
        pts, kap, label = [], [], []
        p = np.zeros(2)
        li = 0
        for it, hh in zip(seq, heads):
            if it[0] == "straight":
                ln = L[li]
                li += 1
                n = max(1, int(math.ceil(ln / 0.5)))
                tt = np.arange(n) / n * ln
                pts.append(p + np.outer(tt, [math.cos(hh), math.sin(hh)]))
                kap.append(np.zeros(n))
                label += [("straight", it[4] if it[4] == "main" else "")] * n
                p = p + ln * np.array([math.cos(hh), math.sin(hh)])
            else:
                c = it[1]
                R = np.array([[math.cos(hh), -math.sin(hh)], [math.sin(hh), math.cos(hh)]])
                local = c.local_xy[:-1] @ R.T
                pts.append(p + local)
                kap.append(c.kappa)
                label += [("corner", c.name)] * len(c.kappa)
                p = p + R @ c.chord
        xy = np.vstack(pts)
        kappa = np.concatenate(kap)
        closure = float(np.linalg.norm(p))
        rec["closure_error_m"] = closure
        rec["straights_m"] = [round(float(x), 1) for x in L]
        # Spread the (tiny) numerical closure error along the lap.
        seglen = np.linalg.norm(np.diff(np.vstack([xy, xy[:1] + p]), axis=0), axis=1)
        frac = np.concatenate([[0.0], np.cumsum(seglen)])[:-1] / seglen.sum()
        xy = xy - np.outer(frac, p)
        # Clearance between parts of the track, on samples 2 m apart.
        coarse, length = geom.resample_closed(np.column_stack([xy, np.zeros(len(xy))]), 2.0, xy_only=True)
        sc = np.arange(len(coarse)) * (length / len(coarse))
        clear, _ = geom.self_clearance(coarse[:, :2], sc, length, exclude=0.5 * math.pi * min_sep)
        rec["min_clearance_m"] = float(np.min(clear))
        rec["length_m"] = float(length)
        if np.min(clear) < min_sep:
            rec["result"] = f"parts of the track {np.min(clear):.1f} m apart (< {min_sep:.1f} m)"
            attempts.append(rec)
            continue
        rec["result"] = "ok"
        attempts.append(rec)
        corners = [it[1] for it in seq if it[0] == "corner"]
        return {"xy": xy, "kappa": kappa, "label": label, "length": length, "corners": corners, "attempts": attempts,
                "main_straight_m": float(L[0]), "min_separation_m": min_sep, "order": order, "direction": direction}
    budget = ""
    if all(a["result"].startswith("no closing") for a in attempts):
        budget = (f" The corners alone are {corner_len:.0f} m and the straights must be at least "
                  f"{main_min + min_straight * max(0, len(groups) - 1):.0f} m of the {target:.0f} m target:"
                  f" lengthen the target or tighten the corners.")
    raise LayoutError(f"no layout closed with clearance in {max_attempts} attempts (try order: free, fewer or tighter corners, "
                      f"a longer target_length_m or a smaller min_separation_m).{budget}", attempts)


def centreline(spec, ds):
    """The plan shape resampled every ~ds metres with the start/finish
    line at s = 0 (x = y = 0), in driving order. Returns arrays and
    metadata."""
    p = plan(spec)
    lay = spec["layout"]
    xy, kap = p["xy"], p["kappa"]
    seg = np.linalg.norm(np.diff(np.vstack([xy, xy[:1]]), axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    length = cum[-1]
    # Start/finish line: `line_at` of the way along the main straight (the
    # grid behind it, the run to turn 1 ahead).
    line_at = float(lay.get("line_at", 0.6))
    s_line = line_at * p["main_straight_m"]
    n = max(16, int(round(length / ds)))
    s = (np.arange(n) * (length / n) + s_line) % length
    Q = np.vstack([xy, xy[:1]])
    x = np.interp(s, cum, Q[:, 0])
    y = np.interp(s, cum, Q[:, 1])
    k_dense = np.concatenate([kap, kap[:1]])
    kk = np.interp(s, cum, k_dense)
    labels = np.searchsorted(cum, s, side="right") - 1
    lab = [p["label"][min(i, len(p["label"]) - 1)] for i in labels]
    x -= x[0]
    y -= y[0]
    # Corner extents along the new s.
    corner_spans = {}
    for i, (kind, name) in enumerate(lab):
        if kind == "corner":
            corner_spans.setdefault(name, []).append(i)
    corners = []
    step = length / n
    for c in p["corners"]:
        idx = corner_spans.get(c.name)
        if not idx:
            continue
        idx = np.array(idx)
        # Handle a corner across s = 0 (cannot happen: the line is on the
        # main straight), so spans are contiguous.
        k_abs = np.abs(kk[idx])
        apex = int(idx[np.argmax(k_abs)])
        corners.append({"name": c.name, "type": c.meta["type"], "angle_deg": math.degrees(c.angle), "radius_m": c.radius,
                        "spiral_m": c.spiral, "s_start": float(idx[0] * step), "s_end": float(idx[-1] * step),
                        "s_apex": float(apex * step), "direction": "left" if c.angle > 0 else "right",
                        "bank_deg": c.meta.get("bank_deg"), "widen_m": c.meta.get("widen_m"), "spec_index": c.meta["spec_index"]})
    main = np.array([k == "straight" and nm == "main" for k, nm in lab])
    return {"x": x, "y": y, "kappa": kk, "length": length, "n": n, "corners": corners, "main_mask": main,
            "attempts": p["attempts"], "min_separation_m": p["min_separation_m"], "main_straight_m": p["main_straight_m"],
            "s_line_from_main_start": s_line, "direction": p["direction"]}


# ---------------------------------------------------------------- profiles

def elevation(spec, s, length, main_mask, seed):
    """z(s) [m above the lap's lowest point]: smooth periodic relief,
    spec features (crests, dips), a flattened main straight, within the
    maximum grade."""
    e = spec.get("elevation", {})
    rng = _rng(seed * 31 + 5)
    rng_m = float(e.get("range_m", 10.0))
    max_grade = float(e.get("max_grade_pct", 8.0)) / 100.0
    n = len(s)
    u = 2 * np.pi * s / length
    z = np.zeros(n)
    for k in range(1, 6):
        z += k ** -1.6 * np.cos(k * u + rng.uniform(0, 2 * np.pi))
    if np.ptp(z) > 0:
        z = z / np.ptp(z) * rng_m
    for f in e.get("features", []):
        at = float(f["at_m"]) if "at_m" in f else float(f.get("at_frac", 0.5)) * length
        h = float(f.get("height_m", 5.0)) * (1 if f.get("type", "crest") == "crest" else -1)
        w = float(f.get("length_m", 150.0)) / 2.5
        d = np.abs(s - at)
        d = np.minimum(d, length - d)
        z += h * np.exp(-0.5 * (d / w) ** 2)
    ds = length / n
    if e.get("main_straight_flat", True) and main_mask.any():
        w = geom.cyclic_gauss(main_mask.astype(float), 25.0 / ds)
        w = np.clip(w * 1.5, 0, 1)
        zm = np.sum(z * main_mask) / main_mask.sum()
        z = z * (1 - w) + zm * w
    z = geom.cyclic_gauss(z, 15.0 / ds)
    for _ in range(30):
        g = np.max(np.abs(geom.cyclic_diff(z))) / ds
        if g <= max_grade or rng_m <= 0:
            break
        z = z.mean() + (z - z.mean()) * (max_grade / g) * 0.98
    return z - z.min()


def banking(spec, s, length, kappa, corners):
    """bank(s) [rad], positive with the left edge higher (a banked
    left-hander is negative). Corners bank to their spec value (or the
    default) in proportion to their curvature, so the bank ramps in and
    out with the clothoids; straights carry the crossfall, leaning into the
    next corner."""
    b = spec.get("banking", {})
    default = float(b.get("corner_deg", 1.5))
    max_deg = float(b.get("max_deg", 8.0))
    cross = math.degrees(math.atan(float(b.get("crossfall_pct", 1.5)) / 100.0))
    n = len(s)
    bank = np.zeros(n)
    straight_w = np.ones(n)
    ds = length / n
    for c in corners:
        deg = c["bank_deg"] if c.get("bank_deg") is not None else default
        deg = min(abs(deg), max_deg)
        kc = 1.0 / c["radius_m"]
        i0, i1 = int(c["s_start"] / ds), int(c["s_end"] / ds) + 1
        idx = np.arange(i0, i1) % n
        frac = np.clip(np.abs(kappa[idx]) / kc, 0, 1)
        sign = -1.0 if c["direction"] == "left" else 1.0
        bank[idx] = sign * math.radians(deg) * frac
        straight_w[idx] = 1 - frac
    # Crossfall on straights toward the inside of the next corner.
    starts = sorted((c["s_start"], c["direction"]) for c in corners)
    nxt = np.empty(n)
    for i in range(n):
        si = s[i]
        d = next((dd for (ss, dd) in starts if ss >= si), starts[0][1] if starts else "right")
        nxt[i] = -1.0 if d == "left" else 1.0
    nxt = geom.cyclic_gauss(nxt, 30.0 / ds)
    bank = bank + straight_w * np.radians(cross) * nxt
    return geom.cyclic_gauss(bank, 2.0 / ds)


def widths(spec, s, length, kappa, corners, main_mask):
    """Left and right half widths [m]: the spec width, wider on the main
    straight (the grid) and through corners that ask for it."""
    lay = spec["layout"]
    w = float(lay.get("width_m", 12.0))
    n = len(s)
    ds = length / n
    full = np.full(n, w)
    sw = float(lay.get("start_width_m", w))
    if sw != w and main_mask.any():
        m = np.clip(geom.cyclic_gauss(main_mask.astype(float), 15.0 / ds) * 1.4, 0, 1)
        full = full + (sw - w) * m
    for c in corners:
        widen = c.get("widen_m")
        if widen is None:
            widen = 2.0 if c["type"] == "hairpin" else 0.0
        if widen:
            kc = 1.0 / c["radius_m"]
            i0, i1 = int(c["s_start"] / ds), int(c["s_end"] / ds) + 1
            idx = np.arange(i0, i1) % n
            full[idx] += widen * np.clip(np.abs(kappa[idx]) / kc, 0, 1)
    full = geom.cyclic_gauss(full, 4.0 / ds)
    return full / 2, full / 2
