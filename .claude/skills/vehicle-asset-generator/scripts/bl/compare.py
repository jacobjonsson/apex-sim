"""Reference comparison: masks from reference images, alignment to the
model's silhouette, deterministic metrics (IoU, missing / extra area,
per-column profile errors in metres), and camera calibration from
landmarks (DLT) for photographs.

Nothing here judges looks. Similar silhouettes do not prove the 3D
geometry is right: a side view says nothing about widths. The metrics
say which view they came from and how the reference was aligned.
"""

import math
from collections import deque

import numpy as np

import render


# ------------------------------------------------------------------ masks

def reference_mask(path, background="auto", threshold=0.14):
    """Car pixels of a reference image: its alpha when it has one, else
    everything that differs from the border colour, holes filled."""
    px = render.load_mask(path)
    a = px[..., 3]
    if background in ("auto", "alpha") and a.min() < 0.5 < a.max():
        return a > 0.5
    rgb = px[..., :3]
    border = np.concatenate([rgb[0], rgb[-1], rgb[:, 0], rgb[:, -1]])
    bg = np.median(border, axis=0)
    if background == "light":
        bg = np.maximum(bg, 0.8)
    elif background == "dark":
        bg = np.minimum(bg, 0.2)
    dist = np.sqrt(((rgb - bg) ** 2).sum(-1))
    fg = dist > threshold
    return fill_holes(fg)


def fill_holes(fg):
    """Background = pixels reachable from the border through non-car
    pixels; everything else is car."""
    h, w = fg.shape
    seen = np.zeros_like(fg)
    q = deque()
    for x in range(w):
        for y in (0, h - 1):
            if not fg[y, x] and not seen[y, x]:
                seen[y, x] = True
                q.append((y, x))
    for y in range(h):
        for x in (0, w - 1):
            if not fg[y, x] and not seen[y, x]:
                seen[y, x] = True
                q.append((y, x))
    while q:
        y, x = q.popleft()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and not seen[ny, nx] and not fg[ny, nx]:
                seen[ny, nx] = True
                q.append((ny, nx))
    return ~seen


def silhouette(path):
    return render.load_mask(path)[..., 3] > 0.5


# ------------------------------------------------------------------ alignment

def frame_grid(frame, shape):
    """World (a, b) of each pixel centre for an orthographic frame
    rendered at `shape` (h, w): pixel size from the larger side."""
    a0, b0, a1, b1 = frame
    h, w = shape
    ps = max(a1 - a0, b1 - b0) / max(w, h)
    ca, cb = (a0 + a1) / 2, (b0 + b1) / 2
    A = ca + (np.arange(w) + 0.5 - w / 2) * ps
    B = cb + (h / 2 - (np.arange(h) + 0.5)) * ps
    return A, B, ps


def resample_to(ref, ref_frame, frame, shape):
    """Nearest-neighbour resample of a reference mask covering
    `ref_frame` onto the model silhouette's pixel grid."""
    A, B, _ = frame_grid(frame, shape)
    ra0, rb0, ra1, rb1 = ref_frame
    rh, rw = ref.shape
    ix = np.clip(((A - ra0) / (ra1 - ra0) * rw).astype(int), 0, rw - 1)
    iy = np.clip(((rb1 - B) / (rb1 - rb0) * rh).astype(int), 0, rh - 1)
    out = ref[iy[:, None], ix[None, :]]
    inside = ((A >= ra0) & (A <= ra1))[None, :] & ((B >= rb0) & (B <= rb1))[:, None]
    return out & inside


def auto_align(ref, model):
    """Fit the reference mask's bounding box onto the model's: uniform
    scale from the horizontal extent (so the reference cannot change the
    length), bottoms aligned (the ground), horizontal centres aligned."""
    def bb(m):
        ys, xs = np.nonzero(m)
        return xs.min(), xs.max(), ys.min(), ys.max()
    rx0, rx1, ry0, ry1 = bb(ref)
    mx0, mx1, my0, my1 = bb(model)
    s = (mx1 - mx0) / max(rx1 - rx0, 1)
    h, w = model.shape
    yy, xx = np.mgrid[0:h, 0:w]
    sx = (xx - (mx0 + mx1) / 2) / s + (rx0 + rx1) / 2
    sy = (yy - my1) / s + ry1
    ix = np.clip(np.round(sx).astype(int), 0, ref.shape[1] - 1)
    iy = np.clip(np.round(sy).astype(int), 0, ref.shape[0] - 1)
    inside = (sx >= 0) & (sx < ref.shape[1]) & (sy >= 0) & (sy < ref.shape[0])
    return ref[iy, ix] & inside, {"scale": float(s), "method": "bbox: horizontal extent and ground line"}


# ------------------------------------------------------------------ metrics

def metrics(ref, model):
    inter = np.logical_and(ref, model).sum()
    union = np.logical_or(ref, model).sum()
    return {"iou": float(inter / union) if union else 1.0,
            "missing_px": int(np.logical_and(ref, ~model).sum()),
            "extra_px": int(np.logical_and(model, ~ref).sum()),
            "ref_px": int(ref.sum()), "model_px": int(model.sum())}


def profiles(view, ref, model, frame):
    """Per-column (or per-row for front/rear) silhouette edges of both
    masks in metres. Returns a list of records with the world coordinate
    along the view and each edge's difference (reference - model)."""
    A, B, ps = frame_grid(frame, model.shape)
    out = []
    if view in ("left", "right", "top"):
        for i, a in enumerate(A):
            rc, mc = ref[:, i], model[:, i]
            if not rc.any() or not mc.any():
                continue
            r_top, m_top = B[np.argmax(rc)], B[np.argmax(mc)]
            r_bot, m_bot = B[len(rc) - 1 - np.argmax(rc[::-1])], B[len(mc) - 1 - np.argmax(mc[::-1])]
            x = -a if view == "left" else a
            out.append({"x": float(x), "d_top": float(r_top - m_top), "d_bottom": float(r_bot - m_bot)})
    else:
        for j, b in enumerate(B):
            rr, mr = ref[j], model[j]
            if not rr.any() or not mr.any():
                continue
            r_half = (A[len(rr) - 1 - np.argmax(rr[::-1])] - A[np.argmax(rr)]) / 2
            m_half = (A[len(mr) - 1 - np.argmax(mr[::-1])] - A[np.argmax(mr)]) / 2
            out.append({"z": float(b), "d_half_width": float(r_half - m_half)})
    return out, ps


def diff_image(ref, model, path):
    """Green: both; red: missing from the model; blue: extra in the model."""
    h, w = ref.shape
    img = np.zeros((h, w, 3), np.float32)
    img[ref & model] = (0.25, 0.6, 0.3)
    img[ref & ~model] = (0.95, 0.15, 0.1)
    img[model & ~ref] = (0.15, 0.35, 0.95)
    return render.save_rgb(img, path)


# ------------------------------------------------------------------ calibration

def dlt(world, image):
    """Projection matrix (3x4) from >= 6 world/image correspondences."""
    X = np.asarray(world, float)
    x = np.asarray(image, float)
    if len(X) < 6:
        raise ValueError(f"DLT needs at least 6 landmarks, got {len(X)}")
    # Normalise both point sets (Hartley).
    def norm(P):
        c = P.mean(0)
        s = math.sqrt(P.shape[1]) / np.mean(np.linalg.norm(P - c, axis=1))
        T = np.eye(P.shape[1] + 1)
        T[:-1, :-1] *= s
        T[:-1, -1] = -s * c
        return T
    Tx, TX = norm(x), norm(X)
    xh = (Tx @ np.column_stack([x, np.ones(len(x))]).T).T
    Xh = (TX @ np.column_stack([X, np.ones(len(X))]).T).T
    rows = []
    for (u, v, w_), Xi in zip(xh, Xh):
        rows.append(np.concatenate([np.zeros(4), -w_ * Xi, v * Xi]))
        rows.append(np.concatenate([w_ * Xi, np.zeros(4), -u * Xi]))
    _, _, Vt = np.linalg.svd(np.array(rows))
    P = Vt[-1].reshape(3, 4)
    P = np.linalg.inv(Tx) @ P @ TX
    return P / np.linalg.norm(P[2, :3])


def decompose(P):
    """K, R, camera centre C from P = K [R | -R C] (RQ decomposition)."""
    M = P[:, :3]
    Q, Rr = np.linalg.qr(np.flipud(M).T)
    K = np.flipud(np.fliplr(Rr.T))
    R = np.flipud(Q.T)
    D = np.diag(np.sign(np.diag(K)))
    K, R = K @ D, D @ R
    if np.linalg.det(R) < 0:
        R, P = -R, -P
    C = -np.linalg.inv(P[:, :3]) @ P[:, 3]
    return K / K[2, 2], R, C


def reprojection(P, world, image):
    X = np.column_stack([np.asarray(world, float), np.ones(len(world))])
    p = (P @ X.T).T
    p = p[:, :2] / p[:, 2:3]
    return float(np.sqrt(np.mean(np.sum((p - np.asarray(image)) ** 2, axis=1))))


def camera_params(K, R, C, size):
    """Blender camera parameters (36 mm sensor) from K, R, C. Image axes:
    x right, y down; camera looks along +z in that convention."""
    w, h = size
    fx = K[0, 0]
    lens = fx * 36.0 / w
    # Blender camera: x right, y up, looks along -z.
    Rb = np.diag([1, -1, -1]) @ R
    world_from_cam = Rb.T
    fwd = world_from_cam @ np.array([0, 0, -1.0])
    up = world_from_cam @ np.array([0, 1.0, 0])
    # Blender's shift is in units of the larger image side; a principal
    # point right of centre moves the frame left, one below centre up.
    shift_x = -(K[0, 2] - w / 2) / max(w, h)
    shift_y = (K[1, 2] - h / 2) / max(w, h)
    return {"location": C.tolist(), "forward": fwd.tolist(), "up": up.tolist(), "lens_mm": float(lens),
            "shift_x": float(shift_x), "shift_y": float(shift_y), "skew": float(K[0, 1]), "aspect": float(K[1, 1] / K[0, 0])}
