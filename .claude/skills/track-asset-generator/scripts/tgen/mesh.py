"""Triangle meshes in the track frame (x east, y north, z up), their
primitives, and spatial tiles. Front faces wind anticlockwise seen from
outside (from above, for ground)."""

import math

import numpy as np


class Mesh:
    def __init__(self, positions, indices, material, name="", component="", uv=None, normals=None, extras=None):
        self.positions = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
        self.indices = np.asarray(indices, dtype=np.int64).reshape(-1, 3)
        self.material = material
        self.name = name
        self.component = component
        self.uv = None if uv is None else np.asarray(uv, dtype=np.float64).reshape(-1, 2)
        self.normals = None if normals is None else np.asarray(normals, dtype=np.float64).reshape(-1, 3)
        self.extras = dict(extras or {})

    @property
    def triangles(self):
        return len(self.indices)

    def compute_normals(self):
        P = self.positions
        I = self.indices
        fn = np.cross(P[I[:, 1]] - P[I[:, 0]], P[I[:, 2]] - P[I[:, 0]])
        n = np.zeros_like(P)
        for k in range(3):
            np.add.at(n, I[:, k], fn)
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        n = np.where(ln > 1e-12, n / np.maximum(ln, 1e-12), np.array([0.0, 0.0, 1.0]))
        self.normals = n
        return self

    def bounds(self):
        return self.positions.min(axis=0), self.positions.max(axis=0)

    def subset(self, tri_mask):
        I = self.indices[tri_mask]
        used, inv = np.unique(I.ravel(), return_inverse=True)
        return Mesh(self.positions[used], inv.reshape(-1, 3), self.material, self.name, self.component,
                    None if self.uv is None else self.uv[used], None if self.normals is None else self.normals[used], self.extras)

    def drop_degenerate(self, eps=1e-10):
        P, I = self.positions, self.indices
        a = np.linalg.norm(np.cross(P[I[:, 1]] - P[I[:, 0]], P[I[:, 2]] - P[I[:, 0]]), axis=1)
        return self.subset(a > eps) if (a <= eps).any() else self


def merge(meshes, name=None, component=None):
    meshes = [m for m in meshes if m is not None and m.triangles]
    if not meshes:
        return None
    off = np.cumsum([0] + [len(m.positions) for m in meshes[:-1]])
    P = np.concatenate([m.positions for m in meshes])
    I = np.concatenate([m.indices + o for m, o in zip(meshes, off)])
    uv = np.concatenate([m.uv if m.uv is not None else np.zeros((len(m.positions), 2)) for m in meshes])
    nn = None
    if all(m.normals is not None for m in meshes):
        nn = np.concatenate([m.normals for m in meshes])
    return Mesh(P, I, meshes[0].material, name or meshes[0].name, component or meshes[0].component, uv, nn, meshes[0].extras)


def by_material(meshes):
    groups = {}
    for m in meshes:
        if m is not None and m.triangles:
            groups.setdefault(m.material, []).append(m)
    return {k: merge(v) for k, v in groups.items()}


def grid(P, closed=False, uv=None, material="asphalt", name="", component="", cell_mask=None):
    """Quads between rows (along) and columns (across, +t to the left) of
    P (n, m, 3); closed wraps the last row to the first. cell_mask (rows,
    m-1) keeps only some cells."""
    n, m = P.shape[:2]
    rows = n if closed else n - 1
    i = np.arange(rows)[:, None]
    j = np.arange(m - 1)[None, :]
    a = i * m + j
    b = ((i + 1) % n) * m + j
    c = b + 1
    d = a + 1
    keep = np.ones((rows, m - 1), dtype=bool) if cell_mask is None else cell_mask
    t1 = np.stack([a, b, c], axis=-1)[keep]
    t2 = np.stack([a, c, d], axis=-1)[keep]
    I = np.concatenate([t1, t2])
    mesh = Mesh(P.reshape(-1, 3), I, material, name, component, None if uv is None else uv.reshape(-1, 2))
    return mesh.subset(np.ones(len(I), dtype=bool))


def polyline_frames(pts):
    """Tangent and horizontal left normal per point of an open polyline."""
    pts = np.asarray(pts, dtype=float)
    d = np.zeros_like(pts[:, :2])
    d[1:-1] = pts[2:, :2] - pts[:-2, :2]
    d[0] = pts[1, :2] - pts[0, :2]
    d[-1] = pts[-1, :2] - pts[-2, :2]
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    left = np.column_stack([-d[:, 1], d[:, 0]])
    return d, left


def extrude(pts, profile, material, name="", component="", closed_profile=True, closed_path=False, uv_scale=1.0):
    """Sweep a 2D profile [(lateral, up)] along a polyline (points with z
    = ground). UV: u along the path [m], v round the profile [m]. For
    outward faces list the profile right-bottom, right-top, left-top,
    left-bottom (clockwise seen along the path, left = +lateral)."""
    pts = np.asarray(pts, dtype=float)
    if closed_path:
        pts = np.vstack([pts, pts[:1]])
    if len(pts) < 2:
        return None
    _, left = polyline_frames(pts)
    prof = np.asarray(profile, dtype=float)
    if closed_profile:
        prof = np.vstack([prof, prof[:1]])
    P = np.empty((len(pts), len(prof), 3))
    P[..., 0] = pts[:, None, 0] + left[:, None, 0] * prof[None, :, 0]
    P[..., 1] = pts[:, None, 1] + left[:, None, 1] * prof[None, :, 0]
    P[..., 2] = pts[:, None, 2] + prof[None, :, 1]
    along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1))])
    around = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(prof, axis=0), axis=1))])
    UV = np.stack(np.broadcast_arrays(along[:, None] * uv_scale, around[None, :] * uv_scale), axis=-1)
    # Rows along, columns round the profile: the profile runs anticlockwise
    # seen along the path for outward faces.
    return grid(P, False, UV, material, name, component)


def box(center, size, heading=0.0, material="building_wall", name="", component="", top=True, bottom=False):
    """Axis box of size (length along heading, depth, height) standing on
    center (x, y, base z)."""
    L, D, H = size
    c, s = math.cos(heading), math.sin(heading)
    ax, ay = np.array([c, s]) * L / 2, np.array([-s, c]) * D / 2
    o = np.array(center[:2], dtype=float)
    z0 = float(center[2])
    corners = [o - ax - ay, o + ax - ay, o + ax + ay, o - ax + ay]
    P, I, UV = [], [], []

    def quad(p0, p1, p2, p3, w, h):
        k = len(P)
        P.extend([p0, p1, p2, p3])
        UV.extend([[0, 0], [w, 0], [w, h], [0, h]])
        I.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]])

    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        w = float(np.linalg.norm(b - a))
        quad([a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z0 + H], [a[0], a[1], z0 + H], w, H)
    if top:
        quad(*[[p[0], p[1], z0 + H] for p in corners], L, D)
    if bottom:
        quad(*[[p[0], p[1], z0] for p in corners[::-1]], L, D)
    return Mesh(P, I, material, name, component, UV)


def prism(footprint, z0, z1, material="building_wall", roof="building_roof", name="", component=""):
    """Walls over a footprint polygon (either winding) and a flat roof (fan
    triangulation: footprints here are convex or near it)."""
    fp = np.asarray(footprint, dtype=float)
    area = 0.5 * np.sum(fp[:, 0] * np.roll(fp[:, 1], -1) - np.roll(fp[:, 0], -1) * fp[:, 1])
    if area < 0:
        fp = fp[::-1]
    P, I, UV = [], [], []
    for i in range(len(fp)):
        a, b = fp[i], fp[(i + 1) % len(fp)]
        k = len(P)
        w = float(np.linalg.norm(b - a))
        P += [[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]]
        UV += [[0, 0], [w, 0], [w, z1 - z0], [0, z1 - z0]]
        I += [[k, k + 1, k + 2], [k, k + 2, k + 3]]
    walls = Mesh(P, I, material, name, component, UV)
    k0 = 0
    RP = [[p[0], p[1], z1] for p in fp]
    RI = [[k0, i, i + 1] for i in range(1, len(fp) - 1)]
    roofm = Mesh(RP, RI, roof, name + "_roof", component, [[p[0], p[1]] for p in fp])
    return walls, roofm


def cylinder(base, radius, height, segments=8, material="bark", name="", component="", cap=True):
    a = np.linspace(0, 2 * np.pi, segments + 1)
    ring = np.column_stack([np.cos(a), np.sin(a)]) * radius
    prof_pts = []
    P = np.empty((2, segments + 1, 3))
    P[0, :, :2] = base[:2] + ring
    P[1, :, :2] = base[:2] + ring
    P[0, :, 2] = base[2]
    P[1, :, 2] = base[2] + height
    UV = np.stack(np.broadcast_arrays(np.array([0.0, height])[:, None], (a * radius)[None, :]), axis=-1)
    m = grid(P, False, UV, material, name, component)
    del prof_pts
    if cap:
        k = len(m.positions)
        top = np.vstack([[base[0], base[1], base[2] + height]], )
        Pc = np.vstack([m.positions, top])
        Ic = np.concatenate([m.indices, [[k, segments + 1 + i, segments + 2 + i] for i in range(segments)]])
        m = Mesh(Pc, Ic, material, name, component, np.vstack([m.uv, [[0, 0]]]))
    return m


def cone(base, radius, height, segments=10, material="leaf_conifer", name="", component=""):
    a = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    ring = np.column_stack([base[0] + np.cos(a) * radius, base[1] + np.sin(a) * radius, np.full(segments, base[2])])
    P = np.vstack([ring, [[base[0], base[1], base[2] + height]], [[base[0], base[1], base[2]]]])
    tip, centre = segments, segments + 1
    I = [[i, (i + 1) % segments, tip] for i in range(segments)] + [[(i + 1) % segments, i, centre] for i in range(segments)]
    return Mesh(P, I, material, name, component, P[:, :2] * 0.5)


def blob(center, radii, material="leaf_broad", name="", component="", detail=1):
    """A low-poly ellipsoid (subdivided octahedron)."""
    V = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], dtype=float)
    F = [[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]]
    for _ in range(detail):
        V = list(map(tuple, V))
        idx = {v: i for i, v in enumerate(V)}
        NF = []

        def mid(a, b):
            p = tuple(np.array(V[a]) + np.array(V[b]))
            p = tuple(np.array(p) / np.linalg.norm(p))
            if p not in idx:
                idx[p] = len(V)
                V.append(p)
            return idx[p]

        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            NF += [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
        V, F = np.array(V), NF
    P = np.asarray(V) * np.asarray(radii) + np.asarray(center)
    return Mesh(P, F, material, name, component, P[:, :2] * 0.3)


def tile_key(x, y, tile):
    return int(math.floor(x / tile)), int(math.floor(y / tile))


def split_tiles(mesh, tile):
    """Triangles by the tile holding their centroid."""
    P, I = mesh.positions, mesh.indices
    c = P[I].mean(axis=1)
    kx = np.floor(c[:, 0] / tile).astype(np.int64)
    ky = np.floor(c[:, 1] / tile).astype(np.int64)
    out = {}
    keys = np.stack([kx, ky], axis=1)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    for u, k in enumerate(uniq):
        out[(int(k[0]), int(k[1]))] = mesh.subset(inv == u)
    return out
