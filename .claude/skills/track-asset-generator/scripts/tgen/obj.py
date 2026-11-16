"""Wavefront OBJ read and write (positions, texture coordinates, faces
fanned into triangles, objects/groups and materials as names)."""

import numpy as np


def read(path):
    """-> list of parts {name, material, positions (n,3), indices (m,3), uv}."""
    V, VT = [], []
    parts = []
    cur = {"name": "default", "material": "", "faces": []}
    with open(path, encoding="utf-8", errors="replace") as f:
        for ln in f:
            if not ln.strip() or ln.startswith("#"):
                continue
            t = ln.split()
            k = t[0]
            if k == "v":
                V.append([float(x) for x in t[1:4]])
            elif k == "vt":
                VT.append([float(x) for x in t[1:3]])
            elif k in ("o", "g"):
                if cur["faces"]:
                    parts.append(cur)
                cur = {"name": " ".join(t[1:]) or "default", "material": cur["material"], "faces": []}
            elif k == "usemtl":
                if cur["faces"]:
                    parts.append(cur)
                    cur = {"name": cur["name"], "material": " ".join(t[1:]), "faces": []}
                else:
                    cur["material"] = " ".join(t[1:])
            elif k == "f":
                idx = []
                for a in t[1:]:
                    p = a.split("/")
                    vi = int(p[0])
                    ti = int(p[1]) if len(p) > 1 and p[1] else 0
                    idx.append((vi - 1 if vi > 0 else len(V) + vi, (ti - 1 if ti > 0 else len(VT) + ti) if ti else -1))
                for i in range(1, len(idx) - 1):
                    cur["faces"].append((idx[0], idx[i], idx[i + 1]))
    if cur["faces"]:
        parts.append(cur)
    V = np.array(V, dtype=float).reshape(-1, 3)
    VT = np.array(VT, dtype=float).reshape(-1, 2) if VT else None
    out = []
    for p in parts:
        F = np.array([[a[0] for a in tri] for tri in p["faces"]], dtype=np.int64)
        used, inv = np.unique(F.ravel(), return_inverse=True)
        uv = None
        if VT is not None:
            T = np.array([[a[1] for a in tri] for tri in p["faces"]], dtype=np.int64).ravel()
            uv = np.zeros((len(used), 2))
            ok = T >= 0
            uv[inv[ok]] = VT[T[ok]]
        out.append({"name": p["name"], "material": p["material"], "positions": V[used], "indices": inv.reshape(-1, 3), "uv": uv})
    return out


def write(path, meshes, to_file=lambda p: p):
    """meshes: objects with positions, indices, material, name (track
    frame); to_file maps positions to the file's axes."""
    off = 1
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("# written by track-asset-generator\n")
        for m in meshes:
            if m is None or not m.triangles:
                continue
            f.write(f"o {m.name or m.material}\nusemtl {m.material}\n")
            P = to_file(m.positions)
            f.write("".join(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in P))
            f.write("".join(f"f {a + off} {b + off} {c + off}\n" for a, b, c in m.indices))
            off += len(P)
