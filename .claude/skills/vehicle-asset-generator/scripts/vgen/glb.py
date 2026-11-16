"""GLB (binary glTF 2.0) reader and structural validator, standard
library only: an independent check of what Blender wrote, without
Blender.

`inspect(path)` returns the file's nodes, meshes, materials, triangle
count and world bounds (from the accessors' min / max through the node
transforms), and a list of problems.
"""

import json
import math
import struct

COMPONENT_SIZE = {5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4}
TYPE_COUNT = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT2": 4, "MAT3": 9, "MAT4": 16}


def read(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 20:
        raise ValueError("file shorter than a GLB header")
    magic, version, length = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF":
        raise ValueError(f"bad magic {magic!r}")
    if version != 2:
        raise ValueError(f"GLB version {version}, need 2")
    if length != len(data):
        raise ValueError(f"header length {length} != file size {len(data)}")
    off = 12
    js, binc = None, b""
    while off < len(data):
        clen, ctype = struct.unpack_from("<II", data, off)
        off += 8
        chunk = data[off:off + clen]
        if len(chunk) != clen:
            raise ValueError("truncated chunk")
        if ctype == 0x4E4F534A:
            js = json.loads(chunk.decode("utf-8"))
        elif ctype == 0x004E4942:
            binc = chunk
        off += clen
    if js is None:
        raise ValueError("no JSON chunk")
    return js, binc


def _mat(node):
    if "matrix" in node:
        m = node["matrix"]
        return [[m[c * 4 + r] for c in range(4)] for r in range(4)]
    t = node.get("translation", [0, 0, 0])
    x, y, z, w = node.get("rotation", [0, 0, 0, 1])
    s = node.get("scale", [1, 1, 1])
    R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    return [[R[r][0] * s[0], R[r][1] * s[1], R[r][2] * s[2], t[r]] for r in range(3)] + [[0, 0, 0, 1]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _apply(M, p):
    return [M[i][0] * p[0] + M[i][1] * p[1] + M[i][2] * p[2] + M[i][3] for i in range(3)]


def inspect(path):
    problems = []
    try:
        g, binc = read(path)
    except (ValueError, json.JSONDecodeError, struct.error) as e:
        return {"valid": False, "problems": [str(e)]}
    if g.get("asset", {}).get("version") != "2.0":
        problems.append("asset.version is not 2.0")
    buffers = g.get("buffers", [])
    views = g.get("bufferViews", [])
    accs = g.get("accessors", [])
    for i, b in enumerate(buffers):
        if "uri" not in b and b.get("byteLength", 0) > len(binc):
            problems.append(f"buffer {i} longer than the BIN chunk")
    for i, v in enumerate(views):
        b = v.get("buffer", -1)
        if not 0 <= b < len(buffers):
            problems.append(f"bufferView {i} -> missing buffer {b}")
            continue
        if v.get("byteOffset", 0) + v["byteLength"] > buffers[b]["byteLength"]:
            problems.append(f"bufferView {i} overruns buffer {b}")
    for i, a in enumerate(accs):
        if "bufferView" in a:
            v = views[a["bufferView"]] if a["bufferView"] < len(views) else None
            if v is None:
                problems.append(f"accessor {i} -> missing bufferView")
                continue
            elem = COMPONENT_SIZE[a["componentType"]] * TYPE_COUNT[a["type"]]
            stride = v.get("byteStride", elem)
            need = a.get("byteOffset", 0) + stride * (a["count"] - 1) + elem
            if need > v["byteLength"]:
                problems.append(f"accessor {i} overruns its bufferView")
    nodes = g.get("nodes", [])
    meshes = g.get("meshes", [])
    names = [n.get("name", f"#{i}") for i, n in enumerate(nodes)]
    if len(set(names)) != len(names):
        dup = sorted({n for n in names if names.count(n) > 1})
        problems.append(f"duplicate node names: {dup[:8]}")
    parent = {}
    for i, n in enumerate(nodes):
        for c in n.get("children", []):
            if c >= len(nodes):
                problems.append(f"node {i} child {c} out of range")
            elif c in parent:
                problems.append(f"node {c} has two parents")
            else:
                parent[c] = i
    world = {}

    def wm(i):
        if i not in world:
            M = _mat(nodes[i])
            world[i] = _mul(wm(parent[i]), M) if i in parent else M
        return world[i]

    tris = 0
    lo, hi = [math.inf] * 3, [-math.inf] * 3
    for i, n in enumerate(nodes):
        if "mesh" not in n:
            continue
        if n["mesh"] >= len(meshes):
            problems.append(f"node {names[i]} -> missing mesh")
            continue
        for prim in meshes[n["mesh"]].get("primitives", []):
            mode = prim.get("mode", 4)
            pa = accs[prim["attributes"]["POSITION"]]
            if "min" not in pa or "max" not in pa:
                problems.append(f"{names[i]}: POSITION accessor without min/max")
                continue
            if "indices" in prim:
                cnt = accs[prim["indices"]]["count"]
            else:
                cnt = pa["count"]
            if mode == 4:
                if cnt % 3:
                    problems.append(f"{names[i]}: index count {cnt} not a multiple of 3")
                tris += cnt // 3
            M = wm(i)
            mn, mx = pa["min"], pa["max"]
            for cx in (mn[0], mx[0]):
                for cy in (mn[1], mx[1]):
                    for cz in (mn[2], mx[2]):
                        p = _apply(M, (cx, cy, cz))
                        for k in range(3):
                            lo[k] = min(lo[k], p[k])
                            hi[k] = max(hi[k], p[k])
            if "material" in prim and prim["material"] >= len(g.get("materials", [])):
                problems.append(f"{names[i]}: material index out of range")
    for i, im in enumerate(g.get("images", [])):
        if "bufferView" not in im and "uri" not in im:
            problems.append(f"image {i} has neither bufferView nor uri")
    return {
        "valid": not problems,
        "problems": problems,
        "generator": g.get("asset", {}).get("generator"),
        "nodes": names,
        "roots": [names[i] for i in g.get("scenes", [{}])[g.get("scene", 0)].get("nodes", [])] if g.get("scenes") else [],
        "meshes": len(meshes),
        "materials": [m.get("name") for m in g.get("materials", [])],
        "images": len(g.get("images", [])),
        "extensions_used": g.get("extensionsUsed", []),
        "triangles": tris,
        "bbox": [lo, hi] if lo[0] != math.inf else None,
        "bytes": len(binc),
    }
