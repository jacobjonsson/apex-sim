"""glTF 2.0 binary (GLB) writer and reader, numpy only.

Axes: glTF is +Y up, right-handed. The track frame (x east, y north, z
up) maps to glTF as X = x, Y = z, Z = -y (a rotation, so windings and
handedness survive); `to_gltf` / `from_gltf` convert. Positions are
float32 relative to each node's translation (a tile's centre), so
kilometre-wide tracks keep sub-millimetre vertex precision.

Each material carries `extras.material_id` (the stable id in
tgen.materials) and `extras.collision`; each mesh `extras.component`;
each node `extras` with its tile and level of detail. Vegetation can use
EXT_mesh_gpu_instancing (listed as used, not required).
"""

import base64
import json
import os
import struct

import numpy as np

from . import materials as mats

ARRAY_BUFFER, ELEMENT_ARRAY_BUFFER = 34962, 34963


def to_gltf(p):
    p = np.asarray(p, dtype=np.float64)
    return np.stack([p[..., 0], p[..., 2], -p[..., 1]], axis=-1)


def from_gltf(p):
    p = np.asarray(p, dtype=np.float64)
    return np.stack([p[..., 0], -p[..., 2], p[..., 1]], axis=-1)


class Writer:
    def __init__(self, textures=None, generator="track-asset-generator"):
        self.doc = {"asset": {"version": "2.0", "generator": generator,
                              "extras": {"frame": "glTF +Y up; track frame x = X, y = -Z, z = Y (metres)"}},
                    "scenes": [{"nodes": []}], "scene": 0, "nodes": [], "meshes": [], "accessors": [], "bufferViews": [],
                    "buffers": [], "materials": [], "textures": [], "images": [], "samplers": []}
        self.bin = bytearray()
        self.mat_index = {}
        self.tex_index = {}
        self.textures = textures or {}
        self.used_ext = set()

    def _view(self, data, target=None):
        while len(self.bin) % 4:
            self.bin.append(0)
        off = len(self.bin)
        self.bin.extend(data)
        v = {"buffer": 0, "byteOffset": off, "byteLength": len(data)}
        if target:
            v["target"] = target
        self.doc["bufferViews"].append(v)
        return len(self.doc["bufferViews"]) - 1

    def _accessor(self, arr, ctype, typ, target=None, minmax=False):
        arr = np.ascontiguousarray(arr)
        view = self._view(arr.tobytes(), target)
        a = {"bufferView": view, "componentType": ctype, "count": int(arr.shape[0]), "type": typ}
        if minmax:
            a["min"] = [float(v) for v in arr.min(axis=0)]
            a["max"] = [float(v) for v in arr.max(axis=0)]
        self.doc["accessors"].append(a)
        return len(self.doc["accessors"]) - 1

    def _texture(self, name):
        if name in self.tex_index:
            return self.tex_index[name]
        png = self.textures.get(name)
        if png is None:
            return None
        if not self.doc["samplers"]:
            self.doc["samplers"].append({"magFilter": 9729, "minFilter": 9987, "wrapS": 10497, "wrapT": 10497})
        view = self._view(png)
        self.doc["images"].append({"bufferView": view, "mimeType": "image/png", "name": name})
        self.doc["textures"].append({"sampler": 0, "source": len(self.doc["images"]) - 1, "name": name})
        self.tex_index[name] = len(self.doc["textures"]) - 1
        return self.tex_index[name]

    def material(self, mid):
        if mid in self.mat_index:
            return self.mat_index[mid]
        d = mats.MATERIALS.get(mid, {"pbr": {"base_color": [0.8, 0.0, 0.8], "roughness": 0.5, "metallic": 0.0}, "collision": "none"})
        pbr = d["pbr"]
        m = {"name": mid, "pbrMetallicRoughness": {"baseColorFactor": list(pbr["base_color"]) + [1.0],
                                                   "metallicFactor": pbr.get("metallic", 0.0), "roughnessFactor": pbr.get("roughness", 0.5)},
             "extras": {"material_id": mid, "collision": d.get("collision", "none"), "physics": d.get("physics", {})}}
        tex = pbr.get("texture")
        if tex:
            ti = self._texture(tex)
            if ti is not None:
                m["pbrMetallicRoughness"]["baseColorTexture"] = {"index": ti}
                m["pbrMetallicRoughness"]["baseColorFactor"] = [1.0, 1.0, 1.0, 1.0]
            ni = self._texture(tex + "_normal")
            if ni is not None:
                m["normalTexture"] = {"index": ni}
        if pbr.get("alpha_mode") == "MASK":
            m["alphaMode"] = "MASK"
            m["alphaCutoff"] = 0.5
            m["doubleSided"] = True
        if mid.startswith("leaf"):
            m["doubleSided"] = True
        if pbr.get("emissive"):
            m["emissiveFactor"] = pbr["emissive"]
        self.doc["materials"].append(m)
        self.mat_index[mid] = len(self.doc["materials"]) - 1
        return self.mat_index[mid]

    def mesh(self, meshes, origin, name, extras=None, normals=True):
        """One glTF mesh from track-frame meshes (one primitive each)."""
        prims = []
        tris = 0
        for m in meshes:
            if m is None or not m.triangles:
                continue
            pos = to_gltf(m.positions - origin).astype(np.float32)
            attrs = {"POSITION": self._accessor(pos, 5126, "VEC3", ARRAY_BUFFER, True)}
            if normals:
                if m.normals is None:
                    m.compute_normals()
                attrs["NORMAL"] = self._accessor(to_gltf(m.normals).astype(np.float32), 5126, "VEC3", ARRAY_BUFFER)
            if m.uv is not None:
                attrs["TEXCOORD_0"] = self._accessor(m.uv.astype(np.float32), 5126, "VEC2", ARRAY_BUFFER)
            if len(m.positions) < 65536:
                idx = self._accessor(m.indices.astype(np.uint16).ravel(), 5123, "SCALAR", ELEMENT_ARRAY_BUFFER)
            else:
                idx = self._accessor(m.indices.astype(np.uint32).ravel(), 5125, "SCALAR", ELEMENT_ARRAY_BUFFER)
            prims.append({"attributes": attrs, "indices": idx, "material": self.material(m.material), "mode": 4,
                          "extras": {"material_id": m.material, "component": m.component, "name": m.name}})
            tris += m.triangles
        if not prims:
            return None
        self.doc["meshes"].append({"name": name, "primitives": prims, "extras": dict(extras or {}, triangles=tris)})
        return len(self.doc["meshes"]) - 1

    def node(self, name, mesh=None, origin=(0, 0, 0), children=None, extras=None, instances=None, parent=None):
        n = {"name": name}
        if any(abs(v) > 0 for v in origin):
            n["translation"] = [float(v) for v in to_gltf(np.array(origin, dtype=np.float64))]
        if mesh is not None:
            n["mesh"] = mesh
        if children:
            n["children"] = children
        if extras:
            n["extras"] = extras
        if instances is not None and len(instances["translation"]):
            self.used_ext.add("EXT_mesh_gpu_instancing")
            tr = to_gltf(np.asarray(instances["translation"]) - np.asarray(origin)).astype(np.float32)
            # Rotation about the up axis (glTF +Y), quaternion x, y, z, w.
            yaw = np.asarray(instances.get("yaw", np.zeros(len(tr))))
            q = np.stack([np.zeros_like(yaw), np.sin(yaw / 2), np.zeros_like(yaw), np.cos(yaw / 2)], axis=1).astype(np.float32)
            sc = np.asarray(instances["scale"], dtype=np.float32)
            sc = np.stack([sc[:, 0], sc[:, 2], sc[:, 1]], axis=1)
            n["extensions"] = {"EXT_mesh_gpu_instancing": {"attributes": {
                "TRANSLATION": self._accessor(tr, 5126, "VEC3"), "ROTATION": self._accessor(q, 5126, "VEC4"),
                "SCALE": self._accessor(sc.astype(np.float32), 5126, "VEC3")}}}
        self.doc["nodes"].append(n)
        i = len(self.doc["nodes"]) - 1
        if parent is None:
            self.doc["scenes"][0]["nodes"].append(i)
        else:
            self.doc["nodes"][parent].setdefault("children", []).append(i)
        return i

    def write(self, path, extras=None):
        if extras:
            self.doc["asset"]["extras"].update(extras)
        if self.used_ext:
            self.doc["extensionsUsed"] = sorted(self.used_ext)
        for k in ("textures", "images", "samplers"):
            if not self.doc[k]:
                del self.doc[k]
        while len(self.bin) % 4:
            self.bin.append(0)
        self.doc["buffers"] = [{"byteLength": len(self.bin)}]
        js = json.dumps(self.doc, separators=(",", ":")).encode()
        js += b" " * ((-len(js)) % 4)
        total = 12 + 8 + len(js) + 8 + len(self.bin)
        with open(path, "wb") as f:
            f.write(struct.pack("<4sII", b"glTF", 2, total))
            f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
            f.write(struct.pack("<II", len(self.bin), 0x004E4942) + bytes(self.bin))
        return {"path": path, "bytes": total, "nodes": len(self.doc["nodes"]), "meshes": len(self.doc["meshes"]),
                "materials": len(self.doc["materials"])}


# ---------------------------------------------------------------- reading

COMP = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def load(path):
    """(json, list of buffers) of a .glb or .gltf (embedded or external
    buffers)."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] == b"glTF":
        magic, version, length = struct.unpack_from("<4sII", data, 0)
        if version != 2:
            raise ValueError(f"{path}: glTF version {version}")
        off, js, binc = 12, None, b""
        while off < len(data):
            clen, ctype = struct.unpack_from("<II", data, off)
            chunk = data[off + 8: off + 8 + clen]
            if ctype == 0x4E4F534A:
                js = json.loads(chunk.decode("utf-8"))
            elif ctype == 0x004E4942:
                binc = chunk
            off += 8 + clen
        bufs = []
        for b in js.get("buffers", []):
            bufs.append(binc if "uri" not in b else _uri(b["uri"], path))
        return js, bufs
    js = json.loads(data.decode("utf-8"))
    return js, [_uri(b["uri"], path) for b in js.get("buffers", [])]


def _uri(uri, path):
    if uri.startswith("data:"):
        return base64.b64decode(uri.split(",", 1)[1])
    with open(os.path.join(os.path.dirname(path), uri), "rb") as f:
        return f.read()


def accessor(js, bufs, i):
    a = js["accessors"][i]
    n = NCOMP[a["type"]]
    dt = np.dtype(COMP[a["componentType"]]).newbyteorder("<")
    if "bufferView" not in a:
        return np.zeros((a["count"], n), dtype=dt)
    v = js["bufferViews"][a["bufferView"]]
    buf = bufs[v.get("buffer", 0)]
    off = v.get("byteOffset", 0) + a.get("byteOffset", 0)
    stride = v.get("byteStride", 0)
    item = dt.itemsize * n
    if stride and stride != item:
        raw = np.frombuffer(buf, np.uint8, a["count"] * stride, off).reshape(a["count"], stride)[:, :item]
        out = np.frombuffer(raw.tobytes(), dt).reshape(a["count"], n)
    else:
        out = np.frombuffer(buf, dt, a["count"] * n, off).reshape(a["count"], n)
    if a.get("normalized"):
        out = out.astype(np.float64) / np.iinfo(dt).max
    return out


def _trs(node):
    if "matrix" in node:
        return np.array(node["matrix"], dtype=float).reshape(4, 4).T
    t = node.get("translation", [0, 0, 0])
    x, y, z, w = node.get("rotation", [0, 0, 0, 1])
    s = node.get("scale", [1, 1, 1])
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4)
    M[:3, :3] = R * np.array(s)[None, :]
    M[:3, 3] = t
    return M


def primitives(path):
    """Every triangle primitive in the default scene, in world space
    (glTF axes): dicts with positions, indices, material name and
    extras, node and mesh names, and uv when present."""
    js, bufs = load(path)
    out = []
    scene = js.get("scenes", [{"nodes": list(range(len(js.get("nodes", []))))}])[js.get("scene", 0)]

    def visit(ni, M, path_names):
        node = js["nodes"][ni]
        W = M @ _trs(node)
        names = path_names + [node.get("name", f"node{ni}")]
        if "mesh" in node:
            mesh = js["meshes"][node["mesh"]]
            inst = node.get("extensions", {}).get("EXT_mesh_gpu_instancing")
            for p in mesh["primitives"]:
                if p.get("mode", 4) != 4:
                    continue
                pos = accessor(js, bufs, p["attributes"]["POSITION"]).astype(np.float64)
                if "indices" in p:
                    idx = accessor(js, bufs, p["indices"]).astype(np.int64).reshape(-1, 3)
                else:
                    idx = np.arange(len(pos)).reshape(-1, 3)
                uv = accessor(js, bufs, p["attributes"]["TEXCOORD_0"]).astype(np.float64) if "TEXCOORD_0" in p["attributes"] else None
                mat = js["materials"][p["material"]] if "material" in p and js.get("materials") else {}
                world = (np.c_[pos, np.ones(len(pos))] @ W.T)[:, :3]
                out.append({"positions": world, "indices": idx, "uv": uv, "material": mat.get("name", ""),
                            "material_extras": mat.get("extras", {}), "extras": p.get("extras", {}), "mesh": mesh.get("name", ""),
                            "node": "/".join(names), "node_extras": node.get("extras", {}), "instanced": inst is not None})
        for c in node.get("children", []):
            visit(c, W, names)

    for ni in scene["nodes"]:
        visit(ni, np.eye(4), [])
    return js, out


def inspect(path):
    """Structure, counts, bounds and problems of a GLB written by anyone."""
    problems = []
    try:
        js, prims = primitives(path)
    except Exception as e:  # noqa: BLE001 - report any decode failure
        return {"ok": False, "problems": [f"cannot read: {e}"]}
    tris = sum(len(p["indices"]) for p in prims)
    static = sum(len(p["indices"]) for p in prims if not p["instanced"])
    instances = 0
    for n in js.get("nodes", []):
        ext = n.get("extensions", {}).get("EXT_mesh_gpu_instancing")
        if ext:
            instances += js["accessors"][ext["attributes"]["TRANSLATION"]]["count"]
    allp = np.concatenate([p["positions"] for p in prims]) if prims else np.zeros((0, 3))
    for p in prims:
        if len(p["indices"]) and p["indices"].max() >= len(p["positions"]):
            problems.append(f"{p['node']}: index out of range")
        if not np.isfinite(p["positions"]).all():
            problems.append(f"{p['node']}: non-finite positions")
    mats_ = [m.get("name") for m in js.get("materials", [])]
    unknown = [m for m in mats_ if m not in mats.MATERIALS]
    return {"ok": not problems, "problems": problems, "nodes": len(js.get("nodes", [])), "meshes": len(js.get("meshes", [])),
            "primitives": len(prims), "triangles": int(tris), "triangles_static": int(static), "instances": int(instances), "materials": mats_, "unknown_materials": unknown,
            "bounds_gltf": [allp.min(axis=0).round(3).tolist(), allp.max(axis=0).round(3).tolist()] if len(allp) else None,
            "extensions_used": js.get("extensionsUsed", []), "images": len(js.get("images", []))}
