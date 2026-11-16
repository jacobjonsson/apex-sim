"""A small GeoTIFF reader: one band of float32 or int16, uncompressed or
Deflate, in strips or tiles, north-up with ModelPixelScale and
ModelTiepoint. Enough for the rasters track-import writes and most
open DEM services; anything else is reported, not guessed."""

import struct
import zlib

import numpy as np

TYPES = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 11: 4, 12: 8, 16: 8}


class Raster:
    def __init__(self, z, origin, pixel, epsg=None, nodata=None):
        self.z = z  # rows from the north (top) edge
        self.origin = origin  # (x, y) of the top-left corner
        self.pixel = pixel  # (dx, dy) > 0
        self.epsg = epsg
        self.nodata = nodata

    @property
    def rows(self):
        return self.z.shape[0]

    @property
    def cols(self):
        return self.z.shape[1]

    def sample(self, x, y):
        """Bilinear at pixel centres; NaN outside or at no-data."""
        u = (np.asarray(x) - self.origin[0]) / self.pixel[0] - 0.5
        v = (self.origin[1] - np.asarray(y)) / self.pixel[1] - 0.5
        inside = (u >= 0) & (v >= 0) & (u < self.cols - 1) & (v < self.rows - 1)
        u = np.clip(u, 0, self.cols - 1.0001)
        v = np.clip(v, 0, self.rows - 1.0001)
        i, j = v.astype(int), u.astype(int)
        fu, fv = u - j, v - i
        z = self.z
        out = z[i, j] * (1 - fu) * (1 - fv) + z[i, j + 1] * fu * (1 - fv) + z[i + 1, j] * (1 - fu) * fv + z[i + 1, j + 1] * fu * fv
        bad = ~inside
        if self.nodata is not None:
            for a, b in ((i, j), (i, j + 1), (i + 1, j), (i + 1, j + 1)):
                bad |= z[a, b] == self.nodata
        return np.where(bad, np.nan, out)


def read(path):
    with open(path, "rb") as f:
        d = f.read()
    bo = {b"II": "<", b"MM": ">"}.get(d[:2])
    if bo is None or struct.unpack(bo + "H", d[2:4])[0] != 42:
        raise ValueError(f"{path}: not a classic TIFF (BigTIFF is not supported)")
    (ifd,) = struct.unpack(bo + "I", d[4:8])
    (n,) = struct.unpack(bo + "H", d[ifd:ifd + 2])
    tags = {}
    for k in range(n):
        tag, typ, cnt, val = struct.unpack(bo + "HHI4s", d[ifd + 2 + 12 * k: ifd + 14 + 12 * k])
        size = TYPES.get(typ, 1) * cnt
        raw = val[:size] if size <= 4 else d[struct.unpack(bo + "I", val)[0]: struct.unpack(bo + "I", val)[0] + size]
        fmt = {1: "B", 2: "s", 3: "H", 4: "I", 5: "II", 11: "f", 12: "d", 16: "Q"}.get(typ, "B")
        if typ == 2:
            tags[tag] = raw.rstrip(b"\0").decode("latin-1")
        elif typ == 5:
            tags[tag] = struct.unpack(bo + "I" * (2 * cnt), raw)
        else:
            tags[tag] = struct.unpack(bo + fmt * cnt, raw)
    W, H = tags[256][0], tags[257][0]
    bits = tags.get(258, (32,))[0]
    fmt = tags.get(339, (1,))[0]
    comp = tags.get(259, (1,))[0]
    pred = tags.get(317, (1,))[0]
    if tags.get(277, (1,))[0] != 1:
        raise ValueError(f"{path}: {tags[277][0]} bands, expected 1")
    dtype = {(3, 32): "f4", (3, 64): "f8", (2, 16): "i2", (1, 16): "u2", (2, 32): "i4"}.get((fmt, bits))
    if dtype is None:
        raise ValueError(f"{path}: sample format {fmt} with {bits} bits unsupported")
    if comp not in (1, 8, 32946):
        raise ValueError(f"{path}: compression {comp} unsupported (uncompressed and Deflate only); convert it with GDAL")
    dt = np.dtype(bo + dtype)
    img = np.zeros((H, W), dtype=dt.newbyteorder("="))

    def decode(chunk, w, h):
        if comp in (8, 32946):
            chunk = zlib.decompress(chunk)
        a = np.frombuffer(chunk, dt, w * h).reshape(h, w)
        if pred == 2:
            a = np.cumsum(a.astype(np.int64), axis=1).astype(dt)
        elif pred == 3:
            raise ValueError(f"{path}: floating-point predictor unsupported")
        return a.astype(dt.newbyteorder("="))

    if 324 in tags:
        tw, th = tags[322][0], tags[323][0]
        offs, cnts = tags[324], tags[325]
        across = (W + tw - 1) // tw
        for k, (o, c) in enumerate(zip(offs, cnts)):
            r, cidx = divmod(k, across)
            a = decode(d[o:o + c], tw, th)
            y0, x0 = r * th, cidx * tw
            img[y0:min(H, y0 + th), x0:min(W, x0 + tw)] = a[:min(th, H - y0), :min(tw, W - x0)]
    else:
        rps = tags.get(278, (H,))[0]
        for k, (o, c) in enumerate(zip(tags[273], tags[279])):
            y0 = k * rps
            h = min(rps, H - y0)
            img[y0:y0 + h] = decode(d[o:o + c], W, h)
    scale = tags.get(33550)
    tie = tags.get(33922)
    if not scale or not tie:
        raise ValueError(f"{path}: no ModelPixelScale/ModelTiepoint (not georeferenced)")
    origin = (tie[3] - tie[0] * scale[0], tie[4] + tie[1] * scale[1])
    epsg = None
    keys = tags.get(34735)
    if keys:
        for i in range(4, len(keys), 4):
            if keys[i] in (3072, 2048) and keys[i + 1] == 0:
                epsg = keys[i + 3]
    nod = tags.get(42113)
    nodata = float(nod) if isinstance(nod, str) and nod.strip() else None
    return Raster(img.astype(np.float64), origin, (scale[0], scale[1]), epsg, nodata)
