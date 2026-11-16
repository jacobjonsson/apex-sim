"""PNG encode and decode (8-bit, non-interlaced), numpy and zlib only."""

import struct
import zlib

import numpy as np


def _chunk(tag, data):
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)


def encode(img, level=6):
    """img: (h, w) gray, (h, w, 3) RGB or (h, w, 4) RGBA; float in 0..1
    or uint8."""
    a = np.asarray(img)
    if a.dtype != np.uint8:
        a = (np.clip(a, 0, 1) * 255 + 0.5).astype(np.uint8)
    if a.ndim == 2:
        a = a[..., None]
    h, w, c = a.shape
    ctype = {1: 0, 3: 2, 4: 6}[c]
    raw = np.concatenate([np.zeros((h, 1), np.uint8), a.reshape(h, w * c)], axis=1).tobytes()
    return (b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, ctype, 0, 0, 0))
            + _chunk(b"IDAT", zlib.compress(raw, level)) + _chunk(b"IEND", b""))


def write(path, img, level=6):
    with open(path, "wb") as f:
        f.write(encode(img, level))


def decode(data):
    """-> uint8 array (h, w, c) with c = 1, 3 or 4 (palette expanded)."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    off, idat, plte, trns = 8, [], None, None
    w = h = depth = ctype = interlace = None
    while off < len(data):
        (ln,) = struct.unpack_from(">I", data, off)
        tag = data[off + 4: off + 8]
        body = data[off + 8: off + 8 + ln]
        if tag == b"IHDR":
            w, h, depth, ctype, _, _, interlace = struct.unpack(">IIBBBBB", body)
        elif tag == b"IDAT":
            idat.append(body)
        elif tag == b"PLTE":
            plte = np.frombuffer(body, np.uint8).reshape(-1, 3)
        elif tag == b"tRNS":
            trns = np.frombuffer(body, np.uint8)
        elif tag == b"IEND":
            break
        off += 12 + ln
    if depth != 8 or interlace:
        raise ValueError(f"unsupported PNG (bit depth {depth}, interlace {interlace}): convert to 8-bit non-interlaced")
    c = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ctype]
    raw = np.frombuffer(zlib.decompress(b"".join(idat)), np.uint8)
    stride = w * c
    rows = raw.reshape(h, stride + 1)
    out = np.zeros((h, stride), np.int32)
    prev = np.zeros(stride, np.int32)
    for y in range(h):
        f = rows[y, 0]
        line = rows[y, 1:].astype(np.int32)
        if f == 0:
            cur = line
        elif f == 1:
            cur = np.cumsum(line.reshape(w, c), axis=0).reshape(stride) & 255
        elif f == 2:
            cur = (line + prev) & 255
        elif f == 3:
            cur = line.copy()
            for x in range(stride):
                left = cur[x - c] if x >= c else 0
                cur[x] = (cur[x] + ((left + prev[x]) >> 1)) & 255
        elif f == 4:
            cur = line.copy()
            for x in range(stride):
                a = cur[x - c] if x >= c else 0
                b = prev[x]
                cc = prev[x - c] if x >= c else 0
                p = a + b - cc
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - cc)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else cc)
                cur[x] = (cur[x] + pr) & 255
        else:
            raise ValueError(f"bad PNG filter {f}")
        out[y] = cur
        prev = cur
    img = out.astype(np.uint8).reshape(h, w, c)
    if ctype == 3:
        rgb = plte[img[..., 0]]
        if trns is not None:
            alpha = np.full(len(plte), 255, np.uint8)
            alpha[:len(trns)] = trns
            return np.concatenate([rgb, alpha[img[..., 0]][..., None]], axis=-1)
        return rgb
    if ctype == 4:
        return np.concatenate([np.repeat(img[..., :1], 3, -1), img[..., 1:]], axis=-1)
    return img


def read(path):
    """Any image OpenImageIO reads (PNG, JPEG, TIFF...) when it is there
    (Blender's Python has it), else PNG by this module. uint8 (h, w, c)."""
    try:
        import OpenImageIO as oiio  # noqa: N813
        inp = oiio.ImageInput.open(path)
        if inp:
            px = inp.read_image(oiio.UINT8)
            inp.close()
            if px is not None:
                a = np.asarray(px, dtype=np.uint8)
                return a if a.ndim == 3 else a[..., None]
    except ImportError:
        pass
    with open(path, "rb") as f:
        return decode(f.read())
