//! A small baseline JPEG encoder (ITU T.81, JFIF) for the opaque map tiles
//! (photo, hillshade, asphalt, slope): YCbCr with 4:2:0 chroma, the
//! standard tables of annex K scaled by a quality as libjpeg scales them,
//! a separable floating-point DCT. A 256 px photo tile is ~20-30 KB this
//! way against 262 KB as an uncompressed PNG.

/// Natural (row-major) position of each zigzag index.
const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15,
    23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// Annex K quantization tables, natural order.
const LUMA_Q: [u16; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35,
    55, 64, 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];
const CHROMA_Q: [u16; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

/// Annex K Huffman tables: code counts per length 1..16, then the values.
const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1,
    0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75,
    0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8,
    0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];
const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09,
    0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
    0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74,
    0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6,
    0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];

/// Code and length of each value of a Huffman table.
struct Codes {
    code: [u16; 256],
    len: [u8; 256],
}

impl Codes {
    fn new(bits: &[u8; 16], vals: &[u8]) -> Self {
        let (mut code, mut len) = ([0u16; 256], [0u8; 256]);
        let (mut c, mut k) = (0u16, 0usize);
        for (l, &n) in bits.iter().enumerate() {
            for _ in 0..n {
                code[usize::from(vals[k])] = c;
                len[usize::from(vals[k])] = l as u8 + 1;
                c += 1;
                k += 1;
            }
            c <<= 1;
        }
        Self { code, len }
    }
}

/// Bits out, MSB first, with 0xFF stuffed.
struct Bits {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl Bits {
    fn put(&mut self, code: u32, len: u32) {
        if len == 0 {
            return;
        }
        self.acc = (self.acc << len) | (code & ((1 << len) - 1));
        self.n += len;
        while self.n >= 8 {
            let b = (self.acc >> (self.n - 8)) as u8;
            self.out.push(b);
            if b == 0xFF {
                self.out.push(0);
            }
            self.n -= 8;
        }
        self.acc &= (1 << self.n) - 1;
    }

    fn flush(&mut self) {
        if self.n > 0 {
            let pad = 8 - self.n;
            self.put((1 << pad) - 1, pad);
        }
    }
}

/// The DCT basis: `C[u][x] = c(u) / 2 * cos((2x + 1) u pi / 16)`.
fn basis() -> [[f32; 8]; 8] {
    let mut c = [[0.0f32; 8]; 8];
    for (u, row) in c.iter_mut().enumerate() {
        let cu = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
        for (x, v) in row.iter_mut().enumerate() {
            *v = 0.5 * cu * (((2 * x + 1) as f32 * u as f32 * std::f32::consts::PI) / 16.0).cos();
        }
    }
    c
}

/// A quality 1..100 table, as libjpeg scales annex K's (sent in zigzag).
fn scaled(table: &[u16; 64], quality: u8) -> [u16; 64] {
    let q = u32::from(quality.clamp(1, 100));
    let scale = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut out = [0u16; 64];
    for (o, &t) in out.iter_mut().zip(table) {
        *o = ((u32::from(t) * scale + 50) / 100).clamp(1, 255) as u16;
    }
    out
}

struct Encoder {
    basis: [[f32; 8]; 8],
    q: [[u16; 64]; 2],
    dc: [Codes; 2],
    ac: [Codes; 2],
    bits: Bits,
}

impl Encoder {
    /// One 8 x 8 block of samples (level-shifted) through the DCT,
    /// quantized and coded; `pred` is the component's last DC.
    fn block(&mut self, s: &[f32; 64], table: usize, pred: &mut i32) {
        let c = &self.basis;
        let mut tmp = [0.0f32; 64];
        for y in 0..8 {
            for u in 0..8 {
                tmp[y * 8 + u] = (0..8).map(|x| c[u][x] * s[y * 8 + x]).sum();
            }
        }
        let mut coef = [0i32; 64];
        for v in 0..8 {
            for u in 0..8 {
                let f: f32 = (0..8).map(|y| c[v][y] * tmp[y * 8 + u]).sum();
                coef[v * 8 + u] = (f / f32::from(self.q[table][v * 8 + u])).round() as i32;
            }
        }
        let diff = coef[0] - *pred;
        *pred = coef[0];
        let (size, val) = magnitude(diff);
        self.bits.put(u32::from(self.dc[table].code[size as usize]), u32::from(self.dc[table].len[size as usize]));
        self.bits.put(val, size);
        let mut run = 0;
        for &k in &ZIGZAG[1..] {
            let v = coef[k];
            if v == 0 {
                run += 1;
                continue;
            }
            while run > 15 {
                self.bits.put(u32::from(self.ac[table].code[0xF0]), u32::from(self.ac[table].len[0xF0]));
                run -= 16;
            }
            let (size, val) = magnitude(v);
            let sym = (run << 4) as usize | size as usize;
            self.bits.put(u32::from(self.ac[table].code[sym]), u32::from(self.ac[table].len[sym]));
            self.bits.put(val, size);
            run = 0;
        }
        if run > 0 {
            self.bits.put(u32::from(self.ac[table].code[0]), u32::from(self.ac[table].len[0]));
        }
    }
}

/// A coefficient's size category and its bits (negative ones as one's
/// complement).
fn magnitude(v: i32) -> (u32, u32) {
    if v == 0 {
        return (0, 0);
    }
    let size = 32 - v.unsigned_abs().leading_zeros();
    let bits = if v < 0 { (v - 1) as u32 & ((1 << size) - 1) } else { v as u32 };
    (size, bits)
}

/// Encode RGBA pixels (alpha ignored) as a baseline JPEG.
pub fn encode_rgba(w: usize, h: usize, rgba: &[u8], quality: u8) -> Vec<u8> {
    let (lq, cq) = (scaled(&LUMA_Q, quality), scaled(&CHROMA_Q, quality));
    let mut out = vec![0xFF, 0xD8];
    // JFIF APP0.
    out.extend([0xFF, 0xE0, 0, 16, b'J', b'F', b'I', b'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0]);
    for (id, t) in [(0u8, &lq), (1u8, &cq)] {
        out.extend([0xFF, 0xDB, 0, 67, id]);
        out.extend(ZIGZAG.iter().map(|&k| t[k] as u8));
    }
    out.extend([0xFF, 0xC0, 0, 17, 8]);
    out.extend((h as u16).to_be_bytes());
    out.extend((w as u16).to_be_bytes());
    out.extend([3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1]);
    for (class_id, bits, vals) in
        [(0x00u8, &DC_LUMA_BITS, &DC_VALS[..]), (0x10, &AC_LUMA_BITS, &AC_LUMA_VALS[..]), (0x01, &DC_CHROMA_BITS, &DC_VALS[..]), (0x11, &AC_CHROMA_BITS, &AC_CHROMA_VALS[..])]
    {
        out.extend([0xFF, 0xC4]);
        out.extend(((3 + 16 + vals.len()) as u16).to_be_bytes());
        out.push(class_id);
        out.extend_from_slice(bits);
        out.extend_from_slice(vals);
    }
    out.extend([0xFF, 0xDA, 0, 12, 3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);
    let mut enc = Encoder {
        basis: basis(),
        q: [lq, cq],
        dc: [Codes::new(&DC_LUMA_BITS, &DC_VALS), Codes::new(&DC_CHROMA_BITS, &DC_VALS)],
        ac: [Codes::new(&AC_LUMA_BITS, &AC_LUMA_VALS), Codes::new(&AC_CHROMA_BITS, &AC_CHROMA_VALS)],
        bits: Bits { out: Vec::with_capacity(w * h / 4), acc: 0, n: 0 },
    };
    let px = |x: usize, y: usize| {
        let k = 4 * (y.min(h - 1) * w + x.min(w - 1));
        let (r, g, b) = (f32::from(rgba[k]), f32::from(rgba[k + 1]), f32::from(rgba[k + 2]));
        [0.299 * r + 0.587 * g + 0.114 * b, -0.168_736 * r - 0.331_264 * g + 0.5 * b + 128.0, 0.5 * r - 0.418_688 * g - 0.081_312 * b + 128.0]
    };
    let mut pred = [0i32; 3];
    for my in (0..h).step_by(16) {
        for mx in (0..w).step_by(16) {
            let mut cb = [0.0f32; 64];
            let mut cr = [0.0f32; 64];
            for by in 0..2 {
                for bx in 0..2 {
                    let mut y = [0.0f32; 64];
                    for j in 0..8 {
                        for i in 0..8 {
                            let (x0, y0) = (mx + 8 * bx + i, my + 8 * by + j);
                            y[j * 8 + i] = px(x0, y0)[0] - 128.0;
                        }
                    }
                    enc.block(&y, 0, &mut pred[0]);
                }
            }
            for j in 0..8 {
                for i in 0..8 {
                    let (mut sb, mut sr) = (0.0, 0.0);
                    for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let p = px(mx + 2 * i + dx, my + 2 * j + dy);
                        sb += p[1];
                        sr += p[2];
                    }
                    cb[j * 8 + i] = 0.25 * sb - 128.0;
                    cr[j * 8 + i] = 0.25 * sr - 128.0;
                }
            }
            enc.block(&cb, 1, &mut pred[1]);
            enc.block(&cr, 1, &mut pred[2]);
        }
    }
    enc.bits.flush();
    out.extend_from_slice(&enc.bits.out);
    out.extend([0xFF, 0xD9]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An image with smooth gradients, edges and a size not a multiple of
    /// the 16 px blocks decodes (with the importer's decoder) close to
    /// what went in.
    #[test]
    fn encodes_what_the_decoder_reads_back() {
        let (w, h) = (40, 27);
        let mut rgba = vec![255u8; 4 * w * h];
        for y in 0..h {
            for x in 0..w {
                let k = 4 * (y * w + x);
                let v = if x < 20 { [(6 * x) as u8, (9 * y) as u8, 128] } else { [200, 40, 30] };
                rgba[k..k + 3].copy_from_slice(&v);
            }
        }
        let jpg = encode_rgba(w, h, &rgba, 90);
        let img = apex_track_import::jpeg::decode(&jpg).unwrap();
        assert_eq!((img.width, img.height), (w, h));
        let mut err = 0.0f64;
        for y in 0..h {
            for x in 0..w {
                for c in 0..3 {
                    err += (f64::from(img.rgb[3 * (y * w + x) + c]) - f64::from(rgba[4 * (y * w + x) + c])).powi(2);
                }
            }
        }
        let rms = (err / (3 * w * h) as f64).sqrt();
        assert!(rms < 8.0, "rms {rms}");
        // A flat area away from the edge is near exact.
        let k = 3 * (13 * w + 32);
        for (c, want) in [200, 40, 30].into_iter().enumerate() {
            assert!((i32::from(img.rgb[k + c]) - want).abs() <= 4, "{:?}", &img.rgb[k..k + 3]);
        }
        assert_eq!(magnitude(-3), (2, 0));
        assert_eq!(magnitude(5), (3, 5));
    }
}
