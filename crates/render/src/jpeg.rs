//! A JPEG decoder for the photo-scanned texture sets (`texture.rs`), with
//! no dependency, like `png.rs`: what Poly Haven and ambientCG serve.
//!
//! Read: Huffman-coded DCT JPEG, 8-bit samples, baseline and extended
//! sequential (SOF0, SOF1) and progressive (SOF2: spectral selection and
//! successive approximation, EOB runs); greyscale or three components
//! (YCbCr as JFIF says, or RGB when an Adobe marker says so) at any
//! sampling factors (4:4:4, 4:2:2, 4:2:0, ...); restart intervals. Not
//! read: arithmetic coding, lossless and hierarchical JPEG, 12-bit
//! samples, CMYK (no texture set comes so).
//!
//! The coefficients of every scan are gathered, then each block is
//! dequantised and inverse-transformed (a separable float IDCT). Chroma
//! is upsampled bilinearly between sample centres (for 2:1, libjpeg's
//! "fancy" triangle filter), then converted to RGB. Samples come out as
//! [`Image`]'s 16-bit (the byte times 257).
//!
//! [`encode_jpeg`] writes baseline files (4:2:0, Huffman tables fitted to
//! the image) for the stand-in sets; the tests also have it write
//! progressive files and restart markers.

use crate::png::Image;

/// Largest side a decoded image may have (as `png.rs`).
const MAX_SIDE: usize = 16_384;

/// Natural (row-major) position of the k-th coefficient in zigzag order.
pub(crate) const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
    30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// `c[x][u] = C(u) / 2 * cos((2x + 1) u pi / 16)`, C(0) = 1/sqrt 2, C(u) =
/// 1 otherwise: the orthonormal 8-point DCT's basis.
pub(crate) fn dct_basis() -> [[f32; 8]; 8] {
    std::array::from_fn(|x| {
        std::array::from_fn(|u| {
            let c = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
            0.5 * c * ((2 * x + 1) as f32 * u as f32 * std::f32::consts::PI / 16.0).cos()
        })
    })
}

/// A Huffman table (JPEG's canonical codes, at most 16 bits).
#[derive(Debug, Clone)]
struct Huffman {
    /// Per code length: the largest code (-1: none), the first code, and
    /// where its values start.
    maxcode: [i32; 17],
    mincode: [i32; 17],
    valptr: [usize; 17],
    values: Vec<u8>,
}

impl Huffman {
    fn new(counts: &[u8; 16], values: Vec<u8>) -> Result<Self, String> {
        let total: usize = counts.iter().map(|&c| usize::from(c)).sum();
        if total != values.len() || total > 256 {
            return Err("bad Huffman table".into());
        }
        let (mut maxcode, mut mincode, mut valptr) = ([-1i32; 17], [0i32; 17], [0usize; 17]);
        let (mut code, mut k) = (0i32, 0usize);
        for len in 1..=16 {
            let n = usize::from(counts[len - 1]);
            if n > 0 {
                valptr[len] = k;
                mincode[len] = code;
                code += n as i32;
                k += n;
                maxcode[len] = code - 1;
                if code > 1 << len {
                    return Err("bad Huffman table (over-full)".into());
                }
            }
            code <<= 1;
        }
        Ok(Self { maxcode, mincode, valptr, values })
    }

    fn decode(&self, b: &mut Bits) -> Result<u8, String> {
        let mut code = 0i32;
        for len in 1..=16 {
            code = (code << 1) | b.bit() as i32;
            if code <= self.maxcode[len] {
                return Ok(self.values[self.valptr[len] + (code - self.mincode[len]) as usize]);
            }
        }
        Err("bad Huffman code".into())
    }
}

/// Bits of entropy-coded data, most significant first, skipping the
/// stuffed zero after each 0xFF. At a marker (or the end) it reads zeros.
struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    acc: u32,
    n: u32,
    /// At a marker: `pos` is its 0xFF.
    at_marker: bool,
}

impl<'a> Bits<'a> {
    fn new(data: &'a [u8], pos: usize) -> Self {
        Self { data, pos, acc: 0, n: 0, at_marker: false }
    }

    fn fill(&mut self) {
        while self.n <= 24 {
            let mut byte = 0u8;
            if !self.at_marker && self.pos < self.data.len() {
                byte = self.data[self.pos];
                if byte == 0xFF {
                    match self.data.get(self.pos + 1) {
                        Some(0) => self.pos += 2,
                        _ => {
                            self.at_marker = true;
                            byte = 0;
                        }
                    }
                } else {
                    self.pos += 1;
                }
            }
            self.acc |= u32::from(byte) << (24 - self.n);
            self.n += 8;
        }
    }

    fn bit(&mut self) -> u32 {
        self.bits(1)
    }

    fn bits(&mut self, k: u32) -> u32 {
        if k == 0 {
            return 0;
        }
        if self.n < k {
            self.fill();
        }
        let v = self.acc >> (32 - k);
        self.acc <<= k;
        self.n -= k;
        v
    }

    /// `s` bits as a signed value (JPEG's EXTEND).
    fn signed(&mut self, s: u32) -> i32 {
        if s == 0 {
            return 0;
        }
        let v = self.bits(s) as i32;
        if v < 1 << (s - 1) { v - (1 << s) + 1 } else { v }
    }

    /// Past the next restart marker, the bit buffer emptied.
    fn restart(&mut self) -> Result<(), String> {
        self.acc = 0;
        self.n = 0;
        self.at_marker = false;
        while self.pos + 1 < self.data.len() {
            if self.data[self.pos] == 0xFF && (0xD0..=0xD7).contains(&self.data[self.pos + 1]) {
                self.pos += 2;
                return Ok(());
            }
            if self.data[self.pos] == 0xFF && !matches!(self.data[self.pos + 1], 0x00 | 0xFF) {
                break;
            }
            self.pos += 1;
        }
        Err("missing restart marker".into())
    }

    /// Where the next marker after the scan's data starts.
    fn end(&self) -> usize {
        let mut p = self.pos;
        while p + 1 < self.data.len() {
            if self.data[p] == 0xFF && !matches!(self.data[p + 1], 0x00 | 0xFF) && !(0xD0..=0xD7).contains(&self.data[p + 1]) {
                return p;
            }
            p += 1;
        }
        self.data.len()
    }
}

#[derive(Debug, Clone)]
struct Component {
    id: u8,
    h: usize,
    v: usize,
    tq: usize,
    /// Blocks per row and column, to whole MCUs.
    bw: usize,
    bh: usize,
    /// Blocks per row and column that hold the image (non-interleaved
    /// scans cover only these).
    cw: usize,
    ch: usize,
    /// bw * bh blocks of 64 coefficients, natural order.
    coefs: Vec<i32>,
}

#[derive(Debug, Clone)]
struct Frame {
    width: usize,
    height: usize,
    progressive: bool,
    comps: Vec<Component>,
    hmax: usize,
    vmax: usize,
    mcux: usize,
    mcuy: usize,
}

/// One scan's parameters.
struct Scan {
    comps: Vec<(usize, usize, usize)>, // (component index, DC table, AC table)
    ss: usize,
    se: usize,
    ah: u32,
    al: u32,
}

/// Decode a JPEG file (see the module docs for what is read).
pub fn decode_jpeg(file: &[u8]) -> Result<Image, String> {
    if !file.starts_with(&[0xFF, 0xD8]) {
        return Err("not a JPEG file".into());
    }
    let mut qt = [[0u16; 64]; 4];
    let (mut dc, mut ac): ([Option<Huffman>; 4], [Option<Huffman>; 4]) = Default::default();
    let mut frame: Option<Frame> = None;
    let mut restart = 0usize;
    let mut adobe_transform: Option<u8> = None;
    let mut at = 2;
    loop {
        // Fill bytes (0xFF 0xFF ...) may come before a marker.
        while at < file.len() && file[at] == 0xFF && file.get(at + 1) == Some(&0xFF) {
            at += 1;
        }
        if at + 2 > file.len() || file[at] != 0xFF {
            return Err(format!("expected a marker at byte {at}"));
        }
        let marker = file[at + 1];
        at += 2;
        if marker == 0xD9 {
            break;
        }
        if (0xD0..=0xD7).contains(&marker) || marker == 0x01 {
            continue;
        }
        let len = usize::from(u16::from_be_bytes([*file.get(at).ok_or("truncated")?, *file.get(at + 1).ok_or("truncated")?]));
        let seg = file.get(at + 2..at + len).ok_or("truncated segment")?;
        at += len;
        match marker {
            0xDB => {
                let mut s = seg;
                while !s.is_empty() {
                    let (pq, tq) = (s[0] >> 4, usize::from(s[0] & 15));
                    if tq > 3 {
                        return Err("bad quantisation table".into());
                    }
                    let n = if pq == 0 { 64 } else { 128 };
                    let t = s.get(1..1 + n).ok_or("truncated quantisation table")?;
                    for k in 0..64 {
                        qt[tq][ZIGZAG[k]] = if pq == 0 { u16::from(t[k]) } else { u16::from_be_bytes([t[2 * k], t[2 * k + 1]]) };
                    }
                    s = &s[1 + n..];
                }
            }
            0xC4 => {
                let mut s = seg;
                while !s.is_empty() {
                    let (tc, th) = (s[0] >> 4, usize::from(s[0] & 15));
                    let counts: [u8; 16] = s.get(1..17).ok_or("truncated Huffman table")?.try_into().expect("16 bytes");
                    let n: usize = counts.iter().map(|&c| usize::from(c)).sum();
                    let values = s.get(17..17 + n).ok_or("truncated Huffman table")?.to_vec();
                    if th > 3 || tc > 1 {
                        return Err("bad Huffman table".into());
                    }
                    let table = Some(Huffman::new(&counts, values)?);
                    if tc == 0 { dc[th] = table } else { ac[th] = table }
                    s = &s[17 + n..];
                }
            }
            0xDD => restart = usize::from(u16::from_be_bytes([seg[0], seg[1]])),
            0xEE if seg.starts_with(b"Adobe") && seg.len() >= 12 => adobe_transform = Some(seg[11]),
            0xC0..=0xC2 => frame = Some(parse_frame(seg, marker == 0xC2)?),
            0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => return Err(format!("JPEG type SOF{} is not read (only baseline, extended and progressive Huffman)", marker - 0xC0)),
            0xDA => {
                let f = frame.as_mut().ok_or("scan before the frame")?;
                let scan = parse_scan(seg, f)?;
                at = decode_scan(file, at, f, &scan, &dc, &ac, restart)?;
            }
            _ => {} // APPn, COM, ...
        }
    }
    let f = frame.ok_or("no frame")?;
    Ok(finish(&f, &qt, adobe_transform))
}

fn parse_frame(s: &[u8], progressive: bool) -> Result<Frame, String> {
    if s.len() < 6 || s[0] != 8 {
        return Err("only 8-bit JPEG is read".into());
    }
    let (height, width, n) = (usize::from(u16::from_be_bytes([s[1], s[2]])), usize::from(u16::from_be_bytes([s[3], s[4]])), usize::from(s[5]));
    if width == 0 || height == 0 || width > MAX_SIDE || height > MAX_SIDE {
        return Err(format!("{width} x {height}: each side must be 1 .. {MAX_SIDE}"));
    }
    if n != 1 && n != 3 {
        return Err(format!("{n} components (only greyscale and colour are read)"));
    }
    let mut comps = Vec::new();
    for c in s.get(6..6 + 3 * n).ok_or("truncated frame")?.as_chunks::<3>().0 {
        let (h, v) = (usize::from(c[1] >> 4), usize::from(c[1] & 15));
        if !(1..=4).contains(&h) || !(1..=4).contains(&v) || c[2] > 3 {
            return Err("bad component".into());
        }
        comps.push(Component { id: c[0], h, v, tq: usize::from(c[2]), bw: 0, bh: 0, cw: 0, ch: 0, coefs: Vec::new() });
    }
    let hmax = comps.iter().map(|c| c.h).max().unwrap_or(1);
    let vmax = comps.iter().map(|c| c.v).max().unwrap_or(1);
    let (mcux, mcuy) = (width.div_ceil(8 * hmax), height.div_ceil(8 * vmax));
    for c in &mut comps {
        (c.bw, c.bh) = (mcux * c.h, mcuy * c.v);
        (c.cw, c.ch) = ((width * c.h).div_ceil(hmax).div_ceil(8), (height * c.v).div_ceil(vmax).div_ceil(8));
        c.coefs = vec![0; c.bw * c.bh * 64];
    }
    Ok(Frame { width, height, progressive, comps, hmax, vmax, mcux, mcuy })
}

fn parse_scan(s: &[u8], f: &Frame) -> Result<Scan, String> {
    let n = usize::from(*s.first().ok_or("empty scan header")?);
    if s.len() < 1 + 2 * n + 3 || n == 0 || n > 4 {
        return Err("bad scan header".into());
    }
    let mut comps = Vec::new();
    for c in s[1..1 + 2 * n].as_chunks::<2>().0 {
        let i = f.comps.iter().position(|x| x.id == c[0]).ok_or("scan of an unknown component")?;
        comps.push((i, usize::from(c[1] >> 4) & 3, usize::from(c[1] & 15) & 3));
    }
    let p = &s[1 + 2 * n..];
    let (ss, se, ah, al) = (usize::from(p[0]), usize::from(p[1]), u32::from(p[2] >> 4), u32::from(p[2] & 15));
    let ok = if f.progressive { ss <= se && se < 64 && (ss > 0 || se == 0) && (ss == 0 || n == 1) && al < 14 } else { ss == 0 && se == 63 };
    if !ok {
        return Err("bad scan parameters".into());
    }
    Ok(Scan { comps, ss, se, ah, al })
}

/// Decode a scan's entropy-coded data from `at` into the frame's
/// coefficients; returns where the next marker starts.
fn decode_scan(file: &[u8], at: usize, f: &mut Frame, scan: &Scan, dc: &[Option<Huffman>; 4], ac: &[Option<Huffman>; 4], restart: usize) -> Result<usize, String> {
    let mut b = Bits::new(file, at);
    let mut preds = vec![0i32; scan.comps.len()];
    let mut eobrun = 0u32;
    let needs_dc = scan.ss == 0 && scan.ah == 0;
    let needs_ac = scan.se > 0;
    for &(_, d, a) in &scan.comps {
        if (needs_dc && dc[d].is_none()) || (needs_ac && ac[a].is_none()) {
            return Err("scan uses a Huffman table that is not defined".into());
        }
    }
    // Blocks in decoding order, as (scan component, block index).
    let units: Vec<Vec<(usize, usize)>> = if scan.comps.len() == 1 {
        let c = &f.comps[scan.comps[0].0];
        (0..c.ch).flat_map(|y| (0..c.cw).map(move |x| vec![(0, y * c.bw + x)])).collect()
    } else {
        let comps: Vec<&Component> = scan.comps.iter().map(|&(i, _, _)| &f.comps[i]).collect();
        (0..f.mcuy)
            .flat_map(|my| (0..f.mcux).map(move |mx| (mx, my)))
            .map(|(mx, my)| {
                let mut u = Vec::new();
                for (k, c) in comps.iter().enumerate() {
                    for v in 0..c.v {
                        for h in 0..c.h {
                            u.push((k, (my * c.v + v) * c.bw + mx * c.h + h));
                        }
                    }
                }
                u
            })
            .collect()
    };
    for (n, unit) in units.iter().enumerate() {
        if restart > 0 && n > 0 && n % restart == 0 {
            b.restart()?;
            preds.iter_mut().for_each(|p| *p = 0);
            eobrun = 0;
        }
        for &(k, block) in unit {
            let (ci, d, a) = scan.comps[k];
            let coefs: &mut [i32; 64] = (&mut f.comps[ci].coefs[64 * block..64 * block + 64]).try_into().expect("64 coefficients");
            if !f.progressive {
                let t = dc[d].as_ref().expect("checked").decode(&mut b)?;
                preds[k] += b.signed(u32::from(t));
                coefs[0] = preds[k];
                let ac = ac[a].as_ref().expect("checked");
                let mut i = 1;
                while i < 64 {
                    let rs = ac.decode(&mut b)?;
                    let (r, s) = (usize::from(rs >> 4), u32::from(rs & 15));
                    if s == 0 {
                        if r != 15 {
                            break;
                        }
                        i += 16;
                        continue;
                    }
                    i += r;
                    if i > 63 {
                        return Err("coefficient past the block".into());
                    }
                    coefs[ZIGZAG[i]] = b.signed(s);
                    i += 1;
                }
            } else if scan.ss == 0 {
                if scan.ah == 0 {
                    let t = dc[d].as_ref().expect("checked").decode(&mut b)?;
                    preds[k] += b.signed(u32::from(t));
                    coefs[0] = preds[k] << scan.al;
                } else if b.bit() == 1 {
                    coefs[0] |= 1 << scan.al;
                }
            } else if scan.ah == 0 {
                ac_first(&mut b, ac[a].as_ref().expect("checked"), coefs, scan, &mut eobrun)?;
            } else {
                ac_refine(&mut b, ac[a].as_ref().expect("checked"), coefs, scan, &mut eobrun)?;
            }
        }
    }
    Ok(b.end())
}

fn ac_first(b: &mut Bits, ac: &Huffman, coefs: &mut [i32; 64], scan: &Scan, eobrun: &mut u32) -> Result<(), String> {
    if *eobrun > 0 {
        *eobrun -= 1;
        return Ok(());
    }
    let mut k = scan.ss;
    while k <= scan.se {
        let rs = ac.decode(b)?;
        let (r, s) = (u32::from(rs >> 4), u32::from(rs & 15));
        if s == 0 {
            if r < 15 {
                *eobrun = (1 << r) - 1 + b.bits(r);
                break;
            }
            k += 16;
            continue;
        }
        k += r as usize;
        if k > 63 {
            return Err("coefficient past the block".into());
        }
        coefs[ZIGZAG[k]] = b.signed(s) * (1 << scan.al);
        k += 1;
    }
    Ok(())
}

/// A successive-approximation refinement of AC coefficients (as libjpeg's
/// `decode_mcu_AC_refine`).
fn ac_refine(b: &mut Bits, ac: &Huffman, coefs: &mut [i32; 64], scan: &Scan, eobrun: &mut u32) -> Result<(), String> {
    let (p1, m1) = (1i32 << scan.al, -1i32 << scan.al);
    let correct = |b: &mut Bits, c: &mut i32| {
        if b.bit() == 1 && *c & p1 == 0 {
            *c += if *c >= 0 { p1 } else { m1 };
        }
    };
    let mut k = scan.ss;
    if *eobrun == 0 {
        while k <= scan.se {
            let rs = ac.decode(b)?;
            let (mut r, s) = (i32::from(rs >> 4), rs & 15);
            let mut value = 0;
            if s != 0 {
                value = if b.bit() == 1 { p1 } else { m1 };
            } else if r != 15 {
                *eobrun = (1 << r) + b.bits(r as u32);
                break;
            }
            // Past the coefficients already nonzero (each takes a
            // correction bit) and r zero ones.
            while k <= scan.se {
                let c = &mut coefs[ZIGZAG[k]];
                if *c != 0 {
                    correct(b, c);
                } else {
                    r -= 1;
                    if r < 0 {
                        break;
                    }
                }
                k += 1;
            }
            if value != 0 {
                if k > scan.se {
                    return Err("coefficient past the band".into());
                }
                coefs[ZIGZAG[k]] = value;
            }
            k += 1;
        }
    }
    if *eobrun > 0 {
        while k <= scan.se {
            let c = &mut coefs[ZIGZAG[k]];
            if *c != 0 {
                correct(b, c);
            }
            k += 1;
        }
        *eobrun -= 1;
    }
    Ok(())
}

/// Dequantise, inverse-transform, upsample and convert to RGB.
fn finish(f: &Frame, qt: &[[u16; 64]; 4], adobe_transform: Option<u8>) -> Image {
    let basis = dct_basis();
    // Each component's samples at its own resolution (whole blocks).
    let planes: Vec<Vec<u8>> = f
        .comps
        .iter()
        .map(|c| {
            let q = &qt[c.tq];
            let stride = c.bw * 8;
            let mut out = vec![0u8; stride * c.bh * 8];
            for by in 0..c.bh {
                for bx in 0..c.bw {
                    let i = by * c.bw + bx;
                    let coef: [f32; 64] = std::array::from_fn(|k| (c.coefs[64 * i + k] * i32::from(q[k])) as f32);
                    // Rows (v along y) first: tmp[y][u] = sum_v c[y][v] F[v][u].
                    let mut tmp = [0.0f32; 64];
                    for y in 0..8 {
                        for u in 0..8 {
                            tmp[y * 8 + u] = (0..8).map(|v| basis[y][v] * coef[v * 8 + u]).sum();
                        }
                    }
                    for y in 0..8 {
                        for x in 0..8 {
                            let s: f32 = (0..8).map(|u| basis[x][u] * tmp[y * 8 + u]).sum();
                            out[(by * 8 + y) * stride + bx * 8 + x] = (s + 128.0).round().clamp(0.0, 255.0) as u8;
                        }
                    }
                }
            }
            out
        })
        .collect();
    let (w, h) = (f.width, f.height);
    // A component's sample at image pixel (x, y): bilinear between its
    // sample centres (clamped at the image's edge).
    let sample = |k: usize, x: usize, y: usize| -> f32 {
        let c = &f.comps[k];
        let p = &planes[k];
        let stride = c.bw * 8;
        if c.h == f.hmax && c.v == f.vmax {
            return f32::from(p[y * stride + x]);
        }
        let (sw, sh) = ((w * c.h).div_ceil(f.hmax), (h * c.v).div_ceil(f.vmax));
        let sx = ((x as f32 + 0.5) * c.h as f32 / f.hmax as f32 - 0.5).clamp(0.0, (sw - 1) as f32);
        let sy = ((y as f32 + 0.5) * c.v as f32 / f.vmax as f32 - 0.5).clamp(0.0, (sh - 1) as f32);
        let (x0, y0) = (sx.floor() as usize, sy.floor() as usize);
        let (x1, y1) = ((x0 + 1).min(sw - 1), (y0 + 1).min(sh - 1));
        let (tx, ty) = (sx - x0 as f32, sy - y0 as f32);
        let at = |x: usize, y: usize| f32::from(p[y * stride + x]);
        let top = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * tx;
        let bottom = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * tx;
        top + (bottom - top) * ty
    };
    let byte = |v: f32| (v.round().clamp(0.0, 255.0) as u16) * 257;
    if f.comps.len() == 1 {
        let samples = (0..w * h).map(|i| byte(sample(0, i % w, i / w))).collect();
        return Image { width: w, height: h, channels: 1, samples };
    }
    // JFIF: YCbCr; an Adobe marker with transform 0: RGB as it is.
    let ycc = adobe_transform != Some(0);
    let mut samples = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for x in 0..w {
            let (a, b, c) = (sample(0, x, y), sample(1, x, y), sample(2, x, y));
            if ycc {
                let (cb, cr) = (b - 128.0, c - 128.0);
                samples.extend([byte(a + 1.402 * cr), byte(a - 0.344_136 * cb - 0.714_136 * cr), byte(a + 1.772 * cb)]);
            } else {
                samples.extend([byte(a), byte(b), byte(c)]);
            }
        }
    }
    Image { width: w, height: h, channels: 3, samples }
}

// ---------------------------------------------------------------------------
// Encoding: baseline (with restarts) and progressive (spectral selection
// and successive approximation, as libjpeg's default progression), with
// Huffman tables built per scan from its symbols. For stand-ins and test
// files; the progressive and restart paths are for the tests.

/// What a scan's entropy-coded data holds, before Huffman coding.
enum Token {
    Sym(usize, u8),
    Bits(u32, u32),
    Restart(u8),
}

/// Code lengths per JPEG's Annex K.2 (as libjpeg's
/// `jpeg_gen_optimal_table`): counts per length and the values.
fn optimal_table(freq: &[u64; 256]) -> ([u8; 16], Vec<u8>) {
    let mut f: Vec<u64> = freq.to_vec();
    f.push(1); // a pseudo-symbol, so no code is all ones
    let mut size = [0usize; 257];
    let mut others = [-1i64; 257];
    loop {
        let pick = |f: &[u64], skip: Option<usize>| {
            let mut best: Option<usize> = None;
            for i in 0..257 {
                if f[i] > 0 && Some(i) != skip && best.is_none_or(|b| f[i] <= f[b]) {
                    best = Some(i);
                }
            }
            best
        };
        let Some(mut c1) = pick(&f, None) else { break };
        let Some(mut c2) = pick(&f, Some(c1)) else { break };
        f[c1] += f[c2];
        f[c2] = 0;
        size[c1] += 1;
        while others[c1] >= 0 {
            c1 = others[c1] as usize;
            size[c1] += 1;
        }
        others[c1] = c2 as i64;
        size[c2] += 1;
        while others[c2] >= 0 {
            c2 = others[c2] as usize;
            size[c2] += 1;
        }
    }
    let mut bits = [0i64; 33];
    for &s in &size {
        if s > 0 {
            bits[s] += 1;
        }
    }
    for i in (17..=32).rev() {
        while bits[i] > 0 {
            let mut j = i - 2;
            while bits[j] == 0 {
                j -= 1;
            }
            bits[i] -= 2;
            bits[i - 1] += 1;
            bits[j + 1] += 2;
            bits[j] -= 1;
        }
    }
    let mut i = 16;
    while bits[i] == 0 {
        i -= 1;
    }
    bits[i] -= 1;
    let counts = std::array::from_fn(|k| bits[k + 1] as u8);
    // Values by code length (as given out), then symbol.
    let mut values = Vec::new();
    let mut order: Vec<usize> = (0..256).filter(|&s| size[s] > 0).collect();
    order.sort_by_key(|&s| (size[s], s));
    values.extend(order.iter().map(|&s| s as u8));
    // The pseudo-symbol had the longest code: the lengths now fit.
    (counts, values)
}

/// Canonical codes for (counts, values): symbol -> (code, length).
fn codes(counts: &[u8; 16], values: &[u8]) -> [(u32, u32); 256] {
    let mut out = [(0, 0); 256];
    let (mut code, mut k) = (0u32, 0);
    for len in 1..=16 {
        for _ in 0..counts[len - 1] {
            out[usize::from(values[k])] = (code, len as u32);
            code += 1;
            k += 1;
        }
        code <<= 1;
    }
    out
}

struct Writer {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl Writer {
    fn bits(&mut self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.acc = (self.acc << 1) | ((v >> i) & 1);
            self.n += 1;
            if self.n == 8 {
                self.byte();
            }
        }
    }
    fn byte(&mut self) {
        let b = self.acc as u8;
        self.out.push(b);
        if b == 0xFF {
            self.out.push(0);
        }
        (self.acc, self.n) = (0, 0);
    }
    fn flush(&mut self) {
        while self.n != 0 {
            self.bits(1, 1);
        }
    }
}

fn segment(out: &mut Vec<u8>, marker: u8, data: &[u8]) {
    out.extend([0xFF, marker]);
    out.extend(((data.len() + 2) as u16).to_be_bytes());
    out.extend(data);
}

/// Bits needed for |v|, and v's bits as JPEG codes them.
fn category(v: i32) -> (u32, u32) {
    let n = 32 - v.unsigned_abs().leading_zeros();
    let bits = if v < 0 { (v - 1) as u32 & ((1 << n) - 1) } else { v as u32 };
    (n, bits)
}

/// Tables per scan from its tokens, then the scan written.
fn write_scan(out: &mut Vec<u8>, header: &[u8], tokens: &[Token], tables: &[(u8, usize)]) {
    // tables: (DHT class/id byte, token table index)
    let mut all_codes = Vec::new();
    for &(id, t) in tables {
        let mut freq = [0u64; 256];
        for tok in tokens {
            if let Token::Sym(k, s) = tok
                && *k == t
            {
                freq[usize::from(*s)] += 1;
            }
        }
        let (counts, values) = optimal_table(&freq);
        let mut seg = vec![id];
        seg.extend(counts);
        seg.extend(&values);
        segment(out, 0xC4, &seg);
        all_codes.push((t, codes(&counts, &values)));
    }
    segment(out, 0xDA, header);
    let mut w = Writer { out: Vec::new(), acc: 0, n: 0 };
    for tok in tokens {
        match *tok {
            Token::Sym(t, s) => {
                let c = all_codes.iter().find(|(k, _)| *k == t).expect("table").1[usize::from(s)];
                assert!(c.1 > 0, "symbol {s} has no code");
                w.bits(c.0, c.1);
            }
            Token::Bits(v, n) => w.bits(v, n),
            Token::Restart(k) => {
                w.flush();
                w.out.extend([0xFF, 0xD0 + k]);
            }
        }
    }
    w.flush();
    out.extend(w.out);
}

/// How a file is made.
#[derive(Debug, Clone, Copy)]
struct Options {
    grey: bool,
    /// Chroma subsampled 2:1 both ways (4:2:0).
    subsample: bool,
    /// The standard tables (Annex K) scaled to this quality (1 .. 100, as
    /// libjpeg's); None: 1 throughout (near lossless).
    quality: Option<u8>,
    progressive: bool,
    /// Restart interval in MCUs (sequential only), 0: none.
    restart: usize,
}

/// Annex K's luminance and chrominance quantisation tables, row by row.
const STANDARD_Q: [[u16; 64]; 2] = [
    [
        16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103,
        77, 24, 35, 55, 64, 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
    ],
    [
        17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    ],
];

/// An image (`width` x `height`, RGBA row by row, as `encode_png` takes)
/// as a baseline JPEG at `quality` (1 .. 100, libjpeg's scale), 4:2:0,
/// with Huffman tables fitted to it; greyscale if every pixel is grey.
/// For stand-in texture sets (`texture::stand_in`) in place of
/// downloads.
pub fn encode_jpeg(width: u32, height: u32, rgba: &[u8], quality: u8) -> Vec<u8> {
    let (w, h) = (width as usize, height as usize);
    assert_eq!(rgba.len(), 4 * w * h, "RGBA image of {w} x {h}");
    let rgb: Vec<[u8; 3]> = rgba.as_chunks::<4>().0.iter().map(|p| [p[0], p[1], p[2]]).collect();
    let grey = rgb.iter().all(|p| p[0] == p[1] && p[1] == p[2]);
    encode(&rgb, w, h, Options { grey, subsample: true, quality: Some(quality.clamp(1, 100)), progressive: false, restart: 0 })
}

/// An RGB image (w x h, row by row) as a JPEG file.
fn encode(rgb: &[[u8; 3]], w: usize, h: usize, o: Options) -> Vec<u8> {
    let n = if o.grey { 1 } else { 3 };
    let (hs, vs) = if o.subsample && !o.grey { (2, 2) } else { (1, 1) };
    // Component planes at full resolution, then the chroma averaged.
    let ycc: Vec<[f32; 3]> = rgb
        .iter()
        .map(|p| {
            let [r, g, b] = p.map(f32::from);
            let y = 0.299 * r + 0.587 * g + 0.114 * b;
            [y, 128.0 - 0.168_736 * r - 0.331_264 * g + 0.5 * b, 128.0 + 0.5 * r - 0.418_688 * g - 0.081_312 * b]
        })
        .collect();
    let (mcux, mcuy) = (w.div_ceil(8 * hs), h.div_ceil(8 * vs));
    // Quantisation per table (luminance, chrominance), as libjpeg scales
    // the standard ones.
    let q: [[u16; 64]; 2] = match o.quality {
        None => [[1; 64]; 2],
        Some(quality) => {
            let scale = if quality < 50 { 5000 / u32::from(quality) } else { 200 - 2 * u32::from(quality) };
            STANDARD_Q.map(|t| t.map(|v| ((u32::from(v) * scale + 50) / 100).clamp(1, 255) as u16))
        }
    };
    let basis = dct_basis();
    // Per component: (h, v, bw, bh, blocks of quantised coefficients).
    type Plane = (usize, usize, usize, usize, Vec<[i32; 64]>);
    let mut comps: Vec<Plane> = Vec::new();
    for k in 0..n {
        let (ch, cv) = if k == 0 { (hs, vs) } else { (1, 1) };
        let (fx, fy) = (hs / ch, vs / cv);
        let (bw, bh) = (mcux * ch, mcuy * cv);
        let px = |x: usize, y: usize| -> f32 {
            // The average over the fx x fy pixels, edges repeated.
            let mut s = 0.0;
            for dy in 0..fy {
                for dx in 0..fx {
                    s += ycc[(y * fy + dy).min(h - 1) * w + (x * fx + dx).min(w - 1)][k];
                }
            }
            s / (fx * fy) as f32
        };
        let mut blocks = Vec::new();
        for by in 0..bh {
            for bx in 0..bw {
                let f: [f32; 64] = std::array::from_fn(|i| px(bx * 8 + i % 8, by * 8 + i / 8) - 128.0);
                blocks.push(std::array::from_fn(|i| {
                    let (u, v) = (i % 8, i / 8);
                    let mut s = 0.0;
                    for y in 0..8 {
                        for x in 0..8 {
                            s += basis[x][u] * basis[y][v] * f[y * 8 + x];
                        }
                    }
                    (s / f32::from(q[usize::from(k > 0)][i])).round() as i32
                }));
            }
        }
        comps.push((ch, cv, bw, bh, blocks));
    }
    let mut out = vec![0xFF, 0xD8];
    segment(&mut out, 0xE0, b"JFIF\0\x01\x01\0\0\x01\0\x01\0\0");
    let mut dqt = Vec::new();
    for (id, t) in q.iter().enumerate().take(if o.grey { 1 } else { 2 }) {
        dqt.push(id as u8);
        dqt.extend((0..64).map(|k| t[ZIGZAG[k]] as u8));
    }
    segment(&mut out, 0xDB, &dqt);
    let mut sof = vec![8];
    sof.extend((h as u16).to_be_bytes());
    sof.extend((w as u16).to_be_bytes());
    sof.push(n as u8);
    for (k, c) in comps.iter().enumerate() {
        sof.extend([k as u8 + 1, (c.0 << 4 | c.1) as u8, u8::from(k > 0)]);
    }
    segment(&mut out, if o.progressive { 0xC2 } else { 0xC0 }, &sof);
    if o.restart > 0 {
        segment(&mut out, 0xDD, &(o.restart as u16).to_be_bytes());
    }
    // Blocks of an interleaved scan, MCU by MCU: (component, block).
    let interleaved: Vec<Vec<(usize, usize)>> = (0..mcuy)
        .flat_map(|my| (0..mcux).map(move |mx| (mx, my)))
        .map(|(mx, my)| comps.iter().enumerate().flat_map(|(k, c)| (0..c.1).flat_map(move |v| (0..c.0).map(move |hh| (k, (my * c.1 + v) * c.2 + mx * c.0 + hh)))).collect())
        .collect();
    // A component's own blocks (those over the image), for a
    // non-interleaved scan.
    let own = |k: usize| -> Vec<usize> {
        let c = &comps[k];
        let (cw, chh) = ((w * c.0).div_ceil(hs.max(1)).div_ceil(8), (h * c.1).div_ceil(vs.max(1)).div_ceil(8));
        let (cw, chh) = if n == 1 { (w.div_ceil(8), h.div_ceil(8)) } else { (cw, chh) };
        (0..chh).flat_map(|y| (0..cw).map(move |x| y * c.2 + x)).collect()
    };
    let header = |cs: &[(usize, u8)], ss: u8, se: u8, ah: u8, al: u8| {
        let mut s = vec![cs.len() as u8];
        for &(k, t) in cs {
            s.extend([k as u8 + 1, t]);
        }
        s.extend([ss, se, ah << 4 | al]);
        s
    };
    let table = |k: usize| usize::from(k > 0); // luma 0, chroma 1
    let dc_token = |tokens: &mut Vec<Token>, t: usize, diff: i32| {
        let (s, bits) = category(diff);
        tokens.push(Token::Sym(t, s as u8));
        tokens.push(Token::Bits(bits, s));
    };
    if !o.progressive {
        let mut tokens = Vec::new();
        let mut preds = vec![0; n];
        for (m, mcu) in interleaved.iter().enumerate() {
            if o.restart > 0 && m > 0 && m % o.restart == 0 {
                tokens.push(Token::Restart(((m / o.restart - 1) % 8) as u8));
                preds.iter_mut().for_each(|p| *p = 0);
            }
            for &(k, b) in mcu {
                let c = &comps[k].4[b];
                dc_token(&mut tokens, table(k), c[0] - preds[k]);
                preds[k] = c[0];
                let mut run = 0;
                for i in 1..64 {
                    let v = c[ZIGZAG[i]];
                    if v == 0 {
                        run += 1;
                        continue;
                    }
                    while run > 15 {
                        tokens.push(Token::Sym(2 + table(k), 0xF0));
                        run -= 16;
                    }
                    let (s, bits) = category(v);
                    tokens.push(Token::Sym(2 + table(k), (run << 4 | s) as u8));
                    tokens.push(Token::Bits(bits, s));
                    run = 0;
                }
                if run > 0 {
                    tokens.push(Token::Sym(2 + table(k), 0));
                }
            }
        }
        let cs: Vec<(usize, u8)> = (0..n).map(|k| (k, (table(k) as u8) << 4 | table(k) as u8)).collect();
        let mut tables = vec![(0x00, 0), (0x10, 2)];
        if n > 1 {
            tables.extend([(0x01, 1), (0x11, 3)]);
        }
        write_scan(&mut out, &header(&cs, 0, 63, 0, 0), &tokens, &tables);
    } else {
        // DC first (Al 1), interleaved.
        let dc_scan = |out: &mut Vec<u8>, refine: bool| {
            let mut tokens = Vec::new();
            let mut preds = vec![0; n];
            for mcu in &interleaved {
                for &(k, b) in mcu {
                    let v = comps[k].4[b][0];
                    if refine {
                        tokens.push(Token::Bits((v & 1) as u32, 1));
                    } else {
                        let t = v >> 1;
                        dc_token(&mut tokens, table(k), t - preds[k]);
                        preds[k] = t;
                    }
                }
            }
            let cs: Vec<(usize, u8)> = (0..n).map(|k| (k, (table(k) as u8) << 4)).collect();
            let tables: Vec<(u8, usize)> = if refine { vec![] } else if n > 1 { vec![(0x00, 0), (0x01, 1)] } else { vec![(0x00, 0)] };
            write_scan(out, &header(&cs, 0, 0, u8::from(refine), u8::from(!refine)), &tokens, &tables);
        };
        // AC scans of one component: first (ah 0) or refine.
        let ac_scan = |out: &mut Vec<u8>, k: usize, ss: usize, se: usize, ah: u32, al: u32| {
            let mut tokens = Vec::new();
            let mut eobrun = 0u32;
            let mut be: Vec<u32> = Vec::new();
            let emit_eobrun = |tokens: &mut Vec<Token>, eobrun: &mut u32, be: &mut Vec<u32>| {
                if *eobrun > 0 {
                    let nb = 31 - eobrun.leading_zeros();
                    tokens.push(Token::Sym(0, (nb << 4) as u8));
                    tokens.push(Token::Bits(*eobrun & ((1 << nb) - 1), nb));
                    *eobrun = 0;
                }
                tokens.extend(be.drain(..).map(|b| Token::Bits(b, 1)));
            };
            for b in own(k) {
                let c = &comps[k].4[b];
                if ah == 0 {
                    let mut r = 0;
                    for i in ss..=se {
                        let v = c[ZIGZAG[i]];
                        let t = (v.unsigned_abs() >> al) as i32;
                        if t == 0 {
                            r += 1;
                            continue;
                        }
                        emit_eobrun(&mut tokens, &mut eobrun, &mut be);
                        while r > 15 {
                            tokens.push(Token::Sym(0, 0xF0));
                            r -= 16;
                        }
                        let (s, bits) = category(if v < 0 { -t } else { t });
                        tokens.push(Token::Sym(0, (r << 4 | s) as u8));
                        tokens.push(Token::Bits(bits, s));
                        r = 0;
                    }
                    if r > 0 {
                        eobrun += 1;
                        if eobrun == 0x7FFF {
                            emit_eobrun(&mut tokens, &mut eobrun, &mut be);
                        }
                    }
                } else {
                    let abs: Vec<u32> = (0..64).map(|i| c[ZIGZAG[i]].unsigned_abs() >> al).collect();
                    let eob = (ss..=se).filter(|&i| abs[i] == 1).max().unwrap_or(0);
                    let (mut r, mut br) = (0u32, Vec::new());
                    for i in ss..=se {
                        let t = abs[i];
                        if t == 0 {
                            r += 1;
                            continue;
                        }
                        while r > 15 && i <= eob {
                            emit_eobrun(&mut tokens, &mut eobrun, &mut be);
                            tokens.push(Token::Sym(0, 0xF0));
                            r -= 16;
                            tokens.extend(br.drain(..).map(|b| Token::Bits(b, 1)));
                        }
                        if t > 1 {
                            br.push(t & 1);
                            continue;
                        }
                        emit_eobrun(&mut tokens, &mut eobrun, &mut be);
                        tokens.push(Token::Sym(0, (r << 4 | 1) as u8));
                        tokens.push(Token::Bits(u32::from(c[ZIGZAG[i]] >= 0), 1));
                        tokens.extend(br.drain(..).map(|b| Token::Bits(b, 1)));
                        r = 0;
                    }
                    if r > 0 || !br.is_empty() {
                        eobrun += 1;
                        be.append(&mut br);
                        if eobrun == 0x7FFF {
                            emit_eobrun(&mut tokens, &mut eobrun, &mut be);
                        }
                    }
                }
            }
            emit_eobrun(&mut tokens, &mut eobrun, &mut be);
            write_scan(out, &header(&[(k, 0)], ss as u8, se as u8, ah as u8, al as u8), &tokens, &[(0x10, 0)]);
        };
        // libjpeg's default progression for colour.
        dc_scan(&mut out, false);
        ac_scan(&mut out, 0, 1, 5, 0, 2);
        for k in 1..n {
            ac_scan(&mut out, k, 1, 63, 0, 1);
        }
        ac_scan(&mut out, 0, 6, 63, 0, 2);
        ac_scan(&mut out, 0, 1, 63, 2, 1);
        dc_scan(&mut out, true);
        for k in 1..n {
            ac_scan(&mut out, k, 1, 63, 1, 0);
        }
        ac_scan(&mut out, 0, 1, 63, 1, 0);
    }
    out.extend([0xFF, 0xD9]);
    out
}

#[cfg(test)]
mod tests {
    //! Test files come from the encoder above: no downloaded images.

    use super::*;

    /// A test picture: smooth colour gradients, a hard-edged stripe
    /// pattern (in red and blue), and noise.
    fn picture(w: usize, h: usize) -> Vec<[u8; 3]> {
        picture_with(w, h, false)
    }

    /// The picture with grey stripes (`grey`): its hard edges in the
    /// luminance only, as a ground scan has them.
    fn picture_with(w: usize, h: usize, grey: bool) -> Vec<[u8; 3]> {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                let noise = (seed >> 60) as i32 - 8;
                let stripe = if (x / 5 + y / 7) % 3 == 0 { 60 } else { 0 };
                let r = (40 + 150 * x / w) as i32 + stripe + noise;
                let g = (200 - 120 * y / h) as i32 + noise + if grey { stripe } else { 0 };
                let b = (60 + 80 * (x + y) / (w + h)) as i32 + stripe;
                [r, g, b].map(|v| v.clamp(0, 255) as u8)
            })
            .collect()
    }

    fn rgb_of(img: &Image) -> Vec<[u8; 3]> {
        (0..img.width * img.height)
            .map(|i| std::array::from_fn(|c| (img.samples[i * img.channels + c.min(img.channels - 1)] / 257) as u8))
            .collect()
    }

    /// (max, rms) per channel difference.
    fn error(a: &[[u8; 3]], b: &[[u8; 3]], channels: usize) -> (i32, f64) {
        let (mut max, mut sum) = (0, 0.0);
        for (p, q) in a.iter().zip(b) {
            for c in 0..channels {
                let d = i32::from(p[c]) - i32::from(q[c]);
                max = max.max(d.abs());
                sum += f64::from(d * d);
            }
        }
        (max, (sum / (a.len() * channels) as f64).sqrt())
    }

    const BASE: Options = Options { grey: false, subsample: false, quality: None, progressive: false, restart: 0 };

    /// Quantisation of 1 at 4:4:4: back within the rounding of the DCT
    /// and the colour conversion, at a size with partial blocks.
    #[test]
    fn near_lossless_files_round_trip() {
        let (w, h) = (37, 29);
        let rgb = picture(w, h);
        let img = decode_jpeg(&encode(&rgb, w, h, BASE)).unwrap();
        assert_eq!((img.width, img.height, img.channels), (w, h, 3));
        let (max, rms) = error(&rgb, &rgb_of(&img), 3);
        eprintln!("4:4:4, q 1: max {max}, rms {rms:.2}");
        assert!(max <= 3 && rms < 1.0, "max {max}, rms {rms:.2}");
    }

    /// Greyscale: one channel.
    #[test]
    fn greyscale_files_have_one_channel() {
        let (w, h) = (24, 17);
        let rgb = picture(w, h);
        let img = decode_jpeg(&encode(&rgb, w, h, Options { grey: true, ..BASE })).unwrap();
        assert_eq!(img.channels, 1);
        let lum: Vec<[u8; 3]> = rgb.iter().map(|p| [(0.299 * f32::from(p[0]) + 0.587 * f32::from(p[1]) + 0.114 * f32::from(p[2])).round() as u8; 3]).collect();
        let (max, _) = error(&lum, &rgb_of(&img), 1);
        assert!(max <= 1, "max {max}");
    }

    /// At 4:2:0 (what a texture set's JPEG is like), with its hard edges
    /// in the luminance: near lossless, only the chroma's halved
    /// resolution shows (smoothly upsampled); with the standard table
    /// (quality 50, for the chroma too) a typical JPEG error: about 29 dB
    /// on this small, busy picture, its noise (+-8) mostly gone.
    #[test]
    fn lossy_subsampled_files_decode_close() {
        let (w, h) = (64, 48);
        let rgb = picture_with(w, h, true);
        let img = decode_jpeg(&encode(&rgb, w, h, Options { subsample: true, ..BASE })).unwrap();
        let (max, rms) = error(&rgb, &rgb_of(&img), 3);
        eprintln!("4:2:0, q 1: max {max}, rms {rms:.2}");
        assert!(rms < 3.0 && max <= 12, "max {max}, rms {rms:.2}");
        let img = decode_jpeg(&encode(&rgb, w, h, Options { subsample: true, quality: Some(50), ..BASE })).unwrap();
        let (max, rms) = error(&rgb, &rgb_of(&img), 3);
        eprintln!("4:2:0, standard table: max {max}, rms {rms:.2}");
        assert!(rms < 11.0 && max < 50, "max {max}, rms {rms:.2}");
    }

    /// Progressive files (DC and AC in bands, refined bit by bit, EOB
    /// runs) and files with restart markers decode to exactly what the
    /// same image does sequentially.
    #[test]
    fn progressive_and_restart_files_match_sequential() {
        let (w, h) = (53, 41);
        let rgb = picture(w, h);
        for base in [BASE, Options { subsample: true, quality: Some(50), ..BASE }, Options { grey: true, quality: Some(50), ..BASE }] {
            let sequential = decode_jpeg(&encode(&rgb, w, h, base)).unwrap();
            let progressive = decode_jpeg(&encode(&rgb, w, h, Options { progressive: true, ..base })).unwrap();
            assert_eq!(progressive.samples, sequential.samples, "progressive");
            for restart in [1, 3, 7] {
                let r = decode_jpeg(&encode(&rgb, w, h, Options { restart, ..base })).unwrap();
                assert_eq!(r.samples, sequential.samples, "restart every {restart}");
            }
        }
    }

    /// The canonical codes the decoder builds from a table.
    #[test]
    fn huffman_tables_decode_their_codes() {
        let mut freq = [0u64; 256];
        for (s, f) in [(0, 50u64), (1, 20), (2, 20), (17, 5), (0xF0, 1), (200, 1), (201, 1)] {
            freq[s] = f;
        }
        let (counts, values) = optimal_table(&freq);
        let c = codes(&counts, &values);
        let mut w = Writer { out: Vec::new(), acc: 0, n: 0 };
        let message = [0u8, 17, 1, 0xF0, 200, 2, 0, 201];
        for &s in &message {
            w.bits(c[usize::from(s)].0, c[usize::from(s)].1);
        }
        w.flush();
        let table = Huffman::new(&counts, values).unwrap();
        let mut b = Bits::new(&w.out, 0);
        for &s in &message {
            assert_eq!(table.decode(&mut b).unwrap(), s);
        }
        assert!(c.iter().all(|&(code, len)| len == 0 || code != (1 << len) - 1), "no code is all ones");
    }

    /// `encode_jpeg` (the stand-ins' files): grey images as greyscale,
    /// colour as 4:2:0 with a table each for luminance and chrominance;
    /// close at quality 95, closer than at 50.
    #[test]
    fn stand_in_files_round_trip() {
        let (w, h) = (48, 40);
        let rgb = picture_with(w, h, true);
        let rgba: Vec<u8> = rgb.iter().flat_map(|p| [p[0], p[1], p[2], 255]).collect();
        let file = encode_jpeg(w as u32, h as u32, &rgba, 95);
        let dqt = file.windows(2).position(|m| m == [0xFF, 0xDB]).unwrap();
        assert_eq!(u16::from_be_bytes([file[dqt + 2], file[dqt + 3]]), 2 + 2 * 65, "two tables");
        let img = decode_jpeg(&file).unwrap();
        assert_eq!(img.channels, 3);
        let (max95, rms95) = error(&rgb, &rgb_of(&img), 3);
        let (_, rms50) = error(&rgb, &rgb_of(&decode_jpeg(&encode_jpeg(w as u32, h as u32, &rgba, 50)).unwrap()), 3);
        eprintln!("quality 95: max {max95}, rms {rms95:.2}; quality 50: rms {rms50:.2}");
        assert!(rms95 < 4.0 && rms95 < rms50, "rms {rms95:.2} at 95, {rms50:.2} at 50");
        let grey: Vec<u8> = rgb.iter().flat_map(|p| [p[1], p[1], p[1], 255]).collect();
        let img = decode_jpeg(&encode_jpeg(w as u32, h as u32, &grey, 95)).unwrap();
        assert_eq!(img.channels, 1);
        let want: Vec<[u8; 3]> = rgb.iter().map(|p| [p[1]; 3]).collect();
        let (max, rms) = error(&want, &rgb_of(&img), 1);
        assert!(rms < 2.0 && max < 12, "grey: max {max}, rms {rms:.2}");
    }

    #[test]
    fn unsupported_files_are_refused() {
        assert!(decode_jpeg(b"\x89PNG").unwrap_err().contains("not a JPEG"));
        let rgb = picture(8, 8);
        let mut f = encode(&rgb, 8, 8, BASE);
        // Make the frame arithmetic-coded (SOF9).
        let sof = f.windows(2).position(|w| w == [0xFF, 0xC0]).unwrap();
        f[sof + 1] = 0xC9;
        assert!(decode_jpeg(&f).unwrap_err().contains("SOF9"));
        assert!(decode_jpeg(&f[..20]).is_err());
    }
}
