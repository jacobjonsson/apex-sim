//! A small baseline JPEG decoder (ITU T.81, APE-316): what PDOK's aerial
//! photo service sends (it serves JPEG only). Sequential DCT with Huffman
//! coding, 8-bit samples (SOF0, and SOF1 which is the same with more
//! tables), one component (grey) or three (YCbCr, JFIF), any sampling
//! factors (PDOK's are 4:2:0), restart intervals, one scan or one per
//! component. Progressive, lossless, arithmetic-coded and 12-bit files are
//! refused.
//!
//! It follows libjpeg's defaults where they show in the pixels: chroma is
//! upsampled with its "fancy" triangle filter (2x across, 2x across and
//! down) and converted to RGB with its fixed-point coefficients; the IDCT
//! is a separable one in floating point (libjpeg's integer one agrees to a
//! level or so). Huffman codes are read through a 9-bit table, longer ones
//! code length by code length.

/// A decoded image: `rgb` row by row from the top-left, 3 bytes a pixel.
#[derive(Debug, Clone)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

/// Zigzag position -> natural (row-major) position in the 8 x 8 block.
const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15,
    23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// Bits of the fast Huffman lookup.
const FAST: u32 = 9;

/// One Huffman table (T.81 annex C), with a lookup on the next `FAST` bits.
#[derive(Clone)]
struct Huffman {
    /// Indexed by the next FAST bits: (code length << 8) | value, 0 when the
    /// code is longer.
    fast: Vec<u16>,
    /// Largest code of each length (-1: none), and where its values start.
    maxcode: [i32; 17],
    mincode: [i32; 17],
    valptr: [usize; 17],
    values: Vec<u8>,
}

impl Huffman {
    fn new(counts: &[u8; 16], values: &[u8]) -> Result<Self, String> {
        if counts.iter().map(|&c| usize::from(c)).sum::<usize>() != values.len() {
            return Err("JPEG: Huffman table counts do not match its values".into());
        }
        let mut h = Self { fast: vec![0; 1 << FAST], maxcode: [-1; 17], mincode: [0; 17], valptr: [0; 17], values: values.to_vec() };
        let (mut code, mut k) = (0i32, 0usize);
        for len in 1..=16usize {
            let n = usize::from(counts[len - 1]);
            h.valptr[len] = k;
            h.mincode[len] = code;
            for _ in 0..n {
                if code >= 1 << len {
                    return Err("JPEG: Huffman table has too many codes".into());
                }
                if len as u32 <= FAST {
                    let shift = FAST - len as u32;
                    let first = (code as usize) << shift;
                    for e in &mut h.fast[first..first + (1 << shift)] {
                        *e = ((len as u16) << 8) | u16::from(values[k]);
                    }
                }
                code += 1;
                k += 1;
            }
            if n > 0 {
                h.maxcode[len] = code - 1;
            }
            code <<= 1;
        }
        Ok(h)
    }
}

/// The entropy-coded bits, most significant first, with the stuffed zero
/// after each 0xFF dropped. At a marker it feeds zeros and stops there.
struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    /// Bits left-aligned at bit 63.
    acc: u64,
    count: u32,
    /// A marker (or the end) was reached: `pos` is at it.
    at_marker: bool,
}

impl Bits<'_> {
    fn fill(&mut self) {
        while self.count <= 56 {
            let mut b = 0u8;
            if !self.at_marker {
                match self.data.get(self.pos) {
                    None => self.at_marker = true,
                    Some(&0xFF) => {
                        if self.data.get(self.pos + 1) == Some(&0x00) {
                            self.pos += 2;
                            b = 0xFF;
                        } else {
                            self.at_marker = true;
                        }
                    }
                    Some(&v) => {
                        self.pos += 1;
                        b = v;
                    }
                }
            }
            self.acc |= u64::from(b) << (56 - self.count);
            self.count += 8;
        }
    }

    fn bits(&mut self, n: u32) -> u32 {
        if n == 0 {
            return 0;
        }
        if self.count < n {
            self.fill();
        }
        let v = (self.acc >> (64 - n)) as u32;
        self.acc <<= n;
        self.count -= n;
        v
    }

    fn decode(&mut self, h: &Huffman) -> Result<u8, String> {
        if self.count < 16 {
            self.fill();
        }
        let e = h.fast[(self.acc >> (64 - FAST)) as usize];
        if e != 0 {
            let len = u32::from(e >> 8);
            self.acc <<= len;
            self.count -= len;
            return Ok(e as u8);
        }
        for len in FAST as usize + 1..=16 {
            let code = (self.acc >> (64 - len)) as i32;
            if code <= h.maxcode[len] {
                self.acc <<= len;
                self.count -= len as u32;
                return Ok(h.values[h.valptr[len] + (code - h.mincode[len]) as usize]);
            }
        }
        Err("JPEG: bad Huffman code".into())
    }

    /// A coefficient of `s` bits (T.81 F.2.2.1, EXTEND).
    fn extend(&mut self, s: u8) -> i32 {
        if s == 0 {
            return 0;
        }
        let v = self.bits(u32::from(s)) as i32;
        if v < 1 << (s - 1) { v - (1 << s) + 1 } else { v }
    }

    /// Past a restart marker: the buffered bits dropped, the marker skipped.
    fn restart(&mut self) -> Result<(), String> {
        self.acc = 0;
        self.count = 0;
        self.at_marker = false;
        while self.pos + 1 < self.data.len() && !(self.data[self.pos] == 0xFF && (0xD0..=0xD7).contains(&self.data[self.pos + 1])) {
            self.pos += 1;
        }
        if self.pos + 1 >= self.data.len() {
            return Err("JPEG: restart marker missing".into());
        }
        self.pos += 2;
        Ok(())
    }
}

/// A frame component and its decoded plane (padded to whole MCUs).
#[derive(Clone)]
struct Component {
    id: u8,
    h: usize,
    v: usize,
    quant: usize,
    /// Plane width (a multiple of 8) and rows; samples.
    stride: usize,
    rows: usize,
    plane: Vec<u8>,
    dc_pred: i32,
}

/// cos table for the IDCT: `IDCT[x][u]` = C(u) / 2 cos((2x + 1) u pi / 16).
fn idct_table() -> [[f32; 8]; 8] {
    let mut t = [[0.0f32; 8]; 8];
    for (x, row) in t.iter_mut().enumerate() {
        for (u, v) in row.iter_mut().enumerate() {
            let c = if u == 0 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
            *v = (0.5 * c * ((2 * x + 1) as f64 * u as f64 * std::f64::consts::PI / 16.0).cos()) as f32;
        }
    }
    t
}

/// The 8 x 8 inverse DCT of `coef` (natural order, dequantized), level
/// shifted and clamped into `out` at `stride`.
fn idct(coef: &[i32; 64], table: &[[f32; 8]; 8], out: &mut [u8], stride: usize) {
    if coef[1..].iter().all(|&c| c == 0) {
        let v = (coef[0] as f32 / 8.0 + 128.0).round().clamp(0.0, 255.0) as u8;
        for y in 0..8 {
            out[y * stride..y * stride + 8].fill(v);
        }
        return;
    }
    // Rows (along u for each v), then columns.
    let mut tmp = [0.0f32; 64];
    for v in 0..8 {
        let row = &coef[v * 8..v * 8 + 8];
        if row.iter().all(|&c| c == 0) {
            continue;
        }
        for x in 0..8 {
            tmp[v * 8 + x] = (0..8).map(|u| table[x][u] * row[u] as f32).sum();
        }
    }
    for x in 0..8 {
        for y in 0..8 {
            let s: f32 = (0..8).map(|v| table[y][v] * tmp[v * 8 + x]).sum();
            out[y * stride + x] = (s + 128.0).round().clamp(0.0, 255.0) as u8;
        }
    }
}

fn u16_at(b: &[u8], at: usize) -> Result<usize, String> {
    b.get(at..at + 2).map(|s| usize::from(s[0]) << 8 | usize::from(s[1])).ok_or_else(|| "JPEG: ends inside a segment".to_string())
}

/// Decodes a baseline JPEG into RGB (a grey image's three bytes equal).
pub fn decode(b: &[u8]) -> Result<Image, String> {
    if !b.starts_with(&[0xFF, 0xD8]) {
        return Err("not a JPEG file (no SOI marker)".into());
    }
    let mut quant = [[0i32; 64]; 4];
    let mut dc: [Option<Huffman>; 4] = [None, None, None, None];
    let mut ac: [Option<Huffman>; 4] = [None, None, None, None];
    let mut comps: Vec<Component> = Vec::new();
    let (mut width, mut height, mut hmax, mut vmax) = (0usize, 0usize, 1usize, 1usize);
    let mut restart_interval = 0usize;
    let mut scans = 0;
    let table = idct_table();
    let mut pos = 2;
    loop {
        // Skip fill bytes before a marker.
        while b.get(pos) == Some(&0xFF) && b.get(pos + 1) == Some(&0xFF) {
            pos += 1;
        }
        let (Some(&0xFF), Some(&marker)) = (b.get(pos), b.get(pos + 1)) else {
            return Err(format!("JPEG: expected a marker at byte {pos}"));
        };
        pos += 2;
        if marker == 0xD9 {
            break; // EOI
        }
        if (0xD0..=0xD7).contains(&marker) || marker == 0x01 {
            continue;
        }
        let len = u16_at(b, pos)?;
        let seg = b.get(pos + 2..pos + len).ok_or("JPEG: segment runs past the end")?;
        match marker {
            0xDB => {
                // Quantization tables: precision (0: 8-bit, 1: 16-bit) and id.
                let mut k = 0;
                while k < seg.len() {
                    let (p, id) = (seg[k] >> 4, usize::from(seg[k] & 15));
                    let n = if p == 0 { 64 } else { 128 };
                    let t = seg.get(k + 1..k + 1 + n).ok_or("JPEG: short quantization table")?;
                    let q = quant.get_mut(id).ok_or("JPEG: quantization table id over 3")?;
                    for i in 0..64 {
                        q[ZIGZAG[i]] = if p == 0 { i32::from(t[i]) } else { i32::from(t[2 * i]) << 8 | i32::from(t[2 * i + 1]) };
                    }
                    k += 1 + n;
                }
            }
            0xC4 => {
                let mut k = 0;
                while k < seg.len() {
                    let (class, id) = (seg[k] >> 4, usize::from(seg[k] & 15));
                    let counts: [u8; 16] = seg.get(k + 1..k + 17).and_then(|s| s.try_into().ok()).ok_or("JPEG: short Huffman table")?;
                    let n: usize = counts.iter().map(|&c| usize::from(c)).sum();
                    let values = seg.get(k + 17..k + 17 + n).ok_or("JPEG: short Huffman table")?;
                    let h = Some(Huffman::new(&counts, values)?);
                    match class {
                        0 => *dc.get_mut(id).ok_or("JPEG: Huffman table id over 3")? = h,
                        1 => *ac.get_mut(id).ok_or("JPEG: Huffman table id over 3")? = h,
                        _ => return Err("JPEG: bad Huffman table class".into()),
                    }
                    k += 17 + n;
                }
            }
            0xC0 | 0xC1 => {
                if seg.len() < 6 || seg[0] != 8 {
                    return Err(format!("JPEG: only 8-bit samples are supported (got {})", seg.first().copied().unwrap_or(0)));
                }
                height = u16_at(seg, 1)?;
                width = u16_at(seg, 3)?;
                let n = usize::from(seg[5]);
                if width == 0 || height == 0 || !(n == 1 || n == 3) || seg.len() < 6 + 3 * n {
                    return Err(format!("JPEG: need a sized image of 1 or 3 components (got {width} x {height}, {n})"));
                }
                for k in 0..n {
                    let c = &seg[6 + 3 * k..9 + 3 * k];
                    let (h, v) = (usize::from(c[1] >> 4), usize::from(c[1] & 15));
                    if !(1..=4).contains(&h) || !(1..=4).contains(&v) || c[2] > 3 {
                        return Err("JPEG: bad component sampling or table".into());
                    }
                    comps.push(Component { id: c[0], h, v, quant: usize::from(c[2]), stride: 0, rows: 0, plane: Vec::new(), dc_pred: 0 });
                }
                if n == 1 {
                    // One component: its sampling factors do not matter.
                    comps[0].h = 1;
                    comps[0].v = 1;
                }
                hmax = comps.iter().map(|c| c.h).max().unwrap_or(1);
                vmax = comps.iter().map(|c| c.v).max().unwrap_or(1);
                let (mcux, mcuy) = (width.div_ceil(8 * hmax), height.div_ceil(8 * vmax));
                for c in &mut comps {
                    c.stride = mcux * c.h * 8;
                    c.rows = mcuy * c.v * 8;
                    c.plane = vec![0; c.stride * c.rows];
                }
            }
            0xC2 | 0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => {
                return Err(format!("JPEG: only baseline (sequential Huffman) files are supported, this one is SOF{}", marker - 0xC0));
            }
            0xDD => restart_interval = u16_at(seg, 0)?,
            0xDA => {
                if comps.is_empty() {
                    return Err("JPEG: scan before the frame header".into());
                }
                let n = usize::from(*seg.first().ok_or("JPEG: empty scan header")?);
                let mut in_scan = Vec::with_capacity(n);
                for k in 0..n {
                    let (id, tables) = (*seg.get(1 + 2 * k).ok_or("JPEG: short scan header")?, *seg.get(2 + 2 * k).ok_or("JPEG: short scan header")?);
                    let ci = comps.iter().position(|c| c.id == id).ok_or("JPEG: scan names an unknown component")?;
                    let (td, ta) = (usize::from(tables >> 4), usize::from(tables & 15));
                    let d = dc.get(td).and_then(Option::as_ref).ok_or("JPEG: scan uses an undefined DC table")?.clone();
                    let a = ac.get(ta).and_then(Option::as_ref).ok_or("JPEG: scan uses an undefined AC table")?.clone();
                    in_scan.push((ci, d, a));
                }
                let start = pos + len;
                let end = scan(b, start, &mut comps, &in_scan, &quant, &table, (width, height, hmax, vmax), restart_interval)?;
                scans += 1;
                pos = end;
                continue;
            }
            _ => {} // APPn, COM and the rest: skipped
        }
        pos += len;
    }
    if scans == 0 {
        return Err("JPEG: no image data".into());
    }
    Ok(to_rgb(&comps, width, height, hmax, vmax))
}

/// Decodes one scan starting at `start`; returns where its data ends (the
/// next marker).
#[allow(clippy::too_many_arguments)]
fn scan(
    b: &[u8],
    start: usize,
    comps: &mut [Component],
    in_scan: &[(usize, Huffman, Huffman)],
    quant: &[[i32; 64]; 4],
    table: &[[f32; 8]; 8],
    (width, height, hmax, vmax): (usize, usize, usize, usize),
    restart_interval: usize,
) -> Result<usize, String> {
    let mut bits = Bits { data: b, pos: start, acc: 0, count: 0, at_marker: false };
    for c in comps.iter_mut() {
        c.dc_pred = 0;
    }
    // Interleaved: MCUs of h x v blocks of each component. One component:
    // its own blocks, one at a time, over its own (unpadded) size.
    let single = in_scan.len() == 1;
    let (mcux, mcuy) = if single {
        let c = &comps[in_scan[0].0];
        ((width * c.h).div_ceil(hmax).div_ceil(8), (height * c.v).div_ceil(vmax).div_ceil(8))
    } else {
        (width.div_ceil(8 * hmax), height.div_ceil(8 * vmax))
    };
    let mut coef = [0i32; 64];
    let total = mcux * mcuy;
    for m in 0..total {
        if restart_interval > 0 && m > 0 && m % restart_interval == 0 {
            bits.restart()?;
            for c in comps.iter_mut() {
                c.dc_pred = 0;
            }
        }
        let (mx, my) = (m % mcux, m / mcux);
        for (ci, dct, act) in in_scan {
            let c = &mut comps[*ci];
            let (bh, bv) = if single { (1, 1) } else { (c.h, c.v) };
            let q = &quant[c.quant];
            for by in 0..bv {
                for bx in 0..bh {
                    coef.fill(0);
                    let t = bits.decode(dct)?;
                    if t > 11 {
                        return Err("JPEG: bad DC difference size".into());
                    }
                    c.dc_pred += bits.extend(t);
                    coef[0] = c.dc_pred * q[0];
                    let mut k = 1;
                    while k < 64 {
                        let rs = bits.decode(act)?;
                        let (r, s) = (usize::from(rs >> 4), rs & 15);
                        if s == 0 {
                            if r == 15 {
                                k += 16;
                                continue;
                            }
                            break;
                        }
                        k += r;
                        if k > 63 {
                            return Err("JPEG: AC coefficients run past the block".into());
                        }
                        let z = ZIGZAG[k];
                        coef[z] = bits.extend(s) * q[z];
                        k += 1;
                    }
                    let (x, y) = ((mx * bh + bx) * 8, (my * bv + by) * 8);
                    let stride = c.stride;
                    idct(&coef, table, &mut c.plane[y * stride + x..], stride);
                }
            }
        }
    }
    // The data ends at the next marker other than a restart.
    let mut p = bits.pos;
    while p + 1 < b.len() && !(b[p] == 0xFF && b[p + 1] != 0x00 && !(0xD0..=0xD7).contains(&b[p + 1])) {
        p += 1;
    }
    Ok(p)
}

/// Each component brought up to full size (libjpeg's fancy upsampling for
/// 2x across, and 2x across and down; the nearest sample otherwise) and
/// converted to RGB.
fn to_rgb(comps: &[Component], width: usize, height: usize, hmax: usize, vmax: usize) -> Image {
    let full: Vec<Vec<u8>> = comps
        .iter()
        .map(|c| {
            let (cw, ch) = ((width * c.h).div_ceil(hmax), (height * c.v).div_ceil(vmax));
            let at = |x: usize, y: usize| i32::from(c.plane[y.min(ch - 1) * c.stride + x.min(cw - 1)]);
            let (sx, sy) = (hmax / c.h, vmax / c.v);
            let mut out = vec![0u8; width * height];
            for y in 0..height {
                for x in 0..width {
                    out[y * width + x] = match (sx, sy, hmax % c.h, vmax % c.v) {
                        (1, 1, 0, 0) => at(x, y) as u8,
                        (2, 1, 0, 0) => {
                            let i = x / 2;
                            let n = if x % 2 == 0 { i.saturating_sub(1) } else { i + 1 };
                            ((3 * at(i, y) + at(n, y) + if x % 2 == 0 { 1 } else { 2 }) >> 2) as u8
                        }
                        (2, 2, 0, 0) => {
                            let (i, j) = (x / 2, y / 2);
                            let nj = if y % 2 == 0 { j.saturating_sub(1) } else { j + 1 };
                            let col = |i: usize| 3 * at(i, j) + at(i, nj);
                            let ni = if x % 2 == 0 { i.saturating_sub(1) } else { i + 1 };
                            ((3 * col(i) + col(ni) + if x % 2 == 0 { 8 } else { 7 }) >> 4) as u8
                        }
                        _ => at(x * c.h / hmax, y * c.v / vmax) as u8,
                    };
                }
            }
            out
        })
        .collect();
    let mut rgb = vec![0u8; 3 * width * height];
    if full.len() == 1 {
        for (k, &g) in full[0].iter().enumerate() {
            rgb[3 * k..3 * k + 3].fill(g);
        }
        return Image { width, height, rgb };
    }
    // libjpeg's YCbCr -> RGB, in 16-bit fixed point.
    let fix = |x: f64| (x * 65536.0 + 0.5) as i32;
    let half = 1 << 15;
    for k in 0..width * height {
        let (y, cb, cr) = (i32::from(full[0][k]), i32::from(full[1][k]) - 128, i32::from(full[2][k]) - 128);
        let r = y + ((fix(1.402) * cr + half) >> 16);
        let g = y + ((-fix(0.344_14) * cb - fix(0.714_14) * cr + half) >> 16);
        let b = y + ((fix(1.772) * cb + half) >> 16);
        rgb[3 * k] = r.clamp(0, 255) as u8;
        rgb[3 * k + 1] = g.clamp(0, 255) as u8;
        rgb[3 * k + 2] = b.clamp(0, 255) as u8;
    }
    Image { width, height, rgb }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A real 40 x 60 tile of PDOK's 2024 aerial photo (layer
    /// `2024_orthoHR`, 0.1 m pixels, RD New E 97 627..97 631, N 489 294..489
    /// 300: across the north edge of Zandvoort's main straight), as the WMS
    /// serves it: baseline, 4:2:0, optimized Huffman tables. The known values
    /// are what Windows' own decoder (GDI+) gives: a column from the verge
    /// over the white line onto the asphalt, and the last row (the image's
    /// size is not a whole number of 16-pixel MCUs).
    #[test]
    fn decodes_a_real_pdok_tile() {
        const COL20: [[u8; 3]; 60] = [
            [181, 174, 155], [178, 171, 152], [174, 167, 149], [167, 160, 142], [156, 149, 131], [148, 141, 123], [149, 142, 126], [153, 146, 130],
            [171, 164, 148], [174, 167, 151], [171, 163, 150], [173, 165, 152], [184, 176, 163], [182, 174, 161], [172, 164, 153], [171, 163, 152],
            [174, 168, 154], [172, 169, 152], [173, 167, 153], [170, 164, 150], [170, 162, 151], [170, 162, 151], [172, 162, 153], [172, 162, 153],
            [171, 162, 155], [173, 164, 157], [227, 220, 214], [255, 252, 246], [255, 255, 250], [231, 230, 225], [177, 178, 173], [175, 176, 170],
            [176, 176, 168], [174, 174, 164], [172, 172, 162], [172, 172, 162], [172, 172, 164], [172, 172, 164], [170, 170, 162], [168, 168, 160],
            [168, 167, 162], [169, 168, 163], [170, 169, 165], [171, 170, 166], [171, 170, 166], [169, 168, 164], [167, 166, 162], [166, 165, 161],
            [166, 166, 164], [164, 166, 163], [164, 166, 163], [162, 164, 161], [161, 163, 160], [160, 162, 159], [159, 161, 158], [159, 161, 158],
            [158, 160, 157], [158, 160, 157], [158, 160, 157], [157, 159, 156],
        ];
        const ROW59: [[u8; 3]; 40] = [
            [156, 158, 155], [156, 158, 155], [156, 158, 155], [156, 158, 155], [156, 158, 155], [156, 158, 155], [156, 158, 155], [156, 158, 155],
            [157, 159, 156], [156, 158, 155], [155, 157, 154], [154, 156, 153], [154, 156, 153], [154, 156, 153], [155, 157, 154], [155, 157, 154],
            [157, 159, 156], [157, 159, 156], [157, 159, 156], [157, 159, 156], [157, 159, 156], [157, 159, 156], [157, 159, 156], [157, 159, 156],
            [158, 160, 157], [158, 160, 157], [158, 160, 157], [158, 160, 157], [158, 160, 157], [158, 160, 157], [158, 160, 157], [159, 161, 158],
            [153, 158, 152], [154, 159, 153], [154, 159, 153], [154, 159, 153], [154, 159, 153], [153, 158, 152], [152, 157, 151], [151, 156, 150],
        ];
        let img = decode(include_bytes!("../testdata/pdok_2024_40x60.jpg")).unwrap();
        assert_eq!((img.width, img.height, img.rgb.len()), (40, 60, 40 * 60 * 3));
        let px = |x: usize, y: usize| -> [u8; 3] { img.rgb[3 * (y * 40 + x)..3 * (y * 40 + x) + 3].try_into().unwrap() };
        let (mut sum, mut n) = (0u32, 0u32);
        for (got, want) in (0..60).map(|y| (px(20, y), COL20[y])).chain((0..40).map(|x| (px(x, 59), ROW59[x]))) {
            for c in 0..3 {
                let d = u32::from(got[c].abs_diff(want[c]));
                // libjpeg's integer IDCT and ours (floating point) differ by
                // a level now and then.
                assert!(d <= 2, "{got:?} vs {want:?}");
                sum += d;
                n += 1;
            }
        }
        assert!(f64::from(sum) / f64::from(n) < 0.1, "mean difference {}", f64::from(sum) / f64::from(n));
    }

    /// A small baseline encoder, to round-trip what PDOK does not send:
    /// grey, 4:4:4 and 4:2:2, restart intervals, 16-bit quantization tables
    /// and Huffman codes longer than the fast lookup. Its Huffman tables
    /// give the 12 DC categories 4-bit codes, the first 100 AC symbols 8-bit
    /// and the other 62 12-bit ones.
    struct Encoder {
        out: Vec<u8>,
        acc: u32,
        n: u32,
    }

    impl Encoder {
        fn put(&mut self, code: u32, len: u32) {
            for k in (0..len).rev() {
                self.acc = (self.acc << 1) | ((code >> k) & 1);
                self.n += 1;
                if self.n == 8 {
                    let b = self.acc as u8;
                    self.out.push(b);
                    if b == 0xFF {
                        self.out.push(0);
                    }
                    (self.acc, self.n) = (0, 0);
                }
            }
        }
        fn flush(&mut self) {
            while self.n != 0 {
                self.put(1, 1);
            }
        }
        fn segment(&mut self, marker: u8, body: &[u8]) {
            self.out.extend([0xFF, marker]);
            self.out.extend(((body.len() + 2) as u16).to_be_bytes());
            self.out.extend(body);
        }
    }

    fn ac_symbols() -> Vec<u8> {
        let mut s = vec![0x00, 0xF0];
        for r in 0..16u8 {
            for size in 1..=10u8 {
                s.push(r << 4 | size);
            }
        }
        s
    }

    /// (code, length) of each symbol of a table.
    fn codes(counts: &[u8; 16], values: &[u8]) -> std::collections::HashMap<u8, (u32, u32)> {
        let (mut map, mut code, mut k) = (std::collections::HashMap::new(), 0u32, 0);
        for len in 1..=16u32 {
            for _ in 0..counts[len as usize - 1] {
                map.insert(values[k], (code, len));
                code += 1;
                k += 1;
            }
            code <<= 1;
        }
        map
    }

    fn size_of(v: i32) -> u32 {
        32 - v.unsigned_abs().leading_zeros()
    }

    /// One plane: sampling factors and samples at its own size.
    type Plane = (usize, usize, Vec<u8>);

    /// Planes, restart interval and quantizer to a baseline JPEG.
    fn encode(width: usize, height: usize, comps: &[Plane], restart: usize, q: u16) -> Vec<u8> {
        let mut dc_counts = [0u8; 16];
        dc_counts[3] = 12;
        let dc_values: Vec<u8> = (0..12).collect();
        let mut ac_counts = [0u8; 16];
        ac_counts[7] = 100;
        ac_counts[11] = 62;
        let ac_values = ac_symbols();
        let (dc_codes, ac_codes) = (codes(&dc_counts, &dc_values), codes(&ac_counts, &ac_values));
        let mut e = Encoder { out: vec![0xFF, 0xD8], acc: 0, n: 0 };
        // A 16-bit table (precision 1).
        let mut dqt = vec![0x10u8];
        for _ in 0..64 {
            dqt.extend(q.to_be_bytes());
        }
        e.segment(0xDB, &dqt);
        let mut sof = vec![8u8];
        sof.extend((height as u16).to_be_bytes());
        sof.extend((width as u16).to_be_bytes());
        sof.push(comps.len() as u8);
        for (k, (h, v, _)) in comps.iter().enumerate() {
            sof.extend([k as u8 + 1, (*h as u8) << 4 | *v as u8, 0]);
        }
        e.segment(0xC0, &sof);
        let mut dht = vec![0x00u8];
        dht.extend(dc_counts);
        dht.extend(&dc_values);
        dht.push(0x10);
        dht.extend(ac_counts);
        dht.extend(&ac_values);
        e.segment(0xC4, &dht);
        if restart > 0 {
            e.segment(0xDD, &(restart as u16).to_be_bytes());
        }
        let mut sos = vec![comps.len() as u8];
        for k in 0..comps.len() {
            sos.extend([k as u8 + 1, 0x00]);
        }
        sos.extend([0, 63, 0]);
        e.segment(0xDA, &sos);
        let grey = comps.len() == 1;
        let hmax = if grey { 1 } else { comps.iter().map(|c| c.0).max().unwrap() };
        let vmax = if grey { 1 } else { comps.iter().map(|c| c.1).max().unwrap() };
        let (mcux, mcuy) = (width.div_ceil(8 * hmax), height.div_ceil(8 * vmax));
        let mut pred = vec![0i32; comps.len()];
        let table = idct_table();
        for m in 0..mcux * mcuy {
            if restart > 0 && m > 0 && m % restart == 0 {
                e.flush();
                e.out.extend([0xFF, 0xD0 + ((m / restart - 1) % 8) as u8]);
                pred.fill(0);
            }
            let (mx, my) = (m % mcux, m / mcux);
            for (ci, (h, v, plane)) in comps.iter().enumerate() {
                let (h, v) = if grey { (1, 1) } else { (*h, *v) };
                let (cw, ch) = ((width * h).div_ceil(hmax), (height * v).div_ceil(vmax));
                for by in 0..v {
                    for bx in 0..h {
                        let (x0, y0) = ((mx * h + bx) * 8, (my * v + by) * 8);
                        let s = |x: usize, y: usize| f32::from(plane[(y0 + y).min(ch - 1) * cw + (x0 + x).min(cw - 1)]) - 128.0;
                        // Forward DCT: the transpose of the inverse's table.
                        let mut f = [0i32; 64];
                        for vv in 0..8 {
                            for u in 0..8 {
                                let mut sum = 0.0f32;
                                for y in 0..8 {
                                    for x in 0..8 {
                                        sum += table[x][u] * table[y][vv] * s(x, y);
                                    }
                                }
                                f[vv * 8 + u] = (sum / f32::from(q)).round() as i32;
                            }
                        }
                        let diff = f[0] - pred[ci];
                        pred[ci] = f[0];
                        let t = size_of(diff);
                        let (c, l) = dc_codes[&(t as u8)];
                        e.put(c, l);
                        e.put(if diff < 0 { (diff + (1 << t) - 1) as u32 } else { diff as u32 }, t);
                        let mut run = 0;
                        for &z in &ZIGZAG[1..] {
                            let a = f[z];
                            if a == 0 {
                                run += 1;
                                continue;
                            }
                            while run > 15 {
                                let (c, l) = ac_codes[&0xF0];
                                e.put(c, l);
                                run -= 16;
                            }
                            let t = size_of(a);
                            let (c, l) = ac_codes[&((run << 4) as u8 | t as u8)];
                            e.put(c, l);
                            e.put(if a < 0 { (a + (1 << t) - 1) as u32 } else { a as u32 }, t);
                            run = 0;
                        }
                        if run > 0 {
                            let (c, l) = ac_codes[&0x00];
                            e.put(c, l);
                        }
                    }
                }
            }
        }
        e.flush();
        e.out.extend([0xFF, 0xD9]);
        e.out
    }

    /// Smooth samples with some texture, 0..255.
    fn pattern(w: usize, h: usize, a: f32) -> Vec<u8> {
        (0..h).flat_map(|y| (0..w).map(move |x| (128.0 + 90.0 * ((x as f32 * a).sin() * (y as f32 * 0.3 + a).cos())) as u8)).collect()
    }

    fn rgb_of(y: u8, cb: u8, cr: u8) -> [i32; 3] {
        let (y, cb, cr) = (f64::from(y), f64::from(cb) - 128.0, f64::from(cr) - 128.0);
        [y + 1.402 * cr, y - 0.344_14 * cb - 0.714_14 * cr, y + 1.772 * cb].map(|v| v.round().clamp(0.0, 255.0) as i32)
    }

    /// Within a level of the source in grey; in colour a level of luma
    /// and chroma each, which red and blue get 1.4 and 1.8 times of.
    fn assert_rgb(img: &Image, want: impl Fn(usize) -> [i32; 3], tolerance: i32, what: &str) {
        for k in 0..img.width * img.height {
            let (got, want) = (&img.rgb[3 * k..3 * k + 3], want(k));
            assert!((0..3).all(|c| (i32::from(got[c]) - want[c]).abs() <= tolerance), "{what}: pixel {k}: {got:?} vs {want:?}");
        }
    }

    #[test]
    fn round_trips_grey_444_and_422_with_restarts() {
        // Grey, 21 x 13, a restart every 2 blocks, near lossless (q = 1).
        let grey = pattern(21, 13, 0.4);
        let img = decode(&encode(21, 13, &[(1, 1, grey.clone())], 2, 1)).unwrap();
        assert_eq!((img.width, img.height), (21, 13));
        assert_rgb(&img, |k| [i32::from(grey[k]); 3], 1, "grey");
        // YCbCr 4:4:4, 19 x 11, no restarts.
        let (y, cb, cr) = (pattern(19, 11, 0.5), pattern(19, 11, 0.2), pattern(19, 11, 0.1));
        let img = decode(&encode(19, 11, &[(1, 1, y.clone()), (1, 1, cb.clone()), (1, 1, cr.clone())], 0, 1)).unwrap();
        assert_rgb(&img, |k| rgb_of(y[k], cb[k], cr[k]), 3, "4:4:4");
        // 4:2:2 (two luma blocks across a 16 x 8 MCU), 35 x 9, a restart
        // every 3 MCUs, flat chroma: the luma lands where it belongs.
        let y = pattern(35, 9, 0.3);
        let flat = |v: u8| vec![v; 18 * 9];
        let img = decode(&encode(35, 9, &[(2, 1, y.clone()), (1, 1, flat(100)), (1, 1, flat(150))], 3, 1)).unwrap();
        assert_rgb(&img, |k| rgb_of(y[k], 100, 150), 3, "4:2:2");
        // Coarser quantization still decodes close to the source.
        let img = decode(&encode(21, 13, &[(1, 1, grey.clone())], 0, 4)).unwrap();
        let mean = grey.iter().enumerate().map(|(k, &g)| f64::from(img.rgb[3 * k].abs_diff(g))).sum::<f64>() / grey.len() as f64;
        assert!(mean < 2.0, "mean error {mean}");
    }

    #[test]
    fn refuses_what_it_cannot_read() {
        assert!(decode(b"GIF89a").unwrap_err().contains("not a JPEG"));
        let real = include_bytes!("../testdata/pdok_2024_40x60.jpg");
        // The same file marked progressive (SOF2).
        let mut p = real.to_vec();
        let sof = p.windows(2).position(|w| w == [0xFF, 0xC0]).unwrap();
        p[sof + 1] = 0xC2;
        assert!(decode(&p).unwrap_err().contains("baseline"));
        // Cut short anywhere: an error, never a panic.
        for cut in (0..real.len()).step_by(7) {
            assert!(decode(&real[..cut]).is_err(), "cut at {cut}");
        }
    }
}
