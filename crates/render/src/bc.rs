//! Block compression for the surface textures (`texture.rs`: the albedo
//! as BC3; BC5 is here for two-channel maps, unused yet), done on the
//! CPU at load time: 4 x 4 texel blocks in Direct3D's BC formats.
//!
//! - **BC4** (one channel, 8 bytes a block): two 8-bit endpoints and a
//!   3-bit index per texel into the 8 levels between them. The encoder
//!   fits the endpoints to the block's range, then refines them by least
//!   squares on the chosen indices, keeping whichever is closer. Error at
//!   most 1/14 of the block's range (and 0.5 for a flat block).
//! - **BC5**: two BC4 blocks, for two independent channels (16 bytes).
//! - **BC1 colour** (8 bytes): two RGB 5:6:5 endpoints and a 2-bit index
//!   per texel into the 4 colours on the line between them. The encoder
//!   takes the line along the block's colours' principal axis, fits its
//!   ends to their range, refines them by least squares, and also tries
//!   the best flat colour for the block's mean (looked up per channel, so
//!   a flat block's 5:6:5 rounding mostly cancels between the two ends):
//!   it keeps the closest. Always the four-colour mode (first endpoint
//!   larger), as BC3 decodes its colour.
//! - **BC3** (16 bytes): a BC4 block for alpha, then a BC1 colour block.
//!
//! Colour is fitted in the values as stored (sRGB-encoded for the albedo):
//! that is where the formats interpolate, and what the eye judges evenly.
//! The decoders here interpolate as Direct3D specifies, rounded to bytes.
//! Images whose side is not a multiple of 4 (the 2 x 2 and 1 x 1 mips)
//! fill their block by repeating their last row and column.

/// The block formats used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockFormat {
    /// RGB + alpha, 16 bytes a block (1 byte a texel).
    Bc3,
    /// Two channels, 16 bytes a block.
    Bc5,
}

impl BlockFormat {
    pub const fn block_bytes(self) -> usize {
        16
    }
}

/// Bytes of a compressed `side` x `side` image.
pub fn image_bytes(format: BlockFormat, side: usize) -> usize {
    side.div_ceil(4).pow(2) * format.block_bytes()
}

/// The 16 texels of the block at block column `bx`, row `by`, repeating
/// the last row and column past the image's edge.
fn block<T: Copy>(texels: &[T], side: usize, bx: usize, by: usize) -> [T; 16] {
    std::array::from_fn(|k| {
        let (x, y) = ((4 * bx + k % 4).min(side - 1), (4 * by + k / 4).min(side - 1));
        texels[y * side + x]
    })
}

/// A `side` x `side` RGBA image as BC3: rgb in the colour block, alpha
/// in the alpha block. Blocks row by row.
pub fn encode_bc3(texels: &[[u8; 4]], side: usize) -> Vec<u8> {
    assert_eq!(texels.len(), side * side);
    let n = side.div_ceil(4);
    let mut out = Vec::with_capacity(n * n * 16);
    for by in 0..n {
        for bx in 0..n {
            let b = block(texels, side, bx, by);
            out.extend(encode_bc4_block(&b.map(|t| t[3])));
            out.extend(encode_bc1_colour(&b.map(|t| [t[0], t[1], t[2]])));
        }
    }
    out
}

/// A `side` x `side` two-channel image as BC5.
pub fn encode_bc5(texels: &[[u8; 2]], side: usize) -> Vec<u8> {
    assert_eq!(texels.len(), side * side);
    let n = side.div_ceil(4);
    let mut out = Vec::with_capacity(n * n * 16);
    for by in 0..n {
        for bx in 0..n {
            let b = block(texels, side, bx, by);
            out.extend(encode_bc4_block(&b.map(|t| t[0])));
            out.extend(encode_bc4_block(&b.map(|t| t[1])));
        }
    }
    out
}

/// Each block of a compressed image decoded, back to `side` x `side`.
fn decode_blocks<T: Copy + Default>(bytes: &[u8], side: usize, decode: impl Fn(&[u8; 16]) -> [T; 16]) -> Vec<T> {
    let n = side.div_ceil(4);
    assert_eq!(bytes.len(), n * n * 16);
    let mut out = vec![T::default(); side * side];
    for (i, b) in bytes.chunks_exact(16).enumerate() {
        let texels = decode(b.try_into().expect("16 bytes"));
        let (bx, by) = (i % n, i / n);
        for (k, t) in texels.into_iter().enumerate() {
            let (x, y) = (4 * bx + k % 4, 4 * by + k / 4);
            if x < side && y < side {
                out[y * side + x] = t;
            }
        }
    }
    out
}

pub fn decode_bc3(bytes: &[u8], side: usize) -> Vec<[u8; 4]> {
    decode_blocks(bytes, side, |b| {
        let a = decode_bc4_block(b[..8].try_into().expect("8 bytes"));
        let c = decode_bc1_colour(b[8..].try_into().expect("8 bytes"));
        std::array::from_fn(|k| [c[k][0], c[k][1], c[k][2], a[k]])
    })
}

pub fn decode_bc5(bytes: &[u8], side: usize) -> Vec<[u8; 2]> {
    decode_blocks(bytes, side, |b| {
        let (r, g) = (decode_bc4_block(b[..8].try_into().expect("8 bytes")), decode_bc4_block(b[8..].try_into().expect("8 bytes")));
        std::array::from_fn(|k| [r[k], g[k]])
    })
}

// ---------------------------------------------------------------------------
// BC4.

/// The 8 levels of a BC4 block with endpoints `r0` > `r1`, by index: 0 is
/// r0, 1 is r1, 2 .. 7 step from r0 towards r1.
fn bc4_levels(r0: u8, r1: u8) -> [f32; 8] {
    let (a, b) = (f32::from(r0), f32::from(r1));
    if r0 > r1 {
        std::array::from_fn(|i| match i {
            0 => a,
            1 => b,
            _ => ((8 - i) as f32 * a + (i - 1) as f32 * b) / 7.0,
        })
    } else {
        // Six levels and the two extremes.
        std::array::from_fn(|i| match i {
            0 => a,
            1 => b,
            6 => 0.0,
            7 => 255.0,
            _ => ((6 - i) as f32 * a + (i - 1) as f32 * b) / 5.0,
        })
    }
}

pub fn decode_bc4_block(b: &[u8; 8]) -> [u8; 16] {
    let levels = bc4_levels(b[0], b[1]);
    let bits = b[2..8].iter().rev().fold(0u64, |acc, &x| (acc << 8) | u64::from(x));
    std::array::from_fn(|k| levels[((bits >> (3 * k)) & 7) as usize].round() as u8)
}

/// The nearest level's index for each value, and the squared error.
fn bc4_indices(v: &[u8; 16], r0: u8, r1: u8) -> ([u8; 16], f32) {
    let levels = bc4_levels(r0, r1);
    let mut err = 0.0;
    let idx = v.map(|x| {
        let x = f32::from(x);
        let (i, e) = levels.iter().enumerate().map(|(i, &l)| (i, (l - x) * (l - x))).fold((0, f32::MAX), |best, c| if c.1 < best.1 { c } else { best });
        err += e;
        i as u8
    });
    (idx, err)
}

fn pack_bc4(r0: u8, r1: u8, idx: &[u8; 16]) -> [u8; 8] {
    let bits = idx.iter().enumerate().fold(0u64, |acc, (k, &i)| acc | (u64::from(i) << (3 * k)));
    let mut out = [r0, r1, 0, 0, 0, 0, 0, 0];
    for (k, o) in out[2..].iter_mut().enumerate() {
        *o = (bits >> (8 * k)) as u8;
    }
    out
}

pub fn encode_bc4_block(v: &[u8; 16]) -> [u8; 8] {
    let (lo, hi) = v.iter().fold((255u8, 0u8), |(lo, hi), &x| (lo.min(x), hi.max(x)));
    if lo == hi {
        return pack_bc4(hi, lo, &[0; 16]);
    }
    let (mut best_ends, (mut best_idx, mut best_err)) = ((hi, lo), bc4_indices(v, hi, lo));
    // Least squares on the indices: each value is (1 - t) r0 + t r1.
    for _ in 0..2 {
        let (r0, r1) = best_ends;
        let weight = |i: u8| match i {
            0 => 0.0,
            1 => 1.0,
            i => f32::from(i - 1) / 7.0,
        };
        let ts = best_idx.map(weight);
        let Some((a, b)) = least_squares(&ts, &v.map(f32::from)) else { break };
        let (a, b) = (a.round().clamp(0.0, 255.0) as u8, b.round().clamp(0.0, 255.0) as u8);
        let (a, b) = if a > b { (a, b) } else if a < b { (b, a) } else { break };
        if (a, b) == (r0, r1) {
            break;
        }
        let (idx, err) = bc4_indices(v, a, b);
        if err >= best_err {
            break;
        }
        (best_ends, best_idx, best_err) = ((a, b), idx, err);
    }
    pack_bc4(best_ends.0, best_ends.1, &best_idx)
}

/// The ends (at t = 0, t = 1) of the straight line through (t, v) that is
/// closest in v; None when every t is the same.
fn least_squares(t: &[f32; 16], v: &[f32; 16]) -> Option<(f32, f32)> {
    // v = a (1 - t) + b t: normal equations in a and b.
    let (mut aa, mut ab, mut bb, mut av, mut bv) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
    for (&t, &v) in t.iter().zip(v) {
        let s = 1.0 - t;
        aa += s * s;
        ab += s * t;
        bb += t * t;
        av += s * v;
        bv += t * v;
    }
    let det = aa * bb - ab * ab;
    if det.abs() < 1e-6 {
        return None;
    }
    Some(((av * bb - bv * ab) / det, (bv * aa - av * ab) / det))
}

// ---------------------------------------------------------------------------
// BC1 colour.

fn expand5(v: u16) -> f32 {
    f32::from(((v << 3) | (v >> 2)) as u8)
}

fn expand6(v: u16) -> f32 {
    f32::from(((v << 2) | (v >> 4)) as u8)
}

fn unpack565(c: u16) -> [f32; 3] {
    [expand5(c >> 11), expand6((c >> 5) & 63), expand5(c & 31)]
}

fn pack565(c: [f32; 3]) -> u16 {
    let q = |v: f32, max: f32| (v.clamp(0.0, 255.0) * max / 255.0).round() as u16;
    (q(c[0], 31.0) << 11) | (q(c[1], 63.0) << 5) | q(c[2], 31.0)
}

/// The four colours of a four-colour block, by index: 0 and 1 the ends,
/// 2 and 3 a third and two thirds of the way from 0 to 1.
fn bc1_palette(c0: u16, c1: u16) -> [[f32; 3]; 4] {
    let (a, b) = (unpack565(c0), unpack565(c1));
    let mix = |wa: f32, wb: f32| std::array::from_fn(|k| (wa * a[k] + wb * b[k]) / 3.0);
    [a, b, mix(2.0, 1.0), mix(1.0, 2.0)]
}

pub fn decode_bc1_colour(b: &[u8; 8]) -> [[u8; 3]; 16] {
    let (c0, c1) = (u16::from_le_bytes([b[0], b[1]]), u16::from_le_bytes([b[2], b[3]]));
    let bits = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
    // Four colours always (BC3's colour block, and BC1 with c0 > c1, which
    // the encoder keeps).
    let p = bc1_palette(c0, c1);
    std::array::from_fn(|k| p[((bits >> (2 * k)) & 3) as usize].map(|v| v.round() as u8))
}

fn dist2(a: [f32; 3], b: [f32; 3]) -> f32 {
    (0..3).map(|k| (a[k] - b[k]) * (a[k] - b[k])).sum()
}

/// The nearest palette colour's index for each texel, and the squared
/// error.
fn bc1_indices(px: &[[f32; 3]; 16], c0: u16, c1: u16) -> ([u8; 16], f32) {
    let p = bc1_palette(c0, c1);
    let mut err = 0.0;
    let idx = px.map(|c| {
        let (i, e) = p.iter().enumerate().map(|(i, &q)| (i, dist2(q, c))).fold((0, f32::MAX), |best, c| if c.1 < best.1 { c } else { best });
        err += e;
        i as u8
    });
    (idx, err)
}

/// A block in four-colour mode: c0 > c1 (swapped, indices remapped, if
/// not); equal ends use index 0 throughout, which every mode reads alike.
fn pack_bc1(c0: u16, c1: u16, idx: &[u8; 16]) -> [u8; 8] {
    let (c0, c1, idx) = match c0.cmp(&c1) {
        std::cmp::Ordering::Greater => (c0, c1, *idx),
        std::cmp::Ordering::Less => (c1, c0, idx.map(|i| i ^ 1)),
        std::cmp::Ordering::Equal => (c0, c1, [0; 16]),
    };
    let bits = idx.iter().enumerate().fold(0u32, |acc, (k, &i)| acc | (u32::from(i) << (2 * k)));
    let (a, b, c) = (c0.to_le_bytes(), c1.to_le_bytes(), bits.to_le_bytes());
    [a[0], a[1], b[0], b[1], c[0], c[1], c[2], c[3]]
}

/// Per 8-bit value, the 5-bit (and 6-bit) endpoint pair whose two-thirds
/// point (index 2: 2/3 of the first, 1/3 of the second) comes closest.
fn flat_tables() -> &'static [[(u16, u16); 256]; 2] {
    static TABLES: std::sync::OnceLock<[[(u16, u16); 256]; 2]> = std::sync::OnceLock::new();
    TABLES.get_or_init(|| {
        let table = |bits: u32| -> [(u16, u16); 256] {
            let max = (1u16 << bits) - 1;
            let expand = |v: u16| if bits == 5 { expand5(v) } else { expand6(v) };
            std::array::from_fn(|target| {
                let mut best = ((0, 0), f32::MAX);
                for a in 0..=max {
                    for b in 0..=max {
                        let e = ((2.0 * expand(a) + expand(b)) / 3.0 - target as f32).abs();
                        if e < best.1 {
                            best = ((a, b), e);
                        }
                    }
                }
                best.0
            })
        };
        [table(5), table(6)]
    })
}

/// The ends that give `c` as closely as the format can at index 2.
fn flat_ends(c: [f32; 3]) -> (u16, u16) {
    let t = flat_tables();
    let at = |k: usize, table: usize| t[table][c[k].round().clamp(0.0, 255.0) as usize];
    let (r, g, b) = (at(0, 0), at(1, 1), at(2, 0));
    ((r.0 << 11) | (g.0 << 5) | b.0, (r.1 << 11) | (g.1 << 5) | b.1)
}

pub fn encode_bc1_colour(px: &[[u8; 3]; 16]) -> [u8; 8] {
    let px = px.map(|c| c.map(f32::from));
    let mean: [f32; 3] = std::array::from_fn(|k| px.iter().map(|c| c[k]).sum::<f32>() / 16.0);
    // The best flat colour.
    let (f0, f1) = flat_ends(mean);
    let mut best = {
        let (idx, err) = bc1_indices(&px, f0, f1);
        (f0, f1, idx, err)
    };
    if best.3 == 0.0 {
        return pack_bc1(best.0, best.1, &best.2);
    }
    // The principal axis (power iteration on the covariance).
    let mut cov = [[0.0f32; 3]; 3];
    for c in &px {
        let d = [c[0] - mean[0], c[1] - mean[1], c[2] - mean[2]];
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += d[i] * d[j];
            }
        }
    }
    let mut axis = [cov[0][0], cov[1][1], cov[2][2]];
    let k = (0..3).max_by(|&a, &b| axis[a].total_cmp(&axis[b])).unwrap_or(0);
    axis = cov[k];
    for _ in 0..8 {
        let next: [f32; 3] = std::array::from_fn(|i| (0..3).map(|j| cov[i][j] * axis[j]).sum());
        let len = next.iter().map(|v| v * v).sum::<f32>().sqrt();
        if len < 1e-9 {
            break;
        }
        axis = next.map(|v| v / len);
    }
    let len = axis.iter().map(|v| v * v).sum::<f32>().sqrt();
    if len > 1e-9 {
        let axis = axis.map(|v| v / len);
        let proj = |c: &[f32; 3]| (0..3).map(|k| (c[k] - mean[k]) * axis[k]).sum::<f32>();
        let (lo, hi) = px.iter().map(proj).fold((f32::MAX, f32::MIN), |(lo, hi), p| (lo.min(p), hi.max(p)));
        let at = |t: f32| std::array::from_fn(|k| mean[k] + t * axis[k]);
        let (mut c0, mut c1) = (pack565(at(hi)), pack565(at(lo)));
        for _ in 0..3 {
            let (idx, err) = bc1_indices(&px, c0, c1);
            if err < best.3 {
                best = (c0, c1, idx, err);
            }
            // Least squares per channel on these indices.
            let ts = idx.map(|i| [0.0, 1.0, 1.0 / 3.0, 2.0 / 3.0][i as usize]);
            let mut ends = ([0.0f32; 3], [0.0f32; 3]);
            let mut solved = true;
            for k in 0..3 {
                match least_squares(&ts, &px.map(|c| c[k])) {
                    Some((a, b)) => (ends.0[k], ends.1[k]) = (a, b),
                    None => solved = false,
                }
            }
            if !solved {
                break;
            }
            let (n0, n1) = (pack565(ends.0), pack565(ends.1));
            if (n0, n1) == (c0, c1) {
                break;
            }
            (c0, c1) = (n0, n1);
        }
        let (idx, err) = bc1_indices(&px, c0, c1);
        if err < best.3 {
            best = (c0, c1, idx, err);
        }
    }
    pack_bc1(best.0, best.1, &best.2)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A small deterministic generator.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }
        fn byte(&mut self) -> u8 {
            (self.next() >> 24) as u8
        }
    }

    /// Test images of every kind the textures hold: noise, smooth ramps,
    /// hard edges (paint against asphalt), and flat colour.
    fn images(side: usize) -> Vec<Vec<[u8; 4]>> {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
        let noise = (0..side * side).map(|_| [rng.byte(), rng.byte(), rng.byte(), rng.byte()]).collect();
        let ramp = (0..side * side)
            .map(|i| {
                let (x, y) = (i % side, i / side);
                [(x * 255 / (side - 1)) as u8, (y * 255 / (side - 1)) as u8, ((x + y) * 255 / (2 * side - 2)) as u8, (255 - x * 255 / (side - 1)) as u8]
            })
            .collect();
        let edges = (0..side * side)
            .map(|i| {
                let (x, y) = (i % side, i / side);
                let paint = (x / 3 + y / 5) % 2 == 0;
                if paint { [230, 225, 210, 40] } else { [45, 44, 48, 220] }
            })
            .collect();
        let flat = vec![[51, 49, 47, 200]; side * side];
        let dark = (0..side * side).map(|_| {
            let v = 40 + rng.byte() % 12;
            [v, v, v + 2, 230 + rng.byte() % 10]
        });
        vec![noise, ramp, edges, flat, dark.collect()]
    }

    fn max_and_rms(a: impl Iterator<Item = (u8, u8)>) -> (i32, f64) {
        let (mut max, mut sum, mut n) = (0, 0.0, 0);
        for (x, y) in a {
            let d = i32::from(x) - i32::from(y);
            max = max.max(d.abs());
            sum += f64::from(d * d);
            n += 1;
        }
        (max, (sum / f64::from(n)).sqrt())
    }

    /// BC4: every texel within 1/14 of its block's range (plus rounding),
    /// a flat block exact.
    #[test]
    fn bc4_error_is_bounded_by_the_block_range() {
        for img in images(16) {
            let side = 16;
            let texels: Vec<[u8; 2]> = img.iter().map(|t| [t[0], t[3]]).collect();
            let back = decode_bc5(&encode_bc5(&texels, side), side);
            for by in 0..side / 4 {
                for bx in 0..side / 4 {
                    let want = block(&texels, side, bx, by);
                    let got = block(&back, side, bx, by);
                    for c in 0..2 {
                        let (lo, hi) = want.iter().fold((255u8, 0u8), |(lo, hi), t| (lo.min(t[c]), hi.max(t[c])));
                        let bound = f32::from(hi - lo) / 14.0 + 1.0;
                        for k in 0..16 {
                            let e = (f32::from(want[k][c]) - f32::from(got[k][c])).abs();
                            assert!(e <= bound, "block ({bx}, {by}) channel {c}: error {e} > {bound}");
                        }
                    }
                }
            }
        }
    }

    /// BC3 colour: a flat colour comes back within 2 per channel (the
    /// 5:6:5 ends' two-thirds point), dark speckle (the asphalt's binder)
    /// within 3 rms, hard two-colour edges (paint on asphalt) within 4 rms,
    /// smooth ramps in three directions at once within 6; alpha as BC4. Noise (the
    /// worst case: four colours cannot hold 16 random ones) is only
    /// checked for being no worse than its spread.
    #[test]
    fn bc3_error_is_bounded() {
        let side = 32;
        let imgs = images(side);
        let names = ["noise", "ramp", "edges", "flat", "dark"];
        let limits = [90.0, 6.0, 4.0, 1.0, 3.0];
        let max_limits = [255, 20, 8, 2, 6];
        for ((img, name), (rms_limit, max_limit)) in imgs.iter().zip(names).zip(limits.into_iter().zip(max_limits)) {
            let back = decode_bc3(&encode_bc3(img, side), side);
            let (max, rms) = max_and_rms(img.iter().zip(&back).flat_map(|(a, b)| (0..3).map(move |k| (a[k], b[k]))));
            let (amax, arms) = max_and_rms(img.iter().zip(&back).map(|(a, b)| (a[3], b[3])));
            eprintln!("{name}: colour max {max} rms {rms:.2}; alpha max {amax} rms {arms:.2}");
            assert!(rms <= rms_limit && max <= max_limit, "{name}: colour max {max} rms {rms:.2}");
            assert!(arms <= 11.0 && amax <= 20, "{name}: alpha max {amax} rms {arms:.2}");
        }
    }

    /// Every flat 8-bit value through the flat tables.
    #[test]
    fn flat_colours_come_back_within_two() {
        for v in 0..=255u8 {
            let px = [[v, v.wrapping_mul(7), 255 - v]; 16];
            let back = decode_bc1_colour(&encode_bc1_colour(&px));
            for k in 0..3 {
                let e = (i32::from(back[0][k]) - i32::from(px[0][k])).abs();
                assert!(e <= 2, "{v}: channel {k} {} -> {}", px[0][k], back[0][k]);
            }
        }
    }

    /// The 2 x 2 and 1 x 1 mips fill a block each.
    #[test]
    fn small_images_take_one_block() {
        for side in [1, 2] {
            let img: Vec<[u8; 4]> = (0..side * side).map(|i| [(60 * i) as u8, 100, 200, (255 - 20 * i) as u8]).collect();
            let bytes = encode_bc3(&img, side);
            assert_eq!(bytes.len(), image_bytes(BlockFormat::Bc3, side));
            let back = decode_bc3(&bytes, side);
            for (a, b) in img.iter().zip(&back) {
                assert!((0..4).all(|k| (i32::from(a[k]) - i32::from(b[k])).abs() <= 4), "{a:?} -> {b:?}");
            }
        }
    }

    /// Bytes as Direct3D lays them out: endpoints first, little-endian
    /// indices, texel 0 in the lowest bits; four-colour order.
    #[test]
    fn blocks_are_laid_out_as_direct3d_reads_them() {
        let mut v = [0u8; 16];
        v[0] = 255;
        let b = encode_bc4_block(&v);
        assert_eq!((b[0], b[1]), (255, 0));
        assert_eq!(b[2] & 7, 0, "texel 0 at r0");
        assert_eq!((b[2] >> 3) & 7, 1, "texel 1 at r1");
        let mut px = [[0u8; 3]; 16];
        px[5] = [255, 255, 255];
        let c = encode_bc1_colour(&px);
        let (c0, c1) = (u16::from_le_bytes([c[0], c[1]]), u16::from_le_bytes([c[2], c[3]]));
        assert!(c0 > c1, "four-colour mode");
        assert_eq!((c0, c1), (0xffff, 0));
        let bits = u32::from_le_bytes([c[4], c[5], c[6], c[7]]);
        assert_eq!(bits, 0x5555_5555 & !(3 << 10), "texel 5 white, the rest black");
    }
}
