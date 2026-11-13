//! Procedural surface textures, generated on the CPU once (like the sky):
//! asphalt, concrete (the kerbs' base), grass and soil, and a layer of
//! large-scale noise that breaks up their repetition.
//!
//! Two texture arrays with one layer per surface ([`Layer`]), square, with
//! a full mip chain:
//! - **albedo**: linear colour stored as sRGB, alpha = perceptual
//!   roughness;
//! - **detail**: x and y of the surface normal (z up; x and y along the
//!   world's x and y, since the shaders map these textures from above),
//!   paint coverage (asphalt: how much of a painted line's paint is left;
//!   concrete: the kerb's), and cavity (dark between stones and blades).
//!   Its extra last layer ([`MACRO_LAYER`]) holds four independent smooth
//!   noises, sampled over tens of metres.
//!
//! Every layer tiles seamlessly: all the noise lattices wrap at the tile.
//! The shaders scale albedo by the vertex colour over the layer's mean
//! ([`SurfaceTextures::means`]), so the textures add detail and variation
//! while the track's colours keep their tone.
//!
//! Mips are 2x2 box averages, colour averaged in linear light. Where the
//! detail normals of a texel's footprint disagree their average is shorter
//! than 1, and that lost variation goes into the roughness (Toksvig), so
//! far-away stone tops do not sparkle and the asphalt keeps its sheen
//! instead of turning into a mirror.

use std::sync::OnceLock;

/// Texels along each side of mip 0.
pub const TEXTURE_SIZE: usize = 512;

/// The surfaces, in array order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layer {
    /// Worn asphalt: dark binder round grey stones (aggregate up to ~14
    /// mm), their tops polished smoother by the tires. Detail paint
    /// coverage: a painted line on it, worn off the stone tops.
    Asphalt = 0,
    /// Fine-grained concrete with pits: the kerbs' base. Detail paint
    /// coverage: the kerb paint, chipped and scuffed.
    Concrete = 1,
    /// Mown grass seen from above: short blades over darker thatch.
    Grass = 2,
    /// Bare earth with pebbles.
    Soil = 3,
}

impl Layer {
    pub const ALL: [Layer; 4] = [Layer::Asphalt, Layer::Concrete, Layer::Grass, Layer::Soil];

    /// The ground one tile covers [m] (the shaders get these through the
    /// frame constants). A divisor of 200 m, so the patterns stay
    /// continuous where the shaders' world coordinates wrap (they are
    /// taken modulo 1000 m, and rotated by a 3-4-5 triangle).
    pub fn tile(self) -> f64 {
        match self {
            Layer::Asphalt => 1.0,
            Layer::Concrete | Layer::Grass | Layer::Soil => 2.0,
        }
    }
}

/// The detail array's layer of large-scale noise.
pub const MACRO_LAYER: usize = 4;

/// The ground the macro noise tiles over [m] (a divisor of 200).
pub const MACRO_TILE: f64 = 200.0;

/// Texel colour: 4 bytes.
pub type Rgba8 = [u8; 4];

/// A square texture array: every layer with its full mip chain.
#[derive(Debug, Clone, PartialEq)]
pub struct TextureArray {
    /// Texels along each side of mip 0.
    pub size: usize,
    /// Per layer, per mip (mip 0 first, down to 1 x 1): texels row by row.
    pub layers: Vec<Vec<Vec<Rgba8>>>,
}

impl TextureArray {
    pub fn mips(&self) -> usize {
        self.layers.first().map_or(0, Vec::len)
    }
}

/// The surface textures (see the module docs).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceTextures {
    /// sRGB albedo, roughness in alpha: one layer per [`Layer`].
    pub albedo: TextureArray,
    /// Normal xy, paint coverage, cavity: one layer per [`Layer`], then
    /// the macro noise.
    pub detail: TextureArray,
    /// Mean linear albedo (rgb) and roughness (a) of each layer's mip 0.
    pub means: [[f32; 4]; 4],
}

impl SurfaceTextures {
    /// Every layer at `size` texels (a power of two) per side.
    pub fn generate(size: usize) -> Self {
        assert!(size.is_power_of_two() && size >= 4, "texture size {size}");
        let (surfaces, macro_noise) = std::thread::scope(|s| {
            let jobs: Vec<_> = Layer::ALL.iter().map(|&layer| s.spawn(move || generate_layer(layer, size))).collect();
            let macro_noise = s.spawn(move || macro_layer(size));
            let surfaces: Vec<Surface> = jobs.into_iter().map(|j| j.join().expect("texture generation panicked")).collect();
            (surfaces, macro_noise.join().expect("texture generation panicked"))
        });
        let mut means = [[0.0f32; 4]; 4];
        let mut albedo = Vec::new();
        let mut detail = Vec::new();
        for (k, s) in surfaces.iter().enumerate() {
            let n = s.albedo.len() as f64;
            let sum = s.albedo.iter().zip(&s.roughness).fold([0.0f64; 4], |a, (c, r)| {
                [a[0] + f64::from(c[0]), a[1] + f64::from(c[1]), a[2] + f64::from(c[2]), a[3] + f64::from(*r)]
            });
            means[k] = sum.map(|v| (v / n) as f32);
            let (a, d) = s.encode_mips(size);
            albedo.push(a);
            detail.push(d);
        }
        detail.push(mip_chain(size, macro_noise, |c| c.map(unorm8)));
        Self { albedo: TextureArray { size, layers: albedo }, detail: TextureArray { size, layers: detail }, means }
    }

    /// The textures at [`TEXTURE_SIZE`], generated on first use and kept for
    /// the rest of the process (every renderer shares them).
    pub fn shared() -> &'static Self {
        static TEXTURES: OnceLock<SurfaceTextures> = OnceLock::new();
        TEXTURES.get_or_init(|| Self::generate(TEXTURE_SIZE))
    }
}

/// One layer before encoding, row by row.
struct Surface {
    /// Linear RGB.
    albedo: Vec<[f32; 3]>,
    roughness: Vec<f32>,
    /// Height above the mean surface [m] (for the normals).
    height: Vec<f32>,
    paint: Vec<f32>,
    cavity: Vec<f32>,
    /// Size of a texel [m].
    texel: f64,
}

impl Surface {
    fn new(size: usize, tile: f64) -> Self {
        let n = size * size;
        Self {
            albedo: vec![[0.0; 3]; n],
            roughness: vec![1.0; n],
            height: vec![0.0; n],
            paint: vec![1.0; n],
            cavity: vec![1.0; n],
            texel: tile / size as f64,
        }
    }

    /// Unit normals from the height field (central differences, wrapping).
    fn normals(&self, size: usize) -> Vec<[f32; 3]> {
        let h = |x: usize, y: usize| f64::from(self.height[(y % size) * size + x % size]);
        let mut out = Vec::with_capacity(size * size);
        for y in 0..size {
            for x in 0..size {
                let dx = (h(x + 1, y) - h(x + size - 1, y)) / (2.0 * self.texel);
                let dy = (h(x, y + 1) - h(x, y + size - 1)) / (2.0 * self.texel);
                let len = (dx * dx + dy * dy + 1.0).sqrt();
                out.push([(-dx / len) as f32, (-dy / len) as f32, (1.0 / len) as f32]);
            }
        }
        out
    }

    /// The albedo and detail mip chains, with the normals' lost variation
    /// folded into the roughness of the smaller mips.
    fn encode_mips(&self, size: usize) -> (Vec<Vec<Rgba8>>, Vec<Vec<Rgba8>>) {
        let normals = self.normals(size);
        // Everything that is averaged, per texel: linear rgb, roughness
        // squared squared (GGX alpha^2, which is what adds), the unnormalised
        // normal, paint, cavity.
        type Texel = [f32; 9];
        let level0: Vec<Texel> = (0..size * size)
            .map(|i| {
                let (c, n, r) = (self.albedo[i], normals[i], self.roughness[i]);
                [c[0], c[1], c[2], r.powi(4), n[0], n[1], n[2], self.paint[i], self.cavity[i]]
            })
            .collect();
        let mut albedo = Vec::new();
        let mut detail = Vec::new();
        let mut level = level0;
        let mut side = size;
        loop {
            albedo.push(
                level
                    .iter()
                    .map(|t| {
                        let len = (t[4] * t[4] + t[5] * t[5] + t[6] * t[6]).sqrt().clamp(1e-3, 1.0);
                        // Toksvig: the normals' spread widens the lobe.
                        let alpha2 = t[3] + (1.0 - len) / len;
                        let r = alpha2.clamp(0.0, 1.0).powf(0.25);
                        [srgb8(t[0]), srgb8(t[1]), srgb8(t[2]), unorm8(r)]
                    })
                    .collect(),
            );
            detail.push(
                level
                    .iter()
                    .map(|t| {
                        let len = (t[4] * t[4] + t[5] * t[5] + t[6] * t[6]).sqrt().max(1e-6);
                        [snorm8(t[4] / len), snorm8(t[5] / len), unorm8(t[7]), unorm8(t[8])]
                    })
                    .collect(),
            );
            if side == 1 {
                break;
            }
            level = downsample(&level, side);
            side /= 2;
        }
        (albedo, detail)
    }
}

/// 2x2 box average of a `side` x `side` level.
fn downsample<const N: usize>(level: &[[f32; N]], side: usize) -> Vec<[f32; N]> {
    let half = side / 2;
    let mut out = Vec::with_capacity(half * half);
    for y in 0..half {
        for x in 0..half {
            let at = |dx: usize, dy: usize| &level[(2 * y + dy) * side + 2 * x + dx];
            let mut t = [0.0f32; N];
            for (k, v) in t.iter_mut().enumerate() {
                *v = 0.25 * (at(0, 0)[k] + at(1, 0)[k] + at(0, 1)[k] + at(1, 1)[k]);
            }
            out.push(t);
        }
    }
    out
}

/// Mips of plain data, encoded texel by texel.
fn mip_chain(size: usize, texels: Vec<[f32; 4]>, encode: impl Fn([f32; 4]) -> Rgba8) -> Vec<Vec<Rgba8>> {
    let mut out = Vec::new();
    let (mut level, mut side) = (texels, size);
    loop {
        out.push(level.iter().map(|&t| encode(t)).collect());
        if side == 1 {
            break;
        }
        level = downsample(&level, side);
        side /= 2;
    }
    out
}

fn unorm8(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// -1..1 stored as 0..255 (decoded as `v * 2 - 1`).
fn snorm8(v: f32) -> u8 {
    unorm8(0.5 * v + 0.5)
}

fn srgb8(linear: f32) -> u8 {
    let c = linear.clamp(0.0, 1.0);
    let s = if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 };
    unorm8(s)
}

/// Linear value of an sRGB-encoded byte.
pub fn srgb_to_linear(v: u8) -> f32 {
    let s = f32::from(v) / 255.0;
    if s <= 0.040_45 { s / 12.92 } else { ((s + 0.055) / 1.055).powf(2.4) }
}

fn generate_layer(layer: Layer, size: usize) -> Surface {
    match layer {
        Layer::Asphalt => asphalt(size),
        Layer::Concrete => concrete(size),
        Layer::Grass => grass(size),
        Layer::Soil => soil(size),
    }
}

/// Texel centres in tile coordinates (0..1), row by row.
fn texels(size: usize) -> impl Iterator<Item = (usize, f64, f64)> {
    (0..size * size).map(move |i| (i, ((i % size) as f64 + 0.5) / size as f64, ((i / size) as f64 + 0.5) / size as f64))
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn lerp3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

fn f32x3(c: [f64; 3]) -> [f32; 3] {
    c.map(|v| v as f32)
}

fn asphalt(size: usize) -> Surface {
    let mut s = Surface::new(size, Layer::Asphalt.tile());
    for (i, u, v) in texels(size) {
        // Stones ~11 mm apart, binder in the gaps between them.
        let w = worley(u, v, 90, 1);
        let edge = w.f2 - w.f1;
        let gap = 0.10 + 0.10 * value_noise(u * 40.0, v * 40.0, 40, 2);
        let stone = smoothstep(gap, gap + 0.16, edge);
        let dome = ((edge - gap) / 0.5).clamp(0.0, 1.0).sqrt();
        let (r, r2, r3) = (unit(w.id, 3), unit(w.id, 4), unit(w.id, 5));
        // Fine sand in the binder.
        let f = worley(u, v, 300, 6);
        let fines = smoothstep(0.12, 0.3, f.f2 - f.f1) * (1.0 - stone);
        s.height[i] = (0.0012 * stone * (0.4 + 0.6 * dome) * (0.6 + 0.4 * r) + 0.0002 * fines) as f32;
        let grey = if r2 > 0.96 { 0.32 } else { 0.07 + 0.15 * r * r };
        let tint = if r3 > 0.5 { [1.06, 1.0, 0.9] } else { [0.95, 1.0, 1.07] };
        let stone_colour = tint.map(|t| t * grey);
        let binder = 0.035 * (0.8 + 0.4 * fbm(u, v, 64, 3, 7)) + 0.02 * fines * unit(f.id, 8);
        s.albedo[i] = f32x3(lerp3([binder; 3], stone_colour, stone));
        let polish = stone * dome;
        s.roughness[i] = (0.92 + (0.62 + 0.12 * r - 0.92) * polish) as f32;
        s.cavity[i] = (0.5 + 0.5 * stone.max(0.4 * fines)) as f32;
        // A painted line: worn through on the highest stone tops in
        // patches, and thinner in places.
        let wear = fbm(u, v, 6, 3, 9);
        let thin = fbm(u, v, 16, 3, 10);
        let worn_top = smoothstep(0.45, 0.75, polish) * smoothstep(0.35, 0.6, wear);
        s.paint[i] = ((1.0 - worn_top) * (0.7 + 0.3 * smoothstep(0.25, 0.5, thin))) as f32;
    }
    s
}

fn concrete(size: usize) -> Surface {
    let mut s = Surface::new(size, Layer::Concrete.tile());
    for (i, u, v) in texels(size) {
        let grain = fbm(u, v, 32, 5, 11);
        let p = worley(u, v, 220, 12);
        let pit = if unit(p.id, 13) < 0.4 { 1.0 - smoothstep(0.05, 0.14, p.f1) } else { 0.0 };
        s.height[i] = (0.0004 * fbm(u, v, 64, 4, 14) - 0.0006 * pit) as f32;
        let base = 0.30 * (0.85 + 0.3 * grain) * (1.0 - 0.3 * pit);
        s.albedo[i] = f32x3([base, base * 0.98, base * 0.94]);
        s.roughness[i] = (0.76 + 0.12 * fbm(u, v, 8, 3, 15)) as f32;
        s.cavity[i] = (1.0 - 0.45 * pit) as f32;
        // Kerb paint: chips knocked out, and patches scuffed thin by tires.
        // Chips: irregular (their edge wanders with noise), varied in size.
        let c = worley(u, v, 48, 16);
        let size = 0.12 + 0.25 * unit(c.id, 19);
        let ragged = c.f1 + 0.25 * (fbm(u, v, 96, 3, 20) - 0.5);
        let chip = if unit(c.id, 17) < 0.1 { 1.0 - smoothstep(size, size + 0.08, ragged) } else { 0.0 };
        let scuff = smoothstep(0.6, 0.78, fbm(u, v, 8, 4, 18));
        s.paint[i] = ((1.0 - chip) * (1.0 - 0.8 * scuff)) as f32;
    }
    s
}

fn grass(size: usize) -> Surface {
    let mut s = Surface::new(size, Layer::Grass.tile());
    // Thatch: dead grass and soil showing between the blades.
    for (i, u, v) in texels(size) {
        let t = 0.7 + 0.6 * fbm(u, v, 24, 4, 21);
        s.albedo[i] = f32x3([0.045 * t, 0.042 * t, 0.018 * t]);
        s.roughness[i] = 1.0;
        s.cavity[i] = 0.45;
    }
    // Blades from above: short strokes, each higher towards its tip, drawn
    // over whatever is lower. ~4 cm long at 2 m per tile.
    let mut rng = Rng(0x5eed_6a55);
    let blades = size * size / 5;
    let max_height = 0.003;
    let scale = size as f64 / 512.0;
    for _ in 0..blades {
        let (x0, y0) = (rng.next() * size as f64, rng.next() * size as f64);
        let angle = rng.next() * std::f64::consts::TAU;
        let len = (5.0 + 12.0 * rng.next()) * scale;
        let top = max_height * (0.5 + 0.5 * rng.next());
        let shade = rng.next();
        let colour = if rng.next() < 0.07 {
            [0.13, 0.13, 0.04] // dry, yellowed
        } else {
            lerp3([0.025, 0.075, 0.012], [0.085, 0.16, 0.03], shade)
        };
        let (dx, dy) = (angle.cos(), angle.sin());
        let steps = (2.0 * len).ceil().max(1.0) as usize;
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let (x, y) = ((x0 + dx * len * t).rem_euclid(size as f64), (y0 + dy * len * t).rem_euclid(size as f64));
            let i = (y as usize % size) * size + x as usize % size;
            let h = (top * (0.3 + 0.7 * t)) as f32;
            if h > s.height[i] {
                s.height[i] = h;
                // Tips catch more light: a little lighter.
                s.albedo[i] = f32x3(colour.map(|c| c * (0.85 + 0.3 * t)));
                s.roughness[i] = 0.88;
                s.cavity[i] = (0.55 + 0.45 * f64::from(h) / max_height) as f32;
            }
        }
    }
    // Clumps: patches a little denser and darker, others paler.
    for (i, u, v) in texels(size) {
        let k = (0.85 + 0.3 * fbm(u, v, 5, 3, 22)) as f32;
        s.albedo[i] = s.albedo[i].map(|c| c * k);
    }
    s
}

fn soil(size: usize) -> Surface {
    let mut s = Surface::new(size, Layer::Soil.tile());
    for (i, u, v) in texels(size) {
        let t = 0.75 + 0.5 * fbm(u, v, 16, 5, 31);
        let p = worley(u, v, 70, 32);
        let pebble = if unit(p.id, 33) < 0.35 { smoothstep(0.3, 0.5, p.f2 - p.f1) } else { 0.0 };
        let r = unit(p.id, 34);
        s.height[i] = (0.002 * fbm(u, v, 24, 4, 35) + 0.003 * pebble) as f32;
        let earth = [0.12 * t, 0.085 * t, 0.055 * t];
        let stone = [0.16 + 0.1 * r, 0.15 + 0.09 * r, 0.13 + 0.08 * r];
        s.albedo[i] = f32x3(lerp3(earth, stone, pebble));
        s.roughness[i] = (0.95 - 0.15 * pebble) as f32;
        s.cavity[i] = (0.6 + 0.4 * pebble.max(t - 0.5)) as f32;
    }
    s
}

/// Four independent smooth noises (each 0..1 over the layer).
fn macro_layer(size: usize) -> Vec<[f32; 4]> {
    let mut out: Vec<[f32; 4]> = texels(size).map(|(_, u, v)| std::array::from_fn(|k| fbm(u, v, 4, 5, 40 + k as u64) as f32)).collect();
    for k in 0..4 {
        let (lo, hi) = out.iter().fold((f32::MAX, f32::MIN), |(lo, hi), t| (lo.min(t[k]), hi.max(t[k])));
        for t in &mut out {
            t[k] = (t[k] - lo) / (hi - lo).max(1e-6);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Tileable noise. Coordinates are in tile units (0..1); `period` lattice
// cells span the tile, and lattice indices wrap at it.

fn hash(x: i64, y: i64, seed: u64) -> u64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed.wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^= h >> 33;
    h = h.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    h ^= h >> 33;
    h = h.wrapping_mul(0xC4CE_B9FE_1A85_EC53);
    h ^ (h >> 33)
}

/// A uniform number in [0, 1) from an id.
fn unit(id: u64, seed: u64) -> f64 {
    (hash(id as i64, 0, seed) >> 11) as f64 / (1u64 << 53) as f64
}

fn lattice(x: i64, y: i64, period: i64, seed: u64) -> f64 {
    (hash(x.rem_euclid(period), y.rem_euclid(period), seed) >> 11) as f64 / (1u64 << 53) as f64
}

/// Value noise in [0, 1] at lattice coordinates (x, y), wrapping at
/// `period` cells (quintic fade: smooth slope across cell edges).
fn value_noise(x: f64, y: f64, period: i64, seed: u64) -> f64 {
    let (x0, y0) = (x.floor(), y.floor());
    let (fx, fy) = (x - x0, y - y0);
    let fade = |t: f64| t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
    let (sx, sy) = (fade(fx), fade(fy));
    let (ix, iy) = (x0 as i64, y0 as i64);
    let h = |dx: i64, dy: i64| lattice(ix + dx, iy + dy, period, seed);
    let top = h(0, 0) + (h(1, 0) - h(0, 0)) * sx;
    let bottom = h(0, 1) + (h(1, 1) - h(0, 1)) * sx;
    top + (bottom - top) * sy
}

/// Fractal sum of `octaves` value noises, `period` cells across the tile
/// for the first and twice as many for each next one, in [0, 1].
fn fbm(u: f64, v: f64, period: i64, octaves: u32, seed: u64) -> f64 {
    let (mut sum, mut total, mut amp, mut p) = (0.0, 0.0, 1.0, period);
    for k in 0..octaves {
        sum += amp * value_noise(u * p as f64, v * p as f64, p, seed.wrapping_add(u64::from(k) * 101));
        total += amp;
        amp *= 0.5;
        p *= 2;
    }
    sum / total
}

/// Distances to the nearest and second-nearest of one jittered point per
/// cell [cell sizes], and the nearest one's id.
#[derive(Debug, Clone, Copy)]
struct Worley {
    f1: f64,
    f2: f64,
    id: u64,
}

fn worley(u: f64, v: f64, period: i64, seed: u64) -> Worley {
    let (x, y) = (u * period as f64, v * period as f64);
    let (cx, cy) = (x.floor() as i64, y.floor() as i64);
    let mut best = Worley { f1: f64::MAX, f2: f64::MAX, id: 0 };
    for dy in -1..=1 {
        for dx in -1..=1 {
            let (gx, gy) = (cx + dx, cy + dy);
            let (wx, wy) = (gx.rem_euclid(period), gy.rem_euclid(period));
            let h = hash(wx, wy, seed);
            let jx = (h & 0xffff) as f64 / 65536.0;
            let jy = ((h >> 16) & 0xffff) as f64 / 65536.0;
            let (px, py) = (gx as f64 + 0.05 + 0.9 * jx, gy as f64 + 0.05 + 0.9 * jy);
            let d = ((px - x).powi(2) + (py - y).powi(2)).sqrt();
            if d < best.f1 {
                best = Worley { f1: d, f2: best.f1, id: h };
            } else if d < best.f2 {
                best.f2 = d;
            }
        }
    }
    best
}

/// A small deterministic generator (xorshift64*), uniform in [0, 1).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn textures() -> &'static SurfaceTextures {
        static T: OnceLock<SurfaceTextures> = OnceLock::new();
        T.get_or_init(|| SurfaceTextures::generate(256))
    }

    fn luminance(t: Rgba8) -> f64 {
        let c = [0, 1, 2].map(|k| f64::from(srgb_to_linear(t[k])));
        0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
    }

    #[test]
    fn every_layer_has_a_full_mip_chain() {
        let t = textures();
        assert_eq!(t.albedo.layers.len(), 4);
        assert_eq!(t.detail.layers.len(), 5);
        for array in [&t.albedo, &t.detail] {
            assert_eq!(array.mips(), 9, "256 .. 1");
            for layer in &array.layers {
                for (k, mip) in layer.iter().enumerate() {
                    assert_eq!(mip.len(), (256 >> k) * (256 >> k));
                }
            }
        }
    }

    #[test]
    fn generation_is_deterministic() {
        assert_eq!(SurfaceTextures::generate(64), SurfaceTextures::generate(64));
    }

    /// Across the wrap the texels differ no more than neighbouring columns
    /// (and rows) inside the tile do: no seam where the tile repeats.
    #[test]
    fn layers_tile_without_seams() {
        let t = textures();
        let n = 256;
        for (array, name) in [(&t.albedo, "albedo"), (&t.detail, "detail")] {
            for (k, layer) in array.layers.iter().enumerate() {
                let m = &layer[0];
                let texel = |x: usize, y: usize| m[(y % n) * n + x % n];
                let step = |a: Rgba8, b: Rgba8| (0..4).map(|c| (f64::from(a[c]) - f64::from(b[c])).abs()).sum::<f64>();
                let col = |x: usize| (0..n).map(|y| step(texel(x, y), texel(x + 1, y))).sum::<f64>() / n as f64;
                let row = |y: usize| (0..n).map(|x| step(texel(x, y), texel(x, y + 1))).sum::<f64>() / n as f64;
                for (wrap, inside, axis) in [(col(n - 1), (0..n - 1).map(col).collect::<Vec<_>>(), "x"), (row(n - 1), (0..n - 1).map(row).collect(), "y")] {
                    let mean = inside.iter().sum::<f64>() / inside.len() as f64;
                    let max = inside.iter().copied().fold(0.0, f64::max);
                    assert!(wrap <= max + 0.5 && wrap < 1.5 * mean + 1.0, "{name} layer {k} along {axis}: wrap {wrap:.1}, inside mean {mean:.1} max {max:.1}");
                }
            }
        }
    }

    #[test]
    fn normals_point_up_and_have_unit_length() {
        let t = textures();
        for layer in &t.detail.layers[..4] {
            for mip in layer {
                for d in mip {
                    let (x, y) = (f64::from(d[0]) / 127.5 - 1.0, f64::from(d[1]) / 127.5 - 1.0);
                    assert!(x * x + y * y < 0.95, "normal too flat to the surface: ({x}, {y})");
                }
            }
        }
    }

    /// The surfaces look like what they are: dark asphalt with lighter
    /// stones, mostly painted lines and kerbs, green grass, brown soil.
    #[test]
    fn surfaces_have_plausible_albedo_roughness_and_paint() {
        let t = textures();
        let mean = |layer: Layer| t.means[layer as usize];
        let asphalt = mean(Layer::Asphalt);
        assert!((0.04..0.12).contains(&asphalt[0]), "asphalt albedo {asphalt:?}");
        assert!((0.7..0.92).contains(&asphalt[3]), "asphalt roughness {asphalt:?}");
        let grass = mean(Layer::Grass);
        assert!(grass[1] > 1.4 * grass[0] && grass[1] > 2.0 * grass[2] && grass[1] < 0.2, "grass {grass:?}");
        let soil = mean(Layer::Soil);
        assert!(soil[0] > soil[1] && soil[1] > soil[2], "soil not brown: {soil:?}");
        let concrete = mean(Layer::Concrete);
        assert!((0.2..0.4).contains(&concrete[1]), "concrete {concrete:?}");
        // Asphalt texels: the stones are lighter than the binder, and a
        // good part of the surface.
        let a = &t.albedo.layers[Layer::Asphalt as usize][0];
        let lum: Vec<f64> = a.iter().map(|&p| luminance(p)).collect();
        let light = lum.iter().filter(|&&l| l > 0.06).count() as f64 / lum.len() as f64;
        assert!((0.25..0.75).contains(&light), "stone share {light}");
        // Paint left on lines and kerbs: mostly, not all.
        let paint = |layer: Layer| {
            let d = &t.detail.layers[layer as usize][0];
            d.iter().map(|p| f64::from(p[2]) / 255.0).sum::<f64>() / d.len() as f64
        };
        assert!((0.7..0.95).contains(&paint(Layer::Asphalt)), "line paint {}", paint(Layer::Asphalt));
        assert!((0.7..0.95).contains(&paint(Layer::Concrete)), "kerb paint {}", paint(Layer::Concrete));
    }

    /// Small mips are rougher where the detail normals disagree (Toksvig),
    /// never smoother.
    #[test]
    fn small_mips_take_the_normals_spread_into_roughness() {
        let t = textures();
        let layer = &t.albedo.layers[Layer::Asphalt as usize];
        let mean_r = |mip: &Vec<Rgba8>| mip.iter().map(|p| f64::from(p[3])).sum::<f64>() / mip.len() as f64 / 255.0;
        let (r0, r4) = (mean_r(&layer[0]), mean_r(&layer[4]));
        assert!(r4 > r0 + 0.01, "mip 0 {r0:.3}, mip 4 {r4:.3}");
        assert!(r4 <= 1.0);
        // The 1 x 1 mip keeps the layer's mean colour (averaged in linear).
        let last = layer.last().unwrap()[0];
        let lin = srgb_to_linear(last[0]);
        assert!((lin - t.means[0][0]).abs() < 0.01, "{lin} vs {}", t.means[0][0]);
    }

    #[test]
    fn macro_noise_spans_its_range_smoothly() {
        let t = textures();
        let m = &t.detail.layers[MACRO_LAYER][0];
        for c in 0..4 {
            let (lo, hi) = m.iter().fold((255u8, 0u8), |(lo, hi), p| (lo.min(p[c]), hi.max(p[c])));
            assert!(lo < 10 && hi > 245, "channel {c}: {lo}..{hi}");
            let step = m.windows(2).map(|w| (i32::from(w[0][c]) - i32::from(w[1][c])).abs()).max().unwrap();
            assert!(step < 40, "channel {c} jumps by {step}");
        }
        // The channels are independent.
        let corr = {
            let n = m.len() as f64;
            let mean = |c: usize| m.iter().map(|p| f64::from(p[c])).sum::<f64>() / n;
            let (m0, m1) = (mean(0), mean(1));
            let cov = m.iter().map(|p| (f64::from(p[0]) - m0) * (f64::from(p[1]) - m1)).sum::<f64>() / n;
            let var = |c: usize, mu: f64| m.iter().map(|p| (f64::from(p[c]) - mu).powi(2)).sum::<f64>() / n;
            cov / (var(0, m0) * var(1, m1)).sqrt()
        };
        assert!(corr.abs() < 0.3, "correlation {corr}");
    }

    #[test]
    fn tiles_divide_two_hundred_metres() {
        for t in Layer::ALL.map(Layer::tile).into_iter().chain([MACRO_TILE]) {
            assert!(((200.0 / t).round() - 200.0 / t).abs() < 1e-9, "{t}");
        }
    }
}
