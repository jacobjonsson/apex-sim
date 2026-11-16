//! Procedural surface textures, generated on the CPU once (like the sky):
//! asphalt, concrete (the kerbs' base), grass, soil and gravel, and a layer of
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
//!
//! The GPU gets the albedo block-compressed ([`SurfaceTextures::albedo_bc`],
//! `bc.rs`), encoded from the finished mips: BC3, sRGB colour with the
//! roughness in its alpha block, a quarter of RGBA8's memory. The detail
//! stays RGBA8: its four independent channels would take two BC5 arrays
//! (normal xy; paint and cavity), and so a third texture fetch per layer,
//! which cost the scene pass more than the bandwidth it saved (`drive
//! bench`, high, procedural: scene 0.715 ms all RGBA8, 0.805 ms with the
//! detail split into BC5, 0.705 ms with the albedo alone in BC3).
//!
//! Photo-scanned texture sets ([`ScannedSet`]: albedo, normal, roughness,
//! ambient occlusion, height, decoded from their files) can take a layer's
//! place ([`SurfaceTextures::with_sets`]): they go through the same mips,
//! Toksvig and seam-hiding in the shaders, at their own tile size. What a
//! scan has no notion of stays procedural: the paint coverage (a line's
//! paint worn off the scanned stones' tops, the kerbs' chips and scuffs).
//! Without sets the textures are exactly the procedural ones.

use crate::bc::{self, BlockFormat};
use crate::png::Image;
use std::sync::OnceLock;

/// Texels along each side of mip 0.
pub const TEXTURE_SIZE: usize = 512;

/// The densest the grass and soil are sampled at [texels/m]: the
/// procedural grass's (512 texels over 2 m).
pub const GROUND_TEXELS_PER_M: f64 = 256.0;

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
    /// A gravel trap: loose rounded stones (5-16 mm), dark gaps between.
    Gravel = 4,
}

impl Layer {
    pub const ALL: [Layer; 5] = [Layer::Asphalt, Layer::Concrete, Layer::Grass, Layer::Soil, Layer::Gravel];

    /// The layer's name in texture manifests.
    pub fn name(self) -> &'static str {
        match self {
            Layer::Asphalt => "asphalt",
            Layer::Concrete => "concrete",
            Layer::Grass => "grass",
            Layer::Soil => "soil",
            Layer::Gravel => "gravel",
        }
    }

    pub fn parse(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|l| l.name() == name)
    }

    /// The ground one tile covers [m] (the shaders get these through the
    /// frame constants). A divisor of 200 m, so the patterns stay
    /// continuous where the shaders' world coordinates wrap (they are
    /// taken modulo 1000 m, and rotated by a 3-4-5 triangle).
    pub fn tile(self) -> f64 {
        match self {
            Layer::Asphalt | Layer::Gravel => 1.0,
            Layer::Concrete | Layer::Grass | Layer::Soil => 2.0,
        }
    }
}

/// Number of surface layers.
pub const LAYERS: usize = Layer::ALL.len();

/// The detail array's layer of large-scale noise.
pub const MACRO_LAYER: usize = LAYERS;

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

    /// Bytes of every layer's mips.
    pub fn bytes(&self) -> usize {
        self.layers.iter().flatten().map(|m| 4 * m.len()).sum()
    }
}

/// A square texture array block-compressed: every layer with its full mip
/// chain, each mip's 4 x 4 blocks row by row (a mip smaller than a block
/// takes one).
#[derive(Debug, Clone, PartialEq)]
pub struct BlockArray {
    pub format: BlockFormat,
    /// Texels along each side of mip 0.
    pub size: usize,
    /// Per layer, per mip (mip 0 first, down to 1 x 1): the blocks.
    pub layers: Vec<Vec<Vec<u8>>>,
}

impl BlockArray {
    pub fn mips(&self) -> usize {
        self.layers.first().map_or(0, Vec::len)
    }

    pub fn bytes(&self) -> usize {
        self.layers.iter().flatten().map(Vec::len).sum()
    }
}

impl BlockArray {
    /// The array's layers as BC3, every mip of a layer on a thread of its
    /// own.
    pub fn bc3(array: &TextureArray) -> Self {
        let layers = std::thread::scope(|s| {
            let jobs: Vec<_> = array
                .layers
                .iter()
                .map(|mips| s.spawn(move || mips.iter().enumerate().map(|(k, m)| bc::encode_bc3(m, (array.size >> k).max(1))).collect::<Vec<_>>()))
                .collect();
            jobs.into_iter().map(|j| j.join().expect("texture compression panicked")).collect()
        });
        Self { format: BlockFormat::Bc3, size: array.size, layers }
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
    /// The albedo as the GPU gets it: BC3.
    pub albedo_bc: BlockArray,
    /// Mean linear albedo (rgb) and roughness (a) of each layer's mip 0.
    pub means: [[f32; 4]; LAYERS],
    /// The ground each layer's tile covers [m]: [`Layer::tile`], or a
    /// scanned set's own.
    pub tiles: [f64; LAYERS],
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
        Self::assemble(size, &surfaces, macro_noise, Layer::ALL.map(Layer::tile))
    }

    /// The textures with scanned sets in place of their layers, at `size`
    /// texels per side (a power of two; [`scanned_size`] picks one), the
    /// other layers procedural. No sets: exactly [`Self::generate`].
    pub fn with_sets(size: usize, sets: &[ScannedSet]) -> Result<Self, String> {
        assert!(size.is_power_of_two() && size >= 4, "texture size {size}");
        for (k, set) in sets.iter().enumerate() {
            set.check()?;
            if sets[..k].iter().any(|s| s.layer == set.layer) {
                return Err(format!("two texture sets for the {} layer", set.layer.name()));
            }
        }
        if sets.is_empty() {
            return Ok(Self::generate(size));
        }
        let (surfaces, macro_noise) = std::thread::scope(|s| {
            let jobs: Vec<_> = Layer::ALL
                .iter()
                .map(|&layer| {
                    let set = sets.iter().find(|s| s.layer == layer);
                    s.spawn(move || match set {
                        Some(set) => set.surface(size),
                        None => generate_layer(layer, size),
                    })
                })
                .collect();
            let macro_noise = s.spawn(move || macro_layer(size));
            let surfaces: Vec<Surface> = jobs.into_iter().map(|j| j.join().expect("texture generation panicked")).collect();
            (surfaces, macro_noise.join().expect("texture generation panicked"))
        });
        let tiles = Layer::ALL.map(|l| sets.iter().find(|s| s.layer == l).map_or(l.tile(), |s| s.tile));
        Ok(Self::assemble(size, &surfaces, macro_noise, tiles))
    }

    fn assemble(size: usize, surfaces: &[Surface], macro_noise: Vec<[f32; 4]>, tiles: [f64; LAYERS]) -> Self {
        let mut means = [[0.0f32; 4]; LAYERS];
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
        let (albedo, detail) = (TextureArray { size, layers: albedo }, TextureArray { size, layers: detail });
        let albedo_bc = BlockArray::bc3(&albedo);
        Self { albedo, detail, albedo_bc, means, tiles }
    }

    /// How much the shaders widen the grass and soil's gradients, so they
    /// are sampled at no more than [`GROUND_TEXELS_PER_M`] (1 for the
    /// procedural textures). A scanned lawn at 1024 texels over 1.25 m
    /// would otherwise be read at three times the procedural grass's
    /// density over most of the screen, for detail too fine to see from
    /// the car: with the stand-in sets the scene pass took 5.8 % longer
    /// than procedural (`drive bench`, high), 3.4 % with this cap.
    ///
    /// The soil takes it everywhere; the grass only from some 20 m out
    /// (`fetch_layer` in shaders.hlsl). Nearer, where a pixel covers less
    /// than a texel at [`GROUND_TEXELS_PER_M`], it is read at its own
    /// resolution, and in between the widening grows with the pixel's
    /// footprint: with the full cap the verge next to the car came out
    /// as blurred as a 6 mm texel against the procedural grass's 4 mm
    /// grain (APE-149).
    pub fn ground_gradient_scale(&self) -> f32 {
        let densest = [Layer::Grass, Layer::Soil].map(|l| self.albedo.size as f64 / self.tiles[l as usize]).into_iter().fold(0.0, f64::max);
        (densest / GROUND_TEXELS_PER_M).max(1.0) as f32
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
    /// Unit normals as given (a scanned normal map) instead of from the
    /// heights.
    normals: Option<Vec<[f32; 3]>>,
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
            normals: None,
        }
    }

    /// Unit normals: as given, or from the height field (central
    /// differences, wrapping).
    fn normals(&self, size: usize) -> Vec<[f32; 3]> {
        if let Some(n) = &self.normals {
            return n.clone();
        }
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
pub(crate) fn downsample<const N: usize>(level: &[[f32; N]], side: usize) -> Vec<[f32; N]> {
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

pub(crate) fn unorm8(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// -1..1 stored as 0..255 (decoded as `v * 2 - 1`).
fn snorm8(v: f32) -> u8 {
    unorm8(0.5 * v + 0.5)
}

pub(crate) fn srgb8(linear: f32) -> u8 {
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
        Layer::Gravel => gravel(size),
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

/// A gravel trap's bed: loose rounded stones, the larger ~18 mm apart with
/// smaller ones in the gaps between, no binder: the gaps are shadow. Each
/// stone its own shade of buff (in brightness only: a block of four
/// colours along a line, as BC3 keeps, holds that and not hue too; the
/// shaders vary the tint over metres), dusty, so rough even on top.
fn gravel(size: usize) -> Surface {
    let mut s = Surface::new(size, Layer::Gravel.tile());
    let pick = |r: f64| [0.42, 0.37, 0.28].map(|c| c * (0.75 + 0.6 * r * r));
    for (i, u, v) in texels(size) {
        // Stones: rounded (a dome from their edge), the gaps between their
        // cells a few millimetres wide, wandering with noise.
        let stone_at = |w: &Worley, gap: f64| {
            let edge = w.f2 - w.f1;
            (smoothstep(gap, gap + 0.12, edge), ((edge - gap) / 0.45).clamp(0.0, 1.0).sqrt())
        };
        let big = worley(u, v, 56, 51);
        let small = worley(u, v, 110, 52);
        let gap = 0.12 + 0.12 * value_noise(u * 50.0, v * 50.0, 50, 53);
        let (b, b_dome) = stone_at(&big, gap);
        let (sm, s_dome) = stone_at(&small, 0.2);
        // A small stone shows only where no big one lies, lower down.
        let small_here = sm * (1.0 - b);
        let stone = b.max(0.85 * small_here);
        let (id, dome, lift) = if b >= small_here { (big.id, b_dome, 1.0) } else { (small.id, s_dome, 0.5) };
        let (r, r2) = (unit(id, 54), unit(id, 55));
        s.height[i] = (0.005 * lift * stone * (0.35 + 0.65 * dome) * (0.7 + 0.3 * r2)) as f32;
        let tone = 0.8 + 0.3 * r2;
        let colour = pick(r).map(|c| c * tone * (0.85 + 0.15 * dome));
        // Dust and fines in the gaps, in shadow.
        let gap_colour = [0.42, 0.37, 0.28].map(|c| c * 0.17 * (0.8 + 0.4 * fbm(u, v, 32, 3, 56)));
        s.albedo[i] = f32x3(lerp3(gap_colour, colour, stone));
        s.roughness[i] = (1.0 - 0.22 * stone * dome) as f32;
        s.cavity[i] = (0.25 + 0.75 * stone * (0.5 + 0.5 * dome)) as f32;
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
// Photo-scanned texture sets.

/// Largest texture side scanned sets are kept at (larger images are
/// filtered down): 2048 texels over a 2 m tile is 1 mm a texel.
pub const MAX_SCANNED_SIZE: usize = 2048;

/// Which way a normal map's green channel points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NormalY {
    /// Up the image: OpenGL's convention (Poly Haven's `nor_gl`,
    /// ambientCG's `NormalGL`).
    OpenGl,
    /// Down the image: Direct3D's (`nor_dx`, `NormalDX`).
    DirectX,
}

/// A photo-scanned texture set for one layer, its images as decoded.
///
/// The image is laid on the ground with its columns along world x and its
/// rows along world y (the shaders' uv; from above, north up, it shows
/// upside down, which no ground scan minds): so a normal map's red is
/// world x and its green world y, or -y for [`NormalY::OpenGl`], whose
/// green points up the image, towards row 0.
#[derive(Debug, Clone)]
pub struct ScannedSet {
    pub layer: Layer,
    /// The ground the image covers [m]: a divisor of 200 m, as
    /// [`Layer::tile`] (a scan's own size is rounded to one).
    pub tile: f64,
    /// Colour, sRGB-encoded (RGB; any alpha is ignored).
    pub albedo: Image,
    /// Tangent-space normals: red x, green y (see `normal_y`), blue out of
    /// the surface, 0 .. 1 for -1 .. 1.
    pub normal: Option<Image>,
    pub normal_y: NormalY,
    /// Perceptual roughness (the first channel).
    pub roughness: Option<Image>,
    /// Ambient occlusion: how much sky light reaches the texel (the first
    /// channel). Becomes the layer's cavity.
    pub ao: Option<Image>,
    /// Height, 0 lowest .. 1 highest (the first channel): the cavity when
    /// there is no AO, the normals when there is no normal map, and where
    /// a line's paint wears through on asphalt (the highest stones).
    pub height: Option<Image>,
    /// Albedo variation broader than this [m] is taken out (0: none). A
    /// scan's uneven light and its blotches repeat with every tile, and
    /// that is what gives the tiling away; the shaders' macro noise varies
    /// the surface over tens of metres instead.
    pub flatten: f64,
}

/// Relief assumed when normals come from a height map alone [m].
const HEIGHT_RELIEF: f64 = 0.003;

impl ScannedSet {
    fn check(&self) -> Result<(), String> {
        let name = self.layer.name();
        let per_200 = 200.0 / self.tile;
        if !(self.tile > 0.0 && (per_200 - per_200.round()).abs() < 1e-6) {
            return Err(format!("{name}: tile {} m does not divide 200 m (the shaders' wrap; try {})", self.tile, nearest_tile(self.tile)));
        }
        if !(self.flatten >= 0.0 && self.flatten.is_finite()) {
            return Err(format!("{name}: flatten {} m must be 0 or more", self.flatten));
        }
        let maps = [("albedo", Some(&self.albedo), 3), ("normal", self.normal.as_ref(), 3), ("roughness", self.roughness.as_ref(), 1)];
        let more = [("ao", self.ao.as_ref(), 1), ("height", self.height.as_ref(), 1)];
        for (map, image, channels) in maps.into_iter().chain(more) {
            if let Some(i) = image
                && (i.width == 0 || i.height == 0 || i.channels < channels)
            {
                return Err(format!("{name} {map}: {} x {} with {} channels, needs {channels}", i.width, i.height, i.channels));
            }
        }
        Ok(())
    }

    /// The layer at `size` x `size` texels.
    fn surface(&self, size: usize) -> Surface {
        let mut s = Surface::new(size, self.tile);
        let n = size * size;
        let colour = fit(&self.albedo, size, |p| [srgb_to_linear_f(p[0]), srgb_to_linear_f(p[1]), srgb_to_linear_f(p[2]), 0.0]);
        s.albedo = colour.iter().map(|c| [c[0], c[1], c[2]]).collect();
        let radius = (self.flatten / self.tile * size as f64 / 2.0).round() as usize;
        if self.flatten > 0.0 && radius >= 1 && 2 * radius < size {
            flatten(&mut s.albedo, size, radius);
        }
        let height = self.height.as_ref().map(|h| fit(h, size, |p| [p[0], 0.0, 0.0, 0.0]).into_iter().map(|t| t[0]).collect::<Vec<f32>>());
        let sign = if self.normal_y == NormalY::OpenGl { -1.0 } else { 1.0 };
        if let Some(normal) = &self.normal {
            let raw = fit(normal, size, |p| [2.0 * p[0] - 1.0, sign * (2.0 * p[1] - 1.0), 2.0 * p[2] - 1.0, 0.0]);
            s.normals = Some(
                raw.iter()
                    .map(|v| {
                        let z = v[2].max(0.05);
                        let len = (v[0] * v[0] + v[1] * v[1] + z * z).sqrt();
                        [v[0] / len, v[1] / len, z / len]
                    })
                    .collect(),
            );
        } else if let Some(h) = &height {
            s.height = h.iter().map(|&v| (f64::from(v) * HEIGHT_RELIEF) as f32).collect();
        }
        s.roughness = match &self.roughness {
            Some(r) => fit(r, size, |p| [p[0], 0.0, 0.0, 0.0]).into_iter().map(|t| t[0].clamp(0.02, 1.0)).collect(),
            None => vec![mean_roughness(self.layer); n],
        };
        if let Some(ao) = &self.ao {
            s.cavity = fit(ao, size, |p| [p[0], 0.0, 0.0, 0.0]).into_iter().map(|t| t[0]).collect();
        } else if let Some(h) = &height {
            let (lo, hi) = h.iter().fold((f32::MAX, f32::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
            s.cavity = h.iter().map(|&v| 0.5 + 0.5 * (v - lo) / (hi - lo).max(1e-6)).collect();
        }
        s.paint = match (self.layer, &height) {
            (Layer::Asphalt, Some(h)) => asphalt_paint(h, size),
            (Layer::Asphalt | Layer::Concrete, _) => generate_layer(self.layer, size).paint,
            _ => vec![1.0; n],
        };
        s
    }
}

/// The nearest tile size that divides 200 m [m].
pub fn nearest_tile(metres: f64) -> f64 {
    let k = (200.0 / metres.max(1e-3)).round().max(1.0);
    200.0 / k
}

/// The texture side for `sets`: their largest image's, up to a power of
/// two, at least [`TEXTURE_SIZE`] and at most [`MAX_SCANNED_SIZE`].
pub fn scanned_size(sets: &[ScannedSet]) -> usize {
    let side = sets.iter().map(|s| s.albedo.width.max(s.albedo.height)).max().unwrap_or(TEXTURE_SIZE);
    side.next_power_of_two().clamp(TEXTURE_SIZE, MAX_SCANNED_SIZE)
}

fn srgb_to_linear_f(s: f32) -> f32 {
    if s <= 0.040_45 { s / 12.92 } else { ((s + 0.055) / 1.055).powf(2.4) }
}

fn mean_roughness(layer: Layer) -> f32 {
    let s = generate_layer(layer, 32);
    s.roughness.iter().sum::<f32>() / s.roughness.len() as f32
}

/// The image at `size` x `size`, each pixel mapped by `map` (its samples,
/// 0..1) first: box-filtered down where the image is larger, bilinear
/// (wrapping) where it is smaller.
fn fit(img: &Image, size: usize, map: impl Fn([f32; 4]) -> [f32; 4]) -> Vec<[f32; 4]> {
    let src: Vec<[f32; 4]> = (0..img.width * img.height)
        .map(|i| {
            let (x, y) = (i % img.width, i / img.width);
            map(std::array::from_fn(|c| if c < img.channels { img.at(x, y, c) } else { 1.0 }))
        })
        .collect();
    let (wx, wy) = (axis_weights(img.width, size), axis_weights(img.height, size));
    // Along x, then y.
    let mut rows = vec![[0.0f32; 4]; size * img.height];
    for y in 0..img.height {
        for (x, w) in wx.iter().enumerate() {
            rows[y * size + x] = weighted(w.iter().map(|&(i, k)| (&src[y * img.width + i], k)));
        }
    }
    let mut out = vec![[0.0f32; 4]; size * size];
    for (y, w) in wy.iter().enumerate() {
        for x in 0..size {
            out[y * size + x] = weighted(w.iter().map(|&(i, k)| (&rows[i * size + x], k)));
        }
    }
    out
}

fn weighted<'a>(taps: impl Iterator<Item = (&'a [f32; 4], f32)>) -> [f32; 4] {
    let mut t = [0.0f32; 4];
    for (v, k) in taps {
        for c in 0..4 {
            t[c] += k * v[c];
        }
    }
    t
}

/// Per output texel along an axis of `n` source texels: the source texels
/// and their weights.
fn axis_weights(n: usize, size: usize) -> Vec<Vec<(usize, f32)>> {
    (0..size)
        .map(|i| {
            if n >= size {
                let (a, b) = (i * n / size, ((i + 1) * n / size).max(i * n / size + 1));
                (a..b).map(|j| (j, 1.0 / (b - a) as f32)).collect()
            } else {
                let p = (i as f64 + 0.5) * n as f64 / size as f64 - 0.5;
                let f = p.floor();
                let t = (p - f) as f32;
                let i0 = (f as i64).rem_euclid(n as i64) as usize;
                vec![(i0, 1.0 - t), ((i0 + 1) % n, t)]
            }
        })
        .collect()
}

/// Divide the colour by its luminance blurred over `radius` texels (three
/// wrapping box blurs, about a Gaussian), times the mean: the broad
/// variation goes, the fine stays, the mean is kept.
fn flatten(albedo: &mut [[f32; 3]], size: usize, radius: usize) {
    let lum: Vec<f32> = albedo.iter().map(|c| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]).collect();
    let mean = lum.iter().sum::<f32>() / lum.len() as f32;
    let mut b = lum;
    for _ in 0..3 {
        b = box_blur(&b, size, radius);
    }
    for (c, &l) in albedo.iter_mut().zip(&b) {
        let k = (mean / l.max(1e-5)).clamp(0.5, 2.0);
        *c = c.map(|v| v * k);
    }
}

/// Mean over (2 radius + 1)^2 texels, wrapping (running sums).
fn box_blur(v: &[f32], size: usize, radius: usize) -> Vec<f32> {
    let pass = |v: &[f32], at: &dyn Fn(usize, usize) -> usize| {
        let mut out = vec![0.0f32; v.len()];
        let k = 1.0 / (2 * radius + 1) as f32;
        for line in 0..size {
            let mut sum: f32 = (0..=2 * radius).map(|j| v[at(line, (j + size - radius) % size)]).sum();
            for i in 0..size {
                out[at(line, i)] = sum * k;
                sum += v[at(line, (i + radius + 1) % size)] - v[at(line, (i + size - radius) % size)];
            }
        }
        out
    };
    let h = pass(v, &|line, i| line * size + i);
    pass(&h, &|line, i| i * size + line)
}

/// A painted line on scanned asphalt: as the procedural one, worn through
/// on the highest stones (the top tenth to third of the heights), in
/// patches, and thinner in places.
fn asphalt_paint(height: &[f32], size: usize) -> Vec<f32> {
    let mut sorted = height.to_vec();
    sorted.sort_by(f32::total_cmp);
    let pct = |p: f64| f64::from(sorted[((sorted.len() - 1) as f64 * p) as usize]);
    let (lo, hi) = (pct(0.6), pct(0.9));
    texels(size)
        .map(|(i, u, v)| {
            let top = smoothstep(lo, hi.max(lo + 1e-6), f64::from(height[i]));
            let wear = fbm(u, v, 6, 3, 9);
            let thin = fbm(u, v, 16, 3, 10);
            let worn_top = top * smoothstep(0.35, 0.6, wear);
            ((1.0 - worn_top) * (0.7 + 0.3 * smoothstep(0.25, 0.5, thin))) as f32
        })
        .collect()
}

/// A stand-in for a scanned set, made from the procedural layer: its maps
/// as 8-bit RGBA images (`size` x `size`, row by row), as a set's files
/// would hold them, for exercising the loader without downloads. The
/// layer is repeated to cover `tile` at about its own scale, and the
/// albedo gets broad blotches (+-35 % over half the image) as a photo
/// scan has: [`ScannedSet::flatten`] should take them out again.
#[derive(Debug, Clone)]
pub struct StandIn {
    pub size: usize,
    /// sRGB colour.
    pub albedo: Vec<u8>,
    /// Tangent-space normal, green as `normal_y` says.
    pub normal: Vec<u8>,
    pub roughness: Vec<u8>,
    pub ao: Vec<u8>,
    pub height: Vec<u8>,
}

pub fn stand_in(layer: Layer, tile: f64, size: usize, normal_y: NormalY) -> StandIn {
    assert!(size.is_power_of_two() && size >= 4, "texture size {size}");
    let repeats = ((tile / layer.tile()).round().max(1.0) as usize).next_power_of_two().min(size / 4);
    let small = size / repeats;
    let s = generate_layer(layer, small);
    let normals = s.normals(small);
    let at = |i: usize| (i / size % small) * small + i % size % small;
    let (lo, hi) = s.height.iter().fold((f32::MAX, f32::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
    let grey = |v: f32| {
        let b = unorm8(v);
        [b, b, b, 255]
    };
    let sign = if normal_y == NormalY::OpenGl { -1.0 } else { 1.0 };
    let mut out = StandIn { size, albedo: Vec::new(), normal: Vec::new(), roughness: Vec::new(), ao: Vec::new(), height: Vec::new() };
    for (i, u, v) in texels(size) {
        let k = at(i);
        let blotch = (1.0 + 0.7 * (fbm(u, v, 2, 3, 77) - 0.5)) as f32;
        let c = s.albedo[k].map(|c| c * blotch);
        out.albedo.extend([srgb8(c[0]), srgb8(c[1]), srgb8(c[2]), 255]);
        let n = normals[k];
        out.normal.extend([snorm8(n[0]), snorm8(sign * n[1]), snorm8(n[2]), 255]);
        out.roughness.extend(grey(s.roughness[k]));
        out.ao.extend(grey(s.cavity[k]));
        out.height.extend(grey((s.height[k] - lo) / (hi - lo).max(1e-9)));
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
        assert_eq!(t.albedo.layers.len(), LAYERS);
        assert_eq!(t.detail.layers.len(), LAYERS + 1);
        assert_eq!(MACRO_LAYER, LAYERS);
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
    /// stones, mostly painted lines and kerbs, green grass, brown soil,
    /// buff gravel: light stones with dark gaps between them.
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
        let gravel = mean(Layer::Gravel);
        assert!(gravel[0] > gravel[2] && (0.2..0.45).contains(&gravel[1]) && gravel[3] > 0.75, "gravel {gravel:?}");
        let g = &t.albedo.layers[Layer::Gravel as usize][0];
        let lum: Vec<f64> = g.iter().map(|&p| luminance(p)).collect();
        let gaps = lum.iter().filter(|&&l| l < 0.1).count() as f64 / lum.len() as f64;
        assert!((0.05..0.35).contains(&gaps), "gravel gap share {gaps}");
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

    /// A stand-in's maps through PNG files and back, as a set.
    fn round_trip(layer: Layer, tile: f64, size: usize, written: NormalY, read: NormalY, flatten: f64) -> ScannedSet {
        let s = stand_in(layer, tile, size, written);
        let png = |rgba: &[u8]| crate::png::decode_png(&crate::png::encode_png(size as u32, size as u32, rgba)).unwrap();
        ScannedSet {
            layer,
            tile,
            albedo: png(&s.albedo),
            normal: Some(png(&s.normal)),
            normal_y: read,
            roughness: Some(png(&s.roughness)),
            ao: Some(png(&s.ao)),
            height: Some(png(&s.height)),
            flatten,
        }
    }

    /// No sets: the procedural textures exactly, so a checkout without the
    /// downloaded files looks as it did.
    #[test]
    fn without_sets_the_textures_are_the_procedural_ones() {
        assert_eq!(&SurfaceTextures::with_sets(256, &[]).unwrap(), textures());
        assert_eq!(textures().tiles, Layer::ALL.map(Layer::tile));
        assert_eq!(textures().ground_gradient_scale(), 1.0);
    }

    /// A stand-in made from the procedural asphalt at its own tile reads
    /// back as that layer: the same normals (to 8 bits), roughness, mean
    /// colour; the other layers untouched; the set's tile in `tiles`.
    #[test]
    fn a_stand_in_reads_back_as_its_procedural_layer() {
        let size = 64;
        let set = round_trip(Layer::Asphalt, 1.0, size, NormalY::OpenGl, NormalY::OpenGl, 0.0);
        let got = set.surface(size);
        let want = generate_layer(Layer::Asphalt, size);
        let (gn, wn) = (got.normals(size), want.normals(size));
        for (g, w) in gn.iter().zip(&wn) {
            assert!((0..3).all(|k| (g[k] - w[k]).abs() < 0.02), "normal {g:?} vs {w:?}");
        }
        for (g, w) in got.roughness.iter().zip(&want.roughness) {
            assert!((g - w).abs() < 0.005);
        }
        let t = SurfaceTextures::with_sets(size, std::slice::from_ref(&set)).unwrap();
        let p = SurfaceTextures::generate(size);
        assert_eq!(t.albedo.layers[1..], p.albedo.layers[1..]);
        assert_eq!(t.detail.layers[1..], p.detail.layers[1..]);
        assert_eq!(t.tiles, [1.0, 2.0, 2.0, 2.0, 1.0]);
        // The blotches are in the stand-in, about the same mean.
        assert!((t.means[0][1] / p.means[0][1] - 1.0).abs() < 0.1, "{:?} vs {:?}", t.means[0], p.means[0]);
        // Paint is worn off the high stones only, mostly left.
        let paint = got.paint.iter().sum::<f32>() / got.paint.len() as f32;
        assert!((0.7..0.97).contains(&paint), "paint {paint}");
    }

    /// Green up the image (OpenGL) is towards row 0, which is world -y;
    /// read with the wrong convention the y tilt flips.
    #[test]
    fn normal_maps_follow_their_convention() {
        let size = 32;
        let gl = round_trip(Layer::Soil, 2.0, size, NormalY::OpenGl, NormalY::OpenGl, 0.0).surface(size).normals(size);
        let dx = round_trip(Layer::Soil, 2.0, size, NormalY::DirectX, NormalY::DirectX, 0.0).surface(size).normals(size);
        let wrong = round_trip(Layer::Soil, 2.0, size, NormalY::OpenGl, NormalY::DirectX, 0.0).surface(size).normals(size);
        for ((a, b), c) in gl.iter().zip(&dx).zip(&wrong) {
            assert!((a[1] - b[1]).abs() < 0.02 && (a[1] + c[1]).abs() < 0.02, "{a:?} {b:?} {c:?}");
        }
        // One texel tilted up the image: its normal leans to world -y.
        let mut img = Image { width: 4, height: 4, channels: 3, samples: vec![32768; 48] };
        for p in img.samples.chunks_mut(3) {
            p[1] = 49151;
            p[2] = 56756;
        }
        let set = ScannedSet { normal: Some(img), ..round_trip(Layer::Soil, 2.0, 4, NormalY::OpenGl, NormalY::OpenGl, 0.0) };
        let n = set.surface(4).normals(4);
        assert!(n.iter().all(|n| n[1] < -0.4 && n[0].abs() < 0.01), "{:?}", n[0]);
    }

    /// Flattening takes out the stand-in's broad blotches, keeping the
    /// mean and the fine grain.
    #[test]
    fn flattening_removes_broad_variation() {
        let size = 128;
        let broad = |s: &Surface| {
            let lum: Vec<f32> = s.albedo.iter().map(|c| c[1]).collect();
            let b = box_blur(&box_blur(&lum, size, 8), size, 8);
            let m = b.iter().sum::<f32>() / b.len() as f32;
            ((b.iter().map(|v| (v - m).powi(2)).sum::<f32>() / b.len() as f32).sqrt() / m, m)
        };
        let raw = round_trip(Layer::Concrete, 2.0, size, NormalY::OpenGl, NormalY::OpenGl, 0.0).surface(size);
        let flat = round_trip(Layer::Concrete, 2.0, size, NormalY::OpenGl, NormalY::OpenGl, 0.25).surface(size);
        let ((raw_var, raw_mean), (flat_var, flat_mean)) = (broad(&raw), broad(&flat));
        assert!(flat_var < 0.4 * raw_var, "broad variation {raw_var:.3} -> {flat_var:.3}");
        assert!((flat_mean / raw_mean - 1.0).abs() < 0.03);
        let fine = |s: &Surface| s.albedo.windows(2).map(|w| (w[0][1] - w[1][1]).abs()).sum::<f32>();
        assert!(fine(&flat) > 0.8 * fine(&raw));
    }

    #[test]
    fn sets_are_checked_and_sized() {
        let set = round_trip(Layer::Grass, 2.0, 16, NormalY::OpenGl, NormalY::OpenGl, 0.0);
        let bad = ScannedSet { tile: 1.4, ..set.clone() };
        let e = SurfaceTextures::with_sets(16, &[bad]).unwrap_err();
        assert!(e.contains("does not divide 200 m"), "{e}");
        let e = SurfaceTextures::with_sets(16, &[set.clone(), set.clone()]).unwrap_err();
        assert!(e.contains("two texture sets"), "{e}");
        assert!((nearest_tile(1.3) - 200.0 / 154.0).abs() < 1e-12);
        assert_eq!(scanned_size(&[]), TEXTURE_SIZE);
        let wide = |w: usize| ScannedSet { albedo: Image { width: w, height: 600, channels: 3, samples: vec![0; w * 600 * 3] }, ..set.clone() };
        assert_eq!(scanned_size(&[wide(1000)]), 1024);
        assert_eq!(scanned_size(&[wide(8192)]), MAX_SCANNED_SIZE);
    }

    /// Fitting an image: a 2:1 box down, a wrapping bilinear up.
    #[test]
    fn images_fit_the_texture_size() {
        let img = Image { width: 4, height: 2, channels: 1, samples: vec![0, 65535, 0, 65535, 65535, 65535, 0, 0] };
        let down = fit(&img, 2, |p| p);
        assert_eq!(down.iter().map(|t| t[0]).collect::<Vec<_>>(), [0.5, 0.5, 1.0, 0.0]);
        let up = fit(&img, 8, |p| p);
        // The corner texel mixes in the far column and row (wrapping):
        // x 0.25 col 3 + 0.75 col 0, y 0.375 row 1 + 0.625 row 0.
        assert!((up[0][0] - 0.4375).abs() < 1e-6, "{}", up[0][0]);
        assert!(up.iter().all(|t| (0.0..=1.0).contains(&t[0])));
    }

    /// The compressed albedo: every layer and mip, decoding close to the
    /// texels (colour within 6 of 255 rms: the asphalt's and the grass's
    /// colour changes from texel to texel, more than a block's line of
    /// four colours holds), a quarter of the memory.
    #[test]
    fn compressed_albedo_decodes_close_to_the_texels() {
        let t = textures();
        let c = &t.albedo_bc;
        assert_eq!((c.format, c.layers.len(), c.mips()), (BlockFormat::Bc3, LAYERS, 9));
        // But for the 2 x 2 and 1 x 1 mips, a whole block each: 108 bytes
        // more per layer than a quarter.
        assert_eq!(4 * c.bytes(), t.albedo.bytes() + LAYERS * 108);
        let rms = |pairs: &mut dyn Iterator<Item = (u8, u8)>| {
            let (sum, n) = pairs.fold((0.0, 0.0), |(s, n), (a, b)| (s + (f64::from(a) - f64::from(b)).powi(2), n + 1.0));
            (sum / n).sqrt()
        };
        for (k, layer) in t.albedo.layers.iter().enumerate() {
            for (m, mip) in layer.iter().enumerate() {
                let back = bc::decode_bc3(&c.layers[k][m], 256 >> m);
                let colour = rms(&mut mip.iter().zip(&back).flat_map(|(a, b)| (0..3).map(move |i| (a[i], b[i]))));
                let rough = rms(&mut mip.iter().zip(&back).map(|(a, b)| (a[3], b[3])));
                assert!(colour < 6.0 && rough < 3.0, "albedo layer {k} mip {m}: colour rms {colour:.2}, roughness rms {rough:.2}");
            }
            // The tone the shaders divide by is kept: the mean colour
            // through the compression.
            let back = bc::decode_bc3(&c.layers[k][0], 256);
            let mean = back.iter().map(|p| f64::from(srgb_to_linear(p[1]))).sum::<f64>() / back.len() as f64;
            assert!((mean / f64::from(t.means[k][1]) - 1.0).abs() < 0.02, "layer {k}: {mean} vs {}", t.means[k][1]);
        }
    }

    #[test]
    fn tiles_divide_two_hundred_metres() {
        for t in Layer::ALL.map(Layer::tile).into_iter().chain([MACRO_TILE]) {
            assert!(((200.0 / t).round() - 200.0 / t).abs() < 1e-9, "{t}");
        }
    }
}
