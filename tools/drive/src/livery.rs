//! Liveries for a field of cars (APE-25, APE-183): each car number gets
//! its own colours (body, centre stripe, helmet) from an original palette,
//! and its paint is printed into the car's texture (`skin.rs`): the stripe
//! along the top, the number on white roundels on the nose and both
//! sidepods (the front end's race-number font, `apex_render::font`), made
//! up sponsors' names in the stripe's colour on the nose, the engine cover
//! and the sidepods, and the panels' seams with their quarter-turn
//! fasteners. The tires get their maker's name and size on both
//! sidewalls. No real teams, sponsors, tire makers or liveries: plain
//! two-colour schemes, chosen to tell 24 cars apart at a glance (no two
//! neighbours in the palette share a body colour, and the common
//! motorsport colour pairs that belong to famous teams are left out), and
//! names invented for this sim.
//!
//! Number 1 wears the car's original colours (dark blue, white stripe,
//! yellow helmet), so a car alone looks as it did. Every car of a field
//! has its own colour image (a layer of the renderer's texture arrays);
//! the seams, fasteners, lettering, how rough each spot is (orm) and its
//! relief (normals) are the same on all, one layer each.
//!
//! Everything is placed in the car's own coordinates, on the points each
//! texel shows (`skin::bake`), never by hand in the image.

use crate::car_model::{NumberPanel, Panel};
use crate::skin::{Bake, EMPTY, Layout, Strokes, coverage};
use apex_render::mesh::TireShape;
use apex_render::mesh_textures::encode_normal;
use apex_render::{Material, MeshTextures, TextureLayers, font};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// A car's colours [linear RGB].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Livery {
    pub body: [f32; 3],
    pub stripe: [f32; 3],
    pub helmet: [f32; 3],
}

/// sRGB (0..255) to linear.
const fn rgb(r: u8, g: u8, b: u8) -> [f32; 3] {
    [lin(r), lin(g), lin(b)]
}

/// One sRGB channel to linear, by a table of squares (const fn has no
/// powf): (c/255)^2.2 within a few per cent over the range used.
const fn lin(c: u8) -> f32 {
    let x = c as f32 / 255.0;
    // x^2.2 ~ x^2 * (0.8 + 0.2 x): exact at 0 and 1, within 0.01 between.
    x * x * (0.8 + 0.2 * x)
}

const WHITE: [f32; 3] = [0.80, 0.80, 0.78];
const BLACK: [f32; 3] = [0.012, 0.012, 0.014];
const YELLOW: [f32; 3] = rgb(242, 194, 0);
const RED: [f32; 3] = rgb(200, 30, 30);
const ORANGE: [f32; 3] = rgb(232, 106, 16);
const NAVY: [f32; 3] = rgb(20, 40, 90);
const CREAM: [f32; 3] = rgb(232, 221, 181);

const fn livery(body: [f32; 3], stripe: [f32; 3], helmet: [f32; 3]) -> Livery {
    Livery { body, stripe, helmet }
}

/// The palette, by car number from 1 (then round again).
pub const PALETTE: [Livery; 24] = [
    // 1: the car's own colours.
    livery([0.02, 0.11, 0.42], WHITE, [0.85, 0.62, 0.05]),
    livery(RED, WHITE, WHITE),
    livery(rgb(30, 122, 60), YELLOW, rgb(30, 122, 60)),
    livery(YELLOW, BLACK, BLACK),
    livery(ORANGE, NAVY, WHITE),
    livery(WHITE, RED, RED),
    livery(rgb(90, 42, 140), WHITE, YELLOW),
    livery(rgb(19, 140, 140), WHITE, WHITE),
    livery(BLACK, ORANGE, ORANGE),
    livery(rgb(79, 163, 224), WHITE, NAVY),
    livery(rgb(122, 20, 36), CREAM, CREAM),
    livery(rgb(140, 198, 63), BLACK, WHITE),
    livery(rgb(224, 79, 140), WHITE, WHITE),
    livery(NAVY, ORANGE, YELLOW),
    livery(rgb(15, 74, 42), WHITE, YELLOW),
    livery(WHITE, rgb(30, 80, 180), rgb(30, 80, 180)),
    livery(rgb(168, 173, 180), RED, BLACK),
    livery(RED, BLACK, YELLOW),
    livery(YELLOW, rgb(30, 80, 180), WHITE),
    livery(rgb(90, 95, 102), YELLOW, YELLOW),
    livery(ORANGE, BLACK, BLACK),
    livery(rgb(140, 90, 42), CREAM, WHITE),
    livery(BLACK, WHITE, RED),
    livery(rgb(60, 150, 200), YELLOW, NAVY),
];

impl Livery {
    /// Car `number`'s colours (0, no number: the first).
    pub fn of(number: u32) -> Self {
        PALETTE[(number.max(1) - 1) as usize % PALETTE.len()]
    }

    pub fn helmet_material(&self) -> Material {
        Material::paint(self.helmet, 0.3)
    }
}

/// The car's paint shaded with colour image `layer` (its livery) and the
/// shared orm and normal images: lacquered, every value from the images
/// (the factors glTF multiplies them by all 1).
pub fn paint_material(layer: u16) -> Material {
    let mut m = Material::paint([1.0; 3], 1.0);
    m.metallic = 1.0;
    m.textured(TextureLayers { color: Some(layer), orm: Some(0), normal: Some(0) })
}

/// The tires the same way: rubber, no lacquer.
pub fn tire_material(layer: u16) -> Material {
    Material::glossy([1.0; 3], 1.0).textured(TextureLayers { color: Some(layer), orm: Some(0), normal: Some(0) })
}

// ---------------------------------------------------------------- design

/// The stripe along the top of the nose and the engine cover: half its
/// width, round the surface [m].
const STRIPE_HALF: f64 = 0.055;
/// The paint's and the decals' roughness (all under one lacquer).
const PAINT_ROUGHNESS: f64 = 0.35;
const ROUNDEL_COLOR: [f32; 3] = [0.82, 0.82, 0.80];
const DIGIT_COLOR: [f32; 3] = [0.015, 0.015, 0.017];

/// The roundel's radius [m], its digits' height [m] and stroke (a share
/// of that height: the font's bold).
pub const ROUNDEL_RADIUS: f64 = 0.10;
const DIGIT_HEIGHT: f64 = 0.115;
const DIGIT_WEIGHT: f64 = font::BOLD as f64;
/// Two digits fit across the roundel inside this share of its diameter
/// (the height shrinks to fit).
const DIGITS_ACROSS: f64 = 0.80;

/// The panels' seams: where the nose cone comes off the tub, and the
/// engine cover's front edge [m along x]; half a seam's width [m] and its
/// depth [m].
const NOSE_SEAM_X: f64 = 1.32;
const ENGINE_COVER_SEAM_X: f64 = -0.62;
const SEAM_HALF: f64 = 0.0015;
const SEAM_DEPTH: f64 = 0.0008;
/// Quarter-turn fasteners along each seam, on the removable panel's side:
/// how far from the seam [m], how far apart round it [m], their radius
/// [m] and how proud their heads stand [m].
const FASTENER_OFFSET: f64 = 0.022;
const FASTENER_PITCH: f64 = 0.11;
const FASTENER_RADIUS: f64 = 0.0065;
const FASTENER_HEIGHT: f64 = 0.0006;
const FASTENER_ROUGHNESS: f64 = 0.4;

/// A name lettered on both sides of the car, read from that side: its
/// middle (x, z) [m], capital height [m], the panel it goes on and its
/// weight.
#[derive(Debug, Clone, Copy)]
struct SideDecal {
    centre: (f64, f64),
    height: f64,
    panel: Panel,
    weight: f32,
}

/// The main sponsor on the nose's sides, the second on the cockpit's
/// sides above the sidepods (the engine cover's sides are behind the rear
/// wheels), and the second again small behind each sidepod's number.
const SPONSOR_DECALS: [SideDecal; 3] = [
    SideDecal { centre: (1.56, 0.215), height: 0.055, panel: Panel::Nose, weight: font::BOLD },
    SideDecal { centre: (-0.20, 0.465), height: 0.04, panel: Panel::CockpitSide, weight: font::BOLD },
    SideDecal { centre: (-0.66, 0.195), height: 0.028, panel: Panel::Sidepod, weight: font::REGULAR },
];

/// Invented sponsors (no real company meant): a car's main one and its
/// second come from these by its number.
const MAIN_SPONSORS: [&str; 8] = ["NORVANE", "HALCYTE", "VESKOR", "DUVANT", "TREMLIN", "OKARRA", "BELLWICK", "ZANDRO"];
const SECOND_SPONSORS: [&str; 6] = ["MORLAX", "PELVORE", "SANDREY", "ULVENT", "CORBISH", "IVRALE"];

/// Car `number`'s sponsors: its main one and its second.
pub fn sponsors(number: u32) -> [&'static str; 2] {
    let n = number.max(1) as usize - 1;
    [MAIN_SPONSORS[n % MAIN_SPONSORS.len()], SECOND_SPONSORS[(n * 5 + 2) % SECOND_SPONSORS.len()]]
}

/// The tires' maker (invented), lettered twice round each sidewall, with
/// the size twice in between; capital heights [m].
const TIRE_MAKER: &str = "VELLAN";
const TIRE_MAKER_HEIGHT: f64 = 0.034;
const TIRE_SIZE_HEIGHT: f64 = 0.014;
const RUBBER_COLOR: [f32; 3] = [0.03, 0.03, 0.032];
/// The tread's scrubbed rubber, a little lighter than the sidewalls.
const TREAD_COLOR: [f32; 3] = [0.0405, 0.0405, 0.0422];
const LETTERING_COLOR: [f32; 3] = [0.55, 0.55, 0.53];
const RUBBER_ROUGHNESS: f64 = 0.75;
const LETTERING_ROUGHNESS: f64 = 0.6;
const LETTERING_HEIGHT: f64 = 0.0004;

/// A tire's size as moulded on it: section width / diameter - rim [in].
pub fn tire_size(t: &TireShape) -> String {
    let inch = |m: f64| m / 0.0254;
    format!("{:.2}/{:.1}-{:.0}", inch(t.width), inch(2.0 * t.outer_radius), inch(2.0 * t.rim_radius))
}

/// What the livery puts on one texel, the same for every car (the
/// livery's colours come in per car).
#[derive(Debug, Clone, Copy, Default)]
struct Texel {
    /// How much is stripe, and seam.
    stripe: f32,
    seam: f32,
    /// The surface's height off the panel [m] (seams in, fasteners and
    /// lettering out), for the normals.
    height: f32,
    roughness: f32,
    metal: f32,
    /// A colour of its own (the tires'), not the livery's.
    fixed: Option<[f32; 3]>,
}

/// Where a car's number and sponsors may go: texels within a roundel (how
/// much of the texel it covers, the roundel's coordinates there [m]), and
/// texels within a sponsor's decal (which decal, its coordinates [m]).
#[derive(Default)]
struct Spots {
    roundels: Vec<(usize, f32, [f32; 2])>,
    decals: Vec<(usize, usize, [f32; 2])>,
}

/// The car's texture images for numbers `numbers` (one colour layer each,
/// in that order) over atlas `layout` as `bake` shows it, `panels` naming
/// each of its regions and `tires` the front and rear tires.
pub fn car_textures(layout: &Layout, panels: &[Panel], bake: &Bake, tires: &[TireShape; 2], numbers: &[u32]) -> MeshTextures {
    let n = layout.size;
    let tires = &tires.map(|tire| TireLettering::new(&tire));
    // In as many bands of rows as there are threads.
    let threads = std::thread::available_parallelism().map_or(4, |t| t.get()).max(1);
    let band = n.div_ceil(threads) * n;
    let mut texels = vec![Texel::default(); n * n];
    let spots: Vec<Spots> = std::thread::scope(|s| {
        let jobs: Vec<_> = texels
            .chunks_mut(band)
            .enumerate()
            .map(|(b, chunk)| {
                s.spawn(move || {
                    let mut found = Spots::default();
                    for (i, t) in chunk.iter_mut().enumerate() {
                        *t = design(layout, panels, bake, tires, b * band + i, &mut found);
                    }
                    found
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("livery design panicked")).collect()
    });
    let roundels: Vec<_> = spots.iter().flat_map(|s| s.roundels.iter().copied()).collect();
    let decals: Vec<_> = spots.iter().flat_map(|s| s.decals.iter().copied()).collect();

    let orm = texels.iter().map(|t| [255, unorm(f64::from(t.roughness)), unorm(f64::from(t.metal)), 255]).collect();
    let normal = normals(bake, &texels);
    let color = std::thread::scope(|s| {
        let jobs: Vec<_> = numbers
            .iter()
            .map(|&number| {
                let (texels, roundels, decals) = (&texels, &roundels, &decals);
                s.spawn(move || colour_layer(number, texels, roundels, decals))
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("livery colouring panicked")).collect()
    });
    MeshTextures { size: n, color, orm: vec![orm], normal: vec![normal] }
}

fn unorm(v: f64) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// The livery's design at texel `k`, the same for every car; spots for the
/// car's number and sponsors go into `found`.
fn design(layout: &Layout, panels: &[Panel], bake: &Bake, tires: &[TireLettering; 2], k: usize, found: &mut Spots) -> Texel {
    let mut t = Texel { roughness: PAINT_ROUGHNESS as f32, ..Texel::default() };
    let part = bake.part[k];
    if part == EMPTY {
        return t;
    }
    let (n, region) = (layout.size, usize::from(part));
    let panel = panels[region];
    let p = bake.pos[k].map(f64::from);
    let nrm = bake.nrm[k].map(f64::from);
    // A texel's size on the car [m]: the edges' antialiasing.
    let aa = 1.0 / (layout.density * panel.texel_scale());
    if let Panel::Tire(axle) = panel {
        return tire_texel(&tires[axle], p, nrm, aa);
    }
    // Round the section from its top [m] (`mesh::loft`'s v, the seam
    // underneath).
    let [_, v] = layout.part_uv(region, k % n, k / n);
    if matches!(panel, Panel::Nose | Panel::EngineCover) {
        t.stripe = coverage(STRIPE_HALF - v.abs(), aa) as f32;
    }
    // Seams and their fasteners.
    let seam = match panel {
        Panel::Nose => Some((NOSE_SEAM_X, 1.0)),
        Panel::EngineCover => Some((ENGINE_COVER_SEAM_X, -1.0)),
        _ => None,
    };
    if let Some((x, ahead)) = seam {
        let d = (p[0] - x).abs();
        t.seam = coverage(SEAM_HALF - d, aa) as f32;
        t.height -= (SEAM_DEPTH * (1.0 - (d / (2.0 * SEAM_HALF)).powi(2)).max(0.0)) as f32;
        // Fasteners on the removable side, every pitch round the seam
        // from the top, none underneath.
        let fx = x + ahead * FASTENER_OFFSET;
        let fv = (v / FASTENER_PITCH).round() * FASTENER_PITCH;
        let r = (p[0] - fx).hypot(v - fv);
        if r < FASTENER_RADIUS + aa && nrm[2] > -0.3 {
            let cover = coverage(FASTENER_RADIUS - r, aa);
            // A domed head with a slot across it, along the seam.
            let dome = (1.0 - (r / FASTENER_RADIUS).powi(2)).max(0.0);
            let slot = coverage(0.0007 - (p[0] - fx).abs(), aa) * coverage(FASTENER_RADIUS * 0.7 - r, aa);
            t.height += (FASTENER_HEIGHT * (0.4 + 0.6 * dome) * cover * (1.0 - 0.7 * slot)) as f32;
            t.metal = cover as f32;
            t.roughness = (PAINT_ROUGHNESS + (FASTENER_ROUGHNESS - PAINT_ROUGHNESS) * cover) as f32;
        }
    }
    // The number's roundels.
    for number_panel in NumberPanel::ALL {
        if !number_panel.on(panel) {
            continue;
        }
        if let Some(q) = number_panel.project(p, nrm) {
            let r = q[0].hypot(q[1]);
            if r < ROUNDEL_RADIUS + aa {
                found.roundels.push((k, coverage(ROUNDEL_RADIUS - r, aa) as f32, [q[0] as f32, q[1] as f32]));
            }
        }
    }
    // The sponsors' names, read from each side: x runs to the reader's
    // right (-x on the left, +x on the right), z up.
    for (d, decal) in SPONSOR_DECALS.iter().enumerate() {
        // On the outside only (a cockpit side's inner face looks in).
        if decal.panel != panel || nrm[1].abs() < 0.5 || nrm[1] * p[1] <= 0.0 {
            continue;
        }
        let side = nrm[1].signum();
        let q = [-side * (p[0] - decal.centre.0), p[2] - decal.centre.1];
        if q[1].abs() < 0.7 * decal.height && q[0].abs() < 0.30 {
            found.decals.push((k, d, [q[0] as f32, q[1] as f32]));
        }
    }
    t
}

/// A tire and the strokes of its maker's name and its size.
struct TireLettering {
    tire: TireShape,
    maker: Strokes,
    size: Strokes,
}

impl TireLettering {
    fn new(tire: &TireShape) -> Self {
        Self {
            tire: *tire,
            maker: Strokes::text(TIRE_MAKER, TIRE_MAKER_HEIGHT, f64::from(font::BOLD)),
            size: Strokes::text(&tire_size(tire), TIRE_SIZE_HEIGHT, f64::from(font::REGULAR)),
        }
    }
}

/// A tire's texel: rubber (the tread scrubbed lighter), its maker's name
/// and size on the sidewalls. The tire's frame: the axle along y, the
/// rim's face to +y.
fn tire_texel(lettering: &TireLettering, p: [f64; 3], n: [f64; 3], aa: f64) -> Texel {
    let tire = &lettering.tire;
    let mut t = Texel { roughness: RUBBER_ROUGHNESS as f32, fixed: Some(TREAD_COLOR), ..Texel::default() };
    if n[1].abs() < 0.4 {
        return t;
    }
    t.fixed = Some(RUBBER_COLOR);
    // Seen from that side: x to the reader's right, z up; the lettering
    // runs clockwise round the middle of the sidewall, upright at the top.
    let s = n[1].signum();
    let (x, y) = (-s * p[0], p[2]);
    let r = x.hypot(y);
    let phi = x.atan2(y);
    let rt = tire.rim_radius + 0.55 * (tire.outer_radius - tire.rim_radius);
    let (maker, size) = (&lettering.maker, &lettering.size);
    let mut ink = 0.0f64;
    for (strokes, at) in [(maker, 0.0), (maker, PI), (size, FRAC_PI_2), (size, -FRAC_PI_2)] {
        let a = (phi - at + PI).rem_euclid(TAU) - PI;
        let q = [rt * a, r - rt];
        if q[0].abs() > strokes.width() || q[1].abs() > strokes.hi[1] + strokes.half + aa {
            continue;
        }
        ink = ink.max(coverage(strokes.inside(q), aa));
    }
    if ink > 0.0 {
        let k = ink as f32;
        t.fixed = Some(std::array::from_fn(|i| RUBBER_COLOR[i] + (LETTERING_COLOR[i] - RUBBER_COLOR[i]) * k));
        t.roughness = (RUBBER_ROUGHNESS + (LETTERING_ROUGHNESS - RUBBER_ROUGHNESS) * ink) as f32;
        t.height = (LETTERING_HEIGHT * ink) as f32;
    }
    t
}

/// The digits of `number`, sized to fit the roundel.
fn digit_strokes(number: u32) -> Strokes {
    let s = Strokes::text(&number.to_string(), DIGIT_HEIGHT, DIGIT_WEIGHT);
    let fit = DIGITS_ACROSS * 2.0 * ROUNDEL_RADIUS / (s.width() + 2.0 * s.half);
    if fit < 1.0 { Strokes::text(&number.to_string(), DIGIT_HEIGHT * fit, DIGIT_WEIGHT) } else { s }
}

/// Car `number`'s colour image: its livery over the shared design.
fn colour_layer(number: u32, texels: &[Texel], roundels: &[(usize, f32, [f32; 2])], decals: &[(usize, usize, [f32; 2])]) -> Vec<[u8; 4]> {
    let l = Livery::of(number);
    let mix = |a: [f32; 3], b: [f32; 3], t: f32| -> [f32; 3] { std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t) };
    let mut linear: Vec<[f32; 3]> = texels
        .iter()
        .map(|t| match t.fixed {
            Some(c) => c,
            // A seam is a dark hairline in the paint.
            None => mix(l.body, l.stripe, t.stripe).map(|v| v * (1.0 - 0.75 * t.seam)),
        })
        .collect();
    // The edges' antialiasing in the decals' own coordinates [m]: about a
    // texel.
    let aa = 0.002;
    // Roundels, then the digits on them.
    let digits = digit_strokes(number);
    for &(k, cover, q) in roundels {
        let ink = coverage(digits.inside([f64::from(q[0]), f64::from(q[1])]), aa) as f32;
        linear[k] = mix(mix(linear[k], ROUNDEL_COLOR, cover), DIGIT_COLOR, ink * cover);
    }
    // Sponsors, in the stripe's colour.
    let names = sponsors(number);
    let strokes: Vec<Strokes> = SPONSOR_DECALS.iter().enumerate().map(|(d, decal)| Strokes::text(names[usize::from(d > 0)], decal.height, f64::from(decal.weight))).collect();
    for &(k, d, q) in decals {
        let ink = coverage(strokes[d].inside([f64::from(q[0]), f64::from(q[1])]), aa) as f32;
        if ink > 0.0 {
            linear[k] = mix(linear[k], l.stripe, ink);
        }
    }
    linear.iter().map(|c| [srgb(c[0]), srgb(c[1]), srgb(c[2]), 255]).collect()
}

fn srgb(linear: f32) -> u8 {
    let c = linear.clamp(0.0, 1.0);
    let s = if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 };
    (s * 255.0).round() as u8
}

/// The relief's tangent-space normals (glTF's: x along u, y up the image),
/// from the texels' heights over the distances between the points they
/// show, so a part mapped at any scale gets its slopes right.
fn normals(bake: &Bake, texels: &[Texel]) -> Vec<[u8; 2]> {
    let n = bake.size;
    let dist = |a: usize, b: usize| {
        let (p, q) = (bake.pos[a], bake.pos[b]);
        f64::from(((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt())
    };
    (0..n * n)
        .map(|k| {
            let part = bake.part[k];
            if part == EMPTY {
                return MeshTextures::FLAT;
            }
            let (x, y) = (k % n, k / n);
            let same = |j: usize| bake.part[j] == part;
            let slope = |a: usize, b: usize| {
                let d = dist(a, b);
                if d > 1e-6 { f64::from(texels[b].height - texels[a].height) / d } else { 0.0 }
            };
            let (l, r) = (if x > 0 && same(k - 1) { k - 1 } else { k }, if x + 1 < n && same(k + 1) { k + 1 } else { k });
            let (u, d) = (if y > 0 && same(k - n) { k - n } else { k }, if y + 1 < n && same(k + n) { k + n } else { k });
            // Rising along u tilts the normal back along -u; rising down
            // the image (+v) tilts it up the image (+y).
            let (su, sv) = (slope(l, r), slope(u, d));
            encode_normal([-su as f32, sv as f32, 1.0])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every livery differs from the next and the one after in body
    /// colour, and each stripe and helmet stands out from its body.
    #[test]
    fn neighbouring_liveries_differ_and_their_parts_stand_out() {
        let dist = |a: [f32; 3], b: [f32; 3]| a.iter().zip(&b).map(|(x, y)| (x.max(1e-4).sqrt() - y.max(1e-4).sqrt()).powi(2)).sum::<f32>().sqrt();
        let n = PALETTE.len();
        for (i, l) in PALETTE.iter().enumerate() {
            for k in 1..=2 {
                let other = PALETTE[(i + k) % n];
                assert!(dist(l.body, other.body) > 0.15, "liveries {} and {} too alike", i + 1, (i + k) % n + 1);
            }
            assert!(dist(l.body, l.stripe) > 0.3, "livery {}: stripe on its body", i + 1);
        }
        assert_eq!(Livery::of(1), PALETTE[0]);
        assert_eq!(Livery::of(25), PALETTE[0]);
        assert_eq!(Livery::of(0), PALETTE[0]);
    }

    /// The digits fit inside the roundel for every number up to 99.
    #[test]
    fn numbers_fit_their_roundels() {
        for n in 1..=99 {
            let d = digit_strokes(n);
            let reach = d.segments.iter().flat_map(|&(a, b)| [a, b]).map(|p| p[0].hypot(p[1]) + d.half).fold(0.0, f64::max);
            assert!(reach < 0.97 * ROUNDEL_RADIUS, "#{n}: digits reach {reach:.3} m");
        }
    }

    #[test]
    fn sponsor_names_fit_their_panels_and_vary_by_car() {
        for number in 1..=24 {
            let names = sponsors(number);
            for (d, decal) in SPONSOR_DECALS.iter().enumerate() {
                let name = names[usize::from(d > 0)];
                let w = Strokes::text(name, decal.height, f64::from(decal.weight)).width();
                assert!(w < 0.58, "#{number}: {name} is {w:.2} m wide");
            }
        }
        assert_ne!(sponsors(1), sponsors(2));
        assert_eq!(tire_size(&TireShape { outer_radius: 0.2667, rim_radius: 0.1651, width: 0.1524 }), "6.00/21.0-13");
    }
}
