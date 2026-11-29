use apex_core::fmath::PortableMath;
use crate::car_model::{NumberPanel, Panel};
use crate::skin::{Bake, EMPTY, Layout, Strokes, coverage};
use apex_render::mesh::TireShape;
use apex_render::mesh_textures::encode_normal;
use apex_render::{Material, MeshTextures, TextureLayers, font};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Livery {
    pub body: [f32; 3],
    pub stripe: [f32; 3],
    pub helmet: [f32; 3],
}

const fn rgb(r: u8, g: u8, b: u8) -> [f32; 3] {
    [lin(r), lin(g), lin(b)]
}

const fn lin(c: u8) -> f32 {
    let x = c as f32 / 255.0;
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

pub const PALETTE: [Livery; 24] = [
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
    pub fn of(number: u32) -> Self {
        PALETTE[(number.max(1) - 1) as usize % PALETTE.len()]
    }

}

pub fn paint_material(layer: u16) -> Material {
    let mut m = Material::paint([1.0; 3], 1.0);
    m.metallic = 1.0;
    m.textured(TextureLayers { color: Some(layer), orm: Some(0), normal: Some(0), glow: None })
}

pub fn suit_material(layer: u16) -> Material {
    tire_material(layer)
}

pub fn tire_material(layer: u16) -> Material {
    Material::glossy([1.0; 3], 1.0).textured(TextureLayers { color: Some(layer), orm: Some(0), normal: Some(0), glow: None })
}

const STRIPE_HALF: f64 = 0.055;
const PAINT_ROUGHNESS: f64 = 0.35;
const ROUNDEL_COLOR: [f32; 3] = [0.82, 0.82, 0.80];
const DIGIT_COLOR: [f32; 3] = [0.015, 0.015, 0.017];

pub const ROUNDEL_RADIUS: f64 = 0.10;
const DIGIT_HEIGHT: f64 = 0.115;
const DIGIT_WEIGHT: f64 = font::BOLD as f64;
const DIGITS_ACROSS: f64 = 0.80;

const NOSE_SEAM_X: f64 = 1.32;
const ENGINE_COVER_SEAM_X: f64 = -0.62;
const SEAM_HALF: f64 = 0.0015;
const SEAM_DEPTH: f64 = 0.0008;
const FASTENER_OFFSET: f64 = 0.022;
const FASTENER_PITCH: f64 = 0.11;
const FASTENER_RADIUS: f64 = 0.0065;
const FASTENER_HEIGHT: f64 = 0.0006;
const FASTENER_ROUGHNESS: f64 = 0.4;

#[derive(Debug, Clone, Copy)]
struct SideDecal {
    centre: (f64, f64),
    height: f64,
    panel: Panel,
    weight: f32,
}

const SPONSOR_DECALS: [SideDecal; 3] = [
    SideDecal { centre: (1.56, 0.215), height: 0.055, panel: Panel::Nose, weight: font::BOLD },
    SideDecal { centre: (-0.20, 0.465), height: 0.04, panel: Panel::CockpitSide, weight: font::BOLD },
    SideDecal { centre: (-0.66, 0.195), height: 0.028, panel: Panel::Sidepod, weight: font::REGULAR },
];

const MAIN_SPONSORS: [&str; 8] = ["NORVANE", "HALCYTE", "VESKOR", "DUVANT", "TREMLIN", "OKARRA", "BELLWICK", "ZANDRO"];
const SECOND_SPONSORS: [&str; 6] = ["MORLAX", "PELVORE", "SANDREY", "ULVENT", "CORBISH", "IVRALE"];

pub fn sponsors(number: u32) -> [&'static str; 2] {
    let n = number.max(1) as usize - 1;
    [MAIN_SPONSORS[n % MAIN_SPONSORS.len()], SECOND_SPONSORS[(n * 5 + 2) % SECOND_SPONSORS.len()]]
}

const TIRE_MAKER: &str = "VELLAN";
const TIRE_MAKER_HEIGHT: f64 = 0.034;
const TIRE_SIZE_HEIGHT: f64 = 0.014;
const RUBBER_COLOR: [f32; 3] = [0.03, 0.03, 0.032];
const TREAD_COLOR: [f32; 3] = [0.0405, 0.0405, 0.0422];
const LETTERING_COLOR: [f32; 3] = [0.55, 0.55, 0.53];
const RUBBER_ROUGHNESS: f64 = 0.75;
const LETTERING_ROUGHNESS: f64 = 0.6;
const LETTERING_HEIGHT: f64 = 0.0004;

pub fn tire_size(t: &TireShape) -> String {
    let inch = |m: f64| m / 0.0254;
    format!("{:.2}/{:.1}-{:.0}", inch(t.width), inch(2.0 * t.outer_radius), inch(2.0 * t.rim_radius))
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
enum Role {
    #[default]
    Body,
    Helmet,
    Suit,
}

#[derive(Debug, Clone, Copy, Default)]
struct Texel {
    role: Role,
    accent: f32,
    trim: f32,
    badge: f32,
    lands: [f32; 4],
    stripe: f32,
    seam: f32,
    height: f32,
    roughness: f32,
    metal: f32,
    fixed: Option<[f32; 3]>,
}

#[derive(Default)]
struct Spots {
    roundels: Vec<(usize, f32, [f32; 2])>,
    decals: Vec<(usize, usize, [f32; 2])>,
    backs: Vec<(usize, [f32; 2])>,
}

pub fn car_textures(layout: &Layout, panels: &[Panel], bake: &Bake, tires: &[TireShape; 2], numbers: &[u32]) -> MeshTextures {
    let n = layout.size;
    let tires = &tires.map(|tire| TireLettering::new(&tire));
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
    let backs: Vec<_> = spots.iter().flat_map(|s| s.backs.iter().copied()).collect();

    let orm = texels.iter().map(|t| [255, unorm(f64::from(t.roughness)), unorm(f64::from(t.metal)), 255]).collect();
    let normal = normals(bake, &texels);
    let wear = texels.iter().map(|t| t.lands.map(|v| unorm(f64::from(v)))).collect();
    let color = std::thread::scope(|s| {
        let jobs: Vec<_> = numbers
            .iter()
            .map(|&number| {
                let prints = Prints { roundels: &roundels, decals: &decals, backs: &backs };
                let texels = &texels;
                s.spawn(move || colour_layer(number, texels, prints))
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("livery colouring panicked")).collect()
    });
    MeshTextures { size: n, color, orm: vec![orm, wear], normal: vec![normal] }
}

fn unorm(v: f64) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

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
    let aa = 1.0 / (layout.density * panel.texel_scale());
    match panel {
        Panel::Tire(axle) => return tire_texel(&tires[axle], p, nrm, aa),
        Panel::Helmet => return helmet_texel(p, nrm, aa),
        Panel::Suit => return suit_texel(p, nrm, aa, k, found),
        _ => {}
    }
    let [_, v] = layout.part_uv(region, k % n, k / n);
    t.lands = wear_lands(panel, p, nrm);
    if matches!(panel, Panel::Nose | Panel::EngineCover) {
        t.stripe = coverage(STRIPE_HALF - v.abs(), aa) as f32;
    }
    let seam = match panel {
        Panel::Nose => Some((NOSE_SEAM_X, 1.0)),
        Panel::EngineCover => Some((ENGINE_COVER_SEAM_X, -1.0)),
        _ => None,
    };
    if let Some((x, ahead)) = seam {
        let d = (p[0] - x).abs();
        t.seam = coverage(SEAM_HALF - d, aa) as f32;
        t.height -= (SEAM_DEPTH * (1.0 - (d / (2.0 * SEAM_HALF)).powi(2)).max(0.0)) as f32;
        let fx = x + ahead * FASTENER_OFFSET;
        let fv = (v / FASTENER_PITCH).round() * FASTENER_PITCH;
        let r = (p[0] - fx).phypot(v - fv);
        if r < FASTENER_RADIUS + aa && nrm[2] > -0.3 {
            let cover = coverage(FASTENER_RADIUS - r, aa);
            let dome = (1.0 - (r / FASTENER_RADIUS).powi(2)).max(0.0);
            let slot = coverage(0.0007 - (p[0] - fx).abs(), aa) * coverage(FASTENER_RADIUS * 0.7 - r, aa);
            t.height += (FASTENER_HEIGHT * (0.4 + 0.6 * dome) * cover * (1.0 - 0.7 * slot)) as f32;
            t.metal = cover as f32;
            t.roughness = (PAINT_ROUGHNESS + (FASTENER_ROUGHNESS - PAINT_ROUGHNESS) * cover) as f32;
        }
    }
    for number_panel in NumberPanel::ALL {
        if !number_panel.on(panel) {
            continue;
        }
        if let Some(q) = number_panel.project(p, nrm) {
            let r = q[0].phypot(q[1]);
            if r < ROUNDEL_RADIUS + aa {
                found.roundels.push((k, coverage(ROUNDEL_RADIUS - r, aa) as f32, [q[0] as f32, q[1] as f32]));
            }
        }
    }
    for (d, decal) in SPONSOR_DECALS.iter().enumerate() {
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

pub const WEAR_LAYER: u16 = 1;
const MARBLE_SIZE: f64 = 0.005;
const CHIP_CELL: f64 = 0.016;
const CHIP_RADIUS: (f64, f64) = (0.0015, 0.004);

fn smooth(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn wear_lands(panel: Panel, p: [f64; 3], nrm: [f64; 3]) -> [f32; 4] {
    let [x, y, z] = p;
    let low = 1.0 - smooth(0.08, 0.45, z);
    let ahead = smooth(0.2, 0.9, nrm[0]);
    let behind = smooth(0.2, 0.9, -nrm[0]);
    let side = smooth(0.3, 0.8, nrm[1].abs());
    let flat = [x + 0.37 * y, z + 0.61 * y];
    let catches_marbles = match panel {
        Panel::Sidepod => 0.45 + 0.5 * ahead,
        Panel::EngineCover => 0.15 + 0.35 * smooth(-0.85, -1.15, x),
        Panel::CockpitSide | Panel::Tub => 0.25 * low,
        Panel::Nose => 0.15 * ahead,
        _ => 0.0,
    };
    let marble = crate::skin::noise([flat[0] / MARBLE_SIZE, flat[1] / MARBLE_SIZE], 11);
    let rubber = catches_marbles * smooth(0.62, 0.9, marble);
    let streak = crate::skin::noise([flat[0] * 2.5, flat[1] * 45.0], 23);
    let grime = (0.25 + 0.6 * low + 0.15 * behind) * (0.7 + 0.3 * streak);
    let leading = ahead * match panel {
        Panel::Nose | Panel::Sidepod => 1.0,
        Panel::Plain => 0.0,
        _ => 0.4,
    };
    let chips = leading * chip(flat);
    let spray = (side * low + 0.6 * behind) * smooth(0.35, 0.75, streak);
    [rubber, grime.clamp(0.0, 1.0), chips, spray.clamp(0.0, 1.0)].map(|v| v as f32)
}

fn chip(q: [f64; 2]) -> f64 {
    let (cx, cy) = ((q[0] / CHIP_CELL).floor(), (q[1] / CHIP_CELL).floor());
    let (ix, iy) = (cx as i64, cy as i64);
    let centre = [(cx + 0.2 + 0.6 * crate::skin::hash(ix, iy, 31)) * CHIP_CELL, (cy + 0.2 + 0.6 * crate::skin::hash(ix, iy, 37)) * CHIP_CELL];
    let r = CHIP_RADIUS.0 + (CHIP_RADIUS.1 - CHIP_RADIUS.0) * crate::skin::hash(ix, iy, 41);
    let d = (q[0] - centre[0]).phypot(q[1] - centre[1]);
    if d < r { crate::skin::hash(ix, iy, 43) } else { 0.0 }
}

const HELMET_ROUGHNESS: f32 = 0.3;
const VISOR_OPENING_COLOR: [f32; 3] = [0.012, 0.012, 0.014];
const HELMET_BAND: (f64, f64) = (0.026, 0.05);
const HELMET_PIN: (f64, f64) = (0.058, 0.0025);

fn helmet_texel(p: [f64; 3], nrm: [f64; 3], aa: f64) -> Texel {
    let (hc, _) = crate::car_model::HELMET;
    if crate::car_model::in_visor_opening(nrm) {
        return Texel { role: Role::Helmet, roughness: HELMET_ROUGHNESS, fixed: Some(VISOR_OPENING_COLOR), ..Texel::default() };
    }
    let face = coverage(nrm[0] - 0.3, 0.05) * coverage(0.45 - nrm[2], 0.05);
    let above_chin = coverage(nrm[2] + 0.3, 0.05) * (1.0 - face);
    let y = (p[1] - hc.y).abs();
    let band = coverage(HELMET_BAND.1 - y, aa) * coverage(y - HELMET_BAND.0, aa);
    let pin = coverage(HELMET_PIN.1 - (y - HELMET_PIN.0).abs(), aa);
    Texel { role: Role::Helmet, accent: (band * above_chin) as f32, trim: (pin * above_chin) as f32, roughness: HELMET_ROUGHNESS, ..Texel::default() }
}

pub const SUIT_COLOR: [f32; 3] = [0.10, 0.10, 0.12];
const SUIT_ROUGHNESS: f32 = 0.85;
const BADGE_COLOR: [f32; 3] = [0.78, 0.78, 0.76];
const BADGE_HEIGHT: f64 = 0.0004;
const SHOULDER_LINE: f64 = 0.665;
const PIPING_HALF: f64 = 0.003;
const WAIST_SEAM: f64 = 0.47;
const SIDE_STRIPE: (f64, f64) = (-0.42, 0.018);
const CHEST_BADGE: ([f64; 2], [f64; 2]) = ([0.075, 0.62], [0.032, 0.018]);
const CHEST_ROUNDEL: ([f64; 2], f64) = ([-0.075, 0.62], 0.021);
const BACK_NAME: ([f64; 2], f64) = ([0.0, 0.60], 0.026);

fn suit_texel(p: [f64; 3], nrm: [f64; 3], aa: f64, k: usize, found: &mut Spots) -> Texel {
    let mut t = Texel { role: Role::Suit, roughness: SUIT_ROUGHNESS, ..Texel::default() };
    let shoulder = coverage(p[2] - SHOULDER_LINE, aa);
    let side = coverage(SIDE_STRIPE.1 - (p[0] - SIDE_STRIPE.0).abs(), aa) * coverage(nrm[1].abs() - 0.5, 0.05);
    t.accent = shoulder.max(side) as f32;
    t.trim = coverage(PIPING_HALF - (p[2] - SHOULDER_LINE).abs(), aa) as f32;
    let centre = if nrm[0].abs() > 0.3 { SEAM_HALF - p[1].abs() } else { -1.0 };
    let seam = coverage(centre, aa).max(coverage(SEAM_HALF - (p[2] - WAIST_SEAM).abs(), aa));
    t.seam = seam as f32;
    t.height = -(SEAM_DEPTH * seam) as f32;
    if nrm[0] > 0.5 {
        let ([y, z], [hy, hz]) = CHEST_BADGE;
        let patch = coverage(hy - (p[1] - y).abs(), aa) * coverage(hz - (p[2] - z).abs(), aa);
        let ([ry, rz], r) = CHEST_ROUNDEL;
        let roundel = coverage(r - (p[1] - ry).phypot(p[2] - rz), aa);
        let badge = patch.max(roundel);
        t.badge = badge as f32;
        t.height += (BADGE_HEIGHT * badge) as f32;
    }
    if nrm[0] < -0.5 {
        let ([y, z], h) = BACK_NAME;
        let q = [-(p[1] - y), p[2] - z];
        if q[1].abs() < h && q[0].abs() < 0.14 {
            found.backs.push((k, [q[0] as f32, q[1] as f32]));
        }
    }
    t
}

struct Prints<'a> {
    roundels: &'a [(usize, f32, [f32; 2])],
    decals: &'a [(usize, usize, [f32; 2])],
    backs: &'a [(usize, [f32; 2])],
}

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

fn tire_texel(lettering: &TireLettering, p: [f64; 3], n: [f64; 3], aa: f64) -> Texel {
    let tire = &lettering.tire;
    let mut t = Texel { roughness: RUBBER_ROUGHNESS as f32, fixed: Some(TREAD_COLOR), ..Texel::default() };
    if n[1].abs() < 0.4 {
        return t;
    }
    t.fixed = Some(RUBBER_COLOR);
    let s = n[1].signum();
    let (x, y) = (-s * p[0], p[2]);
    let r = x.phypot(y);
    let phi = x.patan2(y);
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

fn digit_strokes(number: u32) -> Strokes {
    let s = Strokes::text(&number.to_string(), DIGIT_HEIGHT, DIGIT_WEIGHT);
    let fit = DIGITS_ACROSS * 2.0 * ROUNDEL_RADIUS / (s.width() + 2.0 * s.half);
    if fit < 1.0 { Strokes::text(&number.to_string(), DIGIT_HEIGHT * fit, DIGIT_WEIGHT) } else { s }
}

fn colour_layer(number: u32, texels: &[Texel], prints: Prints<'_>) -> Vec<[u8; 4]> {
    let Prints { roundels, decals, backs } = prints;
    let l = Livery::of(number);
    let mix = |a: [f32; 3], b: [f32; 3], t: f32| -> [f32; 3] { std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t) };
    let mut linear: Vec<[f32; 3]> = texels
        .iter()
        .map(|t| match (t.fixed, t.role) {
            (Some(c), _) => c,
            (None, Role::Body) => mix(l.body, l.stripe, t.stripe).map(|v| v * (1.0 - 0.75 * t.seam)),
            (None, Role::Helmet) => mix(mix(l.helmet, l.body, t.accent), l.stripe, t.trim),
            (None, Role::Suit) => mix(mix(mix(SUIT_COLOR, l.body, t.accent), l.stripe, t.trim), BADGE_COLOR, t.badge).map(|v| v * (1.0 - 0.6 * t.seam)),
        })
        .collect();
    let aa = 0.002;
    let digits = digit_strokes(number);
    for &(k, cover, q) in roundels {
        let ink = coverage(digits.inside([f64::from(q[0]), f64::from(q[1])]), aa) as f32;
        linear[k] = mix(mix(linear[k], ROUNDEL_COLOR, cover), DIGIT_COLOR, ink * cover);
    }
    let names = sponsors(number);
    let strokes: Vec<Strokes> = SPONSOR_DECALS.iter().enumerate().map(|(d, decal)| Strokes::text(names[usize::from(d > 0)], decal.height, f64::from(decal.weight))).collect();
    for &(k, d, q) in decals {
        let ink = coverage(strokes[d].inside([f64::from(q[0]), f64::from(q[1])]), aa) as f32;
        if ink > 0.0 {
            linear[k] = mix(linear[k], l.stripe, ink);
        }
    }
    let back = Strokes::text(names[0], BACK_NAME.1, f64::from(font::BOLD));
    for &(k, q) in backs {
        let ink = coverage(back.inside([f64::from(q[0]), f64::from(q[1])]), aa) as f32;
        if ink > 0.0 {
            linear[k] = mix(linear[k], BADGE_COLOR, ink);
        }
    }
    linear.iter().map(|c| [srgb(c[0]), srgb(c[1]), srgb(c[2]), 255]).collect()
}

fn srgb(linear: f32) -> u8 {
    let c = linear.clamp(0.0, 1.0);
    let s = if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.ppowf(1.0 / 2.4) - 0.055 };
    (s * 255.0).round() as u8
}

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
            let (su, sv) = (slope(l, r), slope(u, d));
            encode_normal([-su as f32, sv as f32, 1.0])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn the_helmet_and_suit_carry_their_design() {
        let (hc, hr) = crate::car_model::HELMET;
        let on_helmet = |n: [f64; 3]| helmet_texel([hc.x + hr * n[0], hc.y + hr * n[1], hc.z + hr * n[2]], n, 1e-4);
        assert_eq!(on_helmet([1.0, 0.0, 0.1]).fixed, Some(VISOR_OPENING_COLOR), "the visor opening is black");
        let band_y = 0.5 * (HELMET_BAND.0 + HELMET_BAND.1) / hr;
        let crown = |y: f64| on_helmet([-0.3, y, (1.0 - 0.09 - y * y).sqrt()]);
        assert!(crown(0.0).accent == 0.0 && crown(band_y).accent > 0.99 && crown(-band_y).accent > 0.99, "two bands either side of the crown");
        assert!(crown(HELMET_PIN.0 / hr).trim > 0.99, "pinstripes beside them");

        let mut found = Spots::default();
        let ([y, z], _) = CHEST_BADGE;
        assert!(suit_texel([-0.30, y, z], [1.0, 0.0, 0.0], 1e-4, 0, &mut found).badge > 0.99, "a badge on the chest");
        assert!(suit_texel([-0.45, 0.1, 0.70], [0.0, 0.0, 1.0], 1e-4, 0, &mut found).accent > 0.99, "livery shoulders");
        assert!(suit_texel([-0.30, 0.0, 0.55], [1.0, 0.0, 0.0], 1e-4, 0, &mut found).seam > 0.99, "the zip down the front");
        let plain = suit_texel([-0.30, -0.12, 0.52], [1.0, 0.0, 0.0], 1e-4, 0, &mut found);
        assert!(plain.accent == 0.0 && plain.badge == 0.0 && plain.seam == 0.0);
        suit_texel([-0.56, 0.0, BACK_NAME.0[1]], [-1.0, 0.0, 0.0], 1e-4, 7, &mut found);
        assert_eq!(found.backs.len(), 1, "the sponsor across the back");
    }

    #[test]
    fn numbers_fit_their_roundels() {
        for n in 1..=99 {
            let d = digit_strokes(n);
            let reach = d.segments.iter().flat_map(|&(a, b)| [a, b]).map(|p| p[0].phypot(p[1]) + d.half).fold(0.0, f64::max);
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
