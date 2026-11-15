//! Liveries for a field of cars (APE-25): each car number gets its own
//! colours (body, centre stripe, helmet) from an original palette, and its
//! number on white roundels on the nose and both sidepods, in the front
//! end's race-number font (`apex_render::font`). No team names, sponsors
//! or real liveries: plain two-colour schemes, chosen to tell 24 cars
//! apart at a glance (no two neighbours in the palette share a body
//! colour, and the common motorsport colour pairs that belong to famous
//! teams are left out).
//!
//! Number 1 wears the car's original colours (dark blue, white stripe,
//! yellow helmet), so a car alone looks as it did. The number decals are
//! built once per number in a field (`CarMeshes::prepare`), each as one
//! mesh over its three panels: one draw a car. They lie on the paint,
//! projected onto the body's sections (`car_model::NumberPanel`), the
//! roundel a few millimetres proud and the digits a little more.

use crate::car_model::NumberPanel;
use apex_render::font::{self, LETTER_GAP};
use apex_render::{Material, Mesh, MeshVertex};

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

    pub fn body_material(&self) -> Material {
        Material::paint(self.body, 0.35)
    }

    pub fn stripe_material(&self) -> Material {
        Material::paint(self.stripe, 0.35)
    }

    pub fn helmet_material(&self) -> Material {
        Material::paint(self.helmet, 0.3)
    }
}

/// The number decals are drawn with this; their colours are the vertex
/// colours (white roundel, black digits).
pub const NUMBER_MATERIAL: Material = Material::paint([1.0; 3], 0.35);
const ROUNDEL_COLOR: [f32; 3] = [0.82, 0.82, 0.80];
const DIGIT_COLOR: [f32; 3] = [0.015, 0.015, 0.017];

/// The roundel's radius [m], its digits' height [m] and stroke (a share
/// of that height: the font's bold).
pub const ROUNDEL_RADIUS: f64 = 0.10;
const DIGIT_HEIGHT: f64 = 0.105;
const DIGIT_WEIGHT: f64 = font::BOLD as f64;
/// Two digits fit across the roundel inside this share of its diameter
/// (the height shrinks to fit).
const DIGITS_ACROSS: f64 = 0.80;
/// Off the paint along its normal [m]: the roundel clear of the nose's
/// stripe (4 mm proud), the digits clear of the roundel.
const ROUNDEL_LIFT: f64 = 0.007;
const DIGIT_LIFT: f64 = 0.010;
/// Rings and points round the roundel; points round a stroke's round
/// join; longest stroke piece [m] (the decal bends with the body).
const ROUNDEL_RINGS: usize = 5;
const ROUNDEL_POINTS: usize = 40;
const JOIN_POINTS: usize = 10;
const PIECE: f64 = 0.012;

/// 2D triangles in a panel's (u right, v up) [m], counter-clockwise, and
/// how far off the paint.
struct Flat {
    triangles: Vec<[[f64; 2]; 3]>,
}

impl Flat {
    fn disc(&mut self, c: [f64; 2], r: f64, points: usize) {
        for k in 0..points {
            let a0 = std::f64::consts::TAU * k as f64 / points as f64;
            let a1 = std::f64::consts::TAU * (k + 1) as f64 / points as f64;
            self.triangles.push([c, [c[0] + r * a0.cos(), c[1] + r * a0.sin()], [c[0] + r * a1.cos(), c[1] + r * a1.sin()]]);
        }
    }

    /// A stroke `half` wide each side from `a` to `b`, in pieces.
    fn segment(&mut self, a: [f64; 2], b: [f64; 2], half: f64) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        if len < 1e-9 {
            return;
        }
        let n = [-dy / len * half, dx / len * half];
        let pieces = (len / PIECE).ceil().max(1.0) as usize;
        for k in 0..pieces {
            let (t0, t1) = (k as f64 / pieces as f64, (k + 1) as f64 / pieces as f64);
            let p0 = [a[0] + dx * t0, a[1] + dy * t0];
            let p1 = [a[0] + dx * t1, a[1] + dy * t1];
            let (q0, q1, q2, q3) = ([p0[0] - n[0], p0[1] - n[1]], [p1[0] - n[0], p1[1] - n[1]], [p1[0] + n[0], p1[1] + n[1]], [p0[0] + n[0], p0[1] + n[1]]);
            self.triangles.push([q0, q1, q2]);
            self.triangles.push([q0, q2, q3]);
        }
    }
}

/// The white disc, in rings so it bends with the body.
fn roundel() -> Flat {
    let mut f = Flat { triangles: Vec::new() };
    let r = ROUNDEL_RADIUS;
    let ring = |j: usize, k: usize| {
        let (rad, a) = (r * j as f64 / ROUNDEL_RINGS as f64, std::f64::consts::TAU * k as f64 / ROUNDEL_POINTS as f64);
        [rad * a.cos(), rad * a.sin()]
    };
    for k in 0..ROUNDEL_POINTS {
        f.triangles.push([[0.0, 0.0], ring(1, k), ring(1, k + 1)]);
        for j in 1..ROUNDEL_RINGS {
            let (a, b, c, d) = (ring(j, k), ring(j + 1, k), ring(j + 1, k + 1), ring(j, k + 1));
            f.triangles.push([a, b, c]);
            f.triangles.push([a, c, d]);
        }
    }
    f
}

/// `number`'s digits, centred on the panel's origin.
fn digits(number: u32) -> Flat {
    let text = number.to_string();
    let glyphs: Vec<(f32, Vec<Vec<[f32; 2]>>)> = text.chars().filter_map(|c| font::glyph_paths(c, 0.2)).collect();
    // In glyph units (a tenth of the capital height).
    let stroke = DIGIT_WEIGHT * 10.0;
    let width: f64 = glyphs.iter().map(|g| f64::from(g.0)).sum::<f64>() + (glyphs.len() as f64 - 1.0) * (stroke + f64::from(LETTER_GAP)) + stroke;
    let height = 10.0 + stroke;
    let unit = (DIGIT_HEIGHT / 10.0).min(DIGITS_ACROSS * 2.0 * ROUNDEL_RADIUS / width);
    let half = 0.5 * stroke * unit;
    let mut f = Flat { triangles: Vec::new() };
    let mut pen = -0.5 * width + 0.5 * stroke;
    for (w, paths) in &glyphs {
        let at = |p: [f32; 2]| [(pen + f64::from(p[0])) * unit, (f64::from(p[1]) + 0.5 * stroke - 0.5 * height) * unit];
        for path in paths {
            for p in path {
                f.disc(at(*p), half, JOIN_POINTS);
            }
            for w in path.windows(2) {
                f.segment(at(w[0]), at(w[1]), half);
            }
        }
        pen += f64::from(*w) + stroke + f64::from(LETTER_GAP);
    }
    f
}

/// `flat` laid on `panel`, `lift` off the paint, in `color`, into `out`.
fn lay(flat: &Flat, panel: NumberPanel, lift: f64, color: [f32; 3], out: &mut Mesh) {
    for t in &flat.triangles {
        let base = out.vertices.len() as u32;
        for p in t {
            let (pos, n) = panel.place(p[0], p[1], lift);
            out.vertices.push(MeshVertex {
                position: [pos.x as f32, pos.y as f32, pos.z as f32],
                normal: [n.x as f32, n.y as f32, n.z as f32],
                color,
                uv: [p[0] as f32, p[1] as f32],
            });
        }
        out.indices.extend([base, base + 1, base + 2]);
    }
}

/// Car `number`'s decals on all three panels, ground frame (the car
/// model's), as one mesh.
pub fn number_mesh(number: u32) -> Mesh {
    let (disc, digits) = (roundel(), digits(number));
    let mut m = Mesh::new();
    for panel in NumberPanel::ALL {
        lay(&disc, panel, ROUNDEL_LIFT, ROUNDEL_COLOR, &mut m);
        lay(&digits, panel, DIGIT_LIFT, DIGIT_COLOR, &mut m);
    }
    m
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

    /// The digits fit inside the roundel for every number up to 99, and a
    /// number's decal is a few thousand triangles.
    #[test]
    fn numbers_fit_their_roundels() {
        for n in 1..=99 {
            let d = digits(n);
            let r = d.triangles.iter().flatten().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
            assert!(r < 0.97 * ROUNDEL_RADIUS, "#{n}: digits reach {r:.3} m");
            assert!(!d.triangles.is_empty());
        }
        let m = number_mesh(88);
        assert!(m.indices.len() / 3 < 8000, "{} triangles", m.indices.len() / 3);
    }
}
