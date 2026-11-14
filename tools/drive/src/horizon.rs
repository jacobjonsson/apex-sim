//! The far land's meshes (APE-101): the fields, hedgerows and woods
//! `apex_track::horizon` places beyond the track's own ground, as low
//! meshes on its made-up hills that the aerial perspective fades into the
//! haze.
//!
//! - The ground: each field a 4 x 4 grid on the hills (shared edges are
//!   split alike, so neighbours meet without cracks), grass or crop by the
//!   season; a strip over the heightmap's faded rim, a little under the
//!   fields where they overlap it.
//! - Hedgerows: a rounded bank of leaves along the field edge, swelling
//!   into a crown where a tree stands in it; finely shaped up to
//!   [`LAND_NEAR`] from their patch, coarse beyond.
//! - Woods: a canopy over the whole field, its edge dropping to the
//!   ground.
//!
//! Batched by look in [`LAND_PATCH`] squares; none of it casts shadows:
//! the ground's coarse caster ([`ground_caster`]) stands in for its hills.

use crate::scenery::{Batches, Look, Range, Season, Species, foliage_tone, push, rand};
use apex_core::math::Vec3;
use apex_render::mesh::Mesh;
use apex_render::StaticMesh;
use apex_track::horizon::{Field, Hedgerow, Horizon, Land};
use apex_track::scenery::Tree;

/// The far land is batched in squares this wide [m].
const LAND_PATCH: f64 = 1000.0;
/// Hedgerows keep their shape up to this far from their patch's centre [m].
pub const LAND_NEAR: f64 = 2500.0;
/// Each field's ground is split this many times each way.
const FIELD_SPLIT: usize = 4;
/// The rim's strip: about this fine [m], this far under the fields [m],
/// reaching this far past the core's edge under them [m].
const RIM_STEP: f64 = 25.0;
const RIM_DROP: f64 = 0.15;
const RIM_OVERLAP: f64 = 15.0;

/// The far land's meshes for `horizon`, as they look in `season`.
pub fn far_land(horizon: &Horizon, season: Season) -> Vec<StaticMesh> {
    let mut b = Batches::new(LAND_PATCH, season);
    rim(&mut b, horizon, season);
    for f in &horizon.fields {
        field(&mut b, horizon, f, season);
    }
    for g in &horizon.hedgerows {
        hedgerow(&mut b, horizon, g, season, true);
        hedgerow(&mut b, horizon, g, season, false);
    }
    b.into_static()
}

/// The ground's shadow caster (`apex_track::caster`, APE-144): the
/// track's terrain and the far land round it, a little under them, drawn
/// only into the sun's outer cascades.
pub fn ground_caster(track: &apex_track::Track, horizon: &Horizon) -> Vec<StaticMesh> {
    use apex_render::MeshVertex;
    apex_track::caster::ground_caster(track, horizon)
        .into_iter()
        .map(|t| StaticMesh {
            origin: t.origin,
            vertices: t.positions.iter().map(|&position| MeshVertex { position, normal: [0.0, 0.0, 1.0], color: [0.0; 3], uv: [0.0; 2] }).collect(),
            indices: t.indices,
            shadow_only: true,
            ..StaticMesh::default()
        })
        .collect()
}

/// The far land's ground and its unit normal at (x, y).
fn ground(h: &Horizon, x: f64, y: f64) -> (f64, Vec3) {
    let e = 4.0;
    let gx = (h.height(x + e, y) - h.height(x - e, y)) / (2.0 * e);
    let gy = (h.height(x, y + e) - h.height(x, y - e)) / (2.0 * e);
    (h.height(x, y), Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z))
}

/// Grass in `season`, a little different per `seed`.
fn pasture(seed: u32, season: Season) -> [f64; 3] {
    let v = 0.85 + 0.3 * rand(seed, 1);
    let winter = 0.6 * (1.0 - season.leaf());
    let g = [0.04 + 0.01 * winter, 0.1 - 0.015 * winter, 0.024 + 0.006 * winter];
    g.map(|c| c * v)
}

/// The ground's colour in a field.
fn field_color(f: &Field, season: Season) -> [f32; 3] {
    let c = match f.land {
        Land::Pasture => pasture(f.seed, season),
        Land::Wood => [0.03, 0.045, 0.02],
        Land::Arable => {
            // Each field a little ahead of or behind the next.
            let own = Season { day: (season.day + 30.0 * (rand(f.seed, 2) - 0.5)).rem_euclid(365.0) };
            let (green, ripe) = own.crop();
            let soil = [0.052, 0.047, 0.04];
            let crop = [0.045, 0.11, 0.022];
            let gold = [0.17, 0.14, 0.065];
            let v = 0.85 + 0.3 * rand(f.seed, 3);
            std::array::from_fn(|k| {
                let c = soil[k] + (crop[k] - soil[k]) * green;
                (c + (gold[k] - c) * ripe) * v
            })
        }
    };
    c.map(|x| x as f32)
}

/// A grid over a quadrilateral (corners counter-clockwise from above) at
/// parameters `us` x `us`, lying on the far land `lift(u, v, ground)` above
/// it. Counter-clockwise from above.
fn quad_grid(h: &Horizon, corners: &[[f64; 2]; 4], us: &[f64], color: [f32; 3], lift: &dyn Fn(f64, f64) -> f64) -> Mesh {
    let mut m = Mesh::new();
    let at = |u: f64, v: f64| -> [f64; 2] {
        let lerp = |a: [f64; 2], b: [f64; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        lerp(lerp(corners[0], corners[1], u), lerp(corners[3], corners[2], u), v)
    };
    let n = us.len();
    let mut points = Vec::with_capacity(n * n);
    for &v in us {
        for &u in us {
            let [x, y] = at(u, v);
            points.push(Vec3::new(x, y, h.height(x, y) + lift(u, v)));
        }
    }
    let p = |i: usize, j: usize| points[j.min(n - 1) * n + i.min(n - 1)];
    for j in 0..n {
        for i in 0..n {
            // The normal from the neighbours (one-sided at the edges).
            let du = p(i + 1, j) - p(i.saturating_sub(1), j);
            let dv = p(i, j + 1) - p(i, j.saturating_sub(1));
            let normal = du.cross(dv).try_normalize().unwrap_or(Vec3::Z);
            push(&mut m, p(i, j), normal, color);
        }
    }
    for j in 0..n as u32 - 1 {
        for i in 0..n as u32 - 1 {
            let n = n as u32;
            let (a, b, c, d) = (j * n + i, j * n + i + 1, (j + 1) * n + i + 1, (j + 1) * n + i);
            m.indices.extend([a, b, c, a, c, d]);
        }
    }
    m
}

fn centre_of(c: &[[f64; 2]; 4]) -> Vec3 {
    Vec3::new(c.iter().map(|p| p[0]).sum::<f64>() / 4.0, c.iter().map(|p| p[1]).sum::<f64>() / 4.0, 0.0)
}

fn field(b: &mut Batches, h: &Horizon, f: &Field, season: Season) {
    let us: Vec<f64> = (0..=FIELD_SPLIT).map(|k| k as f64 / FIELD_SPLIT as f64).collect();
    let at = centre_of(&f.corners);
    b.add(Look::Land, Range::All, at, &quad_grid(h, &f.corners, &us, field_color(f, season), &|_, _| 0.0));
    if f.land == Land::Wood {
        // The canopy: its edge on the ground, a few metres in at full
        // height, which varies tree by tree.
        let us = [0.0, 0.035, 0.2, 0.4, 0.6, 0.8, 0.965, 1.0];
        let top = 13.0 + 8.0 * rand(f.seed, 7);
        let lift = |u: f64, v: f64| {
            if u <= 0.0 || u >= 1.0 || v <= 0.0 || v >= 1.0 {
                return -0.5;
            }
            let k = ((u * 97.0) as u32) ^ ((v * 89.0) as u32).wrapping_mul(131);
            top * (0.82 + 0.3 * rand(f.seed ^ k, 8))
        };
        let tree = Tree { base: Vec3::ZERO, height: top, crown: 5.0, conifer: false, seed: f.seed };
        let (tone, _) = foliage_tone(&tree, if rand(f.seed, 9) < 0.5 { Species::Oak } else { Species::Beech }, season);
        b.add(Look::Canopy, Range::All, at, &quad_grid(h, &f.corners, &us, tone, &lift));
    }
}

/// The strip over the heightmap's faded rim: four rectangles round
/// `inner`, reaching a little past `core` (under the fields).
fn rim(b: &mut Batches, h: &Horizon, season: Season) {
    let (i, c) = (h.inner, h.core);
    if i == c {
        return;
    }
    let o = RIM_OVERLAP;
    let rects = [
        [c[0] - o, c[1] - o, c[2] + o, i[1]],
        [c[0] - o, i[3], c[2] + o, c[3] + o],
        [c[0] - o, i[1], i[0], i[3]],
        [i[2], i[1], c[2] + o, i[3]],
    ];
    let color = pasture(7, season).map(|x| x as f32);
    for r in rects {
        // In pieces of about LAND_PATCH / 4, each into its own patch.
        let pieces = |lo: f64, hi: f64| ((hi - lo) / (0.25 * LAND_PATCH)).ceil().max(1.0) as usize;
        let (px, py) = (pieces(r[0], r[2]), pieces(r[1], r[3]));
        for jy in 0..py {
            for jx in 0..px {
                let x0 = r[0] + (r[2] - r[0]) * jx as f64 / px as f64;
                let x1 = r[0] + (r[2] - r[0]) * (jx + 1) as f64 / px as f64;
                let y0 = r[1] + (r[3] - r[1]) * jy as f64 / py as f64;
                let y1 = r[1] + (r[3] - r[1]) * (jy + 1) as f64 / py as f64;
                let (nx, ny) = (((x1 - x0) / RIM_STEP).ceil().max(1.0) as usize, ((y1 - y0) / RIM_STEP).ceil().max(1.0) as usize);
                let mut m = Mesh::new();
                for ky in 0..=ny {
                    for kx in 0..=nx {
                        let (x, y) = (x0 + (x1 - x0) * kx as f64 / nx as f64, y0 + (y1 - y0) * ky as f64 / ny as f64);
                        let (z, normal) = ground(h, x, y);
                        push(&mut m, Vec3::new(x, y, z - RIM_DROP), normal, color);
                    }
                }
                let w = nx as u32 + 1;
                for ky in 0..ny as u32 {
                    for kx in 0..nx as u32 {
                        let (a, b2, c2, d) = (ky * w + kx, ky * w + kx + 1, (ky + 1) * w + kx + 1, (ky + 1) * w + kx);
                        m.indices.extend([a, b2, c2, a, c2, d]);
                    }
                }
                b.add(Look::Land, Range::All, Vec3::new(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0), &m);
            }
        }
    }
}

/// A hedgerow: a rounded bank of leaves along its edge, swelling into the
/// crown of each tree standing in it. `fine`: sampled every few metres
/// with a five-point section; else coarse, three points, at the trees.
fn hedgerow(b: &mut Batches, h: &Horizon, g: &Hedgerow, season: Season, fine: bool) {
    let d = Vec3::new(g.to[0] - g.from[0], g.to[1] - g.from[1], 0.0);
    let len = d.length();
    if len < 1.0 {
        return;
    }
    let dir = d * (1.0 / len);
    let left = Vec3::Z.cross(dir);
    let step = if fine { 8.0 } else { 30.0 };
    let mut at: Vec<f64> = (0..=(len / step).ceil() as usize).map(|k| (k as f64 * step).min(len)).collect();
    for &(t, _, crown) in &g.trees {
        let s = t * len;
        let around: &[f64] = if fine { &[-1.0, -0.6, 0.0, 0.6, 1.0] } else { &[-1.0, 0.0, 1.0] };
        at.extend(around.iter().map(|k| (s + k * crown).clamp(0.0, len)));
    }
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| (*a - *b).abs() < 0.5);
    // Height above the ground and half width along it.
    let shape = |s: f64| -> (f64, f64) {
        let (mut top, mut half) = (g.height, 1.0 + 0.2 * g.height);
        for &(t, height, crown) in &g.trees {
            let x = (s - t * len) / crown;
            let k = (1.0 - x * x).max(0.0).sqrt();
            top = top.max(g.height + (height - g.height) * k);
            half = half.max(crown * k);
        }
        (top, half)
    };
    let section: &[[f64; 2]] = if fine { &[[1.0, -0.05], [0.75, 0.6], [0.0, 1.0], [-0.75, 0.6], [-1.0, -0.05]] } else { &[[1.0, -0.05], [0.0, 1.0], [-1.0, -0.05]] };
    let tree = Tree { base: Vec3::ZERO, height: 12.0, crown: 4.0, conifer: false, seed: g.seed };
    let (tone, _) = foliage_tone(&tree, Species::Oak, season);
    let mut m = Mesh::new();
    let k = section.len();
    for &s in &at {
        let p = Vec3::new(g.from[0], g.from[1], 0.0) + dir * s;
        let (z, _) = ground(h, p.x, p.y);
        let (top, half) = shape(s);
        for (j, q) in section.iter().enumerate() {
            let pos = p + left * (q[0] * half) + Vec3::Z * (z - 0.5 + q[1] * (top + 0.5));
            // Outward across the bank (the sides lean out a little).
            let normal = (left * q[0] + Vec3::Z * (0.4 + q[1])).try_normalize().unwrap_or(Vec3::Z);
            let shade = if j == 0 || j + 1 == k { 0.75 } else { 1.0 };
            push(&mut m, pos, normal, tone.map(|c| c * shade));
        }
    }
    for i in 0..at.len() as u32 - 1 {
        for j in 0..k as u32 - 1 {
            let k = k as u32;
            let (a, b2, c, d) = (i * k + j, i * k + j + 1, (i + 1) * k + j + 1, (i + 1) * k + j);
            // Wound to face out of the bank.
            let (pa, pb, pc) = (vertex(&m, a), vertex(&m, b2), vertex(&m, c));
            let n = vertex_normal(&m, a) + vertex_normal(&m, c);
            if (pb - pa).cross(pc - pa).dot(n) >= 0.0 {
                m.indices.extend([a, b2, c, a, c, d]);
            } else {
                m.indices.extend([a, c, b2, a, d, c]);
            }
        }
    }
    // Each end rounded off to a point a little beyond it, half the bank's
    // height (open, the bank showed hollow end on: APE-129).
    for (first, out) in [(0u32, -dir), ((at.len() - 1) as u32 * k as u32, dir)] {
        let s = if first == 0 { 0.0 } else { len };
        let p = Vec3::new(g.from[0], g.from[1], 0.0) + dir * s;
        let (top, half) = shape(s);
        let tip = p + out * (0.6 * half);
        let (z, _) = ground(h, tip.x, tip.y);
        let apex = m.vertices.len() as u32;
        push(&mut m, tip + Vec3::Z * (z - 0.5 + 0.45 * (top + 0.5)), (out + Vec3::Z * 0.5).try_normalize().unwrap_or(Vec3::Z), tone.map(|c| c * 0.85));
        for j in first..first + k as u32 - 1 {
            let (pa, pb, pc) = (vertex(&m, j), vertex(&m, j + 1), vertex(&m, apex));
            if (pb - pa).cross(pc - pa).dot(out) >= 0.0 {
                m.indices.extend([j, j + 1, apex]);
            } else {
                m.indices.extend([j, apex, j + 1]);
            }
        }
    }
    let mid = Vec3::new(0.5 * (g.from[0] + g.to[0]), 0.5 * (g.from[1] + g.to[1]), 0.0);
    b.add(Look::Canopy, if fine { Range::LandNear } else { Range::LandFar }, mid, &m);
}

fn vertex(m: &Mesh, i: u32) -> Vec3 {
    let p = m.vertices[i as usize].position;
    Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
}

fn vertex_normal(m: &Mesh, i: u32) -> Vec3 {
    let n = m.vertices[i as usize].normal;
    Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2]))
}
