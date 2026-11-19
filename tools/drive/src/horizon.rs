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
//!
//! Measured far land (APE-130, `Horizon::measured`) is drawn from its
//! samples instead, in patches of [`MEASURED_PATCH`] samples (960 m):
//!
//! - The ground: the samples' triangles, coloured by their land use (grass,
//!   crops by the season, woodland floor, orchards, towns, quarries,
//!   water), every sample up to [`LAND_NEAR`] from the patch and every
//!   [`MEASURED_COARSE`]th beyond, with a skirt [`SKIRT`] deep round each
//!   patch over the cracks where the two levels meet. Cells inside the
//!   track's own measured ground are left out, and the vertices of those
//!   that reach into it move onto its edge.
//! - Woods: the measured canopy where it stands in masses
//!   (`Measured::woods`), a hazy crown over each sample (APE-153), outside
//!   the track's own scenery.
//! - Hedgerows: the mapped hedges and the lines of trees the canopy shows
//!   outside them, as above, without trees, a haze.
//! - Trees (`Horizon::trees`, APE-153): those in the hedges, mapped or not,
//!   and those alone in the fields, each as a circuit tree from mid range
//!   out (`scenery::add_far_tree`).
//! - Villages and roads: the mapped buildings and major roads
//!   ([`crate::villages`], APE-154).
//! - Water (APE-355): the cells whose corners are all water as water
//!   (`Look::Water`: the sky mirrored at a low angle), the sea's in runs
//!   along each row; the sea beyond the grid, a quad over each of
//!   `Measured::sea_beyond`'s rectangles.

use crate::scenery::{BARE, Batches, Look, Range, Season, Species, add_far_tree, f32x3, foliage_tone, in_leaf, lump, needles, push, rand};
use apex_core::math::Vec3;
use apex_render::mesh::Mesh;
use apex_render::StaticMesh;
use apex_track::far::LandUse;
use apex_track::horizon::{Field, Hedgerow, Horizon, Land, Measured};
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
pub fn far_land(horizon: &Horizon, terrain: &apex_track::Terrain, season: Season) -> Vec<StaticMesh> {
    if let Some(m) = &horizon.measured {
        return measured_land(horizon, m, terrain, season);
    }
    let mut b = Batches::new(LAND_PATCH, season);
    rim(&mut b, horizon, season);
    for f in &horizon.fields {
        field(&mut b, horizon, f, season);
    }
    for g in &horizon.hedgerows {
        hedgerow(&mut b, horizon, g, season, true, false);
        hedgerow(&mut b, horizon, g, season, false, false);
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
    // The verges' olive (`apex_track`'s grass, APE-193), a little duller in
    // winter.
    let g = [0.068 + 0.006 * winter, 0.092 - 0.014 * winter, 0.026 + 0.005 * winter];
    g.map(|c| c * v)
}

/// The ground's colour in a field.
fn field_color(f: &Field, season: Season) -> [f32; 3] {
    land_color(f.land, f.seed, season).map(|x| x as f32)
}

/// The ground's colour on `land`, a little different per `seed`.
fn land_color(land: Land, seed: u32, season: Season) -> [f64; 3] {
    match land {
        Land::Pasture => pasture(seed, season),
        Land::Wood => [0.03, 0.045, 0.02],
        Land::Arable => {
            // Each field a little ahead of or behind the next.
            let own = Season { day: (season.day + 30.0 * (rand(seed, 2) - 0.5)).rem_euclid(365.0) };
            let (green, ripe) = own.crop();
            let soil = [0.052, 0.047, 0.04];
            let crop = [0.045, 0.11, 0.022];
            let gold = [0.17, 0.14, 0.065];
            let v = 0.85 + 0.3 * rand(seed, 3);
            std::array::from_fn(|k| {
                let c = soil[k] + (crop[k] - soil[k]) * green;
                (c + (gold[k] - c) * ripe) * v
            })
        }
    }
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
/// `hazy` (the measured far land's, APE-153): drawn as a haze
/// (`Look::Haze`), dense leaves in leaf, dense twigs bare, its top ragged
/// (solid, a bare hedge was a brown plank).
fn hedgerow(b: &mut Batches, h: &Horizon, g: &Hedgerow, season: Season, fine: bool, hazy: bool) {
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
    let range = if fine { Range::LandNear } else { Range::LandFar };
    if hazy {
        // Twigs as dense as needles: a hedge is thick with them.
        let m = if season.leaf() < BARE { needles(m) } else { in_leaf(m) };
        b.add(Look::Haze, range, mid, &m);
    } else {
        b.add(Look::Canopy, range, mid, &m);
    }
}

fn vertex(m: &Mesh, i: u32) -> Vec3 {
    let p = m.vertices[i as usize].position;
    Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
}

fn vertex_normal(m: &Mesh, i: u32) -> Vec3 {
    let n = m.vertices[i as usize].normal;
    Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2]))
}

// ---- measured far land (APE-130) ----

/// Measured far land is batched in patches this many samples wide (960 m
/// at 20 m).
pub(crate) const MEASURED_PATCH: usize = 48;
/// Its far level of detail keeps every this many samples (80 m).
pub(crate) const MEASURED_COARSE: usize = 4;
/// Each patch's edge hangs a skirt this far down [m]: where a near patch
/// meets a far one, their edges differ between the far one's vertices.
pub(crate) const SKIRT: f64 = 8.0;
/// A wood's crowns: their tops this many times the canopy's height (a
/// sample's canopy is the mean over its trees, under their tops), each
/// this many times as wide as the samples it stands for (overlapping its
/// neighbours') when they are `WOOD_FULL` [m] tall or more (lower, down
/// to 0.6 times as wide), this many sides round; and the share of the
/// woods in stands of conifers.
const WOOD_TOP: f64 = 1.1;
const WOOD_CROWN: f64 = 0.65;
const WOOD_FULL: f64 = 14.0;
const WOOD_SEGMENTS: usize = 6;
const WOOD_CONIFERS: f64 = 0.08;

/// A measured field's crop in `season` (APE-160): each field one of an
/// English rotation's crops, a little ahead of or behind the next, through
/// its year. Winter wheat (green from spring, gold from July, stubble after
/// the harvest, drilled again in the autumn), winter barley (gold three
/// weeks sooner), oilseed rape (yellow in flower in late April and May) or
/// a spring crop (beet, potatoes, maize: ploughed soil until the rows close
/// in early summer). So arable land reads as a patchwork in June too, not
/// as grass (one crop curve for all of it was green as the pasture then).
fn crop(seed: u32, season: Season) -> [f64; 3] {
    use crate::scenery::smooth;
    let d = season.day + 20.0 * (rand(seed, 2) - 0.5);
    let mix = |a: [f64; 3], b: [f64; 3], t: f64| -> [f64; 3] { std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t.clamp(0.0, 1.0)) };
    let soil = [0.052, 0.047, 0.04];
    let stubble = [0.12, 0.105, 0.065];
    let gold = [0.17, 0.14, 0.065];
    let kind = rand(seed, 5);
    let color = if kind < 0.55 {
        // Winter cereals: barley ripens and is cut sooner.
        let early = if kind < 0.4 { 0.0 } else { 25.0 };
        let leaf = [0.04, 0.1, 0.028];
        let cover = 0.35 + 0.65 * smooth(60.0, 125.0, d) - 0.65 * smooth(205.0 - early, 215.0 - early, d);
        let sown = smooth(270.0, 330.0, d);
        let green = mix(soil, leaf, if d > 250.0 { 0.35 * sown } else { cover });
        let ripe = smooth(185.0 - early, 212.0 - early, d);
        let cut = smooth(218.0 - early, 226.0 - early, d) * (1.0 - smooth(255.0, 270.0, d));
        mix(mix(green, gold, ripe * (1.0 - smooth(218.0 - early, 226.0 - early, d))), stubble, cut)
    } else if kind < 0.7 {
        // Oilseed rape: dark green over the winter, yellow in flower, its
        // pods ripening brown, cut in July.
        let leaf = [0.035, 0.09, 0.025];
        let flower = smooth(100.0, 112.0, d) * (1.0 - smooth(132.0, 148.0, d));
        let pods = smooth(150.0, 195.0, d);
        let cut = smooth(198.0, 205.0, d) * (1.0 - smooth(235.0, 250.0, d));
        let sown = if d > 205.0 { smooth(245.0, 300.0, d) } else { 1.0 };
        let c = mix(mix(soil, leaf, 0.6 * sown + 0.4 * smooth(60.0, 110.0, d)), [0.32, 0.27, 0.02], flower);
        mix(mix(c, [0.1, 0.09, 0.05], pods), stubble, cut)
    } else {
        // Spring crops: ploughed soil until their rows close in summer,
        // lifted in the autumn.
        let leaf = [0.035, 0.085, 0.02];
        let cover = smooth(125.0, 190.0, d) * (1.0 - smooth(285.0, 305.0, d));
        mix([0.06, 0.05, 0.04], leaf, cover)
    };
    let v = 0.85 + 0.3 * rand(seed, 3);
    color.map(|c| c * v)
}

/// The ground's colour on measured land.
fn use_color(use_: LandUse, tone: u8, season: Season) -> [f64; 3] {
    let seed = (u32::from(tone) + 1).wrapping_mul(0x9E37_79B9) ^ (use_ as u32).wrapping_mul(0x85EB_CA6B);
    let mix = |a: [f64; 3], b: [f64; 3], t: f64| -> [f64; 3] { std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t) };
    match use_ {
        LandUse::Pasture | LandUse::Unmapped => land_color(Land::Pasture, seed, season),
        LandUse::Arable => crop(seed, season),
        // Bare, the floor of a wood is last year's leaves (APE-153: seen
        // through the twigs).
        LandUse::Wood => mix(land_color(Land::Wood, seed, season), [0.05, 0.04, 0.028], 1.0 - season.leaf()),
        LandUse::Orchard => mix(land_color(Land::Pasture, seed, season), land_color(Land::Wood, seed, season), 0.5),
        // Roofs, roads and gardens.
        LandUse::Built => mix([0.065, 0.062, 0.058], pasture(seed, season), 0.35).map(|c| c * (0.9 + 0.2 * rand(seed, 4))),
        LandUse::Bare => [0.12, 0.11, 0.09],
        // The North Sea's own colour under its reflection (APE-355): a
        // grey green, dark.
        LandUse::Water => WATER,
        // Dry dune sand (APE-355), pale.
        LandUse::Sand => [0.26, 0.235, 0.175].map(|c| c * (0.92 + 0.16 * rand(seed, 4))),
        // The dunes' grassland and heath, and their scrub (APE-361): a
        // mosaic, as the 2024 aerial photo shows OpenStreetMap's scrub
        // round the circuit (track-import's cover.txt): marram grass 72 %,
        // bare sand 14 %, scrub 9 %, lawn 5 %, in the near ground's tones
        // (APE-359, `shaders.hlsl`'s DUNE_*); the heath and grassland as
        // much sand, less scrub.
        LandUse::Dune => dune_mosaic([0.14, 0.76, 0.05, 0.05]).map(|c| c * (0.9 + 0.2 * rand(seed, 4))),
        LandUse::Scrub => dune_mosaic([0.14, 0.72, 0.09, 0.05]).map(|c| c * (0.88 + 0.24 * rand(seed, 4))),
    }
}

/// The near ground's cover tones [linear albedo] (APE-359): dune sand,
/// marram grass, scrub, and the lawn (the track's terrain colour).
const DUNE_TONES: [[f64; 3]; 4] = [[0.26, 0.235, 0.175], [0.095, 0.095, 0.05], [0.03, 0.04, 0.016], [0.066, 0.09, 0.026]];

/// The dunes' mosaic's colour: shares of sand, marram grass, scrub and
/// lawn.
fn dune_mosaic(share: [f64; 4]) -> [f64; 3] {
    std::array::from_fn(|k| (0..4).map(|q| share[q] * DUNE_TONES[q][k]).sum())
}

/// Water's colour under the sky's reflection (APE-355).
const WATER: [f64; 3] = [0.018, 0.03, 0.032];

/// The lattice of a patch's level of detail: every `step` samples from
/// `lo` to `hi`, `hi` always in.
fn lattice(lo: usize, hi: usize, step: usize) -> Vec<usize> {
    let mut v: Vec<usize> = (lo..hi).step_by(step).collect();
    v.push(hi);
    v
}

/// The measured far land's meshes: the ground in patches, each in two
/// levels of detail, its woods' canopy, and the hedgerows.
fn measured_land(h: &Horizon, m: &Measured, terrain: &apex_track::Terrain, season: Season) -> Vec<StaticMesh> {
    let l = &m.land;
    let mut b = Batches::new(MEASURED_PATCH as f64 * l.cell, season);
    for pj in (0..l.rows - 1).step_by(MEASURED_PATCH) {
        for pi in (0..l.cols - 1).step_by(MEASURED_PATCH) {
            let (i1, j1) = ((pi + MEASURED_PATCH).min(l.cols - 1), (pj + MEASURED_PATCH).min(l.rows - 1));
            for (step, range) in [(1, Range::LandNear), (MEASURED_COARSE, Range::LandFar)] {
                let is = lattice(pi, i1, step);
                let js = lattice(pj, j1, step);
                measured_patch(&mut b, h, m, &is, &js, step, range, season);
            }
        }
    }
    for g in &h.hedgerows {
        hedgerow(&mut b, h, g, season, true, true);
        hedgerow(&mut b, h, g, season, false, true);
    }
    for t in &h.trees {
        add_far_tree(&mut b, t, season, Range::LandNear, Range::LandFar);
    }
    // Its villages and roads (APE-154).
    crate::villages::villages(&mut b, h, m, terrain);
    sea_beyond(&mut b, m);
    b.into_static()
}

/// The sea beyond the grid (APE-355, `Measured::sea_beyond`): a level
/// quad over each of its rectangles, to the haze.
fn sea_beyond(b: &mut Batches, m: &Measured) {
    let Some(z) = m.land.sea.map(f64::from) else { return };
    for r in m.sea_beyond() {
        let mut w = Mesh::new();
        for [x, y] in [[r[0], r[1]], [r[2], r[1]], [r[2], r[3]], [r[0], r[3]]] {
            push(&mut w, Vec3::new(x, y, z), Vec3::Z, WATER.map(|c| c as f32));
        }
        w.indices.extend([0, 1, 2, 0, 2, 3]);
        b.add(Look::Water, Range::All, Vec3::new(0.5 * (r[0] + r[2]), 0.5 * (r[1] + r[3]), 0.0), &w);
    }
}

fn inside(r: &[f64; 4], p: [f64; 2]) -> bool {
    p[0] > r[0] && p[0] < r[2] && p[1] > r[1] && p[1] < r[3]
}

/// One patch's ground and canopy at one level of detail: the samples at
/// `is` x `js`.
#[allow(clippy::too_many_arguments)]
fn measured_patch(b: &mut Batches, h: &Horizon, m: &Measured, is: &[usize], js: &[usize], step: usize, range: Range, season: Season) {
    let l = &m.land;
    let (nx, ny) = (is.len(), js.len());
    let pos = |a: usize, c: usize| l.position(is[a], js[c]);
    // Cells left out: wholly inside `inner` (the track's own ground).
    let drawn = |a: usize, c: usize| [(a, c), (a + 1, c), (a + 1, c + 1), (a, c + 1)].iter().any(|&(x, y)| !inside(&h.inner, pos(x, y)));
    // A vertex inside `inner` (of a cell that is drawn) moves onto its
    // edge, so the land meets the track's ground there.
    let place = |a: usize, c: usize| -> [f64; 2] {
        let p = pos(a, c);
        if inside(&h.inner, p) { apex_track::horizon::nearest_edge(&h.inner, p[0], p[1]).0 } else { p }
    };
    let z_at = |i: isize, j: isize| m.z[l.index(i.clamp(0, l.cols as isize - 1) as usize, j.clamp(0, l.rows as isize - 1) as usize)];
    // Averages over the samples a vertex stands for (its step's block).
    let half = (step / 2) as isize;
    let block = |a: usize, c: usize| {
        let (i, j) = (is[a] as isize, js[c] as isize);
        (i - half..=i + half).flat_map(move |x| (j - half..=j + half).map(move |y| (x, y))).filter(|&(x, y)| x >= 0 && y >= 0 && (x as usize) < l.cols && (y as usize) < l.rows).map(|(x, y)| (x as usize, y as usize))
    };
    let s = step as isize;
    let normal = |i: isize, j: isize, lift: &dyn Fn(isize, isize) -> f64| {
        let gx = (z_at(i + s, j) + lift(i + s, j) - z_at(i - s, j) - lift(i - s, j)) / (2.0 * step as f64 * l.cell);
        let gy = (z_at(i, j + s) + lift(i, j + s) - z_at(i, j - s) - lift(i, j - s)) / (2.0 * step as f64 * l.cell);
        Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z)
    };
    let centre = {
        let (p0, p1) = (pos(0, 0), pos(nx - 1, ny - 1));
        Vec3::new(0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.0)
    };

    // The ground.
    let mut g = Mesh::new();
    let mut points = Vec::with_capacity(nx * ny);
    for (c, a) in (0..ny).flat_map(|c| (0..nx).map(move |a| (c, a))) {
        let p = place(a, c);
        let at = Vec3::new(p[0], p[1], h.height(p[0], p[1]));
        let n = block(a, c).count().max(1) as f64;
        let color = block(a, c).fold([0.0; 3], |acc, (i, j)| {
            let (u, tone) = l.land_use(i, j);
            let k = use_color(u, tone, season);
            [acc[0] + k[0] / n, acc[1] + k[1] / n, acc[2] + k[2] / n]
        });
        points.push(at);
        push(&mut g, at, normal(is[a] as isize, js[c] as isize, &|_, _| 0.0), color.map(|x| x as f32));
    }
    let w = nx as u32;
    // Water (APE-355): a cell whose four corners are water is drawn as
    // water, not ground; a run of them along a row all at the sea's level
    // as one quad.
    let water = |a: usize, c: usize| [(a, c), (a + 1, c), (a + 1, c + 1), (a, c + 1)].iter().all(|&(x, y)| l.land_use(is[x], js[y]).0 == LandUse::Water);
    let sea = |a: usize, c: usize| [(a, c), (a + 1, c), (a + 1, c + 1), (a, c + 1)].iter().all(|&(x, y)| l.is_sea(is[x], js[y]));
    let mut wm = Mesh::new();
    let water_color = WATER.map(|x| x as f32);
    for c in 0..ny - 1 {
        let mut a = 0;
        while a < nx - 1 {
            if !drawn(a, c) {
                a += 1;
                continue;
            }
            if water(a, c) {
                // Its run along the row: sea cells while they last, else
                // the one cell.
                let mut end = a + 1;
                if sea(a, c) {
                    while end < nx - 1 && drawn(end, c) && sea(end, c) {
                        end += 1;
                    }
                }
                let base = wm.vertices.len() as u32;
                for (x, y) in [(a, c), (end, c), (end, c + 1), (a, c + 1)] {
                    let k = y * nx + x;
                    let p = points[k];
                    let n = g.vertices[k].normal;
                    push(&mut wm, p, if sea(a, c) { Vec3::Z } else { Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])) }, water_color);
                }
                wm.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
                a = end;
                continue;
            }
            let (a0, b0, c0, d0) = (c as u32 * w + a as u32, c as u32 * w + a as u32 + 1, (c as u32 + 1) * w + a as u32 + 1, (c as u32 + 1) * w + a as u32);
            g.indices.extend([a0, b0, c0, a0, c0, d0]);
            a += 1;
        }
    }
    // Skirts along the patch's edges, under drawn cells, seen from
    // either side.
    // (from, to, the cell inside) for each step along the edges.
    type Edge = ((usize, usize), (usize, usize), (usize, usize));
    let edges: Vec<Edge> = (0..nx - 1)
        .flat_map(|a| [((a, 0), (a + 1, 0), (a, 0)), ((a, ny - 1), (a + 1, ny - 1), (a, ny - 2))])
        .chain((0..ny - 1).flat_map(|c| [((0, c), (0, c + 1), (0, c)), ((nx - 1, c), (nx - 1, c + 1), (nx - 2, c))]))
        .collect();
    for (p, q, cell) in edges {
        if !drawn(cell.0, cell.1) || water(cell.0, cell.1) {
            continue;
        }
        let (vp, vq) = (c_index(p, nx), c_index(q, nx));
        let base = g.vertices.len() as u32;
        for v in [vp, vq] {
            let mut vertex = g.vertices[v as usize];
            vertex.position[2] -= SKIRT as f32;
            g.vertices.push(vertex);
        }
        let (dp, dq) = (base, base + 1);
        g.indices.extend([vp, vq, dq, vp, dq, dp, vp, dq, vq, vp, dp, dq]);
    }
    b.add(Look::Land, range, centre, &g);
    if !wm.indices.is_empty() {
        b.add(Look::Water, range, centre, &wm);
    }

    // The woods (APE-153): a hazy crown over each lattice vertex under
    // trees, as wide as the samples it stands for and a little more (the
    // crowns run into each other), jittered off the lattice, its top
    // [`WOOD_TOP`] times the canopy's height over the ground and its foot
    // near the ground, so a wood's edge is leaves (or twigs) down to the
    // ground. Hazes as the far trees of the circuit are (`Look::Haze`): in
    // leaf dense, ragged at their rims, so a wood's top is a rough line of
    // crowns; bare, a see-through cloud of twigs, denser where the eye
    // passes through more crowns. (They were columns 20 m square, blocky
    // from 300 m out, solid brown in winter.) A stand of conifers here and
    // there, needles. A patch draws the crowns of its vertices but the last
    // row and column (the next patch's first), save at the grid's edge.
    let (cols, rows) = (l.cols as isize, l.rows as isize);
    // The woods over the samples a vertex at sample (i, j) stands for: as
    // measured, or far out the mean of the trees in its block where they
    // cover a quarter of it.
    let tall = |i: isize, j: isize| -> f64 {
        if i < 0 || j < 0 || i >= cols || j >= rows {
            return 0.0;
        }
        if step == 1 {
            return f64::from(m.woods[l.index(i as usize, j as usize)]);
        }
        let (mut n, mut under, mut sum) = (0usize, 0usize, 0.0f64);
        for x in (i - half).max(0)..=(i + half).min(cols - 1) {
            for y in (j - half).max(0)..=(j + half).min(rows - 1) {
                let c = f64::from(m.woods[l.index(x as usize, y as usize)]);
                n += 1;
                if c > 0.0 {
                    under += 1;
                    sum += c;
                }
            }
        }
        if 4 * under >= n { sum / under as f64 } else { 0.0 }
    };
    let last_x = is[nx - 1] as isize == cols - 1;
    let last_y = js[ny - 1] as isize == rows - 1;
    let span = step as f64 * l.cell;
    let bare = season.leaf() < BARE;
    let mut k = Mesh::new();
    for (c, &jj) in js.iter().enumerate() {
        for (a, &ii) in is.iter().enumerate() {
            if (a + 1 == nx && !last_x) || (c + 1 == ny && !last_y) {
                continue;
            }
            let t = tall(ii as isize, jj as isize);
            if t <= 0.0 {
                continue;
            }
            let [x, y] = l.position(ii, jj);
            let (u, tone) = l.land_use(ii, jj);
            let seed = (u32::from(tone) + 1).wrapping_mul(0x2545_F491) ^ (u as u32);
            let own = seed ^ ((ii as u32) << 12) ^ jj as u32;
            let r = |salt: u32| rand(own, salt);
            // Stands of conifers, about 80 m across.
            let conifer = rand(((ii / 4) as u32).wrapping_mul(0x9E37_79B9) ^ (jj / 4) as u32, 13) < WOOD_CONIFERS;
            let tree = Tree { base: Vec3::ZERO, height: 15.0, crown: 5.0, conifer, seed };
            let species = if conifer {
                Species::Pine
            } else if rand(seed, 9) < 0.5 {
                Species::Oak
            } else {
                Species::Beech
            };
            let (tone_rgb, _) = foliage_tone(&tree, species, season);
            // Crowns in light and shade: each a little different.
            let vary = (0.7 + 0.35 * r(11)) as f32;
            let color = tone_rgb.map(|v| v * vary);
            let at = Vec3::new(x + 0.5 * span * (r(14) - 0.5), y + 0.5 * span * (r(15) - 0.5), 0.0);
            let top = WOOD_TOP * t * (0.92 + 0.16 * r(16));
            // Low woods (scrub, thick hedges) narrower: as wide, they were
            // flat lozenges.
            let across = span * WOOD_CROWN * (top / WOOD_FULL).clamp(0.6, 1.0) * (0.88 + 0.24 * r(17));
            // Its top over the ground at its middle, its foot near the
            // lowest ground under it (on a slope a crown the height of the
            // canopy over its middle left a gap under its downhill side).
            let ground = h.height(at.x, at.y);
            let low = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)].iter().fold(ground, |lo, &(dx, dy)| lo.min(h.height(at.x + 0.8 * across * dx, at.y + 0.8 * across * dy)));
            let (crest, foot) = (ground + top, low + 0.04 * top);
            let rz = 0.5 * (crest - foot);
            let centre = at + Vec3::Z * (0.5 * (crest + foot));
            let radii = Vec3::new(across, across * (0.85 + 0.3 * r(18)), rz);
            let crown = wood_crown(centre, radii, own, if conifer || bare { color } else { color.map(|c| c * 0.85) });
            k.append(&if conifer {
                needles(crown)
            } else if bare {
                crown
            } else {
                in_leaf(crown)
            });
        }
    }
    if !k.indices.is_empty() {
        b.add(Look::Haze, range, centre, &k);
    }
}

/// A crown of a wood (`Look::Haze`): a lump `radii` about `centre`, a
/// little uneven, its normals the unit sphere's it is stretched from, so
/// the haze's chord through it (n.v) is the ellipsoid's own looked at level
/// or from above (its true normals, tilted up on a flattened crown, made
/// its sides thin).
fn wood_crown(centre: Vec3, radii: Vec3, seed: u32, color: [f32; 3]) -> Mesh {
    let mut m = lump(WOOD_SEGMENTS, centre, radii, 0.15, seed, (centre, 0.0), color);
    for v in &mut m.vertices {
        let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])) - centre;
        v.normal = f32x3(Vec3::new(p.x / radii.x, p.y / radii.y, p.z / radii.z).try_normalize().unwrap_or(Vec3::Z));
    }
    m
}

/// A lattice vertex's index (column, row) in a patch `nx` wide.
fn c_index((a, c): (usize, usize), nx: usize) -> u32 {
    (c * nx + a) as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::Look;
    use std::path::Path;

    /// A digest of meshes: origins, ranges, flags, vertices and indices.
    fn digest(meshes: &[StaticMesh]) -> u64 {
        let mut d = apex_core::digest::Fnv64::new();
        for m in meshes {
            for v in [m.origin.x, m.origin.y, m.origin.z, m.draw_range[0], m.draw_range[1]] {
                d.bytes(&v.to_bits().to_le_bytes());
            }
            d.bytes(&[u8::from(m.cast_shadows), u8::from(m.shadow_only)]);
            for v in &m.vertices {
                for x in v.position.iter().chain(&v.normal).chain(&v.color).chain(&v.uv) {
                    d.bytes(&x.to_bits().to_le_bytes());
                }
            }
            for i in &m.indices {
                d.bytes(&i.to_le_bytes());
            }
        }
        d.finish()
    }

    /// Measured far land (APE-130): the ground lies on the far land's
    /// surface (its skirts `SKIRT` under it; its roads, APE-154, lifted
    /// over the ground of their level), near and far levels both there,
    /// the hedgerows and the hazy crowns of its woods and trees (APE-153)
    /// on the ground, no taller than the LiDAR's tallest trees; none of it
    /// casts a shadow; its water (APE-355) on the far land's ground, and
    /// where the grid reaches the sea, the sea beyond it at its level. Over
    /// every library track with a `.far` file: Zandvoort's (APE-355),
    /// Magny-Cours' and the Nurburgring's (APE-418).
    #[test]
    fn measured_far_land_lies_on_its_ground() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = apex_track::TrackLibrary::load(&data).unwrap();
        let mut measured_tracks = 0;
        for t in &lib.tracks {
            let file = t.file.as_str();
            let track = apex_track::Track::load(&data, file).unwrap();
            let scenery = apex_track::Scenery::load(&data, file, &track).unwrap();
            if scenery.far.is_none() {
                continue;
            }
            measured_tracks += 1;
            measured_far_land_on_its_ground(&track, &scenery);
        }
        eprintln!("{measured_tracks} library tracks with measured far land");
    }

    fn measured_far_land_on_its_ground(track: &apex_track::Track, scenery: &apex_track::Scenery) {
        let h = Horizon::build(track, scenery);
        let measured = h.measured.as_ref().expect("measured far land");
        let season = Season { day: 172.0 };
        let meshes = far_land(&h, track.terrain(), season);
        let (land, haze, water) = (Look::Land.material(season), Look::Haze.material(season), Look::Water.material(season));
        let (mut near, mut far, mut hazes, mut triangles, mut wet, mut beyond) = (0, 0, 0, 0, 0, 0);
        for m in &meshes {
            triangles += m.indices.len() / 3;
            assert!(!m.cast_shadows);
            let at = |v: &apex_render::MeshVertex| (m.origin.x + f64::from(v.position[0]), m.origin.y + f64::from(v.position[1]), f64::from(v.position[2]));
            if m.material == land {
                let level = m.draw_range[0] > 0.0;
                if level { far += 1 } else { near += 1 }
                let e = measured.extent();
                for v in &m.vertices {
                    let (x, y, z) = at(v);
                    // (On the grid's edge, within the vertices' rounding.)
                    let g = h.height(x.clamp(e[0], e[2]), y.clamp(e[1], e[3]));
                    let road = crate::villages::drawn_ground(&h, measured, track.terrain(), level, x, y) + crate::villages::ROAD_LIFT[usize::from(level)];
                    // A bridge's road (APE-160) over it.
                    let bridge = || measured.land.roads.iter().filter(|r| !r.deck.is_empty()).any(|r| r.line.iter().any(|p| (p[0] - x).hypot(p[1] - y) < r.width + 6.0)) && z > road - 0.02;
                    assert!(
                        (z - g).abs() < 0.02 || (z + SKIRT - g).abs() < 0.02 || (z - road).abs() < 0.02 || bridge(),
                        "ground vertex at ({x:.0}, {y:.0}) {z:.2}, the far land {g:.2}"
                    );
                }
            } else if m.material == haze && m.draw_range == [0.0, LAND_NEAR] {
                for v in &m.vertices {
                    // Hedgerows and crowns: a hedge bank's foot or a wood's
                    // crown under the ground on a slope's uphill side at
                    // most (they reach the ground on the downhill side),
                    // their tops under the tallest trees.
                    let (x, y, z) = at(v);
                    let g = h.height(x, y);
                    assert!(z >= g - 25.0 && z <= g + 50.0, "haze at ({x:.0}, {y:.0}) {z:.2}, the far land {g:.2}");
                    hazes += 1;
                }
            } else if m.material == water {
                // Water (APE-355): on the far land's ground, or beyond the
                // grid at the sea's level.
                let e = measured.extent();
                for v in &m.vertices {
                    let (x, y, z) = at(v);
                    if x >= e[0] - 1e-2 && x <= e[2] + 1e-2 && y >= e[1] - 1e-2 && y <= e[3] + 1e-2 && (z - h.height(x.clamp(e[0], e[2]), y.clamp(e[1], e[3]))).abs() < 0.02 {
                        wet += 1;
                    } else {
                        let sea = measured.land.sea.map(f64::from).expect("water beyond the grid is the sea");
                        assert!((z - sea).abs() < 1e-3, "water at ({x:.0}, {y:.0}) {z:.2}, the sea at {sea:.2}");
                        beyond += 1;
                    }
                }
            } else if m.material != haze {
                // Nothing else but the trees' trunks and the villages.
                assert!(m.material == Look::FarBark.material(season) || m.material == Look::Village.material(season), "{:?}", m.material);
            }
        }
        eprintln!("{} meshes, {near} near and {far} far ground patches, {hazes} near haze vertices, {triangles} triangles; {wet} water vertices on the far land, {beyond} beyond it ({} rectangles of sea)", meshes.len(), measured.sea_beyond().len());
        assert!(near > 100 && far > 100 && hazes > 100_000);
        // Where the grid reaches the sea, it runs on beyond (APE-355).
        assert_eq!(measured.land.sea.is_some(), wet > 0 && beyond > 0, "{wet} water vertices, {beyond} beyond the grid");
    }

    /// Without measured far land (APE-130), the procedural far land's
    /// meshes and its shadow caster do not change by accident, in June
    /// and January (digests taken on Zandvoort when it became the only
    /// track, APE-314; the old tracks' had held since APE-130, changing
    /// only with the pit lanes, APE-100 and APE-243, and run-off,
    /// APE-296). The caster follows the track's verges: it changed with
    /// Zandvoort's measured kerbs (APE-354), whose wide strips move them,
    /// with its run-off zones (APE-356), which take them out, and with the
    /// cross-section profile (APE-358), which raises or lowers them by the
    /// asphalt edge's height off the plane, and with the verge's taper to
    /// the pit lane where it joins the lap (APE-347), and with the banked
    /// asphalt's width laid along the bank (APE-366).
    #[test]
    fn procedural_far_land_meshes_are_unchanged() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let (file, want) = ("tracks/zandvoort.toml", [0xd856_8b63_c605_8405u64, 0xd468_8122_eac8_66c8, 0xeec7_f111_2066_7137]);
        let track = apex_track::Track::load(&data, file).unwrap();
        let mut scenery = apex_track::Scenery::load(&data, file, &track).unwrap();
        // The procedural far land, also once a measured one is added.
        scenery.far = None;
        let h = Horizon::build(&track, &scenery);
        let got = [digest(&far_land(&h, track.terrain(), Season { day: 172.0 })), digest(&far_land(&h, track.terrain(), Season { day: 15.0 })), digest(&ground_caster(&track, &h))];
        assert_eq!(got, want, "{file}: the procedural far land's meshes changed");
    }
}
