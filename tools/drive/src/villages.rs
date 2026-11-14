//! The measured far land's villages and roads (APE-154): the buildings
//! OpenStreetMap maps there as blocks, and the major roads as dark ribbons
//! on the ground, from `apex_track::far` (`FarLand::buildings`, `roads`).
//!
//! Both come in the far land's two levels of detail and its patches
//! ([`crate::horizon`]): the ground near a patch is its every sample, far
//! every [`MEASURED_COARSE`]th, so what stands on it follows the surface of
//! its own level, batched with that patch's ground (the same patch and
//! range: they switch together).
//!
//! - **Buildings:** a block over each footprint's rectangle, its foot a
//!   little under the ground's lowest corner, its top the roof height over
//!   the ground's mean; a house (under [`HOUSE`]) with a pitched roof along
//!   its length, larger ones flat. Brick, render or flint walls and tile or
//!   slate roofs by a hash of the building; sheds, barns and works grey.
//!   Far, plain blocks, the smallest left out. No shadow (like the rest of
//!   the far land), none where the far land is not drawn (the track's own
//!   ground).
//! - **Roads:** a ribbon as wide as the carriageway, cut by the ground's
//!   triangles at its level (the 20 m samples' near, every fourth's far),
//!   each piece lying on its triangle's plane [`ROAD_LIFT`] over it: it
//!   follows the ground exactly, through the creases of a motorway's
//!   cutting as on the flat, and each piece goes into the patch it lies in.
//!   Shaded as the ground is (`Look::Land`: grass detail about a dark
//!   asphalt colour, the haze and the weather alike).

use crate::horizon::{MEASURED_COARSE, MEASURED_PATCH};
use crate::scenery::{Batches, Look, Range, push, rand};
use apex_core::math::Vec3;
use apex_render::mesh::Mesh;
use apex_track::far::{FarBuilding, Road};
use apex_track::horizon::{Horizon, Measured};

/// Roads are lifted this far over the ground of their level of detail,
/// near and far [m].
pub const ROAD_LIFT: [f64; 2] = [0.15, 0.4];
/// A building's foot goes this far under its lowest corner's ground [m].
const FOOT: f64 = 0.6;
/// Buildings with less floor than this [m^2] get a pitched roof; far,
/// those with less than [`FAR_MIN`] are left out.
const HOUSE: f64 = 300.0;
const FAR_MIN: f64 = 40.0;

/// A level of detail of the measured ground: its range, and every `step`
/// samples.
#[derive(Clone, Copy)]
struct Level {
    range: Range,
    step: usize,
}

const LEVELS: [Level; 2] = [Level { range: Range::LandNear, step: 1 }, Level { range: Range::LandFar, step: MEASURED_COARSE }];

/// The far land's patch holding sample coordinate `f` along an axis of `n`
/// samples: its first and last sample.
fn patch_of(f: f64, n: usize) -> (usize, usize) {
    let last_start = ((n - 2) / MEASURED_PATCH) * MEASURED_PATCH;
    let start = ((f.max(0.0) / MEASURED_PATCH as f64).floor() as usize * MEASURED_PATCH).min(last_start);
    (start, (start + MEASURED_PATCH).min(n - 1))
}

/// The lattice cell of a level holding `f` within the patch (`start`,
/// `end`): its lower and upper sample (every `step` from `start`, `end`
/// always in).
fn cell_of(f: f64, (start, end): (usize, usize), step: usize) -> (usize, usize) {
    let k = ((f - start as f64) / step as f64).floor().max(0.0) as usize;
    let last = (end - 1 - start) / step;
    let lo = start + k.min(last) * step;
    (lo, (lo + step).min(end))
}

/// Where things on the measured ground are batched and how high it is.
struct Ground<'a> {
    h: &'a Horizon,
    m: &'a Measured,
}

impl Ground<'_> {
    /// The sample coordinates of (x, y).
    fn frac(&self, x: f64, y: f64) -> (f64, f64) {
        let l = &self.m.land;
        ((x - l.origin[0]) / l.cell, (y - l.origin[1]) / l.cell)
    }

    /// The patch holding (x, y): its samples' ranges, and the point its
    /// ground is batched at (as `horizon::measured_patch` has it).
    fn patch(&self, x: f64, y: f64) -> ((usize, usize), (usize, usize), Vec3) {
        let l = &self.m.land;
        let (fx, fy) = self.frac(x, y);
        let (pi, pj) = (patch_of(fx, l.cols), patch_of(fy, l.rows));
        let (p0, p1) = (l.position(pi.0, pj.0), l.position(pi.1, pj.1));
        (pi, pj, Vec3::new(0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.0))
    }

    /// The ground as `level` draws it at (x, y): the far land's height at
    /// the lattice's vertices, and between them its triangles (each cell
    /// split from its (0, 0) to its (1, 1) corner).
    fn height(&self, level: Level, x: f64, y: f64) -> f64 {
        if level.step == 1 {
            return self.h.height(x, y);
        }
        let l = &self.m.land;
        let (fx, fy) = self.frac(x, y);
        let (pi, pj, _) = self.patch(x, y);
        let ((i0, i1), (j0, j1)) = (cell_of(fx, pi, level.step), cell_of(fy, pj, level.step));
        let z = |i: usize, j: usize| {
            let p = l.position(i, j);
            self.h.height(p[0], p[1])
        };
        let u = ((fx - i0 as f64) / (i1 - i0) as f64).clamp(0.0, 1.0);
        let v = ((fy - j0 as f64) / (j1 - j0) as f64).clamp(0.0, 1.0);
        let (z00, z10, z11, z01) = (z(i0, j0), z(i1, j0), z(i1, j1), z(i0, j1));
        if u >= v { z00 + (z10 - z00) * u + (z11 - z10) * v } else { z00 + (z11 - z01) * u + (z01 - z00) * v }
    }

}

/// The measured ground as drawn at (x, y), near (every sample) or `far`
/// (every [`MEASURED_COARSE`]th).
#[cfg(test)]
pub(crate) fn drawn_ground(h: &Horizon, m: &Measured, far: bool, x: f64, y: f64) -> f64 {
    Ground { h, m }.height(LEVELS[usize::from(far)], x, y)
}

/// The villages and roads of measured far land `m`, into its patches.
pub(crate) fn villages(b: &mut Batches, h: &Horizon, m: &Measured) {
    let g = Ground { h, m };
    for level in LEVELS {
        for r in &m.land.roads {
            road(b, &g, level, r);
        }
        for (k, house) in m.land.buildings.iter().enumerate() {
            building(b, &g, level, house, k as u32);
        }
    }
}

/// The lattice lines of a level along an axis of `n` samples: every
/// `step`th sample and the last (the patches start on multiples of
/// [`MEASURED_PATCH`], themselves multiples of the step).
fn lattice_lines(n: usize, step: usize) -> Vec<usize> {
    let mut v: Vec<usize> = (0..n - 1).step_by(step).collect();
    v.push(n - 1);
    v
}

/// Whether (x, y) is on the far land's samples (the extent, edges in).
fn inside_extent(l: &apex_track::far::FarLand, x: f64, y: f64) -> bool {
    let e = l.extent();
    x >= e[0] - 1e-6 && x <= e[2] + 1e-6 && y >= e[1] - 1e-6 && y <= e[3] + 1e-6
}

/// The part of convex polygon `poly` where `f` >= 0 (Sutherland-Hodgman).
fn clip(poly: &[[f64; 2]], f: impl Fn([f64; 2]) -> f64) -> Vec<[f64; 2]> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        let (fa, fb) = (f(a), f(b));
        if fa >= 0.0 {
            out.push(a);
        }
        if (fa >= 0.0) != (fb >= 0.0) {
            let t = fa / (fa - fb);
            out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    }
    out
}

/// A road's ribbon at one level of detail: its quads, each split into
/// two triangles and cut by the ground's triangles at that level, every
/// piece lifted over the plane it lies on.
fn road(b: &mut Batches, g: &Ground, level: Level, r: &Road) {
    let l = &g.m.land;
    let mut pts = r.line.clone();
    pts.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 0.01);
    if pts.len() < 2 {
        return;
    }
    // The left of each segment, and at each point the mitre of the two
    // either side.
    let lefts: Vec<[f64; 2]> = pts
        .windows(2)
        .map(|s| {
            let (dx, dy) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
            let len = dx.hypot(dy).max(1e-9);
            [-dy / len, dx / len]
        })
        .collect();
    let half = 0.5 * r.width;
    let offset = |k: usize| -> [f64; 2] {
        let (a, c) = (lefts[k.saturating_sub(1)], lefts[k.min(lefts.len() - 1)]);
        let (mx, my) = (a[0] + c[0], a[1] + c[1]);
        let ml = mx.hypot(my);
        if ml < 1e-6 {
            return [c[0] * half, c[1] * half];
        }
        // 1 / cos of half the turn, at most 2.
        let scale = (2.0 / ml).min(2.0);
        [mx / ml * half * scale, my / ml * half * scale]
    };
    let side = |k: usize, s: f64| {
        let o = offset(k);
        [pts[k][0] + s * o[0], pts[k][1] + s * o[1]]
    };
    let lift = ROAD_LIFT[usize::from(level.step > 1)];
    let seed = (r.line[0][0] as i64 as u32).wrapping_mul(0x9E37_79B9) ^ (r.line[0][1] as i64 as u32);
    let shade = (0.9 + 0.2 * rand(seed, 3)) as f32;
    let color = [0.042 * shade, 0.042 * shade, 0.045 * shade];
    let (xs, ys) = (lattice_lines(l.cols, level.step), lattice_lines(l.rows, level.step));
    let x_of = |i: usize| l.origin[0] + i as f64 * l.cell;
    let y_of = |j: usize| l.origin[1] + j as f64 * l.cell;
    // The lattice lines' indices round [lo, hi] [m].
    let span = |lines: &[usize], o: f64, lo: f64, hi: f64| {
        let a = lines.partition_point(|&k| o + k as f64 * l.cell <= lo).saturating_sub(1);
        let b = lines.partition_point(|&k| o + (k as f64) * l.cell < hi).min(lines.len() - 1);
        (a, b.max(a + 1).min(lines.len() - 1))
    };
    let mut patches: std::collections::BTreeMap<(usize, usize), (Vec3, Mesh)> = std::collections::BTreeMap::new();
    for k in 0..pts.len() - 1 {
        let (r0, l0, r1, l1) = (side(k, -1.0), side(k, 1.0), side(k + 1, -1.0), side(k + 1, 1.0));
        // Counter-clockwise from above.
        for tri in [[r0, r1, l1], [r0, l1, l0]] {
            let (lo, hi) = tri.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]));
            let (ia, ib) = span(&xs, l.origin[0], lo[0], hi[0]);
            let (ja, jb) = span(&ys, l.origin[1], lo[1], hi[1]);
            for jc in ja..jb {
                for ic in ia..ib {
                    let (x0, x1, y0, y1) = (x_of(xs[ic]), x_of(xs[ic + 1]), y_of(ys[jc]), y_of(ys[jc + 1]));
                    // Only cells wholly on the far land (one reaching into
                    // the track's own ground has corners moved onto its edge).
                    if ![(x0, y0), (x1, y0), (x1, y1), (x0, y1)].iter().all(|&(x, y)| g.h.covers(x, y) || !inside_extent(l, x, y)) {
                        continue;
                    }
                    let mut cell = clip(&tri, |p| p[0] - x0);
                    cell = clip(&cell, |p| x1 - p[0]);
                    cell = clip(&cell, |p| p[1] - y0);
                    cell = clip(&cell, |p| y1 - p[1]);
                    if cell.len() < 3 {
                        continue;
                    }
                    // The cell's two triangles, split from (x0, y0) to (x1, y1).
                    let diag = |p: [f64; 2]| (p[0] - x0) / (x1 - x0) - (p[1] - y0) / (y1 - y0);
                    let corner = |x: f64, y: f64| Vec3::new(x, y, g.height(level, x, y));
                    let (c00, c10, c11, c01) = (corner(x0, y0), corner(x1, y0), corner(x1, y1), corner(x0, y1));
                    for (piece, normal) in [
                        (clip(&cell, diag), (c10 - c00).cross(c11 - c00)),
                        (clip(&cell, |p| -diag(p)), (c11 - c00).cross(c01 - c00)),
                    ] {
                        if piece.len() < 3 {
                            continue;
                        }
                        let n = piece.len() as f64;
                        let mid = [piece.iter().map(|p| p[0]).sum::<f64>() / n, piece.iter().map(|p| p[1]).sum::<f64>() / n];
                        if !g.h.covers(mid[0], mid[1]) {
                            continue;
                        }
                        let normal = normal.try_normalize().unwrap_or(Vec3::Z);
                        let (pi, pj, at) = g.patch(mid[0], mid[1]);
                        let (_, mesh) = patches.entry((pi.0, pj.0)).or_insert_with(|| (at, Mesh::new()));
                        let base = mesh.vertices.len() as u32;
                        for p in &piece {
                            push(mesh, Vec3::new(p[0], p[1], g.height(level, p[0], p[1]) + lift), normal, color);
                        }
                        for t in 1..piece.len() as u32 - 1 {
                            mesh.indices.extend([base, base + t, base + t + 1]);
                        }
                    }
                }
            }
        }
    }
    for (_, (at, mesh)) in patches {
        b.add(Look::Land, level.range, at, &mesh);
    }
}

/// Wall and roof colours for a building.
fn building_colors(house: &FarBuilding, seed: u32) -> ([f32; 3], [f32; 3]) {
    let floor = 4.0 * house.half[0] * house.half[1];
    let v = (0.85 + 0.3 * rand(seed, 1)) as f32;
    let (wall, roof): ([f32; 3], [f32; 3]) = if floor >= HOUSE {
        // Barns, sheds and works: cladding and sheet roofs.
        let grey = [[0.26, 0.27, 0.26], [0.2, 0.22, 0.2], [0.3, 0.29, 0.26]][(rand(seed, 2) * 3.0) as usize % 3];
        (grey, [0.17, 0.18, 0.18])
    } else {
        let walls = [[0.19, 0.085, 0.055], [0.15, 0.07, 0.05], [0.42, 0.39, 0.33], [0.24, 0.22, 0.19]];
        let roofs = [[0.15, 0.065, 0.045], [0.07, 0.07, 0.08], [0.12, 0.06, 0.045]];
        (walls[(rand(seed, 2) * 4.0) as usize % 4], roofs[(rand(seed, 3) * 3.0) as usize % 3])
    };
    (wall.map(|c| c * v), roof.map(|c| c * v))
}

/// A building's block at one level of detail.
fn building(b: &mut Batches, g: &Ground, level: Level, house: &FarBuilding, k: u32) {
    let floor = 4.0 * house.half[0] * house.half[1];
    if level.step > 1 && floor < FAR_MIN {
        return;
    }
    let (u, v) = ([house.angle.cos(), house.angle.sin()], [-house.angle.sin(), house.angle.cos()]);
    let c = house.centre;
    let at = |s: f64, t: f64| [c[0] + s * house.half[0] * u[0] + t * house.half[1] * v[0], c[1] + s * house.half[0] * u[1] + t * house.half[1] * v[1]];
    // Corners counter-clockwise from above.
    let corners = [at(-1.0, -1.0), at(1.0, -1.0), at(1.0, 1.0), at(-1.0, 1.0)];
    // On the far land, a cell of its level clear of the track's own ground
    // (whose edge the cells reaching into it are pulled onto).
    let d = level.step as f64 * g.m.land.cell;
    if !corners.iter().chain([&c]).all(|p| [(-d, -d), (d, -d), (d, d), (-d, d), (0.0, 0.0)].iter().all(|o| g.h.covers(p[0] + o.0, p[1] + o.1))) {
        return;
    }
    let ground = corners.map(|p| g.height(level, p[0], p[1]));
    let (lowest, highest) = ground.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &z| (lo.min(z), hi.max(z)));
    let foot = lowest - FOOT;
    // The roof over the ground's mean, and on a steep slope (or where the
    // far land sinks at its edge) at least half the height over its top.
    let top = (ground.iter().sum::<f64>() / 4.0 + house.height).max(highest + 0.5 * house.height);
    let seed = k.wrapping_mul(0x2545_F491) ^ (house.centre[0].to_bits() as u32);
    let (wall, roof) = building_colors(house, seed);
    let pitched = level.step == 1 && floor < HOUSE && house.height > 4.0;
    // Eaves: a 35-degree roof over the width, at most half the height;
    // over the ground's top.
    let eaves = if pitched {
        top - (0.7 * house.half[1]).min(0.5 * house.height)
    } else if level.step > 1 && floor < HOUSE {
        top - 0.2 * house.height
    } else {
        top
    };
    let eaves = eaves.max(highest + 0.3 * house.height).min(top);
    let mut m = Mesh::new();
    let p3 = |p: [f64; 2], z: f64| Vec3::new(p[0], p[1], z);
    let quad = |m: &mut Mesh, q: [Vec3; 4], n: Vec3, color: [f32; 3]| {
        let base = m.vertices.len() as u32;
        for p in q {
            push(m, p, n, color);
        }
        m.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    };
    // The walls, outward (corner e to e + 1, counter-clockwise).
    for e in 0..4 {
        let (p, q) = (corners[e], corners[(e + 1) % 4]);
        let out = Vec3::new(q[1] - p[1], -(q[0] - p[0]), 0.0).try_normalize().unwrap_or(Vec3::X);
        quad(&mut m, [p3(p, foot), p3(q, foot), p3(q, eaves), p3(p, eaves)], out, wall);
    }
    if pitched {
        // The ridge along the length; gable ends at -u and +u.
        let ridge = [at(-1.0, 0.0), at(1.0, 0.0)];
        for (e, end) in [(3usize, 0usize), (1, 1)] {
            // Gable triangle over wall e (corner e to e + 1).
            let (p, q) = (corners[e], corners[(e + 1) % 4]);
            let out = Vec3::new(q[1] - p[1], -(q[0] - p[0]), 0.0).try_normalize().unwrap_or(Vec3::X);
            let base = m.vertices.len() as u32;
            for x in [p3(p, eaves), p3(q, eaves), p3(ridge[end], top)] {
                push(&mut m, x, out, wall);
            }
            m.indices.extend([base, base + 1, base + 2]);
        }
        // The slopes: south side (corners 0, 1) and north (2, 3).
        let rise = top - eaves;
        for (a, z, side) in [(0usize, 1usize, -1.0), (2, 3, 1.0)] {
            let n = (Vec3::new(v[0], v[1], 0.0) * (side * rise) + Vec3::Z * house.half[1]).try_normalize().unwrap_or(Vec3::Z);
            let (r0, r1) = if side < 0.0 { (ridge[1], ridge[0]) } else { (ridge[0], ridge[1]) };
            quad(&mut m, [p3(corners[a], eaves), p3(corners[z], eaves), p3(r0, top), p3(r1, top)], n, roof);
        }
    } else {
        quad(&mut m, corners.map(|p| p3(p, eaves)), Vec3::Z, roof);
    }
    let (_, _, patch) = g.patch(c[0], c[1]);
    b.add(Look::Village, level.range, patch, &m);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::Season;
    use apex_render::StaticMesh;
    use std::path::Path;

    fn horizon(id: &str) -> Horizon {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = apex_track::TrackLibrary::load(&data).unwrap();
        let file = &lib.get(id).unwrap().file;
        let track = apex_track::Track::load(&data, file).unwrap();
        let scenery = apex_track::Scenery::load(&data, file, &track).unwrap();
        Horizon::build(&track, &scenery)
    }

    /// Track-frame positions of a mesh's triangles.
    fn triangles(m: &StaticMesh) -> Vec<[Vec3; 3]> {
        let at = |k: u32| {
            let p = m.vertices[k as usize].position;
            Vec3::new(m.origin.x + f64::from(p[0]), m.origin.y + f64::from(p[1]), f64::from(p[2]))
        };
        m.indices.chunks_exact(3).map(|t| [at(t[0]), at(t[1]), at(t[2])]).collect()
    }

    /// On every measured far land (APE-154, APE-155): each building, at
    /// both levels of detail, stands on the ground of its level, its foot
    /// under the ground at every corner and its top over it; each road's
    /// ribbon lies its lift over the ground of its level everywhere on it
    /// (its triangles' corners, the middles of their edges and their
    /// middles).
    #[test]
    fn villages_and_roads_lie_on_the_far_land() {
        for id in ["brands_hatch_gp", "cadwell_park", "oulton_park_island", "snetterton_300"] {
            let h = horizon(id);
            let m = h.measured.as_ref().unwrap_or_else(|| panic!("{id}: no measured far land"));
            let g = Ground { h: &h, m };
            assert!(m.land.buildings.len() > 300 && m.land.roads.len() > 20, "{id}: {:?}", m.land);
            for level in LEVELS {
                let far = usize::from(level.step > 1);
                let batches = || Batches::new(MEASURED_PATCH as f64 * m.land.cell, Season::default());
                let mut drawn = 0;
                for (k, house) in m.land.buildings.iter().enumerate().step_by(5) {
                    let mut b = batches();
                    building(&mut b, &g, level, house, k as u32);
                    let meshes = b.into_static();
                    let Some(mesh) = meshes.first() else { continue };
                    assert!(!mesh.cast_shadows && meshes.len() == 1);
                    drawn += 1;
                    let zs: Vec<f64> = triangles(mesh).iter().flatten().map(|p| p.z).collect();
                    let (lo, hi) = zs.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &z| (lo.min(z), hi.max(z)));
                    let (u, v) = ([house.angle.cos(), house.angle.sin()], [-house.angle.sin(), house.angle.cos()]);
                    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(s, t)| {
                        let (x, y) = (house.centre[0] + s * house.half[0] * u[0] + t * house.half[1] * v[0], house.centre[1] + s * house.half[0] * u[1] + t * house.half[1] * v[1]);
                        g.height(level, x, y)
                    });
                    let top = corners.iter().copied().fold(f64::MIN, f64::max);
                    for c in corners {
                        assert!(lo <= c - FOOT + 1e-3, "{id}: building {k} floats: foot {lo:.2}, ground {c:.2}");
                    }
                    assert!(hi > top + 0.5 && hi < top + 41.0, "{id}: building {k} top {hi:.2}, ground up to {top:.2}: {house:?} {corners:?}");
                }
                assert!(drawn > 50, "{id}: {drawn} buildings drawn");
                let lift = ROAD_LIFT[far];
                let (mut pieces, mut checked) = (0, 0);
                for r in &m.land.roads {
                    let mut b = batches();
                    road(&mut b, &g, level, r);
                    for mesh in b.into_static() {
                        pieces += 1;
                        assert!(!mesh.cast_shadows);
                        for t in triangles(&mesh) {
                            let mid = |a: Vec3, b: Vec3| (a + b) * 0.5;
                            // Where the far land is drawn (inside the track's
                            // own ground it is not).
                            for q in [t[0], t[1], t[2], mid(t[0], t[1]), mid(t[1], t[2]), mid(t[2], t[0]), (t[0] + t[1] + t[2]) * (1.0 / 3.0)] {
                                if h.covers(q.x, q.y) {
                                    let over = q.z - g.height(level, q.x, q.y);
                                    assert!((over - lift).abs() < 0.01, "{id}: road {over:.3} m over the ground at ({:.0}, {:.0})", q.x, q.y);
                                    checked += 1;
                                }
                            }
                        }
                    }
                }
                eprintln!("{id} level {}: {drawn} buildings of {} tried, {pieces} road pieces, {checked} points on them", level.step, m.land.buildings.len().div_ceil(5));
                assert!(pieces > 20, "{id}: {pieces} road pieces");
            }
        }
    }

    /// The far level's ground as [`Ground::height`] has it is the far
    /// patches' own triangles (Brands Hatch: the middles of the far
    /// ground's triangles away from the track's ground).
    #[test]
    fn the_far_ground_is_the_far_patches() {
        let h = horizon("brands_hatch_gp");
        let m = h.measured.as_ref().unwrap();
        let season = Season { day: 172.0 };
        let land = Look::Land.material(season);
        let mut checked = 0;
        for mesh in crate::horizon::far_land(&h, season).iter().filter(|s| s.material == land && s.draw_range[0] > 0.0) {
            for t in triangles(mesh) {
                // Ground triangles: their corners on the far land's
                // samples (not skirts, not roads, which lie between
                // them), off the track's ground.
                let on_sample = |p: &Vec3| {
                    let (fx, fy) = ((p.x - m.land.origin[0]) / m.land.cell, (p.y - m.land.origin[1]) / m.land.cell);
                    (fx - fx.round()).abs() < 1e-3 && (fy - fy.round()).abs() < 1e-3
                };
                if !t.iter().all(|p| (p.z - h.height(p.x, p.y)).abs() < 0.02 && h.covers(p.x, p.y) && on_sample(p)) {
                    continue;
                }
                let c = (t[0] + t[1] + t[2]) * (1.0 / 3.0);
                let z = drawn_ground(&h, m, true, c.x, c.y);
                assert!((z - c.z).abs() < 0.02, "({:.0}, {:.0}): the far ground {z:.3}, its triangle {:.3}", c.x, c.y, c.z);
                checked += 1;
            }
        }
        assert!(checked > 10_000, "{checked}");
    }

    #[test]
    fn patches_and_cells() {
        // 600 samples: patches from 0, 48, .. 576 to 599.
        assert_eq!(patch_of(0.0, 600), (0, 48));
        assert_eq!(patch_of(47.9, 600), (0, 48));
        assert_eq!(patch_of(48.0, 600), (48, 96));
        assert_eq!(patch_of(599.0, 600), (576, 599));
        assert_eq!(patch_of(-3.0, 600), (0, 48));
        // 605: the last from 576 to 604.
        assert_eq!(patch_of(603.5, 605), (576, 604));
        assert_eq!(cell_of(5.0, (0, 48), 4), (4, 8));
        assert_eq!(cell_of(47.5, (0, 48), 4), (44, 48));
        assert_eq!(cell_of(598.0, (576, 599), 4), (596, 599));
        assert_eq!(cell_of(10.2, (0, 48), 1), (10, 11));
    }
}
