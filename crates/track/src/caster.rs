use apex_core::fmath::PortableMath;
use crate::Track;
use crate::horizon::Horizon;
use apex_core::math::Vec3;

pub const COARSE: usize = 2;
pub const TILE: usize = 32;
pub const BEYOND: f64 = 600.0;
pub const MARGIN: f64 = 0.15;
pub const FAR_DROP: f64 = 1.0;
pub const LEVEL: f64 = 0.035;

#[derive(Debug, Clone)]
pub struct CasterTile {
    pub origin: Vec3,
    pub positions: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

struct Ground<'a> {
    track: Option<crate::Lattice>,
    horizon: &'a Horizon,
}

impl Ground<'_> {
    fn at(&self, x: f64, y: f64, track_node: Option<usize>) -> f64 {
        let own = match (&self.track, track_node) {
            (Some(l), Some(k)) => l.z[k],
            _ => self.horizon.plane_level() - 0.05,
        };
        if self.horizon.covers(x, y) { own.max(self.horizon.height(x, y) - FAR_DROP) } else { own }
    }
}

pub fn ground_caster(track: &Track, horizon: &Horizon) -> Vec<CasterTile> {
    let lattice = track.terrain_render_lattice();
    let (origin, step) = match &lattice {
        Some(l) => (l.origin, l.step),
        None => ((horizon.core[0], horizon.core[1]), 4.0),
    };
    let lo = [horizon.core[0] - BEYOND, horizon.core[1] - BEYOND];
    let hi = [horizon.core[2] + BEYOND, horizon.core[3] + BEYOND];
    let unit = (COARSE * TILE) as f64 * step;
    let first = [((lo[0] - origin.0) / unit).floor() as i64, ((lo[1] - origin.1) / unit).floor() as i64];
    let tiles = [((hi[0] - origin.0) / unit).ceil() as i64 - first[0], ((hi[1] - origin.1) / unit).ceil() as i64 - first[1]];
    let fine = [tiles[0] as usize * COARSE * TILE + 1, tiles[1] as usize * COARSE * TILE + 1];
    let start = [first[0] * (COARSE * TILE) as i64, first[1] * (COARSE * TILE) as i64];
    let ground = Ground { track: lattice, horizon };
    let pos = |i: usize, j: usize| (origin.0 + (start[0] + i as i64) as f64 * step, origin.1 + (start[1] + j as i64) as f64 * step);
    let mut z = vec![0.0; fine[0] * fine[1]];
    for j in 0..fine[1] {
        for i in 0..fine[0] {
            let (x, y) = pos(i, j);
            let node = ground.track.as_ref().and_then(|l| {
                let (li, lj) = (start[0] + i as i64, start[1] + j as i64);
                (li >= 0 && lj >= 0 && (li as usize) < l.cols && (lj as usize) < l.rows).then(|| lj as usize * l.cols + li as usize)
            });
            z[j * fine[0] + i] = ground.at(x, y, node);
        }
    }
    let g = |i: usize, j: usize| z[j * fine[0] + i];
    let n = [(fine[0] - 1) / COARSE + 1, (fine[1] - 1) / COARSE + 1];
    let mut sag = vec![0.0f64; n[0] * n[1]];
    for cj in 0..n[1] - 1 {
        for ci in 0..n[0] - 1 {
            let (i0, j0) = (ci * COARSE, cj * COARSE);
            let c = [g(i0, j0), g(i0 + COARSE, j0), g(i0 + COARSE, j0 + COARSE), g(i0, j0 + COARSE)];
            let mut worst = 0.0f64;
            for dj in 0..=COARSE {
                for di in 0..=COARSE {
                    let (u, v) = (di as f64 / COARSE as f64, dj as f64 / COARSE as f64);
                    let plane = if u >= v { c[0] + (c[1] - c[0]) * u + (c[2] - c[1]) * v } else { c[0] + (c[2] - c[3]) * u + (c[3] - c[0]) * v };
                    worst = worst.max(plane - g(i0 + di, j0 + dj));
                }
            }
            for (a, b) in [(ci, cj), (ci + 1, cj), (ci + 1, cj + 1), (ci, cj + 1)] {
                let s = &mut sag[b * n[0] + a];
                *s = s.max(worst);
            }
        }
    }
    let vertex = |ci: usize, cj: usize| {
        let (x, y) = pos(ci * COARSE, cj * COARSE);
        Vec3::new(x, y, g(ci * COARSE, cj * COARSE) - sag[cj * n[0] + ci] - MARGIN)
    };
    let steep = LEVEL.pcos();
    let mut out = Vec::new();
    for tj in 0..tiles[1] as usize {
        for ti in 0..tiles[0] as usize {
            let (x0, y0) = pos(ti * TILE * COARSE, tj * TILE * COARSE);
            let origin = Vec3::new(x0, y0, 0.0);
            let mut tile = CasterTile { origin, positions: Vec::new(), indices: Vec::new() };
            let mut index = vec![u32::MAX; (TILE + 1) * (TILE + 1)];
            for j in 0..TILE {
                for i in 0..TILE {
                    let (ci, cj) = (ti * TILE + i, tj * TILE + j);
                    let corners = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(a, b)| (i + a, j + b, vertex(ci + a, cj + b)));
                    for tri in [[0, 1, 2], [0, 2, 3]] {
                        let [a, b, c] = tri.map(|k| corners[k].2);
                        let normal = (b - a).cross(c - a).try_normalize().unwrap_or(Vec3::Z);
                        if normal.z >= steep {
                            continue;
                        }
                        for k in tri {
                            let (vi, vj, p) = corners[k];
                            let slot = &mut index[vj * (TILE + 1) + vi];
                            if *slot == u32::MAX {
                                *slot = tile.positions.len() as u32;
                                let r = p - origin;
                                tile.positions.push([r.x as f32, r.y as f32, r.z as f32]);
                            }
                            tile.indices.push(*slot);
                        }
                    }
                }
            }
            if !tile.indices.is_empty() {
                out.push(tile);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Scenery, TrackLibrary};
    use std::path::Path;

    struct CasterSurface {
        triangles: Vec<[Vec3; 3]>,
        lo: [f64; 2],
        n: [usize; 2],
        bins: Vec<Vec<u32>>,
    }

    impl CasterSurface {
        const BIN: f64 = 16.0;
        const SLACK: f64 = 1e-3;

        fn new(tiles: &[CasterTile]) -> Self {
            let triangles: Vec<[Vec3; 3]> = tiles
                .iter()
                .flat_map(|t| {
                    t.indices.as_chunks::<3>().0.iter().map(|tri| {
                        tri.map(|k| {
                            let q = t.positions[k as usize];
                            t.origin + Vec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
                        })
                    })
                })
                .collect();
            let bounds = |p: &[Vec3; 3]| {
                let (x, y) = (p.map(|q| q.x), p.map(|q| q.y));
                let min = |a: [f64; 3]| a[0].min(a[1]).min(a[2]) - Self::SLACK;
                let max = |a: [f64; 3]| a[0].max(a[1]).max(a[2]) + Self::SLACK;
                [min(x), min(y), max(x), max(y)]
            };
            let all = triangles.iter().map(bounds).fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |r, b| [r[0].min(b[0]), r[1].min(b[1]), r[2].max(b[2]), r[3].max(b[3])]);
            let lo = [all[0], all[1]];
            let n = [((all[2] - lo[0]) / Self::BIN) as usize + 1, ((all[3] - lo[1]) / Self::BIN) as usize + 1];
            let mut bins = vec![Vec::new(); n[0] * n[1]];
            for (k, p) in triangles.iter().enumerate() {
                let b = bounds(p);
                let bin = |v: f64, lo: f64| ((v - lo) / Self::BIN) as usize;
                for j in bin(b[1], lo[1])..=bin(b[3], lo[1]) {
                    for i in bin(b[0], lo[0])..=bin(b[2], lo[0]) {
                        bins[j * n[0] + i].push(k as u32);
                    }
                }
            }
            Self { triangles, lo, n, bins }
        }

        fn height(&self, x: f64, y: f64) -> Option<f64> {
            let (fx, fy) = ((x - self.lo[0]) / Self::BIN, (y - self.lo[1]) / Self::BIN);
            if fx < 0.0 || fy < 0.0 || fx as usize >= self.n[0] || fy as usize >= self.n[1] {
                return None;
            }
            for &k in &self.bins[fy as usize * self.n[0] + fx as usize] {
                let p = &self.triangles[k as usize];
                let d = (p[1].x - p[0].x) * (p[2].y - p[0].y) - (p[2].x - p[0].x) * (p[1].y - p[0].y);
                let u = ((x - p[0].x) * (p[2].y - p[0].y) - (p[2].x - p[0].x) * (y - p[0].y)) / d;
                let v = ((p[1].x - p[0].x) * (y - p[0].y) - (x - p[0].x) * (p[1].y - p[0].y)) / d;
                if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                    return Some(p[0].z + u * (p[1].z - p[0].z) + v * (p[2].z - p[0].z));
                }
            }
            None
        }
    }

    fn library_track(id: &str) -> (Track, Horizon) {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = TrackLibrary::load(&data).unwrap();
        let file = &lib.get(id).unwrap().file;
        let track = Track::load(&data, file).unwrap();
        let scenery = Scenery::load(&data, file, &track).unwrap();
        let horizon = Horizon::build(&track, &scenery);
        (track, horizon)
    }

    #[test]
    fn the_caster_lies_just_under_the_ground() {
        let (track, horizon) = library_track("zandvoort");
        let tiles = ground_caster(&track, &horizon);
        let surface = CasterSurface::new(&tiles);
        let l = track.terrain_render_lattice().unwrap();
        let (mut checked, mut gap) = (0usize, 0.0f64);
        for j in (0..l.rows - 1).step_by(3) {
            for i in (0..l.cols - 1).step_by(3) {
                let (x, y) = (l.origin.0 + i as f64 * l.step, l.origin.1 + j as f64 * l.step);
                if horizon.covers(x, y) || horizon.covers(x + l.step, y + l.step) {
                    continue;
                }
                let mid = 0.5 * (l.z[j * l.cols + i] + l.z[(j + 1) * l.cols + i + 1]);
                for (px, py, ground) in [(x, y, l.z[j * l.cols + i]), (x + 0.5 * l.step, y + 0.5 * l.step, mid)] {
                    let Some(c) = surface.height(px, py) else { continue };
                    assert!(c <= ground - MARGIN + 1e-3, "caster {c:.3} above the ground {ground:.3} at ({px:.0}, {py:.0})");
                    checked += 1;
                    gap += ground - c;
                }
            }
        }
        let mean = gap / checked as f64;
        assert!(checked > 5000, "{checked}");
        assert!(mean < 0.8, "the caster is {mean:.2} m under the ground on average");
        let far = tiles.iter().any(|t| t.origin.x > horizon.core[2] + 100.0 || t.origin.x < horizon.core[0] - 300.0);
        assert!(far, "no tile over the far land");
        let triangles: usize = tiles.iter().map(|t| t.indices.len() / 3).sum();
        eprintln!("{} tiles, {triangles} triangles, {checked} points {mean:.3} m under the ground", tiles.len());
    }

    #[test]
    fn the_caster_follows_the_far_land() {
        let id = "zandvoort";
        let (track, horizon) = library_track(id);
        let tiles = ground_caster(&track, &horizon);
        let surface = CasterSurface::new(&tiles);
        let c = horizon.core;
        let (mut checked, mut gap, mut worst) = (0usize, 0.0f64, 0.0f64);
        for k in 0..20_000u64 {
            let (u, v) = (crate::scenery::unit(crate::scenery::hash2(k, 1)), crate::scenery::unit(crate::scenery::hash2(k, 2)));
            let (x, y) = (c[0] - BEYOND + u * (c[2] - c[0] + 2.0 * BEYOND), c[1] - BEYOND + v * (c[3] - c[1] + 2.0 * BEYOND));
            if x > c[0] && x < c[2] && y > c[1] && y < c[3] {
                continue;
            }
            let Some(z) = surface.height(x, y) else { continue };
            let ground = horizon.height(x, y);
            assert!(z <= ground - MARGIN + 1e-3, "{id}: caster {z:.3} above the far land {ground:.3} at ({x:.0}, {y:.0})");
            checked += 1;
            gap += ground - z;
            worst = worst.max(ground - z);
        }
        let mean = gap / checked.max(1) as f64;
        eprintln!("{id}: {checked} points, the caster {mean:.2} m under the far land on average, {worst:.2} m at most");
        assert!(checked > 5000 && mean < 1.5 && worst < 2.5, "{id}: {checked} points, {mean:.2} m under on average, {worst:.2} m at most");
    }

    #[test]
    fn every_triangle_kept_can_cast() {
        let (track, horizon) = library_track("zandvoort");
        let tiles = ground_caster(&track, &horizon);
        for t in &tiles {
            for tri in t.indices.as_chunks::<3>().0 {
                let p = [tri[0], tri[1], tri[2]].map(|k| {
                    let q = t.positions[k as usize];
                    Vec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
                });
                let n = (p[1] - p[0]).cross(p[2] - p[0]).try_normalize().unwrap();
                assert!(n.z > 0.0 && n.z < LEVEL.pcos(), "{n:?}");
            }
        }
    }
}
