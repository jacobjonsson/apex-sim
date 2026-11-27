use crate::{Lattice, Material, RENDER_TERRAIN_CELL, RenderVertex, TERRAIN_COLOR, TERRAIN_UNDER_TRACK, Track};
use apex_core::math::Vec3;
use std::collections::HashMap;

pub(crate) const RENDER_TERRAIN_TOLERANCE: f64 = 0.16;
pub(crate) const RENDER_TERRAIN_DEPTH: usize = 3;
pub(crate) const GROUND_REACH: f64 = 40.0;
const RAISED: f64 = 1e-4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Rect {
    u0: usize,
    v0: usize,
    u1: usize,
    v1: usize,
}

impl Rect {
    fn corners(self) -> [(usize, usize); 4] {
        [(self.u0, self.v0), (self.u1, self.v0), (self.u1, self.v1), (self.u0, self.v1)]
    }

    fn quarter(self, q: usize) -> Rect {
        let (hu, hv) = ((self.u1 - self.u0) / 2, (self.v1 - self.v0) / 2);
        let (u0, v0) = (self.u0 + hu * (q % 2), self.v0 + hv * (q / 2));
        Rect { u0, v0, u1: u0 + hu, v1: v0 + hv }
    }

    fn quarter_of(self, cu: usize, cv: usize) -> usize {
        let (hu, hv) = ((self.u1 - self.u0) / 2, (self.v1 - self.v0) / 2);
        usize::from(cu >= self.u0 + hu) + 2 * usize::from(cv >= self.v0 + hv)
    }
}

const TEST_POINTS: [(f64, f64); 21] = [
    (2.0 / 3.0, 1.0 / 3.0),
    (1.0 / 3.0, 1.0 / 6.0),
    (5.0 / 6.0, 1.0 / 6.0),
    (5.0 / 6.0, 2.0 / 3.0),
    (1.0 / 3.0, 2.0 / 3.0),
    (1.0 / 6.0, 1.0 / 3.0),
    (1.0 / 6.0, 5.0 / 6.0),
    (2.0 / 3.0, 5.0 / 6.0),
    (0.25, 0.0),
    (0.5, 0.0),
    (0.75, 0.0),
    (0.25, 1.0),
    (0.5, 1.0),
    (0.75, 1.0),
    (0.0, 0.25),
    (0.0, 0.5),
    (0.0, 0.75),
    (1.0, 0.25),
    (1.0, 0.5),
    (1.0, 0.75),
    (0.5, 0.5),
];

fn plane(c: [f64; 4], a: f64, b: f64) -> f64 {
    if a >= b { c[0] + (c[1] - c[0]) * a + (c[2] - c[1]) * b } else { c[0] + (c[2] - c[3]) * a + (c[3] - c[0]) * b }
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

fn fan_into(indices: &mut Vec<u32>, first: &[u32], second: &[u32]) {
    let apex = second[second.len() - 1];
    for w in first[..first.len() - 1].windows(2) {
        indices.extend([apex, w[0], w[1]]);
    }
    let pivot = first[first.len() - 2];
    for w in second.windows(2) {
        indices.extend([pivot, w[0], w[1]]);
    }
}

fn child(node: usize, q: usize) -> usize {
    4 * node + 1 + q
}

const SPLITTABLE_NODES: usize = ((1 << (2 * RENDER_TERRAIN_DEPTH)) - 1) / 3;

fn is_split(split: u32, node: usize) -> bool {
    node < SPLITTABLE_NODES && split & (1 << node) != 0
}

pub(crate) struct TrackBlocks {
    origin: (f64, f64),
    size: f64,
    blocks: (usize, usize),
    touched: Vec<bool>,
    apart: Vec<u32>,
    reach: isize,
}

impl TrackBlocks {
    pub(crate) fn build(track: &Track) -> Self {
        let (cols, rows, origin, cell) = track.terrain.grid();
        let k = ((RENDER_TERRAIN_CELL / cell).round() as usize).max(1);
        let blocks = ((cols.max(2) - 1).div_ceil(k), (rows.max(2) - 1).div_ceil(k));
        let size = k as f64 * cell;
        let mut touched = vec![false; blocks.0 * blocks.1];
        let index = |x: f64, n: usize, o: f64| (((x - o) / size).floor().max(0.0) as usize).min(n - 1);
        for t in &track.triangles {
            let p = t.v.map(|k| track.nodes[k as usize].position);
            let (lo_x, hi_x) = (p[0].x.min(p[1].x).min(p[2].x), p[0].x.max(p[1].x).max(p[2].x));
            let (lo_y, hi_y) = (p[0].y.min(p[1].y).min(p[2].y), p[0].y.max(p[1].y).max(p[2].y));
            for bj in index(lo_y, blocks.1, origin.1)..=index(hi_y, blocks.1, origin.1) {
                for bi in index(lo_x, blocks.0, origin.0)..=index(hi_x, blocks.0, origin.0) {
                    touched[bj * blocks.0 + bi] = true;
                }
            }
        }
        let r = (GROUND_REACH / size).ceil() as isize + 1;
        let mut apart = vec![u32::MAX; blocks.0 * blocks.1];
        for (k, _) in touched.iter().enumerate().filter(|(_, t)| **t) {
            let (bi, bj) = ((k % blocks.0) as isize, (k / blocks.0) as isize);
            for dj in -r..=r {
                for di in -r..=r {
                    let (i, j) = (bi + di, bj + dj);
                    if i >= 0 && j >= 0 && (i as usize) < blocks.0 && (j as usize) < blocks.1 {
                        let a = &mut apart[j as usize * blocks.0 + i as usize];
                        *a = (*a).min((di * di + dj * dj) as u32);
                    }
                }
            }
        }
        Self { origin, size, blocks, touched, apart, reach: r - 1 }
    }

    pub(crate) fn within_reach(&self, x: f64, y: f64) -> bool {
        let (i, j) = (((x - self.origin.0) / self.size).floor(), ((y - self.origin.1) / self.size).floor());
        i >= 0.0 && j >= 0.0 && (i as usize) < self.blocks.0 && (j as usize) < self.blocks.1 && self.apart[j as usize * self.blocks.0 + i as usize] <= (self.reach * self.reach) as u32
    }

    fn refined(&self, k: usize) -> bool {
        self.apart[k] <= ((self.reach + 1) * (self.reach + 1)) as u32
    }
}

struct GroundMesh<'a> {
    track: &'a Track,
    cols: usize,
    origin: (f64, f64),
    cell: f64,
    nodes_per_block: usize,
    per_node: usize,
    block: usize,
    units: (usize, usize),
    blocks: (usize, usize),
    split: Vec<u32>,
}

impl<'a> GroundMesh<'a> {
    fn new(track: &'a Track) -> Option<Self> {
        let (cols, rows, origin, cell) = track.terrain.grid();
        if cols < 2 || rows < 2 {
            return None;
        }
        let k = ((RENDER_TERRAIN_CELL / cell).round() as usize).max(1);
        let finest = 1 << RENDER_TERRAIN_DEPTH;
        let per_node = finest / gcd(k, finest);
        let units = ((cols - 1) * per_node + 1, (rows - 1) * per_node + 1);
        let blocks = ((cols - 1).div_ceil(k), (rows - 1).div_ceil(k));
        let mut mesh = Self { track, cols, origin, cell, nodes_per_block: k, per_node, block: k * per_node, units, blocks, split: vec![0; blocks.0 * blocks.1] };
        mesh.refine();
        Some(mesh)
    }

    fn x(&self, u: usize) -> f64 {
        if u.is_multiple_of(self.per_node) {
            self.origin.0 + (u / self.per_node) as f64 * self.cell
        } else {
            self.origin.0 + u as f64 / self.per_node as f64 * self.cell
        }
    }

    fn y(&self, v: usize) -> f64 {
        if v.is_multiple_of(self.per_node) {
            self.origin.1 + (v / self.per_node) as f64 * self.cell
        } else {
            self.origin.1 + v as f64 / self.per_node as f64 * self.cell
        }
    }

    fn block_rect(&self, bi: usize, bj: usize) -> Rect {
        let (u0, v0) = (bi * self.block, bj * self.block);
        Rect { u0, v0, u1: (u0 + self.block).min(self.units.0 - 1), v1: (v0 + self.block).min(self.units.1 - 1) }
    }

    fn drawn(&self, r: Rect) -> bool {
        r.corners().iter().any(|&(u, v)| self.track.terrain.node_height(u / self.per_node, v / self.per_node).abs() > RAISED)
    }

    fn whole(&self, r: Rect) -> bool {
        r.u1 - r.u0 == self.block && r.v1 - r.v0 == self.block
    }

    fn ground(&self, u: usize, v: usize) -> f64 {
        if u.is_multiple_of(self.per_node) && v.is_multiple_of(self.per_node) {
            self.track.terrain.node_height(u / self.per_node, v / self.per_node)
        } else {
            self.track.terrain.height(self.x(u), self.y(v))
        }
    }

    fn normal(&self, u: usize, v: usize) -> Vec3 {
        let (x, y) = (self.x(u), self.y(v));
        let on_node = u.is_multiple_of(self.per_node) && v.is_multiple_of(self.per_node);
        if !on_node && self.track.on_mesh(x, y) { Vec3::Z } else { self.track.terrain.normal(x, y) }
    }

    fn sample(&self, u: usize, v: usize) -> f64 {
        let z = self.ground(u, v);
        match self.track.triangle_at(Vec3::new(self.x(u), self.y(v), 1e6)) {
            Some((_, _, road)) => z.min(road) - TERRAIN_UNDER_TRACK,
            None => z,
        }
    }

    fn misfit(&self, r: Rect, near_track: bool) -> f64 {
        let c = r.corners().map(|(u, v)| self.ground(u, v));
        let (x0, y0, x1, y1) = (self.x(r.u0), self.y(r.v0), self.x(r.u1), self.y(r.v1));
        TEST_POINTS
            .iter()
            .filter_map(|&(a, b)| {
                let (x, y) = (x0 + a * (x1 - x0), y0 + b * (y1 - y0));
                (!near_track || !self.track.on_mesh(x, y)).then(|| (plane(c, a, b) - self.track.terrain.height(x, y)).abs())
            })
            .fold(0.0, f64::max)
    }

    fn refine(&mut self) {
        let near = TrackBlocks::build(self.track);
        for bj in 0..self.blocks.1 {
            for bi in 0..self.blocks.0 {
                let r = self.block_rect(bi, bj);
                let k = bj * self.blocks.0 + bi;
                if !self.whole(r) || !self.drawn(r) || !near.refined(k) {
                    continue;
                }
                let mut split = 0;
                self.refine_node(r, 0, 0, near.touched[k], &mut split);
                self.split[k] = split;
            }
        }
    }

    fn refine_node(&self, r: Rect, node: usize, depth: usize, near_track: bool, split: &mut u32) {
        if depth == RENDER_TERRAIN_DEPTH || self.misfit(r, near_track) <= RENDER_TERRAIN_TOLERANCE {
            return;
        }
        *split |= 1 << node;
        for q in 0..4 {
            self.refine_node(r.quarter(q), child(node, q), depth + 1, near_track, split);
        }
    }

    fn leaves(&self, bi: usize, bj: usize) -> Vec<Rect> {
        let split = self.split[bj * self.blocks.0 + bi];
        let mut out = Vec::new();
        let mut stack = vec![(self.block_rect(bi, bj), 0usize)];
        while let Some((r, node)) = stack.pop() {
            if !is_split(split, node) {
                out.push(r);
                continue;
            }
            stack.extend((0..4).rev().map(|q| (r.quarter(q), child(node, q))));
        }
        out
    }

    fn leaf_of_cell(&self, cu: usize, cv: usize) -> Rect {
        let (bi, bj) = (cu / self.block, cv / self.block);
        let split = self.split[bj * self.blocks.0 + bi];
        let (mut r, mut node) = (self.block_rect(bi, bj), 0);
        while is_split(split, node) {
            let q = r.quarter_of(cu, cv);
            (r, node) = (r.quarter(q), child(node, q));
        }
        r
    }

    fn cells_round(&self, u: usize, v: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        [(u.wrapping_sub(1), v.wrapping_sub(1)), (u, v.wrapping_sub(1)), (u.wrapping_sub(1), v), (u, v)]
            .into_iter()
            .filter(|&(cu, cv)| cu < self.units.0 - 1 && cv < self.units.1 - 1)
    }

    fn height(&self, u: usize, v: usize) -> f64 {
        for (cu, cv) in self.cells_round(u, v) {
            let r = self.leaf_of_cell(cu, cv);
            let (on_u, on_v) = (u == r.u0 || u == r.u1, v == r.v0 || v == r.v1);
            if on_u && !on_v {
                let t = (v - r.v0) as f64 / (r.v1 - r.v0) as f64;
                let (a, b) = (self.height(u, r.v0), self.height(u, r.v1));
                return a + (b - a) * t;
            }
            if on_v && !on_u {
                let t = (u - r.u0) as f64 / (r.u1 - r.u0) as f64;
                let (a, b) = (self.height(r.u0, v), self.height(r.u1, v));
                return a + (b - a) * t;
            }
        }
        self.sample(u, v)
    }

    fn is_vertex(&self, u: usize, v: usize) -> bool {
        self.cells_round(u, v).any(|(cu, cv)| self.leaf_of_cell(cu, cv).corners().contains(&(u, v)))
    }

    fn sides(&self, r: Rect) -> [Vec<(usize, usize)>; 4] {
        let step = self.block >> RENDER_TERRAIN_DEPTH;
        let [c0, c1, c2, c3] = r.corners();
        let along = |from: (usize, usize), to: (usize, usize)| {
            let length = from.0.abs_diff(to.0) + from.1.abs_diff(to.1);
            let at = |d: usize| {
                let toward = |a: usize, b: usize| if b >= a { a + d * usize::from(b > a) } else { a - d };
                (toward(from.0, to.0), toward(from.1, to.1))
            };
            let mut points = vec![from];
            points.extend((step..length).step_by(step).map(at).filter(|&(u, v)| self.is_vertex(u, v)));
            points.push(to);
            points
        };
        [along(c0, c1), along(c1, c2), along(c2, c3), along(c3, c0)]
    }

    fn render(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        let mut index: HashMap<usize, u32> = HashMap::new();
        for bj in 0..self.blocks.1 {
            for bi in 0..self.blocks.0 {
                if !self.drawn(self.block_rect(bi, bj)) {
                    continue;
                }
                for leaf in self.leaves(bi, bj) {
                    let mut id = |(u, v): (usize, usize)| {
                        *index.entry(v * self.units.0 + u).or_insert_with(|| {
                            let (x, y) = (self.x(u), self.y(v));
                            vertices.push(RenderVertex {
                                position: Vec3::new(x, y, self.height(u, v)),
                                normal: self.normal(u, v),
                                color: TERRAIN_COLOR,
                                material: Material::Grass,
                                offset: 0.0,
                                s: 0.0,
                            });
                            vertices.len() as u32 - 1
                        })
                    };
                    let ids = leaf.corners().map(&mut id);
                    let sides = self.sides(leaf);
                    if sides.iter().all(|s| s.len() == 2) {
                        indices.extend([ids[0], ids[1], ids[2], ids[0], ids[2], ids[3]]);
                        continue;
                    }
                    let [bottom, right, top, left] = sides.map(|s| s.into_iter().map(&mut id).collect::<Vec<u32>>());
                    fan_into(&mut indices, &bottom, &right);
                    fan_into(&mut indices, &top, &left);
                }
            }
        }
        (vertices, indices)
    }

    fn lattice(&self) -> Lattice {
        let k = self.nodes_per_block;
        let (n, m) = ((self.cols - 1) / k + 1, (self.units.1 - 1) / self.per_node / k + 1);
        let mut z: Vec<f64> = (0..m).flat_map(|j| (0..n).map(move |i| (i, j))).map(|(i, j)| self.sample(i * self.block, j * self.block)).collect();
        let mut dip = vec![0.0f64; n * m];
        for bj in 0..self.blocks.1.min(m - 1) {
            for bi in 0..self.blocks.0.min(n - 1) {
                if self.split[bj * self.blocks.0 + bi] == 0 {
                    continue;
                }
                let r = self.block_rect(bi, bj);
                let corners = [(bi, bj), (bi + 1, bj), (bi + 1, bj + 1), (bi, bj + 1)];
                let c = corners.map(|(i, j)| z[j * n + i]);
                let deepest = self
                    .leaves(bi, bj)
                    .into_iter()
                    .flat_map(Rect::corners)
                    .map(|(u, v)| {
                        let (a, b) = ((u - r.u0) as f64 / self.block as f64, (v - r.v0) as f64 / self.block as f64);
                        plane(c, a, b) - self.height(u, v)
                    })
                    .fold(0.0, f64::max);
                for (i, j) in corners {
                    dip[j * n + i] = dip[j * n + i].max(deepest);
                }
            }
        }
        for (z, d) in z.iter_mut().zip(dip) {
            *z -= d;
        }
        Lattice { origin: self.origin, step: k as f64 * self.cell, cols: n, rows: m, z }
    }
}

impl Track {
    pub fn terrain_render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        GroundMesh::new(self).map_or_else(|| (Vec::new(), Vec::new()), |g| g.render())
    }

    pub fn terrain_render_lattice(&self) -> Option<Lattice> {
        GroundMesh::new(self).map(|g| g.lattice())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn zandvoort() -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Track::load(&data, "tracks/zandvoort.toml").unwrap()
    }

    #[test]
    fn the_caster_lattice_never_rises_above_the_drawn_ground() {
        let track = zandvoort();
        let (vertices, _) = track.terrain_render_mesh();
        let l = track.terrain_render_lattice().unwrap();
        let mut fine = 0usize;
        for v in &vertices {
            let (gx, gy) = ((v.position.x - l.origin.0) / l.step, (v.position.y - l.origin.1) / l.step);
            let (i, j) = (gx.floor() as usize, gy.floor() as usize);
            if i + 1 >= l.cols || j + 1 >= l.rows {
                continue;
            }
            let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(i, j)| l.z[j * l.cols + i]);
            let under = v.position.z - plane(c, gx - i as f64, gy - j as f64);
            assert!(under >= -1e-9, "the lattice is {:.3} m above the drawn ground at ({:.1}, {:.1})", -under, v.position.x, v.position.y);
            fine += usize::from(gx.fract() != 0.0 || gy.fract() != 0.0);
        }
        assert!(fine > 30_000, "{fine} vertices between the 4 m lattice's");
    }

    #[test]
    fn gentle_ground_keeps_its_four_metre_cells() {
        let track = Track::from_toml_str(crate::tests::OVAL).unwrap();
        let (cols, rows, origin, cell) = track.terrain.grid();
        let (vertices, indices) = track.terrain_render_mesh();
        assert!(!indices.is_empty());
        for v in &vertices {
            let (gx, gy) = ((v.position.x - origin.0) / cell, (v.position.y - origin.1) / cell);
            assert!(gx.fract() == 0.0 && gy.fract() == 0.0 && gx < cols as f64 && gy < rows as f64, "a vertex off the 4 m grid at ({:.2}, {:.2})", v.position.x, v.position.y);
        }
        assert_eq!(indices.len() % 6, 0);
    }
}
