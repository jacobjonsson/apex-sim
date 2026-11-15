//! A car's texture atlas (APE-183): where each painted part's image lies
//! in it, which point of the car each texel shows, and the drawing tools
//! the livery is painted with (`livery::car_textures`).
//!
//! Every part comes with texture coordinates in metres over its surface
//! (`mesh::loft` and `mesh::lathe` give them: along and round), so a
//! [`Layout`] packs the parts' rectangles into one square image at one
//! density (texels per metre) and maps each part's coordinates into its
//! rectangle. [`bake`] then draws the parts into the atlas, storing for
//! each texel the point of the car it shows and the surface's normal there,
//! and spreads them a few texels past each part's edge (the gutter), so the
//! coarser mips never mix two parts' paint. With that, the livery is
//! painted in the car's own coordinates (a stripe so wide along the top, a
//! number centred here on the sidepod) and never by placing things in the
//! image by hand: a model whose layout changes, or one made in Blender with
//! its own, paints the same.

use apex_render::font;
use apex_render::Mesh;

/// Texels left round each part's rectangle, filled with its edges' paint.
pub const GUTTER: usize = 8;

/// One part's rectangle in the atlas [texels], and the corner of the
/// part's own coordinates [m] it starts at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Region {
    pub x: usize,
    pub y: usize,
    pub w: usize,
    pub h: usize,
    pub lo: [f64; 2],
}

/// Where each part lies in a square atlas `size` texels across, at
/// `density` texels per metre.
#[derive(Debug, Clone, PartialEq)]
pub struct Layout {
    pub size: usize,
    pub density: f64,
    pub regions: Vec<Region>,
}

impl Layout {
    /// The parts' rectangles (each the range of its coordinates [m], lo
    /// and hi) packed into an atlas `size` texels across: in rows, tallest
    /// first, at the highest density up to `max_density` that fits.
    pub fn pack(extents: &[([f64; 2], [f64; 2])], size: usize, max_density: f64) -> Layout {
        let mut density = max_density;
        loop {
            if let Some(regions) = shelves(extents, size, density) {
                return Layout { size, density, regions };
            }
            density *= 0.95;
            assert!(density > 1.0, "{} parts do not fit a {size} texel atlas", extents.len());
        }
    }

    /// Part `region`'s coordinates [m] in the atlas (0..1, v down).
    pub fn to_atlas(&self, region: usize, uv: [f32; 2]) -> [f32; 2] {
        let r = &self.regions[region];
        let s = self.size as f64;
        let x = r.x as f64 + GUTTER as f64 + (f64::from(uv[0]) - r.lo[0]) * self.density;
        let y = r.y as f64 + GUTTER as f64 + (f64::from(uv[1]) - r.lo[1]) * self.density;
        [(x / s) as f32, (y / s) as f32]
    }

    /// `mesh` (part `region`'s, its coordinates in metres) with them
    /// mapped into the atlas.
    pub fn map(&self, region: usize, mesh: &Mesh) -> Mesh {
        let mut m = mesh.clone();
        for v in &mut m.vertices {
            v.uv = self.to_atlas(region, v.uv);
        }
        m
    }

    /// Texel (x, y)'s centre in its part's coordinates [m].
    pub fn part_uv(&self, region: usize, x: usize, y: usize) -> [f64; 2] {
        let r = &self.regions[region];
        let g = GUTTER as f64;
        [r.lo[0] + (x as f64 + 0.5 - r.x as f64 - g) / self.density, r.lo[1] + (y as f64 + 0.5 - r.y as f64 - g) / self.density]
    }
}

/// The range of `mesh`'s texture coordinates: lo, hi.
pub fn uv_extent(mesh: &Mesh) -> ([f64; 2], [f64; 2]) {
    mesh.vertices.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), v| {
        let (u, w) = (f64::from(v.uv[0]), f64::from(v.uv[1]));
        ([lo[0].min(u), lo[1].min(w)], [hi[0].max(u), hi[1].max(w)])
    })
}

/// Shelf packing: rectangles in rows, tallest first, each row as tall as
/// its first; None when they overflow `size`.
fn shelves(extents: &[([f64; 2], [f64; 2])], size: usize, density: f64) -> Option<Vec<Region>> {
    let dims: Vec<(usize, usize)> = extents
        .iter()
        .map(|(lo, hi)| {
            let w = ((hi[0] - lo[0]) * density).ceil() as usize + 2 * GUTTER;
            let h = ((hi[1] - lo[1]) * density).ceil() as usize + 2 * GUTTER;
            (w.max(2 * GUTTER + 1), h.max(2 * GUTTER + 1))
        })
        .collect();
    let mut order: Vec<usize> = (0..extents.len()).collect();
    order.sort_by_key(|&k| std::cmp::Reverse(dims[k].1));
    let mut regions = vec![Region { x: 0, y: 0, w: 0, h: 0, lo: [0.0; 2] }; extents.len()];
    let (mut x, mut y, mut row) = (0, 0, 0);
    for k in order {
        let (w, h) = dims[k];
        if w > size {
            return None;
        }
        if x + w > size {
            (x, y, row) = (0, y + row, 0);
        }
        if y + h > size {
            return None;
        }
        regions[k] = Region { x, y, w, h, lo: extents[k].0 };
        x += w;
        row = row.max(h);
    }
    Some(regions)
}

/// No part at this texel.
pub const EMPTY: u16 = u16::MAX;

/// What each texel of the atlas shows: its part (an index into the
/// layout's regions, [`EMPTY`] for none), the point of the car (the part
/// mesh's frame) and the surface's unit normal there.
#[derive(Debug, Clone)]
pub struct Bake {
    pub size: usize,
    pub part: Vec<u16>,
    pub pos: Vec<[f32; 3]>,
    pub nrm: Vec<[f32; 3]>,
}

/// Draw `parts` (each its region and its mesh, coordinates already in the
/// atlas: [`Layout::map`]) into a `layout.size` atlas, a texel taking the
/// part, point and normal at its centre; then spread each part [`GUTTER`]
/// texels out over the empty texels round it.
pub fn bake(layout: &Layout, parts: &[(usize, &Mesh)]) -> Bake {
    let n = layout.size;
    let mut b = Bake { size: n, part: vec![EMPTY; n * n], pos: vec![[0.0; 3]; n * n], nrm: vec![[0.0; 3]; n * n] };
    for &(region, mesh) in parts {
        for t in mesh.indices.as_chunks::<3>().0 {
            let v = [0, 1, 2].map(|k| &mesh.vertices[t[k] as usize]);
            let p = v.map(|v| [f64::from(v.uv[0]) * n as f64, f64::from(v.uv[1]) * n as f64]);
            let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
            if area.abs() < 1e-12 {
                continue;
            }
            let (x0, x1) = (p.iter().map(|q| q[0]).fold(f64::MAX, f64::min), p.iter().map(|q| q[0]).fold(f64::MIN, f64::max));
            let (y0, y1) = (p.iter().map(|q| q[1]).fold(f64::MAX, f64::min), p.iter().map(|q| q[1]).fold(f64::MIN, f64::max));
            let clamp = |a: f64| (a.max(0.0) as usize).min(n - 1);
            for y in clamp(y0.floor())..=clamp(y1.ceil()) {
                for x in clamp(x0.floor())..=clamp(x1.ceil()) {
                    let c = [x as f64 + 0.5, y as f64 + 0.5];
                    let w1 = ((c[0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (c[1] - p[0][1])) / area;
                    let w2 = ((p[1][0] - p[0][0]) * (c[1] - p[0][1]) - (c[0] - p[0][0]) * (p[1][1] - p[0][1])) / area;
                    let w0 = 1.0 - w1 - w2;
                    if w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9 {
                        continue;
                    }
                    let k = y * n + x;
                    let mix = |a: [f32; 3], b: [f32; 3], c: [f32; 3]| std::array::from_fn(|i| (w0 * f64::from(a[i]) + w1 * f64::from(b[i]) + w2 * f64::from(c[i])) as f32);
                    b.part[k] = region as u16;
                    b.pos[k] = mix(v[0].position, v[1].position, v[2].position);
                    b.nrm[k] = unit(mix(v[0].normal, v[1].normal, v[2].normal));
                }
            }
        }
    }
    for _ in 0..GUTTER {
        let part = b.part.clone();
        for y in 0..n {
            for x in 0..n {
                let k = y * n + x;
                if part[k] != EMPTY {
                    continue;
                }
                let neighbours = [(x.wrapping_sub(1), y), (x + 1, y), (x, y.wrapping_sub(1)), (x, y + 1), (x.wrapping_sub(1), y.wrapping_sub(1)), (x + 1, y + 1), (x + 1, y.wrapping_sub(1)), (x.wrapping_sub(1), y + 1)];
                if let Some(j) = neighbours.iter().filter(|&&(i, j)| i < n && j < n).map(|&(i, j)| j * n + i).find(|&j| part[j] != EMPTY) {
                    b.part[k] = part[j];
                    b.pos[k] = b.pos[j];
                    b.nrm[k] = b.nrm[j];
                }
            }
        }
    }
    b
}

fn unit(v: [f32; 3]) -> [f32; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 1e-12 { v.map(|c| c / l) } else { [0.0, 0.0, 1.0] }
}

/// How much of a texel `d` [m] inside an edge covers (negative: outside),
/// over an edge `aa` [m] wide (about a texel).
pub fn coverage(d: f64, aa: f64) -> f64 {
    (0.5 + d / aa).clamp(0.0, 1.0)
}

/// Strokes of text in a plane: segments (and their ends' round caps), each
/// `half` [m] either side, in coordinates [m] with the text's middle at the
/// origin, x along it and y up.
#[derive(Debug, Clone)]
pub struct Strokes {
    pub segments: Vec<([f64; 2], [f64; 2])>,
    pub half: f64,
    /// The strokes' extent, lo and hi, caps included.
    pub lo: [f64; 2],
    pub hi: [f64; 2],
}

impl Strokes {
    /// `text` in the front end's stroke font, `height` [m] its capitals'
    /// height (strokes included), `weight` its stroke over that height
    /// (`font::BOLD`, ...), centred on the origin.
    pub fn text(text: &str, height: f64, weight: f64) -> Strokes {
        let glyphs: Vec<(f32, Vec<Vec<[f32; 2]>>)> = text.chars().map(|c| font::glyph_paths(c, 0.2).unwrap_or((6.0, Vec::new()))).collect();
        // In glyph units: a tenth of the capitals' height.
        let stroke = weight * 10.0;
        let width: f64 = glyphs.iter().map(|g| f64::from(g.0)).sum::<f64>() + (glyphs.len().max(1) as f64 - 1.0) * (stroke + f64::from(font::LETTER_GAP)) + stroke;
        let unit = height / (10.0 + stroke);
        let mut segments = Vec::new();
        let mut pen = -0.5 * width + 0.5 * stroke;
        for (w, paths) in &glyphs {
            let at = |p: [f32; 2]| [(pen + f64::from(p[0])) * unit, (f64::from(p[1]) - 5.0) * unit];
            for path in paths {
                if path.len() == 1 {
                    segments.push((at(path[0]), at(path[0])));
                }
                for w in path.windows(2) {
                    segments.push((at(w[0]), at(w[1])));
                }
            }
            pen += f64::from(*w) + stroke + f64::from(font::LETTER_GAP);
        }
        let half = 0.5 * stroke * unit;
        Strokes { segments, half, lo: [-0.5 * width * unit, -0.5 * height], hi: [0.5 * width * unit, 0.5 * height] }
    }

    /// The text's width [m].
    pub fn width(&self) -> f64 {
        self.hi[0] - self.lo[0]
    }

    /// How far inside the strokes `p` is [m] (negative: outside).
    pub fn inside(&self, p: [f64; 2]) -> f64 {
        if p[0] < self.lo[0] - self.half || p[0] > self.hi[0] + self.half || p[1] < self.lo[1] - self.half || p[1] > self.hi[1] + self.half {
            return -self.half.max(1e-3);
        }
        let d = self.segments.iter().map(|&(a, b)| segment_distance(p, a, b)).fold(f64::MAX, f64::min);
        self.half - d
    }
}

/// A repeatable pseudo-random value in 0..1 for integer cell (`x`, `y`)
/// and `seed`.
pub fn hash(x: i64, y: i64, seed: u32) -> f64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ u64::from(seed).wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^= h >> 31;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 29;
    (h >> 11) as f64 / (1u64 << 53) as f64
}

/// Smooth value noise in 0..1 over cells one unit across.
pub fn noise(p: [f64; 2], seed: u32) -> f64 {
    let (ix, iy) = (p[0].floor(), p[1].floor());
    let (fx, fy) = (p[0] - ix, p[1] - iy);
    let (sx, sy) = (fx * fx * (3.0 - 2.0 * fx), fy * fy * (3.0 - 2.0 * fy));
    let (x, y) = (ix as i64, iy as i64);
    let a = hash(x, y, seed) + (hash(x + 1, y, seed) - hash(x, y, seed)) * sx;
    let b = hash(x, y + 1, seed) + (hash(x + 1, y + 1, seed) - hash(x, y + 1, seed)) * sx;
    a + (b - a) * sy
}

/// Distance from `p` to the segment from `a` to `b`.
pub fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;
    use apex_render::mesh::cuboid;

    #[test]
    fn layout_packs_every_part_apart_inside_the_atlas() {
        let extents = [([0.0, -1.0], [2.0, 1.0]), ([0.0, 0.0], [0.5, 0.5]), ([0.0, -0.3], [1.5, 0.3]), ([0.0, 0.0], [0.1, 0.1])];
        let l = Layout::pack(&extents, 1024, 512.0);
        assert!(l.density <= 512.0 && l.density > 100.0, "{}", l.density);
        for (i, a) in l.regions.iter().enumerate() {
            assert!(a.x + a.w <= l.size && a.y + a.h <= l.size, "{a:?} outside");
            for b in &l.regions[i + 1..] {
                let apart = a.x + a.w <= b.x || b.x + b.w <= a.x || a.y + a.h <= b.y || b.y + b.h <= a.y;
                assert!(apart, "{a:?} overlaps {b:?}");
            }
        }
        // A part's corners land a gutter inside its rectangle.
        let r = l.regions[0];
        let [x, y] = l.to_atlas(0, [0.0, -1.0]);
        assert!(((x * 1024.0) as usize).abs_diff(r.x + GUTTER) <= 1 && ((y * 1024.0) as usize).abs_diff(r.y + GUTTER) <= 1);
        let back = l.part_uv(0, r.x + GUTTER, r.y + GUTTER);
        assert!((back[0] - 0.5 / l.density).abs() < 1e-9 && (back[1] + 1.0 - 0.5 / l.density).abs() < 1e-9, "{back:?}");
    }

    #[test]
    fn bake_finds_each_texels_point_and_fills_the_gutter() {
        // A unit cube's faces laid side by side in a 64 texel atlas: one
        // region each, uv from its x and z.
        let mut cube = cuboid(Vec3::new(1.0, 1.0, 1.0));
        cube.vertices.retain(|_| true);
        let mut face = Mesh::new();
        // The cube's -y face (normal (0, -1, 0)): its own uv [m].
        for t in cube.indices.as_chunks::<3>().0 {
            let v = [0, 1, 2].map(|k| cube.vertices[t[k] as usize]);
            if v.iter().all(|v| v.normal[1] < -0.9) {
                let base = face.vertices.len() as u32;
                for mut w in v {
                    w.uv = [w.position[0] + 0.5, 0.5 - w.position[2]];
                    face.vertices.push(w);
                }
                face.indices.extend([base, base + 1, base + 2]);
            }
        }
        let l = Layout::pack(&[uv_extent(&face)], 64, 30.0);
        let mapped = l.map(0, &face);
        let b = bake(&l, &[(0, &mapped)]);
        let r = l.regions[0];
        // The middle texel: the face's centre, facing -y.
        let (cx, cy) = (r.x + r.w / 2, r.y + r.h / 2);
        let k = cy * 64 + cx;
        assert_eq!(b.part[k], 0);
        assert!(b.pos[k][1] + 0.5 < 1e-4 && b.pos[k][0].abs() < 0.05 && b.pos[k][2].abs() < 0.05, "{:?}", b.pos[k]);
        assert!(b.nrm[k][1] < -0.99);
        // Every texel of the region, gutter included, is the part's.
        for y in r.y..r.y + r.h {
            for x in r.x..r.x + r.w {
                assert_eq!(b.part[y * 64 + x], 0, "texel {x}, {y} empty");
            }
        }
    }

    /// What painting and packing a car's images costs: `cargo test
    /// --release -p apex-drive skin_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn skin_cost() {
        use crate::car_model::{CarModel, skin_layout, skin_textures};
        let def = apex_vehicle::CarDefinition::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"), "cars/ff1600_placeholder.toml").unwrap();
        let m = CarModel::new(&def);
        for n in [1u32, 24] {
            let numbers: Vec<u32> = (1..=n).collect();
            let t0 = std::time::Instant::now();
            let t = skin_textures(&m, &numbers);
            let painted = t0.elapsed();
            let p = t.pack().unwrap();
            let ms = |d: std::time::Duration| d.as_secs_f64() * 1e3;
            eprintln!("{n} cars: paint {:.0} ms, pack {:.0} ms, {:.1} MB, {:.0} texels/m", ms(painted), ms(t0.elapsed() - painted), p.bytes() as f64 / 1e6, skin_layout(&m).density);
        }
    }

    #[test]
    fn text_strokes_cover_their_letters_and_nothing_far_off() {
        let s = Strokes::text("1", 0.1, f64::from(font::BOLD));
        assert!((s.hi[1] - s.lo[1] - 0.1).abs() < 1e-9);
        // A "1" is a vertical stroke through the middle.
        assert!(s.inside([0.0, 0.0]) > 0.0 || s.segments.iter().any(|&(a, b)| segment_distance([a[0], 0.0], a, b) < s.half));
        assert!(s.inside([0.2, 0.2]) < 0.0);
        let wide = Strokes::text("88", 0.1, f64::from(font::BOLD));
        assert!(wide.width() > 1.5 * s.width());
    }
}
