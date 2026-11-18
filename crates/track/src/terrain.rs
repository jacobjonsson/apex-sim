//! Terrain around a track: a heightfield generated from the track's own edge
//! heights, so the ground off the track follows the circuit up and down its
//! hills instead of sitting at z = 0 under an elevated section.
//!
//! Construction (deliberately conservative, no new data):
//!
//! 1. **Edge samples:** the heights of the grass at the end of the flat verge
//!    on both sides (banking and the grass drop included), every ~2 m of
//!    track.
//! 2. **Regional surface:** a Shepard (inverse-distance) blend of those
//!    samples with weights `1 / (d^2 + c^2)^2`, `c` = 10 m. Near one stretch
//!    of track it is that stretch's edge height; between stretches it blends
//!    them; far away it tends to a broad average. Being a convex combination
//!    it never leaves the range of the samples: no invented hills or pits.
//! 3. **Falloff:** multiplied by a smoothstep of the distance to the nearest
//!    sample, 1 within 60 m and 0 beyond 260 m, so the far landscape is still
//!    the z = 0 plane (and the renderer's ground plane still meets it).
//!    On a club circuit with ~5 m of elevation that is at most ~5 m over
//!    200 m.
//! 4. **Grid:** sampled every 4 m and interpolated with bicubic Catmull-Rom,
//!    so height and slope are continuous (no kinks at grid lines for a tire
//!    to ring on).
//!
//! The track mesh's outer verge nodes are then set to the terrain height
//! under them, so the verge slopes from the flat grass to this surface
//! instead of to z = 0, and the two meet without a step.
//!
//! A track can instead bring measured ground ([`Terrain::from_heightmap`],
//! `[heightmap]` in the track file): the same bicubic grid at the file's
//! spacing, its outermost samples zero so it meets the z = 0 plane beyond.

use apex_core::math::Vec3;

/// Grid spacing of the blended terrain [m].
const CELL: f64 = 4.0;
/// Shepard softening length [m]: how far the blend reaches before the
/// nearest sample stops dominating.
const SOFTEN: f64 = 10.0;
/// Full regional surface within this distance of the nearest edge sample [m].
const HOLD: f64 = 60.0;
/// Flat z = 0 beyond this distance [m].
const FLAT: f64 = 260.0;
/// A measured heightmap fades to z = 0 over this rim inside its border
/// [m] (track-import builds it so): inside the rim it is the ground as
/// measured, the rim only meets the flat world beyond. The far land
/// (`crate::horizon`) is laid over it.
pub const HEIGHTMAP_FADE: f64 = 150.0;

/// A heightfield on a regular grid, z = 0 outside it.
#[derive(Debug, Clone, Default)]
pub struct Terrain {
    origin: (f64, f64),
    /// Grid spacing [m].
    cell: f64,
    dims: (usize, usize),
    z: Vec<f64>,
}

impl Terrain {
    /// Flat ground at z = 0 everywhere.
    pub fn flat() -> Self {
        Self::default()
    }

    /// Terrain blended from track edge samples (see the module docs).
    pub fn from_edges(samples: &[Vec3]) -> Self {
        if samples.is_empty() {
            return Self::flat();
        }
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for p in samples {
            lo = (lo.0.min(p.x), lo.1.min(p.y));
            hi = (hi.0.max(p.x), hi.1.max(p.y));
        }
        // Margin: past the falloff plus the bicubic stencil, so the border
        // rows are exactly zero and clamping beyond the grid stays zero.
        let margin = FLAT + 3.0 * CELL;
        let origin = (lo.0 - margin, lo.1 - margin);
        let dims = (((hi.0 - lo.0 + 2.0 * margin) / CELL).ceil() as usize + 1, ((hi.1 - lo.1 + 2.0 * margin) / CELL).ceil() as usize + 1);
        let c2 = SOFTEN * SOFTEN;
        let mut z = vec![0.0; dims.0 * dims.1];
        for iy in 0..dims.1 {
            for ix in 0..dims.0 {
                let (x, y) = (origin.0 + ix as f64 * CELL, origin.1 + iy as f64 * CELL);
                let (mut sw, mut swz, mut nearest2) = (0.0, 0.0, f64::MAX);
                for p in samples {
                    let d2 = (p.x - x).powi(2) + (p.y - y).powi(2);
                    nearest2 = nearest2.min(d2);
                    let w = 1.0 / (d2 + c2).powi(2);
                    sw += w;
                    swz += w * p.z;
                }
                let t = ((FLAT - nearest2.sqrt()) / (FLAT - HOLD)).clamp(0.0, 1.0);
                z[iy * dims.0 + ix] = t * t * (3.0 - 2.0 * t) * swz / sw;
            }
        }
        Self { origin, cell: CELL, dims, z }
    }

    /// Measured ground from a heightmap file's bytes (see
    /// [`crate::HeightmapDefinition`]). The outermost samples must be zero
    /// (the ground beyond the grid is the z = 0 plane).
    pub fn from_heightmap(def: &crate::HeightmapDefinition, bytes: &[u8]) -> Result<Self, String> {
        let (cols, rows) = (def.cols, def.rows);
        if cols < 4 || rows < 4 || def.cell.is_nan() || def.cell <= 0.0 || def.scale.is_nan() || def.scale <= 0.0 {
            return Err(format!("heightmap {}: needs at least 4 x 4 samples, cell > 0 and scale > 0", def.file));
        }
        if bytes.len() != 2 * cols * rows {
            return Err(format!("heightmap {}: {} bytes, expected {} ({cols} x {rows} i16)", def.file, bytes.len(), 2 * cols * rows));
        }
        let z: Vec<f64> = bytes.as_chunks::<2>().0.iter().map(|b| f64::from(i16::from_le_bytes([b[0], b[1]])) * def.scale).collect();
        let border = (0..cols).flat_map(|x| [x, (rows - 1) * cols + x]).chain((0..rows).flat_map(|y| [y * cols, y * cols + cols - 1]));
        if let Some(k) = border.into_iter().find(|&k| z[k] != 0.0) {
            return Err(format!("heightmap {}: border sample ({}, {}) is {} m, must be 0", def.file, k % cols, k / cols, z[k]));
        }
        Ok(Self { origin: (def.origin[0], def.origin[1]), cell: def.cell, dims: (cols, rows), z })
    }

    fn node(&self, ix: isize, iy: isize) -> f64 {
        let x = ix.clamp(0, self.dims.0 as isize - 1) as usize;
        let y = iy.clamp(0, self.dims.1 as isize - 1) as usize;
        self.z[y * self.dims.0 + x]
    }

    /// Height [m] and its gradient (dz/dx, dz/dy) at (x, y).
    pub fn height_and_gradient(&self, x: f64, y: f64) -> (f64, f64, f64) {
        if self.z.is_empty() {
            return (0.0, 0.0, 0.0);
        }
        let gx = (x - self.origin.0) / self.cell;
        let gy = (y - self.origin.1) / self.cell;
        if gx < 0.0 || gy < 0.0 || gx >= (self.dims.0 - 1) as f64 || gy >= (self.dims.1 - 1) as f64 {
            return (0.0, 0.0, 0.0); // the border rows are zero
        }
        let (ix, iy) = (gx.floor() as isize, gy.floor() as isize);
        let (u, v) = (gx - ix as f64, gy - iy as f64);
        let (wu, du) = (catmull_rom_weights(u), catmull_rom_derivative(u));
        let (wv, dv) = (catmull_rom_weights(v), catmull_rom_derivative(v));
        let (mut h, mut hx, mut hy) = (0.0, 0.0, 0.0);
        for (j, (&a, &da)) in wv.iter().zip(&dv).enumerate() {
            for (i, (&b, &db)) in wu.iter().zip(&du).enumerate() {
                let z = self.node(ix + i as isize - 1, iy + j as isize - 1);
                h += a * b * z;
                hx += a * db * z;
                hy += da * b * z;
            }
        }
        (h, hx / self.cell, hy / self.cell)
    }

    /// Height [m] at (x, y): [`Self::height_and_gradient`]'s, bit for
    /// bit (the same terms summed in the same order), without the gradient.
    pub fn height(&self, x: f64, y: f64) -> f64 {
        if self.z.is_empty() {
            return 0.0;
        }
        let gx = (x - self.origin.0) / self.cell;
        let gy = (y - self.origin.1) / self.cell;
        if gx < 0.0 || gy < 0.0 || gx >= (self.dims.0 - 1) as f64 || gy >= (self.dims.1 - 1) as f64 {
            return 0.0; // the border rows are zero
        }
        let (ix, iy) = (gx.floor() as isize, gy.floor() as isize);
        let (u, v) = (gx - ix as f64, gy - iy as f64);
        let (wu, wv) = (catmull_rom_weights(u), catmull_rom_weights(v));
        let mut h = 0.0;
        for (j, &a) in wv.iter().enumerate() {
            for (i, &b) in wu.iter().enumerate() {
                h += a * b * self.node(ix + i as isize - 1, iy + j as isize - 1);
            }
        }
        h
    }

    /// Unit normal (up) at (x, y).
    pub fn normal(&self, x: f64, y: f64) -> Vec3 {
        let (_, gx, gy) = self.height_and_gradient(x, y);
        Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z)
    }

    /// Grid layout: (columns, rows, origin of node (0, 0), spacing [m]).
    /// (0, 0, (0, 0), 0) for flat ground.
    pub fn grid(&self) -> (usize, usize, (f64, f64), f64) {
        (self.dims.0, self.dims.1, self.origin, self.cell)
    }

    /// Height of grid node (ix, iy) [m].
    pub fn node_height(&self, ix: usize, iy: usize) -> f64 {
        self.z[iy * self.dims.0 + ix]
    }

    /// Lowest and highest grid height [m] (0, 0 for flat terrain).
    pub fn range(&self) -> (f64, f64) {
        self.z.iter().fold((0.0, 0.0), |(lo, hi): (f64, f64), &z| (lo.min(z), hi.max(z)))
    }

    /// Steepest slope [rad] over the grid and where it is (x, y), from the
    /// bicubic gradient at cell centres and nodes.
    pub fn max_slope(&self) -> (f64, f64, f64) {
        self.max_slope_where(|_, _| true)
    }

    /// [`Self::max_slope`] over the points where `include(x, y)`.
    pub fn max_slope_where(&self, include: impl Fn(f64, f64) -> bool) -> (f64, f64, f64) {
        let mut worst = (0.0, 0.0, 0.0);
        for iy in 0..self.dims.1.saturating_sub(1) {
            for ix in 0..self.dims.0.saturating_sub(1) {
                for (fx, fy) in [(0.0, 0.0), (0.5, 0.5)] {
                    let (x, y) = (self.origin.0 + (ix as f64 + fx) * self.cell, self.origin.1 + (iy as f64 + fy) * self.cell);
                    if !include(x, y) {
                        continue;
                    }
                    let (_, gx, gy) = self.height_and_gradient(x, y);
                    let slope = gx.hypot(gy).atan();
                    if slope > worst.0 {
                        worst = (slope, x, y);
                    }
                }
            }
        }
        worst
    }
}

/// Uniform Catmull-Rom weights for the samples at -1, 0, 1, 2 at t in [0, 1].
fn catmull_rom_weights(t: f64) -> [f64; 4] {
    let (t2, t3) = (t * t, t * t * t);
    [0.5 * (-t3 + 2.0 * t2 - t), 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0), 0.5 * (-3.0 * t3 + 4.0 * t2 + t), 0.5 * (t3 - t2)]
}

fn catmull_rom_derivative(t: f64) -> [f64; 4] {
    let t2 = t * t;
    [0.5 * (-3.0 * t2 + 4.0 * t - 1.0), 0.5 * (9.0 * t2 - 10.0 * t), 0.5 * (-9.0 * t2 + 8.0 * t + 1.0), 0.5 * (3.0 * t2 - 2.0 * t)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catmull_rom_weights_interpolate_and_sum_to_one() {
        for t in [0.0, 0.25, 0.5, 0.9, 1.0] {
            let w = catmull_rom_weights(t);
            assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-12);
            assert!(catmull_rom_derivative(t).iter().sum::<f64>().abs() < 1e-12);
        }
        assert_eq!(catmull_rom_weights(0.0), [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(catmull_rom_weights(1.0), [0.0, 0.0, 1.0, 0.0]);
    }

    /// A level ring of samples gives a level plateau that falls to zero far
    /// away, with the gradient matching finite differences.
    #[test]
    fn plateau_falls_to_flat_and_gradient_matches() {
        let samples: Vec<Vec3> = (0..90)
            .map(|k| {
                let a = f64::from(k) / 90.0 * std::f64::consts::TAU;
                Vec3::new(100.0 * a.cos(), 100.0 * a.sin(), 3.0)
            })
            .collect();
        let t = Terrain::from_edges(&samples);
        assert!((t.height(100.0, 0.0) - 3.0).abs() < 1e-6);
        assert!((t.height(150.0, 0.0) - 3.0).abs() < 1e-6, "within HOLD of the ring");
        // The infield centre is 100 m from the ring: partly faded.
        let centre = t.height(0.0, 0.0);
        assert!(centre > 2.0 && centre < 3.0, "{centre}");
        assert_eq!(t.height(400.0, 0.0), 0.0);
        assert_eq!(t.height(5000.0, -5000.0), 0.0);
        let (lo, hi) = t.range();
        assert!(lo >= -1e-9 && hi <= 3.0 + 1e-6, "{lo} {hi}");
        for (x, y) in [(200.0, 10.0), (250.0, -40.0), (-230.0, 77.0)] {
            let (h, gx, gy) = t.height_and_gradient(x, y);
            let e = 1e-4;
            let fx = (t.height(x + e, y) - t.height(x - e, y)) / (2.0 * e);
            let fy = (t.height(x, y + e) - t.height(x, y - e)) / (2.0 * e);
            assert!((gx - fx).abs() < 1e-6 && (gy - fy).abs() < 1e-6, "{h}: {gx} {fx} {gy} {fy}");
        }
        // Falloff over 200 m from 3 m: under 1.5 x 3 / 200 plus overshoot.
        assert!(t.max_slope().0.tan() < 0.025, "{}", t.max_slope().0.to_degrees());
    }
}
