//! The raw rasters behind the map layers, decoded once and kept as mip
//! pyramids (each level half the last's resolution, 2 x 2 averaged), so a
//! zoomed-out view samples one level with a bilinear lookup rather than
//! averaging hundreds of source pixels.
//!
//! A track's photo is ~80 MB and its surface and ground models ~130 MB
//! each: they are read on first use and shared ([`RasterCache`]); several
//! tile requests at once wait for the one read.

use apex_track_import::geotiff::{Photo, Raster};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

/// One level of a float pyramid: north-up, NaN where there is no data.
#[derive(Debug, Clone)]
pub struct Level {
    pub cols: usize,
    pub rows: usize,
    /// The top-left corner of pixel (0, 0) on the grid.
    pub origin: [f64; 2],
    /// Pixel side [m].
    pub pixel: f64,
    pub data: Vec<f32>,
}

impl Level {
    /// Bilinear value at a grid position between pixel centres (clamped at
    /// the border); None outside or next to no data.
    pub fn sample(&self, e: f64, n: f64) -> Option<f32> {
        let fc = (e - self.origin[0]) / self.pixel - 0.5;
        let fr = (self.origin[1] - n) / self.pixel - 0.5;
        if fc < -0.5 || fr < -0.5 || fc > self.cols as f64 - 0.5 || fr > self.rows as f64 - 0.5 {
            return None;
        }
        let (c0, r0) = (fc.floor().max(0.0) as usize, fr.floor().max(0.0) as usize);
        let (c1, r1) = ((c0 + 1).min(self.cols - 1), (r0 + 1).min(self.rows - 1));
        let (tc, tr) = ((fc - c0 as f64).clamp(0.0, 1.0) as f32, (fr - r0 as f64).clamp(0.0, 1.0) as f32);
        let v = |c: usize, r: usize| self.data[r * self.cols + c];
        let top = v(c0, r0) * (1.0 - tc) + v(c1, r0) * tc;
        let bottom = v(c0, r1) * (1.0 - tc) + v(c1, r1) * tc;
        let out = top * (1.0 - tr) + bottom * tr;
        out.is_finite().then_some(out)
    }

    /// The next level down: 2 x 2 averaged (of the pixels with data).
    fn halve(&self) -> Self {
        let (cols, rows) = (self.cols.div_ceil(2), self.rows.div_ceil(2));
        let mut data = vec![f32::NAN; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let (mut sum, mut n) = (0.0f32, 0u32);
                for (dc, dr) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let (cc, rr) = (2 * c + dc, 2 * r + dr);
                    if cc < self.cols && rr < self.rows {
                        let v = self.data[rr * self.cols + cc];
                        if v.is_finite() {
                            sum += v;
                            n += 1;
                        }
                    }
                }
                if n > 0 {
                    data[r * cols + c] = sum / n as f32;
                }
            }
        }
        Self { cols, rows, origin: self.origin, pixel: 2.0 * self.pixel, data }
    }
}

/// A float raster at every power-of-two resolution.
#[derive(Debug, Clone)]
pub struct Pyramid {
    pub levels: Vec<Level>,
}

impl Pyramid {
    /// From a GeoTIFF band (its no-data values become NaN).
    pub fn of_raster(r: &Raster) -> Self {
        let data = r.data.iter().map(|&v| if v.is_finite() && Some(v) != r.nodata && v > -1e30 { v } else { f32::NAN }).collect();
        Self::from_level(Level { cols: r.cols, rows: r.rows, origin: [r.origin.0, r.origin.1], pixel: r.pixel.0, data })
    }

    pub fn from_level(base: Level) -> Self {
        let mut levels = vec![base];
        while let Some(last) = levels.last().filter(|l| l.cols > 1 || l.rows > 1) {
            let next = last.halve();
            levels.push(next);
        }
        Self { levels }
    }

    /// The level to sample for `res` metres a pixel: the coarsest whose
    /// pixels are no larger.
    pub fn level(&self, res: f64) -> &Level {
        let mut best = &self.levels[0];
        for l in &self.levels {
            if l.pixel <= res * 1.0001 {
                best = l;
            }
        }
        best
    }

}

/// One level of an RGB pyramid.
#[derive(Debug, Clone)]
pub struct RgbLevel {
    pub cols: usize,
    pub rows: usize,
    pub origin: [f64; 2],
    pub pixel: f64,
    pub rgb: Vec<u8>,
}

impl RgbLevel {
    /// Bilinear colour at a grid position; None outside.
    pub fn sample(&self, e: f64, n: f64) -> Option<[f32; 3]> {
        let fc = (e - self.origin[0]) / self.pixel - 0.5;
        let fr = (self.origin[1] - n) / self.pixel - 0.5;
        if fc < -0.5 || fr < -0.5 || fc > self.cols as f64 - 0.5 || fr > self.rows as f64 - 0.5 {
            return None;
        }
        let (c0, r0) = (fc.floor().max(0.0) as usize, fr.floor().max(0.0) as usize);
        let (c1, r1) = ((c0 + 1).min(self.cols - 1), (r0 + 1).min(self.rows - 1));
        let (tc, tr) = ((fc - c0 as f64).clamp(0.0, 1.0) as f32, (fr - r0 as f64).clamp(0.0, 1.0) as f32);
        let px = |c: usize, r: usize, k: usize| f32::from(self.rgb[3 * (r * self.cols + c) + k]);
        let mut out = [0.0; 3];
        for (k, o) in out.iter_mut().enumerate() {
            let top = px(c0, r0, k) * (1.0 - tc) + px(c1, r0, k) * tc;
            let bottom = px(c0, r1, k) * (1.0 - tc) + px(c1, r1, k) * tc;
            *o = top * (1.0 - tr) + bottom * tr;
        }
        Some(out)
    }

    fn halve(&self) -> Self {
        let (cols, rows) = (self.cols.div_ceil(2), self.rows.div_ceil(2));
        let mut rgb = vec![0u8; 3 * cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let (mut sum, mut n) = ([0u32; 3], 0u32);
                for (dc, dr) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let (cc, rr) = ((2 * c + dc).min(self.cols - 1), (2 * r + dr).min(self.rows - 1));
                    let k = 3 * (rr * self.cols + cc);
                    for (s, &v) in sum.iter_mut().zip(&self.rgb[k..k + 3]) {
                        *s += u32::from(v);
                    }
                    n += 1;
                }
                let k = 3 * (r * cols + c);
                for (o, s) in rgb[k..k + 3].iter_mut().zip(sum) {
                    *o = ((s + n / 2) / n) as u8;
                }
            }
        }
        Self { cols, rows, origin: self.origin, pixel: 2.0 * self.pixel, rgb }
    }
}

/// The aerial photo at every power-of-two resolution.
#[derive(Debug, Clone)]
pub struct RgbPyramid {
    pub levels: Vec<RgbLevel>,
}

impl RgbPyramid {
    pub fn of_photo(p: &Photo) -> Self {
        let mut levels = vec![RgbLevel { cols: p.cols, rows: p.rows, origin: [p.origin.0, p.origin.1], pixel: p.pixel, rgb: p.rgb.clone() }];
        while let Some(last) = levels.last().filter(|l| l.cols > 1 || l.rows > 1) {
            let next = last.halve();
            levels.push(next);
        }
        Self { levels }
    }

    pub fn level(&self, res: f64) -> &RgbLevel {
        let mut best = &self.levels[0];
        for l in &self.levels {
            if l.pixel <= res * 1.0001 {
                best = l;
            }
        }
        best
    }
}

/// What a cache entry holds.
#[derive(Debug, Clone)]
pub enum Loaded {
    Rgb(Arc<RgbPyramid>),
    Float(Arc<Pyramid>),
}

type Cell = Arc<OnceLock<Result<Loaded, String>>>;

/// Decoded rasters by file (and its modification time), read once.
#[derive(Debug, Default)]
pub struct RasterCache {
    cells: Mutex<HashMap<(PathBuf, Option<u64>), Cell>>,
}

impl RasterCache {
    fn cell(&self, path: &Path) -> Cell {
        let key = (path.to_path_buf(), crate::util::mtime_ms(path));
        let mut cells = self.cells.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        // A file that changed: drop its old entry.
        cells.retain(|(p, m), _| p != &key.0 || *m == key.1);
        Arc::clone(cells.entry(key).or_default())
    }

    /// The photo GeoTIFF at `path`, as a pyramid.
    pub fn photo(&self, path: &Path) -> Result<Arc<RgbPyramid>, String> {
        let cell = self.cell(path);
        let loaded = cell.get_or_init(|| {
            let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let p = Photo::read(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
            Ok(Loaded::Rgb(Arc::new(RgbPyramid::of_photo(&p))))
        });
        match loaded {
            Ok(Loaded::Rgb(p)) => Ok(Arc::clone(p)),
            Ok(Loaded::Float(_)) => Err(format!("{}: not a photo", path.display())),
            Err(e) => Err(e.clone()),
        }
    }

    /// A one-band float GeoTIFF (a ground or surface model), as a pyramid.
    pub fn float(&self, path: &Path) -> Result<Arc<Pyramid>, String> {
        let cell = self.cell(path);
        let loaded = cell.get_or_init(|| {
            let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let r = Raster::read(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
            Ok(Loaded::Float(Arc::new(Pyramid::of_raster(&r))))
        });
        match loaded {
            Ok(Loaded::Float(p)) => Ok(Arc::clone(p)),
            Ok(Loaded::Rgb(_)) => Err(format!("{}: not a float raster", path.display())),
            Err(e) => Err(e.clone()),
        }
    }

    /// A pyramid made by `make` under `key` (a built track's heightmap).
    pub fn float_with(&self, key: &Path, make: impl FnOnce() -> Result<Pyramid, String>) -> Result<Arc<Pyramid>, String> {
        let cell = self.cell(key);
        match cell.get_or_init(|| make().map(|p| Loaded::Float(Arc::new(p)))) {
            Ok(Loaded::Float(p)) => Ok(Arc::clone(p)),
            Ok(Loaded::Rgb(_)) => Err("not a float raster".into()),
            Err(e) => Err(e.clone()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each level halves the resolution, averages the pixels with data and
    /// keeps the corner; sampling picks the coarsest level not coarser
    /// than asked.
    #[test]
    fn pyramids_average_down() {
        let base = Level { cols: 4, rows: 2, origin: [10.0, 20.0], pixel: 0.5, data: vec![1.0, 3.0, 5.0, f32::NAN, 1.0, 3.0, 5.0, 7.0] };
        let p = Pyramid::from_level(base);
        assert_eq!(p.levels.len(), 3);
        assert_eq!(p.levels[1].data, vec![2.0, 17.0 / 3.0]);
        assert_eq!(p.levels[1].pixel, 1.0);
        assert_eq!(p.levels[2].cols, 1);
        assert_eq!(p.level(0.7).pixel, 0.5);
        assert_eq!(p.level(1.0).pixel, 1.0);
        assert_eq!(p.level(100.0).pixel, 2.0);
        // Pixel (0, 0)'s centre is (10.25, 19.75).
        assert_eq!(p.levels[0].sample(10.25, 19.75), Some(1.0));
        assert_eq!(p.levels[0].sample(10.5, 19.75), Some(2.0));
        assert_eq!(p.levels[0].sample(9.0, 19.75), None);
        let photo = Photo::blank(3, 3, (0.0, 3.0), 1.0, None);
        let rp = RgbPyramid::of_photo(&photo);
        assert_eq!(rp.levels.iter().map(|l| l.cols).collect::<Vec<_>>(), [3, 2, 1]);
    }
}
