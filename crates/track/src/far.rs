//! Measured far land (APE-130): the ground, canopy and land use kilometres
//! round a circuit, and its hedges, from coarse LiDAR and OpenStreetMap
//! (built by `track-import` from a recipe's `[far]` table), for
//! [`crate::horizon`] to draw in place of its made-up land.
//!
//! A far file (`<venue>.far.toml`, with its samples in `<venue>.far` next
//! to it) is on the British National Grid with heights above Ordnance
//! Datum, so the layouts of one venue share it; each layout's scenery file
//! names it and says where its own frame is (`[far]` in
//! `<track>.scenery.toml`, [`FarRef`]). It is drawn only: it is not part of
//! the track's data digest, and nothing the physics touches comes from it.
//!
//! The samples are a grid, row by row from the south-west (x east, then y
//! north), four bytes each: the ground (`i16`, little-endian, x `scale` m
//! above Ordnance Datum), the canopy over it (`u8`, x `canopy_scale` m;
//! zero where no trees stand) and the land (`u8`: its use in the low four
//! bits, [`LandUse`], and a tone in the high four, the same over one
//! mapped area so each field reads as one).

use crate::TrackError;
use serde::Deserialize;
use std::path::Path;

/// What a far sample's land is (the low four bits of its land byte).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum LandUse {
    /// Nothing mapped there.
    Unmapped = 0,
    /// Grass: meadow, pasture, parks, greens.
    Pasture = 1,
    /// Farmland: a crop or the plough.
    Arable = 2,
    /// Woods and forest.
    Wood = 3,
    /// Orchards, vineyards, nurseries.
    Orchard = 4,
    /// Houses, works, yards, railways.
    Built = 5,
    /// Quarries and landfill: bare earth or chalk.
    Bare = 6,
    /// Reservoirs and basins.
    Water = 7,
}

impl LandUse {
    pub fn from_code(code: u8) -> Self {
        match code & 0x0F {
            1 => Self::Pasture,
            2 => Self::Arable,
            3 => Self::Wood,
            4 => Self::Orchard,
            5 => Self::Built,
            6 => Self::Bare,
            7 => Self::Water,
            _ => Self::Unmapped,
        }
    }
}

/// `<venue>.far.toml`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FarFile {
    /// The samples' file, relative to this file's directory.
    pub file: String,
    /// National Grid easting and northing of sample (0, 0) [m].
    pub origin: [f64; 2],
    /// Sample spacing [m].
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    /// Metres per unit of the ground and of the canopy.
    pub scale: f64,
    pub canopy_scale: f64,
    /// Hedges: lines of [x, y] [m] from `origin`.
    #[serde(default)]
    pub hedges: Vec<Vec<[f64; 2]>>,
    /// Trees standing in them: [x, y, height] [m] from `origin`.
    #[serde(default)]
    pub hedge_trees: Vec<[f64; 3]>,
}

/// `[far]` in a scenery file: the far file, and where the track's frame
/// is on it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FarRef {
    /// The far file, relative to the scenery file's directory.
    pub file: String,
    /// National Grid easting and northing of the track frame's origin and
    /// its height above Ordnance Datum [m] (the track file's `Frame:`).
    pub frame: [f64; 3],
}

/// The far land in a track's frame.
#[derive(Clone, PartialEq, Default)]
pub struct FarLand {
    /// Where sample (0, 0) is [m].
    pub origin: [f64; 2],
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    /// The ground [m, track frame], the canopy over it [m] and the land
    /// byte, per sample.
    pub ground: Vec<f32>,
    pub canopy: Vec<f32>,
    pub land: Vec<u8>,
    /// Hedges: lines of [x, y] [m].
    pub hedges: Vec<Vec<[f64; 2]>>,
    /// Trees in them: [x, y, height] [m].
    pub hedge_trees: Vec<[f64; 3]>,
}

impl std::fmt::Debug for FarLand {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FarLand {{ {} x {} at {} m from {:?}, {} hedges }}", self.cols, self.rows, self.cell, self.origin, self.hedges.len())
    }
}

/// Bytes per sample.
pub const SAMPLE_BYTES: usize = 4;

/// The samples' bytes: ground [m above OD], canopy [m] and land byte per
/// sample.
pub fn encode(ground: &[f64], canopy: &[f64], land: &[u8], scale: f64, canopy_scale: f64) -> Vec<u8> {
    let mut out = Vec::with_capacity(ground.len() * SAMPLE_BYTES);
    for ((&z, &c), &l) in ground.iter().zip(canopy).zip(land) {
        out.extend(((z / scale).round().clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16).to_le_bytes());
        out.push((c / canopy_scale).round().clamp(0.0, 255.0) as u8);
        out.push(l);
    }
    out
}

impl FarLand {
    /// The far land a scenery file's `[far]` names (`dir`: the scenery
    /// file's directory).
    pub fn load(dir: &Path, far: &FarRef) -> Result<Self, TrackError> {
        let path = dir.join(&far.file);
        let text = std::fs::read_to_string(&path).map_err(TrackError::Io)?;
        let file: FarFile = toml::from_str(&text).map_err(TrackError::Parse)?;
        let bytes = std::fs::read(path.parent().unwrap_or(Path::new(".")).join(&file.file)).map_err(TrackError::Io)?;
        Self::from_file(&file, &bytes, far.frame).map_err(TrackError::Invalid)
    }

    /// From a far file and its samples, in the frame whose origin is at
    /// `frame` (easting, northing, height above OD).
    pub fn from_file(file: &FarFile, bytes: &[u8], frame: [f64; 3]) -> Result<Self, String> {
        let n = file.cols * file.rows;
        if file.cols < 2 || file.rows < 2 || !file.cell.is_finite() || file.cell <= 0.0 {
            return Err(format!("far land: {} x {} samples {} m apart", file.cols, file.rows, file.cell));
        }
        if bytes.len() != n * SAMPLE_BYTES {
            return Err(format!("far land: {} bytes for {} x {} samples (need {})", bytes.len(), file.cols, file.rows, n * SAMPLE_BYTES));
        }
        let mut land = Self {
            origin: [file.origin[0] - frame[0], file.origin[1] - frame[1]],
            cell: file.cell,
            cols: file.cols,
            rows: file.rows,
            ground: Vec::with_capacity(n),
            canopy: Vec::with_capacity(n),
            land: Vec::with_capacity(n),
            ..Self::default()
        };
        for s in bytes.chunks_exact(SAMPLE_BYTES) {
            land.ground.push((f64::from(i16::from_le_bytes([s[0], s[1]])) * file.scale - frame[2]) as f32);
            land.canopy.push((f64::from(s[2]) * file.canopy_scale) as f32);
            land.land.push(s[3]);
        }
        let shift = |p: [f64; 2]| [p[0] + land.origin[0], p[1] + land.origin[1]];
        land.hedges = file.hedges.iter().map(|h| h.iter().map(|&p| shift(p)).collect()).collect();
        land.hedge_trees = file.hedge_trees.iter().map(|t| {
            let [x, y] = shift([t[0], t[1]]);
            [x, y, t[2]]
        }).collect();
        Ok(land)
    }

    /// Sample (i, j)'s position [m].
    pub fn position(&self, i: usize, j: usize) -> [f64; 2] {
        [self.origin[0] + i as f64 * self.cell, self.origin[1] + j as f64 * self.cell]
    }

    /// The extent of the samples [x0, y0, x1, y1] [m].
    pub fn extent(&self) -> [f64; 4] {
        let [x1, y1] = self.position(self.cols - 1, self.rows - 1);
        [self.origin[0], self.origin[1], x1, y1]
    }

    pub fn index(&self, i: usize, j: usize) -> usize {
        j * self.cols + i
    }

    /// Sample (i, j)'s land.
    pub fn land_use(&self, i: usize, j: usize) -> (LandUse, u8) {
        let l = self.land[self.index(i, j)];
        (LandUse::from_code(l), l >> 4)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Samples go through the bytes and into a track's frame.
    #[test]
    fn far_land_round_trips_into_the_frame() {
        let file = FarFile {
            file: "x.far".into(),
            origin: [1000.0, 2000.0],
            cell: 20.0,
            cols: 3,
            rows: 2,
            scale: 0.05,
            canopy_scale: 0.25,
            hedges: vec![vec![[10.0, 0.0], [30.0, 5.0]]],
            hedge_trees: vec![[20.0, 2.0, 11.0]],
        };
        let ground = [100.0, 101.05, 99.9, 120.0, 80.0, 100.0];
        let canopy = [0.0, 12.5, 0.0, 30.0, 0.0, 70.0];
        let land = [0x11, 0x23, 0x03, 0x05, 0x00, 0xF7];
        let bytes = encode(&ground, &canopy, &land, 0.05, 0.25);
        assert_eq!(bytes.len(), 6 * SAMPLE_BYTES);
        let f = FarLand::from_file(&file, &bytes, [1100.0, 1900.0, 90.0]).unwrap();
        assert_eq!(f.origin, [-100.0, 100.0]);
        assert_eq!(f.position(2, 1), [-60.0, 120.0]);
        assert!((f64::from(f.ground[1]) - 11.05).abs() < 1e-4 && (f64::from(f.ground[4]) + 10.0).abs() < 1e-4);
        assert_eq!(f.canopy[1], 12.5);
        assert_eq!(f.canopy[5], 63.75, "the canopy tops out at 255 units");
        assert_eq!(f.land_use(1, 0), (LandUse::Wood, 2));
        assert_eq!(f.land_use(2, 1), (LandUse::Water, 15));
        assert_eq!(f.hedges, vec![vec![[-90.0, 100.0], [-70.0, 105.0]]]);
        assert_eq!(f.hedge_trees, vec![[-80.0, 102.0, 11.0]]);
        assert!(FarLand::from_file(&file, &bytes[4..], [0.0; 3]).is_err());
    }
}
