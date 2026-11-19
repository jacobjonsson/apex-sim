//! Measured far land (APE-130): the ground, canopy and land use kilometres
//! round a circuit, and its hedges, from coarse LiDAR and OpenStreetMap
//! (built by the importer, `track-editor build --apply`, from a recipe's `[far]` table), for
//! [`crate::horizon`] to draw in place of its made-up land.
//!
//! A far file (`<venue>.far.toml`, with its samples in `<venue>.far` next
//! to it) is on its terrain source's grid with heights above its datum
//! (the British National Grid and Ordnance Datum; RD New and NAP for
//! AHN4's, APE-355; elsewhere Copernicus GLO-30 on the track's UTM zone,
//! moved onto the track's datum, its canopy the mapped woods' alone,
//! APE-418), so the layouts of one venue share it; each layout's scenery file
//! names it and says where its own frame is (`[far]` in
//! `<track>.scenery.toml`, [`FarRef`]). It is drawn only: it is not part of
//! the track's data digest, and nothing the physics touches comes from it.
//!
//! The samples are a grid, row by row from the south-west (x east, then y
//! north), four bytes each: the ground (`i16`, little-endian, x `scale` m
//! above the datum), the canopy over it (`u8`, x `canopy_scale` m;
//! zero where no trees stand) and the land (`u8`: its use in the low four
//! bits, [`LandUse`], and a tone in the high four, the same over one
//! mapped area so each field reads as one).
//!
//! The villages and roads (APE-154): after the samples, `buildings`
//! records of [`BUILDING_BYTES`] each, one block per mapped footprint
//! ([`FarBuilding`]: its oriented rectangle and roof height, little-endian
//! u16 and u8 fields); the major roads are lines in the far file
//! ([`Road`]), a bridge's with its deck's heights (APE-160).
//!
//! The sea (APE-355): where the grid reaches it, the far file gives its
//! level (`sea`), and its samples are water at that level
//! ([`FarLand::is_sea`]); `horizon` runs it on beyond the grid.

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
    /// Water: the sea, lakes, reservoirs and basins.
    Water = 7,
    /// Sand: beaches and the dunes' bare sand (APE-355).
    Sand = 8,
    /// The dunes' grassland and heath (APE-361): marram grass, heather,
    /// dry dune grass; grey-green, straw in summer.
    Dune = 9,
    /// Low scrub (APE-361): the dunes' sea buckthorn, creeping willow and
    /// bramble, dark olive.
    Scrub = 10,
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
            8 => Self::Sand,
            9 => Self::Dune,
            10 => Self::Scrub,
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
    /// Easting and northing of sample (0, 0) on the source's grid (the
    /// British National Grid, RD New for AHN4) [m].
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
    /// Building records after the samples (APE-154).
    #[serde(default)]
    pub buildings: usize,
    /// The major roads: [x, y] [m] from `origin`.
    #[serde(default)]
    pub roads: Vec<Road>,
    /// The sea's level above the datum [m], when the grid reaches the sea
    /// (APE-355): its samples are water at this height, and it runs on
    /// beyond the grid's edge where they meet it.
    #[serde(default)]
    pub sea: Option<f64>,
    /// The canopy is the mapped woods' alone (APE-418): the ground and the
    /// surface came from one surface model (Copernicus GLO-30), which
    /// shows no lone tree or hedge.
    #[serde(default)]
    pub woods_only: bool,
}

/// A major road on the far land (APE-154): its line and width, and on a
/// bridge (APE-160) its deck's height.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Road {
    /// Its carriageway's width [m].
    pub width: f64,
    /// Its line, [x, y] [m].
    pub line: Vec<[f64; 2]>,
    /// A bridge's deck at each point of its line [m]: above the datum
    /// in the far file, in the track's frame in [`FarLand`]; empty on the
    /// ground (the road lies on it).
    #[serde(default)]
    pub deck: Vec<f64>,
}

/// A building on the far land (APE-154): a block over the rectangle that
/// stands for its footprint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FarBuilding {
    /// The rectangle's middle [m].
    pub centre: [f64; 2],
    /// Half its length (along `angle`) and half its width [m].
    pub half: [f64; 2],
    /// Its length's direction, counter-clockwise from +x [rad], 0..pi.
    pub angle: f64,
    /// Its roof's top over the ground [m].
    pub height: f64,
    /// Whether that height is the LiDAR's (else guessed from its size).
    pub measured: bool,
}

/// Bytes per building record: x, y (u16, 0.2 m from the far file's
/// origin), half length and half width (u16, 0.05 m), angle (u16, pi /
/// 65536), height (u8, 0.25 m), flags (u8: 1, measured).
pub const BUILDING_BYTES: usize = 12;
const BUILDING_XY: f64 = 0.2;
const BUILDING_HALF: f64 = 0.05;
const BUILDING_HEIGHT: f64 = 0.25;

/// Whether a building can be stored ([`encode_buildings`]): on the grid
/// (from its origin) and under 3 km long.
pub fn building_fits(b: &FarBuilding) -> bool {
    let top = 65535.0 * BUILDING_XY;
    (0.0..top).contains(&b.centre[0]) && (0.0..top).contains(&b.centre[1]) && b.half.iter().all(|&h| h > 0.0 && h < 65535.0 * BUILDING_HALF)
}

/// The building records' bytes (positions from the far file's origin);
/// those that do not fit ([`building_fits`]) are left out.
pub fn encode_buildings(buildings: &[FarBuilding]) -> Vec<u8> {
    let mut out = Vec::with_capacity(buildings.len() * BUILDING_BYTES);
    for b in buildings.iter().filter(|b| building_fits(b)) {
        let u16_of = |v: f64| (v.round().clamp(0.0, 65535.0) as u16).to_le_bytes();
        out.extend(u16_of(b.centre[0] / BUILDING_XY));
        out.extend(u16_of(b.centre[1] / BUILDING_XY));
        out.extend(u16_of(b.half[0] / BUILDING_HALF));
        out.extend(u16_of(b.half[1] / BUILDING_HALF));
        let angle = (b.angle.rem_euclid(std::f64::consts::PI) / std::f64::consts::PI * 65536.0).round() as u32 % 65536;
        out.extend((angle as u16).to_le_bytes());
        out.push((b.height / BUILDING_HEIGHT).round().clamp(1.0, 255.0) as u8);
        out.push(u8::from(b.measured));
    }
    out
}

fn decode_building(s: &[u8]) -> FarBuilding {
    let u = |k: usize| f64::from(u16::from_le_bytes([s[k], s[k + 1]]));
    FarBuilding {
        centre: [u(0) * BUILDING_XY, u(2) * BUILDING_XY],
        half: [u(4) * BUILDING_HALF, u(6) * BUILDING_HALF],
        angle: u(8) * std::f64::consts::PI / 65536.0,
        height: f64::from(s[10]) * BUILDING_HEIGHT,
        measured: s[11] & 1 != 0,
    }
}

/// `[far]` in a scenery file: the far file, and where the track's frame
/// is on it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FarRef {
    /// The far file, relative to the scenery file's directory.
    pub file: String,
    /// Easting and northing of the track frame's origin on the far file's
    /// grid and its height above its datum [m] (the track file's `Frame:`).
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
    /// The buildings (APE-154), their centres [m].
    pub buildings: Vec<FarBuilding>,
    /// The major roads, their lines [m].
    pub roads: Vec<Road>,
    /// The sea's level [m, track frame], when the grid reaches it (APE-355).
    pub sea: Option<f32>,
    /// The canopy is the mapped woods' alone ([`FarFile::woods_only`]).
    pub woods_only: bool,
}

impl std::fmt::Debug for FarLand {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "FarLand {{ {} x {} at {} m from {:?}, {} hedges, {} buildings, {} roads }}",
            self.cols,
            self.rows,
            self.cell,
            self.origin,
            self.hedges.len(),
            self.buildings.len(),
            self.roads.len()
        )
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
        let need = n * SAMPLE_BYTES + file.buildings * BUILDING_BYTES;
        if bytes.len() != need {
            return Err(format!("far land: {} bytes for {} x {} samples and {} buildings (need {need})", bytes.len(), file.cols, file.rows, file.buildings));
        }
        let (bytes, records) = bytes.split_at(n * SAMPLE_BYTES);
        let mut land = Self {
            origin: [file.origin[0] - frame[0], file.origin[1] - frame[1]],
            cell: file.cell,
            cols: file.cols,
            rows: file.rows,
            ground: Vec::with_capacity(n),
            canopy: Vec::with_capacity(n),
            land: Vec::with_capacity(n),
            sea: file.sea.map(|z| (z - frame[2]) as f32),
            woods_only: file.woods_only,
            ..Self::default()
        };
        for s in bytes.as_chunks::<SAMPLE_BYTES>().0 {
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
        land.buildings = records
            .as_chunks::<BUILDING_BYTES>().0.iter()
            .map(|r| {
                let b = decode_building(r);
                FarBuilding { centre: shift(b.centre), ..b }
            })
            .collect();
        for r in &file.roads {
            if !r.deck.is_empty() && r.deck.len() != r.line.len() {
                return Err(format!("far land: a bridge with {} points and {} deck heights", r.line.len(), r.deck.len()));
            }
        }
        land.roads = file
            .roads
            .iter()
            .map(|r| Road { width: r.width, line: r.line.iter().map(|&p| shift(p)).collect(), deck: r.deck.iter().map(|&z| z - frame[2]).collect() })
            .collect();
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

    /// Whether sample (i, j) is the sea (APE-355): water at the sea's level
    /// (within the samples' rounding).
    pub fn is_sea(&self, i: usize, j: usize) -> bool {
        let k = self.index(i, j);
        self.sea.is_some_and(|s| LandUse::from_code(self.land[k]) == LandUse::Water && (self.ground[k] - s).abs() < 0.03)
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
            buildings: 0,
            roads: vec![
                Road { width: 7.5, line: vec![[0.0, 0.0], [40.0, 20.0]], deck: Vec::new() },
                Road { width: 9.0, line: vec![[0.0, 0.0], [40.0, 20.0]], deck: vec![101.0, 103.5] },
            ],
            sea: None,
            woods_only: false,
        };
        assert!(FarLand::from_file(&FarFile { woods_only: true, ..file.clone() }, &encode(&[0.0; 6], &[0.0; 6], &[0; 6], 0.05, 0.25), [0.0; 3]).unwrap().woods_only);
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
        assert_eq!(
            f.roads,
            vec![
                Road { width: 7.5, line: vec![[-100.0, 100.0], [-60.0, 120.0]], deck: Vec::new() },
                // A bridge (APE-160): its deck into the frame too.
                Road { width: 9.0, line: vec![[-100.0, 100.0], [-60.0, 120.0]], deck: vec![11.0, 13.5] },
            ]
        );
        assert!(f.buildings.is_empty());
        assert!(FarLand::from_file(&file, &bytes[4..], [0.0; 3]).is_err());
        // The sea (APE-355): its level into the frame; its samples water
        // at that level, not water elsewhere nor land at it.
        assert!(f.sea.is_none() && !f.is_sea(2, 1));
        let f = FarLand::from_file(&FarFile { sea: Some(100.0), ..file.clone() }, &bytes, [1100.0, 1900.0, 90.0]).unwrap();
        assert_eq!(f.sea, Some(10.0));
        assert!(f.is_sea(2, 1) && !f.is_sea(0, 0) && !f.is_sea(2, 0));
        assert_eq!(LandUse::from_code(0x58), LandUse::Sand);

        // Buildings (APE-154) after the samples, to their units.
        let houses = [
            FarBuilding { centre: [12.3, 45.6], half: [5.0, 3.5], angle: 2.0, height: 7.6, measured: true },
            FarBuilding { centre: [4000.0, 9.9], half: [60.0, 21.05], angle: 0.0, height: 11.0, measured: false },
            FarBuilding { centre: [-5.0, 10.0], half: [5.0, 3.0], angle: 0.0, height: 7.0, measured: false },
        ];
        let mut with = bytes.clone();
        with.extend(encode_buildings(&houses));
        assert_eq!(with.len(), bytes.len() + 2 * BUILDING_BYTES, "the one off the grid is left out");
        let f = FarLand::from_file(&FarFile { buildings: 2, ..file.clone() }, &with, [1100.0, 1900.0, 90.0]).unwrap();
        assert_eq!(f.buildings.len(), 2);
        let b = f.buildings[0];
        assert!((b.centre[0] + 87.7).abs() < 0.11 && (b.centre[1] - 145.6).abs() < 0.11, "{b:?}");
        assert!((b.half[0] - 5.0).abs() < 0.03 && (b.half[1] - 3.5).abs() < 0.03 && (b.angle - 2.0).abs() < 1e-4, "{b:?}");
        assert!((b.height - 7.5).abs() < 1e-9 && b.measured, "{b:?}");
        assert!(!f.buildings[1].measured && (f.buildings[1].half[1] - 21.05).abs() < 0.03);
        assert!(FarLand::from_file(&FarFile { buildings: 3, ..file.clone() }, &with, [0.0; 3]).is_err());
        // A bridge's deck: a height per point.
        let mut bad = file;
        bad.roads[1].deck.pop();
        assert!(FarLand::from_file(&bad, &bytes, [0.0; 3]).is_err());
    }
}
