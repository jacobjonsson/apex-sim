#![deny(clippy::disallowed_methods)]
use apex_core::fmath::PortableMath;
pub mod bends;
pub mod caster;
pub mod checks;
pub mod far;
mod library;
pub mod horizon;
mod min_time;
mod nearest;
pub mod racing_line;
pub mod region;
pub mod scenery;
mod spline;
mod terrain;
mod terrain_mesh;
mod runoff;
mod timing;
pub mod validate;

pub use library::{Selection, TrackEntry, TrackLibrary};
pub use runoff::{Runoff, RunoffProfile};
pub use min_time::Refinement;
pub use racing_line::{AxleGrip, GripLimits, RacingLine, SpeedProfile};
pub use region::GroundRegion;
pub use scenery::Scenery;
pub use terrain::{HEIGHTMAP_FADE, Terrain};
pub use timing::{
    InvalidReason, Invalidation, Lap, LapInProgress, LapTimer, LimitStatus, SECTORS, SectorSplit, TimingEvents, WheelContacts,
};

use apex_core::digest::{Fnv64, debug_digest};
use apex_core::math::Vec3;
use apex_core::surface::{Surface, SurfaceContact, SurfaceProperties};
use serde::Deserialize;
use spline::Knot;
use std::f64::consts::{PI, TAU};
use std::path::Path;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackDefinition {
    pub name: String,
    pub width: f64,
    #[serde(default = "defaults::kerb_width")]
    pub kerb_width: f64,
    #[serde(default = "defaults::verge_width")]
    pub verge_width: f64,
    #[serde(default = "defaults::kerb_radius")]
    pub kerb_radius: f64,
    #[serde(default = "defaults::roughness")]
    pub roughness: f64,
    #[serde(default = "defaults::spacing")]
    pub spacing: f64,
    #[serde(default = "defaults::grid_offset")]
    pub grid_offset: f64,
    #[serde(default = "defaults::terrain")]
    pub terrain: bool,
    #[serde(default)]
    pub sectors: Vec<f64>,
    #[serde(default)]
    pub surface: SurfaceConditions,
    #[serde(default)]
    pub heightmap: Option<HeightmapDefinition>,
    #[serde(default)]
    pub pit_lane: Option<PitLaneDefinition>,
    #[serde(default)]
    pub runoff: Vec<RunoffDefinition>,
    #[serde(default, rename = "kerb")]
    pub kerbs: Vec<KerbDefinition>,
    pub points: Vec<Vec<f64>>,
    #[serde(default)]
    pub profile: Vec<[f64; PROFILE_KNOTS]>,
}

pub const PROFILE_KNOTS: usize = 5;

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeightmapDefinition {
    pub file: String,
    pub origin: [f64; 2],
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    #[serde(default = "defaults::heightmap_scale")]
    pub scale: f64,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PitLaneDefinition {
    #[serde(default = "defaults::pit_width")]
    pub width: f64,
    pub points: Vec<Vec<f64>>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunoffDefinition {
    pub surface: RunoffSurface,
    pub side: RunoffSide,
    pub from: f64,
    pub to: f64,
    pub depth: RunoffProfile,
    #[serde(default)]
    pub paved: Option<RunoffProfile>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSurface {
    Gravel,
    Asphalt,
}

impl RunoffSurface {
    pub fn name(self) -> &'static str {
        match self {
            Self::Gravel => "gravel",
            Self::Asphalt => "asphalt",
        }
    }

    pub fn material(self) -> Material {
        match self {
            Self::Gravel => Material::Gravel,
            Self::Asphalt => Material::RunoffAsphalt,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSide {
    Left,
    Right,
    Both,
}

impl RunoffSide {
    pub fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
            Self::Both => "both",
        }
    }

    fn sides(self) -> &'static [usize] {
        match self {
            Self::Right => &[0],
            Self::Left => &[1],
            Self::Both => &[0, 1],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KerbDefinition {
    pub side: RunoffSide,
    pub from: f64,
    pub to: f64,
    #[serde(default)]
    pub width: Option<f64>,
    #[serde(default)]
    pub kind: KerbKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KerbKind {
    #[default]
    Raised,
    Flat,
}

impl KerbKind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Raised => "raised",
            Self::Flat => "flat",
        }
    }

    pub fn height(self) -> f64 {
        match self {
            Self::Raised => KERB_HEIGHT,
            Self::Flat => FLAT_KERB_HEIGHT,
        }
    }

    fn ridge(self) -> f64 {
        match self {
            Self::Raised => KERB_RIDGE,
            Self::Flat => 0.0,
        }
    }

    fn paint(self) -> (f64, [[f32; 3]; 2]) {
        match self {
            Self::Raised => (STRIPE, [[0.55, 0.03, 0.02], [0.7, 0.7, 0.68]]),
            Self::Flat => (FLAT_KERB_BLOCK, [[0.62, 0.2, 0.02], [0.7, 0.7, 0.68]]),
        }
    }
}

pub const KERB_WIDTH: [f64; 2] = [0.3, 4.0];


const TRIANGLE_GRID_CELL: f64 = 2.0;
const RUNOFF_DEPTH: [f64; 2] = [1.0, 200.0];
pub const RUNOFF_END_RAMP: f64 = 4.0;
const RUNOFF_GROUND_BLEND: f64 = 10.0;

mod defaults {
    pub fn pit_width() -> f64 {
        10.0
    }
    pub fn kerb_width() -> f64 {
        1.2
    }
    pub fn verge_width() -> f64 {
        14.0
    }
    pub fn kerb_radius() -> f64 {
        130.0
    }
    pub fn roughness() -> f64 {
        0.0015
    }
    pub fn spacing() -> f64 {
        1.0
    }
    pub fn grid_offset() -> f64 {
        15.0
    }
    pub fn terrain() -> bool {
        true
    }
    pub fn heightmap_scale() -> f64 {
        0.01
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SurfaceConditions {
    pub line_grip: f64,
    pub wetness: f64,
}

impl Default for SurfaceConditions {
    fn default() -> Self {
        Self { line_grip: DEFAULT_LINE_GRIP, wetness: 0.0 }
    }
}

pub const DEFAULT_LINE_GRIP: f64 = 0.9;
pub const LINE_WET_RATIO: f64 = 0.58;

pub fn wet_blend(wetness: f64) -> f64 {
    let w = wetness.clamp(0.0, 1.0);
    1.0 - (1.0 - w) * (1.0 - w)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Material {
    Asphalt,
    Line,
    Kerb,
    Grass,
    Gravel,
    RunoffAsphalt,
}

impl Material {
    pub const ALL: [Self; 6] = [Self::Asphalt, Self::Line, Self::Kerb, Self::Grass, Self::Gravel, Self::RunoffAsphalt];

    pub fn properties(self) -> SurfaceProperties {
        match self {
            Self::Asphalt => SurfaceProperties::ASPHALT,
            Self::Line => SurfaceProperties { grip: DEFAULT_LINE_GRIP, rolling_resistance: 0.0 },
            Self::Kerb => SurfaceProperties { grip: 0.85, rolling_resistance: 0.0 },
            Self::Grass => SurfaceProperties { grip: 0.55, rolling_resistance: 0.04 },
            Self::Gravel => SurfaceProperties { grip: 0.45, rolling_resistance: 0.25 },
            Self::RunoffAsphalt => SurfaceProperties { grip: 0.95, rolling_resistance: 0.0 },
        }
    }

    pub fn takes_marks(self) -> bool {
        matches!(self, Self::Asphalt | Self::Line | Self::Kerb | Self::RunoffAsphalt)
    }

    pub fn wet_ratio(self) -> f64 {
        match self {
            Self::Asphalt | Self::RunoffAsphalt => 0.70,
            Self::Line => LINE_WET_RATIO,
            Self::Kerb => 0.50 / 0.85,
            Self::Grass => 0.30 / 0.55,
            Self::Gravel => 0.40 / 0.45,
        }
    }

    fn roughness_scale(self) -> f64 {
        match self {
            Self::Asphalt | Self::Line | Self::RunoffAsphalt => 1.0,
            Self::Kerb => 0.5,
            Self::Grass => 8.0,
            Self::Gravel => 5.0,
        }
    }
}

fn material_table(conditions: &SurfaceConditions) -> [SurfaceProperties; Material::ALL.len()] {
    let blend = wet_blend(conditions.wetness);
    Material::ALL.map(|m| {
        let mut p = m.properties();
        if m == Material::Line {
            p.grip = conditions.line_grip;
        }
        p.grip *= 1.0 - blend * (1.0 - m.wet_ratio());
        p
    })
}

const KERB_HEIGHT: f64 = 0.03;
const FLAT_KERB_HEIGHT: f64 = 0.01;
const FLAT_KERB_BLOCK: f64 = 7.0;
const KERB_RAMP: f64 = 0.25;
const KERB_RIDGE: f64 = 0.006;
const KERB_RIDGE_LENGTH: f64 = 0.5;
const KERB_END_RAMP: f64 = 4.0;
const KERB_EXIT: f64 = 12.0;
const KERB_MERGE: f64 = 15.0;
const GRASS_DROP: f64 = 0.03;
const GRAVEL_DROP: f64 = 0.06;
const GRAVEL_COLOR: [f32; 3] = [0.25, 0.215, 0.16];
const RUNOFF_ASPHALT_COLOR: [f32; 3] = [0.06, 0.06, 0.064];
const TRACK_MAP_MARGIN: f64 = 0.5;
const LINE_WIDTH: f64 = 0.2;
const VERGE_FLAT: f64 = 3.0;
const TERRAIN_UNDER_TRACK: f64 = 0.15;
const RENDER_TERRAIN_CELL: f64 = 4.0;
const GRASS_COLOR: [f32; 3] = [0.078, 0.105, 0.03];
const ROUGH_GRASS_COLOR: [f32; 3] = [0.066, 0.09, 0.026];
const TERRAIN_COLOR: [f32; 3] = ROUGH_GRASS_COLOR;
const WORN_COLOR: [f32; 3] = [0.10, 0.092, 0.058];
const STRIPE: f64 = 1.0;
pub(crate) const PIT_SKIRT: f64 = 1.0;
const PIT_WALL_ROOM: f64 = PIT_SKIRT;
const PIT_MIN_STRIP: f64 = 0.5;
const PIT_SKIRT_MIN: f64 = 0.05;
pub(crate) const PIT_TIGHT_STRIP: f64 = KERB_RAMP + 0.1;
const PIT_VERGE_TAPER: f64 = 0.5;
const VERGE_DROP_MIN_WIDTH: f64 = 0.1;
const VERGE_SLOPE_MIN_WIDTH: f64 = 0.5;
const PIT_KERB_CLEAR: f64 = 1.0;
const PIT_BLEND: f64 = 4.0;
const PIT_END_TOLERANCE: f64 = 0.3;
const PIT_JUMP_NEARER: f64 = 10.0;
const PIT_STRIPS: usize = 12;
const PIT_RING: usize = PIT_STRIPS + 3;
const PIT_RENDER_SINK: f64 = 0.05;
const PIT_RENDER_SINK_REACH: f64 = 0.1;
const PIT_RENDER_OFFSET: f64 = 1.0e4;

#[derive(Debug)]
pub enum TrackError {
    Io(std::io::Error),
    Parse(toml::de::Error),
    Invalid(String),
}

impl std::fmt::Display for TrackError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Parse(e) => write!(f, "{e}"),
            Self::Invalid(m) => write!(f, "{m}"),
        }
    }
}

impl std::error::Error for TrackError {}

#[derive(Debug, Clone, Copy)]
pub struct Station {
    pub s: f64,
    pub centre: Vec3,
    pub tangent: Vec3,
    pub left: Vec3,
    pub bank: f64,
    pub curvature: f64,
    pub half_width: f64,
    pub profile: [f64; PROFILE_KNOTS],
}

impl Station {
    pub fn has_profile(&self) -> bool {
        self.profile != [0.0; PROFILE_KNOTS]
    }

    pub fn profile_height(&self, d: f64) -> f64 {
        if !self.has_profile() {
            return 0.0;
        }
        let x = ((d / self.half_width).clamp(-1.0, 1.0) + 1.0) * 0.5 * (PROFILE_KNOTS - 1) as f64;
        let k = (x.floor() as usize).min(PROFILE_KNOTS - 2);
        self.profile[k] + (self.profile[k + 1] - self.profile[k]) * (x - k as f64)
    }

    fn profile_edge_slope(&self, sign: f64) -> f64 {
        let (edge, inner) = if sign > 0.0 { (PROFILE_KNOTS - 1, PROFILE_KNOTS - 2) } else { (0, 1) };
        (self.profile[edge] - self.profile[inner]) * (PROFILE_KNOTS - 1) as f64 / (2.0 * self.half_width)
    }

    pub fn surface_rise(&self, offset: f64) -> f64 {
        let plane = offset * self.bank.ptan();
        if !self.has_profile() {
            return plane;
        }
        plane + self.profile_height(offset / self.bank.pcos())
    }

    pub fn bank_at(&self, offset: f64) -> f64 {
        if !self.has_profile() {
            return self.bank;
        }
        const SPAN: f64 = 1.0;
        let d = offset / self.bank.pcos();
        let slope = (self.profile_height(d + SPAN) - self.profile_height(d - SPAN)) / (2.0 * SPAN);
        (self.bank.ptan() + slope / self.bank.pcos()).patan()
    }
}

#[derive(Debug, Clone)]
pub struct Lattice {
    pub origin: (f64, f64),
    pub step: f64,
    pub cols: usize,
    pub rows: usize,
    pub z: Vec<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderVertex {
    pub position: Vec3,
    pub normal: Vec3,
    pub color: [f32; 3],
    pub material: Material,
    pub offset: f64,
    pub s: f64,
}

#[derive(Debug, Clone, Copy)]
struct Triangle {
    v: [u32; 3],
    normal: Vec3,
    material: Material,
    second: bool,
    pit: bool,
    felt: Felt,
    rank: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Felt {
    Smooth,
    Facet,
    GroundEdge,
}

#[derive(Debug, Clone, Copy)]
struct Node {
    position: Vec3,
    s: f64,
    normal: Vec3,
    render_drop: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct PitStation {
    pub s: f64,
    pub centre: Vec3,
    pub tangent: Vec3,
    pub left: Vec3,
    pub half_width: f64,
    pub lap_index: usize,
    pub lap_offset: f64,
    pub skirt: [f64; 2],
}

#[derive(Debug, Clone)]
pub struct PitLane {
    stations: Vec<PitStation>,
    length: f64,
    side: f64,
}

impl PitLane {
    pub fn stations(&self) -> &[PitStation] {
        &self.stations
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn side(&self) -> f64 {
        self.side
    }

    pub fn near_edge(&self, k: usize) -> f64 {
        let p = &self.stations[k];
        p.lap_offset * self.side - p.half_width
    }

    fn near_skirt(&self, k: usize, lap_left: Vec3, lateral: f64) -> f64 {
        let p = &self.stations[k];
        if lateral.abs() < p.half_width {
            return PIT_SKIRT;
        }
        p.skirt[facing_lap(p.left, lap_left, lateral)]
    }
}

fn facing_lap(lane_left: Vec3, lap_left: Vec3, lateral: f64) -> usize {
    usize::from(lane_left.dot(lap_left) * lateral < 0.0)
}

fn near_skirt_for_gap(gap: f64) -> f64 {
    if (PIT_SKIRT_MIN + PIT_TIGHT_STRIP..PIT_SKIRT + PIT_MIN_STRIP).contains(&gap) {
        (gap - PIT_MIN_STRIP).max(PIT_SKIRT_MIN).min(gap - PIT_TIGHT_STRIP)
    } else {
        PIT_SKIRT
    }
}

fn lap_strip_floor(room: f64) -> f64 {
    if room < PIT_SKIRT { PIT_TIGHT_STRIP } else { PIT_MIN_STRIP }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Location {
    pub s: f64,
    pub offset: f64,
    pub index: usize,
}

pub const GRID_SLOT_GAP: f64 = 8.0;
pub const GRID_ABREAST: f64 = 2.0;
pub const PIT_BOX_PAST_LINE: f64 = 40.0;
pub const PIT_BOX_CLEAR: f64 = 2.0;
pub const PIT_BOX_FROM_EDGE: f64 = 2.5;

#[derive(Debug)]
pub struct Track {
    pub definition: TrackDefinition,
    stations: Vec<Station>,
    centres: nearest::StationCentres,
    length: f64,
    nodes: Vec<Node>,
    ring: usize,
    triangles: Vec<Triangle>,
    kerbs: Vec<[bool; 2]>,
    kerb_kinds: Vec<[Option<KerbKind>; 2]>,
    kerb_strip: Vec<[f64; 2]>,
    grid: Grid,
    terrain: Terrain,
    sector_starts: [f64; SECTORS],
    materials: [SurfaceProperties; Material::ALL.len()],
    runoff: Vec<[Option<Runoff>; 2]>,
    data_digest: u64,
    pit: Option<PitLane>,
    pit_base: usize,
    pit_near: Vec<[f64; 2]>,
    pit_room: Vec<[f64; 2]>,
    pit_clipped: Vec<[bool; 2]>,
    inner_limit: Vec<[f64; 2]>,
    band: usize,
    ground_edge: Vec<[bool; 2]>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VergeStep {
    pub index: usize,
    pub side: usize,
    pub at: Vec3,
    pub step: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VergeSlope {
    pub max: f64,
    pub s: f64,
    pub side: f64,
    pub p95: f64,
}

const GROUND_STRIPS: usize = 4;
const GROUND_NODES: usize = GROUND_STRIPS - 1;
const PLANE_STRIPS: usize = 11;
const RING: usize = PLANE_STRIPS + 1 + 2 * GROUND_NODES;
const PROFILE_RING: usize = RING + PROFILE_KNOTS - 2;
const MAX_RING: usize = PROFILE_RING + 2;
const PROFILE_LIMIT: f64 = 1.0;
const ACROSS_ABEAM: f64 = 0.5;
const GROUND_EDGE_LIFT: f64 = 0.03;
const GROUND_EDGE_STEP: f64 = 0.5;
const GROUND_EDGE_PIECES: f64 = 8.0;
const FAN_SNAP: f64 = 1e-9;


fn digest_text(digest: &mut Fnv64, text: &str) {
    let mut rest = text;
    while let Some(i) = rest.find("\r\n") {
        digest.bytes(&rest.as_bytes()[..i]);
        digest.bytes(b"\n");
        rest = &rest[i + 2..];
    }
    digest.bytes(rest.as_bytes());
}

impl Track {
    pub fn load(data_dir: &Path, file: &str) -> Result<Self, TrackError> {
        let path = data_dir.join(file);
        let text = std::fs::read_to_string(&path).map_err(TrackError::Io)?;
        let def: TrackDefinition = toml::from_str(&text).map_err(TrackError::Parse)?;
        let mut digest = Fnv64::new();
        digest_text(&mut digest, &text);
        let terrain = match &def.heightmap {
            Some(h) => {
                let dir = path.parent().unwrap_or(Path::new("."));
                let bytes = std::fs::read(dir.join(&h.file)).map_err(TrackError::Io)?;
                digest.bytes(&bytes);
                Some(Terrain::from_heightmap(h, &bytes).map_err(TrackError::Invalid)?)
            }
            None => None,
        };
        let mut track = Self::build_with_terrain(def, terrain)?;
        track.data_digest = digest.finish();
        Ok(track)
    }

    pub fn from_toml_str(text: &str) -> Result<Self, TrackError> {
        let def: TrackDefinition = toml::from_str(text).map_err(TrackError::Parse)?;
        let mut track = Self::build(def)?;
        let mut digest = Fnv64::new();
        digest_text(&mut digest, text);
        track.data_digest = digest.finish();
        Ok(track)
    }

    pub fn data_digest(&self) -> u64 {
        self.data_digest
    }

    pub fn build(def: TrackDefinition) -> Result<Self, TrackError> {
        Self::build_with_terrain(def, None)
    }

    pub fn build_with_terrain(def: TrackDefinition, terrain: Option<Terrain>) -> Result<Self, TrackError> {
        let invalid = |m: String| Err(TrackError::Invalid(m));
        if def.heightmap.is_some() && terrain.is_none() {
            return invalid("[heightmap]: load the track with Track::load (the heightmap file is next to it)".into());
        }
        if def.points.len() < 4 {
            return invalid("a track needs at least 4 points".into());
        }
        if !(def.width > 0.0 && def.kerb_width > 0.0 && def.verge_width > VERGE_FLAT && def.spacing > 0.0) {
            return invalid("width, kerb_width, spacing must be > 0 and verge_width > 3 m".into());
        }
        if !def.profile.is_empty() && def.profile.len() != def.points.len() {
            return invalid(format!("profile: {} rows for {} points (one per point, or none)", def.profile.len(), def.points.len()));
        }
        let mut knots: Vec<[f64; 5 + PROFILE_KNOTS]> = Vec::with_capacity(def.points.len());
        for (i, p) in def.points.iter().enumerate() {
            let knot: Knot = match p.as_slice() {
                [x, y, z] => [*x, *y, *z, 0.0, def.width],
                [x, y, z, bank] => [*x, *y, *z, bank.to_radians(), def.width],
                [x, y, z, bank, width] if *width > 2.0 * LINE_WIDTH => [*x, *y, *z, bank.to_radians(), *width],
                _ => return invalid(format!("point {i}: expected [x, y, z], [x, y, z, bank_deg] or [x, y, z, bank_deg, width > 0.4]")),
            };
            let profile = def.profile.get(i).copied().unwrap_or([0.0; PROFILE_KNOTS]);
            if profile.iter().any(|h| !h.is_finite() || h.abs() > PROFILE_LIMIT) {
                return invalid(format!("profile row {i}: heights must be within {PROFILE_LIMIT} m of the plane"));
            }
            knots.push(std::array::from_fn(|k| if k < 5 { knot[k] } else { profile[k - 5] }));
        }
        let (samples, length) = spline::resample_closed(&knots, def.spacing);
        let sector_starts = match def.sectors.as_slice() {
            [] => [0.0, length / 3.0, 2.0 * length / 3.0],
            &[a, b] if 0.0 < a && a < b && b < length => [0.0, a, b],
            other => return invalid(format!("sectors {other:?}: expected two increasing distances inside the {length:.0} m lap")),
        };
        let SurfaceConditions { line_grip, wetness } = def.surface;
        if !(line_grip > 0.0 && line_grip <= 2.0 && (0.0..=1.0).contains(&wetness)) {
            return invalid(format!("[surface] line_grip {line_grip} must be in (0, 2] and wetness {wetness} in [0, 1]"));
        }
        let n = samples.len();
        let ds = length / n as f64;
        let at = |i: usize| {
            let k = samples[i % n];
            Vec3::new(k[0], k[1], k[2])
        };

        let mut stations: Vec<Station> = samples
            .iter()
            .enumerate()
            .map(|(i, k)| {
                let tangent = (at(i + 1) - at(i + n - 1)).try_normalize().unwrap_or(Vec3::X);
                let left = Vec3::new(-tangent.y, tangent.x, 0.0).try_normalize().unwrap_or(Vec3::Y);
                let profile = std::array::from_fn(|j| k[5 + j]);
                Station { s: i as f64 * ds, centre: at(i), tangent, left, bank: k[3], curvature: 0.0, half_width: 0.5 * k[4], profile }
            })
            .collect();
        let headings: Vec<f64> = stations.iter().map(|st| st.tangent.y.patan2(st.tangent.x)).collect();
        for (i, st) in stations.iter_mut().enumerate() {
            let d = (headings[(i + 1) % n] - headings[(i + n - 1) % n] + PI).rem_euclid(TAU) - PI;
            st.curvature = d / (2.0 * ds);
        }

        let pit = match &def.pit_lane {
            Some(p) => Some(pit_lane(p, &stations, def.spacing).map_err(TrackError::Invalid)?),
            None => None,
        };
        let (pit_near, pit_room) = match &pit {
            Some(p) => pit_beside(p, &stations),
            None => (vec![[f64::INFINITY; 2]; n], vec![[PIT_WALL_ROOM; 2]; n]),
        };

        let mut kerb_kinds = if def.kerbs.is_empty() {
            curvature_kerbs(&stations, ds, def.kerb_radius).into_iter().map(|k| k.map(|on| on.then_some(KerbKind::Raised))).collect()
        } else {
            kerb_stations(&def.kerbs, &stations, length).map_err(TrackError::Invalid)?
        };
        let kerb_width = |i: usize, side: usize| {
            let st = &stations[i];
            def.kerbs
                .iter()
                .filter(|k| k.side.sides().contains(&side) && (st.s - k.from).rem_euclid(length) <= (k.to - k.from).rem_euclid(length))
                .find_map(|k| k.width)
                .unwrap_or(def.kerb_width)
        };
        for (i, near) in pit_near.iter().enumerate() {
            for side in 0..2 {
                if kerb_kinds[i][side].is_some() && near[side] < stations[i].half_width + kerb_width(i, side) + PIT_KERB_CLEAR {
                    kerb_kinds[i][side] = None;
                }
            }
        }
        let kerbs: Vec<[bool; 2]> = kerb_kinds.iter().map(|k| k.map(|k| k.is_some())).collect();

        let runoff = runoff::runoff_stations(&def.runoff, &stations, length).map_err(TrackError::Invalid)?;
        let verge_slope = def.verge_width - VERGE_FLAT;
        let deepest = def.runoff.iter().map(|z| z.depth.deepest()).fold(VERGE_FLAT, f64::max);

        let ramp = (KERB_END_RAMP / ds).ceil() as isize;
        let kerb_height: Vec<[f64; 2]> = (0..n as isize)
            .map(|i| {
                std::array::from_fn(|side| {
                    if !kerbs[i as usize][side] {
                        return 0.0;
                    }
                    let gap = (1..=ramp)
                        .find(|&k| {
                            !kerbs[(i + k).rem_euclid(n as isize) as usize][side] || !kerbs[(i - k).rem_euclid(n as isize) as usize][side]
                        })
                        .unwrap_or(ramp + 1);
                    let x = ((gap - 1) as f64 * ds / KERB_END_RAMP).min(1.0);
                    x * x * (3.0 - 2.0 * x)
                })
            })
            .collect();
        let kerb_strip: Vec<[f64; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| if kerbs[i][side] { def.kerb_width + (kerb_width(i, side) - def.kerb_width) * kerb_height[i][side] } else { def.kerb_width }))
            .collect();
        let widest_strip = kerb_strip.iter().flatten().fold(def.kerb_width, |a, &b| a.max(b));

        let widest = stations.iter().map(|st| st.half_width).fold(0.0, f64::max);
        let outer = widest + widest_strip + deepest + verge_slope;

        let verge_reach = widest + widest_strip + VERGE_FLAT + verge_slope;
        let own_reach: Vec<[f64; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| stations[i].half_width + kerb_strip[i][side] + runoff[i][side].map_or(VERGE_FLAT, |r| r.depth.max(VERGE_FLAT)) + verge_slope))
            .collect();
        let fold_window = (4.0 * verge_reach.min(outer) / ds).ceil() as usize;
        let mut inner_limit = bends::fold_limits(&stations, &own_reach, fold_window);
        let mut fan = vec![[None; 2]; n];
        let mut verge_shut = vec![[false; 2]; n];
        for side in 0..2 {
            let kerb_end: Vec<f64> = (0..n).map(|i| stations[i].half_width + kerb_strip[i][side]).collect();
            if (0..n).all(|i| inner_limit[i][side] >= kerb_end[i]) {
                continue;
            }
            let plan = |v: Vec3| [v.x, v.y];
            let centres: Vec<_> = stations.iter().map(|st| plan(st.centre)).collect();
            let lefts: Vec<_> = stations.iter().map(|st| plan(st.left)).collect();
            let sign = if side == 0 { -1.0 } else { 1.0 };
            let fanned = bends::fan_inside(&centres, &lefts, &kerb_end, sign, fold_window).map_err(|i| {
                TrackError::Invalid(format!(
                    "bend at s = {:.0} m is too tight: its cross-sections cross {:.1} m out for a {:.1} m wide track, even fanned round the inside",
                    stations[i].s,
                    inner_limit[i][side] / bends::FOLD_SHARE,
                    2.0 * stations[i].half_width
                ))
            })?;
            for (i, target) in fanned.into_iter().enumerate() {
                if target.is_some() || inner_limit[i][side] < kerb_end[i] {
                    inner_limit[i][side] = kerb_end[i];
                    verge_shut[i][side] = true;
                }
                fan[i][side] = target;
            }
        }
        let mut neighbour_limit = neighbour_limits(&stations, ds, &kerb_strip, outer, verge_reach);
        let mut pit_clipped = vec![[false; 2]; n];
        for i in 0..n {
            for side in 0..2 {
                let limit = pit_near[i][side] - pit_room[i][side];
                let flat = runoff[i][side].map_or(VERGE_FLAT, |r| r.depth);
                if limit < neighbour_limit[i][side] && limit < stations[i].half_width + kerb_strip[i][side] + flat + verge_slope {
                    neighbour_limit[i][side] = limit;
                    pit_clipped[i][side] = true;
                }
            }
        }
        let clip_outer: Vec<[Option<f64>; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| pit_clipped[i][side].then(|| neighbour_limit[i][side].max(stations[i].half_width + lap_strip_floor(pit_room[i][side])))))
            .collect();
        let mut pit_shaped = pit_clipped.clone();
        let taper_span = (outer / (PIT_VERGE_TAPER * ds)).ceil() as isize;
        for i in 0..n {
            for side in 0..2 {
                if pit_clipped[i][side] {
                    continue;
                }
                let flat = runoff[i][side].map_or(VERGE_FLAT, |r| r.depth);
                let own = neighbour_limit[i][side].min(stations[i].half_width + kerb_strip[i][side] + flat + verge_slope);
                let taper = (1..=taper_span)
                    .flat_map(|k| [i as isize - k, i as isize + k].map(|j| clip_outer[j.rem_euclid(n as isize) as usize][side].map(|o| o + k as f64 * ds * PIT_VERGE_TAPER)))
                    .flatten()
                    .fold(f64::INFINITY, f64::min);
                if taper < own {
                    neighbour_limit[i][side] = taper;
                    pit_shaped[i][side] = true;
                }
            }
        }

        let profiled = stations.iter().any(Station::has_profile);
        let band = usize::from(def.runoff.iter().any(|z| z.paved.is_some()));
        let ring_len = if profiled { PROFILE_RING } else { RING } + 2 * band;
        let inside = ring_len - RING - 2 * band;
        let mut nodes = Vec::with_capacity((n + 1) * ring_len);
        for i in 0..=n {
            let st = stations[i % n];
            let s = if i == n { length } else { st.s };
            let half = st.half_width;
            let raise = kerb_height[i % n];
            let mut ring = [Vec3::ZERO; MAX_RING];
            for m in 1..=inside {
                let d = half * (2.0 * m as f64 / (PROFILE_KNOTS - 1) as f64 - 1.0);
                let mut p = st.centre + banked_left_of(&st) * d;
                p.z += st.profile_height(d);
                ring[GROUND_NODES + 5 + band + m] = p;
            }
            for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
                let kerb_end = half + kerb_strip[i % n][side];
                let kerb_top = kerb_kinds[i % n][side].map_or(0.0, KerbKind::height);
                let zone = runoff[i % n][side];
                let flat = zone.map_or(VERGE_FLAT, |r| r.depth);
                let banded = zone.is_some_and(|r| r.paved > 0.0);
                let (own_flat, own_strip) = match zone.map(|r| r.material) {
                    Some(Material::Gravel) => (GRAVEL_DROP, if banded { 0.0 } else { GRASS_DROP }),
                    Some(Material::RunoffAsphalt) => (0.0, 0.0),
                    _ => (GRASS_DROP, GRASS_DROP),
                };
                let height = zone.map_or(0.0, |r| r.height);
                let flat_drop = GRASS_DROP + (own_flat - GRASS_DROP) * height;
                let strip_drop = GRASS_DROP + (own_strip - GRASS_DROP) * height;
                let (flat, slope) = bends::fit_verge(flat, verge_slope, inner_limit[i % n][side] - kerb_end);
                let band_width = zone.map_or(0.0, |r| r.paved).min(flat);
                let floor = if pit_clipped[i % n][side] { half + lap_strip_floor(pit_room[i % n][side]) } else { kerb_end + 0.1 };
                let near = neighbour_limit[i % n][side].max(floor);
                let strip_end = kerb_end.min(near - 0.1);
                let mut across = [half - LINE_WIDTH, half, half + KERB_RAMP, kerb_end.min(strip_end), kerb_end + flat, kerb_end + flat + slope, 0.0];
                across[4] = across[4].min((near - 0.5).max(strip_end));
                across[5] = across[5].min(near);
                across[6] = (kerb_end + band_width).clamp(across[3], across[4]);
                let across = across.map(|d| d.min(inner_limit[i % n][side]));
                let rise = |d: f64| {
                    if d <= half {
                        st.profile_height(sign * d)
                    } else {
                        st.profile_height(sign * half) + st.profile_edge_slope(sign) * (d.min(kerb_end) - half)
                    }
                };
                let on_the_flat = |d: f64, drop: f64| {
                    let banked = d.min(kerb_end + VERGE_FLAT);
                    let mut p = st.centre + banked_left_of(&st) * (sign * banked) + st.left * (sign * (d - banked));
                    p.z -= drop;
                    if profiled {
                        p.z += rise(d);
                    }
                    if let Some(ground) = terrain.as_ref().filter(|_| d > banked) {
                        let x = ((d - banked) / RUNOFF_GROUND_BLEND).clamp(0.0, 1.0);
                        p.z += (ground.height(p.x, p.y) - p.z) * x * x * (3.0 - 2.0 * x);
                    }
                    p
                };
                let order: &[usize] = if band == 1 { &[0, 1, 2, 3, 6, 4, 5] } else { &[0, 1, 2, 3, 4, 5] };
                let mut kerb_edge = (0.0, 0.0);
                for &j in order {
                    let d = across[j];
                    let mut p = st.centre + banked_left_of(&st) * (sign * d);
                    if profiled && j < 4 {
                        p.z += rise(d);
                    }
                    match j {
                        2 | 3 => p.z += -strip_drop + (kerb_top + strip_drop) * raise[side],
                        4 => p = on_the_flat(d, flat_drop),
                        6 => p = on_the_flat(d, strip_drop),
                        5 => p = Vec3::new(st.centre.x + st.left.x * sign * d, st.centre.y + st.left.y * sign * d, 0.0),
                        _ => {}
                    }
                    match j {
                        3 => kerb_edge = (d, p.z),
                        4 | 6 => {
                            let w = ((d - kerb_edge.0) / VERGE_DROP_MIN_WIDTH).clamp(0.0, 1.0);
                            p.z = kerb_edge.1 + (p.z - kerb_edge.1) * w;
                            kerb_edge = (d, p.z);
                        }
                        _ => {}
                    }
                    let left = GROUND_NODES + 6 + band + inside;
                    let idx = match (side, j) {
                        (0, 5) => 0,
                        (0, 4) => GROUND_NODES + 1,
                        (0, 6) => GROUND_NODES + 2,
                        (0, j) => GROUND_NODES + 5 + band - j,
                        (_, 5) => ring_len - 1,
                        (_, 4) => left + 4 + band,
                        (_, 6) => left + 4,
                        (_, j) => left + j,
                    };
                    ring[idx] = p;
                }
                let (flat_end, ground) = verge_nodes(ring_len)[side];
                for m in 1..=GROUND_NODES {
                    let x = m as f64 / GROUND_STRIPS as f64;
                    let k = if side == 0 { m } else { ring_len - 1 - m };
                    let (a, b) = (ring[ground], ring[flat_end]);
                    ring[k] = Vec3::new(a.x + (b.x - a.x) * x, a.y + (b.y - a.y) * x, 0.0);
                }
            }
            fan_round_the_inside(&mut ring[..ring_len], &st, std::array::from_fn(|side| half + kerb_strip[i % n][side]), fan[i % n]);
            nodes.extend(ring[..ring_len].iter().map(|&position| Node { position, s, normal: Vec3::Z, render_drop: 0.0 }));
        }

        let terrain = if let Some(measured) = terrain {
            measured
        } else if def.terrain {
            let stride = (2.0 / ds).round().max(1.0) as usize;
            let mut samples: Vec<Vec3> =
                (0..n).step_by(stride).flat_map(|i| verge_nodes(ring_len).map(|(flat_end, _)| nodes[i * ring_len + flat_end].position)).collect();
            if let Some(p) = &pit {
                for (k, ps) in p.stations.iter().enumerate().step_by(stride) {
                    if p.near_edge(k) > stations[ps.lap_index].half_width + kerb_strip[ps.lap_index][0].max(kerb_strip[ps.lap_index][1]) {
                        samples.extend([(-1.0, ps.skirt[0]), (1.0, ps.skirt[1])].map(|(sign, skirt)| ps.centre + ps.left * (sign * (ps.half_width + skirt))));
                    }
                }
            }
            Terrain::from_edges(&samples)
        } else {
            Terrain::flat()
        };
        let mut slope_short = vec![[false; 2]; n + 1];
        for i in 0..=n {
            let st = &stations[i % n];
            for (side, (flat_end, outer)) in verge_nodes(ring_len).into_iter().enumerate() {
                let edge_node = nodes[i * ring_len + flat_end].position;
                let k = i * ring_len + outer;
                let p = nodes[k].position;
                let reach = if pit_shaped[i % n][side] { 1.0 } else { ((p.x - edge_node.x).phypot(p.y - edge_node.y) / VERGE_SLOPE_MIN_WIDTH).min(1.0) };
                slope_short[i][side] = reach < 1.0;
                let edge = edge_node.z + (terrain.height(edge_node.x, edge_node.y) - edge_node.z) * (1.0 - reach);
                nodes[i * ring_len + flat_end].position.z = edge;
                let ground = terrain.height(p.x, p.y);
                nodes[k].position.z = if pit_shaped[i % n][side] {
                    let beyond = (p - st.centre).dot(st.left).abs() - st.half_width;
                    let t = (beyond / PIT_BLEND).clamp(0.0, 1.0);
                    edge + (ground - edge) * t * t * (3.0 - 2.0 * t)
                } else {
                    ground
                };
                let outer_z = nodes[k].position.z;
                for m in 1..=GROUND_NODES {
                    let k = i * ring_len + if side == 0 { outer + m } else { outer - m };
                    let p = nodes[k].position;
                    let target = if pit_shaped[i % n][side] { outer_z } else { terrain.height(p.x, p.y) };
                    let x = 1.0 - m as f64 / GROUND_STRIPS as f64;
                    nodes[k].position.z = edge + (target - edge) * x;
                }
            }
        }
        shut_the_inside_verges(&mut nodes, ring_len, GROUND_NODES + 2 + band, &verge_shut, &fan);

        let pit_base = nodes.len();
        if let Some(p) = &pit {
            nodes.extend(pit_nodes(p, &stations, &terrain));
        }

        let ground_edge: Vec<[bool; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| !pit_shaped[i][side] && !pit_shaped[(i + 1) % n][side] && !slope_short[i][side] && !slope_short[i + 1][side]))
            .collect();
        let mut triangles = Vec::with_capacity(n * (ring_len - 1) * 2);
        let mut quad = |a: u32, ring: usize, material: Material, pit: bool, felt: Felt, rank: u8, nodes: &[Node]| {
            let (b, c, d) = (a + 1, a + 1 + ring as u32, a + ring as u32);
            for (second, v) in [(false, [a, b, c]), (true, [a, c, d])] {
                let [p0, p1, p2] = v.map(|k| nodes[k as usize].position);
                let Some(mut normal) = (p1 - p0).cross(p2 - p0).try_normalize() else { continue };
                if normal.z < 0.0 {
                    normal = -normal;
                }
                triangles.push(Triangle { v, normal, material, second, pit, felt, rank });
            }
        };
        for (i, &kerb) in kerbs.iter().enumerate() {
            for j in 0..ring_len - 1 {
                let (strip, in_band) = plane_strip(j, inside, band);
                let material = strip_material(strip, in_band, kerb, runoff[i], i == 0);
                let rank = if matches!(material, Material::Asphalt | Material::Line) { 2 } else { 0 };
                let faceted = |side: usize| !pit_shaped[i][side] && !pit_shaped[(i + 1) % n][side];
                let felt = match (j, strip) {
                    (0, _) if ground_edge[i][0] => Felt::GroundEdge,
                    (j, _) if j == ring_len - 2 && ground_edge[i][1] => Felt::GroundEdge,
                    (_, 0) if faceted(0) => Felt::Facet,
                    (_, strip) if strip == PLANE_STRIPS - 1 && faceted(1) => Felt::Facet,
                    _ => Felt::Smooth,
                };
                quad((i * ring_len + j) as u32, ring_len, material, false, felt, rank, &nodes);
            }
        }
        if let Some(p) = &pit {
            for k in 0..p.stations.len() - 1 {
                for j in 0..PIT_RING - 1 {
                    let (material, rank) = pit_strip(j);
                    quad((pit_base + k * PIT_RING + j) as u32, PIT_RING, material, true, Felt::Smooth, rank, &nodes);
                }
            }
        }
        let mut sums = vec![Vec3::ZERO; nodes.len()];
        for t in &triangles {
            let [a, b, c] = t.v.map(|k| nodes[k as usize].position);
            let weighted = t.normal * (b - a).cross(c - a).length();
            for &k in &t.v {
                sums[k as usize] += weighted;
            }
        }
        for j in 0..ring_len {
            let total = sums[j] + sums[n * ring_len + j];
            sums[j] = total;
            sums[n * ring_len + j] = total;
        }
        for (node, sum) in nodes.iter_mut().zip(sums) {
            node.normal = sum.try_normalize().unwrap_or(Vec3::Z);
        }
        let grid = Grid::build(&nodes, &triangles, TRIANGLE_GRID_CELL);
        let centres = nearest::StationCentres::build(stations.iter().map(|st| (st.centre.x, st.centre.y)), length / stations.len() as f64);
        let materials = material_table(&def.surface);
        let data_digest = debug_digest(&def);
        let mut track = Self {
            definition: def,
            stations,
            centres,
            length,
            ring: ring_len,
            nodes,
            triangles,
            kerbs,
            kerb_kinds,
            kerb_strip,
            grid,
            terrain,
            sector_starts,
            materials,
            runoff,
            data_digest,
            pit,
            pit_base,
            pit_near,
            pit_room,
            pit_clipped,
            inner_limit,
            band,
            ground_edge,
        };
        track.sink_lane_under_the_lap();
        Ok(track)
    }

    fn sink_lane_under_the_lap(&mut self) {
        let mut hint = None;
        for node in self.pit_base..self.nodes.len() {
            let p = self.nodes[node].position;
            let at = self.locate(p, hint);
            hint = Some(at.index);
            let beyond = if self.lap_paved_at(p) { 0.0 } else { (at.offset.abs() - self.stations[at.index].half_width).max(0.0) };
            let x = (1.0 - beyond / PIT_RENDER_SINK_REACH).clamp(0.0, 1.0);
            self.nodes[node].render_drop = self.nodes[node].render_drop.max(PIT_RENDER_SINK * x * x * (3.0 - 2.0 * x));
        }
    }

    fn under_the_lane(&self, i: usize, quad: [usize; 4]) -> bool {
        let n = self.stations.len();
        (self.pit_clipped[i][0] || self.pit_clipped[i][1] || self.pit_clipped[(i + 1) % n][0] || self.pit_clipped[(i + 1) % n][1])
            && quad.iter().any(|&k| self.paved_at(self.nodes[k].position, true))
    }

    fn lap_paved_at(&self, p: Vec3) -> bool {
        self.paved_at(p, false)
    }

    fn paved_at(&self, p: Vec3, on_the_lane: bool) -> bool {
        self.grid.cell(p.x, p.y).is_some_and(|cell| {
            cell.iter().any(|&t| {
                let tri = &self.triangles[t as usize];
                tri.pit == on_the_lane && matches!(tri.material, Material::Asphalt | Material::Line) && self.grid.footprints[t as usize].weights(p).is_some()
            })
        })
    }

    pub fn properties(&self, material: Material) -> SurfaceProperties {
        self.materials[material as usize]
    }

    pub fn conditions(&self) -> SurfaceConditions {
        self.definition.surface
    }

    pub fn set_wetness(&mut self, wetness: f64) {
        self.set_conditions(SurfaceConditions { wetness, ..self.definition.surface });
    }

    pub fn set_conditions(&mut self, conditions: SurfaceConditions) {
        self.definition.surface = SurfaceConditions {
            line_grip: conditions.line_grip.clamp(0.05, 2.0),
            wetness: conditions.wetness.clamp(0.0, 1.0),
        };
        self.materials = material_table(&self.definition.surface);
    }

    pub fn material_at(&self, p: Vec3) -> Material {
        self.triangle_at(p).map_or(Material::Grass, |(tri, _, _)| tri.material)
    }

    pub fn name(&self) -> &str {
        &self.definition.name
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn sector_starts(&self) -> [f64; SECTORS] {
        self.sector_starts
    }

    pub fn edge_offset_at(&self, index: usize) -> f64 {
        self.stations[index % self.stations.len()].half_width
    }

    pub fn edge_offset_range(&self) -> (f64, f64) {
        self.stations.iter().fold((f64::MAX, 0.0), |(lo, hi), st| (lo.min(st.half_width), hi.max(st.half_width)))
    }

    pub fn stations(&self) -> &[Station] {
        &self.stations
    }

    pub fn kerbs(&self) -> &[[bool; 2]] {
        &self.kerbs
    }

    pub fn kerb_kinds(&self) -> &[[Option<KerbKind>; 2]] {
        &self.kerb_kinds
    }

    pub fn kerb_strip(&self, index: usize) -> [f64; 2] {
        self.kerb_strip[index % self.stations.len()]
    }

    pub fn widest_kerb_strip(&self) -> f64 {
        self.kerb_strip.iter().flatten().fold(self.definition.kerb_width, |a, &b| a.max(b))
    }

    pub fn runoff_at(&self, index: usize) -> [Option<Runoff>; 2] {
        self.runoff[index % self.stations.len()]
    }

    pub fn track_map_half_width(&self) -> f64 {
        let widest = self.stations.iter().map(|s| s.half_width).fold(0.0, f64::max);
        widest + self.widest_kerb_strip() + TRACK_MAP_MARGIN
    }

    pub fn verge_outer(&self, index: usize) -> [f64; 2] {
        let i = index % self.stations.len();
        let c = self.stations[i].centre;
        let d = |k: usize| {
            let p = self.nodes[i * self.ring + k].position;
            (p.x - c.x).phypot(p.y - c.y)
        };
        [d(0), d(self.ring - 1)]
    }

    pub fn verge_meets_neighbour(&self, index: usize) -> [bool; 2] {
        let i = index % self.stations.len();
        let st = &self.stations[i];
        let flat = |side: usize| self.runoff[i][side].map_or(VERGE_FLAT, |r| r.depth);
        let full = |side: usize| st.half_width + self.kerb_strip[i][side] + flat(side) + self.definition.verge_width - VERGE_FLAT;
        let outer = self.verge_outer(i);
        std::array::from_fn(|side| outer[side] < full(side) - 0.01 && outer[side] < self.inner_limit[i][side] - 0.01 && !self.pit_clipped[i][side])
    }

    pub fn pit_lane(&self) -> Option<&PitLane> {
        self.pit.as_ref()
    }

    pub fn pit_wall_offset(&self, index: usize) -> [Option<f64>; 2] {
        let i = index % self.stations.len();
        let outer = self.verge_outer(i);
        std::array::from_fn(|side| {
            let skirt = self.pit_near[i][side] - self.pit_room[i][side];
            (self.pit_clipped[i][side] && (skirt - outer[side]).abs() < 0.05).then_some(outer[side])
        })
    }

    pub fn on_mesh(&self, x: f64, y: f64) -> bool {
        self.triangle_at(Vec3::new(x, y, 1e6)).is_some()
    }

    pub fn station_index(&self, s: f64) -> usize {
        let n = self.stations.len();
        ((s.rem_euclid(self.length) / self.length * n as f64).round() as usize) % n
    }

    pub fn terrain(&self) -> &Terrain {
        &self.terrain
    }

    pub fn verge_slope(&self) -> VergeSlope {
        let n = self.stations.len();
        let mut all = Vec::with_capacity(2 * n);
        let mut worst = VergeSlope { max: 0.0, s: 0.0, side: 1.0, p95: 0.0 };
        for i in 0..n {
            for (side, (inner, outer)) in [-1.0, 1.0].into_iter().zip(verge_nodes(self.ring)) {
                if self.pit_clipped[i][usize::from(side > 0.0)] {
                    continue;
                }
                let (a, b) = (self.nodes[i * self.ring + inner].position, self.nodes[i * self.ring + outer].position);
                let slope = (b.z - a.z).abs().patan2(Vec3::new(b.x - a.x, b.y - a.y, 0.0).length());
                all.push(slope);
                if slope > worst.max {
                    worst = VergeSlope { max: slope, s: self.stations[i].s, side, p95: 0.0 };
                }
            }
        }
        all.sort_by(f64::total_cmp);
        worst.p95 = all[(0.95 * (all.len() - 1) as f64).round() as usize];
        worst
    }

    pub fn terrain_max_slope(&self) -> (f64, f64, f64) {
        self.terrain.max_slope_where(|x, y| self.triangle_at(Vec3::new(x, y, 1e6)).is_none())
    }

    pub fn verge_edge_step(&self) -> f64 {
        self.verge_edge_steps().iter().map(|v| v.step).fold(0.0, f64::max)
    }

    pub fn verge_edge_steps(&self) -> Vec<VergeStep> {
        let n = self.stations.len();
        let mut out = Vec::with_capacity(2 * n);
        for i in 0..n {
            for (side, (inner, outer)) in verge_nodes(self.ring).into_iter().enumerate() {
                if (0..4).any(|k| self.pit_clipped[(i + n + k - 1) % n][side]) || (0..2).any(|k| self.verge_meets_neighbour(i + k)[side]) {
                    continue;
                }
                let at = |k: usize| self.nodes[(i + k) * self.ring + outer].position;
                let edge = (at(0) + at(1)) * 0.5;
                let inward = (self.nodes[i * self.ring + inner].position - at(0)).try_normalize().unwrap_or(Vec3::ZERO);
                let p = Vec3::new(edge.x + 1e-3 * inward.x, edge.y + 1e-3 * inward.y, 1e6);
                let Some((tri, w, flat)) = self.triangle_at(p) else { continue };
                let mesh = self.felt_height(tri, w, p, flat);
                let ground = self.terrain.height(p.x, p.y);
                out.push(VergeStep { index: i, side, at: Vec3::new(p.x, p.y, mesh), step: (mesh - ground).abs() });
            }
        }
        out
    }

    pub fn locate(&self, p: Vec3, hint: Option<usize>) -> Location {
        let best = self.centres.nearest(p.x, p.y, hint);
        let n = self.stations.len();
        let frame = |st: &Station| {
            let d = p - st.centre;
            (d.x * st.tangent.x + d.y * st.tangent.y, d.x * st.left.x + d.y * st.left.y)
        };
        let (along, offset) = frame(&self.stations[best]);
        let (a, b) = if along >= 0.0 { (best, (best + 1) % n) } else { ((best + n - 1) % n, best) };
        let (sa, sb) = (&self.stations[a], &self.stations[b]);
        let ((past, oa), (short, ob)) = (frame(sa), frame(sb));
        let (s, offset) = if past >= 0.0 && short <= 0.0 && past - short > 1e-12 {
            let w = past / (past - short);
            (sa.s + w * (sb.s - sa.s).rem_euclid(self.length), oa + w * (ob - oa))
        } else {
            (self.stations[best].s + along, offset)
        };
        Location { s: s.rem_euclid(self.length), offset, index: best }
    }

    pub fn start_position(&self) -> (f64, f64, f64) {
        let n = self.stations.len();
        let back = (self.definition.grid_offset / (self.length / n as f64)).round() as usize % n;
        let st = self.stations[(n - back) % n];
        (st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x))
    }

    pub fn grid_slot(&self, k: usize) -> (f64, f64, f64) {
        let s = -self.definition.grid_offset - k as f64 * GRID_SLOT_GAP;
        let st = self.stations[self.station_index(s)];
        let side = if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let offset = side * GRID_ABREAST.min(st.half_width - 1.5).max(0.0);
        let p = st.centre + st.left * offset;
        (p.x, p.y, st.tangent.y.patan2(st.tangent.x))
    }

    pub fn pit_start(&self) -> Option<(f64, f64, f64)> {
        let pit = self.pit.as_ref()?;
        let st = pit.stations();
        let lap_s = |p: &PitStation| self.stations[p.lap_index].s;
        let line = st.windows(2).position(|w| lap_s(&w[0]) - lap_s(&w[1]) > 0.5 * self.length).map(|k| k + 1);
        let target = line.map_or(0.5 * pit.length(), |k| st[k].s + PIT_BOX_PAST_LINE);
        let clear = |k: usize| { let i = st[k].lap_index; pit.near_edge(k) > self.stations[i].half_width + self.kerb_strip[i][0].max(self.kerb_strip[i][1]) + PIT_BOX_CLEAR };
        let k = (line.unwrap_or(0)..st.len()).filter(|&k| clear(k)).min_by(|&a, &b| (st[a].s - target).abs().total_cmp(&(st[b].s - target).abs()))?;
        let p = &st[k];
        let spot = p.centre + p.left * (pit.side() * (p.half_width - PIT_BOX_FROM_EDGE).max(0.0));
        Some((spot.x, spot.y, p.tangent.y.patan2(p.tangent.x)))
    }

    pub fn close_approaches(&self, min_distance: f64) -> Vec<(f64, f64, f64)> {
        let n = self.stations.len();
        let step = (5.0 / (self.length / n as f64)).ceil().max(1.0) as usize;
        let mut out = Vec::new();
        for i in (0..n).step_by(step) {
            for j in (i + step..n).step_by(step) {
                let (a, b) = (self.stations[i], self.stations[j]);
                let along = (b.s - a.s).min(self.length - (b.s - a.s));
                if along < 2.0 * min_distance {
                    continue;
                }
                let d = ((a.centre.x - b.centre.x).powi(2) + (a.centre.y - b.centre.y).powi(2)).sqrt();
                if d < min_distance {
                    out.push((a.s, b.s, d));
                }
            }
        }
        out
    }

    pub fn render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let (mut vertices, mut indices) = self.track_render_mesh();
        let (terrain, terrain_indices) = self.terrain_render_mesh();
        let base = vertices.len() as u32;
        vertices.extend(terrain);
        indices.extend(terrain_indices.iter().map(|i| i + base));
        (vertices, indices)
    }

    pub fn track_render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let n = self.stations.len();
        let ring = self.ring;
        let inside = ring - RING - 2 * self.band;
        let mut vertices = Vec::with_capacity(n * (ring - 1) * 4);
        let mut indices = Vec::with_capacity(n * (ring - 1) * 6);
        let map_edge = self.track_map_half_width();
        for i in 0..n {
            let s = self.stations[i].s;
            for j in 0..ring - 1 {
                let (strip, in_band) = plane_strip(j, inside, self.band);
                let material = strip_material(strip, in_band, self.kerbs[i], self.runoff[i], i == 0);
                let k = [i * ring + j, i * ring + j + 1, (i + 1) * ring + j + 1, (i + 1) * ring + j];
                if material != Material::Asphalt && material != Material::Line && self.under_the_lane(i, k) {
                    continue;
                }
                let q = k.map(|k| self.nodes[k].position);
                let corner = |c: usize| {
                    let station = &self.stations[(i + usize::from(c >= 2)) % n];
                    let d = q[c] - station.centre;
                    let mut offset = d.x * station.left.x + d.y * station.left.y;
                    if material == Material::RunoffAsphalt {
                        offset = map_edge.copysign(offset);
                    }
                    let color = match material {
                        Material::Grass => vertex_color(strip, material, self.nodes[k[c]].s, c),
                        Material::Kerb => kerb_color(self.kerb_kinds[i][usize::from(strip > 5)].unwrap_or_default(), s),
                        _ => strip_color(strip, material, s),
                    };
                    RenderVertex { position: q[c], normal: Vec3::Z, color, material, offset, s: self.nodes[k[c]].s }
                };
                let corners = [0, 1, 2, 3].map(corner);
                let outer = match j {
                    0 if self.ground_edge[i][0] => Some([0, 3]),
                    j if j == ring - 2 && self.ground_edge[i][1] => Some([1, 2]),
                    _ => None,
                };
                for piece in self.along_the_ground(corners, outer) {
                    let p = piece.map(|v| v.position);
                    let raw = (p[2] - p[0]).cross(p[3] - p[1]).try_normalize().unwrap_or(Vec3::Z);
                    let (normal, order) = if raw.z < 0.0 { (-raw, [0, 2, 1, 0, 3, 2]) } else { (raw, [0, 1, 2, 0, 2, 3]) };
                    let base = vertices.len() as u32;
                    vertices.extend(piece.map(|v| RenderVertex { normal, ..v }));
                    indices.extend(order.map(|k| base + k));
                }
            }
        }
        if let Some(p) = &self.pit {
            for k in 0..p.stations.len() - 1 {
                for j in 0..PIT_RING - 1 {
                    let (material, _) = pit_strip(j);
                    let a = self.pit_base + k * PIT_RING + j;
                    let ids = [a, a + 1, a + 1 + PIT_RING, a + PIT_RING];
                    let q = ids.map(|k| {
                        let node = &self.nodes[k];
                        node.position - Vec3::Z * node.render_drop
                    });
                    let raw = (q[2] - q[0]).cross(q[3] - q[1]).try_normalize().unwrap_or(Vec3::Z);
                    let (normal, order) = if raw.z < 0.0 { (-raw, [0, 2, 1, 0, 3, 2]) } else { (raw, [0, 1, 2, 0, 2, 3]) };
                    let color = if material == Material::Grass { GRASS_COLOR } else { strip_color(j, material, 0.0) };
                    let base = vertices.len() as u32;
                    vertices.extend((0..4).map(|c| RenderVertex { position: q[c], normal, color, material, offset: PIT_RENDER_OFFSET, s: self.nodes[ids[c]].s }));
                    indices.extend(order.map(|k| base + k));
                }
            }
        }
        (vertices, indices)
    }

    fn along_the_ground(&self, corners: [RenderVertex; 4], outer: Option<[usize; 2]>) -> Vec<[RenderVertex; 4]> {
        let Some([a, b]) = outer else { return vec![corners] };
        let (inner_a, inner_b) = if a == 0 { (1, 2) } else { (0, 3) };
        let (pa, pb) = (corners[a].position, corners[b].position);
        let mid = (pa + pb) * 0.5;
        if (self.terrain.height(mid.x, mid.y) - mid.z).abs() <= GROUND_EDGE_LIFT {
            return vec![corners];
        }
        let pieces = ((pa.x - pb.x).phypot(pa.y - pb.y) / GROUND_EDGE_STEP).ceil().clamp(2.0, GROUND_EDGE_PIECES) as usize;
        let at = |from: RenderVertex, to: RenderVertex, t: f64, on_ground: bool| {
            let mut v = from;
            v.position = from.position + (to.position - from.position) * t;
            if on_ground {
                v.position.z = self.terrain.height(v.position.x, v.position.y);
            }
            v.offset = from.offset + (to.offset - from.offset) * t;
            v.s = from.s + (to.s - from.s) * t;
            v
        };
        let split: Vec<[RenderVertex; 4]> = (0..pieces)
            .map(|m| {
                let (t0, t1) = (m as f64 / pieces as f64, (m + 1) as f64 / pieces as f64);
                let mut piece = corners;
                for (slot, t) in [(a, t0), (b, t1)] {
                    piece[slot] = at(corners[a], corners[b], t, t > 0.0 && t < 1.0);
                }
                for (slot, t) in [(inner_a, t0), (inner_b, t1)] {
                    piece[slot] = at(corners[inner_a], corners[inner_b], t, false);
                }
                piece
            })
            .collect();
        if self.worst_off_felt(&split) < self.worst_off_felt(&[corners]) { split } else { vec![corners] }
    }

    fn worst_off_felt(&self, pieces: &[[RenderVertex; 4]]) -> f64 {
        let mut worst = 0.0f64;
        for piece in pieces {
            for tri in [[0, 1, 2], [0, 2, 3]] {
                let c = tri.iter().fold(Vec3::ZERO, |acc, &k| acc + piece[k].position) * (1.0 / 3.0);
                if let Some((t, w, flat)) = self.triangle_at(Vec3::new(c.x, c.y, c.z + 0.5)) {
                    worst = worst.max((self.felt_height(t, w, c, flat) - c.z).abs());
                }
            }
        }
        worst
    }

    fn felt_height(&self, tri: &Triangle, w: [f64; 3], p: Vec3, flat: f64) -> f64 {
        match tri.felt {
            Felt::Smooth => self.smooth_height(tri, w, p),
            Felt::Facet => flat,
            Felt::GroundEdge => flat + self.ground_edge_lift(tri, w),
        }
    }

    fn ground_edge_lift(&self, tri: &Triangle, w: [f64; 3]) -> f64 {
        let a = tri.v[0] as usize;
        let (u, v) = if tri.second { (w[1], w[1] + w[2]) } else { (w[1] + w[2], w[2]) };
        let (outer, toward) = if a.is_multiple_of(self.ring) { (a, 1.0 - u) } else { (a + 1, u) };
        let (e0, e1) = (self.nodes[outer].position, self.nodes[outer + self.ring].position);
        let e = e0 + (e1 - e0) * v;
        toward * (self.terrain.height(e.x, e.y) - e.z)
    }

    fn smooth_height(&self, tri: &Triangle, w: [f64; 3], p: Vec3) -> f64 {
        let a = tri.v[0] as usize;
        let (base, ring_len) = if tri.pit { (self.pit_base, PIT_RING) } else { (0, self.ring) };
        let corner = |k: usize| {
            let q = self.nodes[k].position;
            (q.x, q.y)
        };
        let (qa, qb, qc, qd) = (corner(a), corner(a + 1), corner(a + 1 + ring_len), corner(a + ring_len));
        let e = (qb.0 - qa.0, qb.1 - qa.1);
        let f = (qd.0 - qa.0, qd.1 - qa.1);
        let g = (qa.0 - qb.0 + qc.0 - qd.0, qa.1 - qb.1 + qc.1 - qd.1);
        let (mut u, mut v) = if tri.second { (w[1], w[1] + w[2]) } else { (w[1] + w[2], w[2]) };
        for _ in 0..3 {
            let r = (qa.0 + u * e.0 + v * f.0 + u * v * g.0 - p.x, qa.1 + u * e.1 + v * f.1 + u * v * g.1 - p.y);
            let (ju, jv) = ((e.0 + v * g.0, e.1 + v * g.1), (f.0 + u * g.0, f.1 + u * g.1));
            let det = ju.0 * jv.1 - jv.0 * ju.1;
            if det.abs() < 1e-12 {
                break;
            }
            u -= (r.0 * jv.1 - jv.0 * r.1) / det;
            v -= (ju.0 * r.1 - r.0 * ju.1) / det;
        }
        let (ring, j) = ((a - base) / ring_len, (a - base) % ring_len);
        let ring_at = |k: isize| {
            let r = ring as isize + k;
            if tri.pit {
                r.clamp(0, ((self.nodes.len() - self.pit_base) / PIT_RING) as isize - 1) as usize
            } else {
                r.rem_euclid((self.pit_base / self.ring - 1) as isize) as usize
            }
        };
        let along = |j: usize| {
            let z = |k: isize| self.nodes[base + ring_at(k) * ring_len + j].position.z;
            catmull_rom(z(-1), z(0), z(1), z(2), v)
        };
        (1.0 - u) * along(j) + u * along(j + 1)
    }

    pub fn render_surface(&self, p: Vec3) -> Option<(f64, Material)> {
        self.triangle_at(p).map(|(tri, _, z)| (z, tri.material))
    }

    fn triangle_at(&self, p: Vec3) -> Option<(&Triangle, [f64; 3], f64)> {
        let cell = self.grid.cell(p.x, p.y)?;
        let mut best: Option<(&Triangle, [f64; 3], f64)> = None;
        for &t in cell {
            let Some(w) = self.grid.footprints[t as usize].weights(p) else { continue };
            let tri = &self.triangles[t as usize];
            let [a, b, c] = tri.v.map(|k| self.nodes[k as usize].position);
            let z = w[0] * a.z + w[1] * b.z + w[2] * c.z;
            let better = match best {
                None => true,
                Some((bt, _, bz)) => {
                    let ok = z <= p.z + 0.5;
                    let best_ok = bz <= p.z + 0.5;
                    match (ok, best_ok) {
                        (true, true) => tri.rank > bt.rank || (tri.rank == bt.rank && z > bz),
                        (true, false) => true,
                        (false, true) => false,
                        (false, false) => z < bz,
                    }
                }
            };
            if better {
                best = Some((tri, w, z));
            }
        }
        best
    }
}

impl Track {
    fn kerb_ridge(&self, tri: &Triangle) -> f64 {
        if tri.material == Material::Kerb && !tri.pit {
            let a = tri.v[0] as usize;
            self.kerb_kinds[(a / self.ring) % self.stations.len()][usize::from(plane_strip(a % self.ring, self.ring - RING - 2 * self.band, self.band).0 > 5)].map_or(0.0, KerbKind::ridge)
        } else {
            0.0
        }
    }

    fn distance_on(&self, tri: &Triangle, w: [f64; 3]) -> f64 {
        tri.v.iter().zip(w).map(|(&k, wk)| self.nodes[k as usize].s * wk).sum::<f64>()
    }

    fn detailed_height(&self, p: Vec3, material: Material, mut z: f64, ridge: f64, s: impl FnOnce() -> f64) -> f64 {
        z += self.definition.roughness * material.roughness_scale() * roughness(p.x, p.y);
        if ridge > 0.0 {
            z += ridge * 0.5 * (1.0 - (TAU * s() / KERB_RIDGE_LENGTH).pcos());
        }
        z
    }
}

impl Surface for Track {
    fn contact(&self, p: Vec3) -> SurfaceContact {
        let (material, z, normal, s, ridge) = match self.triangle_at(p) {
            Some((tri, w, flat)) => {
                let normal = tri
                    .v
                    .iter()
                    .zip(w)
                    .fold(Vec3::ZERO, |acc, (&k, wk)| acc + self.nodes[k as usize].normal * wk)
                    .try_normalize()
                    .unwrap_or(tri.normal);
                (tri.material, self.felt_height(tri, w, p, flat), normal, self.distance_on(tri, w), self.kerb_ridge(tri))
            }
            None => {
                let (h, gx, gy) = self.terrain.height_and_gradient(p.x, p.y);
                (Material::Grass, h, Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z), 0.0, 0.0)
            }
        };
        let z = self.detailed_height(p, material, z, ridge, || s);
        SurfaceContact { point: Vec3::new(p.x, p.y, z), normal, properties: self.properties(material) }
    }

    fn height(&self, p: Vec3) -> f64 {
        match self.triangle_at(p) {
            Some((tri, w, flat)) => {
                self.detailed_height(p, tri.material, self.felt_height(tri, w, p, flat), self.kerb_ridge(tri), || self.distance_on(tri, w))
            }
            None => self.detailed_height(p, Material::Grass, self.terrain.height(p.x, p.y), 0.0, || 0.0),
        }
    }
}

fn fan_round_the_inside(ring: &mut [Vec3], st: &Station, kerb_end: [f64; 2], fan: [Option<bends::Plan>; 2]) {
    if fan.iter().all(Option::is_none) {
        return;
    }
    let banked = banked_left_of(st);
    let planar = banked.x.phypot(banked.y);
    for p in ring {
        let offset = (p.x - st.centre.x) * st.left.x + (p.y - st.centre.y) * st.left.y;
        let side = usize::from(offset > 0.0);
        let Some(target) = fan[side] else { continue };
        let f = offset.abs() / (kerb_end[side] * planar);
        if f >= 1.0 - FAN_SNAP {
            (p.x, p.y) = (target[0], target[1]);
        } else {
            p.x = st.centre.x + (target[0] - st.centre.x) * f;
            p.y = st.centre.y + (target[1] - st.centre.y) * f;
        }
    }
}

fn shut_the_inside_verges(nodes: &mut [Node], ring_len: usize, kerb_end: usize, shut: &[[bool; 2]], fan: &[[Option<bends::Plan>; 2]]) {
    let n = shut.len();
    let column = |side: usize| if side == 0 { (kerb_end, 0..kerb_end) } else { (ring_len - 1 - kerb_end, ring_len - kerb_end..ring_len) };
    for i in 0..=n {
        for side in (0..2).filter(|&side| shut[i % n][side]) {
            let (edge, verge) = column(side);
            let at = nodes[i * ring_len + edge].position;
            for k in verge {
                nodes[i * ring_len + k].position = at;
            }
        }
    }
    let mut meets: std::collections::BTreeMap<(usize, u64, u64), (f64, Vec<usize>)> = std::collections::BTreeMap::new();
    for i in 0..=n {
        for (side, target) in fan[i % n].iter().enumerate() {
            let Some(target) = target else { continue };
            let (edge, verge) = column(side);
            let meet = meets.entry((side, target[0].to_bits(), target[1].to_bits())).or_default();
            meet.0 += nodes[i * ring_len + edge].position.z;
            meet.1.extend(verge.chain([edge]).map(|k| i * ring_len + k));
        }
    }
    for (z, at) in meets.into_values() {
        let columns = at.len() / (kerb_end + 1);
        let z = z / columns as f64;
        for k in at {
            nodes[k].position.z = z;
        }
    }
}

fn verge_nodes(ring_len: usize) -> [(usize, usize); 2] {
    [(GROUND_NODES + 1, 0), (ring_len - 2 - GROUND_NODES, ring_len - 1)]
}

fn plane_strip(j: usize, inside: usize, band: usize) -> (usize, bool) {
    let last = PLANE_STRIPS - 1 + inside + 2 * band;
    let mut k = j.saturating_sub(GROUND_NODES).min(last);
    if band == 1 {
        if k == 2 || k == last - 2 {
            return (if k == 2 { 1 } else { PLANE_STRIPS - 2 }, true);
        }
        k -= if k > last - 2 { 2 } else { usize::from(k > 2) };
    }
    let k = if k <= 5 {
        k
    } else if k <= 5 + inside {
        5
    } else {
        k - inside
    };
    (k, false)
}

fn strip_material(j: usize, in_band: bool, kerb: [bool; 2], runoff: [Option<Runoff>; 2], start: bool) -> Material {
    let zone = |side: usize| runoff[side].map(|r| r.material);
    let paved = |side: usize| runoff[side].is_some_and(|r| r.material == Material::RunoffAsphalt || r.paved > 0.0);
    let kerb_strip = |side: usize| match (kerb[side], paved(side)) {
        (true, _) => Material::Kerb,
        (false, true) => Material::RunoffAsphalt,
        (false, false) => Material::Grass,
    };
    match j {
        1 | 9 if in_band => Material::RunoffAsphalt,
        0 | 10 => Material::Grass,
        1 => zone(0).unwrap_or(Material::Grass),
        9 => zone(1).unwrap_or(Material::Grass),
        2 | 3 => kerb_strip(0),
        7 | 8 => kerb_strip(1),
        4 | 6 => Material::Line,
        _ if start => Material::Line,
        _ => Material::Asphalt,
    }
}

fn pit_strip(j: usize) -> (Material, u8) {
    if j == 0 || j == PIT_RING - 2 { (Material::Grass, 0) } else { (Material::Asphalt, 1) }
}

fn nearest_station(stations: &[Station], p: Vec3, hint: Option<(usize, usize)>) -> usize {
    let n = stations.len();
    let d2 = |i: usize| (stations[i].centre.x - p.x).powi(2) + (stations[i].centre.y - p.y).powi(2);
    match hint {
        Some((h, reach)) => (-(reach as isize)..=reach as isize).map(|k| (h as isize + k).rem_euclid(n as isize) as usize).min_by(|&a, &b| d2(a).total_cmp(&d2(b))),
        None => (0..n).min_by(|&a, &b| d2(a).total_cmp(&d2(b))),
    }
    .unwrap_or(0)
}

fn pit_lane(def: &PitLaneDefinition, stations: &[Station], spacing: f64) -> Result<PitLane, String> {
    if def.points.len() < 2 || def.width <= 2.0 {
        return Err("[pit_lane]: needs at least 2 points and a width over 2 m".into());
    }
    let mut knots: Vec<Knot> = Vec::with_capacity(def.points.len());
    for (i, p) in def.points.iter().enumerate() {
        match p.as_slice() {
            [x, y, z] => knots.push([*x, *y, *z, 0.0, def.width]),
            [x, y, z, w] if *w > 2.0 => knots.push([*x, *y, *z, 0.0, *w]),
            _ => return Err(format!("[pit_lane] point {i}: expected [x, y, z] or [x, y, z, width > 2]")),
        }
    }
    let (samples, length) = spline::resample_open(&knots, spacing);
    let m = samples.len();
    let at = |k: usize| Vec3::new(samples[k][0], samples[k][1], samples[k][2]);
    let mut hint = None;
    let mut out = Vec::with_capacity(m);
    for (k, sample) in samples.iter().enumerate() {
        let d = at((k + 1).min(m - 1)) - at(k.saturating_sub(1));
        let tangent = Vec3::new(d.x, d.y, 0.0).try_normalize().unwrap_or(Vec3::X);
        let centre = at(k);
        let mut i = nearest_station(stations, centre, hint);
        if hint.is_some() {
            let d = |j: usize| (stations[j].centre.x - centre.x).phypot(stations[j].centre.y - centre.y);
            let n = stations.len();
            let ahead = nearest_station(stations, centre, None);
            if (ahead + n - i) % n < n / 2 && d(ahead) + PIT_JUMP_NEARER < d(i) {
                i = ahead;
            }
        }
        hint = Some((i, 60));
        let st = stations[i];
        out.push(PitStation {
            s: k as f64 * length / (m - 1) as f64,
            centre,
            tangent,
            left: Vec3::new(-tangent.y, tangent.x, 0.0),
            half_width: 0.5 * sample[4],
            lap_index: i,
            lap_offset: (centre - st.centre).dot(st.left),
            skirt: [PIT_SKIRT; 2],
        });
    }
    for (end, p) in [("entry", &out[0]), ("exit", &out[m - 1])] {
        let half = stations[p.lap_index].half_width;
        if p.lap_offset.abs() + p.half_width > half + PIT_END_TOLERANCE {
            return Err(format!(
                "[pit_lane]: the {end} at ({:.1}, {:.1}), {:.1} m wide and {:.1} m from the lap's centreline, reaches off its asphalt ({half:.1} m either side): move it onto the lap or narrow it there",
                p.centre.x,
                p.centre.y,
                2.0 * p.half_width,
                p.lap_offset.abs()
            ));
        }
    }
    let far = out.iter().max_by(|a, b| a.lap_offset.abs().total_cmp(&b.lap_offset.abs())).map_or(1.0, |p| p.lap_offset);
    let side = if far > 0.0 { 1.0 } else { -1.0 };
    tighten_skirts_beside_the_lap(&mut out, stations, side);
    Ok(PitLane { stations: out, length, side })
}

fn tighten_skirts_beside_the_lap(lane: &mut [PitStation], stations: &[Station], side: f64) {
    let gap = |p: &PitStation| p.lap_offset * side - p.half_width - stations[p.lap_index].half_width;
    let clear = PIT_SKIRT + PIT_MIN_STRIP;
    let Some(first) = lane.iter().position(|p| gap(p) >= clear) else { return };
    let last = lane.iter().rposition(|p| gap(p) >= clear).unwrap_or(first);
    for p in &mut lane[first..=last] {
        let st = &stations[p.lap_index];
        let skirt = near_skirt_for_gap(gap(p));
        p.skirt[facing_lap(p.left, st.left, p.lap_offset)] = skirt;
    }
}

fn pit_beside(p: &PitLane, stations: &[Station]) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let cell = 30.0;
    let key = |v: Vec3| ((v.x / cell).floor() as i64, (v.y / cell).floor() as i64);
    let mut buckets: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (k, ps) in p.stations.iter().enumerate() {
        buckets.entry(key(ps.centre)).or_default().push(k);
    }
    let spacing = p.length / (p.stations.len() - 1).max(1) as f64;
    let widest = p.stations.iter().map(|ps| ps.half_width).fold(0.0, f64::max);
    stations
        .iter()
        .map(|st| {
            let mut near = [f64::INFINITY; 2];
            let mut room = [PIT_WALL_ROOM; 2];
            let forward = Vec3::new(st.tangent.x, st.tangent.y, 0.0).try_normalize().unwrap_or(Vec3::X);
            let (kx, ky) = key(st.centre);
            let r = ((60.0 + widest) / cell).ceil() as i64;
            for bx in kx - r..=kx + r {
                for by in ky - r..=ky + r {
                    for &k in buckets.get(&(bx, by)).into_iter().flatten() {
                        let ps = &p.stations[k];
                        let d = Vec3::new(ps.centre.x - st.centre.x, ps.centre.y - st.centre.y, 0.0);
                        if d.dot(forward).abs() > 0.75 * spacing {
                            continue;
                        }
                        let lateral = d.dot(st.left);
                        let side = if lateral.abs() < ps.half_width { usize::from(p.side > 0.0) } else { usize::from(lateral > 0.0) };
                        let edge = lateral.abs() - ps.half_width;
                        if edge < near[side] {
                            near[side] = edge;
                            room[side] = p.near_skirt(k, st.left, lateral);
                        }
                    }
                }
            }
            (near, room)
        })
        .unzip()
}

fn pit_nodes(p: &PitLane, stations: &[Station], terrain: &Terrain) -> Vec<Node> {
    let mut out = Vec::with_capacity(p.stations.len() * PIT_RING);
    for ps in &p.stations {
        let h = ps.half_width;
        for j in 0..PIT_RING {
            let d = match j {
                0 => -(h + ps.skirt[0]),
                j if j == PIT_RING - 1 => h + ps.skirt[1],
                j => -h + 2.0 * h * (j - 1) as f64 / PIT_STRIPS as f64,
            };
            let mut q = ps.centre + ps.left * d;
            let st = stations[nearest_station(stations, q, Some((ps.lap_index, 40)))];
            let lateral = (q - st.centre).dot(st.left);
            let beyond = lateral.abs() - st.half_width;
            let t = (beyond / PIT_BLEND).clamp(0.0, 1.0);
            let w = t * t * (3.0 - 2.0 * t);
            let flat = Vec3::new(st.tangent.x, st.tangent.y, 0.0);
            let along = Vec3::new(q.x - st.centre.x, q.y - st.centre.y, 0.0).dot(flat) / flat.length_squared().max(1e-12);
            let lap_z = st.centre.z + along * st.tangent.z + st.surface_rise(lateral);
            let lane_z = lap_z + (ps.centre.z - lap_z) * w;
            let skirt = j == 0 || j == PIT_RING - 1;
            q.z = if skirt {
                let edge = lane_z - GRASS_DROP;
                edge + (terrain.height(q.x, q.y) - edge) * w
            } else {
                lane_z
            };
            let render_drop = if !skirt && beyond < 0.0 { PIT_RENDER_SINK } else { 0.0 };
            out.push(Node { position: q, s: ps.s, normal: Vec3::Z, render_drop });
        }
    }
    out
}

fn wear_at(s: f64) -> f32 {
    let w = 0.5 + 0.25 * (s * 0.071).psin() + 0.25 * (s * 0.023 + 1.3).psin();
    (0.35 + 0.65 * w.clamp(0.0, 1.0)) as f32
}

fn vertex_color(j: usize, material: Material, s: f64, corner: usize) -> [f32; 3] {
    let base = strip_color(j, material, s);
    if material != Material::Grass {
        return base;
    }
    let inner = matches!((j, corner), (1, 1 | 2) | (9, 0 | 3));
    let wear = match j {
        2 | 3 | 7 | 8 => wear_at(s),
        1 | 9 if inner => 0.75 * wear_at(s),
        _ => 0.0,
    };
    std::array::from_fn(|k| base[k] + (WORN_COLOR[k] - base[k]) * wear)
}

fn kerb_color(kind: KerbKind, s: f64) -> [f32; 3] {
    let (length, colors) = kind.paint();
    colors[((s / length).floor() as i64).rem_euclid(2) as usize]
}

fn strip_color(j: usize, material: Material, s: f64) -> [f32; 3] {
    match material {
        Material::Grass if j == 0 || j == 10 => ROUGH_GRASS_COLOR,
        Material::Grass => GRASS_COLOR,
        Material::Kerb => kerb_color(KerbKind::Raised, s),
        Material::Line => [0.6, 0.6, 0.58],
        Material::Asphalt => [0.045, 0.045, 0.05],
        Material::Gravel => GRAVEL_COLOR,
        Material::RunoffAsphalt => RUNOFF_ASPHALT_COLOR,
    }
}

#[derive(Debug, Clone, Copy)]
struct Footprint {
    a: [f64; 2],
    ab: [f64; 2],
    ac: [f64; 2],
    den: f64,
}

impl Footprint {
    fn new([a, b, c]: [Vec3; 3]) -> Self {
        let (ab, ac) = ([b.x - a.x, b.y - a.y], [c.x - a.x, c.y - a.y]);
        Self { a: [a.x, a.y], ab, ac, den: ab[0] * ac[1] - ac[0] * ab[1] }
    }

    fn degenerate(&self) -> bool {
        self.den.abs() < 1e-12
    }

    #[inline]
    fn weights(&self, p: Vec3) -> Option<[f64; 3]> {
        const EPS: f64 = -1e-9;
        let ([v0x, v0y], [v1x, v1y]) = (self.ab, self.ac);
        let (v2x, v2y) = (p.x - self.a[0], p.y - self.a[1]);
        let v = (v2x * v1y - v1x * v2y) / self.den;
        let w = (v0x * v2y - v2x * v0y) / self.den;
        let u = 1.0 - v - w;
        (u >= EPS && v >= EPS && w >= EPS).then_some([u, v, w])
    }
}

fn catmull_rom(p0: f64, p1: f64, p2: f64, p3: f64, t: f64) -> f64 {
    let (m1, m2) = (0.5 * (p2 - p0), 0.5 * (p3 - p1));
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * p1 + (t3 - 2.0 * t2 + t) * m1 + (-2.0 * t3 + 3.0 * t2) * p2 + (t3 - t2) * m2
}

fn roughness(x: f64, y: f64) -> f64 {
    const OCTAVES: [(f64, f64); 3] = [(6.0, 1.0), (2.0, 0.5), (0.7, 0.25)];
    let total: f64 = OCTAVES.iter().map(|o| o.1).sum();
    OCTAVES.iter().enumerate().map(|(k, &(l, a))| a * value_noise(x / l, y / l, k as u64)).sum::<f64>() / total
}

fn value_noise(x: f64, y: f64, seed: u64) -> f64 {
    let (x0, y0) = (x.floor(), y.floor());
    let (fx, fy) = (x - x0, y - y0);
    let smooth = |t: f64| t * t * (3.0 - 2.0 * t);
    let (sx, sy) = (smooth(fx), smooth(fy));
    let (ix, iy) = (x0 as i64, y0 as i64);
    let h = |dx: i64, dy: i64| hash(ix + dx, iy + dy, seed);
    let top = h(0, 0) + (h(1, 0) - h(0, 0)) * sx;
    let bottom = h(0, 1) + (h(1, 1) - h(0, 1)) * sx;
    top + (bottom - top) * sy
}

fn hash(x: i64, y: i64, seed: u64) -> f64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed.wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^= h >> 33;
    h = h.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    h ^= h >> 33;
    (h >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
}

#[derive(Debug)]
struct Grid {
    min: (f64, f64),
    cell: f64,
    dims: (usize, usize),
    starts: Vec<u32>,
    items: Vec<u32>,
    footprints: Vec<Footprint>,
}

impl Grid {
    fn build(nodes: &[Node], triangles: &[Triangle], cell: f64) -> Self {
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for n in nodes {
            lo = (lo.0.min(n.position.x), lo.1.min(n.position.y));
            hi = (hi.0.max(n.position.x), hi.1.max(n.position.y));
        }
        let dims = (((hi.0 - lo.0) / cell).floor() as usize + 1, ((hi.1 - lo.1) / cell).floor() as usize + 1);
        let cells_of = |t: &Triangle| {
            let p = t.v.map(|k| nodes[k as usize].position);
            let x0 = ((p.iter().map(|q| q.x).fold(f64::MAX, f64::min) - lo.0) / cell).floor() as usize;
            let x1 = ((p.iter().map(|q| q.x).fold(f64::MIN, f64::max) - lo.0) / cell).floor() as usize;
            let y0 = ((p.iter().map(|q| q.y).fold(f64::MAX, f64::min) - lo.1) / cell).floor() as usize;
            let y1 = ((p.iter().map(|q| q.y).fold(f64::MIN, f64::max) - lo.1) / cell).floor() as usize;
            (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| y * dims.0 + x))
        };
        let footprints: Vec<Footprint> = triangles.iter().map(|t| Footprint::new(t.v.map(|k| nodes[k as usize].position))).collect();
        let indexed = || triangles.iter().enumerate().filter(|(ti, _)| !footprints[*ti].degenerate());
        let mut counts = vec![0u32; dims.0 * dims.1 + 1];
        for (_, t) in indexed() {
            for c in cells_of(t) {
                counts[c + 1] += 1;
            }
        }
        for i in 1..counts.len() {
            counts[i] += counts[i - 1];
        }
        let starts = counts.clone();
        let mut fill = counts;
        let mut items = vec![0u32; *starts.last().unwrap_or(&0) as usize];
        for (ti, t) in indexed() {
            for c in cells_of(t) {
                items[fill[c] as usize] = ti as u32;
                fill[c] += 1;
            }
        }
        Self { min: lo, cell, dims, starts, items, footprints }
    }

    fn cell(&self, x: f64, y: f64) -> Option<&[u32]> {
        let cx = (x - self.min.0) / self.cell;
        let cy = (y - self.min.1) / self.cell;
        if cx < 0.0 || cy < 0.0 || cx >= self.dims.0 as f64 || cy >= self.dims.1 as f64 {
            return None;
        }
        let c = cy as usize * self.dims.0 + cx as usize;
        Some(&self.items[self.starts[c] as usize..self.starts[c + 1] as usize])
    }
}


fn curvature_kerbs(stations: &[Station], ds: f64, kerb_radius: f64) -> Vec<[bool; 2]> {
    let n = stations.len();
    let window = (3.0 / ds).ceil() as isize;
    let smooth: Vec<f64> = (0..n as isize)
        .map(|i| {
            let sum: f64 = (-window..=window).map(|k| stations[(i + k).rem_euclid(n as isize) as usize].curvature).sum();
            sum / (2 * window + 1) as f64
        })
        .collect();
    let at = |i: isize| smooth[i.rem_euclid(n as isize) as usize];
    let way = |i: isize, radius: f64| if at(i).abs() > 1.0 / radius { at(i).signum() as i8 } else { 0 };
    let mut dir = vec![0i8; n];
    for i in 0..n as isize {
        let d = way(i, kerb_radius);
        if d == 0 || dir[i as usize] != 0 {
            continue;
        }
        for step in [-1isize, 1] {
            let mut j = i;
            for _ in 0..n {
                if way(j, 2.0 * kerb_radius) != d {
                    break;
                }
                dir[j.rem_euclid(n as isize) as usize] = d;
                j += step;
            }
        }
    }
    let start = (0..n).find(|&i| dir[i] != dir[(i + n - 1) % n]).unwrap_or(0);
    let mut runs: Vec<(isize, isize, i8)> = Vec::new();
    let mut i = 0;
    while i < n {
        let d = dir[(start + i) % n];
        let mut len = 1;
        while i + len < n && dir[(start + i + len) % n] == d {
            len += 1;
        }
        if d != 0 {
            let a = (start + i) as isize;
            match runs.last_mut() {
                Some(last) if last.2 == d && a - last.1 <= (KERB_MERGE / ds) as isize => last.1 = a + len as isize - 1,
                _ => runs.push((a, a + len as isize - 1, d)),
            }
        }
        i += len;
    }
    if runs.len() > 1 {
        let (first, last) = (runs[0], runs[runs.len() - 1]);
        if first.2 == last.2 && first.0 + n as isize - last.1 <= (KERB_MERGE / ds) as isize {
            runs[0].0 = last.0 - n as isize;
            runs.pop();
        }
    }
    let mut kerbs = vec![[false; 2]; n];
    let (ramp, exit) = ((KERB_END_RAMP / ds).ceil() as isize, (KERB_EXIT / ds).ceil() as isize);
    for (a, b, d) in runs {
        let apex = (a..=b).max_by(|&p, &q| at(p).abs().total_cmp(&at(q).abs())).unwrap_or(a);
        let inside = usize::from(d > 0);
        for (from, to, side) in [(a - ramp, b + ramp, inside), (apex, b + exit, 1 - inside)] {
            for k in from..=to {
                kerbs[k.rem_euclid(n as isize) as usize][side] = true;
            }
        }
    }
    kerbs
}

fn kerb_stations(kerbs: &[KerbDefinition], stations: &[Station], length: f64) -> Result<Vec<[Option<KerbKind>; 2]>, String> {
    let mut out = vec![[None; 2]; stations.len()];
    for (k, kerb) in kerbs.iter().enumerate() {
        if !((0.0..length).contains(&kerb.from) && (0.0..length).contains(&kerb.to) && kerb.from != kerb.to) {
            return Err(format!("[[kerb]] {k}: from {} and to {} must differ, each in [0, {length:.0}) m", kerb.from, kerb.to));
        }
        let [narrowest, widest] = KERB_WIDTH;
        if let Some(w) = kerb.width.filter(|w| !(narrowest..=widest).contains(w)) {
            return Err(format!("[[kerb]] {k}: width {w} must be in [{narrowest}, {widest}] m"));
        }
        let span = (kerb.to - kerb.from).rem_euclid(length);
        for (i, st) in stations.iter().enumerate() {
            if (st.s - kerb.from).rem_euclid(length) > span {
                continue;
            }
            for &side in kerb.side.sides() {
                if out[i][side].is_some() {
                    let name = if side == 0 { "right" } else { "left" };
                    return Err(format!("[[kerb]] {k}: overlaps another kerb on the {name} at s = {:.0} m", st.s));
                }
                out[i][side] = Some(kerb.kind);
            }
        }
    }
    Ok(out)
}

fn banked_left_of(st: &Station) -> Vec3 {
    st.left * st.bank.pcos() + Vec3::Z * st.bank.psin()
}

fn neighbour_limits(stations: &[Station], ds: f64, kerb_strip: &[[f64; 2]], reach: f64, same: f64) -> Vec<[f64; 2]> {
    let n = stations.len();
    let length = ds * n as f64;
    let span = 2.0 * reach;
    let mut limits = vec![[f64::INFINITY; 2]; n];
    if 2.0 * span >= length {
        return limits;
    }
    let key = |p: Vec3| ((p.x / span).floor() as i64, (p.y / span).floor() as i64);
    let mut buckets: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (j, st) in stations.iter().enumerate() {
        buckets.entry(key(st.centre)).or_default().push(j);
    }
    for (i, a) in stations.iter().enumerate() {
        let (kx, ky) = key(a.centre);
        let forward = Vec3::new(a.tangent.x, a.tangent.y, 0.0).try_normalize().unwrap_or(Vec3::X);
        for bx in kx - 1..=kx + 1 {
            for by in ky - 1..=ky + 1 {
                let Some(js) = buckets.get(&(bx, by)) else { continue };
                for &j in js {
                    let b = &stations[j];
                    let along_lap = (b.s - a.s).abs().min(length - (b.s - a.s).abs());
                    if along_lap < 4.0 * same.min(reach) {
                        continue;
                    }
                    let d = Vec3::new(b.centre.x - a.centre.x, b.centre.y - a.centre.y, 0.0);
                    if d.dot(forward).abs() > ds {
                        let toward = d.dot(a.left);
                        let midway = d.length_squared() / (2.0 * toward.abs().max(1e-9));
                        if midway < reach && d.dot(forward).abs() > ACROSS_ABEAM * d.length() {
                            let side = usize::from(toward > 0.0);
                            limits[i][side] = limits[i][side].min(bends::FOLD_SHARE * midway);
                        }
                        continue;
                    }
                    let lateral = d.dot(a.left);
                    if lateral.abs() > span {
                        continue;
                    }
                    let side = usize::from(lateral > 0.0);
                    let (own, other) = (a.half_width + kerb_strip[i][side], b.half_width + kerb_strip[j][0].max(kerb_strip[j][1]));
                    let free = (lateral.abs() - own - other).max(0.0);
                    limits[i][side] = limits[i][side].min(own + 0.5 * free);
                }
            }
        }
    }
    limits
}

#[cfg(test)]
pub(crate) fn zandvoort_with(edit: impl FnOnce(&mut TrackDefinition)) -> Track {
    try_zandvoort_with(edit).unwrap()
}

#[cfg(test)]
pub(crate) fn try_zandvoort_with(edit: impl FnOnce(&mut TrackDefinition)) -> Result<Track, TrackError> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/tracks/zandvoort.toml");
    let mut def: TrackDefinition = toml::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    edit(&mut def);
    let terrain = def.heightmap.as_ref().map(|h| Terrain::from_heightmap(h, &std::fs::read(path.with_file_name(&h.file)).unwrap()).unwrap());
    Track::build_with_terrain(def, terrain)
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) const OVAL: &str = r#"
        name = "test oval"
        width = 10.0
        roughness = 0.0
        points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]
    "#;

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    #[test]
    fn surface_is_flat_asphalt_on_the_centreline_and_grass_beyond() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let c = t.contact(Vec3::new(100.0, 0.0, 0.5));
        assert_eq!(c.properties, Material::Asphalt.properties());
        assert!(c.point.z.abs() < 1e-9 && (c.normal.z - 1.0).abs() < 1e-9, "{c:?}");
        let g = t.contact(Vec3::new(100.0, -8.0, 0.5));
        assert_eq!(g.properties, Material::Grass.properties());
        assert!((g.point.z + GRASS_DROP).abs() < 1e-9);
        let far = t.contact(Vec3::new(5000.0, 5000.0, 0.5));
        assert_eq!(far.point.z, 0.0);
    }

    fn oval_with_profile(row: &str) -> String {
        format!("{OVAL}\nprofile = [{}]\n", [row; 8].join(", "))
    }

    #[test]
    fn a_zero_profile_is_the_plane() {
        let plain = Track::from_toml_str(OVAL).unwrap();
        let zero = Track::from_toml_str(&oval_with_profile("[0, 0, 0, 0, 0]")).unwrap();
        assert_eq!(zero.ring, RING);
        assert_eq!(plain.track_render_mesh(), zero.track_render_mesh());
        for p in [Vec3::new(100.0, 2.0, 1.0), Vec3::new(230.0, 30.0, 1.0), Vec3::new(100.0, -5.5, 1.0)] {
            assert_eq!(plain.contact(p).point, zero.contact(p).point);
        }
    }

    #[test]
    fn the_surface_follows_the_profile() {
        let t = Track::from_toml_str(&oval_with_profile("[0.2, 0.0, -0.1, 0.0, 0.2]")).unwrap();
        assert_eq!(t.ring, PROFILE_RING);
        let st = t.stations()[100];
        assert!((st.profile_height(0.0) + 0.1).abs() < 1e-9 && (st.profile_height(-5.0) - 0.2).abs() < 1e-9);
        let at = |offset: f64| t.contact(st.centre + st.left * offset + Vec3::Z);
        for (offset, z) in [(0.0, -0.1), (2.5, 0.0), (-2.5, 0.0), (1.25, -0.05), (-3.75, 0.1), (4.7, 0.176)] {
            let c = at(offset);
            assert!((c.point.z - z).abs() < 1e-6, "{offset} m: {} vs {z}", c.point.z);
            assert!(matches!(t.material_at(c.point), Material::Asphalt | Material::Line), "{offset} m");
        }
        let plain = Track::from_toml_str(OVAL).unwrap();
        let rise = |offset: f64| at(offset).point.z - plain.contact(st.centre + st.left * offset + Vec3::Z).point.z;
        assert!((rise(5.5) - (0.2 + 0.08 * 0.5)).abs() < 1e-6, "{}", rise(5.5));
        assert!((rise(-7.0) - (0.2 + 0.08 * t.definition.kerb_width)).abs() < 1e-6, "{}", rise(-7.0));
        assert!(at(3.75).normal.y < -0.03 && at(-3.75).normal.y > 0.03, "{:?} {:?}", at(3.75).normal, at(-3.75).normal);
        assert!((st.bank_at(3.75) - 0.08f64.patan()).abs() < 1e-9 && st.bank_at(0.0).abs() < 1e-9);
        assert!((st.surface_rise(-3.75) - 0.1).abs() < 1e-9);
        assert!(Track::from_toml_str(&format!("{OVAL}\nprofile = [[0, 0, 0, 0, 0]]\n")).is_err());
    }

    #[test]
    fn painted_lines_are_their_own_material() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let at = |s: usize, offset: f64| {
            let st = t.stations()[s];
            t.contact(st.centre + st.left * offset + st.tangent * 0.5 + Vec3::Z)
        };
        let line = Material::Line.properties();
        assert_eq!(line.grip, DEFAULT_LINE_GRIP);
        assert_eq!(t.properties(Material::Line), line);
        for offset in [4.81, 4.9, 4.99, -4.81, -4.9, -4.99] {
            assert_eq!(at(50, offset).properties, line, "edge line at {offset}");
            assert_eq!(t.material_at(at(50, offset).point), Material::Line);
        }
        for offset in [0.0, 4.79, -4.79] {
            assert_eq!(at(50, offset).properties, SurfaceProperties::ASPHALT, "asphalt at {offset}");
        }
        assert_eq!(at(50, 5.1).properties, Material::Grass.properties());
        for offset in [-4.5, 0.0, 3.0] {
            assert_eq!(at(0, offset).properties, line, "start line at {offset}");
            assert_eq!(at(1, offset).properties, SurfaceProperties::ASPHALT);
        }
        assert_eq!(Material::Line.roughness_scale(), Material::Asphalt.roughness_scale());
        assert_eq!(strip_color(4, Material::Line, 7.0), [0.6, 0.6, 0.58]);
        assert_eq!(strip_color(5, Material::Asphalt, 7.0), [0.045, 0.045, 0.05]);
        const { assert!(GRASS_COLOR[0] > 0.66 * GRASS_COLOR[1] && TERRAIN_COLOR[0] > 0.66 * TERRAIN_COLOR[1]) };
        let red_share = |c: [f32; 3]| c[0] / c[1];
        for s in [0.0, 37.0, 120.0, 503.0] {
            let w = wear_at(s);
            assert!((0.35..=1.0).contains(&w), "wear {w} at {s}");
            for j in [2, 3, 7, 8] {
                assert!(red_share(vertex_color(j, Material::Grass, s, 0)) > red_share(GRASS_COLOR), "strip {j} beside the asphalt not worn");
            }
            assert!(red_share(vertex_color(1, Material::Grass, s, 1)) > red_share(vertex_color(1, Material::Grass, s, 0)), "right verge: inner edge worn, outer not");
            assert!(red_share(vertex_color(9, Material::Grass, s, 0)) > red_share(vertex_color(9, Material::Grass, s, 1)), "left verge: inner edge worn, outer not");
            assert_eq!(vertex_color(0, Material::Grass, s, 0), ROUGH_GRASS_COLOR);
            assert_eq!(vertex_color(5, Material::Asphalt, s, 0), strip_color(5, Material::Asphalt, s));
        }
        assert_eq!(t.material_at(Vec3::new(5000.0, 5000.0, 0.0)), Material::Grass);
    }

    fn oval_with_runoff() -> Track {
        let text = format!(
            "{OVAL}\n[[runoff]]\nsurface = \"gravel\"\nside = \"right\"\nfrom = 40.0\nto = 160.0\ndepth = 20.0\n\
             [[runoff]]\nsurface = \"asphalt\"\nside = \"left\"\nfrom = 40.0\nto = 160.0\ndepth = 10.0\n"
        );
        Track::from_toml_str(&text).unwrap()
    }

    #[test]
    fn runoff_zones_replace_the_flat_verge() {
        let (plain, t) = (Track::from_toml_str(OVAL).unwrap(), oval_with_runoff());
        let point = |t: &Track, s: f64, offset: f64| {
            let st = t.stations()[t.station_index(s)];
            st.centre + st.left * offset + st.tangent * 0.5 + Vec3::Z * 0.5
        };
        let at = |s: f64, offset: f64| t.contact(point(&t, s, offset));
        let (kerb_end, gravel, paved) = (6.2, Material::Gravel.properties(), Material::RunoffAsphalt.properties());
        for y in [-(kerb_end + 0.5), -15.0, -(kerb_end + 19.5)] {
            let c = at(100.0, y);
            assert_eq!(c.properties, gravel, "offset {y}");
            let below = point(&t, 100.0, y).z - 0.5 - c.point.z;
            assert!((GRASS_DROP - 0.01..=GRAVEL_DROP + 0.01).contains(&below), "gravel at offset {y}: {below} m below the track's plane");
        }
        assert_eq!(at(100.0, -5.5).properties, Material::Grass.properties(), "the kerb's strip stays grass beside gravel");
        assert_eq!(at(100.0, -(kerb_end + 20.5)).properties, Material::Grass.properties(), "the slope beyond");
        for y in [5.5, kerb_end + 0.5, kerb_end + 9.5] {
            let c = at(100.0, y);
            assert_eq!(c.properties, paved, "offset {y}");
            let below = point(&t, 100.0, y).z - 0.5 - c.point.z;
            assert!(below.abs() < 0.01, "flush: {below} m below at offset {y}");
        }
        assert_eq!(at(100.0, kerb_end + 10.5).properties, Material::Grass.properties());
        assert_eq!(at(45.0, -(kerb_end + 7.5)).properties, gravel);
        assert_eq!(at(45.0, -(kerb_end + 9.5)).properties, Material::Grass.properties());
        let i = t.station_index(45.0);
        assert!((t.runoff_at(i)[0].unwrap().depth - 8.0).abs() < 0.1, "{:?}", t.runoff_at(i));
        for (s, y) in [(20.0, -8.0), (20.0, 8.0), (180.0, -12.0), (300.0, 9.0)] {
            let (a, b) = (at(s, y), plain.contact(point(&plain, s, y)));
            assert!(a.properties == b.properties && (a.point - b.point).length() < 1e-3, "s {s} offset {y}: {a:?} vs {b:?}");
        }
        assert_eq!(t.runoff_at(t.station_index(20.0)), [None, None]);
        let outer = t.verge_outer(t.station_index(100.0));
        assert!((outer[0] - (kerb_end + 20.0 + 11.0)).abs() < 1e-6 && (outer[1] - (kerb_end + 10.0 + 11.0)).abs() < 1e-6, "{outer:?}");
        assert_eq!(t.verge_meets_neighbour(t.station_index(100.0)), [false, false]);
        assert_eq!(t.edge_offset_at(t.station_index(100.0)), 5.0);
        assert!(gravel.grip < Material::Grass.properties().grip && gravel.rolling_resistance > 5.0 * Material::Grass.properties().rolling_resistance);
        assert!(paved.grip > 0.9 && paved.rolling_resistance == 0.0);
        assert!(!Material::Gravel.takes_marks() && !Material::Grass.takes_marks() && Material::RunoffAsphalt.takes_marks());
        let (vertices, _) = t.track_render_mesh();
        let paved_vertices: Vec<_> = vertices.iter().filter(|v| v.material == Material::RunoffAsphalt).collect();
        assert!(paved_vertices.len() > 400);
        assert!(paved_vertices.iter().all(|v| (v.offset.abs() - t.track_map_half_width()).abs() < 1e-9 && v.color == RUNOFF_ASPHALT_COLOR));
        assert!(vertices.iter().filter(|v| v.material == Material::Gravel).all(|v| v.color == GRAVEL_COLOR));
    }

    #[test]
    fn runoff_zones_are_checked() {
        let with = |zones: &str| Track::from_toml_str(&format!("{OVAL}\n{zones}"));
        let zone = |side: &str, from: f64, to: f64, depth: f64| {
            format!("[[runoff]]\nsurface = \"gravel\"\nside = \"{side}\"\nfrom = {from:?}\nto = {to:?}\ndepth = {depth:?}\n")
        };
        let err = |r: Result<Track, TrackError>| r.err().map(|e| e.to_string()).unwrap_or_default();
        assert!(err(with(&zone("right", 40.0, 40.0, 10.0))).contains("must differ"));
        assert!(err(with(&zone("right", 40.0, 9000.0, 10.0))).contains("must differ, each in [0"));
        assert!(err(with(&zone("right", 40.0, 80.0, 0.5))).contains("depth 0.5"));
        let overlap = with(&format!("{}{}", zone("both", 40.0, 80.0, 10.0), zone("left", 70.0, 120.0, 10.0)));
        assert!(err(overlap).contains("overlaps another zone on the left"));
        assert!(with(&format!("{}{}", zone("right", 40.0, 80.0, 10.0), zone("left", 70.0, 120.0, 10.0))).is_ok());
        assert!(err(with("[[runoff]]\nsurface = \"sand\"\nside = \"left\"\nfrom = 1.0\nto = 2.0\ndepth = 5.0\n")).contains("sand"));
        let lap = Track::from_toml_str(OVAL).unwrap().length();
        let t = with(&zone("both", lap - 20.0, 30.0, 6.0)).unwrap();
        for s in [lap - 10.0, 0.0, 25.0] {
            assert!(t.runoff_at(t.station_index(s)).iter().all(|r| r.is_some_and(|r| r.material == Material::Gravel)), "s {s}");
        }
        assert_eq!(t.runoff_at(t.station_index(40.0)), [None, None]);
        assert_eq!(t.runoff_at(t.station_index(lap - 30.0)), [None, None]);
    }

    #[test]
    fn surface_conditions_from_the_track_file() {
        let dry = Track::from_toml_str(OVAL).unwrap();
        assert_eq!(dry.conditions(), SurfaceConditions::default());
        for m in Material::ALL {
            assert_eq!(dry.properties(m), m.properties(), "{m:?}");
        }
        let custom = Track::from_toml_str(&format!("{OVAL}\n[surface]\nline_grip = 0.8\nwetness = 1.0\n")).unwrap();
        let grip = |m: Material| custom.properties(m).grip;
        assert!((grip(Material::Asphalt) - 0.70).abs() < 1e-12);
        assert!((grip(Material::Line) - 0.8 * LINE_WET_RATIO).abs() < 1e-12);
        assert!((grip(Material::Kerb) - 0.50).abs() < 1e-12);
        assert!((grip(Material::Grass) - 0.30).abs() < 1e-12);
        assert_eq!(custom.properties(Material::Grass).rolling_resistance, 0.04);
        let mut damp = Track::from_toml_str(OVAL).unwrap();
        damp.set_wetness(0.5);
        assert!((damp.properties(Material::Asphalt).grip - 0.775).abs() < 1e-12);
        assert!((damp.properties(Material::Line).grip - 0.9 * (1.0 - 0.75 * (1.0 - LINE_WET_RATIO))).abs() < 1e-12);
        let c = damp.contact(Vec3::new(100.0, 0.0, 0.5));
        assert_eq!(c.properties, damp.properties(Material::Asphalt));
        assert_eq!((wet_blend(0.0), wet_blend(1.0), wet_blend(-1.0), wet_blend(2.0)), (0.0, 1.0, 0.0, 1.0));
        assert!((1..=10).all(|k| wet_blend(0.1 * f64::from(k)) > wet_blend(0.1 * f64::from(k - 1))));
        for bad in ["line_grip = 0.0", "line_grip = 2.5", "wetness = 1.5", "wetness = -0.1", "dryness = 1.0"] {
            assert!(Track::from_toml_str(&format!("{OVAL}\n[surface]\n{bad}\n")).is_err(), "{bad}");
        }
    }

    #[test]
    fn bends_get_kerbs() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let loc = t.locate(Vec3::new(260.0, 60.0, 0.0), None);
        let st = t.stations()[loc.index];
        let kerb_point = st.centre + st.left * (5.0 + 0.7);
        let c = t.contact(kerb_point + Vec3::Z);
        assert_eq!(c.properties, Material::Kerb.properties());
        assert!(c.point.z > 0.02, "kerb raised: {}", c.point.z);
    }

    #[test]
    fn kerbs_on_the_inside_and_at_the_exit() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let side = |x: f64, y: f64, sign: f64| {
            let st = t.stations()[t.locate(Vec3::new(x, y, 0.0), None).index];
            t.material_at(st.centre + st.left * (sign * (st.half_width + 0.7)))
        };
        let (entry, exit) = ((200.0 + 60.0 * 0.707, 60.0 - 60.0 * 0.707), (200.0 + 60.0 * 0.45, 60.0 + 60.0 * 0.89));
        assert_eq!(side(entry.0, entry.1, 1.0), Material::Kerb, "apex kerb on the inside");
        assert_eq!(side(entry.0, entry.1, -1.0), Material::Grass, "no kerb outside on the way in");
        assert_eq!(side(exit.0, exit.1, 1.0), Material::Kerb);
        assert_eq!(side(exit.0, exit.1, -1.0), Material::Kerb, "exit kerb outside");
        assert_eq!(side(100.0, 0.0, 1.0), Material::Grass);
        assert_eq!(side(100.0, 0.0, -1.0), Material::Grass);
    }

    #[test]
    fn listed_kerbs_replace_the_curvature_rule() {
        let text = format!(
            "{OVAL}\n[[kerb]]\nside = \"left\"\nfrom = 60.0\nto = 140.0\nwidth = 2.4\nkind = \"flat\"\n\
             [[kerb]]\nside = \"right\"\nfrom = 700.0\nto = 20.0\nwidth = 0.8\n"
        );
        let t = Track::from_toml_str(&text).unwrap();
        let length = t.length();
        let at = |s: f64, offset: f64| {
            let st = t.stations()[t.station_index(s)];
            st.centre + st.left * offset + Vec3::Z
        };
        let i = t.station_index(100.0);
        assert_eq!(t.kerb_kinds()[i], [None, Some(KerbKind::Flat)]);
        assert!((t.kerb_strip(i)[1] - 2.4).abs() < 1e-9 && (t.kerb_strip(i)[0] - t.definition.kerb_width).abs() < 1e-9, "{:?}", t.kerb_strip(i));
        for offset in [5.3, 6.5, 7.2] {
            let c = t.contact(at(100.3, offset));
            assert_eq!(c.properties, Material::Kerb.properties(), "{offset}");
            assert!((c.point.z - FLAT_KERB_HEIGHT).abs() < 2e-3, "flat kerb at {offset}: {}", c.point.z);
        }
        assert_eq!(t.material_at(at(100.3, 7.6)), Material::Grass, "the verge beyond it");
        assert!((t.kerb_strip(t.station_index(60.0))[1] - t.definition.kerb_width).abs() < 1e-9);
        let st = t.stations()[t.station_index(length - 10.0)];
        let zs: Vec<f64> = (0..8).map(|k| t.contact(st.centre + st.tangent * (0.1 * f64::from(k)) - st.left * 5.4 + Vec3::Z).point.z).collect();
        assert!(zs.iter().all(|&z| z > 0.02), "{zs:?}");
        assert!(zs.iter().fold(0.0f64, |a, &z| a.max(z)) - zs.iter().fold(1.0f64, |a, &z| a.min(z)) > 0.003, "ridges {zs:?}");
        assert_eq!(t.kerb_kinds()[t.station_index(10.0)][0], Some(KerbKind::Raised));
        let rule = Track::from_toml_str(OVAL).unwrap();
        let bend = t.station_index(330.0);
        assert!(rule.kerbs()[bend].iter().any(|&k| k) && t.kerbs()[bend] == [false, false]);
        for bad in ["side = \"right\"\nfrom = 60.0\nto = 140.0\nwidth = 5.0", "side = \"both\"\nfrom = 120.0\nto = 150.0", "side = \"right\"\nfrom = 60.0\nto = 1e4"] {
            let text = format!("{OVAL}\n[[kerb]]\nside = \"left\"\nfrom = 60.0\nto = 140.0\n[[kerb]]\n{bad}\n");
            assert!(matches!(Track::from_toml_str(&text), Err(TrackError::Invalid(_))), "{bad}");
        }
    }

    #[test]
    fn verges_stop_between_parts_side_by_side() {
        let t = Track::from_toml_str(
            r#"
            name = "waist"
            width = 8.0
            roughness = 0.0
            points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [290, -50, 0], [370, 6, 0.2], [290, 62, 0.4],
                      [200, 12, 0.4], [100, 12, 0.4], [0, 12, 0.4], [-90, 62, 0.4], [-170, 6, 0.2], [-90, -50, 0]]
            "#,
        )
        .unwrap();
        let mut checked = 0;
        for st in t.stations().iter().filter(|st| (50.0..150.0).contains(&st.centre.x)) {
            let c = t.contact(st.centre + Vec3::Z * 0.3);
            assert_eq!(c.properties, Material::Asphalt.properties(), "s = {:.0}: {:?}", st.s, c);
            assert!((c.point.z - st.centre.z).abs() < 0.02, "s = {:.0}", st.s);
            checked += 1;
        }
        assert!(checked > 150, "{checked}");
        let low = t.contact(Vec3::new(100.0, 5.6, 1.0)).point.z;
        let high = t.contact(Vec3::new(100.0, 6.4, 1.0)).point.z;
        assert!(low < 0.1 && high > 0.25, "grass {low:.3} / {high:.3} m either side of the midline");
        let oval = Track::from_toml_str(OVAL).unwrap();
        assert!(neighbour_limits(oval.stations(), oval.length() / oval.stations().len() as f64, &vec![[1.0; 2]; oval.stations().len()], 20.0, 20.0).iter().all(|l| l[0].is_infinite() && l[1].is_infinite()));
    }

    #[test]
    fn locate_and_start_position() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let st = t.stations()[50];
        let loc = t.locate(st.centre + st.left * 2.0 + st.tangent * 0.3, None);
        assert!((loc.s - st.s - 0.3).abs() < 0.01 && (loc.offset - 2.0).abs() < 0.01, "{loc:?}");
        let last = t.stations()[t.stations().len() - 1];
        assert!(t.locate(last.centre, Some(0)).s > t.length() - 2.0);
        let (x, y, yaw) = t.start_position();
        let loc = t.locate(Vec3::new(x, y, 0.0), None);
        assert!((loc.s - (t.length() - 15.0)).abs() < 1.0 && loc.offset.abs() < 0.01, "{loc:?}");
        let tangent = t.stations()[loc.index].tangent;
        assert!((yaw - tangent.y.patan2(tangent.x)).abs() < 1e-9);
    }

    #[test]
    fn locate_is_continuous_between_stations() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let st = t.stations();
        let n = st.len();
        let ds = t.length() / n as f64;
        for side in [-4.0, 4.0] {
            let at = |u: f64| {
                let (i, f) = (u.floor() as usize % n, u - u.floor());
                let j = (i + 1) % n;
                let left = (st[i].left * (1.0 - f) + st[j].left * f).try_normalize().unwrap_or(st[i].left);
                st[i].centre * (1.0 - f) + st[j].centre * f + left * side
            };
            let step = 0.01 / ds;
            let mut hint = None;
            let mut last: Option<Location> = None;
            let (mut most, mut least, mut across) = (0.0_f64, f64::INFINITY, 0.0_f64);
            let mut u = 0.0;
            while u < n as f64 {
                let loc = t.locate(at(u), hint);
                hint = Some(loc.index);
                if let Some(l) = last {
                    let d = (loc.s - l.s).rem_euclid(t.length());
                    most = most.max(d);
                    least = least.min(d);
                    across = across.max((loc.offset - l.offset).abs());
                }
                last = Some(loc);
                u += step;
            }
            assert!(least > 0.008 && most < 0.012, "side {side}: s moved {least:.4}..{most:.4} m a step");
            assert!(across < 1e-3, "side {side}: offset moved {across:.5} m in a step");
        }
    }

    #[test]
    fn lap_timer_times_forward_laps_and_voids_reversing() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let mut timer = LapTimer::new();
        let speed = 50.0;
        let lap = t.length() / speed;
        let dt = 0.01;
        let mut time = 0.0;
        let stations = t.stations();
        let n = stations.len();
        let mut laps = Vec::new();
        while time < 2.0 * lap {
            let s = (t.length() - 30.0 + speed * time).rem_euclid(t.length());
            let i = ((s / t.length()) * n as f64) as usize % n;
            if let Some(l) = timer.update(&t, stations[i].centre, None, time).lap {
                laps.push(l.time);
            }
            time += dt;
        }
        assert_eq!(laps.len(), 1, "out lap untimed, then one full lap: {laps:?}");
        assert!((laps[0] - lap).abs() < 0.05, "{} vs {lap}", laps[0]);
    }

    #[test]
    fn a_hairpin_whose_legs_overlap_is_rejected() {
        let tight = r#"
            name = "hairpin"
            width = 12.0
            points = [[0, 0, 0], [50, 0, 0], [100, 0, 0], [104, 4, 0], [100, 8, 0], [50, 8, 0], [0, 8, 0], [-4, 4, 0]]
        "#;
        assert!(matches!(Track::from_toml_str(tight), Err(TrackError::Invalid(_))));
    }

    #[test]
    fn render_mesh_triangles_wind_counter_clockwise_from_above() {
        for t in [Track::from_toml_str(OVAL).unwrap(), Track::load(&data(), "tracks/zandvoort.toml").unwrap()] {
            let (v, idx) = t.render_mesh();
            let mut checked = 0;
            for tri in idx.chunks(3) {
                let [a, b, c] = [0, 1, 2].map(|k| v[tri[k] as usize]);
                let n = (b.position - a.position).cross(c.position - a.position);
                if n.length() < 1e-9 {
                    continue;
                }
                assert!(
                    n.dot(a.normal) > 0.0 && a.normal.z > 0.0,
                    "{}: triangle {tri:?} winds clockwise from its normal or faces down: normal {:?} at {:?} ({:?})",
                    t.name(),
                    a.normal,
                    a.position,
                    a.material
                );
                checked += 1;
            }
            assert!(checked > 1000, "{checked} triangles");
        }
    }

    #[test]
    fn render_vertices_carry_track_coordinates() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let (v, _) = t.track_render_mesh();
        for w in v.iter().filter(|w| w.offset != PIT_RENDER_OFFSET && w.material != Material::RunoffAsphalt).step_by(7) {
            let loc = t.locate(w.position, None);
            let ds = (w.s - loc.s).abs().min((w.s - loc.s - t.length()).abs()).min((w.s - loc.s + t.length()).abs());
            assert!(ds < 0.6, "s {} vs {}", w.s, loc.s);
            assert!((w.offset - loc.offset).abs() < 0.3, "offset {} vs {} at s {}", w.offset, loc.offset, w.s);
            assert!((-1e-9..=t.length() + 1e-9).contains(&w.s));
        }
        assert!(v.iter().any(|w| (w.s - t.length()).abs() < 1e-9), "the last cross-section runs to the lap length");
        let half = t.stations()[0].half_width;
        let asphalt: Vec<_> = v.iter().filter(|w| w.material == Material::Line && w.s < 1e-9).collect();
        assert!(asphalt.iter().any(|w| (w.offset - half).abs() < 0.2) && asphalt.iter().any(|w| (w.offset + half).abs() < 0.2), "{half}");
    }

    #[test]
    fn render_surface_follows_the_render_mesh() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        for st in t.stations().iter().skip(3).step_by(37) {
            let p = st.centre + st.left * 1.3;
            let (z, material) = t.render_surface(p + Vec3::new(0.0, 0.0, 1.0)).expect("on the track");
            assert_eq!(material, Material::Asphalt, "s = {}", st.s);
            let contact = t.contact(p + Vec3::new(0.0, 0.0, 1.0));
            assert!((contact.point.z - z).abs() < 0.03, "{} vs {z}", contact.point.z);
        }
        assert!(t.render_surface(Vec3::new(1e5, 1e5, 0.0)).is_none());
    }

    #[test]
    fn bundled_track_is_sound() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").expect("track loads");
        let def = &t.definition;
        let reach = 0.5 * def.width + def.kerb_width;
        let asphalt = t.close_approaches(2.0 * reach + 4.0);
        assert!(asphalt.is_empty(), "track overlaps itself: {asphalt:?}");
        let verges = t.close_approaches(2.0 * (reach + def.verge_width));
        assert!(verges.is_empty(), "verges overlap: {verges:?}");
        for st in t.stations().iter().skip(3).step_by(7) {
            let c = t.contact(st.centre + Vec3::Z * 0.3);
            assert_eq!(c.properties, Material::Asphalt.properties(), "s = {}", st.s);
            let z = st.centre.z + st.profile_height(0.0);
            assert!((c.point.z - z).abs() < 0.02, "s = {}: {} vs {z}", st.s, c.point.z);
        }
        let tightest = t.stations().iter().map(|s| s.curvature.abs()).fold(0.0, f64::max);
        let grade = t
            .stations()
            .windows(2)
            .map(|w| ((w[1].centre.z - w[0].centre.z) / (w[1].s - w[0].s)).abs())
            .fold(0.0, f64::max);
        println!(
            "{}: {:.0} m, tightest radius {:.1} m, max grade {:.1} %, {} triangles",
            t.name(),
            t.length(),
            1.0 / tightest,
            100.0 * grade,
            t.triangles.len()
        );
        assert!(1.0 / tightest > 12.0);
    }

    #[test]
    fn per_point_width_sets_the_edges() {
        let text = OVAL.replace(
            "points = [[0, 0, 0], [100, 0, 0], [200, 0, 0],",
            "points = [[0, 0, 0, 0, 8], [100, 0, 0, 0, 8], [200, 0, 0, 0, 14],",
        );
        let t = Track::from_toml_str(&text).unwrap();
        let (narrow, wide) = t.edge_offset_range();
        assert!((3.5..=4.0 + 1e-9).contains(&narrow) && (7.0 - 1e-9..7.5).contains(&wide), "{narrow} {wide}");
        let at = |x: f64| t.locate(Vec3::new(x, 0.0, 0.0), None);
        assert!((t.edge_offset_at(t.locate(Vec3::new(100.0, 120.0, 0.0), None).index) - 5.0).abs() < 0.05);
        assert!((t.edge_offset_at(at(100.0).index) - 4.0).abs() < 0.05);
        assert!((t.edge_offset_at(at(200.0).index) - 7.0).abs() < 0.05);
        let mid = t.edge_offset_at(at(150.0).index);
        assert!(mid > 4.2 && mid < 6.8, "{mid}");
        assert_eq!(t.material_at(Vec3::new(100.0, -5.0, 0.0)), Material::Grass);
        assert_eq!(t.material_at(Vec3::new(200.0, -5.0, 0.0)), Material::Asphalt);
        let st = t.stations()[at(200.0).index];
        assert_eq!(t.material_at(st.centre - st.left * (st.half_width - 0.1)), Material::Line);
        assert_eq!(t.material_at(st.centre - st.left * (st.half_width - 0.3)), Material::Asphalt);
        assert!(Track::from_toml_str(&OVAL.replace("[0, 0, 0],", "[0, 0, 0, 0, 0.3],")).is_err());
    }

    fn heightmap_def(cols: usize, rows: usize) -> HeightmapDefinition {
        HeightmapDefinition { file: "test.height".into(), origin: [-100.0, -50.0], cell: 2.0, cols, rows, scale: 0.01 }
    }

    #[test]
    fn heightmap_terrain_is_measured_ground() {
        let (cols, rows) = (200, 120);
        let bytes: Vec<u8> = (0..rows)
            .flat_map(|y| (0..cols).map(move |x| (x, y)))
            .flat_map(|(x, y)| {
                let inside = x > 3 && y > 3 && x < cols - 4 && y < rows - 4;
                i16::from(inside).wrapping_mul(100).to_le_bytes()
            })
            .collect();
        let terrain = Terrain::from_heightmap(&heightmap_def(cols, rows), &bytes).unwrap();
        assert!((terrain.height(100.0, 60.0) - 1.0).abs() < 1e-9);
        assert_eq!(terrain.height(-500.0, 0.0), 0.0);
        let mut def: TrackDefinition = toml::from_str(OVAL).unwrap();
        def.heightmap = Some(heightmap_def(cols, rows));
        assert!(Track::build(def.clone()).is_err(), "a heightmap needs its file");
        let t = Track::build_with_terrain(def, Some(terrain)).unwrap();
        let ground = t.contact(Vec3::new(100.0, 60.0, 5.0));
        assert_eq!(ground.properties, Material::Grass.properties());
        assert!((ground.point.z - 1.0).abs() < 1e-9, "{ground:?}");
        assert!(t.verge_edge_step() < 0.05, "{}", t.verge_edge_step());
        assert!(Terrain::from_heightmap(&heightmap_def(cols, rows), &bytes[2..]).unwrap_err().contains("bytes"));
        let mut raised = bytes.clone();
        raised[0] = 1;
        assert!(Terrain::from_heightmap(&heightmap_def(cols, rows), &raised).unwrap_err().contains("border"));
    }

    #[test]
    fn zandvoort_is_sound() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").expect("track loads");
        assert!((t.length() - 4259.0).abs() < 25.0, "{} m", t.length());
        let (narrow, wide) = t.edge_offset_range();
        assert!(narrow > 3.8 && wide < 7.5, "{narrow} .. {wide}");
        let crossings = t.close_approaches(2.0 * (wide + t.definition.kerb_width) + 4.0);
        assert!(crossings.is_empty(), "track overlaps itself: {crossings:?}");
        for st in t.stations().iter().skip(3).step_by(7) {
            let c = t.contact(st.centre + Vec3::Z * 0.3);
            assert_eq!(c.properties, Material::Asphalt.properties(), "s = {}", st.s);
            let z = st.centre.z + st.profile_height(0.0);
            assert!((c.point.z - z).abs() < 0.02, "s = {}: {} vs {z}", st.s, c.point.z);
        }
        let (lo, hi) = t.stations().iter().fold((f64::MAX, f64::MIN), |(lo, hi), s| (lo.min(s.centre.z), hi.max(s.centre.z)));
        assert!((hi - lo - 8.6).abs() < 1.0, "elevation {lo:.1} .. {hi:.1} m");
        assert!(t.terrain().range().0 >= 0.0);
        assert!(t.verge_edge_step() < 0.05, "{}", t.verge_edge_step());
    }
}

#[cfg(test)]
mod continuity_tests {
    use super::*;

    #[test]
    fn contact_normal_is_continuous_along_a_wheel_line() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let t = Track::load(&data, "tracks/zandvoort.toml").unwrap();
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for offset in [-0.65, 0.65] {
            let mut prev: Option<Vec3> = None;
            for i in 0..n {
                let (a, b) = (st[i], st[(i + 1) % n]);
                for k in 0..20 {
                    let f = f64::from(k) / 20.0;
                    let p = a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset;
                    let normal = t.contact(p + Vec3::Z * 0.3).normal;
                    if let Some(n0) = prev {
                        worst = worst.max((normal - n0).length());
                    }
                    prev = Some(normal);
                }
            }
        }
        assert!(worst < 0.002, "normal jumped {worst:.4} rad");
    }

    #[test]
    fn surface_slope_is_continuous_along_a_wheel_line() {
        let t = zandvoort_with(|def| def.roughness = 0.0);
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for offset in [-0.65, 0.65] {
            let mut prev: Option<(Vec3, f64)> = None;
            let mut prev_slope: Option<f64> = None;
            for i in 0..n {
                let (a, b) = (st[i], st[(i + 1) % n]);
                for k in 0..20 {
                    let f = f64::from(k) / 20.0;
                    let p = a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset;
                    let z = t.contact(p + Vec3::Z * 0.3).point.z;
                    if let Some((p0, z0)) = prev {
                        let ds = Vec3::new(p.x - p0.x, p.y - p0.y, 0.0).length();
                        let slope = (z - z0) / ds;
                        if let Some(s0) = prev_slope {
                            worst = worst.max((slope - s0).abs());
                        }
                        prev_slope = Some(slope);
                    }
                    prev = Some((p, z));
                }
            }
        }
        assert!(worst < 0.002, "slope kinked by {worst:.4}");
    }
}

#[cfg(test)]
mod terrain_tests {
    use super::*;

    fn zandvoort(terrain: bool) -> Track {
        zandvoort_with(|def| {
            def.roughness = 0.0;
            def.terrain = terrain;
            def.heightmap = None;
            def.pit_lane = None;
        })
    }

    #[test]
    fn track_surface_is_unchanged() {
        let (flat, terrain) = (zandvoort(false), zandvoort(true));
        let n = flat.stations().len();
        let mut checked = 0;
        let mut lean = [0.0f64; 2];
        for (i, st) in flat.stations().iter().enumerate().step_by(3) {
            let next = flat.stations()[(i + 1) % n];
            let (narrow, wide) = (st.half_width.min(next.half_width), st.half_width.max(next.half_width));
            let level = st.bank.abs().max(next.bank.abs()).pcos();
            let strip = |side: usize, f: fn(f64, f64) -> f64| f(flat.kerb_strip(i)[side], flat.kerb_strip((i + 1) % n)[side]);
            for along in [0.0, 0.37, 0.81] {
                let centre = st.centre + (next.centre - st.centre) * along;
                let left = (st.left + (next.left - st.left) * along).try_normalize().unwrap();
                for k in -60..=60 {
                    let offset = 0.2 * f64::from(k);
                    let side = usize::from(offset > 0.0);
                    let kerb_end = (narrow + strip(side, f64::min)) * level;
                    let flat_end = (narrow + strip(side, f64::min) + VERGE_FLAT) * level - 0.2;
                    if offset.abs() > flat_end {
                        continue;
                    }
                    let p = centre + left * offset + Vec3::Z * 0.5;
                    let (a, b) = (flat.contact(p), terrain.contact(p));
                    assert_eq!(a.properties, b.properties, "s = {} offset {offset}", st.s);
                    assert_eq!(a.point.z, b.point.z, "s = {} offset {offset}", st.s);
                    if offset.abs() < kerb_end - 0.15 {
                        assert_eq!(a.normal, b.normal, "s = {} offset {offset}", st.s);
                    } else if offset.abs() > wide + strip(side, f64::max) + 1e-6 {
                        for (lean, (t, c)) in lean.iter_mut().zip([(&flat, a), (&terrain, b)]) {
                            let facet = t.triangle_at(p).unwrap().0.normal;
                            *lean = lean.max((c.normal - facet).length());
                        }
                    }
                    checked += 1;
                }
            }
        }
        let [before, after] = lean.map(f64::to_degrees);
        println!("{checked} points; flat-grass normal leans from its facet by up to {before:.2} deg (flat ground), {after:.2} deg (terrain)");
        assert!(checked > 100_000);
        assert!(before > 10.0 && after < 15.0, "{before:.1} {after:.1}");
    }

    fn verge_slope_clear_of_neighbours(t: &Track) -> VergeSlope {
        let n = t.stations.len();
        let mut all = Vec::with_capacity(2 * n);
        let mut worst = VergeSlope { max: 0.0, s: 0.0, side: 1.0, p95: 0.0 };
        for i in 0..n {
            for (k, (side, (inner, outer))) in [-1.0, 1.0].into_iter().zip(verge_nodes(t.ring)).enumerate() {
                if t.pit_clipped[i][k] || t.verge_meets_neighbour(i)[k] {
                    continue;
                }
                let (a, b) = (t.nodes[i * t.ring + inner].position, t.nodes[i * t.ring + outer].position);
                let across = Vec3::new(b.x - a.x, b.y - a.y, 0.0).length();
                if across < 0.05 {
                    continue;
                }
                let slope = (b.z - a.z).abs().patan2(across);
                all.push(slope);
                if slope > worst.max {
                    worst = VergeSlope { max: slope, s: t.stations[i].s, side, p95: 0.0 };
                }
            }
        }
        all.sort_by(f64::total_cmp);
        worst.p95 = all[(0.95 * (all.len() - 1) as f64).round() as usize];
        worst
    }

    #[test]
    fn verges_are_gentle() {
        let (flat, terrain) = (zandvoort(false), zandvoort(true));
        let (before, after) = (verge_slope_clear_of_neighbours(&flat), verge_slope_clear_of_neighbours(&terrain));
        println!(
            "verge slope max / p95: flat ground {:.1} / {:.1} deg, terrain {:.2} / {:.2} deg (at s {:.0}, side {})",
            before.max.to_degrees(),
            before.p95.to_degrees(),
            after.max.to_degrees(),
            after.p95.to_degrees(),
            after.s,
            after.side
        );
        assert!(before.max.to_degrees() > 20.0);
        let (steepest, x, y) = terrain.terrain_max_slope();
        println!("steepest terrain off the track {:.2} deg at ({x:.0}, {y:.0})", steepest.to_degrees());
        let (lo, hi) = terrain.terrain().range();
        assert!(after.max.to_degrees() < 16.0 && after.p95.to_degrees() < 4.0);
        assert!(steepest.to_degrees() < 14.0, "made-up ground {:.2} deg steep: its samples are the verges' flat ends, out to 46 m since run-off zones follow the photo's outline (APE-363; 12.74 deg before)", steepest.to_degrees());
        assert!(lo > -0.1 && hi < 12.5, "{lo} {hi}");
    }

    #[test]
    fn verge_meets_terrain_continuously() {
        let t = zandvoort(true);
        assert!(t.verge_edge_step() < 0.004, "step {} mm", 1e3 * t.verge_edge_step());
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for i in (0..n).step_by(5) {
            let (a, b) = (st[i], st[(i + 1) % n]);
            let centre = (a.centre + b.centre) * 0.5;
            let left = (a.left + b.left).try_normalize().unwrap();
            for (j, side) in [-1.0, 1.0].into_iter().enumerate() {
                if t.verge_meets_neighbour(i)[j] || t.verge_meets_neighbour((i + 1) % n)[j] {
                    continue;
                }
                let start = (a.half_width + t.kerb_strip(i)[j]).max(b.half_width + t.kerb_strip((i + 1) % n)[j]) + VERGE_FLAT;
                let mut prev: Option<f64> = None;
                for k in 0..1000 {
                    let d = start + 0.02 * f64::from(k);
                    let z = t.contact(centre + left * (side * d) + Vec3::Z * 50.0).point.z;
                    if let Some(z0) = prev {
                        worst = worst.max((z - z0).abs());
                    }
                    prev = Some(z);
                }
            }
        }
        let most = 0.02 * t.terrain_max_slope().0.ptan() + 0.0005;
        assert!(worst < most, "height jumped {:.2} mm in 2 cm (at most {:.2})", 1e3 * worst, 1e3 * most);
    }

    #[test]
    fn off_track_contact_follows_the_terrain() {
        let t = zandvoort(true);
        let far = t.contact(Vec3::new(5000.0, 5000.0, 1.0));
        assert_eq!((far.point.z, far.normal), (0.0, Vec3::Z));
        let (_, x, y) = t.terrain_max_slope();
        let c = t.contact(Vec3::new(x, y, 50.0));
        assert_eq!(c.properties, Material::Grass.properties());
        assert_eq!(c.point.z, t.terrain().height(x, y));
        let e = 1e-3;
        let h = |dx: f64, dy: f64| t.contact(Vec3::new(x + dx, y + dy, 50.0)).point.z;
        let expect = Vec3::new(-(h(e, 0.0) - h(-e, 0.0)) / (2.0 * e), -(h(0.0, e) - h(0.0, -e)) / (2.0 * e), 1.0).try_normalize().unwrap();
        assert!((c.normal - expect).length() < 1e-6, "{:?} vs {expect:?}", c.normal);
        assert!(c.normal.z < 0.999, "the steepest point is not level");
    }

    #[test]
    fn rendered_terrain_stays_under_the_road() {
        let t = zandvoort(true);
        let (track_vertices, _) = t.track_render_mesh();
        let (all, _) = t.render_mesh();
        let terrain = &all[track_vertices.len()..];
        let mut under = 0;
        for v in terrain {
            if let Some((_, _, road)) = t.triangle_at(Vec3::new(v.position.x, v.position.y, 1e6)) {
                assert!(v.position.z <= road - TERRAIN_UNDER_TRACK + 1e-9);
                under += 1;
            }
        }
        println!("{} terrain vertices, {under} under the track", terrain.len());
        assert!(under > 1000 && terrain.len() > 10_000);
    }
}

#[cfg(test)]
mod pit_tests {
    use super::*;

    fn zandvoort() -> Track {
        zandvoort_with(|def| def.roughness = 0.0)
    }

    #[test]
    fn pit_lane_is_drivable_from_entry_to_exit() {
        let track = zandvoort();
        let pit = track.pit_lane().expect("Zandvoort has a pit lane");
        assert_eq!(pit.side(), -1.0, "on the straight's right");
        assert!((680.0..740.0).contains(&pit.length()), "length {:.0} m", pit.length());
        let st = pit.stations();
        let mut last: Option<f64> = None;
        for w in st.windows(2) {
            for k in 0..4 {
                let c = w[0].centre + (w[1].centre - w[0].centre) * (f64::from(k) / 4.0);
                let probe = Vec3::new(c.x, c.y, c.z + 0.3);
                let m = track.material_at(probe);
                assert!(matches!(m, Material::Asphalt | Material::Line), "{m:?} at ({:.1}, {:.1})", c.x, c.y);
                let z = track.contact(probe).point.z;
                if let Some(l) = last {
                    assert!((z - l).abs() < 0.01, "step {:.3} m at ({:.1}, {:.1})", z - l, c.x, c.y);
                }
                last = Some(z);
            }
        }
    }

    #[test]
    fn verge_stops_at_the_pit_wall() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        let roomy = |k: usize| pit.near_edge(k) - track.stations()[pit.stations()[k].lap_index].half_width >= PIT_SKIRT + PIT_MIN_STRIP + 0.1;
        let k = (0..pit.stations().len()).find(|&k| roomy(k) && pit.stations()[k].skirt == [PIT_SKIRT; 2] && track.pit_wall_offset(pit.stations()[k].lap_index)[0].is_some()).expect("a stretch with room for the lap's strip and a full skirt");
        let i = pit.stations()[k].lap_index;
        let near = pit.near_edge(k);
        let outer = track.verge_outer(i)[0];
        let wall = track.pit_wall_offset(i)[0].expect("a pit wall beside the lane");
        assert!((outer - (near - PIT_WALL_ROOM)).abs() < 0.05, "verge ends {outer:.2} m out");
        assert!((wall - (near - PIT_SKIRT)).abs() < 0.05, "wall at {wall:.2} m, on the lane's skirt's edge");
        assert!(!track.verge_meets_neighbour(i)[0], "the pit lane is not another part of the lap");
        assert_eq!(track.pit_wall_offset(i)[1], None, "no pit wall on the left");
        let ends = [pit.stations()[0], pit.stations()[pit.stations().len() - 1]];
        for e in ends {
            let (x, y) = (e.centre.x, e.centre.y);
            let j = e.lap_index;
            assert_eq!(track.pit_wall_offset(j)[0], None, "no wall where the lane joins at ({x:.0}, {y:.0})");
            assert!(!track.kerbs()[j][0], "no kerb where the lane joins at ({x:.0}, {y:.0})");
        }
        let p = Vec3::new(ends[0].centre.x, ends[0].centre.y, ends[0].centre.z + 1.0);
        assert_eq!(track.material_at(p), Material::Asphalt);
    }

    #[test]
    fn a_lane_at_a_wall_by_the_lap_keeps_a_strip_and_a_narrow_skirt() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        let i = 40;
        let k = pit.stations().iter().position(|p| p.lap_index == i).unwrap();
        let half = track.stations()[i].half_width;
        let near = pit.near_edge(k);
        assert!((0.45..0.7).contains(&(near - half)), "the lane's near edge {:.2} m off the lap's asphalt", near - half);
        let skirt = pit.stations()[k].skirt.into_iter().fold(f64::INFINITY, f64::min);
        assert!(skirt < PIT_SKIRT, "the near skirt {skirt:.2} m");
        let outer = track.verge_outer(i)[0];
        assert!(outer >= half + PIT_TIGHT_STRIP - 0.01, "the lap's strip ends {:.2} m past its asphalt", outer - half);
        assert!((outer - (near - skirt)).abs() < 0.05, "verge ends {outer:.2} m out, the skirt starts {:.2} m out", near - skirt);
        let wall = track.pit_wall_offset(i)[0].expect("a pit wall between the lap and the lane");
        assert!((wall - outer).abs() < 0.05, "wall at {wall:.2} m");
        let (v, ix) = track.track_render_mesh();
        let folds: Vec<_> = validate::mesh("track", &v, &ix, &validate::Limits::default(), |_| false)
            .into_iter()
            .filter(|f| matches!(f.kind, validate::Kind::FlippedNeighbour | validate::Kind::InvertedNormal))
            .collect();
        assert!(folds.is_empty(), "{} folded triangles, the first at s {:.0}", folds.len(), folds.first().and_then(|f| f.s).unwrap_or(0.0));
    }

    #[test]
    fn verge_narrows_gradually_where_the_lane_joins() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        let n = track.stations().len();
        let side = usize::from(pit.side() > 0.0);
        for e in [pit.stations()[0], pit.stations()[pit.stations().len() - 1]] {
            for k in -25..25 {
                let i = (e.lap_index as isize + k).rem_euclid(n as isize) as usize;
                let j = (i + 1) % n;
                let (a, b) = (track.verge_outer(i), track.verge_outer(j));
                assert!((a[side] - b[side]).abs() <= PIT_VERGE_TAPER + 0.2, "verge's reach {:.2} -> {:.2} m at s = {:.0}", a[side], b[side], track.stations()[i].s);
                assert!(track.pit_near[i][1 - side].is_infinite(), "the lane counted on the far side at s = {:.0}", track.stations()[i].s);
                let ring = track.ring;
                let (flat_end, outer) = verge_nodes(ring)[side];
                let (outer, flat_end) = (track.nodes[i * ring + outer].position.z, track.nodes[i * ring + flat_end].position.z);
                if track.pit_near[i][side].is_finite() {
                    assert!(outer > flat_end - 1.0, "verge's outer edge {:.2} m below its flat beside the lane at s = {:.0}", flat_end - outer, track.stations()[i].s);
                }
            }
        }
    }

    #[test]
    fn no_step_from_the_lap_onto_the_lane() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        let on_lane = |p: Vec3| {
            let ps = pit.stations().iter().min_by(|a, b| (p.x - a.centre.x).phypot(p.y - a.centre.y).total_cmp(&(p.x - b.centre.x).phypot(p.y - b.centre.y))).unwrap();
            ((p.x - ps.centre.x) * ps.left.x + (p.y - ps.centre.y) * ps.left.y).abs() < ps.half_width - 0.2
        };
        let (side, out) = (usize::from(pit.side() > 0.0), pit.side());
        let mut walked = 0;
        for (i, st) in track.stations().iter().enumerate() {
            if track.pit_near[i][side] > st.half_width - 0.5 {
                continue;
            }
            let (mut last, mut rise): (Option<f64>, Option<f64>) = (None, None);
            let mut d = 0.0;
            while d < 14.0 {
                let p = st.centre + st.left * (out * d) + Vec3::Z;
                if !on_lane(p) && d > st.half_width - 0.05 {
                    break;
                }
                let m = track.material_at(p);
                assert!(matches!(m, Material::Asphalt | Material::Line), "{m:?} at s = {:.0}, {d:.1} m out (half width {:.2}, on lane {})", st.s, st.half_width, on_lane(p));
                let z = track.contact(p).point.z;
                if let Some(l) = last {
                    if let Some(r) = rise {
                        assert!((z - l - r).abs() < 0.01, "step {:.3} m at s = {:.0}, {d:.1} m out", z - l - r, st.s);
                    }
                    rise = Some(z - l);
                }
                last = Some(z);
                d += 0.1;
            }
            walked += 1;
        }
        assert!(walked > 20, "{walked} cross-sections");
    }

    #[test]
    fn pit_lane_ends_must_be_on_the_lap() {
        let err = try_zandvoort_with(|def| def.pit_lane.as_mut().unwrap().points[0] = vec![-157.1, -274.9, 6.8, 11.5]).unwrap_err().to_string();
        assert!(err.contains("entry"), "{err}");
    }
}

#[cfg(test)]
mod library_pit_tests {
    use super::*;

    #[test]
    fn library_pit_lanes_are_drivable() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = TrackLibrary::load(&data).expect("library");
        for t in &lib.tracks {
            let track = Track::load(&data, &t.file).unwrap();
            let pit = track.pit_lane().unwrap_or_else(|| panic!("{} has no pit lane", t.id));
            let mut last: Option<f64> = None;
            let mut worst: f64 = 0.0;
            for w in pit.stations().windows(2) {
                for k in 0..4 {
                    let c = w[0].centre + (w[1].centre - w[0].centre) * (f64::from(k) / 4.0);
                    let probe = Vec3::new(c.x, c.y, 1e6);
                    let m = track.material_at(probe);
                    assert!(matches!(m, Material::Asphalt | Material::Line), "{}: {m:?} on the pit lane at ({:.1}, {:.1})", t.id, c.x, c.y);
                    let z = track.contact(Vec3::new(c.x, c.y, c.z + 1.0)).point.z;
                    if let Some(l) = last {
                        worst = worst.max((z - l).abs());
                    }
                    last = Some(z);
                }
            }
            assert!(worst < 0.03, "{}: the pit lane steps {worst:.3} m", t.id);
            let walled = (0..track.stations().len()).filter(|&i| track.pit_wall_offset(i).iter().any(Option::is_some)).count();
            assert!(walled as f64 > 0.25 * pit.length(), "{}: pit wall beside {walled} stations of a {:.0} m lane", t.id, pit.length());
        }
    }

    #[test]
    fn library_verges_meet_the_terrain() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = TrackLibrary::load(&data).expect("library");
        for t in &lib.tracks {
            let track = Track::load(&data, &t.file).unwrap();
            let worst = track.verge_edge_steps().into_iter().max_by(|a, b| a.step.total_cmp(&b.step)).expect("verge edges");
            eprintln!("{}: the verge's outer edge {:.4} m off the terrain at most (s {:.0})", t.id, worst.step, track.stations()[worst.index].s);
            assert!(worst.step < crate::checks::TERRAIN_STEP.warn, "{}: the verge's outer edge stands {:.3} m off the terrain at s {:.0}", t.id, worst.step, track.stations()[worst.index].s);
        }
    }
}

#[cfg(test)]
mod height_tests {
    use super::*;

    #[test]
    fn height_is_the_contacts_height_at_zandvoort() {
        let track = zandvoort_with(|_| {});
        let mut points = vec![];
        for (k, st) in track.stations().iter().enumerate().step_by(3) {
            for j in -40..=40 {
                let across = f64::from(j) * 0.37 + 0.011 * (k % 7) as f64;
                points.push(st.centre + st.left * across + Vec3::Z * if j % 2 == 0 { 0.3 } else { -0.2 });
            }
        }
        if let Some(pit) = track.pit_lane() {
            points.extend(pit.stations().iter().map(|st| st.centre + Vec3::Z * 0.3));
        }
        let mut kerbs = 0;
        for p in &points {
            let c = track.contact(*p);
            assert_eq!(track.height(*p).to_bits(), c.point.z.to_bits(), "at {p:?}");
            kerbs += usize::from(track.material_at(*p) == Material::Kerb);
        }
        assert!(kerbs > 1000, "only {kerbs} points on kerbs");
    }

    #[test]
    fn the_paved_surface_is_felt_as_before_the_verge_was_split() {
        let track = zandvoort_with(|_| {});
        let mut points = vec![];
        for (k, st) in track.stations().iter().enumerate().step_by(2) {
            for j in -30..=30 {
                let across = f64::from(j) * 0.29 + 0.013 * (k % 5) as f64;
                points.push(st.centre + st.left * across + Vec3::Z * 0.3);
            }
        }
        if let Some(pit) = track.pit_lane() {
            for st in pit.stations() {
                for j in -8..=8 {
                    points.push(st.centre + st.left * (f64::from(j) / 8.0 * 0.95 * st.half_width) + Vec3::Z * 0.3);
                }
            }
        }
        let mut digest = Fnv64::new();
        let mut paved = 0;
        for p in &points {
            let c = track.contact(*p);
            if !matches!(track.material_at(*p), Material::Asphalt | Material::Line | Material::Kerb) {
                continue;
            }
            paved += 1;
            for v in [c.point.z, c.normal.x, c.normal.y, c.normal.z, track.height(*p)] {
                digest.bytes(&v.to_bits().to_le_bytes());
            }
        }
        assert_eq!((paved, digest.finish()), (102_132, 13_689_700_252_072_053_614), "the asphalt, kerbs and pit lane must feel as high as they did before APE-475 but at Mastersbocht's kerb end beside its paved band (up to 1.5 cm, one point now on the kerb, APE-363); the kerbs' outer normals move by up to 0.1 where a deeper verge meets them (APE-423 at Hans Ernst, APE-363 where run-off zones meet); Arie Luyendykbocht's outside edge ends at its wall (APE-411); the kerbs as measured frame-free in the photo (APE-455); the kerbs beside the MSC and Rolex paved run-off meet it, not grass (up to 3.5 cm, five kerb-end points now on the run-off, two on a kerb, APE-364); the last bits of sin, exp and powf as the portable maths library rounds them (APE-487); the pit lane 42 m shorter, entering at s 4000 and trimmed to the gore's line, the rail and the lap's edge, and the edges on the run to the line on the painted lines (APE-488, APE-490); the pit lane from the pit wall's face beside the run to the line (APE-491); the photo edges measured against a kerb or line with dark ground beyond it, the S after Mastersbocht up to 2.8 m wider on the left (APE-384); the asphalt down to 7.9 m wide where both edges are measured, 1-2 m narrower through Hunserug, Slotemakerbocht and Scheivlak (APE-493), the left edge on the painted line before the S after Mastersbocht (APE-492), no paved band of one sample at a gravel trap's end (APE-493); no pond 3.5 m off the pit exit after Tarzan, where the photo shows a white roof (APE-494, APE-498)");
    }
}
