//! Tracks.
//!
//! A track is defined by a closed centreline (control points with elevation
//! and banking, see `data/tracks/`). From it we build:
//!
//! - **Surface geometry:** cross-sections every metre (asphalt with painted
//!   edge lines, kerbs on the bends, a grass verge that slopes down to the
//!   surrounding terrain, stopping short where another part of the lap
//!   passes beside; where the track file sets `[[runoff]]` zones, a gravel
//!   trap or paved run-off in place of the verge's flat grass),
//!   triangulated and indexed in a uniform grid so a
//!   wheel's ground query costs a handful of triangle tests.
//! - **Materials:** grip and rolling resistance per surface (asphalt, the
//!   painted lines on it, kerbs, grass, gravel, paved run-off), scaled for a wet track by
//!   `[surface]` in the track file or [`Track::set_wetness`], plus small
//!   height detail the geometry doesn't carry: kerb ridges and the
//!   roughness of asphalt and grass (deterministic noise), which is what
//!   makes the wheel come alive over a kerb or onto the grass.
//! - **Terrain** (`terrain`): a heightfield blended from the track's edge
//!   heights, which the verge slopes down (or up) to and which fades to
//!   z = 0 far from the track. Everything outside the track mesh is this
//!   terrain (grass).
//! - **A render mesh** with per-quad colours (kerb stripes, lines) plus the
//!   terrain.
//! - **Centreline queries and lap timing** (`timing`): sectors, track
//!   limits, lap invalidation.
//! - **A racing line and speed profile** (`racing_line`): minimum-curvature
//!   offsets within the track width, speeds from the car's grip.
//!
//! Tracks are picked by id from the track library
//! (`data/tracks/library.toml`, [`TrackLibrary`]; [`Track::open`]).

pub mod caster;
pub mod far;
mod library;
pub mod horizon;
mod min_time;
mod nearest;
pub mod racing_line;
pub mod scenery;
mod spline;
mod terrain;
mod timing;

pub use library::{Selection, TrackEntry, TrackLibrary};
pub use min_time::Refinement;
pub use racing_line::{AxleGrip, GripLimits, RacingLine, SpeedProfile};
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

/// Track definition, as stored in TOML.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackDefinition {
    pub name: String,
    /// Asphalt width [m].
    pub width: f64,
    /// Kerb width beyond the asphalt edge [m].
    #[serde(default = "defaults::kerb_width")]
    pub kerb_width: f64,
    /// Grass from the kerb out to the terrain [m].
    #[serde(default = "defaults::verge_width")]
    pub verge_width: f64,
    /// Bends tighter than this radius [m] get an apex kerb inside and an
    /// exit kerb outside (see `Track::build`).
    #[serde(default = "defaults::kerb_radius")]
    pub kerb_radius: f64,
    /// Amplitude of asphalt roughness [m].
    #[serde(default = "defaults::roughness")]
    pub roughness: f64,
    /// Cross-section spacing [m].
    #[serde(default = "defaults::spacing")]
    pub spacing: f64,
    /// Where the grid starts, behind the start/finish line [m].
    #[serde(default = "defaults::grid_offset")]
    pub grid_offset: f64,
    /// Terrain heightfield around the track (default). `false`: the old flat
    /// z = 0 ground, which leaves elevated sections on embankments.
    #[serde(default = "defaults::terrain")]
    pub terrain: bool,
    /// Where sectors 2 and 3 start [m from the line]. Empty (the default):
    /// thirds of the lap.
    #[serde(default)]
    pub sectors: Vec<f64>,
    /// Painted-line grip and wetness (`[surface]`, after `points`).
    #[serde(default)]
    pub surface: SurfaceConditions,
    /// Measured ground around the track (`[heightmap]`), in place of the
    /// terrain blended from the track edges. Needs [`Track::load`], which
    /// knows where the file is.
    #[serde(default)]
    pub heightmap: Option<HeightmapDefinition>,
    /// The pit lane (`[pit_lane]`), if the track has one: drivable asphalt
    /// from its entry on the lap to its exit.
    #[serde(default)]
    pub pit_lane: Option<PitLaneDefinition>,
    /// Run-off zones (`[[runoff]]`, after `points`): gravel traps and paved
    /// run-off in place of the verge's flat grass. None: grass all round.
    #[serde(default)]
    pub runoff: Vec<RunoffDefinition>,
    /// Kerbs placed by hand or measured (`[[kerb]]`, after `points`). When
    /// the file lists any, they are the track's kerbs; with none, bends
    /// tighter than `kerb_radius` get them (see `Track::build`).
    #[serde(default, rename = "kerb")]
    pub kerbs: Vec<KerbDefinition>,
    /// Closed centreline through these points, in driving order:
    /// [x, y, z], [x, y, z, bank_deg] or [x, y, z, bank_deg, width] (bank:
    /// positive raises the left edge; width: the asphalt width there,
    /// default `width`). The first point is the start/finish line.
    pub points: Vec<Vec<f64>>,
    /// The asphalt's cross-section profile (APE-358), one row per point,
    /// or none (the default) for the banked plane alone: the asphalt's
    /// height above the point's banked plane [m] at [`PROFILE_KNOTS`]
    /// places across it, from the right edge to the left (a quarter of the
    /// width apart: the right edge, a quarter across, the centreline,
    /// three quarters, the left edge). Interpolated along the lap as the
    /// points are, and straight across between the places.
    #[serde(default)]
    pub profile: Vec<[f64; PROFILE_KNOTS]>,
}

/// Places across the asphalt a track file's `profile` gives the height at,
/// evenly from the right edge to the left ([`TrackDefinition::profile`]).
pub const PROFILE_KNOTS: usize = 5;

/// A heightfield file next to the track file: little-endian `i16` heights,
/// row by row from the south-west corner (x east, then y north), height =
/// `value * scale` [m] in the track's own frame.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeightmapDefinition {
    /// File name, relative to the track file's directory.
    pub file: String,
    /// Position of the first sample (south-west corner) [m].
    pub origin: [f64; 2],
    /// Sample spacing [m].
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    /// Metres per stored unit.
    #[serde(default = "defaults::heightmap_scale")]
    pub scale: f64,
}

/// The pit lane: an open centreline from the entry to the exit in driving
/// order, its first and last cross-sections on the lap's asphalt
/// (`[pit_lane]` in the track file).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PitLaneDefinition {
    /// Asphalt width [m] where a point gives none.
    #[serde(default = "defaults::pit_width")]
    pub width: f64,
    /// [x, y, z] or [x, y, z, width], like the lap's points without the
    /// bank (the lane is level across). The first and last cross-sections
    /// (the point and its width) lie on the lap's asphalt: narrow the lane
    /// there.
    pub points: Vec<Vec<f64>>,
}

/// A run-off zone (`[[runoff]]` in the track file): along one side (or
/// both) of the lap from `from` to `to`, the flat verge beyond the kerb is
/// `surface` rather than grass and reaches `depth` out from the kerb's outer
/// edge, then slopes to the terrain as the verge does. A zone deeper than
/// the verge's flat 3 m widens to its depth at 45 degrees from each end.
/// Zones on one side may not overlap.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunoffDefinition {
    pub surface: RunoffSurface,
    pub side: RunoffSide,
    /// Where it starts and ends along the lap [m from the start/finish
    /// line], each in [0, lap length); `to` below `from` runs across the line.
    pub from: f64,
    pub to: f64,
    /// How far it reaches beyond the kerb's outer edge [m], 1 .. 200.
    pub depth: f64,
}

/// What a run-off zone is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSurface {
    /// A gravel trap: [`Material::Gravel`].
    Gravel,
    /// Paved run-off: [`Material::RunoffAsphalt`].
    Asphalt,
}

impl RunoffSurface {
    /// Its name in a track file.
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

/// Which side of the lap a run-off zone is on, in the direction of travel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSide {
    Left,
    Right,
    Both,
}

impl RunoffSide {
    /// Its name in a track file.
    pub fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
            Self::Both => "both",
        }
    }

    /// The cross-section sides it covers (0 right, 1 left).
    fn sides(self) -> &'static [usize] {
        match self {
            Self::Right => &[0],
            Self::Left => &[1],
            Self::Both => &[0, 1],
        }
    }
}

/// A kerb (`[[kerb]]` in the track file, APE-354): along one side (or
/// both) of the lap from `from` to `to`, `width` out from the asphalt edge,
/// of a `kind` (its height, ridges and paint). Its ends ramp up over
/// [`KERB_END_RAMP`] and narrow to the track's `kerb_width` there. Kerbs on
/// one side may not overlap. Where the pit lane joins the lap the kerb
/// gives way to it, as the curvature rule's do.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KerbDefinition {
    pub side: RunoffSide,
    /// Where it starts and ends along the lap [m from the start/finish
    /// line], each in [0, lap length); `to` below `from` runs across the line.
    pub from: f64,
    pub to: f64,
    /// Its width beyond the asphalt edge [m], `KERB_WIDTH` range (default:
    /// the track's `kerb_width`).
    #[serde(default)]
    pub width: Option<f64>,
    #[serde(default)]
    pub kind: KerbKind,
}

/// A kerb's shape and paint ([`KerbDefinition`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KerbKind {
    /// A narrow serrated kerb: raised [`KERB_HEIGHT`] at its outer edge,
    /// rumble ridges across it, red and white stripes. The curvature
    /// rule's kerbs are these.
    #[default]
    Raised,
    /// A wide flat kerb: painted concrete level with the asphalt but for
    /// [`FLAT_KERB_HEIGHT`], smooth, in long orange and white blocks.
    Flat,
}

impl KerbKind {
    /// Its name in a track file.
    pub fn name(self) -> &'static str {
        match self {
            Self::Raised => "raised",
            Self::Flat => "flat",
        }
    }

    /// Height of its outer part above the asphalt [m].
    pub fn height(self) -> f64 {
        match self {
            Self::Raised => KERB_HEIGHT,
            Self::Flat => FLAT_KERB_HEIGHT,
        }
    }

    /// Amplitude of the ridges across it [m].
    fn ridge(self) -> f64 {
        match self {
            Self::Raised => KERB_RIDGE,
            Self::Flat => 0.0,
        }
    }

    /// Length of each stripe or block of paint [m], and its two colours
    /// [linear RGB].
    fn paint(self) -> (f64, [[f32; 3]; 2]) {
        match self {
            Self::Raised => (STRIPE, [[0.55, 0.03, 0.02], [0.7, 0.7, 0.68]]),
            Self::Flat => (FLAT_KERB_BLOCK, [[0.62, 0.2, 0.02], [0.7, 0.7, 0.68]]),
        }
    }
}

/// Narrowest and widest kerb [m].
pub const KERB_WIDTH: [f64; 2] = [0.3, 4.0];

/// Run-off at one station and side: its material, how far its flat
/// reaches beyond the kerb's outer edge there [m] (less towards the
/// zone's ends), and how far its height has gone from the grass verge's
/// to its own (0 at the zone's ends, 1 from [`RUNOFF_END_RAMP`] in).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Runoff {
    pub material: Material,
    pub depth: f64,
    pub height: f64,
}

/// Shallowest and deepest run-off zone [m].
const RUNOFF_DEPTH: [f64; 2] = [1.0, 200.0];
/// A run-off zone's surface goes from the grass verge's height to its own
/// (paved run-off 3 cm up to the asphalt's, gravel 3 cm further down) over
/// this far from each end [m], as a kerb ramps up at its ends: a step
/// within one cross-section was a load spike in a wheel riding the edge.
pub const RUNOFF_END_RAMP: f64 = 4.0;
/// On measured ground, run-off deeper than the grass verge's flat reaches
/// the ground's height over this much more depth [m].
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

/// Painted lines and water on the track (`[surface]` in the track file).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SurfaceConditions {
    /// Dry grip of the painted lines (edge lines, start/finish line),
    /// relative to dry asphalt [-]. Wet, they keep [`LINE_WET_RATIO`] of it.
    pub line_grip: f64,
    /// Water on the track: 0 dry (the default) .. 1 fully wet (a water film
    /// everywhere, no standing water). Every material's grip goes from dry
    /// to wet along [`wet_blend`]. `drive --wet W` overrides it.
    pub wetness: f64,
}

impl Default for SurfaceConditions {
    fn default() -> Self {
        Self { line_grip: DEFAULT_LINE_GRIP, wetness: 0.0 }
    }
}

/// Dry grip of painted lines [est]. Thermoplastic road markings test ~10 %
/// below the asphalt around them in pendulum (SRT/BPN) skid tests; a
/// racing tire's adhesion on the smooth paint is assumed to suffer as much.
pub const DEFAULT_LINE_GRIP: f64 = 0.9;
/// Painted lines keep this share of their dry grip when wet [est]: wet
/// markings test ~45-50 BPN against ~60-65 for wet asphalt, so a wet line
/// (0.9 x 0.58 = 0.52) is ~75 % of wet asphalt (0.70).
pub const LINE_WET_RATIO: f64 = 0.58;

/// How far grip has gone from dry to wet at `wetness` (0..1) [est]:
/// 1 - (1 - w)^2. The first film of water does most of the harm (it
/// lubricates the micro-texture the rubber keys into), deeper water adds
/// less: a damp track (w = 0.5) has gone 75 % of the way to fully wet.
/// Standing water and aquaplaning are not modelled.
pub fn wet_blend(wetness: f64) -> f64 {
    let w = wetness.clamp(0.0, 1.0);
    1.0 - (1.0 - w) * (1.0 - w)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Material {
    Asphalt,
    /// Paint on the asphalt: the edge lines and the start/finish line.
    Line,
    Kerb,
    Grass,
    /// A gravel trap's loose rounded stones (`[[runoff]]`).
    Gravel,
    /// Paved run-off beyond the track edge (`[[runoff]]`): asphalt, but
    /// outside track limits and without the track's rubber.
    RunoffAsphalt,
}

impl Material {
    pub const ALL: [Self; 6] = [Self::Asphalt, Self::Line, Self::Kerb, Self::Grass, Self::Gravel, Self::RunoffAsphalt];

    /// Dry properties, painted lines at [`DEFAULT_LINE_GRIP`] (a track file
    /// can set its own, and wetness changes all: [`Track::properties`]).
    pub fn properties(self) -> SurfaceProperties {
        match self {
            Self::Asphalt => SurfaceProperties::ASPHALT,
            Self::Line => SurfaceProperties { grip: DEFAULT_LINE_GRIP, rolling_resistance: 0.0 },
            // Painted concrete: a little slippery.
            Self::Kerb => SurfaceProperties { grip: 0.85, rolling_resistance: 0.0 },
            // Dry grass on soil: low grip, soft (drags).
            Self::Grass => SurfaceProperties { grip: 0.55, rolling_resistance: 0.04 },
            // Loose rounded stones (5-16 mm) deep enough to sink into
            // [est]: they roll under the tread (less grip than grass), and
            // the tire ploughs and sinks, which is what stops a car. Car
            // tires on loose sand and gravel see rolling-resistance
            // coefficients of about 0.1-0.3 (Wong, Theory of Ground
            // Vehicles); a trap is built to be the deep end, 0.25, so a car
            // rolling in loses ~2.5 m/s^2 before its brakes. A rear-drive
            // car still drives out, just: ~0.6 of its weight on the driven
            // wheels x ~1.3 tire mu x 0.45 grip against 0.25 of all of it.
            Self::Gravel => SurfaceProperties { grip: 0.45, rolling_resistance: 0.25 },
            // Paved run-off: asphalt nothing has rubbered in, dusty from
            // the cars that run wide [est].
            Self::RunoffAsphalt => SurfaceProperties { grip: 0.95, rolling_resistance: 0.0 },
        }
    }

    /// Whether a sliding tire leaves rubber on it: the hard surfaces
    /// (asphalt, paint, kerbs, paved run-off), not grass or gravel.
    pub fn takes_marks(self) -> bool {
        matches!(self, Self::Asphalt | Self::Line | Self::Kerb | Self::RunoffAsphalt)
    }

    /// Fully wet grip as a share of dry grip [est, no data for this tire].
    /// Asphalt 0.70: a treaded tire (the FF1600's Avon ACB10 races in both)
    /// on a wet but not flooded track; road tires on wet asphalt keep about
    /// 0.6-0.75 of their dry friction. Paint (lines, kerbs) loses more, see
    /// [`LINE_WET_RATIO`] (kerbs 0.85 -> 0.50); wet grass is close to ice
    /// (0.55 -> 0.30). Gravel drains, and its stones roll wet or dry: it
    /// loses little (0.45 -> 0.40).
    pub fn wet_ratio(self) -> f64 {
        match self {
            Self::Asphalt | Self::RunoffAsphalt => 0.70,
            Self::Line => LINE_WET_RATIO,
            Self::Kerb => 0.50 / 0.85,
            Self::Grass => 0.30 / 0.55,
            Self::Gravel => 0.40 / 0.45,
        }
    }

    /// Amplitude of height noise for this material, relative to the
    /// track's asphalt roughness.
    fn roughness_scale(self) -> f64 {
        match self {
            Self::Asphalt | Self::Line | Self::RunoffAsphalt => 1.0,
            Self::Kerb => 0.5,
            Self::Grass => 8.0,
            // Stones a centimetre or so across.
            Self::Gravel => 5.0,
        }
    }
}

/// Each material's properties under `conditions`, indexed by `Material as
/// usize`. Rolling resistance does not change with water.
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

/// Kerb profile: rises this much over its first `KERB_RAMP` metres.
const KERB_HEIGHT: f64 = 0.03;
/// A flat kerb's (`KerbKind::Flat`) rise [m, est]: painted concrete laid
/// level with the asphalt, a centimetre proud of it at its outer side.
const FLAT_KERB_HEIGHT: f64 = 0.01;
/// A flat kerb's blocks of paint [m]: about 7 m each at Zandvoort in the
/// 2024 aerial photo (APE-354).
const FLAT_KERB_BLOCK: f64 = 7.0;
const KERB_RAMP: f64 = 0.25;
/// Rumble ridges across the kerb: amplitude and wavelength [m].
const KERB_RIDGE: f64 = 0.006;
const KERB_RIDGE_LENGTH: f64 = 0.5;
/// Kerbs reach full height this far from their ends [m] (no square edge
/// to hit when driving along them).
const KERB_END_RAMP: f64 = 4.0;
/// The exit kerb (outside of a bend) runs this far past the bend's end [m].
const KERB_EXIT: f64 = 12.0;
/// Bends the same way less than this far apart are one bend [m].
const KERB_MERGE: f64 = 15.0;
/// Grass sits a little below the asphalt.
const GRASS_DROP: f64 = 0.03;
/// A gravel trap's stones lie this far below the asphalt [m]: sunk a
/// little more than grass, so the bed doesn't wash onto the track.
const GRAVEL_DROP: f64 = 0.06;
/// Gravel albedo [linear RGB]: a trap's washed, rounded buff-grey stones.
const GRAVEL_COLOR: [f32; 3] = [0.25, 0.215, 0.16];
/// Paved run-off albedo [linear RGB]: the track's asphalt a shade lighter.
const RUNOFF_ASPHALT_COLOR: [f32; 3] = [0.06, 0.06, 0.064];
/// The renderer's rubber map reaches this far beyond the widest asphalt's
/// kerbs [m] ([`Track::track_map_half_width`]).
const TRACK_MAP_MARGIN: f64 = 0.5;
/// Width of the painted edge line [m].
const LINE_WIDTH: f64 = 0.2;
/// Flat grass beyond the kerb before the verge slopes to the terrain [m].
const VERGE_FLAT: f64 = 3.0;
/// Render-only: terrain vertices under the track mesh are drawn this far
/// below it (and below the terrain), so the terrain never shows through [m].
const TERRAIN_UNDER_TRACK: f64 = 0.15;
/// Render-only: terrain finer than this is drawn at about this spacing [m].
const RENDER_TERRAIN_CELL: f64 = 4.0;
/// Grass albedo [linear RGB] (APE-193): a mown verge, and the longer grass
/// of the outer verge and the terrain (they match). An olive green, the
/// hue of the circuits' grass in summer photographs (about 63 deg; the
/// emerald it had, 110 deg, read as computer-made); the renderer varies
/// it from drier to lusher and stripes the mown grass.
const GRASS_COLOR: [f32; 3] = [0.078, 0.105, 0.03];
const ROUGH_GRASS_COLOR: [f32; 3] = [0.066, 0.09, 0.026];
/// Terrain colour (matches the outer verge strip).
const TERRAIN_COLOR: [f32; 3] = ROUGH_GRASS_COLOR;
/// Grass worn thin to dusty soil where cars put a wheel off: the strips
/// beside the asphalt where there is no kerb, and the inner edge of the
/// flat verge, fading to [`GRASS_COLOR`] across it.
const WORN_COLOR: [f32; 3] = [0.10, 0.092, 0.058];
/// A raised kerb's stripes [m]: about a metre each at Zandvoort in the
/// 2024 aerial photo (APE-354: 0.7-1.5 m, mostly 0.8-1.0).
const STRIPE: f64 = 1.0;
/// Fraction of a bend's radius the inside of the cross-section may use, so
/// tight bends don't fold the mesh over itself.
const INNER_LIMIT: f64 = 0.8;
/// Pit lane (APE-100): grass from the lane's edges down to the terrain [m].
/// A metre, so the coarser terrain the renderer draws meets grass rather
/// than poking through at the asphalt's edge.
pub(crate) const PIT_SKIRT: f64 = 1.0;
/// Beside a pit lane the lap's verge stops at its skirt, with no terrain
/// between (see [`Track::pit_wall_offset`]: the pit wall stands on the seam).
const PIT_WALL_ROOM: f64 = PIT_SKIRT;
/// Beside the pit lane the lap keeps at least this much grass beyond its
/// asphalt edge [m] (its kerb strip narrows to it), so the lane can run
/// as close as this plus [`PIT_WALL_ROOM`] to the lap's asphalt.
const PIT_MIN_STRIP: f64 = 0.5;
/// Beside the ends of a clipped stretch (where the lane joins the lap) the
/// verge's reach narrows to the clip by this much per metre along [m/m].
const PIT_VERGE_TAPER: f64 = 0.5;
/// The flat verge drops from the kerb strip's height to its own over at
/// least this width [m]; narrower (squeezed against the pit wall), it drops
/// in proportion, so the kerb's edge never stands as a vertical step.
const VERGE_DROP_MIN_WIDTH: f64 = 0.1;
/// The lap's kerbs give way to the pit lane where it comes within this far
/// of the kerb's outer edge [m] (at its entry and exit).
const PIT_KERB_CLEAR: f64 = 1.0;
/// The lane's height blends from the lap's (its banked plane, extended)
/// to its own over this distance beyond the lap's asphalt edge [m], so the
/// two meet without a step where the lane joins.
const PIT_BLEND: f64 = 4.0;
/// The pit lane's first and last cross-sections may reach this far past
/// the lap's asphalt edge (onto its edge line's outer side) [m].
const PIT_END_TOLERANCE: f64 = 0.3;
/// A pit-lane sample is placed against a lap station beyond the search
/// window when that one is this much nearer than the window's best [m].
const PIT_JUMP_NEARER: f64 = 10.0;
/// Strips of asphalt across the lane (about a metre each).
const PIT_STRIPS: usize = 12;
/// Nodes per pit lane cross-section: the skirt's outer edge, the lane's
/// edges and the nodes between, the other skirt's outer edge.
const PIT_RING: usize = PIT_STRIPS + 3;
/// Render-only: pit lane nodes on the lap's asphalt (where the lane joins
/// it) are drawn this far down, under the lap's surface [m].
const PIT_RENDER_SINK: f64 = 0.05;
/// Render-only: pit lane vertices carry this lateral track coordinate, off
/// the track map (no rubber from the racing line) [m].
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

/// A centreline sample.
#[derive(Debug, Clone, Copy)]
pub struct Station {
    /// Distance from the start/finish line [m].
    pub s: f64,
    pub centre: Vec3,
    /// Unit direction of travel.
    pub tangent: Vec3,
    /// Horizontal unit vector to the left.
    pub left: Vec3,
    /// Bank angle [rad], positive raises the left edge.
    pub bank: f64,
    /// Horizontal curvature [1/m], positive = bending left.
    pub curvature: f64,
    /// Half the asphalt width here [m]: the track edge (the limit) is this
    /// far either side of the centreline.
    pub half_width: f64,
    /// The asphalt's height above the banked plane [m] at [`PROFILE_KNOTS`]
    /// places evenly across it, right edge to left (all zero: the plane).
    pub profile: [f64; PROFILE_KNOTS],
}

impl Station {
    /// Whether the cross-section has a profile (else it is the plane).
    pub fn has_profile(&self) -> bool {
        self.profile != [0.0; PROFILE_KNOTS]
    }

    /// The profile's height above the banked plane [m] at `d` along the
    /// plane from the centreline (positive left), straight between its
    /// places; held at the edge's beyond the asphalt. Zero without one.
    pub fn profile_height(&self, d: f64) -> f64 {
        if !self.has_profile() {
            return 0.0;
        }
        let x = ((d / self.half_width).clamp(-1.0, 1.0) + 1.0) * 0.5 * (PROFILE_KNOTS - 1) as f64;
        let k = (x.floor() as usize).min(PROFILE_KNOTS - 2);
        self.profile[k] + (self.profile[k + 1] - self.profile[k]) * (x - k as f64)
    }

    /// The profile's slope at the edge on side `sign` (+1 left, -1 right),
    /// outwards: its rise per metre along the plane over the outermost
    /// quarter of the asphalt.
    fn profile_edge_slope(&self, sign: f64) -> f64 {
        let (edge, inner) = if sign > 0.0 { (PROFILE_KNOTS - 1, PROFILE_KNOTS - 2) } else { (0, 1) };
        (self.profile[edge] - self.profile[inner]) * (PROFILE_KNOTS - 1) as f64 / (2.0 * self.half_width)
    }

    /// Height of the asphalt above the centre [m] at `offset` (horizontal,
    /// positive left): the banked plane and the profile.
    pub fn surface_rise(&self, offset: f64) -> f64 {
        let plane = offset * self.bank.tan();
        if !self.has_profile() {
            return plane;
        }
        plane + self.profile_height(offset / self.bank.cos())
    }

    /// The asphalt's bank angle [rad] at `offset` (horizontal, positive
    /// left): the plane's, tilted by the profile's slope over a metre
    /// either side. The plane's without a profile.
    pub fn bank_at(&self, offset: f64) -> f64 {
        if !self.has_profile() {
            return self.bank;
        }
        const SPAN: f64 = 1.0;
        let d = offset / self.bank.cos();
        let slope = (self.profile_height(d + SPAN) - self.profile_height(d - SPAN)) / (2.0 * SPAN);
        (self.bank.tan() + slope / self.bank.cos()).atan()
    }
}

/// Heights on a regular lattice: node (i, j) at origin + (i, j) * step,
/// row by row ([`Track::terrain_render_lattice`]).
#[derive(Debug, Clone)]
pub struct Lattice {
    pub origin: (f64, f64),
    pub step: f64,
    pub cols: usize,
    pub rows: usize,
    pub z: Vec<f64>,
}

/// A vertex of the render mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderVertex {
    pub position: Vec3,
    pub normal: Vec3,
    /// Linear RGB.
    pub color: [f32; 3],
    /// The surface it belongs to (the terrain is grass), for the renderer
    /// to pick a material (roughness: paint is smoother than asphalt).
    pub material: Material,
    /// Track coordinates: lateral offset from the centreline [m] (positive
    /// left) and distance from the start/finish line [m], running to the
    /// lap length on the last cross-section (so they interpolate across
    /// it). Zero on the terrain.
    pub offset: f64,
    pub s: f64,
}

#[derive(Debug, Clone, Copy)]
struct Triangle {
    v: [u32; 3],
    normal: Vec3,
    material: Material,
    /// The quad's other half: `v` is [a, c, d] rather than [a, b, c] (a, b
    /// across the track on one cross-section; d, c on the next).
    second: bool,
    /// Part of the pit lane's mesh rather than the lap's.
    pit: bool,
    /// Layering where surfaces overlap (see `Track::triangle_at`): the
    /// lap's asphalt and lines rank 2, the pit lane 1, kerbs and grass 0,
    /// so where the pit lane joins the lap the lap's asphalt wins and the
    /// lane wins over the lap's kerbs and verge.
    rank: u8,
}

#[derive(Debug, Clone, Copy)]
struct Node {
    position: Vec3,
    /// Distance along the track [m] (for kerb ridges); along the pit lane
    /// from its entry for its nodes.
    s: f64,
    /// Area-weighted average of the adjacent triangles' normals.
    normal: Vec3,
    /// Render-only: drawn this far below `position` [m] (pit lane nodes
    /// on the lap's asphalt).
    render_drop: f64,
}

/// A pit lane centreline sample.
#[derive(Debug, Clone, Copy)]
pub struct PitStation {
    /// Distance from the pit entry [m].
    pub s: f64,
    pub centre: Vec3,
    /// Unit direction of travel (horizontal).
    pub tangent: Vec3,
    /// Horizontal unit vector to the left.
    pub left: Vec3,
    /// Half the lane's asphalt width [m].
    pub half_width: f64,
    /// The lap's station nearest the centre.
    pub lap_index: usize,
    /// The centre's offset from the lap's centreline there, positive left [m].
    pub lap_offset: f64,
}

/// The pit lane: drivable asphalt beside the lap, from its entry to its
/// exit (APE-100).
#[derive(Debug, Clone)]
pub struct PitLane {
    stations: Vec<PitStation>,
    length: f64,
    side: f64,
}

impl PitLane {
    /// Cross-sections about a station spacing apart, entry to exit.
    pub fn stations(&self) -> &[PitStation] {
        &self.stations
    }

    /// Length along its centreline [m].
    pub fn length(&self) -> f64 {
        self.length
    }

    /// The side of the lap it runs on: +1 left, -1 right (where it is
    /// farthest from the lap).
    pub fn side(&self) -> f64 {
        self.side
    }

    /// Distance of the lane's near edge (towards the lap) from the lap's
    /// centreline at pit station `k`, on the lane's side [m]; negative
    /// where the lane lies across the centreline.
    pub fn near_edge(&self, k: usize) -> f64 {
        let p = &self.stations[k];
        p.lap_offset * self.side - p.half_width
    }
}

/// Where a point is relative to the centreline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Location {
    /// Distance from the start/finish line [m], in [0, length).
    pub s: f64,
    /// Signed distance from the centreline, positive = left [m].
    pub offset: f64,
    /// Index of the nearest station (pass back as a hint).
    pub index: usize,
}

/// Grid slots are this far apart along the track [m]: rows of two 16 m
/// apart, the second car of a row half a row behind the first.
pub const GRID_SLOT_GAP: f64 = 8.0;
/// Each column of the grid runs this far from the centreline [m].
pub const GRID_ABREAST: f64 = 2.0;
/// The practice pit box ([`Track::pit_start`]) stands this far down the
/// pit lane from the start/finish line [m].
pub const PIT_BOX_PAST_LINE: f64 = 40.0;
/// ... where the lane's near edge is at least this far beyond the lap's
/// kerb [m] (clear of where the lane joins the lap) ...
pub const PIT_BOX_CLEAR: f64 = 2.0;
/// ... with the car's centre this far inside the lane's garage-side
/// edge [m].
pub const PIT_BOX_FROM_EDGE: f64 = 2.5;

#[derive(Debug)]
pub struct Track {
    pub definition: TrackDefinition,
    stations: Vec<Station>,
    /// The stations' centres as columns, with a grid over them, for
    /// [`Track::locate`].
    centres: nearest::StationCentres,
    length: f64,
    /// Ring of cross-section nodes per station, plus a closing copy of the
    /// first ring at s = length.
    nodes: Vec<Node>,
    /// Nodes per ring: [`RING`], or [`PROFILE_RING`] with a profile.
    ring: usize,
    triangles: Vec<Triangle>,
    /// Kerb flag per station: [right, left].
    kerbs: Vec<[bool; 2]>,
    /// The kerb's kind per station [right, left] (where there is one).
    kerb_kinds: Vec<[Option<KerbKind>; 2]>,
    /// Width of the strip beyond the asphalt edge per station [right,
    /// left] [m]: the kerb's (narrowing to `kerb_width` at its ends), or
    /// `kerb_width` where there is none.
    kerb_strip: Vec<[f64; 2]>,
    grid: Grid,
    terrain: Terrain,
    /// Start of each sector [m]; the first is the start/finish line.
    sector_starts: [f64; SECTORS],
    /// Properties per material (`Material as usize`) under the current
    /// conditions.
    materials: [SurfaceProperties; Material::ALL.len()],
    /// Run-off per station: [right, left] ([`Track::runoff_at`]).
    runoff: Vec<[Option<Runoff>; 2]>,
    /// Digest of the data the track was built from: see [`Track::data_digest`].
    data_digest: u64,
    /// The pit lane, if the track has one. Its nodes follow the lap's in
    /// `nodes`, from `pit_base`, [`PIT_RING`] per cross-section.
    pit: Option<PitLane>,
    pit_base: usize,
    /// Per station [right, left]: how far from the centreline the pit
    /// lane's near edge passes beside it [m] (infinity where it does not),
    /// and whether the verge stops short of it.
    pit_near: Vec<[f64; 2]>,
    pit_clipped: Vec<[bool; 2]>,
}

/// Steepest verge (the strip from the end of the flat grass out to the
/// terrain), as reported by [`Track::verge_slope`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VergeSlope {
    /// Steepest verge slope [rad].
    pub max: f64,
    /// Where it is: track distance [m] and side (+1 left, -1 right).
    pub s: f64,
    pub side: f64,
    /// Slope that 95 % of the verge cross-sections are gentler than [rad].
    pub p95: f64,
}

/// Nodes per cross-section, right outer edge to left outer edge, on the
/// banked plane: six a side (see `Track::build`).
const RING: usize = 12;
/// With a profile, the nodes between the edge lines' inner nodes too: the
/// profile's places inside the asphalt ([`PROFILE_KNOTS`] less the edges).
const PROFILE_RING: usize = RING + PROFILE_KNOTS - 2;
/// A profile's heights stay within this of the plane [m].
const PROFILE_LIMIT: f64 = 1.0;


/// Feeds a track file's text to the digest with CRLF line endings as LF.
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
    /// Load `file` (relative to `data_dir`) and its heightmap, if any.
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

    /// A track from TOML text. A `[heightmap]` needs [`Track::load`].
    pub fn from_toml_str(text: &str) -> Result<Self, TrackError> {
        let def: TrackDefinition = toml::from_str(text).map_err(TrackError::Parse)?;
        let mut track = Self::build(def)?;
        let mut digest = Fnv64::new();
        digest_text(&mut digest, text);
        track.data_digest = digest.finish();
        Ok(track)
    }

    /// Digest (FNV-1a 64, `apex_core::digest`) of the data the track was
    /// built from: the track file's text then its heightmap file's bytes
    /// ([`Track::load`]), the TOML text ([`Track::from_toml_str`]), or the
    /// definition's `Debug` rendering ([`Track::build`]). Replays record
    /// it, so playback can tell a changed track from the recorded one.
    /// Line endings do not count (CRLF hashes as LF), so a Windows checkout
    /// and a Unix one agree. Wetness set after loading (`set_wetness`) does
    /// not change it.
    pub fn data_digest(&self) -> u64 {
        self.data_digest
    }

    /// A track from its definition. A `[heightmap]` needs [`Track::load`]
    /// (or [`Track::build_with_terrain`]).
    pub fn build(def: TrackDefinition) -> Result<Self, TrackError> {
        Self::build_with_terrain(def, None)
    }

    /// A track from its definition, with `terrain` (measured ground, from
    /// the definition's `[heightmap]`) in place of the terrain blended from
    /// the track edges.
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
        // Each point's knot, then its profile (zero without one).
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
        let headings: Vec<f64> = stations.iter().map(|st| st.tangent.y.atan2(st.tangent.x)).collect();
        for (i, st) in stations.iter_mut().enumerate() {
            let d = (headings[(i + 1) % n] - headings[(i + n - 1) % n] + PI).rem_euclid(TAU) - PI;
            st.curvature = d / (2.0 * ds);
        }

        // The pit lane, and where it runs beside the lap: its near edge's
        // offset per station and side.
        let pit = match &def.pit_lane {
            Some(p) => Some(pit_lane(p, &stations, def.spacing).map_err(TrackError::Invalid)?),
            None => None,
        };
        let pit_near = match &pit {
            Some(p) => pit_beside(p, &stations),
            None => vec![[f64::INFINITY; 2]; n],
        };

        // Kerbs: the track file's, else by curvature (`curvature_kerbs`).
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
        // No kerb where the pit lane joins the lap: it gives way to the lane.
        for (i, near) in pit_near.iter().enumerate() {
            for side in 0..2 {
                if kerb_kinds[i][side].is_some() && near[side] < stations[i].half_width + kerb_width(i, side) + PIT_KERB_CLEAR {
                    kerb_kinds[i][side] = None;
                }
            }
        }
        let kerbs: Vec<[bool; 2]> = kerb_kinds.iter().map(|k| k.map(|k| k.is_some())).collect();

        // Run-off per station and side, and the flat verge's reach.
        let runoff = runoff_stations(&def.runoff, &stations, length).map_err(TrackError::Invalid)?;
        let verge_slope = def.verge_width - VERGE_FLAT;
        let deepest = def.runoff.iter().map(|z| z.depth).fold(VERGE_FLAT, f64::max);

        // Kerb height factor per station, 0 at a kerb's ends rising to 1.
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
        // The strip beyond the edge: the kerb's width, narrowing to the
        // track's kerb_width at its ends as it ramps down.
        let kerb_strip: Vec<[f64; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| if kerbs[i][side] { def.kerb_width + (kerb_width(i, side) - def.kerb_width) * kerb_height[i][side] } else { def.kerb_width }))
            .collect();
        let widest_strip = kerb_strip.iter().flatten().fold(def.kerb_width, |a, &b| a.max(b));

        // Inner limit: the tightest curvature within the cross-section's
        // reach along the track, on the side the track bends towards.
        let widest = stations.iter().map(|st| st.half_width).fold(0.0, f64::max);
        let outer = widest + widest_strip + deepest + verge_slope;
        let span = (outer / ds).ceil() as isize;
        // Each side looks as far along as it reaches across: run-off deeper
        // than the grass verge's flat further (APE-356; one window for all,
        // widened by the deepest zone, moved the limit's steps past tight
        // bends round the lap and folded the verge at Hans Ernst).
        let reach = |i: usize, side: usize| widest + widest_strip + runoff[i][side].map_or(VERGE_FLAT, |r| r.depth.max(VERGE_FLAT)) + verge_slope;
        let mut inner_limit = vec![[f64::INFINITY; 2]; n];
        for i in 0..n as isize {
            let own = [0, 1].map(|side| (reach(i as usize, side) / ds).ceil() as isize);
            for k in -span..=span {
                let c = stations[(i + k).rem_euclid(n as isize) as usize].curvature;
                if c.abs() > 1e-6 {
                    let side = usize::from(c > 0.0); // 1 = left is inside
                    if k.abs() > own[side] {
                        continue;
                    }
                    let lim = &mut inner_limit[i as usize][side];
                    *lim = lim.min(INNER_LIMIT / c.abs());
                }
            }
        }

        for (i, lim) in inner_limit.iter().enumerate() {
            let tight = lim[0].min(lim[1]);
            if tight < stations[i].half_width + kerb_strip[i][0].max(kerb_strip[i][1]) {
                return invalid(format!(
                    "bend at s = {:.0} m is too tight: radius ~{:.1} m for a {:.1} m wide track",
                    stations[i].s,
                    tight / INNER_LIMIT,
                    2.0 * stations[i].half_width
                ));
            }
        }

        // Neighbour limit: where another part of the lap passes beside a
        // station (not just the next stretch round a bend), the verge on
        // that side stops halfway across the grass between the two parts'
        // kerbs. Otherwise one part's verge lies over the other's asphalt,
        // and where it is a little higher the surface lookup (highest
        // surface wins) reads grass on the other part's racing line.
        // (Another part is more than twice the grass verge's reach both ways
        // along the lap: run-off reaches further across, but does not make
        // a hairpin's other leg the same stretch of track.)
        let verge_reach = widest + widest_strip + VERGE_FLAT + verge_slope;
        let mut neighbour_limit = neighbour_limits(&stations, ds, &kerb_strip, outer, verge_reach);
        // Beside the pit lane the verge stops short of it, leaving room for
        // the pit wall.
        let mut pit_clipped = vec![[false; 2]; n];
        for i in 0..n {
            for side in 0..2 {
                let limit = pit_near[i][side] - PIT_WALL_ROOM;
                let flat = runoff[i][side].map_or(VERGE_FLAT, |r| r.depth);
                if limit < neighbour_limit[i][side] && limit < stations[i].half_width + kerb_strip[i][side] + flat + verge_slope {
                    neighbour_limit[i][side] = limit;
                    pit_clipped[i][side] = true;
                }
            }
        }
        // Where the lane ends on the lap's asphalt the clip starts or stops
        // in one station, and the verge would jump from its full reach to
        // the lane's skirt: a steep ramp a metre long from the terrain up to
        // the asphalt (APE-347). Beside a clipped stretch the verge narrows
        // to it at PIT_VERGE_TAPER instead. (Where the lane comes alongside
        // gradually the clip already meets the full reach; nothing changes.)
        let clip_outer: Vec<[Option<f64>; 2]> = (0..n)
            .map(|i| std::array::from_fn(|side| pit_clipped[i][side].then(|| neighbour_limit[i][side].max(stations[i].half_width + PIT_MIN_STRIP))))
            .collect();
        // Where the pit lane set the verge's reach (clipped or tapered), its
        // outer edge is not on the terrain but blended to it as the lane's
        // skirt is (see `pit_nodes`), so the two meet at the seam; where the
        // lane still lies across the verge, the terrain under it (a tunnel's
        // cutting under Zandvoort's pit entry) would pull it metres down.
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

        // Cross-section nodes. With a profile (APE-358) the asphalt between
        // the edge lines' inner nodes has nodes at the profile's places too,
        // and every node from the edge lines out to the flat verge stands
        // at the profile's height above the plane: the edges' height, its
        // outermost quarter's slope carried on across the kerb strip (a
        // banked apron goes on rising), then held.
        let profiled = stations.iter().any(Station::has_profile);
        let ring_len = if profiled { PROFILE_RING } else { RING };
        let inside = ring_len - RING;
        let mut nodes = Vec::with_capacity((n + 1) * ring_len);
        for i in 0..=n {
            let st = stations[i % n];
            let s = if i == n { length } else { st.s };
            let half = st.half_width;
            let raise = kerb_height[i % n];
            let mut ring = [Vec3::ZERO; PROFILE_RING];
            for m in 1..=inside {
                let d = half * (2.0 * m as f64 / (PROFILE_KNOTS - 1) as f64 - 1.0);
                let mut p = st.centre + banked_left_of(&st) * d;
                p.z += st.profile_height(d);
                ring[5 + m] = p;
            }
            for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
                let kerb_end = half + kerb_strip[i % n][side];
                let kerb_top = kerb_kinds[i % n][side].map_or(0.0, KerbKind::height);
                // The flat verge (grass, or the run-off) and how far below
                // the asphalt it lies; the kerb strip, where there is no
                // kerb, is grass or the paved run-off.
                let zone = runoff[i % n][side];
                let flat = zone.map_or(VERGE_FLAT, |r| r.depth);
                let (own_flat, own_strip) = match zone.map(|r| r.material) {
                    Some(Material::Gravel) => (GRAVEL_DROP, GRASS_DROP),
                    Some(Material::RunoffAsphalt) => (0.0, 0.0),
                    _ => (GRASS_DROP, GRASS_DROP),
                };
                let height = zone.map_or(0.0, |r| r.height);
                let flat_drop = GRASS_DROP + (own_flat - GRASS_DROP) * height;
                let strip_drop = GRASS_DROP + (own_strip - GRASS_DROP) * height;
                let offsets = [half - LINE_WIDTH, half, half + KERB_RAMP, kerb_end, kerb_end + flat, kerb_end + flat + verge_slope];
                // The verge ends where a neighbouring part's begins, keeping
                // a short slope to the terrain (at least 0.1 m beyond the
                // kerb, 0.5 m of it the slope). Beside the pit lane the kerb
                // strip (grass there: no kerb) narrows too, down to
                // PIT_MIN_STRIP, so the lane can run close beside the lap.
                let floor = if pit_clipped[i % n][side] { half + PIT_MIN_STRIP } else { kerb_end + 0.1 };
                let near = neighbour_limit[i % n][side].max(floor);
                let strip_end = kerb_end.min(near - 0.1);
                let rise = |d: f64| {
                    if d <= half {
                        st.profile_height(sign * d)
                    } else {
                        st.profile_height(sign * half) + st.profile_edge_slope(sign) * (d.min(kerb_end) - half)
                    }
                };
                // The kerb strip's outer node (offset, height), j = 3.
                let mut kerb_edge = (0.0, 0.0);
                for (j, &d0) in offsets.iter().enumerate() {
                    let d0 = match j {
                        3 => d0.min(strip_end),
                        4 => d0.min((near - 0.5).max(strip_end)),
                        5 => d0.min(near),
                        _ => d0,
                    };
                    let d = d0.min(inner_limit[i % n][side]);
                    let mut p = st.centre + banked_left_of(&st) * (sign * d);
                    if profiled && j < 4 {
                        p.z += rise(d);
                    }
                    match j {
                        2 | 3 => p.z += -strip_drop + (kerb_top + strip_drop) * raise[side],
                        4 => {
                            // Run-off deeper than the grass verge's flat
                            // continues level beyond it (a banked plane
                            // carried tens of metres out would climb or
                            // fall metres) on blended terrain, which then
                            // meets it. On measured ground it reaches that
                            // instead, which a real trap's bed is part of
                            // (over its first RUNOFF_GROUND_BLEND beyond
                            // the grass verge's depth, so it starts as the
                            // verge does).
                            let banked = d.min(kerb_end + VERGE_FLAT);
                            p = st.centre + banked_left_of(&st) * (sign * banked) + st.left * (sign * (d - banked));
                            p.z -= flat_drop;
                            if profiled {
                                p.z += rise(d);
                            }
                            if let Some(ground) = terrain.as_ref().filter(|_| d > banked) {
                                let x = ((d - banked) / RUNOFF_GROUND_BLEND).clamp(0.0, 1.0);
                                p.z += (ground.height(p.x, p.y) - p.z) * x * x * (3.0 - 2.0 * x);
                            }
                        }
                        // Outer edge: horizontal (unbanked); its height comes
                        // from the terrain below.
                        5 => p = Vec3::new(st.centre.x + st.left.x * sign * d, st.centre.y + st.left.y * sign * d, 0.0),
                        _ => {}
                    }
                    match j {
                        3 => kerb_edge = (d, p.z),
                        4 => {
                            let w = ((d - kerb_edge.0) / VERGE_DROP_MIN_WIDTH).clamp(0.0, 1.0);
                            p.z = kerb_edge.1 + (p.z - kerb_edge.1) * w;
                        }
                        _ => {}
                    }
                    // Right side outer-to-inner, then left inner-to-outer.
                    let idx = if side == 0 { 5 - j } else { 6 + inside + j };
                    ring[idx] = p;
                }
            }
            nodes.extend(ring[..ring_len].iter().map(|&position| Node { position, s, normal: Vec3::Z, render_drop: 0.0 }));
        }

        // Terrain from the grass heights at the ends of the flat verges
        // (every ~2 m), then the outer verge edge sits on it.
        let terrain = if let Some(measured) = terrain {
            measured
        } else if def.terrain {
            let stride = (2.0 / ds).round().max(1.0) as usize;
            let mut samples: Vec<Vec3> =
                (0..n).step_by(stride).flat_map(|i| [nodes[i * ring_len + 1].position, nodes[i * ring_len + ring_len - 2].position]).collect();
            // The pit lane's edges too, where it runs clear of the lap.
            if let Some(p) = &pit {
                for (k, ps) in p.stations.iter().enumerate().step_by(stride) {
                    if p.near_edge(k) > stations[ps.lap_index].half_width + kerb_strip[ps.lap_index][0].max(kerb_strip[ps.lap_index][1]) {
                        samples.extend([-1.0, 1.0].map(|sign| ps.centre + ps.left * (sign * (ps.half_width + PIT_SKIRT))));
                    }
                }
            }
            Terrain::from_edges(&samples)
        } else {
            Terrain::flat()
        };
        for i in 0..=n {
            let st = &stations[i % n];
            for (side, k, flat_end) in [(0, i * ring_len, i * ring_len + 1), (1, i * ring_len + ring_len - 1, i * ring_len + ring_len - 2)] {
                let p = nodes[k].position;
                let ground = terrain.height(p.x, p.y);
                nodes[k].position.z = if pit_shaped[i % n][side] {
                    let beyond = (p - st.centre).dot(st.left).abs() - st.half_width;
                    let t = (beyond / PIT_BLEND).clamp(0.0, 1.0);
                    let edge = nodes[flat_end].position.z;
                    edge + (ground - edge) * t * t * (3.0 - 2.0 * t)
                } else {
                    ground
                };
            }
        }

        // The pit lane's cross-sections, after the lap's.
        let pit_base = nodes.len();
        if let Some(p) = &pit {
            nodes.extend(pit_nodes(p, &stations, &terrain));
        }

        let mut triangles = Vec::with_capacity(n * (ring_len - 1) * 2);
        let mut quad = |a: u32, ring: usize, material: Material, pit: bool, rank: u8, nodes: &[Node]| {
            let (b, c, d) = (a + 1, a + 1 + ring as u32, a + ring as u32);
            for (second, v) in [(false, [a, b, c]), (true, [a, c, d])] {
                let [p0, p1, p2] = v.map(|k| nodes[k as usize].position);
                let Some(mut normal) = (p1 - p0).cross(p2 - p0).try_normalize() else { continue };
                if normal.z < 0.0 {
                    normal = -normal;
                }
                triangles.push(Triangle { v, normal, material, second, pit, rank });
            }
        };
        for (i, &kerb) in kerbs.iter().enumerate() {
            for j in 0..ring_len - 1 {
                let material = strip_material(plane_strip(j, inside), kerb, runoff[i], i == 0);
                let rank = if matches!(material, Material::Asphalt | Material::Line) { 2 } else { 0 };
                quad((i * ring_len + j) as u32, ring_len, material, false, rank, &nodes);
            }
        }
        if let Some(p) = &pit {
            for k in 0..p.stations.len() - 1 {
                for j in 0..PIT_RING - 1 {
                    let (material, rank) = pit_strip(j);
                    quad((pit_base + k * PIT_RING + j) as u32, PIT_RING, material, true, rank, &nodes);
                }
            }
        }
        // Smooth vertex normals. The facets meet at small angles (up to ~0.7
        // deg on the banked hairpin), and a car crossing a facet edge at
        // speed would see its suspension velocity along the normal jump
        // (30 m/s x 0.012 rad = 0.35 m/s in one step): a kick at every edge,
        // felt as rumble and enough to bounce a lightly loaded wheel off the
        // road. Interpolating vertex normals makes the contact normal
        // continuous. The closing ring shares normals with the first.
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
        let grid = Grid::build(&nodes, &triangles, 4.0);
        let centres = nearest::StationCentres::build(stations.iter().map(|st| (st.centre.x, st.centre.y)), length / stations.len() as f64);
        let materials = material_table(&def.surface);
        let data_digest = debug_digest(&def);
        Ok(Self {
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
            pit_clipped,
        })
    }

    /// Grip and rolling resistance of `material` on this track under its
    /// current conditions (line grip and wetness).
    pub fn properties(&self, material: Material) -> SurfaceProperties {
        self.materials[material as usize]
    }

    /// Painted-line grip and wetness in effect.
    pub fn conditions(&self) -> SurfaceConditions {
        self.definition.surface
    }

    /// Water on the track, 0 dry .. 1 fully wet (clamped), overriding the
    /// track file's.
    pub fn set_wetness(&mut self, wetness: f64) {
        self.set_conditions(SurfaceConditions { wetness, ..self.definition.surface });
    }

    /// Painted-line grip and wetness, overriding the track file's (wetness
    /// clamped to 0..1, line grip to 0.05..2).
    pub fn set_conditions(&mut self, conditions: SurfaceConditions) {
        self.definition.surface = SurfaceConditions {
            line_grip: conditions.line_grip.clamp(0.05, 2.0),
            wetness: conditions.wetness.clamp(0.0, 1.0),
        };
        self.materials = material_table(&self.definition.surface);
    }

    /// The material under the horizontal position of `p` (the same layering
    /// rule as [`Surface::contact`]); off the track mesh, grass.
    pub fn material_at(&self, p: Vec3) -> Material {
        self.triangle_at(p).map_or(Material::Grass, |(tri, _, _)| tri.material)
    }

    pub fn name(&self) -> &str {
        &self.definition.name
    }

    /// Lap length along the centreline [m].
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Where each sector starts [m]: 0 (the start/finish line), then the
    /// two sector lines.
    pub fn sector_starts(&self) -> [f64; SECTORS] {
        self.sector_starts
    }

    /// Track limits at station `index` (a [`Location::index`]): the track
    /// edge's distance from the centreline [m]. The painted edge line is
    /// inside it, so it counts as track; kerbs and grass are beyond it.
    pub fn edge_offset_at(&self, index: usize) -> f64 {
        self.stations[index % self.stations.len()].half_width
    }

    /// Narrowest and widest edge offsets round the lap [m].
    pub fn edge_offset_range(&self) -> (f64, f64) {
        self.stations.iter().fold((f64::MAX, 0.0), |(lo, hi), st| (lo.min(st.half_width), hi.max(st.half_width)))
    }

    pub fn stations(&self) -> &[Station] {
        &self.stations
    }

    /// Kerb flags per station: [right, left].
    pub fn kerbs(&self) -> &[[bool; 2]] {
        &self.kerbs
    }

    /// The kerb's kind per station: [right, left] (None: no kerb).
    pub fn kerb_kinds(&self) -> &[[Option<KerbKind>; 2]] {
        &self.kerb_kinds
    }

    /// Width of the strip beyond the asphalt edge at station `index`
    /// [right, left] [m]: the kerb's where there is one (narrowing to the
    /// track's `kerb_width` at its ends), else `kerb_width` of grass.
    pub fn kerb_strip(&self, index: usize) -> [f64; 2] {
        self.kerb_strip[index % self.stations.len()]
    }

    /// The widest kerb strip round the lap [m].
    pub fn widest_kerb_strip(&self) -> f64 {
        self.kerb_strip.iter().flatten().fold(self.definition.kerb_width, |a, &b| a.max(b))
    }

    /// Run-off at station `index` [right, left] (None: the grass verge).
    pub fn runoff_at(&self, index: usize) -> [Option<Runoff>; 2] {
        self.runoff[index % self.stations.len()]
    }

    /// How far the renderer's rubber map (the track map) reaches either
    /// side of the centreline [m]: past the widest asphalt's kerbs. Its
    /// border rows hold no rubber.
    pub fn track_map_half_width(&self) -> f64 {
        let widest = self.stations.iter().map(|s| s.half_width).fold(0.0, f64::max);
        widest + self.widest_kerb_strip() + TRACK_MAP_MARGIN
    }

    /// How far the track mesh reaches from the centreline at station
    /// `index`, horizontally, on each side [right, left] [m]: the outer
    /// edge of the verge, where the terrain begins. Shorter than the
    /// track's verge width where another part of the lap passes beside
    /// (the verges meet halfway, see [`Self::verge_meets_neighbour`]) or
    /// on the inside of a tight bend.
    pub fn verge_outer(&self, index: usize) -> [f64; 2] {
        let i = index % self.stations.len();
        let c = self.stations[i].centre;
        let d = |k: usize| {
            let p = self.nodes[i * self.ring + k].position;
            (p.x - c.x).hypot(p.y - c.y)
        };
        [d(0), d(self.ring - 1)]
    }

    /// Whether the verge at station `index` stops where another part of
    /// the lap's verge begins [right, left] (rather than at its full width
    /// or a bend's inner limit).
    pub fn verge_meets_neighbour(&self, index: usize) -> [bool; 2] {
        let i = index % self.stations.len();
        let st = &self.stations[i];
        let flat = |side: usize| self.runoff[i][side].map_or(VERGE_FLAT, |r| r.depth);
        let full = |side: usize| st.half_width + self.kerb_strip[i][side] + flat(side) + self.definition.verge_width - VERGE_FLAT;
        let outer = self.verge_outer(i);
        std::array::from_fn(|side| {
            // The bend's own limit: 0.8 of its radius on the inside.
            let inside = (st.curvature > 0.0) == (side == 1) && st.curvature.abs() > 1e-6;
            let bend = if inside { INNER_LIMIT / st.curvature.abs() } else { f64::INFINITY };
            outer[side] < full(side) - 0.01 && outer[side] < bend - 0.01 && !self.pit_clipped[i][side]
        })
    }

    /// The pit lane, if the track has one.
    pub fn pit_lane(&self) -> Option<&PitLane> {
        self.pit.as_ref()
    }

    /// Where the pit wall stands at station `index` [right, left]: its
    /// offset from the centreline [m], on the grass where the verge (which
    /// stops short of the pit lane) meets the lane's skirt. None where no
    /// pit lane runs beside, or where it is too close for a wall (where it
    /// joins the lap, the verge kept to its narrowest under the lane).
    pub fn pit_wall_offset(&self, index: usize) -> [Option<f64>; 2] {
        let i = index % self.stations.len();
        let outer = self.verge_outer(i);
        std::array::from_fn(|side| {
            let skirt = self.pit_near[i][side] - PIT_SKIRT;
            (self.pit_clipped[i][side] && (skirt - outer[side]).abs() < 0.05).then_some(outer[side])
        })
    }

    /// Whether (x, y) lies on the track mesh (asphalt, lines, kerbs or the
    /// verge) of any part of the lap.
    pub fn on_mesh(&self, x: f64, y: f64) -> bool {
        self.triangle_at(Vec3::new(x, y, 1e6)).is_some()
    }

    /// The station nearest distance `s` along the lap.
    pub fn station_index(&self, s: f64) -> usize {
        let n = self.stations.len();
        ((s.rem_euclid(self.length) / self.length * n as f64).round() as usize) % n
    }

    /// The ground off the track mesh.
    pub fn terrain(&self) -> &Terrain {
        &self.terrain
    }

    /// The steepest verge cross-section (flat grass end to terrain), except
    /// where the verge stops short of the pit lane (its drop to the ground
    /// is under the pit wall there, or under the lane where it joins).
    pub fn verge_slope(&self) -> VergeSlope {
        let n = self.stations.len();
        let mut all = Vec::with_capacity(2 * n);
        let mut worst = VergeSlope { max: 0.0, s: 0.0, side: 1.0, p95: 0.0 };
        for i in 0..n {
            for (side, inner, outer) in [(-1.0, 1, 0), (1.0, self.ring - 2, self.ring - 1)] {
                if self.pit_clipped[i][usize::from(side > 0.0)] {
                    continue;
                }
                let (a, b) = (self.nodes[i * self.ring + inner].position, self.nodes[i * self.ring + outer].position);
                let slope = (b.z - a.z).abs().atan2(Vec3::new(b.x - a.x, b.y - a.y, 0.0).length());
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

    /// Steepest terrain slope [rad] off the track mesh (where it is the
    /// ground a car would drive on), and where it is (x, y).
    pub fn terrain_max_slope(&self) -> (f64, f64, f64) {
        self.terrain.max_slope_where(|x, y| self.triangle_at(Vec3::new(x, y, 1e6)).is_none())
    }

    /// Largest height step [m] where the verge meets the terrain: the
    /// smooth mesh height just inside the outer edge, halfway between
    /// cross-sections (where the two interpolations differ most), against
    /// the terrain at the same point. Zero by construction at the nodes.
    /// Not where the verge stops short of the pit lane (see
    /// [`Self::verge_slope`]) or next to it.
    pub fn verge_edge_step(&self) -> f64 {
        let n = self.stations.len();
        let mut worst: f64 = 0.0;
        for i in 0..n {
            for (side, (inner, outer)) in [(1, 0), (self.ring - 2, self.ring - 1)].into_iter().enumerate() {
                // (Nor next to it, where the verge narrows to it in a metre.)
                if (0..4).any(|k| self.pit_clipped[(i + n + k - 1) % n][side]) {
                    continue;
                }
                let at = |k: usize| self.nodes[(i + k) * self.ring + outer].position;
                let edge = (at(0) + at(1)) * 0.5;
                let inward = (self.nodes[i * self.ring + inner].position - at(0)).try_normalize().unwrap_or(Vec3::ZERO);
                let p = Vec3::new(edge.x + 1e-3 * inward.x, edge.y + 1e-3 * inward.y, 1e6);
                let Some((tri, w, _)) = self.triangle_at(p) else { continue };
                let mesh = self.smooth_height(tri, w, p);
                worst = worst.max((mesh - self.terrain.height(p.x, p.y)).abs());
            }
        }
        worst
    }

    /// Nearest centreline position to `p` (horizontal). With a hint (the
    /// previous result's index) only the 60 stations either side of it
    /// are searched. Of stations at equal distance, the first from the
    /// window's start (from 0 without a hint) is chosen.
    ///
    /// `s` and `offset` are continuous as `p` moves (APE-376): between
    /// two neighbouring stations' cross-sections `p` is the share `w` of
    /// the way from one to the other that its distances past the first and
    /// short of the second give, and `s` and `offset` are that share
    /// between theirs. Measured in the nearest station's frame alone they
    /// jumped where the nearest station changed, by about the offset times
    /// the turn between stations (0.38 m of `s` at 5.7 m out in a 27 m
    /// corner): the robot's pedals and steering jumped with them.
    pub fn locate(&self, p: Vec3, hint: Option<usize>) -> Location {
        let best = self.centres.nearest(p.x, p.y, hint);
        let n = self.stations.len();
        // Along and across a station's frame.
        let frame = |st: &Station| {
            let d = p - st.centre;
            (d.x * st.tangent.x + d.y * st.tangent.y, d.x * st.left.x + d.y * st.left.y)
        };
        let (along, offset) = frame(&self.stations[best]);
        // The neighbour on the point's side.
        let (a, b) = if along >= 0.0 { (best, (best + 1) % n) } else { ((best + n - 1) % n, best) };
        let (sa, sb) = (&self.stations[a], &self.stations[b]);
        let ((past, oa), (short, ob)) = (frame(sa), frame(sb));
        let (s, offset) = if past >= 0.0 && short <= 0.0 && past - short > 1e-12 {
            let w = past / (past - short);
            (sa.s + w * (sb.s - sa.s).rem_euclid(self.length), oa + w * (ob - oa))
        } else {
            // Not between them (far inside a tight bend, where the
            // cross-sections meet): the nearest station's frame.
            (self.stations[best].s + along, offset)
        };
        Location { s: s.rem_euclid(self.length), offset, index: best }
    }

    /// Grid position: on the centreline `grid_offset` behind the line,
    /// facing the direction of travel. Returns (x, y, yaw).
    pub fn start_position(&self) -> (f64, f64, f64) {
        let n = self.stations.len();
        let back = (self.definition.grid_offset / (self.length / n as f64)).round() as usize % n;
        let st = self.stations[(n - back) % n];
        (st.centre.x, st.centre.y, st.tangent.y.atan2(st.tangent.x))
    }

    /// Grid slot `k` (0 = pole) of a staggered two-by-two grid: slot k is
    /// `grid_offset` + k x [`GRID_SLOT_GAP`] behind the line, pole on the
    /// left, then alternately right and left, each [`GRID_ABREAST`] from
    /// the centreline (or 1.5 m inside a narrower track's edge), facing
    /// along the track. Returns (x, y, yaw), like [`Self::start_position`].
    pub fn grid_slot(&self, k: usize) -> (f64, f64, f64) {
        let s = -self.definition.grid_offset - k as f64 * GRID_SLOT_GAP;
        let st = self.stations[self.station_index(s)];
        let side = if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let offset = side * GRID_ABREAST.min(st.half_width - 1.5).max(0.0);
        let p = st.centre + st.left * offset;
        (p.x, p.y, st.tangent.y.atan2(st.tangent.x))
    }

    /// Where practice starts: a pit box in the pit lane, if the track has
    /// one. It stands [`PIT_BOX_PAST_LINE`] down the lane from where the
    /// lane passes the start/finish line (so the drive out is an out-lap,
    /// not a timed one), or halfway along a lane that does not pass it;
    /// moved to the nearest cross-section clear of the lap (the lane's
    /// near edge [`PIT_BOX_CLEAR`] beyond the lap's kerb), never back over
    /// the line. The car stands [`PIT_BOX_FROM_EDGE`] inside the lane's
    /// garage side (away from the lap), facing down the lane. Returns
    /// (x, y, yaw), like [`Self::start_position`].
    pub fn pit_start(&self) -> Option<(f64, f64, f64)> {
        let pit = self.pit.as_ref()?;
        let st = pit.stations();
        let lap_s = |p: &PitStation| self.stations[p.lap_index].s;
        // The lane passes the line where the lap's distance wraps.
        let line = st.windows(2).position(|w| lap_s(&w[0]) - lap_s(&w[1]) > 0.5 * self.length).map(|k| k + 1);
        let target = line.map_or(0.5 * pit.length(), |k| st[k].s + PIT_BOX_PAST_LINE);
        let clear = |k: usize| { let i = st[k].lap_index; pit.near_edge(k) > self.stations[i].half_width + self.kerb_strip[i][0].max(self.kerb_strip[i][1]) + PIT_BOX_CLEAR };
        let k = (line.unwrap_or(0)..st.len()).filter(|&k| clear(k)).min_by(|&a, &b| (st[a].s - target).abs().total_cmp(&(st[b].s - target).abs()))?;
        let p = &st[k];
        let spot = p.centre + p.left * (pit.side() * (p.half_width - PIT_BOX_FROM_EDGE).max(0.0));
        Some((spot.x, spot.y, p.tangent.y.atan2(p.tangent.x)))
    }

    /// Non-adjacent parts of the track whose verges overlap: (s1, s2,
    /// horizontal distance) for each offending pair, coarsely sampled.
    /// Verges are clipped where parts of the lap pass side by side (each
    /// stops halfway across the grass between the kerbs), but asphalt that
    /// overlaps means the layout is broken.
    pub fn close_approaches(&self, min_distance: f64) -> Vec<(f64, f64, f64)> {
        let n = self.stations.len();
        let step = (5.0 / (self.length / n as f64)).ceil().max(1.0) as usize;
        let mut out = Vec::new();
        for i in (0..n).step_by(step) {
            for j in (i + step..n).step_by(step) {
                let (a, b) = (self.stations[i], self.stations[j]);
                let along = (b.s - a.s).min(self.length - (b.s - a.s));
                // Neighbours along the track are naturally close.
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

    /// Geometry for the renderer: [`Self::track_render_mesh`], then
    /// [`Self::terrain_render_mesh`].
    pub fn render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let (mut vertices, mut indices) = self.track_render_mesh();
        let (terrain, terrain_indices) = self.terrain_render_mesh();
        let base = vertices.len() as u32;
        vertices.extend(terrain);
        indices.extend(terrain_indices.iter().map(|i| i + base));
        (vertices, indices)
    }

    /// The terrain grid cells that are not flat (the renderer's ground plane
    /// covers the rest), smooth-shaded. Vertices under the track mesh are
    /// pushed below it so the terrain never shows through the road.
    pub fn terrain_render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let (mut vertices, mut indices) = (Vec::new(), Vec::new());
        let (cols, rows, origin, cell) = self.terrain.grid();
        if cols < 2 || rows < 2 {
            return (vertices, indices);
        }
        // A fine (measured) grid is drawn at every k-th sample, ~4 m apart.
        let k = ((RENDER_TERRAIN_CELL / cell).round() as usize).max(1);
        let raised = |ix: usize, iy: usize| self.terrain.node_height(ix, iy).abs() > 1e-4;
        let mut index = vec![u32::MAX; cols * rows];
        for iy in (0..rows - 1).step_by(k) {
            for ix in (0..cols - 1).step_by(k) {
                let (x1, y1) = ((ix + k).min(cols - 1), (iy + k).min(rows - 1));
                let corners = [(ix, iy), (x1, iy), (x1, y1), (ix, y1)];
                if !corners.iter().any(|&(x, y)| raised(x, y)) {
                    continue;
                }
                let ids = corners.map(|(x, y)| {
                    let k = y * cols + x;
                    if index[k] == u32::MAX {
                        index[k] = vertices.len() as u32;
                        let (px, py) = (origin.0 + x as f64 * cell, origin.1 + y as f64 * cell);
                        let z = self.render_node_height(x, y);
                        let normal = self.terrain.normal(px, py);
                        vertices.push(RenderVertex {
                            position: Vec3::new(px, py, z),
                            normal,
                            color: TERRAIN_COLOR,
                            material: Material::Grass,
                            offset: 0.0,
                            s: 0.0,
                        });
                    }
                    index[k]
                });
                // Counter-clockwise from above (x east, y north).
                indices.extend([ids[0], ids[1], ids[2], ids[0], ids[2], ids[3]]);
            }
        }
        (vertices, indices)
    }

    /// Height of terrain grid node (ix, iy) as the renderer draws it: pushed
    /// under the track mesh where that lies over it.
    fn render_node_height(&self, ix: usize, iy: usize) -> f64 {
        let (_, _, origin, cell) = self.terrain.grid();
        let (px, py) = (origin.0 + ix as f64 * cell, origin.1 + iy as f64 * cell);
        let z = self.terrain.node_height(ix, iy);
        match self.triangle_at(Vec3::new(px, py, 1e6)) {
            Some((_, _, road)) => z.min(road) - TERRAIN_UNDER_TRACK,
            None => z,
        }
    }

    /// The terrain's vertices as [`Self::terrain_render_mesh`] draws them,
    /// on its whole lattice (every k-th grid node, ~4 m apart, from the
    /// grid's origin; flat nodes too, which it leaves to the ground plane
    /// at their height). None for flat ground.
    pub fn terrain_render_lattice(&self) -> Option<Lattice> {
        let (cols, rows, origin, cell) = self.terrain.grid();
        if cols < 2 || rows < 2 {
            return None;
        }
        let k = ((RENDER_TERRAIN_CELL / cell).round() as usize).max(1);
        let (n, m) = ((cols - 1) / k + 1, (rows - 1) / k + 1);
        let z = (0..m).flat_map(|j| (0..n).map(move |i| (i * k, j * k))).map(|(x, y)| self.render_node_height(x, y)).collect();
        Some(Lattice { origin, step: k as f64 * cell, cols: n, rows: m, z })
    }

    /// The track surface: one quad per strip per cross-section interval,
    /// flat-shaded with its material's colour.
    pub fn track_render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let n = self.stations.len();
        let ring = self.ring;
        let inside = ring - RING;
        let mut vertices = Vec::with_capacity(n * (ring - 1) * 4);
        let mut indices = Vec::with_capacity(n * (ring - 1) * 6);
        // Paved run-off is drawn as asphalt, which takes the rubber from the
        // track map at the vertex's track coordinates, and the map wraps
        // across: its vertices keep to the map's border (no rubber).
        let map_edge = self.track_map_half_width();
        for i in 0..n {
            let s = self.stations[i].s;
            for j in 0..ring - 1 {
                let strip = plane_strip(j, inside);
                let material = strip_material(strip, self.kerbs[i], self.runoff[i], i == 0);
                let k = [i * ring + j, i * ring + j + 1, (i + 1) * ring + j + 1, (i + 1) * ring + j];
                let q = k.map(|k| self.nodes[k].position);
                let raw = (q[2] - q[0]).cross(q[3] - q[1]).try_normalize().unwrap_or(Vec3::Z);
                // Wind every triangle counter-clockwise seen from above (the
                // side its normal points to): the renderer culls the others.
                let (normal, order) = if raw.z < 0.0 { (-raw, [0, 2, 1, 0, 3, 2]) } else { (raw, [0, 1, 2, 0, 2, 3]) };
                let base = vertices.len() as u32;
                vertices.extend((0..4).map(|c| {
                    let station = &self.stations[(i + usize::from(c >= 2)) % n];
                    let d = q[c] - station.centre;
                    let mut offset = d.x * station.left.x + d.y * station.left.y;
                    if material == Material::RunoffAsphalt {
                        offset = map_edge.copysign(offset);
                    }
                    // The kerb stripes by the station's s; the wear by the
                    // node's, so neighbouring quads meet in the same colour.
                    let color = match material {
                        Material::Grass => vertex_color(strip, material, self.nodes[k[c]].s, c),
                        Material::Kerb => kerb_color(self.kerb_kinds[i][usize::from(strip > 5)].unwrap_or_default(), s),
                        _ => strip_color(strip, material, s),
                    };
                    RenderVertex { position: q[c], normal, color, material, offset, s: self.nodes[k[c]].s }
                }));
                indices.extend(order.map(|k| base + k));
            }
        }
        // The pit lane: asphalt, skirts of grass. Where it lies on the
        // lap's asphalt (its entry and exit) it is drawn under it.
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

    /// The triangle under (x, y) chosen by the layering rule, with its
    /// barycentric weights.
    /// Surface height inside `tri` at barycentric weights `w`: a cubic
    /// (Catmull-Rom over the neighbouring cross-sections) along the quad's
    /// two lengthwise edges, blended linearly across. The flat facets kink
    /// in slope at every cross-section and along each quad's diagonal; a
    /// wheel crossing a kink at speed gets a step in vertical velocity, and
    /// with the unsprung mass on the tire spring a step every metre rang the
    /// 19 Hz wheel-hop mode (column rumble near the limit). Across the track
    /// the profile stays piecewise linear, so its designed creases (kerb,
    /// verge) stay sharp. Straight, level track gives the facets exactly.
    fn smooth_height(&self, tri: &Triangle, w: [f64; 3], p: Vec3) -> f64 {
        let a = tri.v[0] as usize;
        let (base, ring_len) = if tri.pit { (self.pit_base, PIT_RING) } else { (0, self.ring) };
        // Quad coordinates, u across (a -> b) and v along (a -> d): invert
        // the quad's bilinear map in plan view (Newton, from the triangle's
        // estimate, exact for a parallelogram). The estimate alone kinks
        // across the diagonal of a tapered quad, as on a tight bend.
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
        // The lap's rings wrap (its closing ring repeats the first); the
        // pit lane's end at its entry and exit.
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

    /// Where the rendered track surface is under (x, y): the height of its
    /// flat facet there (the render mesh, without the smoothing and fine
    /// roughness the tires feel) and its material, picked as a wheel's
    /// contact is (the highest surface not far above `p`). None off the
    /// track mesh.
    pub fn render_surface(&self, p: Vec3) -> Option<(f64, Material)> {
        self.triangle_at(p).map(|(tri, _, z)| (z, tri.material))
    }

    fn triangle_at(&self, p: Vec3) -> Option<(&Triangle, [f64; 3], f64)> {
        let cell = self.grid.cell(p.x, p.y)?;
        let mut best: Option<(&Triangle, [f64; 3], f64)> = None;
        for &t in cell {
            let tri = &self.triangles[t as usize];
            let [a, b, c] = tri.v.map(|k| self.nodes[k as usize].position);
            let Some(w) = barycentric(p, a, b, c) else { continue };
            let z = w[0] * a.z + w[1] * b.z + w[2] * c.z;
            // Of the surfaces not far above the query point the highest
            // ranked (the lap's asphalt over the pit lane over grass where
            // they overlap), then the highest; if every candidate is above
            // it, the lowest.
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
    /// The ridge height of the kerb `tri` is part of [m] (0 off a kerb, or
    /// in the pit lane): a lap triangle's station and side (strips 0-5
    /// right, 6-10 left) pick its kerb's kind.
    fn kerb_ridge(&self, tri: &Triangle) -> f64 {
        if tri.material == Material::Kerb && !tri.pit {
            let a = tri.v[0] as usize;
            self.kerb_kinds[(a / self.ring) % self.stations.len()][usize::from(plane_strip(a % self.ring, self.ring - RING) > 5)].map_or(0.0, KerbKind::ridge)
        } else {
            0.0
        }
    }

    /// Distance along the lap at barycentric weights `w` of `tri` [m].
    fn distance_on(&self, tri: &Triangle, w: [f64; 3]) -> f64 {
        tri.v.iter().zip(w).map(|(&k, wk)| self.nodes[k as usize].s * wk).sum::<f64>()
    }

    /// The tires' fine detail on a smooth height `z` at `p`: the material's
    /// roughness, then a kerb's ridges (`ridge` high, at lap distance `s`,
    /// asked only on a kerb).
    fn detailed_height(&self, p: Vec3, material: Material, mut z: f64, ridge: f64, s: impl FnOnce() -> f64) -> f64 {
        z += self.definition.roughness * material.roughness_scale() * roughness(p.x, p.y);
        if ridge > 0.0 {
            z += ridge * 0.5 * (1.0 - (TAU * s() / KERB_RIDGE_LENGTH).cos());
        }
        z
    }
}

impl Surface for Track {
    fn contact(&self, p: Vec3) -> SurfaceContact {
        let (material, z, normal, s, ridge) = match self.triangle_at(p) {
            Some((tri, w, _flat)) => {
                let normal = tri
                    .v
                    .iter()
                    .zip(w)
                    .fold(Vec3::ZERO, |acc, (&k, wk)| acc + self.nodes[k as usize].normal * wk)
                    .try_normalize()
                    .unwrap_or(tri.normal);
                (tri.material, self.smooth_height(tri, w, p), normal, self.distance_on(tri, w), self.kerb_ridge(tri))
            }
            None => {
                let (h, gx, gy) = self.terrain.height_and_gradient(p.x, p.y);
                (Material::Grass, h, Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z), 0.0, 0.0)
            }
        };
        let z = self.detailed_height(p, material, z, ridge, || s);
        // The plane through the surface point with the interpolated normal.
        SurfaceContact { point: Vec3::new(p.x, p.y, z), normal, properties: self.properties(material) }
    }

    /// The contact's height alone, bit for bit: no normal or material, and
    /// the lap distance only on a kerb (APE-391).
    fn height(&self, p: Vec3) -> f64 {
        match self.triangle_at(p) {
            Some((tri, w, _flat)) => {
                self.detailed_height(p, tri.material, self.smooth_height(tri, w, p), self.kerb_ridge(tri), || self.distance_on(tri, w))
            }
            None => self.detailed_height(p, Material::Grass, self.terrain.height(p.x, p.y), 0.0, || 0.0),
        }
    }
}

/// Strip `j` of a ring with `inside` nodes inside the asphalt (a profile's,
/// see [`PROFILE_RING`]) as the strip of the plane's ring ([`RING`]) it
/// is part of: those between the edge lines are all its asphalt (5).
fn plane_strip(j: usize, inside: usize) -> usize {
    if j <= 5 {
        j
    } else if j <= 5 + inside {
        5
    } else {
        j - inside
    }
}

/// Strip j of a cross-section (between ring nodes j and j+1). `start`: the
/// first interval, where the start/finish line is painted across the
/// asphalt.
/// `runoff`: the station's run-off [right, left], whose material takes the
/// flat verge (strips 1 and 9), and where it is paved and there is no kerb,
/// the kerb's strip too.
fn strip_material(j: usize, kerb: [bool; 2], runoff: [Option<Runoff>; 2], start: bool) -> Material {
    let zone = |side: usize| runoff[side].map(|r| r.material);
    let kerb_strip = |side: usize| match (kerb[side], zone(side)) {
        (true, _) => Material::Kerb,
        (false, Some(Material::RunoffAsphalt)) => Material::RunoffAsphalt,
        (false, _) => Material::Grass,
    };
    match j {
        0 | 10 => Material::Grass,
        1 => zone(0).unwrap_or(Material::Grass),
        9 => zone(1).unwrap_or(Material::Grass),
        2 | 3 => kerb_strip(0),
        7 | 8 => kerb_strip(1),
        // The edge lines.
        4 | 6 => Material::Line,
        _ if start => Material::Line,
        _ => Material::Asphalt,
    }
}

/// Strip j of a pit lane cross-section: its material and layering rank
/// (the skirts at either side are grass).
fn pit_strip(j: usize) -> (Material, u8) {
    if j == 0 || j == PIT_RING - 2 { (Material::Grass, 0) } else { (Material::Asphalt, 1) }
}

/// The station nearest `p` (horizontally): all of them, or with a hint
/// only those within `reach` stations of it.
fn nearest_station(stations: &[Station], p: Vec3, hint: Option<(usize, usize)>) -> usize {
    let n = stations.len();
    let d2 = |i: usize| (stations[i].centre.x - p.x).powi(2) + (stations[i].centre.y - p.y).powi(2);
    match hint {
        Some((h, reach)) => (-(reach as isize)..=reach as isize).map(|k| (h as isize + k).rem_euclid(n as isize) as usize).min_by(|&a, &b| d2(a).total_cmp(&d2(b))),
        None => (0..n).min_by(|&a, &b| d2(a).total_cmp(&d2(b))),
    }
    .unwrap_or(0)
}

/// The pit lane's centreline every `spacing` (about), entry to exit, each
/// sample placed against the lap.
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
        // Round a hairpin on its inside (Spa's lane round La Source) the
        // lane covers in tens of metres what the lap takes over a hundred
        // and fifty to: past the window, take the nearest station further
        // on when it is clearly nearer.
        if hint.is_some() {
            let d = |j: usize| (stations[j].centre.x - centre.x).hypot(stations[j].centre.y - centre.y);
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
        });
    }
    // The ends' cross-sections lie on the lap's asphalt, so a car leaves
    // the lap onto the lane (and back) without crossing grass.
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
    Ok(PitLane { stations: out, length, side: if far > 0.0 { 1.0 } else { -1.0 } })
}

/// Per lap station [right, left]: how far from its centreline the pit
/// lane's near edge passes straight across (a lane cross-section within
/// a station spacing of the line through the station's left vector) [m];
/// infinity where it does not, negative where the lane lies across the
/// centreline.
fn pit_beside(p: &PitLane, stations: &[Station]) -> Vec<[f64; 2]> {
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
            let forward = Vec3::new(st.tangent.x, st.tangent.y, 0.0).try_normalize().unwrap_or(Vec3::X);
            let (kx, ky) = key(st.centre);
            // Lanes farther than this make no difference to the verge.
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
                        // A cross-section across the centreline (the lane's
                        // ends lie on the lap's asphalt) is on the lane's
                        // side, not whichever its centre falls a millimetre
                        // to (which clipped the far verge at one station).
                        let side = if lateral.abs() < ps.half_width { usize::from(p.side > 0.0) } else { usize::from(lateral > 0.0) };
                        near[side] = near[side].min(lateral.abs() - ps.half_width);
                    }
                }
            }
            near
        })
        .collect()
}

/// The pit lane's cross-section nodes, [`PIT_RING`] per station, right
/// outer edge to left: the skirts' outer edges on the terrain, the lane
/// level across at its centreline's height, except near the lap's asphalt
/// where it blends into the lap's banked plane (over [`PIT_BLEND`]).
fn pit_nodes(p: &PitLane, stations: &[Station], terrain: &Terrain) -> Vec<Node> {
    let mut out = Vec::with_capacity(p.stations.len() * PIT_RING);
    for ps in &p.stations {
        let h = ps.half_width;
        for j in 0..PIT_RING {
            let d = match j {
                0 => -(h + PIT_SKIRT),
                j if j == PIT_RING - 1 => h + PIT_SKIRT,
                j => -h + 2.0 * h * (j - 1) as f64 / PIT_STRIPS as f64,
            };
            let mut q = ps.centre + ps.left * d;
            let st = stations[nearest_station(stations, q, Some((ps.lap_index, 40)))];
            let lateral = (q - st.centre).dot(st.left);
            let beyond = lateral.abs() - st.half_width;
            let t = (beyond / PIT_BLEND).clamp(0.0, 1.0);
            let w = t * t * (3.0 - 2.0 * t);
            // The lap's plane there, along its grade too: the node lies up
            // to half a station spacing ahead or behind the station's
            // cross-section (3 cm on Spa's 6 % run down to Eau Rouge).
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

/// How worn the grass beside the track is at `s` [m], 0.35 .. 1: varying
/// smoothly along the lap (some stretches run over more than others).
fn wear_at(s: f64) -> f32 {
    let w = 0.5 + 0.25 * (s * 0.071).sin() + 0.25 * (s * 0.023 + 1.3).sin();
    (0.35 + 0.65 * w.clamp(0.0, 1.0)) as f32
}

/// Strip `j`'s colour at vertex `corner` (0, 1: its edge towards ring
/// node j and j + 1 at the first station; 2, 3 at the next), `s` along
/// the lap at that station: grass worn beside the asphalt (`WORN_COLOR`).
fn vertex_color(j: usize, material: Material, s: f64, corner: usize) -> [f32; 3] {
    let base = strip_color(j, material, s);
    if material != Material::Grass {
        return base;
    }
    // How worn: the narrow strips beside the asphalt (no kerb there) all
    // over; the flat verge at its inner edge (node 2 on the right, the
    // strip's j + 1 side; node 9 on the left, its j side).
    let inner = matches!((j, corner), (1, 1 | 2) | (9, 0 | 3));
    let wear = match j {
        2 | 3 | 7 | 8 => wear_at(s),
        1 | 9 if inner => 0.75 * wear_at(s),
        _ => 0.0,
    };
    std::array::from_fn(|k| base[k] + (WORN_COLOR[k] - base[k]) * wear)
}

/// A kerb's paint at `s` along the lap: its kind's stripes or blocks.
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

/// Run-off per station [right, left] from the track file's zones (see
/// [`RunoffDefinition`]).
fn runoff_stations(zones: &[RunoffDefinition], stations: &[Station], length: f64) -> Result<Vec<[Option<Runoff>; 2]>, String> {
    let mut out = vec![[None; 2]; stations.len()];
    for (k, z) in zones.iter().enumerate() {
        let [shallowest, deepest] = RUNOFF_DEPTH;
        if !((0.0..length).contains(&z.from) && (0.0..length).contains(&z.to) && z.from != z.to) {
            return Err(format!("[[runoff]] {k}: from {} and to {} must differ, each in [0, {length:.0}) m", z.from, z.to));
        }
        if !(shallowest..=deepest).contains(&z.depth) {
            return Err(format!("[[runoff]] {k}: depth {} must be in [{shallowest}, {deepest}] m", z.depth));
        }
        let span = (z.to - z.from).rem_euclid(length);
        for (i, st) in stations.iter().enumerate() {
            let into = (st.s - z.from).rem_euclid(length);
            if into > span {
                continue;
            }
            // Deeper than the grass verge's flat: widening at 45 degrees
            // from its ends, which meet the grass verge at its own depth.
            let end = into.min(span - into);
            let depth = if z.depth <= VERGE_FLAT { z.depth } else { z.depth.min(VERGE_FLAT + end) };
            let x = (end / RUNOFF_END_RAMP).min(1.0);
            let height = x * x * (3.0 - 2.0 * x);
            for &side in z.side.sides() {
                if out[i][side].is_some() {
                    let name = if side == 0 { "right" } else { "left" };
                    return Err(format!("[[runoff]] {k}: overlaps another zone on the {name} at s = {:.0} m", st.s));
                }
                out[i][side] = Some(Runoff { material: z.surface.material(), depth, height });
            }
        }
    }
    Ok(out)
}

/// Barycentric weights of p in the horizontal projection of (a, b, c), or
/// None if p is outside (with a little tolerance for shared edges).
fn barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<[f64; 3]> {
    let (v0x, v0y) = (b.x - a.x, b.y - a.y);
    let (v1x, v1y) = (c.x - a.x, c.y - a.y);
    let (v2x, v2y) = (p.x - a.x, p.y - a.y);
    let den = v0x * v1y - v1x * v0y;
    if den.abs() < 1e-12 {
        return None;
    }
    let v = (v2x * v1y - v1x * v2y) / den;
    let w = (v0x * v2y - v2x * v0y) / den;
    let u = 1.0 - v - w;
    const EPS: f64 = -1e-9;
    (u >= EPS && v >= EPS && w >= EPS).then_some([u, v, w])
}

/// Uniform Catmull-Rom spline between `p1` (t = 0) and `p2` (t = 1).
fn catmull_rom(p0: f64, p1: f64, p2: f64, p3: f64, t: f64) -> f64 {
    let (m1, m2) = (0.5 * (p2 - p0), 0.5 * (p3 - p1));
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * p1 + (t3 - 2.0 * t2 + t) * m1 + (-2.0 * t3 + 3.0 * t2) * p2 + (t3 - t2) * m2
}

/// Smooth height noise in [-1, 1]: three octaves of value noise with
/// wavelengths 6, 2 and 0.7 m.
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

/// Deterministic lattice value in [-1, 1].
fn hash(x: i64, y: i64, seed: u64) -> f64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed.wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^= h >> 33;
    h = h.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    h ^= h >> 33;
    (h >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
}

/// Uniform grid over the track's horizontal extent: each cell lists the
/// triangles whose bounding box touches it (compressed rows).
#[derive(Debug)]
struct Grid {
    min: (f64, f64),
    cell: f64,
    dims: (usize, usize),
    starts: Vec<u32>,
    items: Vec<u32>,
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
        let mut counts = vec![0u32; dims.0 * dims.1 + 1];
        for t in triangles {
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
        for (ti, t) in triangles.iter().enumerate() {
            for c in cells_of(t) {
                items[fill[c] as usize] = ti as u32;
                fill[c] += 1;
            }
        }
        Self { min: lo, cell, dims, starts, items }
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


/// The generic kerbs, for a track file that lists none: per station
/// [right, left], whether a kerb is there.
///
/// Kerbs, apex and exit. A bend is where the curvature (averaged over
/// 6 m) is tighter than kerb_radius one way, carried on (hysteresis)
/// while it stays tighter than twice that radius the same way, so a
/// bend whose curvature dips for a moment is still one bend; bends
/// the same way within KERB_MERGE are joined. The inside gets a kerb
/// through the whole bend (the apex kerb), the outside one from the
/// apex (its tightest point) to KERB_EXIT past its end (the exit
/// kerb, where the car runs out). Both reach far enough that their
/// ramped ends lie outside the bend.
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
    // Grow each core (tighter than kerb_radius) while it stays tighter
    // than twice the radius the same way.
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
    // Runs of one direction: (first, last, direction), first < n.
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
        // Left bend (k > 0): the inside is the left (side 1).
        let inside = usize::from(d > 0);
        for (from, to, side) in [(a - ramp, b + ramp, inside), (apex, b + exit, 1 - inside)] {
            for k in from..=to {
                kerbs[k.rem_euclid(n as isize) as usize][side] = true;
            }
        }
    }
    kerbs
}

/// Kerb kind per station [right, left] from the track file's kerbs (see
/// [`KerbDefinition`]).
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

/// A station's left vector tilted by its bank: across the banked plane.
fn banked_left_of(st: &Station) -> Vec3 {
    st.left * st.bank.cos() + Vec3::Z * st.bank.sin()
}

/// Per station and side ([right, left]), how far the cross-section may
/// reach before it meets the grass of another part of the lap passing
/// beside it [m]: the edge of its own kerb plus half the free grass
/// between the two parts' kerbs. Infinity where no other part is within
/// `reach_both` (one cross-section's full reach) on that side. Parts count
/// as other when they are more than twice that far apart along the lap
/// (`same` for `reach`: the reach without run-off, if less), as in
/// [`Track::close_approaches`]; nearer ones are the same stretch of track
/// round a bend, which the inner limit handles.
fn neighbour_limits(stations: &[Station], ds: f64, kerb_strip: &[[f64; 2]], reach: f64, same: f64) -> Vec<[f64; 2]> {
    let n = stations.len();
    let length = ds * n as f64;
    let span = 2.0 * reach;
    let mut limits = vec![[f64::INFINITY; 2]; n];
    if 2.0 * span >= length {
        return limits;
    }
    // Stations bucketed on a grid of `span` cells: neighbours are in the 3 x 3 block.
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
                    // Only the station straight across: every part passing
                    // within reach has one within a station spacing of the line.
                    if d.dot(forward).abs() > ds {
                        continue;
                    }
                    let lateral = d.dot(a.left);
                    if lateral.abs() > span {
                        continue;
                    }
                    let side = usize::from(lateral > 0.0);
                    // The other part faces this one with whichever side.
                    let (own, other) = (a.half_width + kerb_strip[i][side], b.half_width + kerb_strip[j][0].max(kerb_strip[j][1]));
                    let free = (lateral.abs() - own - other).max(0.0);
                    limits[i][side] = limits[i][side].min(own + 0.5 * free);
                }
            }
        }
    }
    limits
}

/// Zandvoort (the library's only track, APE-314) for tests that change its
/// definition before building it: `edit` runs on the parsed file, then the
/// track is built on its measured ground, or on ground blended from its
/// edges when `edit` drops the `[heightmap]`.
#[cfg(test)]
pub(crate) fn zandvoort_with(edit: impl FnOnce(&mut TrackDefinition)) -> Track {
    try_zandvoort_with(edit).unwrap()
}

/// [`zandvoort_with`], for an edit the build may refuse.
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

    const OVAL: &str = r#"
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
        // 8 m right of the straight: grass, a little lower.
        let g = t.contact(Vec3::new(100.0, -8.0, 0.5));
        assert_eq!(g.properties, Material::Grass.properties());
        assert!((g.point.z + GRASS_DROP).abs() < 1e-9);
        // Far away: terrain.
        let far = t.contact(Vec3::new(5000.0, 5000.0, 0.5));
        assert_eq!(far.point.z, 0.0);
    }

    /// The oval with a cross-section profile at every point (APE-358).
    fn oval_with_profile(row: &str) -> String {
        format!("{OVAL}\nprofile = [{}]\n", [row; 8].join(", "))
    }

    /// A track whose profile is all zero is the plane: the same mesh, node
    /// for node, as without one.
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

    /// With a profile the surface the tires feel follows it across the
    /// asphalt, out over the kerb strip at its edge's slope, and the
    /// layering (asphalt, lines, kerbs, grass) is the plane's.
    #[test]
    fn the_surface_follows_the_profile() {
        // A concave cross-section: both edges 0.2 m up, the centre 0.1 m
        // down, the quarters level with the plane.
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
        // The outer quarter rises 0.08 m per metre: on across the kerb
        // strip, then held.
        let plain = Track::from_toml_str(OVAL).unwrap();
        let rise = |offset: f64| at(offset).point.z - plain.contact(st.centre + st.left * offset + Vec3::Z).point.z;
        assert!((rise(5.5) - (0.2 + 0.08 * 0.5)).abs() < 1e-6, "{}", rise(5.5));
        assert!((rise(-7.0) - (0.2 + 0.08 * t.definition.kerb_width)).abs() < 1e-6, "{}", rise(-7.0));
        // The normal leans with the profile: away from the centre.
        assert!(at(3.75).normal.y < -0.03 && at(-3.75).normal.y > 0.03, "{:?} {:?}", at(3.75).normal, at(-3.75).normal);
        // The racing line's bank and height there.
        assert!((st.bank_at(3.75) - 0.08f64.atan()).abs() < 1e-9 && st.bank_at(0.0).abs() < 1e-9);
        assert!((st.surface_rise(-3.75) - 0.1).abs() < 1e-9);
        // Not one row per point: refused.
        assert!(Track::from_toml_str(&format!("{OVAL}\nprofile = [[0, 0, 0, 0, 0]]\n")).is_err());
    }

    /// The edge lines (0.2 m inside each asphalt edge) and the start/finish
    /// line (the first metre, across the asphalt) are paint, at the track's
    /// line grip; the asphalt between and the kerbs and grass are as before.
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
        // Start/finish line across the track in the first interval only.
        for offset in [-4.5, 0.0, 3.0] {
            assert_eq!(at(0, offset).properties, line, "start line at {offset}");
            assert_eq!(at(1, offset).properties, SurfaceProperties::ASPHALT);
        }
        // Paint keeps the asphalt's height detail; render colours as before
        // (light grey for the lines).
        assert_eq!(Material::Line.roughness_scale(), Material::Asphalt.roughness_scale());
        assert_eq!(strip_color(4, Material::Line, 7.0), [0.6, 0.6, 0.58]);
        assert_eq!(strip_color(5, Material::Asphalt, 7.0), [0.045, 0.045, 0.05]);
        // Grass (APE-193): olive, not emerald (red at least two thirds of
        // green); worn towards dusty soil beside the asphalt, at the flat
        // verge's inner edge only, not at all on the outer verge.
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

    /// The oval with run-off on the bottom straight (s 40 .. 160 m): a
    /// gravel trap 20 m deep on the right, paved run-off 10 m deep on the
    /// left.
    fn oval_with_runoff() -> Track {
        let text = format!(
            "{OVAL}\n[[runoff]]\nsurface = \"gravel\"\nside = \"right\"\nfrom = 40.0\nto = 160.0\ndepth = 20.0\n\
             [[runoff]]\nsurface = \"asphalt\"\nside = \"left\"\nfrom = 40.0\nto = 160.0\ndepth = 10.0\n"
        );
        Track::from_toml_str(&text).unwrap()
    }

    /// A gravel trap and paved run-off replace the flat grass verge out to
    /// their depth, widening from the grass verge's 3 m at 45 degrees from
    /// each end; beyond them the verge slopes to the terrain as before.
    /// Gravel lies lower than the grass, the paved run-off flush with the
    /// asphalt (and takes the kerb's strip where there is no kerb). Track
    /// limits stay at the asphalt's edge.
    #[test]
    fn runoff_zones_replace_the_flat_verge() {
        let (plain, t) = (Track::from_toml_str(OVAL).unwrap(), oval_with_runoff());
        // Points across the track at distance s along it (offset positive
        // left), halfway to the next cross-section.
        let point = |t: &Track, s: f64, offset: f64| {
            let st = t.stations()[t.station_index(s)];
            st.centre + st.left * offset + st.tangent * 0.5 + Vec3::Z * 0.5
        };
        let at = |s: f64, offset: f64| t.contact(point(&t, s, offset));
        let (kerb_end, gravel, paved) = (6.2, Material::Gravel.properties(), Material::RunoffAsphalt.properties());
        // Mid-zone: the full depth.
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
        // 5 m into the zone it has widened to 3 + 5 m.
        assert_eq!(at(45.0, -(kerb_end + 7.5)).properties, gravel);
        assert_eq!(at(45.0, -(kerb_end + 9.5)).properties, Material::Grass.properties());
        let i = t.station_index(45.0);
        assert!((t.runoff_at(i)[0].unwrap().depth - 8.0).abs() < 0.1, "{:?}", t.runoff_at(i));
        // Outside the zones: the grass verge as without them (to a
        // millimetre: the terrain blended from the verge ends, which the
        // outer slope meets, sees the zone's deeper ends).
        for (s, y) in [(20.0, -8.0), (20.0, 8.0), (180.0, -12.0), (300.0, 9.0)] {
            let (a, b) = (at(s, y), plain.contact(point(&plain, s, y)));
            assert!(a.properties == b.properties && (a.point - b.point).length() < 1e-3, "s {s} offset {y}: {a:?} vs {b:?}");
        }
        assert_eq!(t.runoff_at(t.station_index(20.0)), [None, None]);
        // The mesh reaches the run-off's depth plus the verge's slope.
        let outer = t.verge_outer(t.station_index(100.0));
        assert!((outer[0] - (kerb_end + 20.0 + 11.0)).abs() < 1e-6 && (outer[1] - (kerb_end + 10.0 + 11.0)).abs() < 1e-6, "{outer:?}");
        assert_eq!(t.verge_meets_neighbour(t.station_index(100.0)), [false, false]);
        assert_eq!(t.edge_offset_at(t.station_index(100.0)), 5.0);
        // Gravel slows a tire: less grip than grass and a heavy drag; paved
        // run-off is asphalt without rubber. Only the hard ones take marks.
        assert!(gravel.grip < Material::Grass.properties().grip && gravel.rolling_resistance > 5.0 * Material::Grass.properties().rolling_resistance);
        assert!(paved.grip > 0.9 && paved.rolling_resistance == 0.0);
        assert!(!Material::Gravel.takes_marks() && !Material::Grass.takes_marks() && Material::RunoffAsphalt.takes_marks());
        // Drawn in their own colours; the paved run-off kept off the rubber
        // map (its border, which holds none).
        let (vertices, _) = t.track_render_mesh();
        let paved_vertices: Vec<_> = vertices.iter().filter(|v| v.material == Material::RunoffAsphalt).collect();
        assert!(paved_vertices.len() > 400);
        assert!(paved_vertices.iter().all(|v| (v.offset.abs() - t.track_map_half_width()).abs() < 1e-9 && v.color == RUNOFF_ASPHALT_COLOR));
        assert!(vertices.iter().filter(|v| v.material == Material::Gravel).all(|v| v.color == GRAVEL_COLOR));
    }

    /// Zones are checked: inside the lap, from and to apart, a sensible
    /// depth, no two on one side; a zone may run across the line.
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
        // Across the line: from 20 m before it to 30 m after.
        let lap = Track::from_toml_str(OVAL).unwrap().length();
        let t = with(&zone("both", lap - 20.0, 30.0, 6.0)).unwrap();
        for s in [lap - 10.0, 0.0, 25.0] {
            assert!(t.runoff_at(t.station_index(s)).iter().all(|r| r.is_some_and(|r| r.material == Material::Gravel)), "s {s}");
        }
        assert_eq!(t.runoff_at(t.station_index(40.0)), [None, None]);
        assert_eq!(t.runoff_at(t.station_index(lap - 30.0)), [None, None]);
    }

    /// `[surface]` in the track file: line grip and wetness; wet grip by
    /// material along `wet_blend`; `set_wetness` matches the file.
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
        // Water does not change rolling resistance.
        assert_eq!(custom.properties(Material::Grass).rolling_resistance, 0.04);
        // Damp: 75 % of the way to wet.
        let mut damp = Track::from_toml_str(OVAL).unwrap();
        damp.set_wetness(0.5);
        assert!((damp.properties(Material::Asphalt).grip - 0.775).abs() < 1e-12);
        assert!((damp.properties(Material::Line).grip - 0.9 * (1.0 - 0.75 * (1.0 - LINE_WET_RATIO))).abs() < 1e-12);
        let c = damp.contact(Vec3::new(100.0, 0.0, 0.5));
        assert_eq!(c.properties, damp.properties(Material::Asphalt));
        // Monotonic from dry to wet, 0 and 1 at the ends.
        assert_eq!((wet_blend(0.0), wet_blend(1.0), wet_blend(-1.0), wet_blend(2.0)), (0.0, 1.0, 0.0, 1.0));
        assert!((1..=10).all(|k| wet_blend(0.1 * f64::from(k)) > wet_blend(0.1 * f64::from(k - 1))));
        for bad in ["line_grip = 0.0", "line_grip = 2.5", "wetness = 1.5", "wetness = -0.1", "dryness = 1.0"] {
            assert!(Track::from_toml_str(&format!("{OVAL}\n[surface]\n{bad}\n")).is_err(), "{bad}");
        }
    }

    #[test]
    fn bends_get_kerbs() {
        let t = Track::from_toml_str(OVAL).unwrap();
        // Apex of the right-hand end (centre ~ (200..260, 60)): x ~ 260.
        let loc = t.locate(Vec3::new(260.0, 60.0, 0.0), None);
        let st = t.stations()[loc.index];
        let kerb_point = st.centre + st.left * (5.0 + 0.7);
        let c = t.contact(kerb_point + Vec3::Z);
        assert_eq!(c.properties, Material::Kerb.properties());
        assert!(c.point.z > 0.02, "kerb raised: {}", c.point.z);
    }

    /// Apex and exit kerbs: on the oval's left-hand ends the inside (left)
    /// has a kerb through the bend; the outside (right) has none on the way
    /// in, and one from the apex out past the exit; the straights have none.
    #[test]
    fn kerbs_on_the_inside_and_at_the_exit() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let side = |x: f64, y: f64, sign: f64| {
            let st = t.stations()[t.locate(Vec3::new(x, y, 0.0), None).index];
            t.material_at(st.centre + st.left * (sign * (st.half_width + 0.7)))
        };
        // The right-hand end: a circle of ~60 m round (200, 60), entered
        // at the bottom, apex at (260, 60), left at the top.
        let (entry, exit) = ((200.0 + 60.0 * 0.707, 60.0 - 60.0 * 0.707), (200.0 + 60.0 * 0.45, 60.0 + 60.0 * 0.89));
        assert_eq!(side(entry.0, entry.1, 1.0), Material::Kerb, "apex kerb on the inside");
        assert_eq!(side(entry.0, entry.1, -1.0), Material::Grass, "no kerb outside on the way in");
        assert_eq!(side(exit.0, exit.1, 1.0), Material::Kerb);
        assert_eq!(side(exit.0, exit.1, -1.0), Material::Kerb, "exit kerb outside");
        assert_eq!(side(100.0, 0.0, 1.0), Material::Grass);
        assert_eq!(side(100.0, 0.0, -1.0), Material::Grass);
    }

    /// A track file's kerbs (`[[kerb]]`, APE-354) replace the curvature
    /// rule's: on the oval, a flat kerb 2.4 m wide on the left of the
    /// bottom straight (s 60 .. 140 m) and a raised one 0.8 m wide on the
    /// right across the start line; the bends have none. The flat kerb
    /// stands its height without ridges, narrows to `kerb_width` at its
    /// ends and widens the strip (the verge starts beyond it); the raised
    /// one has the ridges.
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
        // The flat kerb: the strip is 2.4 m in its middle, kerb all across.
        let i = t.station_index(100.0);
        assert_eq!(t.kerb_kinds()[i], [None, Some(KerbKind::Flat)]);
        assert!((t.kerb_strip(i)[1] - 2.4).abs() < 1e-9 && (t.kerb_strip(i)[0] - t.definition.kerb_width).abs() < 1e-9, "{:?}", t.kerb_strip(i));
        for offset in [5.3, 6.5, 7.2] {
            let c = t.contact(at(100.3, offset));
            assert_eq!(c.properties, Material::Kerb.properties(), "{offset}");
            assert!((c.point.z - FLAT_KERB_HEIGHT).abs() < 2e-3, "flat kerb at {offset}: {}", c.point.z);
        }
        assert_eq!(t.material_at(at(100.3, 7.6)), Material::Grass, "the verge beyond it");
        // Its ends narrow to kerb_width (1.2 m by default).
        assert!((t.kerb_strip(t.station_index(60.0))[1] - t.definition.kerb_width).abs() < 1e-9);
        // The raised kerb across the line: ridges (heights vary along it).
        let st = t.stations()[t.station_index(length - 10.0)];
        let zs: Vec<f64> = (0..8).map(|k| t.contact(st.centre + st.tangent * (0.1 * f64::from(k)) - st.left * 5.4 + Vec3::Z).point.z).collect();
        assert!(zs.iter().all(|&z| z > 0.02), "{zs:?}");
        assert!(zs.iter().fold(0.0f64, |a, &z| a.max(z)) - zs.iter().fold(1.0f64, |a, &z| a.min(z)) > 0.003, "ridges {zs:?}");
        assert_eq!(t.kerb_kinds()[t.station_index(10.0)][0], Some(KerbKind::Raised));
        // None in the bends, where the curvature rule put them.
        let rule = Track::from_toml_str(OVAL).unwrap();
        let bend = t.station_index(330.0);
        assert!(rule.kerbs()[bend].iter().any(|&k| k) && t.kerbs()[bend] == [false, false]);
        // Kerbs out of range, or overlapping on one side, are refused.
        for bad in ["side = \"right\"\nfrom = 60.0\nto = 140.0\nwidth = 5.0", "side = \"both\"\nfrom = 120.0\nto = 150.0", "side = \"right\"\nfrom = 60.0\nto = 1e4"] {
            let text = format!("{OVAL}\n[[kerb]]\nside = \"left\"\nfrom = 60.0\nto = 140.0\n[[kerb]]\n{bad}\n");
            assert!(matches!(Track::from_toml_str(&text), Err(TrackError::Invalid(_))), "{bad}");
        }
    }

    /// Two parts of the lap side by side (the waist of a figure-of-eight
    /// that does not cross: the straights 12 m apart, the upper one 0.4 m
    /// higher), as at Cadwell Park. Each part's verge stops halfway across
    /// the grass between the kerbs, so neither covers the other's asphalt.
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
        // Between the kerbs (at 5 and 7 m from the lower centreline) the grass
        // belongs to the nearer part: low below the midline, high above it.
        let low = t.contact(Vec3::new(100.0, 5.6, 1.0)).point.z;
        let high = t.contact(Vec3::new(100.0, 6.4, 1.0)).point.z;
        assert!(low < 0.1 && high > 0.25, "grass {low:.3} / {high:.3} m either side of the midline");
        // Parts far apart are untouched: the oval is the same as before.
        let oval = Track::from_toml_str(OVAL).unwrap();
        assert!(neighbour_limits(oval.stations(), oval.length() / oval.stations().len() as f64, &vec![[1.0; 2]; oval.stations().len()], 20.0, 20.0).iter().all(|l| l[0].is_infinite() && l[1].is_infinite()));
    }

    #[test]
    fn locate_and_start_position() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let st = t.stations()[50];
        let loc = t.locate(st.centre + st.left * 2.0 + st.tangent * 0.3, None);
        assert!((loc.s - st.s - 0.3).abs() < 0.01 && (loc.offset - 2.0).abs() < 0.01, "{loc:?}");
        // Wrapping just before the line.
        let last = t.stations()[t.stations().len() - 1];
        assert!(t.locate(last.centre, Some(0)).s > t.length() - 2.0);
        let (x, y, yaw) = t.start_position();
        let loc = t.locate(Vec3::new(x, y, 0.0), None);
        assert!((loc.s - (t.length() - 15.0)).abs() < 1.0 && loc.offset.abs() < 0.01, "{loc:?}");
        let tangent = t.stations()[loc.index].tangent;
        assert!((yaw - tangent.y.atan2(tangent.x)).abs() < 1e-9);
    }

    /// A point moving smoothly 4 m either side of the centreline, through
    /// the oval's bends, has a smooth lap distance and offset (APE-376):
    /// in the nearest station's frame alone they jumped where it changed,
    /// 12 times the 1 cm step on the outside of the bend.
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
            // 1 cm a step on the centreline: a little more outside a bend,
            // a little less inside, never a jump.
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
        // Start 30 m before the line, drive 2 laps along the centreline.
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
    fn too_tight_bend_is_rejected() {
        let tight = r#"
            name = "hairpin"
            width = 12.0
            points = [[0, 0, 0], [100, 0, 0], [104, 4, 0], [100, 8, 0], [0, 8, 0], [-4, 4, 0]]
        "#;
        assert!(matches!(Track::from_toml_str(tight), Err(TrackError::Invalid(_))));
    }

    /// The renderer culls back faces: every triangle must run counter-
    /// clockwise seen from the side its normal points to, and point up.
    #[test]
    fn render_mesh_triangles_wind_counter_clockwise_from_above() {
        for t in [Track::from_toml_str(OVAL).unwrap(), Track::load(&data(), "tracks/zandvoort.toml").unwrap()] {
            let (v, idx) = t.render_mesh();
            let mut checked = 0;
            for tri in idx.chunks(3) {
                let [a, b, c] = [0, 1, 2].map(|k| v[tri[k] as usize]);
                let n = (b.position - a.position).cross(c.position - a.position);
                if n.length() < 1e-9 {
                    continue; // degenerate sliver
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

    /// Render vertices carry their track coordinates: the distance along
    /// matches the nearest station's, running up to the lap length on the
    /// last cross-section, and the offset puts the asphalt edges at the
    /// half width. (Not the pit lane's or the paved run-off's: those are
    /// kept off the rubber map.)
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
        // The asphalt strip's edges sit at the half width either side.
        let half = t.stations()[0].half_width;
        let asphalt: Vec<_> = v.iter().filter(|w| w.material == Material::Line && w.s < 1e-9).collect();
        assert!(asphalt.iter().any(|w| (w.offset - half).abs() < 0.2) && asphalt.iter().any(|w| (w.offset + half).abs() < 0.2), "{half}");
    }

    /// The rendered surface's height is the flat facet's, within the
    /// roughness of what the tires feel.
    #[test]
    fn render_surface_follows_the_render_mesh() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        // (Station 0 is the painted start/finish line.)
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
        // Asphalt and kerbs of different parts of the lap never meet...
        let asphalt = t.close_approaches(2.0 * reach + 4.0);
        assert!(asphalt.is_empty(), "track overlaps itself: {asphalt:?}");
        // ...and neither do verges (that would layer grass over grass).
        let verges = t.close_approaches(2.0 * (reach + def.verge_width));
        assert!(verges.is_empty(), "verges overlap: {verges:?}");
        // Every centreline point is on asphalt (station 0 is the painted
        // start/finish line).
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

    /// A width per point: the edges (and so the track limits, the edge
    /// lines and the kerbs) follow it, interpolated along the spline.
    #[test]
    fn per_point_width_sets_the_edges() {
        let text = OVAL.replace(
            "points = [[0, 0, 0], [100, 0, 0], [200, 0, 0],",
            "points = [[0, 0, 0, 0, 8], [100, 0, 0, 0, 8], [200, 0, 0, 0, 14],",
        );
        let t = Track::from_toml_str(&text).unwrap();
        // (The spline overshoots a little next to the sudden step.)
        let (narrow, wide) = t.edge_offset_range();
        assert!((3.5..=4.0 + 1e-9).contains(&narrow) && (7.0 - 1e-9..7.5).contains(&wide), "{narrow} {wide}");
        let at = |x: f64| t.locate(Vec3::new(x, 0.0, 0.0), None);
        // Points without a width take the track's (10 m).
        assert!((t.edge_offset_at(t.locate(Vec3::new(100.0, 120.0, 0.0), None).index) - 5.0).abs() < 0.05);
        assert!((t.edge_offset_at(at(100.0).index) - 4.0).abs() < 0.05);
        assert!((t.edge_offset_at(at(200.0).index) - 7.0).abs() < 0.05);
        // Between, the spline blends the widths.
        let mid = t.edge_offset_at(at(150.0).index);
        assert!(mid > 4.2 && mid < 6.8, "{mid}");
        // 5 m right of the centreline: grass where 8 m wide, asphalt where 14.
        assert_eq!(t.material_at(Vec3::new(100.0, -5.0, 0.0)), Material::Grass);
        assert_eq!(t.material_at(Vec3::new(200.0, -5.0, 0.0)), Material::Asphalt);
        // The edge line is the outer 0.2 m of each station's own width.
        let st = t.stations()[at(200.0).index];
        assert_eq!(t.material_at(st.centre - st.left * (st.half_width - 0.1)), Material::Line);
        assert_eq!(t.material_at(st.centre - st.left * (st.half_width - 0.3)), Material::Asphalt);
        // A width must leave room for the edge lines.
        assert!(Track::from_toml_str(&OVAL.replace("[0, 0, 0],", "[0, 0, 0, 0, 0.3],")).is_err());
    }

    fn heightmap_def(cols: usize, rows: usize) -> HeightmapDefinition {
        HeightmapDefinition { file: "test.height".into(), origin: [-100.0, -50.0], cell: 2.0, cols, rows, scale: 0.01 }
    }

    /// Measured ground: a heightmap with a 1 m (100 cm) plateau inside a
    /// zero border is the terrain off the track; a bad file is refused, and
    /// so is a `[heightmap]` without its file.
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
        // The oval's infield, clear of its verges.
        let ground = t.contact(Vec3::new(100.0, 60.0, 5.0));
        assert_eq!(ground.properties, Material::Grass.properties());
        assert!((ground.point.z - 1.0).abs() < 1e-9, "{ground:?}");
        // The verge's outer edge sits on the measured ground.
        assert!(t.verge_edge_step() < 0.05, "{}", t.verge_edge_step());
        assert!(Terrain::from_heightmap(&heightmap_def(cols, rows), &bytes[2..]).unwrap_err().contains("bytes"));
        let mut raised = bytes.clone();
        raised[0] = 1;
        assert!(Terrain::from_heightmap(&heightmap_def(cols, rows), &raised).unwrap_err().contains("border"));
    }

    /// The imported Zandvoort circuit (tools/track-import, APE-313): its
    /// heightmap loads, the lap is about the real 4.259 km, the asphalt
    /// never meets another part of the lap, the centreline is asphalt at
    /// its own height, the measured elevation change is ~8.6 m (3.5 m on
    /// the back straight, 12 m in the dunes over Hunserug and Scheivlak)
    /// and the ground is on or above the z = 0 plane.
    #[test]
    fn zandvoort_is_sound() {
        let t = Track::load(&data(), "tracks/zandvoort.toml").expect("track loads");
        assert!((t.length() - 4259.0).abs() < 25.0, "{} m", t.length());
        let (narrow, wide) = t.edge_offset_range();
        // Widths from the aerial photo (APE-316): 9.6 .. 14.6 m.
        assert!(narrow > 4.5 && wide < 7.5, "{narrow} .. {wide}");
        let crossings = t.close_approaches(2.0 * (wide + t.definition.kerb_width) + 4.0);
        assert!(crossings.is_empty(), "track overlaps itself: {crossings:?}");
        // (Station 0 is the painted start/finish line.)
        for st in t.stations().iter().skip(3).step_by(7) {
            let c = t.contact(st.centre + Vec3::Z * 0.3);
            assert_eq!(c.properties, Material::Asphalt.properties(), "s = {}", st.s);
            let z = st.centre.z + st.profile_height(0.0);
            assert!((c.point.z - z).abs() < 0.02, "s = {}: {} vs {z}", st.s, c.point.z);
        }
        let (lo, hi) = t.stations().iter().fold((f64::MAX, f64::MIN), |(lo, hi), s| (lo.min(s.centre.z), hi.max(s.centre.z)));
        assert!((hi - lo - 8.6).abs() < 1.0, "elevation {lo:.1} .. {hi:.1} m");
        assert!(t.terrain().range().0 >= 0.0);
        // The dunes are rough: the verge's edge, straight between the
        // cross-sections 1 m apart, is up to 7 cm off the measured ground
        // halfway (Brands Hatch's Kent hillside: 5 cm); 12 cm round the
        // outside of Hugenholtz, where the paved apron (APE-356) takes the
        // edge out to the embankment and the cross-sections 1.5-1.8 m apart.
        assert!(t.verge_edge_step() < 0.13, "{}", t.verge_edge_step());
    }
}

#[cfg(test)]
mod continuity_tests {
    use super::*;

    /// Walking a wheel's line over the bundled track (hills, banking, the
    /// hairpin), the contact normal never jumps: facet edges would kick the
    /// suspension (see the vertex-normal comment in `Track::build`).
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
        // Per 5 cm step; facet normals jumped by up to 0.012 rad.
        assert!(worst < 0.002, "normal jumped {worst:.4} rad");
    }

    /// The same walk for the surface height (roughness off): its slope along
    /// the line must not kink at facet edges, which rings the wheel-hop mode.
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
        // Per 5 cm step; the flat facets kinked by up to 0.013.
        assert!(worst < 0.002, "slope kinked by {worst:.4}");
    }
}

#[cfg(test)]
mod terrain_tests {
    use super::*;

    /// Zandvoort's lap on ground blended from its edges (`terrain`) or on
    /// the old flat z = 0 ground: without its measured heightmap, which is
    /// what a track without one gets.
    fn zandvoort(terrain: bool) -> Track {
        zandvoort_with(|def| {
            def.roughness = 0.0;
            def.terrain = terrain;
            def.heightmap = None;
            // The verges and terrain of the lap alone.
            def.pit_lane = None;
        })
    }

    /// The terrain only moves the outer verge edge: asphalt and kerbs are
    /// bit-identical and the flat grass keeps its heights. Only the flat
    /// grass's interpolated normal changes: the vertex normal at the verge
    /// crease averaged in the steep verge, so on the old flat ground the
    /// normal on the (level) grass leaned toward the embankment.
    #[test]
    fn track_surface_is_unchanged() {
        let (flat, terrain) = (zandvoort(false), zandvoort(true));
        let n = flat.stations().len();
        let mut checked = 0;
        // Lean of the flat grass's contact normal from its facet's normal.
        let mut lean = [0.0f64; 2];
        for (i, st) in flat.stations().iter().enumerate().step_by(3) {
            let next = flat.stations()[(i + 1) % n];
            // Zandvoort's width changes along the lap: the kerbs end, and the
            // flat grass (VERGE_FLAT wide) starts, at each station's own.
            let (narrow, wide) = (st.half_width.min(next.half_width), st.half_width.max(next.half_width));
            // Across a bank (Arie Luyendyk's 17 deg) the kerb and the flat
            // grass end nearer the centreline seen from above.
            let level = st.bank.abs().max(next.bank.abs()).cos();
            // The kerb strip's width on each side (a measured kerb's, or
            // kerb_width), narrowest and widest of the two stations.
            let strip = |side: usize, f: fn(f64, f64) -> f64| f(flat.kerb_strip(i)[side], flat.kerb_strip((i + 1) % n)[side]);
            for along in [0.0, 0.37, 0.81] {
                let centre = st.centre + (next.centre - st.centre) * along;
                let left = (st.left + (next.left - st.left) * along).try_normalize().unwrap();
                for k in -60..=60 {
                    let offset = 0.2 * f64::from(k); // out to the flat grass's end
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
                    // (The kerb's outer edge runs straight between the
                    // stations' nodes: 15 cm in from it to be on the kerb.)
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
        // What remains is the crease where banked grass meets a verge
        // leaning the other way: up to 13 deg on Zandvoort, whose banks
        // are steep (Hugenholtz 10 deg, Arie Luyendyk 17 deg).
        assert!(before > 10.0 && after < 15.0, "{before:.1} {after:.1}");
    }

    /// [`Track::verge_slope`], but not where the verge meets another part
    /// of the lap's either (Zandvoort's Hans Ernst chicane, s ~3020-3060
    /// m: its two legs' verges meet, the ground between them blended from
    /// both, and a barrier stands there), nor where a bend's inner limit
    /// cuts it off with no slope left (the Hans Ernst gravel trap, APE-356,
    /// reaches round the chicane's left-hander to its inner limit).
    fn verge_slope_clear_of_neighbours(t: &Track) -> VergeSlope {
        let n = t.stations.len();
        let mut all = Vec::with_capacity(2 * n);
        let mut worst = VergeSlope { max: 0.0, s: 0.0, side: 1.0, p95: 0.0 };
        for i in 0..n {
            for (k, (side, inner, outer)) in [(-1.0, 1, 0), (1.0, t.ring - 2, t.ring - 1)].into_iter().enumerate() {
                if t.pit_clipped[i][k] || t.verge_meets_neighbour(i)[k] {
                    continue;
                }
                let (a, b) = (t.nodes[i * t.ring + inner].position, t.nodes[i * t.ring + outer].position);
                let across = Vec3::new(b.x - a.x, b.y - a.y, 0.0).length();
                if across < 0.05 {
                    continue;
                }
                let slope = (b.z - a.z).abs().atan2(across);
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
        // Blended from the ends of the flat grass, the ground leans as the
        // lap does across it: steepest (15 deg) beside the Hans Ernst
        // hairpin, where its legs run close; most verges under 4 deg. Off
        // the track it is steepest (13 deg) on the slope between the lap
        // over the dunes (12 m up, s ~1460 m) and the leg 50 m south of it
        // (5.4 m), whose gravel trap (APE-356) reaches 27 m towards it, level.
        assert!(after.max.to_degrees() < 16.0 && after.p95.to_degrees() < 4.0);
        assert!(steepest.to_degrees() < 13.5);
        assert!(lo > -0.1 && hi < 12.5, "{lo} {hi}");
    }

    /// Walking straight out from the flat grass across the verge and onto
    /// the terrain, halfway between cross-sections (where the verge's and
    /// the terrain's interpolations differ most), the ground never steps.
    #[test]
    fn verge_meets_terrain_continuously() {
        let t = zandvoort(true);
        // (Up to 3 mm beyond the Hans Ernst gravel trap, 25 m out, where the
        // cross-sections fan out round the bend.)
        assert!(t.verge_edge_step() < 0.004, "step {} mm", 1e3 * t.verge_edge_step());
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for i in (0..n).step_by(5) {
            let (a, b) = (st[i], st[(i + 1) % n]);
            let centre = (a.centre + b.centre) * 0.5;
            let left = (a.left + b.left).try_normalize().unwrap();
            for (j, side) in [-1.0, 1.0].into_iter().enumerate() {
                // Not where the verge meets another part of the lap's (see
                // `verge_slope_clear_of_neighbours`).
                if t.verge_meets_neighbour(i)[j] || t.verge_meets_neighbour((i + 1) % n)[j] {
                    continue;
                }
                // From the end of the flat grass: each station's width and
                // kerb strip on.
                let start = (a.half_width + t.kerb_strip(i)[j]).max(b.half_width + t.kerb_strip((i + 1) % n)[j]) + VERGE_FLAT;
                let mut prev: Option<f64> = None;
                for k in 0..1000 {
                    let d = start + 0.02 * f64::from(k); // 20 m out
                    let z = t.contact(centre + left * (side * d) + Vec3::Z * 50.0).point.z;
                    if let Some(z0) = prev {
                        worst = worst.max((z - z0).abs());
                    }
                    prev = Some(z);
                }
            }
        }
        // Per 2 cm: no more than the steepest terrain round the lap rises
        // (11 deg, 3.8 mm), with half a millimetre to spare.
        let most = 0.02 * t.terrain_max_slope().0.tan() + 0.0005;
        assert!(worst < most, "height jumped {:.2} mm in 2 cm (at most {:.2})", 1e3 * worst, 1e3 * most);
    }

    /// Off the mesh, contact comes from the terrain: its normal matches the
    /// height's slope, and far away it is still the z = 0 plane.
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

    /// The renderer's terrain stays under the road everywhere it overlaps.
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

    /// Zandvoort's pit lane is asphalt from its entry on the lap to its
    /// exit, and its surface has no step anywhere along its centreline
    /// (where it leaves the lap and where it joins it again too).
    #[test]
    fn pit_lane_is_drivable_from_entry_to_exit() {
        let track = zandvoort();
        let pit = track.pit_lane().expect("Zandvoort has a pit lane");
        // From the last corner along the start straight and round the
        // inside of Tarzan: on its right.
        assert_eq!(pit.side(), -1.0, "on the straight's right");
        assert!((720.0..780.0).contains(&pit.length()), "length {:.0} m", pit.length());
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

    /// Beside the lane the verge stops short of it, with ground for the
    /// pit wall between; where the lane joins the lap there is no kerb and
    /// no wall.
    #[test]
    fn verge_stops_at_the_pit_wall() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        // On the start straight, 40 m past the line: the lane runs beside
        // it on the right, its near edge 8.0 m from the centreline.
        let i = 40;
        let k = pit.stations().iter().position(|p| p.lap_index == i).unwrap();
        let near = pit.near_edge(k);
        assert!((near - 8.0).abs() < 0.1, "the lane's near edge {near:.2} m out");
        let outer = track.verge_outer(i)[0];
        let wall = track.pit_wall_offset(i)[0].expect("a pit wall beside the lane");
        assert!((outer - (near - PIT_WALL_ROOM)).abs() < 0.05, "verge ends {outer:.2} m out");
        assert!((wall - (near - PIT_SKIRT)).abs() < 0.05, "wall at {wall:.2} m, on the lane's skirt's edge");
        assert!(!track.verge_meets_neighbour(i)[0], "the pit lane is not another part of the lap");
        assert_eq!(track.pit_wall_offset(i)[1], None, "no pit wall on the left");
        // Where the lane leaves the lap before the line and joins it again
        // after Tarzan.
        let ends = [pit.stations()[0], pit.stations()[pit.stations().len() - 1]];
        for e in ends {
            let (x, y) = (e.centre.x, e.centre.y);
            let j = e.lap_index;
            assert_eq!(track.pit_wall_offset(j)[0], None, "no wall where the lane joins at ({x:.0}, {y:.0})");
            assert!(!track.kerbs()[j][0], "no kerb where the lane joins at ({x:.0}, {y:.0})");
        }
        // The lap's own asphalt wins where the lane lies on it.
        let p = Vec3::new(ends[0].centre.x, ends[0].centre.y, ends[0].centre.z + 1.0);
        assert_eq!(track.material_at(p), Material::Asphalt);
    }

    /// Where the lane joins the lap (APE-347) the verge on its side narrows
    /// to it gradually, and the far side is left whole: no one-station jump
    /// in the verge's reach, no notch. Its outer edge stays near the lap's
    /// height rather than dropping into the tunnel cutting under the pit
    /// entry.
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
                // The taper, and at the clip's edge the narrower strip a
                // clipped station may keep (0.11 m more at the entry); the
                // reach jumped 8.5 m there before.
                assert!((a[side] - b[side]).abs() <= PIT_VERGE_TAPER + 0.2, "verge's reach {:.2} -> {:.2} m at s = {:.0}", a[side], b[side], track.stations()[i].s);
                assert!(track.pit_near[i][1 - side].is_infinite(), "the lane counted on the far side at s = {:.0}", track.stations()[i].s);
                let ring = track.ring;
                let outer = track.nodes[i * ring + if side == 0 { 0 } else { ring - 1 }].position.z;
                let flat_end = track.nodes[i * ring + if side == 0 { 1 } else { ring - 2 }].position.z;
                assert!(outer > flat_end - 1.0, "verge's outer edge {:.2} m below its flat at s = {:.0}", flat_end - outer, track.stations()[i].s);
            }
        }
    }

    /// Crossing from the lap onto the lane where it leaves, the surface is
    /// asphalt all the way, without a step.
    #[test]
    fn no_step_from_the_lap_onto_the_lane() {
        let track = zandvoort();
        let pit = track.pit_lane().unwrap();
        // Across the nearest lane cross-section, inside its edges.
        let on_lane = |p: Vec3| {
            let ps = pit.stations().iter().min_by(|a, b| (p.x - a.centre.x).hypot(p.y - a.centre.y).total_cmp(&(p.x - b.centre.x).hypot(p.y - b.centre.y))).unwrap();
            ((p.x - ps.centre.x) * ps.left.x + (p.y - ps.centre.y) * ps.left.y).abs() < ps.half_width - 0.2
        };
        // Out from the centreline towards the lane (right at Zandvoort).
        let (side, out) = (usize::from(pit.side() > 0.0), pit.side());
        let mut walked = 0;
        for (i, st) in track.stations().iter().enumerate() {
            // Where the lane lies across the lap's edge.
            if track.pit_near[i][side] > st.half_width - 0.5 {
                continue;
            }
            // A step is a change in the rise from one 0.1 m to the next:
            // the lane leaves the lap in Tarzan, banked 7 deg, where the
            // surface rises 1.2 cm per 0.1 m.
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

    /// The pit lane's points must start and end on the lap's asphalt.
    #[test]
    fn pit_lane_ends_must_be_on_the_lap() {
        // Zandvoort's lane leaves the lap at (-117.1, -274.9): 40 m west of
        // that is in the dunes beside the straight.
        let err = try_zandvoort_with(|def| def.pit_lane.as_mut().unwrap().points[0] = vec![-157.1, -274.9, 6.8, 11.5]).unwrap_err().to_string();
        assert!(err.contains("entry"), "{err}");
    }
}

#[cfg(test)]
mod library_pit_tests {
    use super::*;

    /// Every library track has a pit lane, and it can be driven down:
    /// asphalt under its centreline from the entry to the exit, with no
    /// step a wheel would feel, and a pit wall beside it somewhere.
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
            // A quarter metre apart: under 3 cm (grades to 12 %, roughness).
            assert!(worst < 0.03, "{}: the pit lane steps {worst:.3} m", t.id);
            let walled = (0..track.stations().len()).filter(|&i| track.pit_wall_offset(i).iter().any(Option::is_some)).count();
            assert!(walled as f64 > 0.25 * pit.length(), "{}: pit wall beside {walled} stations of a {:.0} m lane", t.id, pit.length());
        }
    }
}

#[cfg(test)]
mod height_tests {
    use super::*;

    /// The height-only query (APE-391) is the contact's height bit for bit
    /// everywhere a tire can be: across the lap from verge to verge (kerbs
    /// and their ridges, lines, grass, the terrain past the mesh), on the
    /// pit lane, and from above and below the surface.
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
}
