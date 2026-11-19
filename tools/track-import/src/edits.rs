//! Hand edits on top of a recipe's measurements (APE-413): what the track
//! editor (`track-editor`) or an agent fixes by hand where the measurement
//! is wrong, kept beside the recipe so every rebuild applies them again.
//!
//! The file is `data/tracks/edits/<recipe stem>.edits.toml` (see
//! [`path_for`]); a build without one is unchanged. Every position is on
//! the recipe's source grid (easting, northing [m]: RD New for Zandvoort,
//! the National Grid in England, UTM elsewhere), not in the track frame:
//! the track frame's origin is the start line, which moves when the
//! centreline or the start moves, while the grid stays put. Stretches of
//! the lap are given by two grid points (`from`, `to`) in driving order
//! (`to` before `from` runs across the start line), each taken to the leg
//! of the built lap it lies beside on the edit's side, the two ends a
//! plausible stretch apart (`apply::stretch_s`: in a hairpin the nearest
//! centreline may be the other leg's).
//!
//! Every edit has an `id` (unique in the file, short: notes and reports name
//! it), an optional `note` (why), and `enabled` (default true; false keeps
//! it in the file but leaves it out of the build, to compare).
//!
//! ```toml
//! [start]                       # the start/finish line: the station nearest this
//! at = [97408.9, 489403.0]
//!
//! [[centreline]]                # replaces the outline between the points nearest
//! id = "c1"                     # its first and last points with this polyline
//! points = [[97500.0, 489600.0], [97520.0, 489640.0], [97530.0, 489700.0]]
//!
//! [[edge]]                      # the asphalt edge on `side` runs along this polyline:
//! id = "e1"                     # it replaces what the photo or grass gave at every
//! side = "left"                 # station whose cross-section meets it
//! points = [[97410.0, 489420.0], [97425.0, 489455.0]]
//! note = "the photo search stops at the grass behind the wall (APE-411)"
//!
//! [[kerb]]                      # set: replaces the kerbs on `side` that overlap the
//! id = "k1"                     # stretch with this one; delete: removes them
//! action = "set"
//! side = "right"
//! from = [97500.0, 489600.0]    # just beyond the edge on `side`: each end goes to
//! to = [97520.0, 489640.0]      # the leg of the lap it is beside (apply::stretch_s)
//! width = 1.4                   # set only (default: the track's kerb_width)
//! kind = "raised"               # set only: raised | flat
//! replace = "whole"             # overlapping (default): what overlaps is trimmed
//!                               # 1 m clear; whole: removed entirely
//!
//! [[runoff]]                    # as kerbs; set needs surface and depth
//! id = "r1"
//! action = "set"
//! side = "left"
//! from = [97500.0, 489600.0]
//! to = [97520.0, 489640.0]
//! surface = "gravel"            # gravel | asphalt
//! depth = 25.0
//!
//! [[barrier]]                   # add: a barrier along `points`; delete: every
//! id = "b1"                     # barrier passing within 2 m of `points[0]`
//! action = "add"
//! kind = "tyre_wall"            # guard_rail | tyre_wall | wall | pit_wall | catch_fence | fence
//! points = [[97500.0, 489600.0], [97520.0, 489640.0]]
//!
//! [[stand]]                     # as the recipe's [[stand]] (stands::Def)
//! id = "s1"
//! name = "Tarzan, outside"
//! kind = "open"                 # open | block
//! height = 8.0
//! corners = [[97500.0, 489600.0], [97520.0, 489600.0], [97520.0, 489620.0], [97500.0, 489620.0]]
//!
//! [pit_lane]                    # the pit lane's width, and/or its centreline in
//! width = 11.5                  # place of OpenStreetMap's (entry to exit)
//! points = [[97500.0, 489600.0], [97520.0, 489640.0]]
//!
//! [[corner]]                    # a corner's name over a stretch (from, to on or by
//! name = "Tarzanbocht"          # the centreline, in driving order): the editor's
//! from = [97500.0, 489600.0]    # names ahead of OpenStreetMap's; no effect on the
//! to = [97520.0, 489640.0]      # build but its report. No id.
//!
//! [[elevation]]                 # the road's height or bank along the lap (APE-424,
//! id = "z1"                     # crate::elevation): points [E, N, value] on the
//! what = "height"               # centreline in driving order; height [m] or bank
//! mode = "set"                  # [deg, left edge up +]; set: the value there (a
//! blend = 30.0                  # height in the terrain's own datum), shift: added
//! verge = 25.0                  # to the measured; blend: the fade beyond the end
//! source = "circuit plan"       # points [m]; verge (default 25): how far beyond the
//! points = [                    # banked verge the ground follows [m]; source:
//!     [97500.0, 489600.0, 12.400],  # where the numbers came from
//!     [97620.0, 489700.0, 14.100],
//! ]
//! ```

use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// A point on the source grid: easting, northing [m].
pub type GridPoint = [f64; 2];

/// The edits file for a recipe: `data/tracks/edits/<stem>.edits.toml`,
/// where the recipe is `data/tracks/import/<stem>.toml`.
pub fn path_for(recipe_path: &Path) -> PathBuf {
    let stem = recipe_path.file_stem().and_then(|s| s.to_str()).unwrap_or("track");
    let import_dir = recipe_path.parent().unwrap_or(Path::new("."));
    let tracks_dir = import_dir.parent().unwrap_or(Path::new("."));
    tracks_dir.join("edits").join(format!("{stem}.edits.toml"))
}

/// All the edits for one recipe.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Edits {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<StartEdit>,
    #[serde(default, rename = "centreline")]
    pub centrelines: Vec<LineEdit>,
    #[serde(default, rename = "edge")]
    pub edges: Vec<EdgeEdit>,
    #[serde(default, rename = "kerb")]
    pub kerbs: Vec<KerbEdit>,
    #[serde(default)]
    pub runoff: Vec<RunoffEdit>,
    #[serde(default, rename = "barrier")]
    pub barriers: Vec<BarrierEdit>,
    #[serde(default, rename = "stand")]
    pub stands: Vec<StandEdit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pit_lane: Option<PitEdit>,
    #[serde(default, rename = "corner", skip_serializing_if = "Vec::is_empty")]
    pub corners: Vec<CornerName>,
    #[serde(default, rename = "elevation")]
    pub elevations: Vec<ElevationEdit>,
}

fn yes() -> bool {
    true
}

/// Which side of the lap, in the direction of travel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    Left,
    Right,
    Both,
}

impl Side {
    pub fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
            Self::Both => "both",
        }
    }
}

/// Set (replace what overlaps with this) or delete (remove what overlaps).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    Set,
    Delete,
}

/// What a kerb or run-off edit does to the kerbs or zones on its side that
/// overlap its stretch (before a set puts its own in).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Replace {
    /// Trimmed to 1 m clear of the stretch; what is left either side stays.
    #[default]
    Overlapping,
    /// Removed entirely, however far they reach beyond the stretch.
    Whole,
}

impl Replace {
    pub fn name(self) -> &'static str {
        match self {
            Self::Overlapping => "overlapping",
            Self::Whole => "whole",
        }
    }
}

/// Add a barrier, or delete the ones near a point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BarrierAction {
    Add,
    Delete,
}

/// The start/finish line: the station nearest `at`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StartEdit {
    pub at: GridPoint,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// A stretch of centreline drawn by hand, in driving order.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LineEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub points: Vec<GridPoint>,
}

/// An asphalt edge drawn by hand on one side (left or right).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub side: Side,
    pub points: Vec<GridPoint>,
}

/// A kerb set or deleted over a stretch.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KerbEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub action: Action,
    pub side: Side,
    pub from: GridPoint,
    pub to: GridPoint,
    /// Beyond the asphalt edge [m] (set; default the track's kerb_width).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    /// `raised` or `flat` (set; default raised).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    /// What becomes of the kerbs it overlaps (default: trimmed).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replace: Option<Replace>,
}

/// A run-off zone set or deleted over a stretch.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunoffEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub action: Action,
    pub side: Side,
    pub from: GridPoint,
    pub to: GridPoint,
    /// `gravel` or `asphalt` (set).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<String>,
    /// Beyond the kerb's outer edge [m] (set), 1 .. 200.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth: Option<f64>,
    /// What becomes of the zones it overlaps (default: trimmed).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub replace: Option<Replace>,
}

/// A barrier added along a polyline, or the barriers near a point deleted.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BarrierEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub action: BarrierAction,
    /// `apex_track::scenery::BarrierKind` in snake_case (add).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    pub points: Vec<GridPoint>,
}

/// A grandstand or building traced by hand (as the recipe's `[[stand]]`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StandEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub name: String,
    /// `open` (seats) or `block` (a building); default open.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub roof: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height: Option<f64>,
    pub corners: Vec<GridPoint>,
}

/// A corner's name over a stretch of the lap: `from` and `to` go to the
/// lap as a kerb's do (on or beside the centreline, in driving order).
/// Read by the track editor (ahead of OpenStreetMap's names) and listed in
/// the build's report; the track itself is not changed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CornerName {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub from: GridPoint,
    pub to: GridPoint,
}

/// Height or bank (`crate::elevation::What`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ElevationWhat {
    Height,
    Bank,
}

/// The value is the profile's there, or added to the measured
/// (`crate::elevation::Mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ElevationMode {
    Set,
    Shift,
}

fn default_blend() -> f64 {
    crate::elevation::DEFAULT_BLEND
}

/// The road's height or bank set or shifted at points along the lap,
/// blended into the measured profile beyond them (see `crate::elevation`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ElevationEdit {
    pub id: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    pub what: ElevationWhat,
    pub mode: ElevationMode,
    /// The fade beyond the first and last point [m].
    #[serde(default = "default_blend")]
    pub blend: f64,
    /// How far beyond the banked verge the ground follows [m] (default
    /// `crate::elevation::DEFAULT_VERGE`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verge: Option<f64>,
    /// Where the numbers came from (a circuit plan, a survey, a chart).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// [E, N, value] in driving order: a height [m] or bank [deg] (set),
    /// or what is added to it (shift).
    pub points: Vec<[f64; 3]>,
}

/// The pit lane's width and/or centreline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PitEdit {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points: Option<Vec<GridPoint>>,
}

impl Edits {
    /// Read an edits file; a missing file is no edits.
    pub fn load(path: &Path) -> Result<Self, String> {
        match std::fs::read_to_string(path) {
            Ok(text) => Self::parse(&text).map_err(|e| format!("{}: {e}", path.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Self::default()),
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    }

    /// Parse and check (ids unique and present, enough points, known kinds).
    pub fn parse(text: &str) -> Result<Self, String> {
        let edits: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        edits.check()?;
        Ok(edits)
    }

    /// No edits at all.
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// Every id, in file order.
    pub fn ids(&self) -> Vec<&str> {
        let mut ids: Vec<&str> = Vec::new();
        ids.extend(self.centrelines.iter().map(|e| e.id.as_str()));
        ids.extend(self.edges.iter().map(|e| e.id.as_str()));
        ids.extend(self.kerbs.iter().map(|e| e.id.as_str()));
        ids.extend(self.runoff.iter().map(|e| e.id.as_str()));
        ids.extend(self.barriers.iter().map(|e| e.id.as_str()));
        ids.extend(self.stands.iter().map(|e| e.id.as_str()));
        ids.extend(self.elevations.iter().map(|e| e.id.as_str()));
        ids
    }

    /// A new id with this prefix not yet used (`e1`, `e2`, ...).
    pub fn next_id(&self, prefix: &str) -> String {
        let ids = self.ids();
        (1..).map(|k| format!("{prefix}{k}")).find(|id| !ids.contains(&id.as_str())).unwrap_or_default()
    }

    /// The checks [`Edits::parse`] makes.
    pub fn check(&self) -> Result<(), String> {
        let ids = self.ids();
        for (k, id) in ids.iter().enumerate() {
            if id.is_empty() || !id.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-') {
                return Err(format!("edit id {id:?}: use letters, digits, - and _"));
            }
            if ids[..k].contains(id) {
                return Err(format!("edit id {id:?} is used twice"));
            }
        }
        let finite = |p: &GridPoint| p.iter().all(|v| v.is_finite());
        let all_finite = |ps: &[GridPoint]| ps.iter().all(finite);
        for e in &self.centrelines {
            if e.points.len() < 2 || !all_finite(&e.points) {
                return Err(format!("centreline {}: needs two or more points", e.id));
            }
        }
        for e in &self.edges {
            if e.points.len() < 2 || !all_finite(&e.points) {
                return Err(format!("edge {}: needs two or more points", e.id));
            }
            if e.side == Side::Both {
                return Err(format!("edge {}: side is left or right", e.id));
            }
        }
        for e in &self.kerbs {
            if !finite(&e.from) || !finite(&e.to) {
                return Err(format!("kerb {}: from and to must be numbers", e.id));
            }
            if let Some(k) = &e.kind
                && !matches!(k.as_str(), "raised" | "flat")
            {
                return Err(format!("kerb {}: kind {k:?} is raised or flat", e.id));
            }
            if let Some(w) = e.width
                && !(apex_track::KERB_WIDTH[0]..=apex_track::KERB_WIDTH[1]).contains(&w)
            {
                return Err(format!("kerb {}: width {w} m is outside {:?} m", e.id, apex_track::KERB_WIDTH));
            }
        }
        for e in &self.runoff {
            if !finite(&e.from) || !finite(&e.to) {
                return Err(format!("runoff {}: from and to must be numbers", e.id));
            }
            if e.action == Action::Set {
                match e.surface.as_deref() {
                    Some("gravel" | "asphalt") => {}
                    other => return Err(format!("runoff {}: surface {other:?} is gravel or asphalt", e.id)),
                }
                match e.depth {
                    Some(d) if (1.0..=200.0).contains(&d) => {}
                    other => return Err(format!("runoff {}: depth {other:?} must be 1 .. 200 m", e.id)),
                }
            }
        }
        for e in &self.barriers {
            if e.points.is_empty() || !all_finite(&e.points) || (e.action == BarrierAction::Add && e.points.len() < 2) {
                return Err(format!("barrier {}: add needs two or more points, delete one", e.id));
            }
            if e.action == BarrierAction::Add {
                match e.kind.as_deref() {
                    Some("guard_rail" | "tyre_wall" | "wall" | "pit_wall" | "catch_fence" | "fence") => {}
                    other => return Err(format!("barrier {}: kind {other:?} is guard_rail, tyre_wall, wall, pit_wall, catch_fence or fence", e.id)),
                }
            }
        }
        for e in &self.stands {
            if e.corners.len() < 3 || !all_finite(&e.corners) {
                return Err(format!("stand {}: needs three or more corners", e.id));
            }
            if let Some(k) = &e.kind
                && !matches!(k.as_str(), "open" | "block")
            {
                return Err(format!("stand {}: kind {k:?} is open or block", e.id));
            }
        }
        if let Some(p) = &self.pit_lane {
            if p.points.as_ref().is_some_and(|ps| ps.len() < 2 || !all_finite(ps)) {
                return Err("pit_lane: points needs two or more points".into());
            }
            if p.width.is_some_and(|w| !(3.0..=30.0).contains(&w)) {
                return Err("pit_lane: width must be 3 .. 30 m".into());
            }
        }
        if self.start.as_ref().is_some_and(|s| !finite(&s.at)) {
            return Err("start: at must be numbers".into());
        }
        for c in &self.corners {
            if c.name.trim().is_empty() {
                return Err("corner: needs a name".into());
            }
            if !finite(&c.from) || !finite(&c.to) {
                return Err(format!("corner {:?}: from and to must be numbers", c.name));
            }
        }
        for e in &self.elevations {
            e.check()?;
        }
        Ok(())
    }

    /// The file's text: a fixed layout (one point a line, centimetres), so
    /// the editor's saves diff cleanly and read back equal.
    pub fn to_toml(&self) -> String {
        let mut t = String::new();
        let _ = writeln!(t, "# Hand edits on top of the recipe's measurements (every build applies them,");
        let _ = writeln!(t, "# track-editor build; see tools/track-import/src/edits.rs). Positions on the recipe's");
        let _ = writeln!(t, "# source grid: [easting, northing] in metres. Written by track-editor; edit by");
        let _ = writeln!(t, "# hand or with the editor.");
        let pt = |p: &GridPoint| format!("[{:.2}, {:.2}]", p[0], p[1]);
        let pts = |t: &mut String, key: &str, ps: &[GridPoint]| {
            let _ = writeln!(t, "{key} = [");
            for p in ps {
                let _ = writeln!(t, "    {},", pt(p));
            }
            let _ = writeln!(t, "]");
        };
        let head = |t: &mut String, table: &str, id: &str, enabled: bool, note: &Option<String>| {
            let _ = writeln!(t, "\n[[{table}]]");
            let _ = writeln!(t, "id = {}", quote(id));
            if !enabled {
                let _ = writeln!(t, "enabled = false");
            }
            if let Some(n) = note {
                let _ = writeln!(t, "note = {}", quote(n));
            }
        };
        if let Some(s) = &self.start {
            let _ = writeln!(t, "\n[start]");
            let _ = writeln!(t, "at = {}", pt(&s.at));
            if let Some(n) = &s.note {
                let _ = writeln!(t, "note = {}", quote(n));
            }
        }
        for e in &self.centrelines {
            head(&mut t, "centreline", &e.id, e.enabled, &e.note);
            pts(&mut t, "points", &e.points);
        }
        for e in &self.edges {
            head(&mut t, "edge", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "side = {}", quote(e.side.name()));
            pts(&mut t, "points", &e.points);
        }
        let action = |a: Action| if a == Action::Set { "set" } else { "delete" };
        for e in &self.kerbs {
            head(&mut t, "kerb", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "action = {}", quote(action(e.action)));
            let _ = writeln!(t, "side = {}", quote(e.side.name()));
            let _ = writeln!(t, "from = {}", pt(&e.from));
            let _ = writeln!(t, "to = {}", pt(&e.to));
            if let Some(w) = e.width {
                let _ = writeln!(t, "width = {w:.2}");
            }
            if let Some(k) = &e.kind {
                let _ = writeln!(t, "kind = {}", quote(k));
            }
            if let Some(r) = e.replace {
                let _ = writeln!(t, "replace = {}", quote(r.name()));
            }
        }
        for e in &self.runoff {
            head(&mut t, "runoff", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "action = {}", quote(action(e.action)));
            let _ = writeln!(t, "side = {}", quote(e.side.name()));
            let _ = writeln!(t, "from = {}", pt(&e.from));
            let _ = writeln!(t, "to = {}", pt(&e.to));
            if let Some(s) = &e.surface {
                let _ = writeln!(t, "surface = {}", quote(s));
            }
            if let Some(d) = e.depth {
                let _ = writeln!(t, "depth = {d:.1}");
            }
            if let Some(r) = e.replace {
                let _ = writeln!(t, "replace = {}", quote(r.name()));
            }
        }
        for e in &self.barriers {
            head(&mut t, "barrier", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "action = {}", quote(if e.action == BarrierAction::Add { "add" } else { "delete" }));
            if let Some(k) = &e.kind {
                let _ = writeln!(t, "kind = {}", quote(k));
            }
            pts(&mut t, "points", &e.points);
        }
        for e in &self.stands {
            head(&mut t, "stand", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "name = {}", quote(&e.name));
            if let Some(k) = &e.kind {
                let _ = writeln!(t, "kind = {}", quote(k));
            }
            if e.roof {
                let _ = writeln!(t, "roof = true");
            }
            if let Some(h) = e.height {
                let _ = writeln!(t, "height = {h:.1}");
            }
            pts(&mut t, "corners", &e.corners);
        }
        for c in &self.corners {
            let _ = writeln!(t, "\n[[corner]]");
            let _ = writeln!(t, "name = {}", quote(&c.name));
            if let Some(n) = &c.note {
                let _ = writeln!(t, "note = {}", quote(n));
            }
            let _ = writeln!(t, "from = {}", pt(&c.from));
            let _ = writeln!(t, "to = {}", pt(&c.to));
        }
        for e in &self.elevations {
            head(&mut t, "elevation", &e.id, e.enabled, &e.note);
            let _ = writeln!(t, "what = {}", quote(if e.what == ElevationWhat::Height { "height" } else { "bank" }));
            let _ = writeln!(t, "mode = {}", quote(if e.mode == ElevationMode::Set { "set" } else { "shift" }));
            let _ = writeln!(t, "blend = {:.1}", e.blend);
            if let Some(v) = e.verge {
                let _ = writeln!(t, "verge = {v:.1}");
            }
            if let Some(s) = &e.source {
                let _ = writeln!(t, "source = {}", quote(s));
            }
            let _ = writeln!(t, "points = [");
            for p in &e.points {
                let _ = writeln!(t, "    [{:.2}, {:.2}, {:.3}],", p[0], p[1], p[2]);
            }
            let _ = writeln!(t, "]");
        }
        if let Some(p) = &self.pit_lane {
            let _ = writeln!(t, "\n[pit_lane]");
            if let Some(n) = &p.note {
                let _ = writeln!(t, "note = {}", quote(n));
            }
            if let Some(w) = p.width {
                let _ = writeln!(t, "width = {w:.2}");
            }
            if let Some(ps) = &p.points {
                pts(&mut t, "points", ps);
            }
        }
        t
    }
}

impl ElevationEdit {
    /// The checks [`Edits::check`] makes: points there and numbers, values
    /// in range, blend and verge in range. Where the points fall on the lap
    /// (in driving order, apart) the build checks.
    pub fn check(&self) -> Result<(), String> {
        use crate::elevation::{BANK_LIMIT, BLEND_RANGE, HEIGHT_RANGE, SHIFT_LIMIT, VERGE_RANGE};
        let id = &self.id;
        if self.points.is_empty() {
            return Err(format!("elevation {id}: needs one or more points"));
        }
        if !self.points.iter().flatten().all(|v| v.is_finite()) {
            return Err(format!("elevation {id}: points must be numbers [E, N, value]"));
        }
        let (lo, hi, what) = match (self.what, self.mode) {
            (ElevationWhat::Height, ElevationMode::Set) => (HEIGHT_RANGE[0], HEIGHT_RANGE[1], "a height"),
            (ElevationWhat::Height, ElevationMode::Shift) => (-SHIFT_LIMIT, SHIFT_LIMIT, "a height shift"),
            (ElevationWhat::Bank, ElevationMode::Set) => (-BANK_LIMIT, BANK_LIMIT, "a bank"),
            (ElevationWhat::Bank, ElevationMode::Shift) => (-BANK_LIMIT, BANK_LIMIT, "a bank shift"),
        };
        if let Some(p) = self.points.iter().find(|p| !(lo..=hi).contains(&p[2])) {
            return Err(format!("elevation {id}: {what} of {} is outside {lo} .. {hi} {}", p[2], if self.what == ElevationWhat::Bank { "deg" } else { "m" }));
        }
        if !(BLEND_RANGE[0]..=BLEND_RANGE[1]).contains(&self.blend) {
            return Err(format!("elevation {id}: blend {} m is outside {} .. {} m", self.blend, BLEND_RANGE[0], BLEND_RANGE[1]));
        }
        if let Some(v) = self.verge
            && !(VERGE_RANGE[0]..=VERGE_RANGE[1]).contains(&v)
        {
            return Err(format!("elevation {id}: verge {v} m is outside {} .. {} m", VERGE_RANGE[0], VERGE_RANGE[1]));
        }
        Ok(())
    }
}

/// A TOML basic string.
fn quote(s: &str) -> String {
    let mut q = String::with_capacity(s.len() + 2);
    q.push('"');
    for c in s.chars() {
        match c {
            '"' => q.push_str("\\\""),
            '\\' => q.push_str("\\\\"),
            '\n' => q.push_str("\\n"),
            '\r' => q.push_str("\\r"),
            '\t' => q.push_str("\\t"),
            c if c.is_control() => {
                let _ = write!(q, "\\u{:04x}", c as u32);
            }
            c => q.push(c),
        }
    }
    q.push('"');
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Edits {
        Edits {
            start: Some(StartEdit { at: [97408.9, 489403.0], note: None }),
            centrelines: vec![LineEdit { id: "c1".into(), enabled: true, note: None, points: vec![[1.0, 2.0], [3.0, 4.0]] }],
            edges: vec![EdgeEdit {
                id: "e1".into(),
                enabled: false,
                note: Some("past the \"wall\"\nAPE-411".into()),
                side: Side::Left,
                points: vec![[97410.0, 489420.0], [97425.25, 489455.5]],
            }],
            kerbs: vec![KerbEdit {
                id: "k1".into(),
                enabled: true,
                note: None,
                action: Action::Set,
                side: Side::Right,
                from: [1.0, 2.0],
                to: [3.0, 4.0],
                width: Some(1.4),
                kind: Some("flat".into()),
                replace: Some(Replace::Whole),
            }],
            runoff: vec![RunoffEdit {
                id: "r1".into(),
                enabled: true,
                note: None,
                action: Action::Set,
                side: Side::Both,
                from: [1.0, 2.0],
                to: [3.0, 4.0],
                surface: Some("gravel".into()),
                depth: Some(25.0),
                replace: None,
            }],
            barriers: vec![BarrierEdit { id: "b1".into(), enabled: true, note: None, action: BarrierAction::Delete, kind: None, points: vec![[5.0, 6.0]] }],
            stands: vec![StandEdit {
                id: "s1".into(),
                enabled: true,
                note: None,
                name: "Tarzan".into(),
                kind: Some("block".into()),
                roof: false,
                height: Some(8.0),
                corners: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
            }],
            pit_lane: Some(PitEdit { note: None, width: Some(11.5), points: None }),
            corners: vec![CornerName { name: "Château d'Eau".into(), note: Some("placed by agent".into()), from: [7.0, 8.0], to: [9.0, 10.0] }],
            elevations: vec![
                ElevationEdit {
                    id: "z1".into(),
                    enabled: true,
                    note: Some("the crest".into()),
                    what: ElevationWhat::Height,
                    mode: ElevationMode::Set,
                    blend: 40.0,
                    verge: Some(15.0),
                    source: Some("circuit plan, 2019".into()),
                    points: vec![[353500.12, 5577600.5, 612.345], [353600.0, 5577700.0, 614.1]],
                },
                ElevationEdit { id: "z2".into(), enabled: false, note: None, what: ElevationWhat::Bank, mode: ElevationMode::Shift, blend: 30.0, verge: None, source: None, points: vec![[1.0, 2.0, -4.5]] },
            ],
        }
    }

    /// The editor's file reads back as it was written.
    #[test]
    fn edits_round_trip_through_their_file() {
        let e = sample();
        let text = e.to_toml();
        assert_eq!(Edits::parse(&text).unwrap(), e, "{text}");
        assert_eq!(Edits::parse("").unwrap(), Edits::default());
        assert!(Edits::default().is_empty() && !e.is_empty());
        assert_eq!(e.next_id("e"), "e2");
        assert_eq!(e.next_id("z"), "z3");
        // The blend has a default; an elevation edit alone reads.
        let one = Edits::parse("[[elevation]]\nid = \"z1\"\nwhat = \"bank\"\nmode = \"set\"\npoints = [[1.0, 2.0, 8.0]]\n").unwrap();
        assert_eq!(one.elevations[0].blend, crate::elevation::DEFAULT_BLEND);
        assert_eq!(one.elevations[0].verge, None);
    }

    /// Bad edits are refused with the edit's id.
    #[test]
    fn bad_edits_are_refused() {
        let mut e = sample();
        e.kerbs[0].id = "e1".into();
        assert!(Edits::parse(&e.to_toml()).unwrap_err().contains("used twice"));
        for (bad, says) in [
            ("[[edge]]\nid = \"x\"\nside = \"both\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n", "left or right"),
            ("[[edge]]\nid = \"x\"\nside = \"left\"\npoints = [[0.0, 0.0]]\n", "two or more"),
            ("[[kerb]]\nid = \"x\"\naction = \"set\"\nside = \"left\"\nfrom = [0.0, 0.0]\nto = [1.0, 1.0]\nkind = \"tall\"\n", "raised or flat"),
            ("[[runoff]]\nid = \"x\"\naction = \"set\"\nside = \"left\"\nfrom = [0.0, 0.0]\nto = [1.0, 1.0]\nsurface = \"gravel\"\n", "depth"),
            ("[[barrier]]\nid = \"x\"\naction = \"add\"\nkind = \"hedge\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n", "guard_rail"),
            ("[[stand]]\nid = \"x y\"\nname = \"a\"\ncorners = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]\n", "letters"),
            ("[[edge]]\nid = \"x\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\ncolour = 3\n", "unknown field"),
            ("[[kerb]]\nid = \"x\"\naction = \"set\"\nside = \"left\"\nfrom = [0.0, 0.0]\nto = [1.0, 1.0]\nreplace = \"all\"\n", "unknown variant"),
            ("[[corner]]\nname = \" \"\nfrom = [0.0, 0.0]\nto = [1.0, 1.0]\n", "needs a name"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"bank\"\nmode = \"set\"\npoints = [[0.0, 0.0, 40.0]]\n", "outside -35"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"height\"\nmode = \"shift\"\npoints = [[0.0, 0.0, -31.0]]\n", "a height shift"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"height\"\nmode = \"set\"\npoints = [[0.0, 0.0, 9000.0]]\n", "a height of 9000"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"height\"\nmode = \"set\"\npoints = []\n", "one or more points"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"height\"\nmode = \"set\"\nblend = 2.0\npoints = [[0.0, 0.0, 1.0]]\n", "blend 2 m"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"height\"\nmode = \"shift\"\nverge = 500.0\npoints = [[0.0, 0.0, 1.0]]\n", "verge 500 m"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"slope\"\nmode = \"set\"\npoints = [[0.0, 0.0, 1.0]]\n", "unknown variant"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"bank\"\nmode = \"add\"\npoints = [[0.0, 0.0, 1.0]]\n", "unknown variant"),
            ("[[elevation]]\nid = \"z\"\nwhat = \"bank\"\nmode = \"set\"\npoints = [[0.0, 0.0]]\n", "invalid length"),
        ] {
            let err = Edits::parse(bad).unwrap_err();
            assert!(err.contains(says), "{bad}: {err}");
        }
    }

    /// The edits file sits in data/tracks/edits/, named after the recipe.
    #[test]
    fn the_edits_file_is_beside_the_recipes() {
        let p = path_for(Path::new("data/tracks/import/zandvoort.toml"));
        assert_eq!(p, Path::new("data/tracks/edits/zandvoort.edits.toml"));
    }
}
