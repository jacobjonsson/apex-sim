//! A built track as the browser draws it: the stations as columns (one
//! array per quantity, one entry per station), the kerbs, run-off, pit
//! lane and scenery, in the track frame (metres, x east, y north from the
//! start line). Numbers are rounded to the centimetre (angles to 0.01 deg).

//!
//! Also: the asphalt edges as polylines (`edges`) and the corner names as
//! stretches of the lap (`names`), so clients needn't work them out.

use crate::workspace::{Build, Frame, TrackInfo, Workspace};
use apex_track::Track;
use serde_json::{Value, json};

fn cm(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn mm(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// One build of a track, loaded: the track as the sim loads it, its
/// scenery file, where its frame sits on the grid, its corner names.
#[derive(Debug)]
pub struct Built {
    pub build: Build,
    pub track: Track,
    pub scenery: apex_track::scenery::SceneryFile,
    pub frame: Option<Frame>,
    pub names: Vec<Name>,
}

/// A named stretch of the lap (an OpenStreetMap lap way's `name`): `from`
/// to `to` [m], `to` below `from` across the start line.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Name {
    pub name: String,
    pub from: f64,
    pub to: f64,
}

impl Built {
    pub fn load(ws: &Workspace, t: &TrackInfo, build: Build) -> Result<Self, String> {
        let (data_dir, file) = ws.build_files(t, build);
        if !data_dir.join(&file).exists() {
            return Err(format!("{}: not built ({} build)", data_dir.join(&file).display(), build.name()));
        }
        let track = Track::load(&data_dir, &file).map_err(|e| format!("{}: {e}", data_dir.join(&file).display()))?;
        let frame = t.epsg.and_then(grid_of).and_then(|g| Frame::of_build(&data_dir, &file, g).ok());
        let scenery = apex_track::scenery::Scenery::load_file(&data_dir, &file).map_err(|e| format!("scenery: {e}"))?;
        let osm = frame.map(|f| lap_names(ws, t, &track, f).unwrap_or_default()).unwrap_or_default();
        let edits = match (frame, ws.edits_path(t)) {
            (Some(f), Some(p)) => apex_track_import::edits::Edits::load(&p).map(|e| edit_names(&e.corners, &track, f)).unwrap_or_default(),
            _ => Vec::new(),
        };
        let names = corner_names(edits, osm, &track);
        Ok(Self { build, track, scenery, frame, names })
    }

    /// The named stretch of the lap holding `s` (see [`corner_names`]).
    pub fn corner_at(&self, s: f64) -> Option<&Name> {
        let len = self.track.length();
        self.names.iter().find(|n| (s - n.from).rem_euclid(len) <= (n.to - n.from).rem_euclid(len))
    }

    /// The frame's origin on the grid ([0, 0] for a track without one).
    pub fn origin(&self) -> [f64; 2] {
        self.frame.map_or([0.0, 0.0], |f| [f.origin[0], f.origin[1]])
    }

    /// The left and right asphalt edges, station by station, in the frame.
    pub fn edges(&self) -> [Vec<[f64; 2]>; 2] {
        let st = self.track.stations();
        let edge = |sign: f64| st.iter().map(move |q| {
            let o = sign * q.half_width * q.bank.cos();
            [q.centre.x + o * q.left.x, q.centre.y + o * q.left.y]
        });
        [edge(1.0).collect(), edge(-1.0).collect()]
    }

    /// The station nearest a track frame point: its index.
    pub fn nearest(&self, x: f64, y: f64) -> usize {
        let st = self.track.stations();
        (0..st.len()).min_by(|&a, &b| (st[a].centre.x - x).hypot(st[a].centre.y - y).total_cmp(&(st[b].centre.x - x).hypot(st[b].centre.y - y))).unwrap_or(0)
    }

    /// The station nearest a lap distance: its index.
    pub fn station_at(&self, s: f64) -> usize {
        let st = self.track.stations();
        let s = s.rem_euclid(self.track.length());
        (0..st.len()).min_by(|&a, &b| (st[a].s - s).abs().total_cmp(&(st[b].s - s).abs())).unwrap_or(0)
    }
}

/// A place on the lap: lap distance and offset, and the point in the
/// track frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    /// Lap distance [m], in [0, length).
    pub s: f64,
    /// From the centreline, left + [m].
    pub offset: f64,
    /// Track frame [m].
    pub x: f64,
    pub y: f64,
    /// The station nearest.
    pub station: usize,
    /// The asphalt edges' horizontal offsets either side there [m] (the
    /// half width along the banked plane, levelled).
    pub half: f64,
}

/// The point at lap distance `s`, `offset` metres to the left of the
/// centreline: the centre and the left direction straight between the
/// stations either side.
pub fn place_at(st: &[apex_track::Station], length: f64, s: f64, offset: f64) -> Place {
    let n = st.len();
    let s = s.rem_euclid(length);
    let i = st.partition_point(|q| q.s <= s).saturating_sub(1).min(n - 1);
    let (a, b) = (&st[i], &st[(i + 1) % n]);
    let gap = (b.s - a.s).rem_euclid(length);
    let f = if gap > 1e-9 { ((s - a.s).rem_euclid(length) / gap).clamp(0.0, 1.0) } else { 0.0 };
    let lerp = |p: f64, q: f64| p + f * (q - p);
    let (lx, ly) = (lerp(a.left.x, b.left.x), lerp(a.left.y, b.left.y));
    let norm = lx.hypot(ly).max(1e-12);
    let (cx, cy) = (lerp(a.centre.x, b.centre.x), lerp(a.centre.y, b.centre.y));
    let half = lerp(a.half_width * a.bank.cos(), b.half_width * b.bank.cos());
    Place { s, offset, x: cx + offset * lx / norm, y: cy + offset * ly / norm, station: if f < 0.5 { i } else { (i + 1) % n }, half }
}

/// Where a track frame point is on the lap: on the nearest station's
/// cross-section, its distance along the lap and offset (as
/// `Track::locate`).
pub fn locate(st: &[apex_track::Station], length: f64, x: f64, y: f64) -> Place {
    let i = (0..st.len()).min_by(|&a, &b| (st[a].centre.x - x).hypot(st[a].centre.y - y).total_cmp(&(st[b].centre.x - x).hypot(st[b].centre.y - y))).unwrap_or(0);
    let q = &st[i];
    let (dx, dy) = (x - q.centre.x, y - q.centre.y);
    let s = (q.s + dx * q.tangent.x + dy * q.tangent.y).rem_euclid(length);
    Place { s, offset: dx * q.left.x + dy * q.left.y, x, y, station: i, half: q.half_width * q.bank.cos() }
}

/// The geometry JSON of one build of a track (see docs/TRACK_EDITOR.md).
pub fn geometry(ws: &Workspace, t: &TrackInfo, build: Build) -> Result<Value, String> {
    let b = Built::load(ws, t, build)?;
    let mut v = build_json(t, build, &b.track, b.frame, &b.scenery);
    let [left, right] = b.edges();
    v["edges"] = json!({
        "left_x": left.iter().map(|p| cm(p[0])).collect::<Vec<_>>(),
        "left_y": left.iter().map(|p| cm(p[1])).collect::<Vec<_>>(),
        "right_x": right.iter().map(|p| cm(p[0])).collect::<Vec<_>>(),
        "right_y": right.iter().map(|p| cm(p[1])).collect::<Vec<_>>(),
    });
    v["names"] = json!(b.names.iter().map(|n| json!({ "name": n.name, "from": cm(n.from), "to": cm(n.to) })).collect::<Vec<_>>());
    Ok(v)
}

/// The lap's named ways as stretches of the built lap: the lap found again
/// from the recipe and the outline file (as `track-import` finds it), each
/// named way's nodes taken to their nearest stations
/// (`kerbs::name_ranges`). Neighbouring ways of one name are joined; a way
/// named after the circuit (its name holds the track's: "CM.com Circuit
/// Zandvoort", "Circuit de Nevers Magny-Cours") is not a corner and is left
/// out. Empty without a recipe or raw data.
pub fn lap_names(ws: &Workspace, t: &TrackInfo, track: &Track, frame: Frame) -> Result<Vec<Name>, String> {
    use apex_track_import::{lap, osm};
    let (_, recipe) = ws.recipe(t)?;
    let raw = ws.data.join(&recipe.raw);
    let text = std::fs::read_to_string(raw.join(&recipe.outline)).map_err(|e| format!("{}: {e}", raw.join(&recipe.outline).display()))?;
    let ways = osm::parse(&text)?;
    let ids: Vec<u64> = match (&recipe.ways, recipe.start_node) {
        (Some(ids), _) => ids.clone(),
        (None, Some(node)) => lap::find(&ways, node, &recipe.layout)?.legs.iter().map(|l| l.id).collect(),
        (None, None) => return Err("the recipe names no lap".into()),
    };
    let grid = recipe.terrain.grid();
    let circuit = t.name.to_lowercase();
    let named: Vec<(String, Vec<(f64, f64)>)> = ids
        .iter()
        .filter_map(|id| ways.iter().find(|w| w.id == *id))
        .filter_map(|w| {
            let name = w.tag("name")?;
            (circuit.is_empty() || !name.to_lowercase().contains(&circuit)).then(|| (name.to_string(), w.points.iter().map(|&(lat, lon)| grid.to_grid(lat, lon)).collect()))
        })
        .collect();
    let ranges = apex_track_import::kerbs::name_ranges(track, (frame.origin[0], frame.origin[1]), &named);
    Ok(join_names(&ranges, track.length()))
}

/// The edits file's `[[corner]]` names as stretches of a built lap (their
/// ends taken to the lap as a kerb edit's are, by the centreline).
pub fn edit_names(corners: &[apex_track_import::edits::CornerName], track: &Track, frame: Frame) -> Vec<Name> {
    use apex_track_import::apply::{KERB_REACH, stretch_s};
    let origin = (frame.origin[0], frame.origin[1]);
    corners
        .iter()
        .map(|c| {
            let (from, to) = stretch_s(track, origin, &c.from, &c.to, None, KERB_REACH);
            Name { name: c.name.clone(), from, to }
        })
        .collect()
}

/// Whether two stretches of a lap of `length` share any of it.
fn overlap(a: &Name, b: &Name, length: f64) -> bool {
    let inside = |s: f64, n: &Name| (s - n.from).rem_euclid(length) <= (n.to - n.from).rem_euclid(length);
    inside(a.from, b) || inside(b.from, a)
}

/// The lap's corner names: the edits file's first, then OpenStreetMap's
/// where they do not overlap those, and where OpenStreetMap names none,
/// the bends numbered by curvature (T1, T2, ... [`bend_names`]) where no
/// name is; in lap order.
pub fn corner_names(edits: Vec<Name>, osm: Vec<Name>, track: &Track) -> Vec<Name> {
    let numbered = if osm.is_empty() {
        let st = track.stations();
        bend_names(&st.iter().map(|q| q.s).collect::<Vec<_>>(), &st.iter().map(|q| q.curvature).collect::<Vec<_>>(), track.length())
    } else {
        Vec::new()
    };
    merge_names(edits, osm, numbered, track.length())
}

/// `first`'s names, then each of `osm`'s that overlaps none of those, then
/// each of `numbered`'s that overlaps none of the names (neighbouring
/// numbered bends may share their padding); in lap order.
fn merge_names(first: Vec<Name>, osm: Vec<Name>, numbered: Vec<Name>, len: f64) -> Vec<Name> {
    let mut out = first;
    for n in osm {
        if !out.iter().any(|m| overlap(m, &n, len)) {
            out.push(n);
        }
    }
    let named = out.len();
    for n in numbered {
        if !out[..named].iter().any(|m| overlap(m, &n, len)) {
            out.push(n);
        }
    }
    out.sort_by(|a, b| a.from.total_cmp(&b.from));
    out
}

/// A bend is where the curvature (averaged over [`BEND_SMOOTH`] either
/// side) is tighter than this radius [m] ...
pub const BEND_RADIUS: f64 = 200.0;
/// ... averaged over this either side [m] ...
const BEND_SMOOTH: f64 = 5.0;
/// ... one bend with the next the same way round if they are this close
/// [m] ...
const BEND_MERGE: f64 = 40.0;
/// ... and at least this long [m]. A name covers its bend and this much
/// either side [m].
const BEND_MIN: f64 = 8.0;
const BEND_PAD: f64 = 10.0;

/// The bends of a lap (stations' `s` and `curvature`, left +) as names
/// T1, T2, ... in lap order from the start line: stretches tighter than
/// [`BEND_RADIUS`], one way round, neighbours the same way round within
/// [`BEND_MERGE`] joined. A bend across the line is the last.
pub fn bend_names(s: &[f64], curvature: &[f64], length: f64) -> Vec<Name> {
    let n = s.len().min(curvature.len());
    if n < 3 {
        return Vec::new();
    }
    let ds = length / n as f64;
    let w = (BEND_SMOOTH / ds).round().max(0.0) as usize;
    let smooth: Vec<f64> = (0..n).map(|i| (0..=2 * w).map(|k| curvature[(i + n + k - w) % n]).sum::<f64>() / (2 * w + 1) as f64).collect();
    let sign = |k: f64| if k.abs() < 1.0 / BEND_RADIUS { 0 } else if k > 0.0 { 1 } else { -1 };
    // Start the scan where there is no bend, so none is split at it.
    let Some(start) = (0..n).find(|&i| sign(smooth[i]) == 0) else { return Vec::new() };
    // Runs: (sign, first station, last station), stations counted from start.
    let mut runs: Vec<(i32, usize, usize)> = Vec::new();
    for k in 0..n {
        let g = sign(smooth[(start + k) % n]);
        if g == 0 {
            continue;
        }
        match runs.last_mut() {
            Some(r) if r.0 == g && k - r.2 <= 1 => r.2 = k,
            _ => runs.push((g, k, k)),
        }
    }
    // Neighbours the same way round, close: one bend (a run of the other
    // way between them keeps them apart).
    let mut merged: Vec<(i32, usize, usize)> = Vec::new();
    for r in runs {
        match merged.last_mut() {
            Some(m) if m.0 == r.0 && (r.1 - m.2) as f64 * ds <= BEND_MERGE => m.2 = r.2,
            _ => merged.push(r),
        }
    }
    let mut bends: Vec<(f64, f64)> = merged
        .into_iter()
        .filter(|r| (r.2 - r.1 + 1) as f64 * ds >= BEND_MIN)
        .map(|r| (s[(start + r.1) % n], s[(start + r.2) % n]))
        .collect();
    // In lap order from the line; one across it last.
    bends.sort_by(|a, b| {
        let key = |x: &(f64, f64)| if x.1 < x.0 { f64::INFINITY } else { x.0 };
        key(a).total_cmp(&key(b))
    });
    bends
        .into_iter()
        .enumerate()
        .map(|(k, (from, to))| Name { name: format!("T{}", k + 1), from: (from - BEND_PAD).rem_euclid(length), to: (to + BEND_PAD).rem_euclid(length) })
        .collect()
}

/// Neighbouring stretches of one name (ways split at a node) as one.
pub fn join_names(ranges: &[(String, f64, f64)], length: f64) -> Vec<Name> {
    let mut out: Vec<Name> = Vec::new();
    for (name, from, to) in ranges {
        match out.last_mut() {
            Some(last) if last.name == *name && (from - last.to).rem_euclid(length) < JOIN_WITHIN => last.to = *to,
            _ => out.push(Name { name: name.clone(), from: *from, to: *to }),
        }
    }
    out
}

/// Ways of one name this close along the lap are one stretch [m].
const JOIN_WITHIN: f64 = 5.0;

/// The source grid for an EPSG code.
pub fn grid_of(epsg: u32) -> Option<apex_track_import::grid::Grid> {
    use apex_track_import::grid::Grid;
    match epsg {
        27700 => Some(Grid::Osgb),
        28992 => Some(Grid::Rd),
        32601..=32660 => Some(Grid::Utm((epsg - 32600) as u8)),
        25801..=25860 => Some(Grid::Utm((epsg - 25800) as u8)),
        _ => None,
    }
}

fn build_json(t: &TrackInfo, build: Build, track: &Track, frame: Option<Frame>, scenery: &apex_track::scenery::SceneryFile) -> Value {
    let st = track.stations();
    let n = st.len();
    let col = |f: &dyn Fn(usize) -> f64| -> Vec<f64> { (0..n).map(f).collect() };
    let kinds = track.kerb_kinds();
    let kerb_code = |k: Option<apex_track::KerbKind>| match k {
        None => 0.0,
        Some(apex_track::KerbKind::Raised) => 1.0,
        Some(apex_track::KerbKind::Flat) => 2.0,
    };
    let runoff_code = |i: usize, side: usize| match track.runoff_at(i)[side] {
        None => (0.0, 0.0),
        Some(r) => (if r.material == apex_track::Material::Gravel { 1.0 } else { 2.0 }, cm(r.depth)),
    };
    let stations = json!({
        "s": col(&|i| cm(st[i].s)),
        "x": col(&|i| cm(st[i].centre.x)),
        "y": col(&|i| cm(st[i].centre.y)),
        "z": col(&|i| mm(st[i].centre.z)),
        "bank_deg": col(&|i| cm(st[i].bank.to_degrees())),
        "half_width": col(&|i| cm(st[i].half_width)),
        "curvature": col(&|i| (st[i].curvature * 1e5).round() / 1e5),
        "left_x": col(&|i| cm(st[i].left.x)),
        "left_y": col(&|i| cm(st[i].left.y)),
        "kerb_left": col(&|i| kerb_code(kinds[i][1])),
        "kerb_right": col(&|i| kerb_code(kinds[i][0])),
        "kerb_strip_left": col(&|i| cm(track.kerb_strip(i)[1])),
        "kerb_strip_right": col(&|i| cm(track.kerb_strip(i)[0])),
        "runoff_left": col(&|i| runoff_code(i, 1).0),
        "runoff_left_depth": col(&|i| runoff_code(i, 1).1),
        "runoff_right": col(&|i| runoff_code(i, 0).0),
        "runoff_right_depth": col(&|i| runoff_code(i, 0).1),
        "verge_left": col(&|i| cm(track.verge_outer(i)[1])),
        "verge_right": col(&|i| cm(track.verge_outer(i)[0])),
    });
    let def = &track.definition;
    let kerbs: Vec<Value> = def
        .kerbs
        .iter()
        .map(|k| json!({ "side": k.side.name(), "from": cm(k.from), "to": cm(k.to), "width": k.width.unwrap_or(def.kerb_width), "kind": k.kind.name() }))
        .collect();
    let runoff: Vec<Value> =
        def.runoff.iter().map(|r| json!({ "side": r.side.name(), "from": cm(r.from), "to": cm(r.to), "depth": r.depth, "surface": r.surface.name() })).collect();
    let pit = track.pit_lane().map(|p| {
        let ps = p.stations();
        json!({
            "length": cm(p.length()),
            "side": p.side(),
            "x": ps.iter().map(|q| cm(q.centre.x)).collect::<Vec<_>>(),
            "y": ps.iter().map(|q| cm(q.centre.y)).collect::<Vec<_>>(),
            "half_width": ps.iter().map(|q| cm(q.half_width)).collect::<Vec<_>>(),
            "left_x": ps.iter().map(|q| cm(q.left.x)).collect::<Vec<_>>(),
            "left_y": ps.iter().map(|q| cm(q.left.y)).collect::<Vec<_>>(),
        })
    });
    let barrier_name = |k: apex_track::scenery::BarrierKind| {
        use apex_track::scenery::BarrierKind as B;
        match k {
            B::GuardRail => "guard_rail",
            B::TyreWall => "tyre_wall",
            B::Wall => "wall",
            B::PitWall => "pit_wall",
            B::CatchFence => "catch_fence",
            B::Fence => "fence",
        }
    };
    let barriers: Vec<Value> = scenery
        .barrier
        .iter()
        .map(|b| json!({ "kind": barrier_name(b.kind), "solid": b.solid, "points": b.points.iter().map(|p| [cm(p[0]), cm(p[1])]).collect::<Vec<_>>() }))
        .collect();
    let buildings: Vec<Value> = scenery
        .building
        .iter()
        .map(|b| {
            json!({
                "kind": if b.kind == apex_track::scenery::BuildingKind::Grandstand { "grandstand" } else { "block" },
                "height": cm(b.height),
                "roof": b.roof,
                "footprint": b.footprint.iter().map(|p| [cm(p[0]), cm(p[1])]).collect::<Vec<_>>(),
            })
        })
        .collect();
    let trees: Vec<[f64; 4]> = scenery.trees.iter().map(|t| [cm(t[0]), cm(t[1]), cm(t[2]), cm(t[3])]).collect();
    let heightmap = def.heightmap.as_ref().map(|h| json!({ "origin": h.origin, "cell": h.cell, "cols": h.cols, "rows": h.rows }));
    json!({
        "id": t.id,
        "name": track.name(),
        "build": build.name(),
        "length": cm(track.length()),
        "frame": frame,
        "width": def.width,
        "kerb_width": def.kerb_width,
        "verge_width": def.verge_width,
        "grid_offset": def.grid_offset,
        "sectors": track.sector_starts().iter().map(|&s| cm(s)).collect::<Vec<_>>(),
        "stations": stations,
        "kerbs": kerbs,
        "runoff": runoff,
        "pit": pit,
        "barriers": barriers,
        "buildings": buildings,
        "trees": trees,
        "heightmap": heightmap,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ways of one name split at a node come back as one stretch; another
    /// name, or the same name farther on, stays apart (also across the line).
    #[test]
    fn neighbouring_names_are_joined() {
        let r = |n: &str, a: f64, b: f64| (n.to_string(), a, b);
        let got = join_names(&[r("Tarzan", 260.0, 300.0), r("Tarzan", 302.0, 388.0), r("Gerlach", 390.0, 420.0), r("Tarzan", 500.0, 510.0), r("Arie", 4250.0, 2.0), r("Arie", 4.0, 20.0)], 4257.0);
        let names: Vec<(&str, f64, f64)> = got.iter().map(|n| (n.name.as_str(), n.from, n.to)).collect();
        assert_eq!(names, [("Tarzan", 260.0, 388.0), ("Gerlach", 390.0, 420.0), ("Tarzan", 500.0, 510.0), ("Arie", 4250.0, 20.0)]);
    }

    /// Bends tighter than 200 m are numbered in lap order: a left, a right,
    /// two lefts 30 m apart as one, a gentle sweep and a one-station spike
    /// left out, a bend across the line last.
    #[test]
    fn bends_are_numbered_by_curvature() {
        let n = 1000;
        let s: Vec<f64> = (0..n).map(f64::from).collect();
        let k: Vec<f64> = (0..n)
            .map(|i| match i {
                100..=140 => 1.0 / 50.0,
                300..=330 => -1.0 / 30.0,
                600..=620 | 650..=670 => 1.0 / 40.0,
                800..=900 => 1.0 / 500.0,
                950 => 1.0 / 30.0,
                0..=10 | 990.. => -1.0 / 60.0,
                _ => 0.0,
            })
            .collect();
        let names = bend_names(&s, &k, 1000.0);
        let got: Vec<(&str, f64, f64)> = names.iter().map(|b| (b.name.as_str(), b.from, b.to)).collect();
        let want = [("T1", 100.0, 140.0), ("T2", 300.0, 330.0), ("T3", 600.0, 670.0), ("T4", 990.0, 10.0)];
        assert_eq!(got.len(), want.len(), "{got:?}");
        for ((name, from, to), (wn, wf, wt)) in got.iter().zip(want) {
            // Each from its smoothed start to its end, 10 m either side.
            assert_eq!(*name, wn);
            assert!(((from - (wf - BEND_PAD)).rem_euclid(1000.0) + 6.0).rem_euclid(1000.0) < 12.0, "{got:?}");
            assert!(((to - (wt + BEND_PAD)).rem_euclid(1000.0) + 6.0).rem_euclid(1000.0) < 12.0, "{got:?}");
        }
        // A straight lap, and one bend all round: none.
        assert!(bend_names(&s, &[0.0; 1000], 1000.0).is_empty());
        assert!(bend_names(&s, &[0.01; 1000], 1000.0).is_empty());
    }

    /// `at` and `where` agree: a lap distance and offset taken to a point
    /// and back, round a circular lap (stations a metre apart) and across
    /// the start line.
    #[test]
    fn at_and_where_round_trip() {
        use apex_core::math::Vec3;
        let r = 100.0;
        let n = 628;
        let len = 2.0 * std::f64::consts::PI * r;
        let st: Vec<apex_track::Station> = (0..n)
            .map(|i| {
                let a = i as f64 / n as f64 * 2.0 * std::f64::consts::PI;
                apex_track::Station {
                    s: i as f64 / n as f64 * len,
                    centre: Vec3::new(r * a.cos(), r * a.sin(), 0.0),
                    tangent: Vec3::new(-a.sin(), a.cos(), 0.0),
                    left: Vec3::new(-a.cos(), -a.sin(), 0.0),
                    bank: 0.0,
                    curvature: 1.0 / r,
                    half_width: 6.0,
                    profile: [0.0; apex_track::PROFILE_KNOTS],
                }
            })
            .collect();
        for (s, off) in [(0.0, 0.0), (123.4, 3.5), (310.7, -8.0), (len - 0.3, 2.0), (55.55, 6.0)] {
            let p = place_at(&st, len, s, off);
            // On the circle: the radius less the offset (left is inwards).
            assert!(((p.x.hypot(p.y)) - (r - off)).abs() < 0.01, "{s} {off}: {p:?}");
            let back = locate(&st, len, p.x, p.y);
            let ds = (back.s - s).rem_euclid(len).min((s - back.s).rem_euclid(len));
            assert!(ds < 0.06 && (back.offset - off).abs() < 0.01, "{s} {off} -> {back:?}");
            assert!((p.half - 6.0).abs() < 1e-9);
        }
        // Past the last station, back to the first.
        assert_eq!(place_at(&st, len, len + 10.0, 0.0).s, 10.0);
    }

    /// The edits file's names first; OpenStreetMap's and the numbered
    /// bends only where they overlap none taken (across the line too).
    #[test]
    fn corner_names_by_precedence() {
        let n = |name: &str, from: f64, to: f64| Name { name: name.into(), from, to };
        let got = merge_names(
            vec![n("Adelaide", 1580.0, 1720.0), n("Lycee", 4300.0, 40.0)],
            vec![n("Golf", 830.0, 1600.0), n("Estoril", 450.0, 830.0)],
            vec![n("T1", 20.0, 60.0), n("T9", 2000.0, 2100.0)],
            4446.0,
        );
        let names: Vec<&str> = got.iter().map(|x| x.name.as_str()).collect();
        assert_eq!(names, ["Estoril", "Adelaide", "T9", "Lycee"]);
    }

    /// Zandvoort's corners come back as stretches of the built lap, with
    /// its edges either side of the centreline. Needs the raw
    /// OpenStreetMap outline (data/raw/zandvoort): skipped without it.
    #[test]
    fn zandvoort_corner_names_and_edges() {
        let ws = Workspace::at(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."));
        let t = ws.tracks().into_iter().find(|t| t.id == "zandvoort").unwrap();
        if !t.has_raw {
            eprintln!("skipped: no data/raw/zandvoort (link the main checkout's data/raw to run it)");
            return;
        }
        let b = Built::load(&ws, &t, Build::Current).unwrap();
        let tarzan = b.names.iter().find(|n| n.name == "Tarzanbocht").expect("Tarzanbocht");
        assert!(tarzan.from > 200.0 && tarzan.to < 450.0 && tarzan.from < tarzan.to, "{tarzan:?}");
        let arie = b.names.iter().find(|n| n.name == "Arie Luyendykbocht").expect("Arie Luyendykbocht");
        assert!(arie.from > 3400.0 && arie.to < 4000.0, "{arie:?}");
        let [left, right] = b.edges();
        let q = &b.track.stations()[100];
        let w = (left[100][0] - right[100][0]).hypot(left[100][1] - right[100][1]);
        assert!((w - 2.0 * q.half_width * q.bank.cos()).abs() < 1e-9);
        let p = b.track.stations()[300].centre;
        assert_eq!(b.station_at(b.track.stations()[300].s), b.nearest(p.x, p.y));
    }
}
