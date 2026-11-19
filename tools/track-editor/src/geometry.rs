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
        let names = frame.map(|f| lap_names(ws, t, &track, f).unwrap_or_default()).unwrap_or_default();
        Ok(Self { build, track, scenery, frame, names })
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
/// named way's nodes taken to their nearest stations. Neighbouring ways of
/// one name are joined. Empty without a recipe or raw data.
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
    let named: Vec<(String, Vec<[f64; 2]>)> = ids
        .iter()
        .filter_map(|id| ways.iter().find(|w| w.id == *id))
        .filter_map(|w| {
            let pts = w.points.iter().map(|&(lat, lon)| {
                let (e, n) = grid.to_grid(lat, lon);
                [e - frame.origin[0], n - frame.origin[1]]
            });
            w.tag("name").map(|n| (n.to_string(), pts.collect()))
        })
        .collect();
    Ok(name_ranges(track, &named))
}

/// Each named way's stretch of the lap (as `track-import`'s
/// `kerbs::name_ranges`: the lap less the widest gap between its nodes'
/// nearest stations), then neighbours of one name joined.
pub fn name_ranges(track: &Track, named: &[(String, Vec<[f64; 2]>)]) -> Vec<Name> {
    let st = track.stations();
    let length = track.length();
    if st.is_empty() {
        return Vec::new();
    }
    let s_of = |p: &[f64; 2]| st.iter().min_by(|a, b| (a.centre.x - p[0]).hypot(a.centre.y - p[1]).total_cmp(&(b.centre.x - p[0]).hypot(b.centre.y - p[1]))).map_or(0.0, |a| a.s);
    let mut out: Vec<Name> = Vec::new();
    for (name, pts) in named {
        let mut s: Vec<f64> = pts.iter().map(s_of).collect();
        s.sort_by(f64::total_cmp);
        let gap = |i: usize| (s[(i + 1) % s.len()] - s[i]).rem_euclid(length);
        let Some(k) = (0..s.len()).max_by(|&a, &b| gap(a).total_cmp(&gap(b))) else { continue };
        let (from, to) = (s[(k + 1) % s.len()], s[k]);
        match out.last_mut() {
            Some(last) if last.name == *name && (from - last.to).rem_euclid(length) < JOIN_WITHIN => last.to = to,
            _ => out.push(Name { name: name.clone(), from, to }),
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
