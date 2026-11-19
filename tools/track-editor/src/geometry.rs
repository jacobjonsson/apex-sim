//! A built track as the browser draws it: the stations as columns (one
//! array per quantity, one entry per station), the kerbs, run-off, pit
//! lane and scenery, in the track frame (metres, x east, y north from the
//! start line). Numbers are rounded to the centimetre (angles to 0.01 deg).

use crate::workspace::{Build, Frame, TrackInfo, Workspace};
use apex_track::Track;
use serde_json::{Value, json};

fn cm(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn mm(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// The geometry JSON of one build of a track (see docs/TRACK_EDITOR.md).
pub fn geometry(ws: &Workspace, t: &TrackInfo, build: Build) -> Result<Value, String> {
    let (data_dir, file) = ws.build_files(t, build);
    if !data_dir.join(&file).exists() {
        return Err(format!("{}: not built ({} build)", data_dir.join(&file).display(), build.name()));
    }
    let track = Track::load(&data_dir, &file).map_err(|e| format!("{}: {e}", data_dir.join(&file).display()))?;
    let grid = match t.epsg {
        Some(e) => grid_of(e),
        None => None,
    };
    let frame = grid.and_then(|g| Frame::of_build(&data_dir, &file, g).ok());
    let scenery = apex_track::scenery::Scenery::load_file(&data_dir, &file).map_err(|e| format!("scenery: {e}"))?;
    Ok(build_json(t, build, &track, frame, &scenery))
}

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
