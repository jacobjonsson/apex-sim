//! Cross-sections (APE-412): across the lap at one station, the LiDAR
//! (ground and surface models), the aerial photo and the built track's own
//! surface side by side, to check banking, kerbs and edges against the
//! measurement. `GET /api/track/{id}/section?s=&build=&half=40`.
//!
//! Samples every [`STEP`] from `-half` to `+half` metres along the
//! station's left vector (positive left). Heights are in the track frame:
//! z up from the frame's z0; the ground and surface models on their grid's
//! datum minus `frame.origin[2]`.
//!
//! Also the loaded builds, kept while their files stand still
//! ([`built`]), which the findings use too.

use crate::api::{Entry, Server};
use crate::geometry::Built;
use crate::workspace::{Build, TrackInfo, Workspace};
use apex_core::math::Vec3;
use serde_json::{Value, json};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};

/// Sample spacing across [m].
pub const STEP: f64 = 0.25;
/// Default and largest reach either side [m].
pub const HALF: f64 = 40.0;
const HALF_MAX: f64 = 150.0;

/// The cross-section's sides, [right, left] as the track keeps them.
const SIDE_NAMES: [&str; 2] = ["right", "left"];

type Loaded = (PathBuf, [Option<u64>; 2], Arc<Built>);

/// A build of a track, loaded once while its track and scenery files stand
/// still (the last few kept).
pub fn built(ws: &Workspace, t: &TrackInfo, build: Build) -> Result<Arc<Built>, String> {
    static CACHE: OnceLock<Mutex<Vec<Loaded>>> = OnceLock::new();
    let (dir, file) = ws.build_files(t, build);
    let track = dir.join(&file);
    let scenery = track.with_file_name(format!("{}.scenery.toml", track.file_stem().map(|s| s.to_string_lossy()).unwrap_or_default()));
    let stamp = [crate::util::mtime_ms(&track), crate::util::mtime_ms(&scenery)];
    let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Some(b) = cache.lock().unwrap_or_else(std::sync::PoisonError::into_inner).iter().find(|c| c.0 == track && c.1 == stamp) {
        return Ok(Arc::clone(&b.2));
    }
    let b = Arc::new(Built::load(ws, t, build)?);
    let mut c = cache.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    c.retain(|e| e.0 != track);
    if c.len() >= 4 {
        c.remove(0);
    }
    c.push((track, stamp, Arc::clone(&b)));
    Ok(b)
}

/// The offsets sampled across: -half to +half every [`STEP`].
pub fn offsets(half: f64) -> Vec<f64> {
    let k = (half / STEP).floor() as i64;
    (-k..=k).map(|i| i as f64 * STEP).collect()
}

/// Where the section line (`centre + d left`, d in [-half, half]) crosses
/// a polyline: the offsets d, nearest the centre first.
pub fn crossings(centre: [f64; 2], left: [f64; 2], half: f64, line: &[[f64; 2]]) -> Vec<f64> {
    let mut out = Vec::new();
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let e = [b[0] - a[0], b[1] - a[1]];
        let den = left[0] * e[1] - left[1] * e[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let q = [a[0] - centre[0], a[1] - centre[1]];
        let t = (q[0] * e[1] - q[1] * e[0]) / den;
        let u = (q[0] * left[1] - q[1] * left[0]) / den;
        if (-half..=half).contains(&t) && (0.0..=1.0).contains(&u) {
            out.push(t);
        }
    }
    out.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    out
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn material_name(m: apex_track::Material) -> &'static str {
    use apex_track::Material as M;
    match m {
        M::Asphalt => "asphalt",
        M::Line => "line",
        M::Kerb => "kerb",
        M::Grass => "verge",
        M::Gravel => "gravel",
        M::RunoffAsphalt => "runoff",
    }
}

/// The cross-section JSON (docs/TRACK_EDITOR.md, "Cross-section").
pub fn section(server: &Server, e: &Entry, build: Build, s: f64, half: f64) -> Result<Value, String> {
    let half = if half.is_finite() { half.clamp(STEP, HALF_MAX) } else { HALF };
    let b = built(&server.ws, &e.info, build)?;
    let t = &b.track;
    let i = b.station_at(s);
    let st = &t.stations()[i];
    let (c, l) = ([st.centre.x, st.centre.y], [st.left.x, st.left.y]);
    let frame = b.frame;
    let origin = frame.map_or([0.0; 3], |f| f.origin);
    let ds = offsets(half);
    let at = |d: f64| [c[0] + d * l[0], c[1] + d * l[1]];
    let grid = |d: f64| {
        let p = at(d);
        [origin[0] + p[0], origin[1] + p[1]]
    };
    // The LiDAR and the photo (on the grid; none without a frame).
    let float = |p: &Option<PathBuf>| -> Option<Arc<crate::rasters::Pyramid>> { frame.and(p.as_ref()).and_then(|p| server.rasters.float(p).ok()) };
    let model = |pyr: Option<Arc<crate::rasters::Pyramid>>| -> Value {
        match pyr {
            Some(pyr) => json!(ds.iter().map(|&d| { let g = grid(d); pyr.levels[0].sample(g[0], g[1]).map(|z| r3(f64::from(z) - origin[2])) }).collect::<Vec<_>>()),
            None => Value::Null,
        }
    };
    let dtm = model(float(&e.dtm));
    let dsm = model(float(&e.dsm));
    let photo = match frame.and(e.photo.as_ref()).and_then(|p| server.rasters.photo(p).ok()) {
        Some(pyr) => json!(ds.iter().map(|&d| { let g = grid(d); pyr.levels[0].sample(g[0], g[1]).map(|c| c.map(|v| v.round() as u8)) }).collect::<Vec<_>>()),
        None => Value::Null,
    };
    // The built track: its mesh's surface where it is, the terrain beyond.
    let mut surface = Vec::with_capacity(ds.len());
    let mut material = Vec::with_capacity(ds.len());
    let mut terrain = Vec::with_capacity(ds.len());
    for &d in &ds {
        let p = at(d);
        let ground = t.terrain().height(p[0], p[1]);
        terrain.push(r3(ground));
        match t.render_surface(Vec3::new(p[0], p[1], st.centre.z + 5.0)) {
            Some((z, m)) => {
                surface.push(r3(z));
                material.push(material_name(m));
            }
            None => {
                surface.push(r3(ground));
                material.push("terrain");
            }
        }
    }
    // Marks across: [right, left] offsets (negative right).
    let level = st.half_width * st.bank.cos();
    let strip = t.kerb_strip(i);
    let kinds = t.kerb_kinds()[i];
    let verge = t.verge_outer(i);
    let runoff = t.runoff_at(i);
    let side = |k: usize| if k == 0 { -1.0 } else { 1.0 };
    let kerbs: Vec<Value> = (0..2)
        .map(|k| json!({ "side": SIDE_NAMES[k], "kind": kinds[k].map(|x| x.name()), "inner": r3(side(k) * level), "outer": r3(side(k) * (level + strip[k])), "height": kinds[k].map(|x| x.height()) }))
        .collect();
    let runoffs: Vec<Value> = (0..2)
        .filter_map(|k| {
            runoff[k].map(|r| {
                let from = level + strip[k];
                json!({ "side": SIDE_NAMES[k], "surface": material_name(r.material), "inner": r3(side(k) * from), "outer": r3(side(k) * (from + r.depth)) })
            })
        })
        .collect();
    let mut barriers: Vec<Value> = Vec::new();
    for w in &b.scenery.barrier {
        for d in crossings(c, l, half, &w.points) {
            barriers.push(json!({ "offset": r3(d), "kind": crate::findings::barrier_name(w.kind), "solid": w.solid, "height": w.kind.height() }));
        }
    }
    barriers.sort_by(|a, b| a["offset"].as_f64().unwrap_or(0.0).total_cmp(&b["offset"].as_f64().unwrap_or(0.0)));
    // The pit lane, where the line crosses its edges.
    let pit = t.pit_lane().and_then(|p| {
        let ps = p.stations();
        let edge = |sign: f64| ps.iter().map(|q| [q.centre.x + sign * q.half_width * q.left.x, q.centre.y + sign * q.half_width * q.left.y]).collect::<Vec<_>>();
        let mut hits: Vec<f64> = crossings(c, l, half, &edge(1.0)).into_iter().chain(crossings(c, l, half, &edge(-1.0))).collect();
        hits.sort_by(f64::total_cmp);
        (!hits.is_empty()).then(|| json!({ "edges": hits.iter().map(|&h| r3(h)).collect::<Vec<_>>() }))
    });
    Ok(json!({
        "track": e.info.id,
        "build": build.name(),
        "s": r3(st.s),
        "station": i,
        "stations": t.stations().len(),
        "length": r3(t.length()),
        "half": half,
        "step": STEP,
        "from": ds.first().copied().unwrap_or(0.0),
        "frame": frame,
        "at": frame.map(|_| grid(0.0).map(|v| (v * 100.0).round() / 100.0)),
        "left": [r3(l[0]), r3(l[1])],
        "centre_z": r3(st.centre.z),
        "bank_deg": (st.bank.to_degrees() * 100.0).round() / 100.0,
        "half_width": r3(level),
        "curvature": (st.curvature * 1e5).round() / 1e5,
        "edges": [r3(-level), r3(level)],
        "kerbs": kerbs,
        "runoff": runoffs,
        "verge": [r3(-verge[0]), r3(verge[1])],
        "barriers": barriers,
        "pit": pit,
        "dtm": dtm,
        "dsm": dsm,
        "photo": photo,
        "surface": surface,
        "material": material,
        "terrain": terrain,
    }))
}

/// `?s=&build=&half=` for the API.
pub fn route(server: &Server, e: &Entry, r: &crate::http::Request) -> Result<Value, String> {
    let build = Build::parse(r.param("build"))?;
    let s: f64 = r.param("s").ok_or("section needs s (a lap distance) ")?.parse().map_err(|_| "s: a number")?;
    let half: f64 = r.param("half").map_or(Ok(HALF), str::parse).map_err(|_| "half: a number")?;
    section(server, e, build, s, half)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_run_across_every_step() {
        let o = offsets(1.0);
        assert_eq!(o, [-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0]);
        assert_eq!(offsets(40.0).len(), 321);
        assert_eq!(offsets(0.3), [-0.25, 0.0, 0.25]);
    }

    /// A section across a station heading north-east (left to the
    /// north-west): a wall running north-south 3 m east of the centre is
    /// crossed on the right at 3 / cos 45 deg; one out of reach is not.
    #[test]
    fn crossings_along_the_left_vector() {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let (c, l) = ([10.0, 20.0], [-h, h]);
        let wall = [[13.0, 0.0], [13.0, 40.0]];
        let x = crossings(c, l, 40.0, &wall);
        assert_eq!(x.len(), 1);
        assert!((x[0] + 3.0 / h).abs() < 1e-9, "{x:?}");
        assert!(crossings(c, l, 4.0, &wall).is_empty());
        // Two crossings, nearest the centre first.
        let zig = [[5.0, 0.0], [5.0, 40.0], [16.0, 40.0], [16.0, 0.0]];
        let x = crossings(c, l, 40.0, &zig);
        assert_eq!(x.len(), 2);
        assert!((x[0] - 5.0 / h).abs() < 1e-9 && (x[1] + 6.0 / h).abs() < 1e-9, "{x:?}");
    }
}
