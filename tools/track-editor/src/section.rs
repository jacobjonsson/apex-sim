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

/// `section TRACK S [--build current|preview] [--half 20] [--png OUT]`
/// (APE-421): the cross-section as text, a line every 0.5 m (offset, the
/// LiDAR's ground and surface, the photo's luma and asphalt-ness, the
/// built surface and its material), then what crosses it; `--png` also
/// draws it as the browser's chart.
pub fn cli(server: &Server, e: &Entry, a: &crate::cli::Args) -> Result<(), String> {
    a.only(&["--build", "--half", "--png"])?;
    let v = a.positional.get(1).ok_or("section needs a lap distance: section TRACK S [--half 20] [--png OUT]")?;
    let s: f64 = v.parse().map_err(|_| format!("{v:?}: a lap distance [m]"))?;
    let half = a.num("--half")?.unwrap_or(20.0);
    let build = Build::parse(a.get("--build"))?;
    let j = section(server, e, build, s, half)?;
    let sec = Parsed::of(&j, e.band);
    let f2 = |v: Option<f64>| v.map_or(format!("{:>7}", "-"), |x| format!("{x:>7.2}"));
    outln!(
        "{} {} build: s {:.1} m (station {} of {}, lap {:.1} m), bank {:.2} deg, curvature {:.5} 1/m, centre z {:.2} m",
        e.info.id,
        build.name(),
        j["s"].as_f64().unwrap_or(s),
        j["station"],
        j["stations"],
        j["length"].as_f64().unwrap_or(0.0),
        j["bank_deg"].as_f64().unwrap_or(0.0),
        j["curvature"].as_f64().unwrap_or(0.0),
        j["centre_z"].as_f64().unwrap_or(0.0)
    );
    if let (Some(at), Some(l)) = (j["at"].as_array(), j["left"].as_array()) {
        outln!("  centre E {} N {}; left is ({}, {}) on the grid: offset d is at E + d * {}, N + d * {}", at[0], at[1], l[0], l[1], l[0], l[1]);
    }
    outln!("  heights z up in the track frame [m]; offset left + (the left side at the top); luma 0-255; asph the photo's asphalt-ness band (asphalt up to ~12, verges more)");
    outln!("  offset     dtm     dsm  dsm-dtm  luma   asph  surface  material");
    for k in (0..sec.d.len()).rev() {
        let d = sec.d[k];
        if ((2.0 * d).round() - 2.0 * d).abs() > 1e-6 {
            continue;
        }
        let over = sec.dsm[k].zip(sec.dtm[k]).map(|(a, b)| a - b);
        let (luma, asph) = match sec.photo[k] {
            Some(c) => (format!("{:>5.0}", luma(c)), format!("{:>6.1}", (sec.band)(c))),
            None => (format!("{:>5}", "-"), format!("{:>6}", "-")),
        };
        outln!("  {d:>+6.1} {} {} {}  {luma} {asph}  {:>7.2}  {}", f2(sec.dtm[k]), f2(sec.dsm[k]), f2(over), sec.surface[k], sec.material[k]);
    }
    let num = |v: &Value| v.as_f64().map_or("-".to_string(), |x| format!("{x:+.2}"));
    let edges = j["edges"].as_array().cloned().unwrap_or_default();
    if edges.len() == 2 {
        outln!("edges: left {}, right {} (asphalt {:.2} m wide, level)", num(&edges[1]), num(&edges[0]), edges[1].as_f64().unwrap_or(0.0) - edges[0].as_f64().unwrap_or(0.0));
    }
    let kerbs: Vec<String> = j["kerbs"]
        .as_array()
        .into_iter()
        .flatten()
        .rev()
        .map(|k| {
            let strip = (k["outer"].as_f64().unwrap_or(0.0) - k["inner"].as_f64().unwrap_or(0.0)).abs();
            match k["kind"].as_str() {
                Some(kind) => format!("{} {kind} {} .. {} ({strip:.2} m)", k["side"].as_str().unwrap_or("?"), num(&k["inner"]), num(&k["outer"])),
                None => format!("{} none (grass strip {strip:.2} m, to {})", k["side"].as_str().unwrap_or("?"), num(&k["outer"])),
            }
        })
        .collect();
    outln!("kerbs: {}", kerbs.join("; "));
    let runoff: Vec<String> =
        j["runoff"].as_array().into_iter().flatten().map(|r| format!("{} {} {} .. {}", r["side"].as_str().unwrap_or("?"), r["surface"].as_str().unwrap_or("?"), num(&r["inner"]), num(&r["outer"]))).collect();
    outln!("run-off: {}", if runoff.is_empty() { "none (grass verge)".to_string() } else { runoff.join("; ") });
    if let Some(v) = j["verge"].as_array() {
        outln!("verge out to: left {}, right {}", num(&v[1]), num(&v[0]));
    }
    let barriers: Vec<String> = j["barriers"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|b| format!("{} {} ({}{:.1} m high)", num(&b["offset"]), b["kind"].as_str().unwrap_or("?"), if b["solid"] == Value::Bool(true) { "solid, " } else { "" }, b["height"].as_f64().unwrap_or(0.0)))
        .collect();
    outln!("barriers crossed: {}", if barriers.is_empty() { "none within reach".to_string() } else { barriers.join("; ") });
    if let Some(p) = j["pit"]["edges"].as_array() {
        outln!("pit lane edges: {}", p.iter().map(num).collect::<Vec<_>>().join(", "));
    }
    if let Some(out) = a.get("--png") {
        let out = std::path::Path::new(out);
        let c = chart(&j, &sec);
        crate::util::write_atomic(out, &crate::tiles::png_rgba(c.w, c.h, &c.rgba))?;
        outln!("chart: {} ({} x {} px; the left side on the left, heights above, luma and asphalt-ness below, the photo's colours under them)", out.display(), c.w, c.h);
    }
    Ok(())
}

/// The section JSON's sample arrays, read once.
struct Parsed {
    d: Vec<f64>,
    dtm: Vec<Option<f64>>,
    dsm: Vec<Option<f64>>,
    photo: Vec<Option<[u8; 3]>>,
    surface: Vec<f64>,
    material: Vec<String>,
    band: fn([u8; 3]) -> f32,
}

impl Parsed {
    fn of(j: &Value, band: fn([u8; 3]) -> f32) -> Self {
        let n = j["surface"].as_array().map_or(0, Vec::len);
        let from = j["from"].as_f64().unwrap_or(0.0);
        let floats = |v: &Value| -> Vec<Option<f64>> { (0..n).map(|k| v.get(k).and_then(Value::as_f64)).collect() };
        let photo = (0..n)
            .map(|k| {
                let c = j["photo"].get(k)?.as_array()?;
                Some([c.first()?.as_u64()? as u8, c.get(1)?.as_u64()? as u8, c.get(2)?.as_u64()? as u8])
            })
            .collect();
        Self {
            d: (0..n).map(|k| from + k as f64 * STEP).collect(),
            dtm: floats(&j["dtm"]),
            dsm: floats(&j["dsm"]),
            photo,
            surface: floats(&j["surface"]).into_iter().map(|v| v.unwrap_or(0.0)).collect(),
            material: (0..n).map(|k| j["material"][k].as_str().unwrap_or("?").to_string()).collect(),
            band,
        }
    }
}

fn luma(c: [u8; 3]) -> f64 {
    0.299 * f64::from(c[0]) + 0.587 * f64::from(c[1]) + 0.114 * f64::from(c[2])
}

/// The browser's section colours (`web/inspect-logic.js`, `section.js`).
fn material_colour(m: &str) -> crate::draw::Rgba {
    match m {
        "asphalt" => [0x4b, 0x4f, 0x55, 255],
        "line" => [0xe8, 0xe8, 0xe8, 255],
        "kerb" => [0xd4, 0x47, 0x3d, 255],
        "verge" => [0x5f, 0x8f, 0x58, 255],
        "gravel" => [0xb5, 0x9b, 0x67, 255],
        "runoff" => [0x8d, 0x97, 0xa3, 255],
        _ => [0x3f, 0x6b, 0x3a, 140],
    }
}

fn barrier_colour(kind: &str) -> crate::draw::Rgba {
    use apex_track::scenery::BarrierKind as B;
    let k = [B::Wall, B::PitWall, B::GuardRail, B::TyreWall, B::CatchFence, B::Fence].into_iter().find(|k| crate::findings::barrier_name(*k) == kind);
    k.map_or([0xdd, 0xdd, 0xdd, 255], |k| crate::render::colour::barrier(k).0)
}

/// The cross-section drawn as the browser's chart, larger: heights (the
/// built surface filled by material, the ground model solid orange, the
/// surface model dashed blue, barriers as posts), the edges and kerbs'
/// outer edges, then the photo's luma and asphalt-ness, and its colours.
fn chart(j: &Value, sec: &Parsed) -> crate::draw::Canvas {
    use crate::draw::{Canvas, Rgba, text_width};
    use crate::render::colour;
    const W: usize = 1600;
    const H: usize = 1000;
    const L: f64 = 90.0;
    const R: f64 = 20.0;
    const DTM: Rgba = [0xf0, 0xa3, 0x5a, 255];
    const DSM: Rgba = [0x7f, 0xb7, 0xe6, 255];
    const BAND: Rgba = [0x7f, 0x9f, 0xc4, 255];
    const HALO: Option<Rgba> = Some([0, 0, 0, 200]);
    let (top, bottom) = (70.0, 600.0);
    let (ltop, lbottom) = (640.0, 860.0);
    let (ptop, pbottom) = (875.0, 915.0);
    let right = W as f64 - R;
    let fg: Rgba = [230, 232, 235, 255];
    let dim: Rgba = [150, 155, 160, 255];
    let grid: Rgba = [255, 255, 255, 30];
    let mut c = Canvas::new(W, H, [22, 24, 27, 255]);
    let half = j["half"].as_f64().unwrap_or(HALF);
    let x = |d: f64| L + (half - d) / (2.0 * half) * (right - L);
    // Heights: the surface and ground, the surface model within 3 m above.
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for v in sec.surface.iter().copied().chain(sec.dtm.iter().flatten().copied()) {
        lo = lo.min(v);
        hi = hi.max(v);
    }
    if !lo.is_finite() {
        (lo, hi) = (0.0, 2.0);
    }
    let reach = hi + 3.0;
    for v in sec.dsm.iter().flatten().copied().filter(|v| *v <= reach) {
        hi = hi.max(v);
    }
    if hi - lo < 2.0 {
        let m = 0.5 * (lo + hi);
        (lo, hi) = (m - 1.0, m + 1.0);
    }
    let span = hi - lo;
    let (lo, hi) = (lo - 0.08 * span, hi + 0.12 * span);
    let y = |z: f64| bottom - (z - lo) / (hi - lo) * (bottom - top);
    let title = format!("{} {} S {:.1}  BANK {:.1} DEG  LEFT <  > RIGHT", j["track"].as_str().unwrap_or(""), j["build"].as_str().unwrap_or(""), j["s"].as_f64().unwrap_or(0.0), j["bank_deg"].as_f64().unwrap_or(0.0));
    c.text(L, 12.0, 2.0, &title.to_uppercase(), fg, None);
    let mut lx = L;
    for (t, col) in [("SURFACE BY MATERIAL  ", fg), ("DTM  ", DTM), ("DSM (DASHED)  ", DSM), ("LEFT EDGE  ", colour::LEFT), ("RIGHT EDGE  ", colour::RIGHT), ("KERB OUTER (DASHED)", colour::RAISED)] {
        lx += c.text(lx, 40.0, 1.5, t, col, None);
    }
    // Height grid.
    let z_step = [0.1, 0.2, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0].into_iter().find(|s| s / (hi - lo) * (bottom - top) >= 40.0).unwrap_or(10.0);
    let mut z = (lo / z_step).ceil() * z_step;
    while z <= hi {
        c.polyline(&[[L, y(z)], [right, y(z)]], 1.0, grid);
        let label = format!("{z:.2}");
        c.text(L - 8.0 - text_width(&label, 1.5), y(z) - 5.0, 1.5, &label, dim, None);
        z += z_step;
    }
    // Offset grid: every metre (out to 20 m), labelled every 5 (10).
    let every = if half > 40.0 { 10.0 } else { 5.0 };
    let mut d = -half.floor();
    while d <= half {
        let strong = (d / every).round() * every == d;
        if strong || half <= 20.0 {
            c.polyline(&[[x(d), top], [x(d), lbottom]], 1.0, if strong { [255, 255, 255, 45] } else { grid });
        }
        if strong {
            let label = format!("{d:+.0}");
            c.text(x(d) - 0.5 * text_width(&label, 1.5), pbottom + 10.0, 1.5, &label, dim, None);
        }
        d += 1.0;
    }
    c.text(L, pbottom + 34.0, 1.5, "OFFSET FROM THE CENTRELINE (M), LEFT +", dim, None);
    // The built surface, filled by material down to the plot's foot.
    let n = sec.d.len();
    let cell = |k: usize| {
        let a = if k == 0 { x(sec.d[0]) } else { 0.5 * (x(sec.d[k - 1]) + x(sec.d[k])) };
        let b = if k + 1 < n { 0.5 * (x(sec.d[k]) + x(sec.d[k + 1])) } else { x(sec.d[k]) };
        (a.min(b), (a - b).abs())
    };
    for k in 0..n {
        let (xa, w) = cell(k);
        let yt = y(sec.surface[k]);
        c.polygon(&[[xa, bottom], [xa, yt], [xa + w, yt], [xa + w, bottom]], material_colour(&sec.material[k]));
    }
    let surf: Vec<[f64; 2]> = (0..n).map(|k| [x(sec.d[k]), y(sec.surface[k])]).collect();
    c.polyline(&surf, 1.0, [240, 240, 240, 140]);
    // The LiDAR.
    let series = |c: &mut Canvas, v: &[Option<f64>], col: Rgba, dashed: bool| {
        let mut run: Vec<[f64; 2]> = Vec::new();
        // One more than the samples, to draw the last run.
        for (d, z) in sec.d.iter().map(Some).chain([None]).zip(v.iter().copied().chain([None])) {
            match (d, z) {
                (Some(d), Some(z)) => run.push([x(*d), y(z.clamp(lo, hi))]),
                _ => {
                    if run.len() > 1 {
                        if dashed {
                            c.dashed(&run, 1.5, 6.0, 4.0, col);
                        } else {
                            c.polyline(&run, 2.0, col);
                        }
                    }
                    run.clear();
                }
            }
        }
    };
    series(&mut c, &sec.dsm, DSM, true);
    series(&mut c, &sec.dtm, DTM, false);
    // Barriers: a post from the surface to their height.
    let first = sec.d.first().copied().unwrap_or(0.0);
    for b in j["barriers"].as_array().into_iter().flatten() {
        let off = b["offset"].as_f64().unwrap_or(0.0);
        let k = ((off - first) / STEP).round().clamp(0.0, n.saturating_sub(1) as f64) as usize;
        let z = sec.surface.get(k).copied().unwrap_or(lo);
        let h = b["height"].as_f64().unwrap_or(1.0);
        let col = barrier_colour(b["kind"].as_str().unwrap_or(""));
        c.polyline(&[[x(off), y(z)], [x(off), y(z + h)]], if b["solid"] == Value::Bool(true) { 4.0 } else { 2.0 }, col);
        c.text(x(off) + 4.0, y(z + h) - 10.0, 1.0, &b["kind"].as_str().unwrap_or("").to_uppercase(), col, HALO);
    }
    // Marks: the edges, the kerbs' outer edges, the pit lane.
    let mark = |c: &mut Canvas, d: Option<f64>, col: Rgba, label: &str, dashed: bool| {
        let Some(d) = d.filter(|d| d.abs() <= half) else { return };
        let pts = [[x(d), top], [x(d), lbottom]];
        if dashed {
            c.dashed(&pts, 1.5, 4.0, 4.0, col);
        } else {
            c.polyline(&pts, 1.5, col);
        }
        if !label.is_empty() {
            c.text(x(d) - 0.5 * text_width(label, 1.5), top - 14.0, 1.5, label, col, None);
        }
    };
    mark(&mut c, j["edges"][1].as_f64(), colour::LEFT, "L", false);
    mark(&mut c, j["edges"][0].as_f64(), colour::RIGHT, "R", false);
    for k in j["kerbs"].as_array().into_iter().flatten() {
        if let Some(kind) = k["kind"].as_str() {
            mark(&mut c, k["outer"].as_f64(), if kind == "flat" { colour::FLAT } else { colour::RAISED }, "", true);
        }
    }
    for p in j["pit"]["edges"].as_array().into_iter().flatten() {
        mark(&mut c, p.as_f64(), colour::PIT, "PIT", true);
    }
    // Luma (0-255) and asphalt-ness (0 to the band's white), the photo.
    c.rect(L, ltop, right - L, lbottom - ltop, [255, 255, 255, 8]);
    let ly = |v: f64, full: f64| lbottom - (v / full).clamp(0.0, 1.0) * (lbottom - ltop);
    for (v, label) in [(0.0, "0"), (128.0, "128"), (255.0, "255")] {
        c.polyline(&[[L, ly(v, 255.0)], [right, ly(v, 255.0)]], 1.0, grid);
        c.text(L - 8.0 - text_width(label, 1.5), ly(v, 255.0) - 5.0, 1.5, label, dim, None);
    }
    let white = apex_track_import::photo::BAND_WHITE;
    let lumas: Vec<[f64; 2]> = (0..n).filter_map(|k| sec.photo[k].map(|p| [x(sec.d[k]), ly(luma(p), 255.0)])).collect();
    let bands: Vec<[f64; 2]> = (0..n).filter_map(|k| sec.photo[k].map(|p| [x(sec.d[k]), ly(f64::from((sec.band)(p)), white)])).collect();
    c.polyline(&bands, 1.5, BAND);
    c.polyline(&lumas, 1.5, fg);
    c.text(L + 6.0, ltop + 6.0, 1.5, "LUMA 0-255", fg, HALO);
    c.text(L + 6.0, ltop + 22.0, 1.5, &format!("ASPHALT-NESS 0-{white:.0}"), BAND, HALO);
    for (k, p) in sec.photo.iter().enumerate() {
        if let Some(p) = p {
            let (xa, w) = cell(k);
            c.rect(xa, ptop, w + 1.0, pbottom - ptop, [p[0], p[1], p[2], 255]);
        }
    }
    c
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
