//! Diagnostics written for every import, into `out/track-import/<track>/`
//! (git-ignored), to look at before trusting a build:
//!
//! - `overlay.png`: the LiDAR as hillshade relief (lit from the north-west,
//!   heights exaggerated 2x), with the mapped grass edges (green), the raw
//!   OpenStreetMap outline (yellow), the built asphalt edges (cyan), the
//!   centreline (red) and the start/finish line (magenta). Edges that do
//!   not follow the relief's verges, or a centreline off the asphalt, show
//!   up here first;
//! - `intensity.png` (when the recipe uses LiDAR intensity): the same
//!   lines on the intensity (dark asphalt, bright grass, paint and kerbs),
//!   to check the measured edges against the asphalt;
//! - with the aerial photo (APE-316): `photo.png`, the lines on the photo;
//!   `photo_band.png`, on its asphalt-ness band (what the edges are
//!   measured in: dark asphalt, bright verges, lines and kerbs); and
//!   `photo_closeups.png`, 80 m squares at 0.2 m a pixel round the
//!   start/finish line and the five tightest corners, the photo above its
//!   band;
//! - `profile.svg`: elevation, bank and width along the lap;
//! - `report.txt`: the build's numbers and a checklist (loads, no
//!   self-overlap, centreline on asphalt, start line, length, heights,
//!   grade, bank, width, LiDAR coverage), each `ok`, `WARN` or `FAIL`.

use crate::build::{Built, EdgeSource};
use crate::geotiff::{Photo, Raster};
use std::fmt::Write as _;
use std::path::Path;

type P = (f64, f64);

/// A line on the grid and its colour (the kerbs' outer edges).
pub type Outline = (Vec<P>, [u8; 3]);

/// What the loaded track says about itself (from `apex_track`).
#[derive(Debug, Clone)]
pub struct TrackFacts {
    pub length: f64,
    pub stations: usize,
    /// Narrowest and widest asphalt [m].
    pub width: (f64, f64),
    /// Separate parts whose asphalt overlaps: (s1, s2, distance).
    pub asphalt_overlaps: Vec<(f64, f64, f64)>,
    /// Separate parts whose kerbs overlap (the asphalt does not).
    pub kerb_overlaps: Vec<(f64, f64, f64)>,
    /// Stations whose centre is not on asphalt or paint in the track mesh.
    pub centre_off_mesh: usize,
    /// Lowest height of the track surface [m] (z = 0 is the ground plane).
    pub z_min: f64,
    /// The pit lane: its length [m] and how many of its cross-sections'
    /// centres are not on asphalt.
    pub pit: Option<(f64, usize)>,
}

/// Everything the diagnostics look at.
#[derive(Debug)]
pub struct Inputs<'a> {
    pub name: &'a str,
    pub dtm: &'a Raster,
    /// What the terrain's heights are measured from (e.g. Ordnance Datum).
    pub datum: &'a str,
    /// What the edges are measured in besides the mapped grass: LiDAR
    /// intensity tiles, or the photo's band (empty: neither).
    pub intensity: &'a EdgeSource<'a>,
    /// The aerial photo, when the edges were measured in it.
    pub photo: Option<&'a Photo>,
    /// The raw OpenStreetMap lap, grid coordinates.
    pub outline: &'a [P],
    /// Mapped grass edge segments and closed grass areas, grid coordinates.
    pub edges: &'a [(P, P)],
    pub grass: &'a [Vec<P>],
    pub built: &'a Built,
    /// Lines describing the lap's ways and how they were found.
    pub lap: &'a [String],
    /// Outline points outside the recipe's bbox.
    pub outside_bbox: usize,
    /// The loaded track, or why it did not load.
    pub track: &'a Result<TrackFacts, String>,
    /// The pit lane as built, and whether the recipe wants one.
    pub pit: Option<&'a crate::pit::Built>,
    pub pit_wanted: bool,
    /// The kerbs' outer edges (grid) and their colours.
    pub kerbs: &'a [Outline],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Status {
    Ok,
    Warn,
    Fail,
}

/// The checklist: (status, line).
pub fn checklist(i: &Inputs) -> Vec<(Status, String)> {
    use Status::{Fail, Ok, Warn};
    let b = i.built;
    let mut out = Vec::new();
    let mut add = |ok: Status, text: String| out.push((ok, text));
    match i.track {
        Result::Ok(t) => {
            add(Ok, format!("loads: {:.0} m lap, {} stations, asphalt {:.1} .. {:.1} m wide", t.length, t.stations, t.width.0, t.width.1));
            if t.asphalt_overlaps.is_empty() {
                add(Ok, "no self-overlap: separate parts of the asphalt never meet".into());
            } else {
                add(Fail, format!("self-overlap: asphalt of separate parts overlaps at (s1, s2, distance) {:.0?}", t.asphalt_overlaps));
            }
            if !t.kerb_overlaps.is_empty() {
                add(Warn, format!("kerbs of separate parts overlap at {:.0?}", t.kerb_overlaps));
            }
            if t.centre_off_mesh == 0 {
                add(Ok, "track mesh: asphalt under the centreline all round".into());
            } else {
                add(Fail, format!("track mesh: {} stations with no asphalt under the centreline", t.centre_off_mesh));
            }
            if t.z_min >= 0.0 {
                add(Ok, format!("heights: track at or above the z = 0 ground plane (lowest {:.2} m)", t.z_min));
            } else {
                add(Fail, format!("heights: track dips to {:.2} m, below the renderer's z = 0 ground plane", t.z_min));
            }
        }
        Err(e) => add(Fail, format!("loads: {e}")),
    }
    match (i.pit, i.track) {
        (Some(p), Result::Ok(TrackFacts { pit: Some((length, off)), .. })) => {
            let gap = p.min_gap.map_or(String::new(), |g| format!("; {g:.1} m or more from the lap's asphalt beside it"));
            add(if *off == 0 { Ok } else { Fail }, format!("pit lane: {length:.0} m, {:.1} m wide, asphalt along its centreline {}{gap}", p.width, if *off == 0 { "all the way".to_string() } else { format!("except at {off} stations") }));
            if p.min_gap.is_some_and(|g| g < crate::pit::WALL_ROOM - 0.05) {
                add(Warn, format!("pit lane: runs within {:.1} m of the lap's asphalt (no room for a pit wall)", crate::pit::WALL_ROOM));
            }
        }
        (None, _) if i.pit_wanted => add(Warn, "pit lane: none found in OpenStreetMap".into()),
        _ => {}
    }

    // Centreline against the mapped grass.
    let inside = b.stations.iter().filter(|s| i.grass.iter().any(|g| inside(g, (s[0], s[1])))).count();
    let nearest = b.stations.iter().map(|s| i.edges.iter().map(|&(a, c)| segment_distance((s[0], s[1]), a, c)).fold(f64::MAX, f64::min)).fold(f64::MAX, f64::min);
    let near_limit = 0.25 * b.width;
    let on = if i.edges.is_empty() {
        (Warn, "centreline on asphalt: no mapped grass to check it against".to_string())
    } else if inside > 0 {
        (Fail, format!("centreline on asphalt: {inside} of {} stations lie inside mapped grass", b.stations.len()))
    } else if nearest < near_limit {
        (Warn, format!("centreline on asphalt: outside mapped grass, but comes within {nearest:.1} m of a grass edge (under a quarter of the {:.1} m width)", b.width))
    } else {
        (Ok, format!("centreline on asphalt: never inside mapped grass; nearest grass edge {nearest:.1} m"))
    };
    add(on.0, on.1);

    add(if b.start_miss <= 5.0 { Ok } else { Warn }, format!("start/finish line {:.1} m from the requested point", b.start_miss));
    let raw: f64 = (0..i.outline.len()).map(|k| dist(i.outline[k], i.outline[(k + 1) % i.outline.len()])).sum();
    let built_len = b.stations.len() as f64;
    let diff = (built_len - raw) / raw;
    add(if diff.abs() <= 0.03 { Ok } else { Warn }, format!("length {built_len:.0} m built, {raw:.0} m mapped ({:+.1} %)", 100.0 * diff));
    let col = |k: usize| b.stations.iter().map(|s| s[k]).collect::<Vec<_>>();
    let (z_lo, z_hi) = min_max(&col(2));
    add(Ok, format!("elevation range {:.1} m ({:.1} .. {:.1} m above {})", z_hi - z_lo, z_lo, z_hi, i.datum));
    add(if b.max_grade <= 0.25 { Ok } else { Warn }, format!("steepest grade {:.1} %", 100.0 * b.max_grade));
    let (bank_lo, bank_hi) = min_max(&col(3));
    add(if bank_lo.abs().max(bank_hi.abs()) <= 12.0 { Ok } else { Warn }, format!("bank {bank_lo:+.1} .. {bank_hi:+.1} deg"));
    let (w_lo, w_hi) = min_max(&col(4));
    add(if (6.0..=25.0).contains(&w_lo) && w_hi <= 25.0 { Ok } else { Warn }, format!("width {w_lo:.1} .. {w_hi:.1} m (typical {:.1} m)", b.width));
    let (both, one) = b.width_measured;
    let source = if b.width_from_recipe { "the recipe's width" } else { "interpolated" };
    let what = if b.edges_from_intensity > 0.0 {
        format!("edges found ({} {:.0} % of sides, else mapped grass)", b.edges_what, 100.0 * b.edges_from_intensity)
    } else {
        "mapped grass".to_string()
    };
    add(
        if both >= 0.3 { Ok } else { Warn },
        format!("width measured: {what} on both sides at {:.0} % of the lap, one side {:.0} %; elsewhere {source}", 100.0 * both, 100.0 * one),
    );
    if let Some(alone) = b.edges_from_grass_alone {
        add(
            if b.edges_found >= alone { Ok } else { Warn },
            format!(
                "edges found at {:.0} % of station sides ({} {:.0} %, mapped grass {:.0} %); mapped grass alone {:.0} %",
                100.0 * b.edges_found,
                b.edges_what,
                100.0 * b.edges_from_intensity,
                100.0 * (b.edges_found - b.edges_from_intensity),
                100.0 * alone
            ),
        );
    }
    add(if b.fit_residual <= 0.3 { Ok } else { Warn }, format!("surface plane fit residual up to {:.0} mm", 1e3 * b.fit_residual));
    add(if b.missing_ground == 0 { Ok } else { Warn }, format!("LiDAR coverage: {} ground samples outside the tile", b.missing_ground));
    add(if i.outside_bbox == 0 { Ok } else { Warn }, format!("bbox: {} outline points outside it", i.outside_bbox));
    out
}

/// Writes overlay.png, profile.svg and report.txt into `dir`; returns the
/// checklist.
pub fn write(dir: &Path, i: &Inputs, build_report: &[String]) -> Result<Vec<(Status, String)>, String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let save = |name: &str, bytes: &[u8]| std::fs::write(dir.join(name), bytes).map_err(|e| format!("{}: {e}", dir.join(name).display()));
    save("overlay.png", &overlay(i, Background::Relief))?;
    match i.photo {
        Some(photo) => {
            save("photo.png", &overlay(i, Background::Photo(photo)))?;
            save("photo_band.png", &overlay(i, Background::Band(crate::photo::BAND_WHITE)))?;
            save("photo_closeups.png", &closeups(i, photo))?;
        }
        None if !i.intensity.is_empty() => save("intensity.png", &overlay(i, Background::Band(INTENSITY_WHITE)))?,
        None => {}
    }
    save("profile.svg", profile(i.name, &i.built.stations).as_bytes())?;
    let checks = checklist(i);
    let mut t = String::new();
    let _ = writeln!(t, "{}: import diagnostics\n", i.name);
    let _ = writeln!(t, "Lap:");
    for l in i.lap {
        let _ = writeln!(t, "  {l}");
    }
    let _ = writeln!(t, "\nBuild:");
    for l in build_report {
        let _ = writeln!(t, "  {l}");
    }
    let _ = writeln!(t, "\nChecklist:");
    for (s, l) in &checks {
        let _ = writeln!(t, "  {} {l}", tag(*s));
    }
    let _ = writeln!(t, "\noverlay.png: hillshade of the LiDAR; green mapped grass edges, yellow raw OpenStreetMap outline,");
    let _ = writeln!(t, "cyan built asphalt edges, red centreline, magenta start/finish line, orange pit lane. North up.");
    if i.photo.is_some() {
        let _ = writeln!(t, "photo.png: the same lines on the aerial photo; photo_band.png: on its asphalt-ness band (dark asphalt,");
        let _ = writeln!(t, "bright verges, lines and kerbs), where the edges are measured. photo_closeups.png: 80 m round the");
        let _ = writeln!(t, "start/finish line and the five tightest corners (left to right, by distance along the lap), photo above band.");
    } else if !i.intensity.is_empty() {
        let _ = writeln!(t, "intensity.png: the same lines on the LiDAR intensity (dark asphalt, bright grass, paint and kerbs).");
    }
    save("report.txt", t.as_bytes())?;
    Ok(checks)
}

pub fn tag(s: Status) -> &'static str {
    match s {
        Status::Ok => "[ok]  ",
        Status::Warn => "[WARN]",
        Status::Fail => "[FAIL]",
    }
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn min_max(v: &[f64]) -> (f64, f64) {
    v.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &x| (lo.min(x), hi.max(x)))
}

/// Point in polygon (even-odd), the polygon closed or not.
fn inside(poly: &[P], p: P) -> bool {
    let n = poly.len();
    let mut c = false;
    for k in 0..n {
        let (a, b) = (poly[k], poly[(k + 1) % n]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) {
            c = !c;
        }
    }
    c
}

fn segment_distance(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    dist(p, (a.0 + t * dx, a.1 + t * dy))
}

// ---- overlay ----

struct Canvas {
    w: usize,
    h: usize,
    rgb: Vec<u8>,
    /// Grid position of the top-left corner and metres per pixel.
    x0: f64,
    y1: f64,
    scale: f64,
}

impl Canvas {
    fn px(&self, p: P) -> (f64, f64) {
        ((p.0 - self.x0) / self.scale, (self.y1 - p.1) / self.scale)
    }

    fn dot(&mut self, x: i64, y: i64, c: [u8; 3]) {
        if x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h {
            let k = 3 * (y as usize * self.w + x as usize);
            self.rgb[k..k + 3].copy_from_slice(&c);
        }
    }

    /// A line `thick` pixels wide between grid points.
    fn line(&mut self, a: P, b: P, c: [u8; 3], thick: i64) {
        let ((ax, ay), (bx, by)) = (self.px(a), self.px(b));
        let steps = (bx - ax).abs().max((by - ay).abs()).ceil().max(1.0) as usize;
        let r = thick / 2;
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let (x, y) = ((ax + (bx - ax) * t).round() as i64, (ay + (by - ay) * t).round() as i64);
            for dy in -r..=thick - 1 - r {
                for dx in -r..=thick - 1 - r {
                    self.dot(x + dx, y + dy, c);
                }
            }
        }
    }

    fn polyline(&mut self, p: &[P], closed: bool, c: [u8; 3], thick: i64) {
        let n = p.len();
        let segments = if closed { n } else { n.saturating_sub(1) };
        for k in 0..segments {
            self.line(p[k], p[(k + 1) % n], c, thick);
        }
    }
}

/// Largest overlay side [px]; bigger areas get more metres per pixel.
const MAX_SIDE: f64 = 2400.0;
/// Intensity drawn white at and above this (grass reads ~150-500, asphalt ~40).
const INTENSITY_WHITE: f64 = 500.0;
/// Relief around the track [m].
const OVERLAY_MARGIN: f64 = 60.0;

/// What the lines are drawn on.
#[derive(Clone, Copy)]
enum Background<'a> {
    /// The LiDAR hillshade.
    Relief,
    /// The edge source's band, white at this value.
    Band(f64),
    /// The aerial photo.
    Photo(&'a Photo),
}

/// The lines over the whole track.
fn overlay(i: &Inputs, bg: Background) -> Vec<u8> {
    let st = &i.built.stations;
    let (x_lo, x_hi) = min_max(&st.iter().map(|s| s[0]).collect::<Vec<_>>());
    let (y_lo, y_hi) = min_max(&st.iter().map(|s| s[1]).collect::<Vec<_>>());
    let (x0, y1) = (x_lo - OVERLAY_MARGIN, y_hi + OVERLAY_MARGIN);
    let (span_x, span_y) = (x_hi - x_lo + 2.0 * OVERLAY_MARGIN, y_hi - y_lo + 2.0 * OVERLAY_MARGIN);
    // The photo's finer than the LiDAR's 1 m: down to the side's limit.
    let floor = if matches!(bg, Background::Relief) || i.photo.is_none() { 1.0 } else { 0.0 };
    let scale = (span_x.max(span_y) / MAX_SIDE).max(floor);
    let (w, h) = ((span_x / scale).ceil() as usize, (span_y / scale).ceil() as usize);
    png(w, h, &draw(i, bg, Canvas { w, h, rgb: vec![0; 3 * w * h], x0, y1, scale }).rgb)
}

/// A closeup's side [m] and pixel [m].
const CLOSEUP: f64 = 80.0;
const CLOSEUP_PIXEL: f64 = 0.2;
/// Tight corners at least this far apart along the lap [m].
const CORNER_APART: f64 = 150.0;

/// The start/finish line and the five tightest corners (the sharpest
/// heading change over 40 m, at least CORNER_APART apart), by distance:
/// the photo above its band, side by side.
fn closeups(i: &Inputs, photo: &Photo) -> Vec<u8> {
    let st = &i.built.stations;
    let n = st.len();
    let heading = |k: usize| {
        let (a, b) = (st[(k + n - 1) % n], st[(k + 1) % n]);
        (b[1] - a[1]).atan2(b[0] - a[0])
    };
    let turn = |k: usize| {
        let d = heading((k + 20) % n) - heading((k + n - 20) % n);
        (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
    };
    let mut by_turn: Vec<(f64, usize)> = (0..n).map(|k| (turn(k).abs(), k)).collect();
    by_turn.sort_by(|a, b| b.0.total_cmp(&a.0));
    let apart = |a: usize, b: usize| a.abs_diff(b).min(n - a.abs_diff(b)) as f64 >= CORNER_APART;
    let mut picks = vec![0usize];
    for &(_, k) in &by_turn {
        if picks.len() == 6 {
            break;
        }
        if picks.iter().all(|&p| apart(p, k)) {
            picks.push(k);
        }
    }
    picks.sort_unstable();
    let side = (CLOSEUP / CLOSEUP_PIXEL).round() as usize;
    let (w, h) = (side * picks.len(), 2 * side);
    let mut sheet = vec![0u8; 3 * w * h];
    for (col, &k) in picks.iter().enumerate() {
        for (row, bg) in [Background::Photo(photo), Background::Band(crate::photo::BAND_WHITE)].into_iter().enumerate() {
            let (x0, y1) = (st[k][0] - 0.5 * CLOSEUP, st[k][1] + 0.5 * CLOSEUP);
            let c = draw(i, bg, Canvas { w: side, h: side, rgb: vec![0; 3 * side * side], x0, y1, scale: CLOSEUP_PIXEL });
            for y in 0..side {
                let at = 3 * ((row * side + y) * w + col * side);
                sheet[at..at + 3 * side].copy_from_slice(&c.rgb[3 * y * side..3 * (y + 1) * side]);
            }
        }
    }
    png(w, h, &sheet)
}

/// The background and the lines on canvas `c`.
fn draw(i: &Inputs, bg: Background, mut c: Canvas) -> Canvas {
    let st = &i.built.stations;
    let (w, h, x0, y1, scale) = (c.w, c.h, c.x0, c.y1, c.scale);
    // Hillshade: light from the north-west, 45 degrees up.
    let light = {
        let v = (-1.0f64, 1.0f64, std::f64::consts::SQRT_2);
        let l = (v.0 * v.0 + v.1 * v.1 + v.2 * v.2).sqrt();
        (v.0 / l, v.1 / l, v.2 / l)
    };
    let d = scale.max(1.0);
    for py in 0..h {
        for px in 0..w {
            let (x, y) = (x0 + (px as f64 + 0.5) * scale, y1 - (py as f64 + 0.5) * scale);
            match bg {
                Background::Band(white) => {
                    let col = match i.intensity.rasters.iter().find_map(|r| r.sample(x, y)) {
                        Some(v) => {
                            let g = (255.0 * v / white).clamp(0.0, 255.0) as u8;
                            [g, g, g]
                        }
                        None => [20, 30, 70],
                    };
                    c.dot(px as i64, py as i64, col);
                    continue;
                }
                Background::Photo(photo) => {
                    c.dot(px as i64, py as i64, photo.at(x, y).unwrap_or([20, 30, 70]));
                    continue;
                }
                Background::Relief => {}
            }
            let shade = (|| {
                let (e, wv, n, s) = (i.dtm.sample(x + d, y)?, i.dtm.sample(x - d, y)?, i.dtm.sample(x, y + d)?, i.dtm.sample(x, y - d)?);
                let (gx, gy) = (2.0 * (e - wv) / (2.0 * d), 2.0 * (n - s) / (2.0 * d));
                let len = (gx * gx + gy * gy + 1.0).sqrt();
                Some(((-gx * light.0 - gy * light.1 + light.2) / len).clamp(0.0, 1.0))
            })();
            let col = match shade {
                Some(v) => {
                    let g = (40.0 + 200.0 * v) as u8;
                    [g, g, g]
                }
                None => [20, 30, 70],
            };
            c.dot(px as i64, py as i64, col);
        }
    }

    for &(a, b) in i.edges {
        c.line(a, b, [40, 200, 60], 1);
    }
    c.polyline(i.outline, true, [240, 220, 40], 1);
    let n = st.len();
    let normal = |k: usize| {
        let (a, b) = (st[(k + n - 2) % n], st[(k + 2) % n]);
        let (tx, ty) = (b[0] - a[0], b[1] - a[1]);
        let l = tx.hypot(ty).max(1e-9);
        (-ty / l, tx / l)
    };
    let side = |sign: f64| -> Vec<P> {
        (0..n)
            .map(|k| {
                let (l, s) = (normal(k), st[k]);
                (s[0] + sign * 0.5 * s[4] * l.0, s[1] + sign * 0.5 * s[4] * l.1)
            })
            .collect()
    };
    c.polyline(&side(1.0), true, [40, 220, 240], 1);
    c.polyline(&side(-1.0), true, [40, 220, 240], 1);
    if let Some(p) = i.pit {
        for sign in [1.0, -1.0] {
            let edge: Vec<P> = (0..p.centre.len()).map(|k| (p.centre[k].0 + sign * p.half[k] * p.lefts[k].0, p.centre[k].1 + sign * p.half[k] * p.lefts[k].1)).collect();
            c.polyline(&edge, false, [250, 150, 30], 1);
        }
        c.polyline(&p.centre, false, [250, 150, 30], 2);
    }
    for (line, color) in i.kerbs {
        c.polyline(line, false, *color, 1);
    }
    let centre: Vec<P> = st.iter().map(|s| (s[0], s[1])).collect();
    c.polyline(&centre, true, [230, 40, 40], 2);
    if n > 0 {
        let (l, s) = (normal(0), st[0]);
        let r = 0.5 * s[4] + 6.0;
        c.line((s[0] - r * l.0, s[1] - r * l.1), (s[0] + r * l.0, s[1] + r * l.1), [240, 40, 240], 3);
    }
    c
}

// ---- PNG (stored deflate: no compression, no dependencies) ----

fn crc32(bytes: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in bytes {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
        }
    }
    !c
}

fn adler32(bytes: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in bytes.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

/// An 8-bit RGB PNG.
pub fn png(w: usize, h: usize, rgb: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity(h * (3 * w + 1));
    for row in rgb.chunks(3 * w) {
        raw.push(0); // filter: none
        raw.extend_from_slice(row);
    }
    let mut z = vec![0x78, 0x01];
    let blocks: Vec<&[u8]> = raw.chunks(65_535).collect();
    for (k, block) in blocks.iter().enumerate() {
        z.push(u8::from(k + 1 == blocks.len()));
        let len = block.len() as u16;
        z.extend(len.to_le_bytes());
        z.extend((!len).to_le_bytes());
        z.extend_from_slice(block);
    }
    z.extend(adler32(&raw).to_be_bytes());

    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut chunk = |kind: &[u8; 4], data: &[u8]| {
        out.extend((data.len() as u32).to_be_bytes());
        let mut body = kind.to_vec();
        body.extend_from_slice(data);
        out.extend_from_slice(&body);
        out.extend(crc32(&body).to_be_bytes());
    };
    let mut ihdr = Vec::new();
    ihdr.extend((w as u32).to_be_bytes());
    ihdr.extend((h as u32).to_be_bytes());
    ihdr.extend([8, 2, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    out
}

// ---- profile plots ----

/// A step of 1, 2 or 5 x 10^k giving about `count` ticks over `span`.
fn tick_step(span: f64, count: f64) -> f64 {
    let raw = (span / count).max(1e-9);
    let p = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * p).find(|&s| s >= raw).unwrap_or(10.0 * p)
}

/// Elevation (from the start line), bank and width against distance.
fn profile(name: &str, st: &[[f64; 5]]) -> String {
    let (w, panel, left, top, gap) = (1000.0, 180.0, 60.0, 40.0, 40.0);
    let plot_w = w - left - 20.0;
    let length = st.len() as f64;
    let z0 = st.first().map_or(0.0, |s| s[2]);
    let series: [(&str, Vec<f64>, &str); 3] = [
        ("elevation from the start line [m]", st.iter().map(|s| s[2] - z0).collect(), "#c0392b"),
        ("bank [deg], + raises the left edge", st.iter().map(|s| s[3]).collect(), "#2471a3"),
        ("width [m]", st.iter().map(|s| s[4]).collect(), "#1e8449"),
    ];
    let h = top + 3.0 * (panel + gap);
    let mut t = String::new();
    let _ = writeln!(t, r#"<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="sans-serif" font-size="11">"#);
    let _ = writeln!(t, r##"<rect width="100%" height="100%" fill="#ffffff"/>"##);
    let _ = writeln!(t, r#"<text x="{left}" y="22" font-size="14">{} along the lap ({length:.0} m)</text>"#, escape(name));
    let x_step = tick_step(length, 10.0);
    for (k, (label, v, colour)) in series.iter().enumerate() {
        let y0 = top + k as f64 * (panel + gap);
        let (mut lo, mut hi) = min_max(v);
        if hi - lo < 1e-6 {
            lo -= 1.0;
            hi += 1.0;
        }
        let pad = 0.05 * (hi - lo);
        let (lo, hi) = (lo - pad, hi + pad);
        let sx = |s: f64| left + plot_w * s / length.max(1.0);
        let sy = |y: f64| y0 + panel * (hi - y) / (hi - lo);
        let _ = writeln!(t, r##"<rect x="{left}" y="{y0}" width="{plot_w}" height="{panel}" fill="none" stroke="#888"/>"##);
        let _ = writeln!(t, r#"<text x="{}" y="{}">{}</text>"#, left + 4.0, y0 - 4.0, escape(label));
        let y_step = tick_step(hi - lo, 5.0);
        let mut y = (lo / y_step).ceil() * y_step;
        while y <= hi {
            let py = sy(y);
            let _ = writeln!(t, r##"<line x1="{left}" y1="{py:.1}" x2="{}" y2="{py:.1}" stroke="#ddd"/><text x="{}" y="{:.1}" text-anchor="end">{}</text>"##, left + plot_w, left - 4.0, py + 4.0, fmt_tick(y, y_step));
            y += y_step;
        }
        let mut s = 0.0;
        while s <= length {
            let px = sx(s);
            let _ = writeln!(t, r##"<line x1="{px:.1}" y1="{y0}" x2="{px:.1}" y2="{}" stroke="#eee"/><text x="{px:.1}" y="{}" text-anchor="middle">{s:.0}</text>"##, y0 + panel, y0 + panel + 13.0);
            s += x_step;
        }
        if lo < 0.0 && hi > 0.0 {
            let _ = writeln!(t, r##"<line x1="{left}" y1="{0:.1}" x2="{1}" y2="{0:.1}" stroke="#999" stroke-dasharray="4 3"/>"##, sy(0.0), left + plot_w);
        }
        let mut path = String::new();
        for (j, y) in v.iter().enumerate() {
            let _ = write!(path, "{}{:.1},{:.1}", if j == 0 { "M" } else { " L" }, sx(j as f64), sy(*y));
        }
        let _ = writeln!(t, r#"<path d="{path}" fill="none" stroke="{colour}" stroke-width="1.5"/>"#);
    }
    let _ = writeln!(t, r#"<text x="{}" y="{}" text-anchor="middle">distance from the start/finish line [m]</text>"#, left + 0.5 * plot_w, h - 6.0);
    let _ = writeln!(t, "</svg>");
    t
}

fn fmt_tick(v: f64, step: f64) -> String {
    // No "-0" from rounding.
    let v = if v.abs() < 1e-6 * step { 0.0 } else { v };
    if step >= 1.0 { format!("{v:.0}") } else { format!("{v:.1}") }
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_has_valid_checksums() {
        assert_eq!(crc32(b"IEND"), 0xAE42_6082);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
        let p = png(2, 1, &[255, 0, 0, 0, 255, 0]);
        assert_eq!(&p[..8], b"\x89PNG\r\n\x1a\n");
        assert!(p.ends_with(&[0, 0, 0, 0, b'I', b'E', b'N', b'D', 0xAE, 0x42, 0x60, 0x82]));
        // A large image spans several stored blocks.
        let big = png(300, 300, &vec![7; 300 * 300 * 3]);
        assert!(big.len() > 300 * 300 * 3);
    }

    #[test]
    fn geometry_helpers() {
        let square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        assert!(inside(&square, (5.0, 5.0)) && !inside(&square, (15.0, 5.0)));
        assert!((segment_distance((5.0, 3.0), (0.0, 0.0), (10.0, 0.0)) - 3.0).abs() < 1e-12);
        assert!((segment_distance((-4.0, 3.0), (0.0, 0.0), (10.0, 0.0)) - 5.0).abs() < 1e-12);
        assert_eq!(tick_step(1900.0, 10.0), 200.0);
        assert_eq!(tick_step(3.0, 5.0), 1.0);
    }

    /// A 100 m square lap, 10 m wide, with grass mapped either side; then
    /// with a grass area over part of it and the track failing to load.
    #[test]
    fn checklist_flags_a_centreline_on_grass() {
        use crate::build::Heightmap;
        let mut stations = Vec::new();
        for side in 0..4 {
            for k in 0..100 {
                let t = f64::from(k);
                let (x, y) = match side {
                    0 => (t, 0.0),
                    1 => (100.0, t),
                    2 => (100.0 - t, 100.0),
                    _ => (0.0, 100.0 - t),
                };
                stations.push([x, y, 50.0, 0.0, 10.0]);
            }
        }
        let built = Built {
            knots: Vec::new(),
            profile: Vec::new(),
            width: 10.0,
            width_measured: (1.0, 0.0),
            width_from_recipe: false,
            edges_from_intensity: 0.0,
            edges_found: 1.0,
            edges_what: "nothing",
            edges_from_grass_alone: None,
            origin: (0.0, 0.0, 40.0),
            heightmap: Heightmap { origin: (0.0, 0.0), cell: 2.0, cols: 1, rows: 1, z: vec![0] },
            report: Vec::new(),
            stations,
            start_miss: 0.2,
            max_grade: 0.01,
            fit_residual: 0.05,
            missing_ground: 0,
            forced_edges_set: Vec::new(),
            provenance: Default::default(),
            elevation: Vec::new(),
            lift: crate::elevation::Lift::none(),
        };
        let dtm = Raster { cols: 1, rows: 1, origin: (0.0, 0.0), pixel: (1.0, 1.0), data: vec![0.0], nodata: None, epsg: Some(27700) };
        let ring = |r: f64| vec![(50.0 - r, 50.0 - r), (50.0 + r, 50.0 - r), (50.0 + r, 50.0 + r), (50.0 - r, 50.0 + r), (50.0 - r, 50.0 - r)];
        let (inner, outer) = (ring(45.0), ring(55.0));
        let edges: Vec<(P, P)> = [&inner, &outer].iter().flat_map(|r| (1..r.len()).map(|k| (r[k - 1], r[k])).collect::<Vec<_>>()).collect();
        let outline: Vec<P> = built.stations.iter().map(|s| (s[0], s[1])).collect();
        let facts = Result::Ok(TrackFacts { length: 400.0, stations: 400, width: (10.0, 10.0), asphalt_overlaps: Vec::new(), kerb_overlaps: Vec::new(), centre_off_mesh: 0, z_min: 10.0, pit: None });
        let grass = vec![inner.clone()];
        let mut i = Inputs { name: "square", dtm: &dtm, datum: "Ordnance Datum",
            intensity: &EdgeSource::NONE, photo: None, outline: &outline, edges: &edges, grass: &grass, built: &built, lap: &[], outside_bbox: 0, track: &facts, pit: None, pit_wanted: false, kerbs: &[] };
        let checks = checklist(&i);
        assert!(checks.iter().all(|(s, _)| *s == Status::Ok), "{checks:?}");

        let patch = vec![vec![(40.0, -5.0), (60.0, -5.0), (60.0, 5.0), (40.0, 5.0)]];
        i.grass = &patch;
        let failed = Result::Err("bad file".to_string());
        i.track = &failed;
        let checks = checklist(&i);
        let fails: Vec<&String> = checks.iter().filter(|(s, _)| *s == Status::Fail).map(|(_, l)| l).collect();
        assert_eq!(fails.len(), 2, "{checks:?}");
        assert!(fails[0].contains("bad file") && fails[1].contains("20 of 400 stations"), "{fails:?}");
    }

    #[test]
    fn profile_draws_three_panels() {
        let st: Vec<[f64; 5]> = (0..100).map(|k| [0.0, 0.0, 50.0 + 0.1 * k as f64, -2.0, 10.0]).collect();
        let svg = profile("A & B", &st);
        assert_eq!(svg.matches("<path").count(), 3);
        assert!(svg.contains("A &amp; B") && svg.trim_end().ends_with("</svg>"));
    }
}
