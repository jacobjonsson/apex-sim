//! Findings (APE-412): suspicious places on a built track for a human or an
//! agent to look at, each a stretch of the lap with a kind, a severity, a
//! side, a grid point and a message. `GET /api/track/{id}/findings?build=`
//! and `track-editor findings TRACK [--build preview] [--json]`.
//!
//! What is looked at: the built track (its stations, kerbs, barriers and
//! pit lane), and the build's measurement provenance (`stations.csv` in its
//! diagnostics folder, written by the importer's build; see
//! `apex_track_import::provenance`), matched to the built stations by grid
//! point. Without that file the detectors that need it are left out and a
//! finding says so.
//!
//! The detectors work on plain station arrays ([`Lap`], [`Measured`]), so
//! the tests run on small synthetic laps. Thresholds are the constants
//! below, tuned on Zandvoort and Magny-Cours to give tens of findings, not
//! hundreds.

use crate::geometry::Built;
use crate::workspace::{Build, TrackInfo, Workspace};
use serde::Serialize;
use serde_json::{Value, json};

/// A stretch of edge with nothing measured (interpolated) this long or
/// longer is a finding [m]; this long is a failure.
const FILLED_MIN: f64 = 15.0;
const FILLED_FAIL: f64 = 60.0;
/// The built edge off the measured one by more than this (median over
/// [`OFF_WINDOW`] stations either side, of those measured) [m], where the
/// measurement agrees with itself (their median absolute deviation under
/// [`OFF_SPREAD`]; a scattered measurement says little), over a stretch at
/// least [`OFF_MIN_LENGTH`] long; this much is a failure.
const OFF_LIMIT: f64 = 0.6;
const OFF_FAIL: f64 = 1.0;
const OFF_WINDOW: usize = 7;
const OFF_SPREAD: f64 = 0.25;
const OFF_MIN_LENGTH: f64 = 10.0;
/// The width changing by more than this within [`JUMP_WITHIN`] [m]; this
/// much is a failure.
const JUMP_LIMIT: f64 = 1.0;
const JUMP_WITHIN: f64 = 10.0;
const JUMP_FAIL: f64 = 2.0;
/// A solid barrier closer to the asphalt than this (beyond the kerb) [m].
const BARRIER_CLOSE: f64 = 1.5;
/// Barriers are looked for this far beyond that, for measured edges past
/// them [m]; such a stretch counts from this long [m].
const MEASURED_REACH: f64 = 3.0;
const MEASURED_PAST_MIN: f64 = 5.0;
/// A kerb wider or narrower than the typical (median of its kind) by this
/// share of it, and at least this much [m]: info; twice that: warn.
const KERB_SHARE: f64 = 0.5;
const KERB_MIN: f64 = 0.4;
/// Second differences over this many stations either side, for the
/// elevation and bank spikes; one stands out above this many robust
/// standard deviations (1.4826 MAD) off the median, and above the floor.
const SPIKE_SPAN: usize = 3;
const SPIKE_SIGMAS: f64 = 8.0;
const Z_SPIKE_FLOOR: f64 = 0.04;
const BANK_SPIKE_FLOOR: f64 = 1.5;
/// The surface plane fit's RMS residual above this [m]; this much is a
/// failure.
const FIT_LIMIT: f64 = 0.15;
const FIT_FAIL: f64 = 0.3;
/// The pit lane's near edge closer to the lap's asphalt than this [m]
/// (away from where it joins).
const PIT_CLOSE: f64 = 1.0;

/// How bad a finding is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Info,
    Warn,
    Fail,
}

/// One finding.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Finding {
    pub id: String,
    pub kind: &'static str,
    pub severity: Severity,
    /// The stretch of the lap [m]; `s_to` below `s_from` across the line.
    pub s_from: f64,
    pub s_to: f64,
    /// `left`, `right` (in the direction of travel), or none.
    pub side: Option<&'static str>,
    /// A grid point to look at (easting, northing) [m].
    pub at: [f64; 2],
    /// The number that makes it suspicious (its unit in the message).
    pub value: f64,
    pub message: String,
}

/// The kinds, in the order the UI lists them, with what each means.
pub const KINDS: [(&str, &str); 12] = [
    ("unmeasured_edge", "edge interpolated over a gap (nothing measured)"),
    ("edge_off_measurement", "built edge far from the measured edge after smoothing"),
    ("width_off_measurement", "built width far from the measured width (both edges off)"),
    ("width_jump", "width changes fast"),
    ("edge_past_barrier", "asphalt or kerb reaching past a solid barrier"),
    ("barrier_close", "solid barrier close to the asphalt"),
    ("kerb_width", "kerb much wider or narrower than typical"),
    ("elevation_spike", "elevation kinks"),
    ("bank_spike", "bank kinks"),
    ("fit_residual", "surface plane fit leaves a large residual"),
    ("despiked", "height bridged over a spike"),
    ("pit_close", "pit lane close to the lap's asphalt"),
];

/// The lap's stations as plain arrays (index = station, ~1 m apart). Sides
/// are [left, right].
#[derive(Debug, Clone, Default)]
pub struct Lap {
    pub length: f64,
    pub s: Vec<f64>,
    /// Centre in the track frame [m].
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
    pub bank_deg: Vec<f64>,
    /// Unit vector to the left.
    pub left: Vec<[f64; 2]>,
    /// The asphalt's half-width seen from above [m].
    pub half: Vec<f64>,
    /// The strip beyond the edge (kerb or `kerb_width` of grass) [m].
    pub strip: Vec<[f64; 2]>,
    /// The frame's origin on the grid.
    pub origin: [f64; 2],
}

/// What the build measured, per lap station (see `stations.csv`).
#[derive(Debug, Clone, PartialEq)]
pub struct Measured {
    /// Edge source per side: photo, intensity, grass, hand, filled, none.
    pub src: [String; 2],
    /// The measured edge's offset from the centreline, outwards [m].
    pub off: [Option<f64>; 2],
    /// The build's smoothed half-width [m].
    pub half: f64,
    pub fit_rms: f64,
    pub despiked: bool,
    /// The limits that held the width or centre there (`band_max`,
    /// `band_min`, `shift`, `bend`, `fold`, `hand_min` joined by `+`; empty:
    /// none, or a `stations.csv` from before APE-422).
    pub limit: String,
}

/// The limits that held the width over stations `r` (each name once, in
/// the order met), for a finding's text.
fn limits_over(m: &[Option<Measured>], r: (usize, usize)) -> Vec<String> {
    let n = m.len();
    let mut names: Vec<String> = Vec::new();
    for k in 0..(r.1 + n - r.0) % n + 1 {
        if let Some(row) = &m[(r.0 + k) % n] {
            for name in row.limit.split('+').filter(|v| !v.is_empty()) {
                if !names.iter().any(|x| x == name) {
                    names.push(name.to_string());
                }
            }
        }
    }
    names
}

/// A finding's note on the limits over its stretch: " (held by the width
/// limits: band_min)", or `otherwise` where none acted.
fn limits_note(m: &[Option<Measured>], r: (usize, usize), otherwise: &str) -> String {
    let names = limits_over(m, r);
    if names.is_empty() { otherwise.to_string() } else { format!("; held by the limits: {}", names.join(", ")) }
}

/// A solid barrier (frame points).
#[derive(Debug, Clone)]
pub struct Wall {
    pub kind: &'static str,
    pub points: Vec<[f64; 2]>,
}

/// A kerb of the track file: side 0 left, 1 right, 2 both.
#[derive(Debug, Clone)]
pub struct Kerb {
    pub side: usize,
    pub from: f64,
    pub to: f64,
    pub width: f64,
    pub kind: &'static str,
}

const SIDES: [&str; 2] = ["left", "right"];

impl Lap {
    pub fn n(&self) -> usize {
        self.s.len()
    }

    /// Station spacing [m].
    fn ds(&self) -> f64 {
        if self.n() > 0 { self.length / self.n() as f64 } else { 1.0 }
    }

    /// A grid point at station i: on the side's asphalt edge, or the centre.
    fn at(&self, i: usize, side: Option<usize>) -> [f64; 2] {
        let o = match side {
            Some(0) => self.half[i],
            Some(_) => -self.half[i],
            None => 0.0,
        };
        [self.origin[0] + self.x[i] + o * self.left[i][0], self.origin[1] + self.y[i] + o * self.left[i][1]]
    }

    /// Stations from `a` to `b` round the lap (inclusive).
    fn len_of(&self, a: usize, b: usize) -> f64 {
        ((b + self.n() - a) % self.n() + 1) as f64 * self.ds()
    }

    fn finding(&self, kind: &'static str, severity: Severity, (a, b): (usize, usize), side: Option<usize>, value: f64, message: String) -> Finding {
        let n = self.n();
        let mid = (a + (b + n - a) % n / 2) % n;
        Finding {
            id: String::new(),
            kind,
            severity,
            s_from: round(self.s[a], 1),
            s_to: round(self.s[b], 1),
            side: side.map(|k| SIDES[k]),
            at: self.at(mid, side).map(|v| round(v, 2)),
            value: round(value, 3),
            message,
        }
    }
}

fn round(v: f64, d: i32) -> f64 {
    let f = 10f64.powi(d);
    (v * f).round() / f
}

/// The runs of `true` in a closed series: (first, last) inclusive, a run
/// across the end joined to the one at the start.
pub fn runs(mask: &[bool]) -> Vec<(usize, usize)> {
    let n = mask.len();
    if n == 0 || !mask.iter().any(|&m| m) {
        return Vec::new();
    }
    if mask.iter().all(|&m| m) {
        return vec![(0, n - 1)];
    }
    // Start the walk at a false.
    let first = mask.iter().position(|&m| !m).unwrap_or(0);
    let mut out = Vec::new();
    let mut start: Option<usize> = None;
    for k in 1..=n {
        let i = (first + k) % n;
        match (mask[i], start) {
            (true, None) => start = Some(i),
            (false, Some(a)) => {
                out.push((a, (i + n - 1) % n));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(a) = start {
        out.push((a, (first + n - 1) % n));
    }
    out
}

/// Long stretches of an edge with nothing measured.
pub fn unmeasured_edges(lap: &Lap, m: &[Option<Measured>]) -> Vec<Finding> {
    let mut out = Vec::new();
    for side in 0..2 {
        let mask: Vec<bool> = m.iter().map(|r| r.as_ref().is_some_and(|r| r.src[side] == "filled" || r.src[side] == "none")).collect();
        for r in runs(&mask) {
            let len = lap.len_of(r.0, r.1);
            if len < FILLED_MIN {
                continue;
            }
            let sev = if len >= FILLED_FAIL { Severity::Fail } else { Severity::Warn };
            out.push(lap.finding("unmeasured_edge", sev, r, Some(side), len, format!("{} edge not measured over {len:.0} m: interpolated across the gap", SIDES[side])));
        }
    }
    out
}

/// The built edge off the measured one (the median over a window of the
/// measured stations), over a stretch.
pub fn edges_off_measurement(lap: &Lap, m: &[Option<Measured>]) -> Vec<Finding> {
    let n = lap.n();
    let mut out = Vec::new();
    // Per side: the stretches off and their peak (positive: measured edge outside the built one).
    let mut sides: [Vec<((usize, usize), f64)>; 2] = [Vec::new(), Vec::new()];
    for side in 0..2 {
        let resid: Vec<Option<f64>> = m.iter().map(|r| r.as_ref().and_then(|r| Some(r.off[side]? - r.half))).collect();
        let mut med = vec![0.0; n];
        let mut mask = vec![false; n];
        let mut window = Vec::with_capacity(2 * OFF_WINDOW + 1);
        for i in 0..n {
            window.clear();
            window.extend((0..=2 * OFF_WINDOW).filter_map(|k| resid[(i + n + k - OFF_WINDOW) % n]));
            if window.len() <= OFF_WINDOW {
                continue;
            }
            window.sort_by(f64::total_cmp);
            let mid = window[window.len() / 2];
            let mut dev: Vec<f64> = window.iter().map(|v| (v - mid).abs()).collect();
            dev.sort_by(f64::total_cmp);
            med[i] = mid;
            mask[i] = mid.abs() > OFF_LIMIT && dev[dev.len() / 2] < OFF_SPREAD;
        }
        for r in runs(&mask) {
            if lap.len_of(r.0, r.1) < OFF_MIN_LENGTH {
                continue;
            }
            let peak = (0..(r.1 + n - r.0) % n + 1).map(|k| med[(r.0 + k) % n]).fold(0.0f64, |a, v| if v.abs() > a.abs() { v } else { a });
            sides[side].push((r, peak));
        }
    }
    // Both edges off the same way over the same stretch: the width.
    let stations = |r: (usize, usize)| (0..(r.1 + n - r.0) % n + 1).map(move |k| (r.0 + k) % n);
    let mut paired = [vec![false; sides[0].len()], vec![false; sides[1].len()]];
    for (a, &(ra, pa)) in sides[0].iter().enumerate() {
        let mut on = vec![false; n];
        stations(ra).for_each(|i| on[i] = true);
        for (b, &(rb, pb)) in sides[1].iter().enumerate() {
            let common = stations(rb).filter(|&i| on[i]).count();
            let shorter = ((ra.1 + n - ra.0) % n + 1).min((rb.1 + n - rb.0) % n + 1);
            if paired[1][b] || pa.signum() != pb.signum() || 2 * common < shorter {
                continue;
            }
            (paired[0][a], paired[1][b]) = (true, true);
            // The union: from the earlier start to the later end.
            let starts_first = (rb.0 + n - ra.0) % n < n / 2;
            let r = (if starts_first { ra.0 } else { rb.0 }, if (rb.1 + n - ra.1) % n < n / 2 { rb.1 } else { ra.1 });
            let len = lap.len_of(r.0, r.1);
            let both = pa + pb;
            let sev = if both.abs() >= 2.0 * OFF_FAIL { Severity::Fail } else { Severity::Warn };
            let way = if both > 0.0 { "narrower" } else { "wider" };
            out.push(lap.finding(
                "width_off_measurement",
                sev,
                r,
                None,
                -both,
                format!(
                    "built asphalt up to {:.2} m {way} than measured over {len:.0} m (left edge {:+.2} m, right {:+.2} m off the measured{})",
                    both.abs(),
                    -pa,
                    -pb,
                    limits_note(m, r, "; the smoothing?")
                ),
            ));
            break;
        }
    }
    for side in 0..2 {
        for (k, &(r, peak)) in sides[side].iter().enumerate() {
            if paired[side][k] {
                continue;
            }
            let len = lap.len_of(r.0, r.1);
            let sev = if peak.abs() >= OFF_FAIL { Severity::Fail } else { Severity::Warn };
            let (way, what) = if peak > 0.0 { ("inside", "short of") } else { ("outside", "past") };
            out.push(lap.finding(
                "edge_off_measurement",
                sev,
                r,
                Some(side),
                peak,
                format!("built {} edge up to {:.2} m {way} the measured edge over {len:.0} m (the asphalt stops {what} what was measured{})", SIDES[side], peak.abs(), limits_note(m, r, "")),
            ));
        }
    }
    out
}

/// The width changing by more than [`JUMP_LIMIT`] within [`JUMP_WITHIN`].
pub fn width_jumps(lap: &Lap) -> Vec<Finding> {
    let n = lap.n();
    let reach = (JUMP_WITHIN / lap.ds()).round().max(1.0) as usize;
    let w: Vec<f64> = lap.half.iter().map(|h| 2.0 * h).collect();
    let mut mask = vec![false; n];
    let mut jump = vec![0.0f64; n];
    for i in 0..n {
        for k in 1..=reach {
            let j = (i + k) % n;
            let d = w[j] - w[i];
            if d.abs() > JUMP_LIMIT {
                for q in 0..=k {
                    mask[(i + q) % n] = true;
                    if d.abs() > jump[(i + q) % n].abs() {
                        jump[(i + q) % n] = d;
                    }
                }
            }
        }
    }
    runs(&mask)
        .into_iter()
        .map(|r| {
            let peak = (0..(r.1 + n - r.0) % n + 1).map(|k| jump[(r.0 + k) % n]).fold(0.0f64, |a, v| if v.abs() > a.abs() { v } else { a });
            let sev = if peak.abs() >= JUMP_FAIL { Severity::Fail } else { Severity::Warn };
            let way = if peak > 0.0 { "widens" } else { "narrows" };
            lap.finding("width_jump", sev, r, None, peak, format!("the asphalt {way} by {:.2} m within {JUMP_WITHIN:.0} m ({:.1} to {:.1} m)", peak.abs(), w[r.0], w[r.1]))
        })
        .collect()
}

/// The nearest crossing of the ray from (px, py) along d with a polyline,
/// from 0.3 m out to `reach` [m].
fn ray_hit(p: [f64; 2], d: [f64; 2], line: &[[f64; 2]], reach: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let e = [b[0] - a[0], b[1] - a[1]];
        let den = d[0] * e[1] - d[1] * e[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let q = [a[0] - p[0], a[1] - p[1]];
        let t = (q[0] * e[1] - q[1] * e[0]) / den;
        let u = (q[0] * d[1] - q[1] * d[0]) / den;
        if (0.3..=reach).contains(&t) && (0.0..=1.0).contains(&u) && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    }
    best
}

/// Solid barriers the asphalt or kerb reaches past, barriers inside the
/// verge close to the asphalt, and (with the measurement) a measured edge
/// past a barrier: the edge search took the wall's foot or beyond (APE-411).
pub fn barriers(lap: &Lap, walls: &[Wall], measured: Option<&[Option<Measured>]>) -> Vec<Finding> {
    let n = lap.n();
    // Per wall's bounding box, to skip the far ones.
    let boxes: Vec<[f64; 4]> = walls
        .iter()
        .map(|w| w.points.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])]))
        .collect();
    let mut out = Vec::new();
    for side in 0..2 {
        let sign = if side == 0 { 1.0 } else { -1.0 };
        // Per station: the nearest wall hit, its index.
        let hits: Vec<Option<(f64, usize)>> = (0..n)
            .map(|i| {
                let reach = lap.half[i] + lap.strip[i][side] + BARRIER_CLOSE + MEASURED_REACH;
                let p = [lap.x[i], lap.y[i]];
                let d = [sign * lap.left[i][0], sign * lap.left[i][1]];
                walls
                    .iter()
                    .enumerate()
                    .filter(|(k, _)| {
                        let b = boxes[*k];
                        p[0] + reach >= b[0] && p[0] - reach <= b[2] && p[1] + reach >= b[1] && p[1] - reach <= b[3]
                    })
                    .filter_map(|(k, w)| ray_hit(p, d, &w.points, reach).map(|t| (t, k)))
                    .min_by(|a, b| a.0.total_cmp(&b.0))
            })
            .collect();
        let past: Vec<bool> = (0..n).map(|i| hits[i].is_some_and(|(t, _)| t < lap.half[i] + lap.strip[i][side])).collect();
        let close: Vec<bool> = (0..n).map(|i| !past[i] && hits[i].is_some_and(|(t, _)| t < lap.half[i] + lap.strip[i][side].max(0.0) + BARRIER_CLOSE)).collect();
        for r in runs(&past) {
            let idx: Vec<usize> = (0..(r.1 + n - r.0) % n + 1).map(|k| (r.0 + k) % n).collect();
            // How far the asphalt reaches past the wall (positive: past it).
            let worst = idx.iter().map(|&i| lap.half[i] - hits[i].map_or(f64::MAX, |h| h.0)).fold(f64::MIN, f64::max);
            let kerb_only = worst <= 0.0;
            let kind = idx.iter().find_map(|&i| hits[i].map(|h| walls[h.1].kind)).unwrap_or("barrier");
            let len = lap.len_of(r.0, r.1);
            let (sev, message) = if kerb_only {
                let kerb = idx.iter().map(|&i| lap.half[i] + lap.strip[i][side] - hits[i].map_or(0.0, |h| h.0)).fold(0.0f64, f64::max);
                (Severity::Warn, format!("{} kerb strip reaches up to {kerb:.2} m past a {kind} over {len:.0} m", SIDES[side]))
            } else {
                (Severity::Fail, format!("{} asphalt edge reaches up to {worst:.2} m past a {kind} over {len:.0} m", SIDES[side]))
            };
            out.push(lap.finding("edge_past_barrier", sev, r, Some(side), worst, message));
        }
        for r in runs(&close) {
            let idx: Vec<usize> = (0..(r.1 + n - r.0) % n + 1).map(|k| (r.0 + k) % n).collect();
            let gap = idx.iter().map(|&i| hits[i].map_or(f64::MAX, |h| h.0) - lap.half[i]).fold(f64::MAX, f64::min);
            let kind = idx.iter().find_map(|&i| hits[i].map(|h| walls[h.1].kind)).unwrap_or("barrier");
            let len = lap.len_of(r.0, r.1);
            out.push(lap.finding("barrier_close", Severity::Info, r, Some(side), gap, format!("a {kind} {gap:.2} m from the {} asphalt edge over {len:.0} m", SIDES[side])));
        }
        let Some(m) = measured else { continue };
        // How far each measured edge lies past the wall (0: not past).
        let over: Vec<f64> = (0..n)
            .map(|i| match (hits[i], m[i].as_ref().and_then(|r| r.off[side])) {
                (Some((t, _)), Some(o)) if o > t => o - t,
                _ => 0.0,
            })
            .collect();
        // Gaps of a few stations closed.
        let mask: Vec<bool> = (0..n).map(|i| (0..=4).any(|k| over[(i + n + k - 2) % n] > 0.0)).collect();
        for r in runs(&mask) {
            let idx: Vec<usize> = (0..(r.1 + n - r.0) % n + 1).map(|k| (r.0 + k) % n).collect();
            let count = idx.iter().filter(|&&i| over[i] > 0.0).count();
            let len = lap.len_of(r.0, r.1);
            if len < MEASURED_PAST_MIN || count < 3 {
                continue;
            }
            let worst = idx.iter().map(|&i| over[i]).fold(0.0, f64::max);
            let kind = idx.iter().find_map(|&i| hits[i].map(|h| walls[h.1].kind)).unwrap_or("barrier");
            let src = idx.iter().filter(|&&i| over[i] > 0.0).find_map(|&i| m[i].as_ref().map(|r| r.src[side].clone())).unwrap_or_default();
            out.push(lap.finding(
                "edge_past_barrier",
                Severity::Warn,
                r,
                Some(side),
                worst,
                format!("the measured {} edge ({src}) lies up to {worst:.2} m past a {kind} at {count} stations over {len:.0} m: the search took the wall's foot or beyond", SIDES[side]),
            ));
        }
    }
    out
}

/// Kerbs much wider or narrower than the typical one of their kind.
pub fn kerb_widths(lap: &Lap, kerbs: &[Kerb]) -> Vec<Finding> {
    let mut out = Vec::new();
    for kind in ["raised", "flat"] {
        let mut w: Vec<f64> = kerbs.iter().filter(|k| k.kind == kind).map(|k| k.width).collect();
        if w.len() < 3 {
            continue;
        }
        w.sort_by(f64::total_cmp);
        let typical = w[w.len() / 2];
        let limit = (KERB_SHARE * typical).max(KERB_MIN);
        for k in kerbs.iter().filter(|k| k.kind == kind) {
            let d = k.width - typical;
            if d.abs() <= limit {
                continue;
            }
            let sev = if d.abs() > 2.0 * limit { Severity::Warn } else { Severity::Info };
            let (a, b) = (station_of(lap, k.from), station_of(lap, k.to));
            let side = (k.side < 2).then_some(k.side);
            let way = if d > 0.0 { "wider" } else { "narrower" };
            out.push(lap.finding("kerb_width", sev, (a, b), side, k.width, format!("{kind} kerb {:.2} m wide, {:.2} m {way} than the typical {typical:.2} m", k.width, d.abs())));
        }
    }
    out
}

/// The station nearest a lap distance.
fn station_of(lap: &Lap, s: f64) -> usize {
    let n = lap.n();
    ((s.rem_euclid(lap.length) / lap.length * n as f64).round() as usize) % n
}

/// Second-difference outliers of a closed series (spikes, kinks).
fn spikes(lap: &Lap, v: &[f64], kind: &'static str, floor: f64, unit: &str, what: &str) -> Vec<Finding> {
    let n = v.len();
    if n < 4 * SPIKE_SPAN {
        return Vec::new();
    }
    let h = SPIKE_SPAN;
    let d2: Vec<f64> = (0..n).map(|i| v[(i + n - h) % n] - 2.0 * v[i] + v[(i + h) % n]).collect();
    let mut sorted = d2.clone();
    sorted.sort_by(f64::total_cmp);
    let median = sorted[n / 2];
    let mut dev: Vec<f64> = d2.iter().map(|d| (d - median).abs()).collect();
    dev.sort_by(f64::total_cmp);
    let sigma = 1.4826 * dev[n / 2];
    let limit = (SPIKE_SIGMAS * sigma).max(floor);
    // One kink shows at its station and SPIKE_SPAN either side: one run.
    let hit: Vec<bool> = d2.iter().map(|d| (d - median).abs() > limit).collect();
    let mask: Vec<bool> = (0..n).map(|i| (0..=2 * h).any(|k| hit[(i + n + k - h) % n])).collect();
    runs(&mask)
        .into_iter()
        .map(|r| {
            let peak = (0..(r.1 + n - r.0) % n + 1).map(|k| d2[(r.0 + k) % n]).fold(0.0f64, |a, v| if v.abs() > a.abs() { v } else { a });
            let shape = if peak > 0.0 { "dip" } else { "crest" };
            lap.finding(kind, Severity::Warn, r, None, peak, format!("{what} kinks: a sharp {shape} ({peak:+.3} {unit} second difference over {h} m, the lap's typical spread {sigma:.3})"))
        })
        .collect()
}

pub fn elevation_spikes(lap: &Lap) -> Vec<Finding> {
    spikes(lap, &lap.z, "elevation_spike", Z_SPIKE_FLOOR, "m", "elevation")
}

pub fn bank_spikes(lap: &Lap) -> Vec<Finding> {
    spikes(lap, &lap.bank_deg, "bank_spike", BANK_SPIKE_FLOOR, "deg", "bank")
}

/// Where the surface plane fit left a large residual, and where heights
/// were bridged over a spike.
pub fn fit_and_despike(lap: &Lap, m: &[Option<Measured>]) -> Vec<Finding> {
    let n = lap.n();
    let mut out = Vec::new();
    let rms: Vec<f64> = m.iter().map(|r| r.as_ref().map_or(0.0, |r| r.fit_rms)).collect();
    // Gaps of a few stations closed.
    let high: Vec<bool> = rms.iter().map(|&v| v > FIT_LIMIT).collect();
    for r in runs(&(0..n).map(|i| (0..=4).any(|k| high[(i + n + k - 2) % n])).collect::<Vec<_>>()) {
        let peak = (0..(r.1 + n - r.0) % n + 1).map(|k| rms[(r.0 + k) % n]).fold(0.0f64, f64::max);
        let sev = if peak >= FIT_FAIL { Severity::Fail } else { Severity::Warn };
        out.push(lap.finding("fit_residual", sev, r, None, peak, format!("the surface plane leaves up to {:.0} mm RMS: something other than the road under the fit (a bank, a wall, a kerb)", 1e3 * peak)));
    }
    for r in runs(&m.iter().map(|r| r.as_ref().is_some_and(|r| r.despiked)).collect::<Vec<_>>()) {
        let len = lap.len_of(r.0, r.1);
        out.push(lap.finding("despiked", Severity::Info, r, None, len, format!("height and bank bridged over a spike for {len:.0} m (a gap in the ground model?)")));
    }
    out
}

/// The pit lane's stations: the lap station beside each and the gap from
/// its near edge to the lap's asphalt [m].
pub fn pit_close(lap: &Lap, pit: &[(usize, f64)]) -> Vec<Finding> {
    let k = pit.len();
    if k == 0 {
        return Vec::new();
    }
    let mask: Vec<bool> = pit.iter().map(|&(_, gap)| gap < PIT_CLOSE).collect();
    let mut out = Vec::new();
    // Open runs (the lane has two ends): the ones touching an end are
    // where it joins the lap.
    let mut a = None;
    for q in 0..=k {
        let on = q < k && mask[q];
        match (on, a) {
            (true, None) => a = Some(q),
            (false, Some(start)) => {
                a = None;
                if start == 0 || q == k {
                    continue;
                }
                let gap = pit[start..q].iter().map(|p| p.1).fold(f64::MAX, f64::min);
                let len = (q - start) as f64;
                out.push(lap.finding("pit_close", Severity::Warn, (pit[start].0, pit[q - 1].0), None, gap, format!("the pit lane's near edge {gap:.2} m from the lap's asphalt over {len:.0} m of lane")));
            }
            _ => {}
        }
    }
    out
}

/// Every detector, sorted by s, with ids.
pub fn detect(lap: &Lap, measured: Option<&[Option<Measured>]>, walls: &[Wall], kerbs: &[Kerb], pit: &[(usize, f64)]) -> Vec<Finding> {
    let mut out = Vec::new();
    if let Some(m) = measured {
        out.extend(unmeasured_edges(lap, m));
        out.extend(edges_off_measurement(lap, m));
        out.extend(fit_and_despike(lap, m));
    }
    out.extend(width_jumps(lap));
    out.extend(barriers(lap, walls, measured));
    out.extend(kerb_widths(lap, kerbs));
    out.extend(elevation_spikes(lap));
    out.extend(bank_spikes(lap));
    out.extend(pit_close(lap, pit));
    out.sort_by(|a, b| a.s_from.total_cmp(&b.s_from).then(a.kind.cmp(b.kind)));
    for (k, f) in out.iter_mut().enumerate() {
        f.id = format!("f{}", k + 1);
    }
    out
}

/// A built track as station arrays.
pub fn lap_of(b: &Built) -> Lap {
    let t = &b.track;
    let st = t.stations();
    Lap {
        length: t.length(),
        s: st.iter().map(|q| q.s).collect(),
        x: st.iter().map(|q| q.centre.x).collect(),
        y: st.iter().map(|q| q.centre.y).collect(),
        z: st.iter().map(|q| q.centre.z).collect(),
        bank_deg: st.iter().map(|q| q.bank.to_degrees()).collect(),
        left: st.iter().map(|q| [q.left.x, q.left.y]).collect(),
        half: st.iter().map(|q| q.half_width * q.bank.cos()).collect(),
        strip: (0..st.len()).map(|i| t.kerb_strip(i)).map(|[r, l]| [l, r]).collect(),
        origin: b.origin(),
    }
}

/// `stations.csv`'s rows: (E, N, measured).
pub fn parse_csv(text: &str) -> Result<Vec<([f64; 2], Measured)>, String> {
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().ok_or("empty")?.split(',').collect();
    let col = |name: &str| head.iter().position(|h| *h == name).ok_or(format!("no column {name}"));
    let (e, n) = (col("E")?, col("N")?);
    let src = [col("left_src")?, col("right_src")?];
    let off = [col("left_off")?, col("right_off")?];
    let half = col("left_half")?;
    let (rms, despiked) = (col("fit_rms")?, col("despiked")?);
    let limit = col("limit").ok();
    let mut out = Vec::new();
    for (k, line) in lines.enumerate() {
        let f: Vec<&str> = line.split(',').collect();
        let num = |i: usize| f.get(i).and_then(|v| v.parse::<f64>().ok());
        let (Some(ee), Some(nn), Some(h)) = (num(e), num(n), num(half)) else { return Err(format!("row {}: bad numbers", k + 2)) };
        out.push((
            [ee, nn],
            Measured {
                src: src.map(|i| f.get(i).copied().unwrap_or("").to_string()),
                off: off.map(num),
                half: h,
                fit_rms: num(rms).unwrap_or(0.0),
                despiked: f.get(despiked) == Some(&"1"),
                limit: limit.and_then(|i| f.get(i)).map_or(String::new(), |v| (*v).to_string()),
            },
        ));
    }
    Ok(out)
}

/// Each lap station's measured row: the nearest row by grid point, within
/// 1.5 m (the rows run in the same order, from the same start line, a
/// few centimetres apart in s).
pub fn align(lap: &Lap, rows: &[([f64; 2], Measured)]) -> Vec<Option<Measured>> {
    let (n, k) = (lap.n(), rows.len());
    if k == 0 {
        return vec![None; n];
    }
    (0..n)
        .map(|i| {
            let p = lap.at(i, None);
            let guess = ((i as f64 / n as f64) * k as f64).round() as isize;
            let best = (-12..=12)
                .map(|d| (guess + d).rem_euclid(k as isize) as usize)
                .map(|j| (j, (rows[j].0[0] - p[0]).hypot(rows[j].0[1] - p[1])))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            best.filter(|b| b.1 < 1.5).map(|b| rows[b.0].1.clone())
        })
        .collect()
}

/// The findings of one build of a track, as JSON: `{track, build, csv,
/// notes, counts, kinds, findings}`.
pub fn findings(ws: &Workspace, t: &TrackInfo, build: Build) -> Result<Value, String> {
    let b = crate::section::built(ws, t, build)?;
    let lap = lap_of(&b);
    let csv_path = ws.diagnostics_dir(t, build).join(apex_track_import::provenance::FILE);
    let mut notes = Vec::new();
    let measured = match std::fs::read_to_string(&csv_path) {
        Ok(text) => {
            let rows = parse_csv(&text).map_err(|e| format!("{}: {e}", csv_path.display()))?;
            let m = align(&lap, &rows);
            let missing = m.iter().filter(|r| r.is_none()).count();
            if missing > lap.n() / 20 {
                notes.push(format!("{missing} of {} stations have no row in stations.csv within 1.5 m: it is from another build? Rebuild.", lap.n()));
            }
            Some(m)
        }
        Err(_) => {
            notes.push(format!("no {}: the measurement findings (unmeasured edges, edges off the measurement, plane fit) need a build by this importer; rebuild (track-editor build)", rel(ws, &csv_path)));
            None
        }
    };
    let walls: Vec<Wall> = b.scenery.barrier.iter().filter(|w| w.solid).map(|w| Wall { kind: barrier_name(w.kind), points: w.points.clone() }).collect();
    let def = &b.track.definition;
    let kerbs: Vec<Kerb> = def
        .kerbs
        .iter()
        .map(|k| Kerb {
            side: match k.side {
                apex_track::RunoffSide::Left => 0,
                apex_track::RunoffSide::Right => 1,
                apex_track::RunoffSide::Both => 2,
            },
            from: k.from,
            to: k.to,
            width: k.width.unwrap_or(def.kerb_width),
            kind: k.kind.name(),
        })
        .collect();
    let pit: Vec<(usize, f64)> = b
        .track
        .pit_lane()
        .map(|p| {
            p.stations()
                .iter()
                .enumerate()
                .map(|(k, ps)| {
                    let q = &b.track.stations()[ps.lap_index];
                    (ps.lap_index, p.near_edge(k) - q.half_width * q.bank.cos())
                })
                .collect()
        })
        .unwrap_or_default();
    let list = detect(&lap, measured.as_deref(), &walls, &kerbs, &pit);
    let mut counts = serde_json::Map::new();
    for (kind, _) in KINDS {
        let c = list.iter().filter(|f| f.kind == kind).count();
        if c > 0 {
            counts.insert(kind.to_string(), json!(c));
        }
    }
    Ok(json!({
        "track": t.id,
        "build": build.name(),
        "length": round(lap.length, 2),
        "csv": measured.is_some().then(|| rel(ws, &csv_path)),
        "notes": notes,
        "counts": counts,
        "kinds": KINDS.iter().map(|(k, what)| json!({ "kind": k, "what": what })).collect::<Vec<_>>(),
        "findings": list,
    }))
}

fn rel(ws: &Workspace, p: &std::path::Path) -> String {
    p.strip_prefix(ws.root()).unwrap_or(p).to_string_lossy().replace('\\', "/")
}

pub fn barrier_name(k: apex_track::scenery::BarrierKind) -> &'static str {
    use apex_track::scenery::BarrierKind as B;
    match k {
        B::GuardRail => "guard_rail",
        B::TyreWall => "tyre_wall",
        B::Wall => "wall",
        B::PitWall => "pit_wall",
        B::CatchFence => "catch_fence",
        B::Fence => "fence",
    }
}

/// `track-editor findings TRACK [--build current|preview] [--json]`.
pub fn cli(server: &crate::api::Server, args: &[String]) -> Result<(), String> {
    const USAGE: &str = "usage: track-editor findings TRACK [--build current|preview] [--json]";
    let (mut id, mut build, mut as_json) = (None, None, false);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--build" => build = Some(it.next().ok_or(USAGE)?.clone()),
            "--json" => as_json = true,
            "--help" | "-h" => {
                outln!("{USAGE}");
                return Ok(());
            }
            other if !other.starts_with("--") && id.is_none() => id = Some(other.to_string()),
            other => return Err(format!("{other}: unexpected\n{USAGE}")),
        }
    }
    let id = id.ok_or(USAGE)?;
    let e = server.entry(&id).map_err(|_| format!("no track {id:?}"))?;
    let v = findings(&server.ws, &e.info, Build::parse(build.as_deref())?)?;
    if as_json {
        outln!("{}", serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?);
        return Ok(());
    }
    let list = v["findings"].as_array().cloned().unwrap_or_default();
    outln!("{} ({} build): {} findings; measurement from {}", e.info.name, v["build"].as_str().unwrap_or(""), list.len(), v["csv"].as_str().unwrap_or("nothing (no stations.csv)"));
    for note in v["notes"].as_array().into_iter().flatten() {
        outln!("  note: {}", note.as_str().unwrap_or(""));
    }
    for f in &list {
        outln!(
            "{:>4} {:<4} {:<20} s {:>7.1}..{:<7.1} {:<5} E {:.2} N {:.2}  {}",
            f["id"].as_str().unwrap_or(""),
            f["severity"].as_str().unwrap_or(""),
            f["kind"].as_str().unwrap_or(""),
            f["s_from"].as_f64().unwrap_or(0.0),
            f["s_to"].as_f64().unwrap_or(0.0),
            f["side"].as_str().unwrap_or("-"),
            f["at"][0].as_f64().unwrap_or(0.0),
            f["at"][1].as_f64().unwrap_or(0.0),
            f["message"].as_str().unwrap_or("")
        );
    }
    let counts: Vec<String> = v["counts"].as_object().into_iter().flatten().map(|(k, c)| format!("{k} {c}")).collect();
    outln!("by kind: {}", counts.join(", "));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight lap of n stations 1 m apart along x, 10 m wide, with
    /// 0.5 m kerb strips (a "lap" for the detectors: it closes round).
    fn straight(n: usize) -> Lap {
        Lap {
            length: n as f64,
            s: (0..n).map(|i| i as f64).collect(),
            x: (0..n).map(|i| i as f64).collect(),
            y: vec![0.0; n],
            z: vec![1.0; n],
            bank_deg: vec![0.0; n],
            left: vec![[0.0, 1.0]; n],
            half: vec![5.0; n],
            strip: vec![[0.5, 0.5]; n],
            origin: [1000.0, 2000.0],
        }
    }

    fn row(src: &str, off: Option<f64>) -> Option<Measured> {
        Some(Measured { src: [src.to_string(), "photo".to_string()], off: [off, Some(5.0)], half: 5.0, fit_rms: 0.02, despiked: false, limit: String::new() })
    }

    #[test]
    fn runs_join_across_the_line() {
        assert_eq!(runs(&[true, false, false, true, true]), vec![(3, 0)]);
        assert_eq!(runs(&[false, true, true, false, true]), vec![(1, 2), (4, 4)]);
        assert_eq!(runs(&[false; 3]), vec![]);
        assert_eq!(runs(&[true; 3]), vec![(0, 2)]);
    }

    /// 20 m of the left edge filled is a finding there, 10 m is not.
    #[test]
    fn long_unmeasured_stretches() {
        let lap = straight(200);
        let m: Vec<Option<Measured>> = (0..200).map(|i| if (50..70).contains(&i) || (120..130).contains(&i) { row("filled", None) } else { row("photo", Some(5.0)) }).collect();
        let f = unmeasured_edges(&lap, &m);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!((f[0].s_from, f[0].s_to, f[0].side, f[0].value), (50.0, 69.0, Some("left"), 20.0));
        assert_eq!(f[0].severity, Severity::Warn);
        // At the left edge, mid-stretch, on the grid.
        assert_eq!(f[0].at, [1000.0 + 59.0, 2000.0 + 5.0]);
    }

    /// The measured edge 1.2 m outside the built one over 20 m is a
    /// failure; a single wild station is not a finding; a stretch
    /// 0.3 m off is within the limit.
    #[test]
    fn edges_off_the_measurement() {
        let lap = straight(200);
        let m: Vec<Option<Measured>> = (0..200)
            .map(|i| match i {
                40..60 => row("photo", Some(6.2)),
                100 => row("photo", Some(9.0)),
                150..170 => row("photo", Some(5.3)),
                _ => row("photo", Some(5.0)),
            })
            .collect();
        let f = edges_off_measurement(&lap, &m);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!(f[0].severity, Severity::Fail);
        assert!(f[0].s_from >= 40.0 && f[0].s_to <= 60.0 && f[0].value > 1.1, "{f:?}");
        assert!(f[0].message.contains("inside") && !f[0].message.contains("held by"), "{}", f[0].message);
        // The limits stations.csv names over the stretch go in the text.
        let mut held = m.clone();
        for r in held[45..50].iter_mut().flatten() {
            r.limit = "band_max+shift".into();
        }
        let f = edges_off_measurement(&lap, &held);
        assert!(f[0].message.ends_with("; held by the limits: band_max, shift)"), "{}", f[0].message);
    }

    #[test]
    fn width_jumps_are_found() {
        let mut lap = straight(100);
        for (i, h) in lap.half.iter_mut().enumerate().skip(50) {
            *h = 5.0 + (0.4 * (i as f64 - 50.0)).min(0.8);
        }
        // Up at 50, down again across the line (the lap closes).
        let f = width_jumps(&lap);
        assert_eq!(f.len(), 2, "{f:?}");
        assert!((f[1].value + 1.6).abs() < 1e-9 && f[1].message.contains("narrows") && f[1].s_from > f[1].s_to, "{f:?}");
        assert!((f[0].value - 1.6).abs() < 1e-9 && f[0].severity == Severity::Warn && f[0].message.contains("widens") && f[0].s_from >= 40.0, "{f:?}");
        assert!(width_jumps(&straight(100)).is_empty());
    }

    /// A wall 4.5 m left of the centre over 20 m (the asphalt 5 m) is the
    /// asphalt past it; 5.3 m is the kerb strip past it; 6.2 m is close.
    #[test]
    fn barriers_past_and_close() {
        let lap = straight(200);
        let wall = |y: f64, a: f64, b: f64| Wall { kind: "wall", points: vec![[a, y], [b, y]] };
        let f = barriers(&lap, &[wall(4.5, 20.0, 40.0), wall(5.3, 80.0, 100.0), wall(6.2, 140.0, 160.0), wall(-9.0, 0.0, 200.0)], None);
        let kinds: Vec<(&str, Severity, f64)> = f.iter().map(|f| (f.kind, f.severity, f.s_from)).collect();
        assert_eq!(kinds, [("edge_past_barrier", Severity::Fail, 20.0), ("edge_past_barrier", Severity::Warn, 80.0), ("barrier_close", Severity::Info, 140.0)], "{f:?}");
        assert!((f[0].value - 0.5).abs() < 1e-9 && f[0].side == Some("left"));
        assert!((f[2].value - 1.2).abs() < 1e-9);
        // The measured edge 7 m out, past the wall at 6.2 m over 140..160.
        let m: Vec<Option<Measured>> = (0..200).map(|_| row("photo", Some(7.0))).collect();
        let f = barriers(&lap, &[wall(6.2, 140.0, 160.0)], Some(&m));
        assert_eq!(f.len(), 2, "{f:?}");
        assert!(f[1].kind == "edge_past_barrier" && f[1].severity == Severity::Warn && (f[1].value - 0.8).abs() < 1e-9 && f[1].message.contains("measured left edge (photo)"), "{f:?}");
    }

    #[test]
    fn kerbs_far_from_typical() {
        let lap = straight(400);
        let k = |from: f64, width: f64| Kerb { side: 0, from, to: from + 20.0, width, kind: "raised" };
        let f = kerb_widths(&lap, &[k(10.0, 1.0), k(50.0, 1.1), k(90.0, 0.9), k(130.0, 3.0), k(170.0, 1.0)]);
        assert_eq!(f.len(), 1);
        assert_eq!((f[0].s_from, f[0].severity), (130.0, Severity::Warn));
        assert!(f[0].message.contains("wider"));
    }

    /// A 0.3 m bump on a gentle slope is a spike; the slope is not.
    #[test]
    fn elevation_spikes_stand_out() {
        let mut lap = straight(300);
        for (i, z) in lap.z.iter_mut().enumerate() {
            *z = 0.02 * (i as f64 / 300.0 * std::f64::consts::TAU).sin() * 30.0;
        }
        assert!(elevation_spikes(&lap).is_empty());
        lap.z[150] += 0.3;
        let f = elevation_spikes(&lap);
        assert_eq!(f.len(), 1, "{f:?}");
        assert!(f[0].s_from <= 147.0 && f[0].s_to >= 153.0 && f[0].message.contains("crest"), "{f:?}");
    }

    #[test]
    fn pit_lane_close_away_from_its_ends() {
        let lap = straight(300);
        let mut pit: Vec<(usize, f64)> = (0..100).map(|k| (100 + k, 4.0)).collect();
        for p in pit.iter_mut().take(10) {
            p.1 = 0.0; // joining
        }
        for p in &mut pit[40..55] {
            p.1 = 0.6;
        }
        let f = pit_close(&lap, &pit);
        assert_eq!(f.len(), 1, "{f:?}");
        assert_eq!((f[0].s_from, f[0].s_to, f[0].value), (140.0, 154.0, 0.6));
    }

    /// The CSV as the importer writes it, matched to the stations by grid
    /// point (a row missing is a station without one).
    #[test]
    fn csv_rows_align_to_stations() {
        let lap = straight(5);
        let text = "s,E,N,left_src,left_raw,left_off,left_half,right_src,right_raw,right_off,right_half,shift,fit_rms,refit,despiked\n\
                    0.00,1000.02,2000.00,photo,6.1,5.40,5.0,filled,,,5.0,0.1,0.020,0,0\n\
                    1.00,1001.01,2000.00,grass,6.1,5.30,5.0,photo,5.9,4.9,5.0,0.1,0.180,1,1\n\
                    2.00,1002.00,2000.00,hand,6.1,5.10,5.0,photo,5.9,4.9,5.0,0.1,0.020,0,0\n";
        let rows = parse_csv(text).unwrap();
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[0].1.src, ["photo".to_string(), "filled".to_string()]);
        assert_eq!(rows[0].1.off, [Some(5.4), None]);
        assert!(rows[1].1.despiked && rows[1].1.fit_rms == 0.18);
        // Without the limit column (before APE-422) none is read.
        assert!(rows.iter().all(|r| r.1.limit.is_empty()));
        let with_limit = text.replacen("despiked\n", "despiked,limit\n", 1).replacen(",0.180,1,1\n", ",0.180,1,1,band_min+fold\n", 1);
        assert_eq!(parse_csv(&with_limit).unwrap()[1].1.limit, "band_min+fold");
        let m = align(&lap, &rows);
        assert_eq!(m.iter().map(|r| r.as_ref().map(|r| r.src[0].clone())).collect::<Vec<_>>(), [Some("photo".into()), Some("grass".into()), Some("hand".into()), Some("hand".into()), None]);
    }
}
