//! `track-editor trace` (APE-421): an asphalt edge traced along a stretch
//! from the measurement, so an agent need not trace it by hand. On each
//! cross-section every `--every` metres it looks, in a window round the
//! built edge, for one of:
//!
//! - **line**: the painted edge line, a bright narrow band in the photo
//!   (brighter than the ground either side of it by [`LINE_CONTRAST`],
//!   [`LINE_WIDTH`] wide); its inner side, middle or outer side;
//! - **face**: a barrier's face, the surface model's step up over the
//!   ground model (at least [`FACE_STEP`] high), at half its height;
//! - **edge**: the asphalt's end in the photo's asphalt-ness band, the
//!   importer's own measure (`build::intensity_edge`'s levels).
//!
//! What it finds is smoothed (a median of five, outliers dropped, then a
//! short Gaussian), gaps left where nothing is found, and printed as grid
//! points; `--write ID` puts it in the edits file as `[[edge]]` ID.
//!
//! Also [`edge_shift`]: how far an edge edit moved a preview's edge,
//! measured across the current build's station centres (a fixed set of
//! grid points: the preview's own stations move when its centreline does).

use crate::api::{Entry, Server};
use crate::cli::Args;
use crate::geometry::{self, Built};
use crate::section::crossings;
use crate::workspace::Build;
use apex_track_import::edits::{EdgeEdit, Edits, GridPoint, Side};
use std::path::PathBuf;

/// What to look for across the edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Line,
    Face,
    Edge,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Line => "line",
            Self::Face => "face",
            Self::Edge => "edge",
        }
    }

    /// The sample spacing across [m]: finer than the photo's pixel for a
    /// line, the surface model's half pixel for a face.
    fn step(self) -> f64 {
        match self {
            Self::Line => 0.04,
            Self::Edge => 0.1,
            Self::Face => 0.25,
        }
    }
}

/// Which side of a painted line the edge goes on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineSide {
    /// Towards the centreline: the line left off the asphalt.
    Inner,
    Middle,
    /// Away from the centreline: the line on the asphalt (track limits).
    Outer,
}

impl LineSide {
    fn parse(s: Option<&str>) -> Result<Self, String> {
        match s.unwrap_or("outer") {
            "inner" => Ok(Self::Inner),
            "middle" => Ok(Self::Middle),
            "outer" => Ok(Self::Outer),
            other => Err(format!("--line-side {other:?}: inner, middle or outer")),
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Inner => "inner side",
            Self::Middle => "middle",
            Self::Outer => "outer side",
        }
    }
}

/// A painted line is at least this much brighter (luma, 0-255) than the
/// ground on both sides of it: asphalt reads ~130-160 in PDOK's photo,
/// grass ~110, the paint 200-255.
pub const LINE_CONTRAST: f64 = 30.0;
/// A painted line's width at half its contrast [m]: from a thin line to a
/// narrow kerb (the striped kerb in Zandvoort's T10 reads 1.0-1.2 m, and
/// is the edge as much as a line is); a 2 m white block is not one.
pub const LINE_WIDTH: [f64; 2] = [0.05, 1.6];
/// A barrier's face: the surface model rises at least this far over the
/// ground model within [`FACE_REACH`] of it [m].
pub const FACE_STEP: f64 = 0.5;
const FACE_REACH: f64 = 1.5;
/// The asphalt-ness band's levels (`photo::TUNING`): asphalt reads up to
/// `ASPHALT_MAX`, the verge at least `BRIGHTER_BY` more over `EDGE_RUN`.
const ASPHALT_MAX: f64 = 12.0;
const BRIGHTER_BY: f64 = 6.0;
const EDGE_RUN: f64 = 0.6;

/// What was found on one cross-section: where (outward from the
/// centreline on the traced side) [m], a confidence 0-1, what it was.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    pub u: f64,
    pub conf: f64,
    pub what: String,
}

/// A profile across the edge: samples every `step` metres outward from
/// `from` (NaN where there is no data).
#[derive(Debug, Clone, Copy)]
pub struct Profile<'a> {
    pub from: f64,
    pub step: f64,
    pub v: &'a [f64],
}

impl Profile<'_> {
    fn at(&self, k: f64) -> f64 {
        self.from + k * self.step
    }

    /// Samples `a .. b` metres from sample `k` (negative inward), clamped.
    fn span(&self, k: usize, a: f64, b: f64) -> Option<(usize, usize)> {
        let lo = k as f64 + (a / self.step).round();
        let hi = k as f64 + (b / self.step).round();
        let (lo, hi) = (lo.max(0.0) as usize, (hi.max(-1.0) + 1.0) as usize);
        let hi = hi.min(self.v.len());
        (lo < hi).then_some((lo, hi))
    }

    /// The median of the samples with data in `range`.
    fn median(&self, (lo, hi): (usize, usize)) -> Option<f64> {
        median(self.v[lo..hi].iter().copied().filter(|x| x.is_finite()).collect())
    }

    /// Where the profile crosses `level` walking from sample `k` by `dir`
    /// (-1 inward, +1 outward) while above it: the crossing, interpolated.
    fn crossing(&self, k: usize, dir: i64, level: f64) -> Option<f64> {
        let mut j = k as i64;
        loop {
            let next = j + dir;
            if next < 0 || next >= self.v.len() as i64 {
                return None;
            }
            let (a, b) = (self.v[j as usize], self.v[next as usize]);
            if !b.is_finite() {
                return None;
            }
            if b <= level {
                let f = if a > b { ((a - level) / (a - b)).clamp(0.0, 1.0) } else { 0.0 };
                return Some(self.at(j as f64 + dir as f64 * f));
            }
            j = next;
        }
    }
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    Some(v[v.len() / 2])
}

/// How near the built edge counts: 1 at the edge, 0.5 at the window's end.
fn nearness(u: f64, edge: f64, window: f64) -> f64 {
    1.0 - 0.5 * ((u - edge).abs() / window.max(1e-9)).min(1.0)
}

/// The painted line in a luma profile: of the bright narrow bands within
/// `window` of `edge`, the clearest and nearest.
pub fn find_line(p: Profile, edge: f64, window: f64, keep: LineSide) -> Option<Found> {
    let v = p.v;
    let n = v.len();
    let mut best: Option<(f64, Found)> = None;
    for k in 1..n.saturating_sub(1) {
        let (a, b, c) = (v[k - 1], v[k], v[k + 1]);
        if !(b.is_finite() && b >= a && b > c) {
            continue;
        }
        // The band: where it stays over halfway up from the darker of the
        // ground 0.3-0.9 m either side of the peak (a dip in a kerb's
        // white does not split it).
        let (Some(near_in), Some(near_out)) = (p.span(k, -0.9, -0.3).and_then(|r| p.median(r)), p.span(k, 0.3, 0.9).and_then(|r| p.median(r))) else { continue };
        let level = 0.5 * (b + near_in.min(near_out));
        let (Some(i), Some(o)) = (p.crossing(k, -1, level), p.crossing(k, 1, level)) else { continue };
        // The ground 0.1-0.6 m beyond each side; each side again at half
        // its own step.
        let ki = ((i - p.from) / p.step).floor().max(0.0) as usize;
        let ko = ((o - p.from) / p.step).ceil() as usize;
        let (Some(base_in), Some(base_out)) = (p.span(ki, -0.6, -0.1).and_then(|r| p.median(r)), p.span(ko, 0.1, 0.6).and_then(|r| p.median(r))) else { continue };
        let inner = p.crossing(k, -1, 0.5 * (b + base_in)).unwrap_or(i);
        let outer = p.crossing(k, 1, 0.5 * (b + base_out)).unwrap_or(o);
        let contrast = b - base_in.max(base_out);
        let width = outer - inner;
        if contrast < LINE_CONTRAST || !(LINE_WIDTH[0]..=LINE_WIDTH[1]).contains(&width) {
            continue;
        }
        let mid = 0.5 * (inner + outer);
        if (mid - edge).abs() > window {
            continue;
        }
        let clear = (contrast / 80.0).min(1.0);
        let score = clear * nearness(mid, edge, window);
        let u = match keep {
            LineSide::Inner => inner,
            LineSide::Middle => mid,
            LineSide::Outer => outer,
        };
        let what = format!("line {width:.2} m wide ({inner:.2} .. {outer:.2}), luma {:.0} | {b:.0} | {:.0}", base_in, base_out);
        if best.as_ref().is_none_or(|x| score > x.0) {
            best = Some((score, Found { u, conf: clear * if width <= 0.4 { 1.0 } else { 0.7 }, what }));
        }
    }
    best.map(|b| b.1)
}

/// A barrier's face in a height-over-ground profile (surface model minus
/// ground model): the first step up of [`FACE_STEP`] or more within
/// `window` of `edge`, at half its height.
pub fn find_face(p: Profile, edge: f64, window: f64) -> Option<Found> {
    let v = p.v;
    for k in 0..v.len() {
        // Not yet up (or no data).
        if v[k].is_nan() || v[k] < 0.5 * FACE_STEP {
            continue;
        }
        let base = p.span(k, -1.5, -0.5).and_then(|r| p.median(r)).unwrap_or(0.0).max(0.0);
        let (lo, hi) = p.span(k, 0.0, FACE_REACH)?;
        let peak = v[lo..hi].iter().copied().filter(|x| x.is_finite()).fold(f64::NEG_INFINITY, f64::max);
        if peak - base < FACE_STEP {
            continue;
        }
        let half = base + 0.5 * (peak - base);
        // From the peak's first sample over half, back to the crossing.
        let k1 = (k..hi).find(|&j| v[j] > half)?;
        let u = p.crossing(k1, -1, half).unwrap_or(p.at(k1 as f64));
        if u < edge - window {
            // Short of the window (a car on the track?): look on.
            continue;
        }
        if u > edge + window {
            return None;
        }
        return Some(Found { u, conf: ((peak - base) / 1.0).min(1.0), what: format!("face {:.2} m high (ground {base:.2}, top {peak:.2})", peak - base) });
    }
    None
}

/// Where the photo's barrier is looked for round the surface model's step:
/// from this far beyond it to this far inside [m].
pub const FACE_PHOTO: [f64; 2] = [0.3, 1.5];

/// The barrier's face in the photo, round the surface model's step at
/// `dsm`: the first place within [`FACE_PHOTO`] of it where the luma rises
/// [`LINE_CONTRAST`] over the ground's 1.2 m inside it (a concrete wall's
/// light top and face against the asphalt), halfway up. None for a dark
/// barrier (a tyre wall) or one the photo does not show.
pub fn face_in_photo(p: Profile, dsm: f64) -> Option<f64> {
    let v = p.v;
    let k0 = ((dsm - FACE_PHOTO[1] - p.from) / p.step).round().max(0.0) as usize;
    let level = p.span(k0, -1.2, -0.1).and_then(|r| p.median(r))?;
    let run = (0.12 / p.step).round().max(1.0) as usize;
    let bright = level + LINE_CONTRAST;
    let k = (k0..v.len().saturating_sub(run)).take_while(|&k| p.at(k as f64) <= dsm + FACE_PHOTO[0]).find(|&k| v[k..k + run].iter().all(|&x| x > bright))?;
    let top = p.span(k, 0.0, 0.3).and_then(|r| p.median(r))?;
    p.crossing(k, -1, 0.5 * (level + top)).or(Some(p.at(k as f64)))
}

/// The asphalt's end in an asphalt-ness band profile: asphalt at the
/// window's inner end, then the band brighter by [`BRIGHTER_BY`] for
/// [`EDGE_RUN`]; the edge where it crosses halfway.
pub fn find_edge(p: Profile, edge: f64, window: f64) -> Option<Found> {
    let v = p.v;
    let level = p.span(0, 0.0, 1.5).and_then(|r| p.median(r))?;
    if level > ASPHALT_MAX {
        return None;
    }
    let run = (EDGE_RUN / p.step).round().max(1.0) as usize;
    let bright = level + BRIGHTER_BY;
    let k = (1..v.len().saturating_sub(run)).find(|&k| v[k..k + run].iter().all(|&x| x > bright))?;
    let outer = p.span(k, EDGE_RUN, EDGE_RUN + 1.0).and_then(|r| p.median(r)).unwrap_or(bright);
    let half = 0.5 * (level + outer.max(bright));
    let k1 = (k..k + run).find(|&j| v[j] > half).unwrap_or(k);
    let u = p.crossing(k1, -1, half).unwrap_or(p.at(k as f64));
    ((u - edge).abs() <= window).then(|| Found { u, conf: ((outer - level) / 20.0).clamp(0.0, 1.0), what: format!("asphalt-ness {level:.0} -> {outer:.0}") })
}

/// Smooth a run of found offsets: each replaced by the median of the found
/// among it and two either side (three or more), those over `max_jump`
/// from it dropped (outliers), then a Gaussian of one sample's sigma over
/// the kept ones within two samples. Nothing is filled in: a gap stays a
/// gap. Also which samples were dropped.
pub fn smooth(raw: &[Option<f64>], max_jump: f64) -> (Vec<Option<f64>>, Vec<bool>) {
    let n = raw.len();
    let near = |k: usize| (k.saturating_sub(2)..(k + 3).min(n)).filter_map(|j| raw[j]).collect::<Vec<f64>>();
    let mut dropped = vec![false; n];
    let kept: Vec<Option<f64>> = (0..n)
        .map(|k| {
            let r = raw[k]?;
            let around = near(k);
            if around.len() < 3 {
                return Some(r);
            }
            let m = median(around)?;
            if (r - m).abs() > max_jump {
                dropped[k] = true;
                return None;
            }
            Some(m)
        })
        .collect();
    let out = (0..n)
        .map(|k| {
            kept[k]?;
            let (mut sum, mut w) = (0.0, 0.0);
            let lo = k.saturating_sub(2);
            for (j, x) in kept.iter().enumerate().take((k + 3).min(n)).skip(lo) {
                if let Some(x) = x {
                    let d = j as f64 - k as f64;
                    let g = (-0.5 * d * d).exp();
                    sum += g * x;
                    w += g;
                }
            }
            Some(sum / w)
        })
        .collect();
    (out, dropped)
}

/// The traced points split where more than `bridge` metres go without
/// one: runs of two or more points (s, grid point).
pub fn runs(points: &[(f64, Option<GridPoint>)], bridge: f64) -> Vec<Vec<(f64, GridPoint)>> {
    let mut out: Vec<Vec<(f64, GridPoint)>> = Vec::new();
    let mut cur: Vec<(f64, GridPoint)> = Vec::new();
    for &(s, p) in points {
        let Some(p) = p else { continue };
        if cur.last().is_some_and(|l| s - l.0 > bridge) {
            out.push(std::mem::take(&mut cur));
        }
        cur.push((s, p));
    }
    out.push(cur);
    out.retain(|r| r.len() >= 2);
    out
}

/// Put the runs in `edits` as `[[edge]]`s `id`, `id-2`, ...: replacing the
/// edges with those ids (or `id-<n>` from an earlier trace) where the
/// first of them stood, every other edit left as it was.
pub fn put_edges(edits: &mut Edits, id: &str, side: Side, note: &str, runs: &[Vec<(f64, GridPoint)>]) -> Vec<String> {
    let ours = |e: &EdgeEdit| e.id == id || e.id.strip_prefix(id).and_then(|r| r.strip_prefix('-')).is_some_and(|r| !r.is_empty() && r.chars().all(|c| c.is_ascii_digit()));
    let at = edits.edges.iter().position(ours).unwrap_or(edits.edges.len());
    edits.edges.retain(|e| !ours(e));
    let at = at.min(edits.edges.len());
    let ids: Vec<String> = (0..runs.len()).map(|k| if k == 0 { id.to_string() } else { format!("{id}-{}", k + 1) }).collect();
    let new = runs.iter().zip(&ids).enumerate().map(|(k, (r, rid))| EdgeEdit {
        id: rid.clone(),
        enabled: true,
        note: Some(if runs.len() > 1 { format!("{note} (part {} of {})", k + 1, runs.len()) } else { note.to_string() }),
        side,
        points: r.iter().map(|x| [(x.1[0] * 100.0).round() / 100.0, (x.1[1] * 100.0).round() / 100.0]).collect(),
    });
    edits.edges.splice(at..at, new);
    ids
}

/// The distance from a point to a polyline, and whether its nearest point
/// is inside the line (not one of its ends).
pub fn to_polyline(p: GridPoint, line: &[GridPoint]) -> Option<(f64, bool)> {
    let mut best: Option<(f64, bool)> = None;
    for (k, w) in line.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let e = [b[0] - a[0], b[1] - a[1]];
        let len2 = e[0] * e[0] + e[1] * e[1];
        let t = if len2 > 0.0 { ((p[0] - a[0]) * e[0] + (p[1] - a[1]) * e[1]) / len2 } else { 0.0 };
        let inside = !(t < 0.0 && k == 0 || t > 1.0 && k + 2 == line.len());
        let t = t.clamp(0.0, 1.0);
        let d = (p[0] - a[0] - t * e[0]).hypot(p[1] - a[1] - t * e[1]);
        if best.is_none_or(|b| d < b.0) {
            best = Some((d, inside));
        }
    }
    best
}

/// How far from the current edge an edge edit's line may cross a station's
/// cross-section and still count as beside it [m].
pub const SHIFT_REACH: f64 = 10.0;

/// One edge edit's effect, measured on the current build's stations.
#[derive(Debug, Clone, PartialEq)]
pub struct Shift {
    /// The stations whose cross-section meets the edit, and their s.
    pub stations: usize,
    pub s: [f64; 2],
    /// From the edit's line: mean and max, before (current) and after
    /// (preview) [m].
    pub before: [f64; 2],
    pub after: [f64; 2],
    /// How far the edge moved outward: mean, and the largest either way.
    pub moved: [f64; 2],
}

/// How an edge edit moved the edge from the current build to the preview,
/// on the current build's station centres: for each one whose
/// cross-section meets the edit's line, the current edge, the edit's
/// line and the preview's edge where they cross that same line.
pub fn edge_shift(current: &Built, preview: &Built, edit: &EdgeEdit) -> Option<Shift> {
    let sign = if edit.side == Side::Right { -1.0 } else { 1.0 };
    let k = if edit.side == Side::Right { 1 } else { 0 };
    let o = current.origin();
    let line: Vec<[f64; 2]> = edit.points.iter().map(|p| [p[0] - o[0], p[1] - o[1]]).collect();
    let po = preview.origin();
    let after_line: Vec<[f64; 2]> = preview.edges()[k].iter().map(|p| [p[0] + po[0] - o[0], p[1] + po[1] - o[1]]).collect();
    let (mut n, mut before, mut after, mut moved) = (0usize, [0.0, 0.0f64], [0.0, 0.0f64], [0.0, 0.0f64]);
    let (mut first, mut last) = (None, None);
    for q in current.track.stations() {
        let (c, l) = ([q.centre.x, q.centre.y], [q.left.x, q.left.y]);
        let was = sign * q.half_width * q.bank.cos();
        // The edit's line where this cross-section meets it beside the
        // edge (within [`SHIFT_REACH`]: not another leg of the lap).
        let Some(target) = crossings(c, l, 40.0, &line).into_iter().find(|d| d * sign > 0.0 && (d - was).abs() <= SHIFT_REACH) else { continue };
        let Some(now) = crossings(c, l, 40.0, &after_line).into_iter().filter(|d| d * sign > 0.0).min_by(|a, b| (a - was).abs().total_cmp(&(b - was).abs())) else { continue };
        n += 1;
        first = first.or(Some(q.s));
        last = Some(q.s);
        let (b, a) = ((was - target).abs(), (now - target).abs());
        before = [before[0] + b, before[1].max(b)];
        after = [after[0] + a, after[1].max(a)];
        let m = sign * (now - was);
        moved = [moved[0] + m, if m.abs() > moved[1].abs() { m } else { moved[1] }];
    }
    if n == 0 {
        return None;
    }
    let nf = n as f64;
    Some(Shift { stations: n, s: [first?, last?], before: [before[0] / nf, before[1]], after: [after[0] / nf, after[1]], moved: [moved[0] / nf, moved[1]] })
}

/// The rasters a trace samples, on the grid.
struct Rasters {
    photo: Option<std::sync::Arc<crate::rasters::RgbPyramid>>,
    band: fn([u8; 3]) -> f32,
    dtm: Option<std::sync::Arc<crate::rasters::Pyramid>>,
    dsm: Option<std::sync::Arc<crate::rasters::Pyramid>>,
}

impl Rasters {
    fn load(server: &Server, e: &Entry, kind: Kind) -> Result<Self, String> {
        let need = |p: &Option<PathBuf>, what: &str| p.clone().ok_or_else(|| format!("{}: no {what} (is data/raw linked?)", e.info.id));
        let mut r = Self { photo: None, band: e.band, dtm: None, dsm: None };
        match kind {
            Kind::Line | Kind::Edge => r.photo = Some(server.rasters.photo(&need(&e.photo, "aerial photo")?)?),
            Kind::Face => {
                r.dsm = Some(server.rasters.float(&need(&e.dsm, "surface model")?)?);
                r.dtm = e.dtm.as_ref().and_then(|p| server.rasters.float(p).ok());
                r.photo = e.photo.as_ref().and_then(|p| server.rasters.photo(p).ok());
            }
        }
        Ok(r)
    }

    /// The profile's values at grid points: luma, asphalt-ness, or height
    /// over the ground (NaN without data).
    fn profile(&self, kind: Kind, pts: &[GridPoint]) -> Vec<f64> {
        match kind {
            Kind::Line | Kind::Edge => {
                let Some(photo) = &self.photo else { return vec![f64::NAN; pts.len()] };
                let l = &photo.levels[0];
                pts.iter()
                    .map(|p| match l.sample(p[0], p[1]) {
                        Some(c) if kind == Kind::Line => f64::from(0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]),
                        Some(c) => f64::from((self.band)([c[0].round() as u8, c[1].round() as u8, c[2].round() as u8])),
                        None => f64::NAN,
                    })
                    .collect()
            }
            Kind::Face => {
                let Some(dsm) = &self.dsm else { return vec![f64::NAN; pts.len()] };
                let s: Vec<f64> = pts.iter().map(|p| dsm.levels[0].sample(p[0], p[1]).map_or(f64::NAN, f64::from)).collect();
                let g: Vec<f64> = pts.iter().map(|p| self.dtm.as_ref().and_then(|d| d.levels[0].sample(p[0], p[1])).map_or(f64::NAN, f64::from)).collect();
                // Without the ground model under most of it: over the
                // surface at the inner end.
                if g.iter().filter(|x| x.is_finite()).count() * 2 < g.len() {
                    let ground = median(s.iter().take(6).copied().filter(|x| x.is_finite()).collect()).unwrap_or(f64::NAN);
                    return s.iter().map(|x| x - ground).collect();
                }
                let g = fill(&g);
                s.iter().zip(&g).map(|(a, b)| a - b).collect()
            }
        }
    }
}

/// Gaps (NaN) filled straight between the values either side (the ends
/// held).
fn fill(v: &[f64]) -> Vec<f64> {
    let known: Vec<usize> = (0..v.len()).filter(|&k| v[k].is_finite()).collect();
    if known.is_empty() {
        return v.to_vec();
    }
    (0..v.len())
        .map(|k| {
            let after = known.partition_point(|&j| j < k);
            match (after.checked_sub(1).map(|i| known[i]), known.get(after).copied()) {
                (Some(a), Some(b)) if b > a => v[a] + (v[b] - v[a]) * (k - a) as f64 / (b - a) as f64,
                (Some(a), _) => v[a],
                (None, Some(b)) => v[b],
                (None, None) => f64::NAN,
            }
        })
        .collect()
}

/// One traced cross-section.
struct Row {
    s: f64,
    /// The built edge there, outward [m].
    edge: f64,
    found: Option<Found>,
}

/// `trace TRACK --side left|right --from S --to S (--line | --face | --edge) ...`.
pub fn cli(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--side", "--from", "--to", "--line", "--face", "--edge", "--every", "--window", "--line-side", "--build", "--write", "--note", "--edits", "--bridge", "--against", "--dsm-only"])?;
    let side = match a.get("--side") {
        Some("left") => Side::Left,
        Some("right") => Side::Right,
        _ => return Err("trace needs --side left or --side right".into()),
    };
    let kind = match (a.has("--line"), a.has("--face"), a.has("--edge")) {
        (true, false, false) => Kind::Line,
        (false, true, false) => Kind::Face,
        (false, false, true) => Kind::Edge,
        _ => return Err("trace needs one of --line (the painted line), --face (a barrier's face) or --edge (the asphalt's end)".into()),
    };
    let (from, to) = match (a.num("--from")?, a.num("--to")?) {
        (Some(f), Some(t)) => (f, t),
        _ => return Err("trace needs --from S --to S (lap distances, in driving order)".into()),
    };
    let every = a.num("--every")?.unwrap_or(2.0);
    let window = a.num("--window")?.unwrap_or(4.0);
    let bridge = a.num("--bridge")?.unwrap_or(10.0);
    if !(0.2..=50.0).contains(&every) || !(0.5..=20.0).contains(&window) {
        return Err("--every 0.2 .. 50 m, --window 0.5 .. 20 m".into());
    }
    let keep = LineSide::parse(a.get("--line-side"))?;
    let dsm_only = a.has("--dsm-only");
    let build = Build::parse(a.get("--build"))?;
    let b = Built::load(&server.ws, &e.info, build)?;
    if b.frame.is_none() {
        return Err(format!("{}: the build has no frame on the grid, so nothing to sample", e.info.id));
    }
    let rasters = Rasters::load(server, e, kind)?;
    let (st, len) = (b.track.stations(), b.track.length());
    let span = (to - from).rem_euclid(len);
    let count = (span / every).floor() as usize + 1;
    let sign = if side == Side::Right { -1.0 } else { 1.0 };
    let origin = b.origin();
    let step = kind.step();
    // Each cross-section: the built edge, the profile across it.
    let mut rows = Vec::with_capacity(count);
    for k in 0..count {
        let s = (from + k as f64 * every).rem_euclid(len);
        let c = geometry::place_at(st, len, s, 0.0);
        let l1 = geometry::place_at(st, len, s, 1.0);
        let dir = [sign * (l1.x - c.x), sign * (l1.y - c.y)];
        let edge = c.half;
        let u0 = (edge - window - 1.0).max(0.5);
        let n = ((edge + window + 1.0 - u0) / step).ceil() as usize + 1;
        let pts: Vec<GridPoint> = (0..n).map(|j| u0 + j as f64 * step).map(|u| [origin[0] + c.x + u * dir[0], origin[1] + c.y + u * dir[1]]).collect();
        let v = rasters.profile(kind, &pts);
        let p = Profile { from: u0, step, v: &v };
        let mut found = match kind {
            Kind::Line => find_line(p, edge, window, keep),
            Kind::Face => find_face(p, edge, window),
            Kind::Edge => find_edge(p, edge, window),
        };
        // A face: on the photo's first bright pixels of the barrier, where
        // they start just inside the surface model's step (its 0.5 m
        // pixels put the step 0.5-1 m beyond the face).
        if let Some(f) = found.as_mut().filter(|_| kind == Kind::Face && !dsm_only && rasters.photo.is_some()) {
            let from = (f.u - FACE_PHOTO[1] - 1.2).max(0.5);
            let m = ((f.u + FACE_PHOTO[0] + 0.5 - from) / Kind::Line.step()).ceil() as usize + 1;
            let pts: Vec<GridPoint> = (0..m).map(|j| from + j as f64 * Kind::Line.step()).map(|u| [origin[0] + c.x + u * dir[0], origin[1] + c.y + u * dir[1]]).collect();
            let luma = rasters.profile(Kind::Line, &pts);
            if let Some(u) = face_in_photo(Profile { from, step: Kind::Line.step(), v: &luma }, f.u) {
                f.what = format!("{}; the photo's barrier from {u:.2} ({:+.2})", f.what, u - f.u);
                f.u = u;
            } else {
                f.what = format!("{}; the surface model's step (no bright barrier in the photo just inside it)", f.what);
            }
        }
        rows.push(Row { s: c.s, edge, found });
    }
    let raw: Vec<Option<f64>> = rows.iter().map(|r| r.found.as_ref().map(|f| f.u)).collect();
    let (smoothed, dropped) = smooth(&raw, 0.6);
    let grid = |s: f64, u: f64| {
        let p = geometry::place_at(st, len, s, sign * u);
        [origin[0] + p.x, origin[1] + p.y]
    };
    let what = match kind {
        Kind::Line => format!("the painted line's {}", keep.name()),
        Kind::Face if dsm_only => "the barrier's face (the surface model's step over the ground model)".into(),
        Kind::Face => "the barrier's face (the surface model's step over the ground model, moved onto the photo's barrier)".into(),
        Kind::Edge => "the asphalt's end (asphalt-ness band)".into(),
    };
    outln!(
        "{} {} build, {} side, s {from:.0} .. {to:.0} every {every} m: {what}, within {window} m of the built edge",
        e.info.id,
        b.build.name(),
        side.name()
    );
    outln!("      s         E           N     edge   found  smooth  conf  what  (offsets outward from the centreline [m])");
    for (k, r) in rows.iter().enumerate() {
        let (pt, sm) = match smoothed[k] {
            Some(u) => {
                let g = grid(r.s, u);
                (format!("{:>9.2} {:>11.2}", g[0], g[1]), format!("{u:>6.2}"))
            }
            None => (format!("{:>9} {:>11}", "-", "-"), format!("{:>6}", "-")),
        };
        let (f, conf, what) = match &r.found {
            Some(f) => (format!("{:>6.2}", f.u), format!("{:.2}", f.conf), if dropped[k] { format!("{} (outlier: dropped)", f.what) } else { f.what.clone() }),
            None => (format!("{:>6}", "-"), "   -".to_string(), "nothing found".to_string()),
        };
        outln!("  {:>7.1} {pt}  {:>5.2}  {f}  {sm}  {conf}  {what}", r.s, r.edge);
    }
    let found = raw.iter().filter(|x| x.is_some()).count();
    let points: Vec<(f64, Option<GridPoint>)> = rows.iter().zip(&smoothed).map(|(r, u)| (r.s, u.map(|u| grid(r.s, u)))).collect();
    let runs = runs(&points, bridge);
    let kept: usize = runs.iter().map(Vec::len).sum();
    let moved: Vec<f64> = rows.iter().zip(&smoothed).filter_map(|(r, u)| u.map(|u| u - r.edge)).collect();
    outln!(
        "\nfound on {found} of {} sections ({} dropped as outliers, over 0.6 m from their neighbours' median); smoothed: median of 5, Gaussian sigma 1 sample",
        rows.len(),
        dropped.iter().filter(|d| **d).count()
    );
    if !moved.is_empty() {
        let mean = moved.iter().sum::<f64>() / moved.len() as f64;
        let max = moved.iter().copied().fold(0.0f64, |m, x| if x.abs() > m.abs() { x } else { m });
        outln!("against the built edge: {mean:+.2} m mean, {max:+.2} m at the most (+ outward)");
    }
    let gaps: Vec<String> = gaps(&rows.iter().map(|r| r.s).collect::<Vec<_>>(), &smoothed);
    if !gaps.is_empty() {
        outln!("gaps (nothing kept): s {}", gaps.join(", "));
    }
    outln!("{} run(s) of points (split where more than {bridge} m go without one; runs under 2 points left out): {kept} points", runs.len());
    for (k, r) in runs.iter().enumerate() {
        outln!("\n# run {} of {}: s {:.0} .. {:.0}, {} points", k + 1, runs.len(), r[0].0, r[r.len() - 1].0, r.len());
        outln!("points = [");
        for (_, p) in r {
            outln!("    [{:.2}, {:.2}],", p[0], p[1]);
        }
        outln!("]");
    }
    let edits_path = match a.get("--edits") {
        Some(p) => Some(PathBuf::from(p)),
        None => server.ws.edits_path(&e.info),
    };
    if let Some(id) = a.get("--against") {
        let path = edits_path.as_ref().ok_or("--against: the track has no edits file")?;
        let edits = Edits::load(path)?;
        let other = edits.edges.iter().find(|x| x.id == id).ok_or(format!("--against {id}: no [[edge]] {id} in {}", path.display()))?;
        let d: Vec<(f64, bool)> = runs.iter().flatten().filter_map(|(_, p)| to_polyline(*p, &other.points)).collect();
        let inside: Vec<f64> = d.iter().filter(|x| x.1).map(|x| x.0).collect();
        if inside.is_empty() {
            outln!("\nagainst {id}: no traced point lies beside it");
        } else {
            let mean = inside.iter().sum::<f64>() / inside.len() as f64;
            let max = inside.iter().copied().fold(0.0, f64::max);
            let within = |m: f64| inside.iter().filter(|x| **x <= m).count() * 100 / inside.len();
            outln!(
                "\nagainst {id} ({} side, {} points): {} traced points beside it, {mean:.2} m from its line on average, {max:.2} m at the most; {}% within 0.25 m, {}% within 0.5 m ({} beyond its ends left out)",
                other.side.name(),
                other.points.len(),
                inside.len(),
                within(0.25),
                within(0.5),
                d.len() - inside.len()
            );
        }
    }
    if let Some(id) = a.get("--write") {
        let path = edits_path.ok_or("--write: the track has no recipe, so no edits file (--edits FILE)")?;
        if runs.is_empty() {
            return Err("--write: nothing traced to write".into());
        }
        let mut edits = Edits::load(&path)?;
        let note = a.get("--note").map_or_else(
            || format!("traced by track-editor trace --{} ({what}) s {from:.0}-{to:.0} every {every} m on the {} build: found on {found} of {} sections", kind.name(), b.build.name(), rows.len()),
            str::to_string,
        );
        let ids = put_edges(&mut edits, id, side, &note, &runs);
        edits.check()?;
        crate::util::write_atomic(&path, edits.to_toml().as_bytes())?;
        outln!("\nwrote [[edge]] {} to {} ({} edits in all); `track-editor preview {}` to see it", ids.join(", "), path.display(), edits.ids().len(), e.info.id);
    }
    Ok(())
}

/// The stretches where nothing was kept, `a..b` in s.
fn gaps(s: &[f64], kept: &[Option<f64>]) -> Vec<String> {
    let mut out = Vec::new();
    let mut start: Option<usize> = None;
    for k in 0..=kept.len() {
        let gap = k < kept.len() && kept[k].is_none();
        match (gap, start) {
            (true, None) => start = Some(k),
            (false, Some(a)) => {
                out.push(if a + 1 == k { format!("{:.0}", s[a]) } else { format!("{:.0}..{:.0}", s[a], s[k - 1]) });
                start = None;
            }
            _ => {}
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A profile every `step` m from `from`, `f` of the outward offset.
    fn profile(from: f64, to: f64, step: f64, f: impl Fn(f64) -> f64) -> Vec<f64> {
        let n = ((to - from) / step).round() as usize + 1;
        (0..n).map(|k| f(from + k as f64 * step)).collect()
    }

    /// Asphalt (140) to 6.0 m, a 0.15 m painted line (230), grass (110):
    /// found to a pixel, each side of it as asked; a kerb's wide white
    /// block is not a line.
    #[test]
    fn a_painted_line() {
        let v = profile(2.0, 10.0, 0.04, |u| if u < 6.0 { 140.0 } else if u < 6.15 { 230.0 } else { 110.0 });
        let p = Profile { from: 2.0, step: 0.04, v: &v };
        let outer = find_line(p, 5.0, 4.0, LineSide::Outer).unwrap();
        assert!((outer.u - 6.15).abs() < 0.05, "{outer:?}");
        let inner = find_line(p, 5.0, 4.0, LineSide::Inner).unwrap();
        assert!((inner.u - 6.0).abs() < 0.05, "{inner:?}");
        assert!(outer.conf > 0.9, "{outer:?}");
        // Out of the window: not found.
        assert!(find_line(p, 1.0, 2.0, LineSide::Outer).is_none());
        // A 2 m white block is not a line (a 1-1.5 m kerb counts as one).
        let v = profile(2.0, 10.0, 0.04, |u| if u < 6.0 { 140.0 } else if u < 8.0 { 230.0 } else { 110.0 });
        assert!(find_line(Profile { from: 2.0, step: 0.04, v: &v }, 6.0, 4.0, LineSide::Outer).is_none());
        // Too faint.
        let v = profile(2.0, 10.0, 0.04, |u| if u < 6.0 { 140.0 } else if u < 6.15 { 160.0 } else { 140.0 });
        assert!(find_line(Profile { from: 2.0, step: 0.04, v: &v }, 6.0, 4.0, LineSide::Outer).is_none());
        // Two lines: the one nearer the built edge.
        let v = profile(2.0, 12.0, 0.04, |u| if (6.0..6.15).contains(&u) || (9.0..9.15).contains(&u) { 230.0 } else { 130.0 });
        let near = find_line(Profile { from: 2.0, step: 0.04, v: &v }, 8.6, 4.0, LineSide::Middle).unwrap();
        assert!((near.u - 9.07).abs() < 0.05, "{near:?}");
    }

    /// The surface model's step at 5.6 m, the wall's light top in the
    /// photo from 4.5 m: the face goes onto the photo's. A tyre wall (dark)
    /// or a wall the photo shows past its step: none.
    #[test]
    fn a_face_in_the_photo() {
        let from = 5.6 - FACE_PHOTO[1] - 1.2;
        let v = profile(from, 6.4, 0.04, |u| if u < 4.5 { 140.0 } else { 235.0 });
        let u = face_in_photo(Profile { from, step: 0.04, v: &v }, 5.6).unwrap();
        assert!((u - 4.5).abs() < 0.05, "{u}");
        let v = profile(from, 6.4, 0.04, |u| if u < 4.5 { 140.0 } else { 40.0 });
        assert!(face_in_photo(Profile { from, step: 0.04, v: &v }, 5.6).is_none());
        let v = profile(from, 6.4, 0.04, |u| if u < 6.2 { 140.0 } else { 235.0 });
        assert!(face_in_photo(Profile { from, step: 0.04, v: &v }, 5.6).is_none());
    }

    /// Ground to 7.0 m, then a 1.1 m wall: its face at 7.0 m.
    #[test]
    fn a_barrier_face() {
        let v = profile(1.0, 12.0, 0.25, |u| if u < 7.0 { 0.02 } else { 1.1 });
        let f = find_face(Profile { from: 1.0, step: 0.25, v: &v }, 6.0, 4.0).unwrap();
        assert!((f.u - 7.0).abs() < 0.15, "{f:?}");
        assert!(f.conf > 0.9);
        // A ramp over 3 m to 1.1 m: half way up.
        let v = profile(1.0, 12.0, 0.25, |u| ((u - 7.0) / 3.0).clamp(0.0, 1.0) * 1.1);
        let f = find_face(Profile { from: 1.0, step: 0.25, v: &v }, 6.0, 4.0).unwrap();
        assert!(f.u > 7.2 && f.u < 8.6, "{f:?}");
        // A kerb's 5 cm, or nothing: no face.
        let v = profile(1.0, 12.0, 0.25, |u| if u < 7.0 { 0.0 } else { 0.05 });
        assert!(find_face(Profile { from: 1.0, step: 0.25, v: &v }, 6.0, 4.0).is_none());
        // Beyond the window.
        let v = profile(1.0, 14.0, 0.25, |u| if u < 12.0 { 0.0 } else { 1.0 });
        assert!(find_face(Profile { from: 1.0, step: 0.25, v: &v }, 6.0, 4.0).is_none());
    }

    /// Asphalt-ness 2 to 6.5 m, then the verge at 30, a painted line (40)
    /// at 4 m on the way: the edge at 6.5 m, the line not taken for it.
    #[test]
    fn an_asphalt_band() {
        let v = profile(2.0, 10.0, 0.1, |u| if (4.0..4.15).contains(&u) { 40.0 } else if u < 6.5 { 2.0 } else { 30.0 });
        let f = find_edge(Profile { from: 2.0, step: 0.1, v: &v }, 6.0, 4.0).unwrap();
        assert!((f.u - 6.5).abs() < 0.1, "{f:?}");
        assert!(f.conf > 0.9);
        // Not asphalt at the inner end: nothing.
        let v = profile(2.0, 10.0, 0.1, |_| 30.0);
        assert!(find_edge(Profile { from: 2.0, step: 0.1, v: &v }, 6.0, 4.0).is_none());
    }

    #[test]
    fn smoothing_drops_outliers_and_keeps_gaps() {
        let raw = [Some(6.0), Some(6.1), Some(9.0), Some(6.2), Some(6.3), None, None, Some(6.4), Some(6.5), Some(6.6)];
        let (s, dropped) = smooth(&raw, 0.6);
        assert!(dropped[2] && s[2].is_none());
        assert!(s[5].is_none() && s[6].is_none());
        for (k, v) in s.iter().enumerate() {
            if let Some(v) = v {
                assert!((6.0..=6.6).contains(v), "{k}: {v}");
            }
        }
        // A straight run stays straight.
        let line: Vec<Option<f64>> = (0..9).map(|k| Some(5.0 + 0.1 * k as f64)).collect();
        let (s, _) = smooth(&line, 0.6);
        assert!((s[4].unwrap() - 5.4).abs() < 1e-9);
        assert_eq!(gaps(&[0.0, 2.0, 4.0, 6.0], &[Some(1.0), None, None, Some(1.0)]), ["2..4"]);
    }

    #[test]
    fn runs_split_at_long_gaps() {
        let p = |s: f64| (s, Some([s, 0.0]));
        let pts = [p(0.0), p(2.0), p(4.0), (6.0, None), p(8.0), (10.0, None), (12.0, None), (14.0, None), (16.0, None), (18.0, None), (20.0, None), p(22.0), p(24.0), p(26.0), (28.0, None), (30.0, None), (32.0, None), (34.0, None), (36.0, None), (38.0, None), p(40.0)];
        let r = runs(&pts, 10.0);
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!(r[0].len(), 4);
        assert_eq!(r[1].len(), 3);
    }

    /// `--write` replaces its own edges, keeps the rest and their order.
    #[test]
    fn writing_keeps_other_edits() {
        let text = "[[edge]]\nid = \"e1\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n[[edge]]\nid = \"t1\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n\
                    [[edge]]\nid = \"t1-2\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n[[edge]]\nid = \"e9\"\nside = \"right\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n\
                    [[runoff]]\nid = \"r1\"\naction = \"delete\"\nside = \"left\"\nfrom = [1.0, 2.0]\nto = [3.0, 4.0]\n";
        let mut e = Edits::parse(text).unwrap();
        let run = vec![(0.0, [10.0, 20.004]), (2.0, [11.0, 21.0])];
        let ids = put_edges(&mut e, "t1", Side::Left, "traced", &[run]);
        assert_eq!(ids, ["t1"]);
        let back = Edits::parse(&e.to_toml()).unwrap();
        assert_eq!(back.ids(), ["e1", "t1", "e9", "r1"]);
        assert_eq!(back.edges[1].points, [[10.0, 20.0], [11.0, 21.0]]);
        assert_eq!(back.edges[1].note.as_deref(), Some("traced"));
        assert_eq!(back.runoff.len(), 1);
        // A new id goes last; two runs make two edges.
        let mut e = back;
        let r = vec![(0.0, [1.0, 1.0]), (1.0, [2.0, 2.0])];
        assert_eq!(put_edges(&mut e, "t2", Side::Right, "x", &[r.clone(), r]), ["t2", "t2-2"]);
        assert_eq!(e.ids(), ["e1", "t1", "e9", "t2", "t2-2", "r1"]);
        e.check().unwrap();
    }

    #[test]
    fn distance_to_a_polyline() {
        let line = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]];
        assert_eq!(to_polyline([5.0, 1.0], &line), Some((1.0, true)));
        assert_eq!(to_polyline([11.0, 5.0], &line), Some((1.0, true)));
        let (d, inside) = to_polyline([-3.0, 0.0], &line).unwrap();
        assert!((d - 3.0).abs() < 1e-12 && !inside);
    }
}
